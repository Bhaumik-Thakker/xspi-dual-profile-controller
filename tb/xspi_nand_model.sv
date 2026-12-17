`timescale 1ns/1ps
`default_nettype none

// Behavioural model of the Winbond W35N04JW octal NAND (JESD251 Profile 1.0, no bus CRC).
// Testbench only; written from the W35N01JW datasheet brief and the Linux spinand driver.
//
// Geometry: 4 dies x 512 blocks x 64 pages of 4096 + 128 bytes, 1 plane per die. Row address
// (page number) = {die[1:0], block[8:0], page[5:0]}, 17 bits. Pages are stored sparsely; an
// unwritten page reads FFh.
//
// Bus modes: 1S-1S-1S after power-up. VCR 00h = E7h selects 8D-8D-8D with DS (C7h: without DS,
// FFh: back to 1S); it takes effect from the next CS# fall.
//   1S : opcode, address bytes and data on IO[0] (sampled on CK rise); read data on IO[1]
//        (launched on CK fall). Command table below.
//   8D : one byte per CK edge on IO[7:0]. The opcode is sent twice (second byte = opcode, or
//        inverted opcode when op2_inv is set), except 13h/10h/D8h where the second byte is row
//        address bits 23:16 ("packed", so dies 2 and 3 can be reached). Read data is launched
//        edge aligned with DS = CK.
//
// Command           1S: addr bytes / dummy          8D: addr bytes / dummy
//   FFh reset           0 / 0                            0 / 0
//   9Fh read ID         0 / 8   -> EF, ID1, ID2          0 / 8 (assumed) -> EF ID1, ID2 00
//   06h/04h WREN/WRDI   0 / 0                            0 / 0
//   0Fh get feature     1 (reg) / 0 -> value             2 (reg twice) / 14 -> value twice
//   1Fh set feature     1 (reg) + 1 data                 2 (reg twice) + 2 data (value twice)
//   81h write VCR       3 (00 00 reg, assumed) + 1 data  4 (00 00 reg 00) + 2 data (value twice)
//   13h page data read  3 (row)                          packed row (2 + second opcode byte)
//   03h/0Bh read cache  2 (column) / 8 or VCR 01h        9Dh: 2 (column) / VCR 01h (FFh = 16)
//   02h/84h load        2 (column) + data                C2h/C4h: 2 (column) + data; column and
//                                                        length multiples of 4 (datasheet ODDR rule)
//   10h program execute 3 (row)                          packed row
//   D8h block erase     3 (row)                          packed row
// While BUSY only 0Fh and FFh are accepted. 02h/84h/C2h/C4h, 10h, D8h and 81h need WEL; 10h,
// D8h and 81h clear it. Program can only clear bits. A block in bad_blk fails: P-FAIL / E-FAIL.
// Status register C0h: [0] BUSY [1] WEL [2] E-FAIL [3] P-FAIL [5:4] ECC (always 00 here).
// tRD/tPROG/tBERS are not public for this part; the defaults are scaled-down placeholders.
// Protocol violations are counted in `errors` (the testbench fails on any).
module xspi_nand_model #(
    parameter logic [7:0] ID1    = 8'hDF,
    parameter logic [7:0] ID2    = 8'h23,
    parameter int         T_RD   = 3000,     // ns (placeholder, real value to be confirmed)
    parameter int         T_PROG = 12000,    // ns (placeholder)
    parameter int         T_BERS = 30000,    // ns (placeholder)
    parameter int         T_RST  = 1000      // ns
) (
    input  wire       rst_n,     // power-on reset
    input  wire       cs_n,
    input  wire       ck,
    input  wire [7:0] io_i,
    output wire [7:0] io_o,
    output wire [7:0] io_oe,
    output wire       ds_o,
    output wire       ds_oe
);
    localparam int PAGE = 4224;          // bytes per page incl. spare
    localparam int NROW = 4 * 512 * 64;

    typedef logic [PAGE*8-1:0] page_t;

    // Persistent state
    page_t       pages [int];            // programmed pages by row
    bit          bad_blk [int];          // failing blocks (row >> 6), set by the testbench
    page_t       cache;
    logic [7:0]  vcr0, vcr1, reg_a0, reg_b0;
    logic        wel, pfail, efail;
    realtime     busy_until;
    bit          stuck_busy;             // testbench knob: BUSY never clears (until power-on reset)
    bit          vcr_broken;             // testbench knob: VCR 00h writes are ignored
    bit          op2_inv;                // testbench knob: 8D second opcode byte is inverted
    logic [7:0]  id1, id2;               // testbench may override the ID
    int          errors;
    bit          expect_bad;             // testbench knob: the next violation is a negative test
    int          n1s [256], n8d [256];   // accepted commands per opcode, for coverage
    int          n_pfail, n_efail, n_busy_cmd;

    // Pin drive
    logic        drv1, bit1, drv8, ds_en;
    logic [15:0] dq;
    assign io_o  = drv8 ? (ck ? dq[15:8] : dq[7:0]) : {6'd0, bit1, 1'b0};
    assign io_oe = drv8 ? 8'hFF : {6'd0, drv1, 1'b0};
    assign ds_o  = ck;
    assign ds_oe = drv8 && ds_en;

    initial begin
        errors = 0; n_pfail = 0; n_efail = 0; n_busy_cmd = 0;
        foreach (n1s[i]) begin n1s[i] = 0; n8d[i] = 0; end
        {stuck_busy, vcr_broken, op2_inv, expect_bad} = '0;
        id1 = ID1; id2 = ID2;
        {drv1, bit1, drv8} = '0; dq = '0;
        power_on();
    end

    function automatic void power_on();
        vcr0 = 8'hFF; vcr1 = 8'hFF; reg_a0 = 8'h7C; reg_b0 = 8'h18;
        wel = 0; pfail = 0; efail = 0; busy_until = 0; stuck_busy = 0;
        cache = '1;
    endfunction

    always @(negedge rst_n) power_on();

    function automatic bit busy();
        return stuck_busy || $realtime < busy_until;
    endfunction

    function automatic logic [7:0] status();
        return {2'b00, 2'b00, pfail, efail, wel, busy()};
    endfunction

    function automatic logic [7:0] feature(input logic [7:0] r);
        case (r)
            8'hA0, 8'hA1: return reg_a0;
            8'hB0, 8'hB1: return reg_b0;
            8'hC0:        return status();
            default:      return 8'h00;
        endcase
    endfunction

    function automatic void bad(input string msg);
        errors++;
        $display("[%0t] NAND MODEL %s: %s", $time, expect_bad ? "flagged (expected by the test)" : "ERROR", msg);
    endfunction

    function automatic page_t page(input int row);
        return pages.exists(row) ? pages[row] : '1;
    endfunction

    // ------------------------------------------------------------------ bus helpers
    // Each returns ok = 0 when CS# rises first.
    task automatic rx1(input int n, output logic [31:0] v, output bit ok);  // 1S: n bits on IO[0]
        v = '0;
        for (int i = 0; i < n; i++) begin
            @(posedge ck or posedge cs_n);
            if (cs_n) begin ok = 0; return; end
            v = {v[30:0], io_i[0]};
        end
        ok = 1;
    endtask

    task automatic rx8(output logic [15:0] w, output bit ok);              // 8D: one word
        @(posedge ck or posedge cs_n);
        if (cs_n) begin ok = 0; return; end
        w[15:8] = io_i;
        @(negedge ck or posedge cs_n);
        if (cs_n) begin ok = 0; return; end
        w[7:0] = io_i;
        ok = 1;
    endtask

    // 1S read data: first bit on the CK fall that ends the last dummy cycle, then one per fall.
    task automatic tx1(input int dummy, input int kind, input int start);
        int a = start;
        logic [7:0] b;
        repeat (dummy) begin
            @(negedge ck or posedge cs_n);
            if (cs_n) return;
        end
        forever begin
            b = out_byte(kind, a);
            for (int i = 7; i >= 0; i--) begin
                @(negedge ck or posedge cs_n);
                if (cs_n) return;
                bit1 = b[i]; drv1 = 1;
            end
            a++;
        end
    endtask

    // 8D read data: after the dummy cycles, one word per CK rise, DS = CK.
    task automatic tx8(input int dummy, input int kind, input int start);
        int a = start;
        repeat (dummy) begin
            @(posedge ck or posedge cs_n);
            if (cs_n) return;
        end
        forever begin
            @(posedge ck or posedge cs_n);
            if (cs_n) return;
            dq = {out_byte(kind, a), out_byte(kind, a + 1)};
            drv8 = 1;
            a += 2;
        end
    endtask

    localparam int K_ID = 0, K_FEAT = 1, K_CACHE = 2, K_FEAT2 = 3;
    logic [7:0] k_reg;
    function automatic logic [7:0] out_byte(input int kind, input int a);
        case (kind)
            K_ID:    return a == 0 ? 8'hEF : a == 1 ? id1 : a == 2 ? id2 : 8'h00;
            K_FEAT:  return feature(k_reg);
            K_FEAT2: return feature(k_reg);
            default: return (a < PAGE) ? cache[8*a +: 8] : 8'hFF;
        endcase
    endfunction

    // Program-load data into the cache, from byte `col` on, until CS# rises.
    task automatic load(input bit oct, input int col);
        int a = col, n = 0;
        logic [31:0] v;
        logic [15:0] w;
        bit ok;
        forever begin
            if (oct) begin
                rx8(w, ok);
                if (!ok) break;
                if (a < PAGE)     cache[8*a +: 8]       = w[15:8];
                if (a + 1 < PAGE) cache[8*(a + 1) +: 8] = w[7:0];
                a += 2; n += 2;
            end else begin
                rx1(8, v, ok);
                if (!ok) break;
                if (a < PAGE) cache[8*a +: 8] = v[7:0];
                a++; n++;
            end
        end
        if (oct && (col % 4 != 0 || n % 4 != 0))
            bad($sformatf("8D program load at column %0d with %0d bytes: both must be multiples of 4", col, n));
    endtask

    // ------------------------------------------------------------------ operations
    function automatic bit row_ok(input int row);
        if (row >= NROW) begin bad($sformatf("row %h is outside the device", row)); return 0; end
        return 1;
    endfunction

    function automatic void page_read(input int row);
        if (!row_ok(row)) return;
        cache = page(row);
        busy_until = $realtime + T_RD;
    endfunction

    function automatic void program_exec(input int row);
        if (!row_ok(row) || !wel) return;
        pfail = 0; efail = 0;
        if (bad_blk.exists(row >> 6)) begin pfail = 1; n_pfail++; end
        else pages[row] = page(row) & cache;
        wel = 0;
        busy_until = $realtime + T_PROG;
    endfunction

    function automatic void block_erase(input int row);
        if (!row_ok(row) || !wel) return;
        pfail = 0; efail = 0;
        if (bad_blk.exists(row >> 6)) begin efail = 1; n_efail++; end
        else for (int p = 0; p < 64; p++) pages.delete((row & ~63) + p);
        wel = 0;
        busy_until = $realtime + T_BERS;
    endfunction

    function automatic void write_vcr(input logic [7:0] r, input logic [7:0] v);
        if (!wel) return;
        if (r == 8'h00 && !vcr_broken) vcr0 = v;
        if (r == 8'h01) vcr1 = v;
        wel = 0;
    endfunction

    function automatic void set_feature(input logic [7:0] r, input logic [7:0] v);
        if (r == 8'hA0 || r == 8'hA1) reg_a0 = v;
        if (r == 8'hB0 || r == 8'hB1) reg_b0 = v;
    endfunction

    // ------------------------------------------------------------------ transactions
    always @(negedge cs_n) if (rst_n === 1'b1) begin
        if (vcr0 == 8'hE7 || vcr0 == 8'hC7) txn8(); else txn1();
        drv1 = 0; drv8 = 0;
    end

    task automatic txn1();
        logic [31:0] v, d;
        logic [7:0]  op;
        bit ok;
        ds_en = 0;
        rx1(8, v, ok);
        if (!ok) return;
        op = v[7:0];
        if (busy() && op != 8'h0F && op != 8'hFF) begin n_busy_cmd++; return; end
        case (op)
            8'hFF: begin n1s[op]++; wel = 0; busy_until = $realtime + T_RST; end
            8'h06: begin n1s[op]++; wel = 1; end
            8'h04: begin n1s[op]++; wel = 0; end
            8'h9F: begin n1s[op]++; tx1(8, K_ID, 0); end
            8'h0F: begin
                rx1(8, v, ok); if (!ok) return;
                n1s[op]++; k_reg = v[7:0];
                tx1(0, K_FEAT, 0);
            end
            8'h1F: begin
                rx1(16, v, ok); if (!ok) return;
                n1s[op]++; set_feature(v[15:8], v[7:0]);
            end
            8'h81: begin
                rx1(32, v, ok); if (!ok) return;
                n1s[op]++; write_vcr(v[15:8], v[7:0]);
            end
            8'h13, 8'h10, 8'hD8: begin
                rx1(24, v, ok); if (!ok) return;
                n1s[op]++;
                case (op)
                    8'h13:   page_read(int'(v[23:0]));
                    8'h10:   program_exec(int'(v[23:0]));
                    default: block_erase(int'(v[23:0]));
                endcase
            end
            8'h03, 8'h0B: begin
                rx1(16, v, ok); if (!ok) return;
                n1s[op]++;
                tx1(op == 8'h03 ? 8 : (vcr1 == 8'hFF ? 8 : int'(vcr1)), K_CACHE, int'(v[15:0]));
            end
            8'h02, 8'h84: begin
                rx1(16, v, ok); if (!ok) return;
                if (!wel) return;
                n1s[op]++;
                if (op == 8'h02) cache = '1;
                load(0, int'(v[15:0]));
            end
            default: ;  // not modelled: ignored
        endcase
    endtask

    task automatic txn8();
        logic [15:0] w, a;
        logic [7:0]  op, op2;
        bit ok, packed_row;
        ds_en = (vcr0 == 8'hE7);
        rx8(w, ok);
        if (!ok) return;
        op = w[15:8]; op2 = w[7:0];
        packed_row = (op == 8'h13 || op == 8'h10 || op == 8'hD8);
        if (!packed_row && op2 != (op2_inv ? ~op : op)) begin
            bad($sformatf("8D command %h: second byte %h", op, op2));
            return;
        end
        if (busy() && op != 8'h0F && op != 8'hFF) begin n_busy_cmd++; return; end
        case (op)
            8'hFF: begin n8d[op]++; wel = 0; busy_until = $realtime + T_RST; end
            8'h06: begin n8d[op]++; wel = 1; end
            8'h04: begin n8d[op]++; wel = 0; end
            8'h9F: begin n8d[op]++; tx8(8, K_ID, 0); end
            8'h0F, 8'h1F: begin
                rx8(a, ok); if (!ok) return;
                if (a[15:8] != a[7:0]) begin bad($sformatf("8D %h: register address %h not repeated", op, a)); return; end
                if (op == 8'h0F) begin
                    n8d[op]++; k_reg = a[7:0];
                    tx8(14, K_FEAT2, 0);
                end else begin
                    rx8(w, ok); if (!ok) return;
                    if (w[15:8] != w[7:0]) begin bad($sformatf("8D 1Fh: value %h not repeated", w)); return; end
                    n8d[op]++; set_feature(a[7:0], w[7:0]);
                end
            end
            8'h81: begin
                rx8(a, ok); if (!ok) return;
                rx8(w, ok); if (!ok) return;
                if (a != 16'h0000 || w[7:0] != 8'h00) begin bad($sformatf("8D 81h: address %h%h", a, w)); return; end
                k_reg = w[15:8];
                rx8(w, ok); if (!ok) return;
                if (w[15:8] != w[7:0]) begin bad($sformatf("8D 81h: value %h not repeated", w)); return; end
                n8d[op]++; write_vcr(k_reg, w[7:0]);
            end
            8'h13, 8'h10, 8'hD8: begin
                rx8(a, ok); if (!ok) return;
                n8d[op]++;
                case (op)
                    8'h13:   page_read(int'({op2, a}));
                    8'h10:   program_exec(int'({op2, a}));
                    default: block_erase(int'({op2, a}));
                endcase
            end
            8'h9D: begin
                rx8(a, ok); if (!ok) return;
                n8d[op]++;
                tx8(vcr1 == 8'hFF ? 16 : int'(vcr1), K_CACHE, int'(a));
            end
            8'hC2, 8'hC4: begin
                rx8(a, ok); if (!ok) return;
                if (!wel) return;
                n8d[op]++;
                if (op == 8'hC2) cache = '1;
                load(1, int'(a));
            end
            default: ;  // not modelled: ignored
        endcase
    endtask
endmodule

`default_nettype wire
