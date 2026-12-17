`timescale 1ns/1ps
`default_nettype none

// xSPI target: JESD251 Profile 2.0.
// Memory model is RAM-like (writes land at once, no erase/program/busy), not a NOR flash.
// The array is 64 banks by word address bits [5:0]; a CRC line (at most 64 words, consecutive or
// one wrapped group) is buffered by bank, so its commit is one write per bank, like an SRAM row write.
//   1S-1S-1S (default protocol, after reset): 06h WREN, 03h Read (memory), 5Ah Read SFDP,
//                                             81h Write Volatile Register (needs WREN).
//   8D-8D-8D: read/write of register and memory space, linear or wrapped, with JESD255-style
//             CRC-16 (CFG[0]) on 16/32/64/128-byte lines (CFG[2:1]).
// The protocol used by a transaction is CFG[4] (OCTAL) at the time CS# falls:
//   1S -> 8D : 81h write of CFG (register byte address 1) with OCTAL = 1.
//   8D -> 1S : Enter Default Protocol Mode, three single-word register writes
//              555h/00AAh, 2AAh/0055h, 555h/00F5h (JESD251 6.10.3.4).
//
// Clocking: only CK. Bits/bytes are captured on CK rising edges and handled on CK falling edges,
// so the last item of a burst is processed before CK stops LOW. 8D read data is launched
// edge-aligned with CK through an ODDR-style mux and DS = CK. 1S read data (IO[1]) is launched on
// CK falling edges. CS# HIGH asynchronously resets all per-transaction state.
//
// Register space (16-bit words; 1S byte address 2n = word n [15:8], 2n+1 = word n [7:0]):
//   word 0 CFG   : [0] CRC_EN, [2:1] CRC line (00 16 B, 01 32 B, 10 64 B, 11 128 B),
//                  [3] CRC_IMASK, [4] OCTAL (1 = 8D-8D-8D).
//   word 1 STATUS: [0] CRC error, [1] command/address CRC error, [2] data CRC error
//                  (sticky, write 1 to clear). Reserved bits of both read 0.
// CRC behaviour (JESD255 4.1): after a CA CRC error the read CRC is deliberately corrupted, and
// writes are committed one CRC line at a time, only when both the CA and the line CRC match.
module xspi_target #(
    parameter int LAT_CYCLES = 6,     // 8D 1x initial access latency in CK cycles
    parameter int AW         = 8,     // implemented words per address space = 2**AW
    parameter int WRAP_WORDS = 8,     // wrapped-burst group length in words
    parameter bit DEFAULT_8D = 1'b0   // protocol after reset: 0 = 1S-1S-1S (JEDEC default)
) (
    input  logic       rst_n,      // power-on reset
    input  logic       cs_n,
    input  logic       ck,
    input  logic [7:0] io_i,
    output logic [7:0] io_o,
    output logic [7:0] io_oe,      // per-bit output enables
    input  logic       ds_i,
    output logic       ds_o,
    output logic       ds_oe,
    input  logic       lat_2x,     // device needs 2x latency for this transaction (shown on DS)
    input  logic       reg_wr_lat0, // register-space writes have no latency (HyperRAM style)
    output logic       int_n       // CRC error interrupt, active LOW
);
    localparam int ML  = 64;                       // longest CRC line (128 bytes) in words
    localparam int SW  = $clog2(ML + 1);
    localparam int LB  = $clog2(ML);
    localparam int LCW = $clog2((2*LAT_CYCLES > 8 ? 2*LAT_CYCLES : 8) + 1);
    localparam int WB  = $clog2(WRAP_WORDS);
    localparam int HW  = AW - LB;                  // row bits above the bank index
    localparam logic [AW:0] CFG_A  = {1'b1, AW'(0)};
    localparam logic [AW:0] STAT_A = {1'b1, AW'(1)};

    localparam logic [7:0] OP_WREN = 8'h06, OP_READ = 8'h03, OP_SFDP = 8'h5A, OP_WRVR = 8'h81;
    localparam int         SFDP_DUMMY = 8;         // JESD251 Table 3

    typedef enum logic [3:0] {S_CA, S_CACRC, S_LAT, S_WR, S_RD, S_IGN,
                              S1_CA, S1_DUMMY, S1_RD, S1_WR} st_t;

    wire txn_rst = cs_n | ~rst_n;

    // Per-transaction state (CK falling edge)
    st_t            st;
    logic [31:0]    ca_q;          // 8D: command/modifier words; 1S: received bit shifter
    logic [1:0]     ca_cnt;
    logic [4:0]     bcnt;          // 1S: received bit count
    logic [2:0]     obit;          // 1S: transmitted bit position
    logic [LCW-1:0] lat_cnt;
    logic [15:0]    crc_q;
    logic           crc_on, ca_ok, rd, sp, wrap, bad_cmd;
    logic [1:0]     lsel_q;        // CRC line length code (CFG[2:1] at CS# fall)
    logic [AW-1:0]  addr;
    logic [SW-1:0]  seg_pos;
    logic [15:0]    nxt_q;
    logic           sfdp_q;        // 1S: current read is 5Ah (SFDP), not 03h
    logic [23:0]    baddr;         // 1S byte address
    logic [6:0]     obyte;
    logic           sbit_q, s_drive_q, we_ok, first_q;
    logic [1:0]     dep_a_q;       // 8D register write to {2AAh, 555h}

    // CK rising edge capture / launch
    logic [7:0]  rise_q;
    logic        rise_m_q;
    logic [15:0] out_q;
    logic        rd_drive_q;

    // Persistent state
    logic [4:0]  cfg;              // reserved bits [15:5] read 0
    logic [2:0]  status;           // reserved bits [15:3] read 0
    logic        wel;
    logic [1:0]  dep_seq;
    logic [15:0] mem [2**(AW+1)];  // {AS, word address}
    // One CRC line of write data, held by bank (word address bits [5:0]) until its CRC checks.
    logic [15:0]   buf_w [ML];
    logic [1:0]    buf_m [ML];
    logic [HW-1:0] buf_h [ML];     // row of the word held in each bank slot
    logic [ML-1:0] buf_v;          // bank slot holds a word of the current line
    logic [LB-1:0] fslot;          // bank of the first data word (start address)

    function automatic logic [15:0] merge(input logic [15:0] old, input logic [15:0] new_w,
                                          input logic [1:0] mask);  // mask bit 1 = keep old byte
        merge = {mask[1] ? old[15:8] : new_w[15:8], mask[0] ? old[7:0] : new_w[7:0]};
    endfunction

    function automatic logic [AW-1:0] next_addr(input logic [AW-1:0] a, input logic wrapped);
        next_addr = wrapped ? {a[AW-1:WB], a[WB-1:0] + 1'b1} : a + 1'b1;
    endfunction

    // SFDP (JESD216H): header + BFPT (9 DWORDs at 30h) + xSPI Profile 2.0 table (3 DWORDs at 60h).
    localparam logic [31:0] DENSITY = 32'(2**(AW+4) - 1);              // memory space, bits - 1
    localparam logic [31:0] P2_DW2  = 32'(LAT_CYCLES << 7);
    localparam logic [31:0] P2_DW3  = 32'((LAT_CYCLES << 27) | (LAT_CYCLES << 17) | (LAT_CYCLES << 7));
    function automatic logic [7:0] sfdp_byte(input logic [6:0] a);
        logic [31:0] dw;
        case (a[6:2])
            5'h00: dw = 32'h5044_4653;  // "SFDP"
            5'h01: dw = 32'hFF01_010C;  // rev 1.12, 2 parameter headers, access protocol FFh
            5'h02: dw = 32'h0901_0000;  // BFPT: ID FF00h, rev 1.0, 9 DWORDs
            5'h03: dw = 32'hFF00_0030;  //       at 30h
            5'h04: dw = 32'h0301_0006;  // xSPI Profile 2.0: ID FF06h, rev 1.0, 3 DWORDs
            5'h05: dw = 32'hFF00_0060;  //       at 60h
            5'h0C: dw = 32'hFF88_FFE3;  // BFPT DWORD 1: no erase/fast-read features, 3-byte address
            5'h0D: dw = DENSITY;        // BFPT DWORD 2: density
            5'h0E, 5'h0F, 5'h13, 5'h14: dw = '0;
            5'h10: dw = 32'hFFFF_FFEE;  // BFPT DWORD 5: no 2-2-2 / 4-4-4
            5'h11, 5'h12: dw = 32'hFFFF_0000;
            5'h18: dw = 32'hFF80_0020;  // Profile 2.0 DWORD 1: supported 8D commands
            5'h19: dw = P2_DW2;         // DWORD 2/3: latency (dummy) cycles per clock range
            5'h1A: dw = P2_DW3;
            default: dw = '1;
        endcase
        sfdp_byte = dw[8*a[1:0] +: 8];
    endfunction

    // ------------------------------------------------------------------ combinational
    wire [15:0] word     = {rise_q, io_i};
    wire [1:0]  mask     = {rise_m_q, ds_i};      // DS HIGH = byte masked
    /* verilator lint_off UNUSEDSIGNAL */  // ca_full[15:3] are reserved modifier bits (Table 9)
    wire [47:0] ca_full  = {ca_q, word};
    /* verilator lint_on UNUSEDSIGNAL */
    wire [26:0] ca_wa    = {ca_full[39:16], ca_full[2:0]};   // word address A26..A0
    wire [AW:0] a_full   = {sp, addr};
    wire [LB-1:0] bk     = addr[LB-1:0];                     // bank of the current data word
    wire [SW-1:0] line_q = SW'(8) << lsel_q;                 // CRC line length in words
    wire        slot     = crc_on && (seg_pos == line_q);
    wire        emit     = (st == S_LAT && lat_cnt == LCW'(1) && rd) || st == S_RD;
    wire        take     = st == S_WR && !slot;
    wire        seg_end  = st == S_WR && slot;
    wire        crc_ok   = (word == crc_q);
    wire        commit   = seg_end && crc_ok && ca_ok;
    wire        set_ca   = st == S_CACRC && !crc_ok;
    wire        set_data = seg_end && !crc_ok;
    wire [LCW-1:0] lat_load = LCW'(lat_2x ? 2*LAT_CYCLES : LAT_CYCLES);

    // 1S
    wire [31:0] s_sh     = {ca_q[30:0], rise_q[0]};
    wire        s_cmd    = st == S1_CA && bcnt == 5'd7;     // command byte complete
    wire        s_ca_end = st == S1_CA && bcnt == 5'd31;    // command + 3-byte address complete
    wire [23:0] s_addr   = s_ca_end ? s_sh[23:0]  : baddr;
    wire [7:0]  s_cmd_b  = s_sh[31:24];                     // command byte, valid at s_ca_end
    wire        s_sfdp   = s_ca_end ? s_cmd_b == OP_SFDP : sfdp_q;
    wire        s_emit   = (s_ca_end && s_cmd_b == OP_READ) || (st == S1_DUMMY && lat_cnt == LCW'(1))
                           || st == S1_RD;
    wire        s_wbyte  = st == S1_WR && bcnt[2:0] == 3'd7;
    wire        set_wel  = s_cmd && s_sh[7:0] == OP_WREN;
    wire        clr_wel  = s_ca_end && s_cmd_b == OP_WRVR;

    logic [15:0] rd_word, crc_nx, s_mw;
    logic [7:0]  s_rbyte;
    always_comb begin
        rd_word = (a_full == CFG_A) ? {11'd0, cfg} : (a_full == STAT_A) ? {13'd0, status} : mem[a_full];
        s_mw    = mem[{1'b0, s_addr[AW:1]}];
        if (s_sfdp)          s_rbyte = (s_addr[23:7] == '0) ? sfdp_byte(s_addr[6:0]) : 8'hFF;
        else                 s_rbyte = s_addr[0] ? s_mw[7:0] : s_mw[15:8];
    end

    xspi_crc16 u_crc (.crc_i(crc_q), .data_i(emit ? rd_word : word), .crc_o(crc_nx));

    // Write ports, one per bank: the CRC line on commit, the current word when CRC is off, or a
    // 1S byte. Port i only ever writes words whose address bits [5:0] equal i.
    logic          wp_en [ML];
    logic [HW:0]   wp_r  [ML];     // {AS, row}
    logic [AW:0]   wp_a  [ML];
    logic [15:0]   wp_d  [ML];
    logic [1:0]    wp_m  [ML];
    always_comb begin
        for (int i = 0; i < ML; i++) begin
            wp_en[i] = commit && buf_v[i];
            wp_r[i]  = {sp, buf_h[i]};
            wp_d[i]  = buf_w[i];
            wp_m[i]  = buf_m[i];
            if (take && !crc_on && bk == LB'(i)) begin
                wp_en[i] = 1'b1;
                wp_r[i]  = a_full[AW:LB];
                wp_d[i]  = word;
                wp_m[i]  = mask;
            end
            if (s_wbyte && baddr[LB:1] == LB'(i)) begin
                wp_en[i] = we_ok;
                wp_r[i]  = {1'b1, baddr[AW:LB+1]};
                wp_d[i]  = {2{s_sh[7:0]}};
                wp_m[i]  = baddr[0] ? 2'b10 : 2'b01;
            end
            wp_a[i] = {wp_r[i], LB'(i)};
        end
    end

    // Enter Default Protocol Mode: watch the first word of each 8D register write.
    wire w0_evt   = (take && !crc_on) || seg_end;
    wire dep_ev   = first_q && w0_evt && wp_en[fslot] && wp_m[fslot] == 2'b00;
    wire dep_m1   = dep_a_q[0] && wp_d[fslot] == 16'h00AA;
    wire dep_m2   = dep_a_q[1] && wp_d[fslot] == 16'h0055;
    wire dep_m3   = dep_a_q[0] && wp_d[fslot] == 16'h00F5;
    wire dep_exit = dep_ev && dep_seq == 2'd2 && dep_m3;

    logic [15:0] cfg_w, stat_w;    // register writes as whole words; only the implemented bits are kept
    logic [4:0]  cfg_nx;
    logic [2:0]  stat_clr;
    always_comb begin
        cfg_w  = {11'd0, cfg};
        stat_w = '0;
        for (int i = 0; i < ML; i++) if (wp_en[i]) begin
            if (wp_a[i] == CFG_A)  cfg_w  = merge(cfg_w, wp_d[i], wp_m[i]);
            if (wp_a[i] == STAT_A) stat_w = stat_w | merge(16'h0000, wp_d[i], wp_m[i]);
        end
        cfg_nx   = {cfg_w[4] && !dep_exit, cfg_w[3:0]};
        stat_clr = stat_w[2:0];
    end

    // ------------------------------------------------------------------ pins
    assign io_o  = s_drive_q ? {6'd0, sbit_q, 1'b0}      // 1S: data out on IO[1]
                 : ck ? out_q[15:8] : out_q[7:0];         // 8D ODDR: rise byte while CK HIGH
    assign io_oe = {6'd0, s_drive_q, 1'b0} | {8{rd_drive_q}};
    assign ds_o  = rd_drive_q ? ck : lat_2x;
    assign ds_oe = !cs_n && (rd_drive_q || (cfg[4] && (st == S_CA || st == S_CACRC)));
    assign int_n = !(status[0] && !cfg[3]);

    // ------------------------------------------------------------------ CK rising edge
    always_ff @(posedge ck or posedge txn_rst)
        if (txn_rst) begin
            rise_q <= '0; rise_m_q <= 1'b0; out_q <= '0; rd_drive_q <= 1'b0;
        end else begin
            rise_q     <= io_i;
            rise_m_q   <= ds_i;
            out_q      <= nxt_q;
            rd_drive_q <= (st == S_RD);
        end

    // ------------------------------------------------------------------ CK falling edge: protocol FSM
    always_ff @(negedge ck or posedge txn_rst) begin
        if (txn_rst) begin
            st <= S_CA; ca_q <= '0; ca_cnt <= '0; bcnt <= '0; obit <= '0; lat_cnt <= '0;
            crc_q <= 16'hFFFF; {crc_on, rd, sp, wrap, bad_cmd} <= '0; ca_ok <= 1'b1; lsel_q <= '0;
            addr <= '0; fslot <= '0; seg_pos <= '0; nxt_q <= '0; sfdp_q <= 1'b0; baddr <= '0; obyte <= '0;
            {sbit_q, s_drive_q, we_ok} <= '0; first_q <= 1'b1; dep_a_q <= '0;
        end else begin
            case (st)
                S_CA: if (!cfg[4]) begin            // 1S-1S-1S: first command bit
                    ca_q <= s_sh;
                    bcnt <= 5'd1;
                    st   <= S1_CA;
                end else begin                      // 8D-8D-8D: command/modifier words
                    crc_q  <= crc_nx;
                    ca_q   <= {ca_q[15:0], word};
                    ca_cnt <= ca_cnt + 1'b1;
                    if (ca_cnt == 2'd0) begin
                        crc_on <= cfg[0];
                        lsel_q <= cfg[2:1];
                    end
                    if (ca_cnt == 2'd2) begin
                        rd      <= ca_full[47];                          // R/W#
                        sp      <= ca_full[46];                          // AS
                        wrap    <= !ca_full[45];                         // burst type 0 = wrapped
                        addr    <= AW'(ca_wa);                           // modifier bits 15..3 reserved
                        fslot   <= LB'(ca_wa);
                        dep_a_q <= {2{ca_full[46] && !ca_full[47]}} & {ca_wa == 27'h2AA, ca_wa == 27'h555};
                        bad_cmd <= ca_full[44:40] != 5'b11111;
                        if (crc_on)                           st <= S_CACRC;   // check CA CRC first
                        else if (ca_full[44:40] != 5'b11111) st <= S_IGN;
                        else if (!ca_full[47] && ca_full[46] && reg_wr_lat0) st <= S_WR;
                        else begin
                            lat_cnt <= lat_load;
                            st      <= S_LAT;
                        end
                    end
                end
                S_CACRC: begin   // a bad CA CRC is flagged even if the command field looks invalid
                    ca_ok   <= crc_ok;
                    crc_q   <= 16'hFFFF;
                    lat_cnt <= lat_load;
                    st      <= (bad_cmd && crc_ok) ? S_IGN : (!rd && sp && reg_wr_lat0) ? S_WR : S_LAT;
                end
                S_LAT: begin
                    lat_cnt <= lat_cnt - 1'b1;
                    if (lat_cnt == LCW'(1)) st <= rd ? S_RD : S_WR;
                end
                S1_CA: begin
                    ca_q <= s_sh;
                    bcnt <= bcnt + 1'b1;
                    if (s_cmd && s_sh[7:0] != OP_READ && s_sh[7:0] != OP_SFDP && s_sh[7:0] != OP_WRVR) st <= S_IGN;
                    if (s_ca_end) begin
                        sfdp_q <= s_cmd_b == OP_SFDP;
                        baddr <= s_addr;
                        case (s_cmd_b)
                            OP_SFDP: begin lat_cnt <= LCW'(SFDP_DUMMY); st <= S1_DUMMY; end
                            OP_READ: st <= S1_RD;
                            default: begin we_ok <= wel; st <= S1_WR; end   // OP_WRVR
                        endcase
                    end
                end
                S1_DUMMY: begin
                    lat_cnt <= lat_cnt - 1'b1;
                    if (lat_cnt == LCW'(1)) st <= S1_RD;
                end
                S1_WR: begin
                    ca_q <= s_sh;
                    bcnt <= bcnt + 1'b1;
                    if (s_wbyte) baddr <= baddr + 1'b1;
                end
                default: ;  // S_WR, S_RD, S1_RD, S_IGN: data handled below
            endcase

            // 8D data words and CRC slots
            if (emit || st == S_WR) begin
                if (slot) begin
                    crc_q   <= 16'hFFFF;
                    seg_pos <= '0;
                    if (emit) nxt_q <= crc_q ^ {15'd0, !ca_ok};   // corrupt CRC after a CA error
                end else begin
                    crc_q   <= crc_nx;
                    seg_pos <= seg_pos + 1'b1;
                    addr    <= next_addr(addr, wrap);
                    if (emit) nxt_q <= rd_word;
                end
            end
            if (w0_evt) first_q <= 1'b0;

            // 1S read data, MSB first on IO[1]
            if (s_emit) begin
                s_drive_q <= 1'b1;
                obit      <= obit + 1'b1;
                if (obit == 3'd0) begin
                    sbit_q <= s_rbyte[7];
                    obyte  <= s_rbyte[6:0];
                    baddr  <= s_addr + 1'b1;
                end else begin
                    sbit_q <= obyte[6];
                    obyte  <= {obyte[5:0], 1'b0};
                end
            end
        end
    end

    // ------------------------------------------------------------------ storage (CK falling edge)
    // A wrapped burst longer than its group revisits addresses inside one CRC line: a revisited
    // bank slot merges the new word, so the line commit matches writing the words in order.
    always_ff @(negedge ck)
        if (take && crc_on) begin
            buf_w[bk] <= buf_v[bk] ? merge(buf_w[bk], word, mask) : word;
            buf_m[bk] <= buf_v[bk] ? buf_m[bk] & mask : mask;
            buf_h[bk] <= addr[AW-1:LB];
        end

    always_ff @(negedge ck or posedge txn_rst)
        if (txn_rst)              buf_v     <= '0;
        else if (seg_end)         buf_v     <= '0;
        else if (take && crc_on)  buf_v[bk] <= 1'b1;

    // Byte-enable writes: no read-modify-write, one write port per bank.
    always_ff @(negedge ck)
        for (int i = 0; i < ML; i++) if (wp_en[i]) begin
            if (!wp_m[i][1]) mem[{wp_r[i], LB'(i)}][15:8] <= wp_d[i][15:8];
            if (!wp_m[i][0]) mem[{wp_r[i], LB'(i)}][7:0]  <= wp_d[i][7:0];
        end

    always_ff @(negedge ck or negedge rst_n)
        if (!rst_n) begin
            cfg     <= {DEFAULT_8D, 4'd0};   // CRC off, 16-byte lines
            status  <= '0;
            wel     <= 1'b0;
            dep_seq <= '0;
        end else begin
            cfg     <= cfg_nx;
            status  <= (status & ~stat_clr) | {set_data, set_ca, set_ca | set_data};
            wel     <= set_wel | (wel & !clr_wel);
            if (dep_ev) dep_seq <= dep_exit                     ? 2'd0
                                 : (dep_seq == 2'd1 && dep_m2) ? 2'd2
                                 : dep_m1                       ? 2'd1 : 2'd0;
        end

    if (WRAP_WORDS > 8 || (1 << WB) != WRAP_WORDS) begin : g_bad_params
        $error("WRAP_WORDS must be a power of two no larger than the shortest CRC line (8 words)");
    end
    if (AW <= LB) begin : g_bad_aw
        $error("AW must be at least 7: a 64-word CRC line needs 64 distinct banks plus a row");
    end

endmodule

`default_nettype wire
