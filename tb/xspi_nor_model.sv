`timescale 1ns/1ps
`default_nettype none

// Behavioural model of the Infineon SEMPER S26HS01GT HyperBus NOR (Profile 2.0 CA frames,
// interface CRC32 with readback). Testbench only.
//
// Confirmed from the S26HS512T/01GT datasheet (sections 4.3, tables 2, 9, 33, 36):
//   CA: [47] R/W#, [46] register space, [45] linear burst, address bits above, [2:0] word in
//   the half page. STR1V: [0] RDYBSY, [1] WRPGEN, [5] ERSERR, [6] PRGERR. CFR1V[7:4] = read
//   latency. Interface CRC32 = 1EDC6F41h over command, address and data while CS# is LOW,
//   accumulated across transactions, reset to FFFFFFFFh by power-on and by reading it.
// PLACEHOLDERS until the datasheet transaction table (Table 120) is copied in; all of them live
// here and in the testbench firmware (xspi_tb_pkg NOR_*), not in the controller:
//   - SPI-mode ID bytes, the SPI -> HyperBus switch (WRARG 71h to NOR_REG_IFMODE bit 0),
//   - HyperBus register-space word map (NOR_RA_*), the CFR1V latency encoding (code + 5),
//   - legacy unlock sequences for WREN/program/buffer program/erase and 71h clear status,
//   - zero latency for HyperBus writes, CRC32 bit order and final XOR (parameters),
//   - whether the readback transaction's own CA is in the returned value (knob rb_cmd).
// Sizes and times are scaled down: 64K words, 1K-word sectors, 256-word program buffer (real).
//
// SPI (1S) commands: 9Fh ID (no dummy), 5Ah SFDP (3 address bytes, 8 dummy), 06h WREN,
//   05h RDSR1, 71h WRARG (4 address bytes + 1 data byte, needs WRPGEN).
// HyperBus (8D): memory reads (linear, or wrapped in 8-word groups) with CFR1V latency;
// register-space reads/writes; memory-space single-word command writes:
//   555h=AAh, 2AAh=55h, then 555h=06h (WREN) | 555h=04h (WRDI) | 555h=A0h, PA=data (word program)
//     | SA=25h, SA=count-1, data words in one 256-word page, SA=29h (buffer program)
//     | 555h=80h, 555h=AAh, 2AAh=55h, SA=30h (sector erase);  555h=71h alone clears errors.
// Program clears bits only; programs and erases need WRPGEN and clear it. A sector in
// bad_sector fails (PRGERR/ERSERR). Buffer overflow or a load outside the page aborts with
// PRGERR. While busy, memory-space writes are ignored.
module xspi_nor_model import xspi_tb_pkg::*; #(
    parameter bit          CRC32_REFLECT = 1'b0,
    parameter logic [31:0] CRC32_XOROUT  = 32'h0,
    parameter int          AW     = 16,       // words = 2**AW (scaled; real 64M words)
    parameter int          SECT   = 1024,     // words per sector (scaled; real 128K words)
    parameter int          T_WORD = 2000,     // ns, word program (placeholder)
    parameter int          T_BUF  = 6000,     // ns, buffer program (placeholder)
    parameter int          T_SE   = 20000     // ns, sector erase (placeholder)
) (
    input  wire       rst_n,
    input  wire       cs_n,
    input  wire       ck,
    input  wire [7:0] io_i,
    output wire [7:0] io_o,
    output wire [7:0] io_oe,
    input  wire       ds_i,
    output wire       ds_o,
    output wire       ds_oe
);
    localparam int NW = 2**AW;

    logic [15:0] mem [NW];
    bit          bad_sector [int];       // failing sectors (word address / SECT), set by the testbench
    logic [47:0] last_mem_ca;            // CA of the last memory-space transaction (testbench check)
    logic [7:0]  cfr1v, icev;
    logic        hyper, wrpgen, prgerr, erserr;
    realtime     busy_until;
    logic [31:0] crc;
    bit          stuck_busy, mode_broken, rb_cmd;   // testbench knobs
    int          errors;
    int          seq, buf_left, buf_base, buf_sa;
    logic [15:0] bufw [256];
    bit          bufv [256];
    int          n_cmd [string];           // events by name, for coverage

    logic        drv1, bit1, drv8;
    logic [15:0] dq;
    assign io_o  = drv8 ? (ck ? dq[15:8] : dq[7:0]) : {6'd0, bit1, 1'b0};
    assign io_oe = drv8 ? 8'hFF : {6'd0, drv1, 1'b0};
    assign ds_o  = ck;
    assign ds_oe = drv8;

    initial begin
        errors = 0;
        {stuck_busy, mode_broken, rb_cmd} = '0;
        {drv1, bit1, drv8} = '0; dq = '0;
        foreach (mem[i]) mem[i] = '1;
        power_on();
    end

    function automatic void power_on();
        cfr1v = 8'hB0;               // latency code 11 -> 16 cycles (placeholder encoding)
        icev = 8'h00; hyper = 0; wrpgen = 0; prgerr = 0; erserr = 0;
        busy_until = 0; stuck_busy = 0; crc = '1; seq = 0;
    endfunction

    always @(negedge rst_n) power_on();

    function automatic void ev(input string s);
        if (n_cmd.exists(s)) n_cmd[s]++; else n_cmd[s] = 1;
    endfunction

    function automatic void bad(input string msg);
        errors++;
        $display("[%0t] NOR MODEL ERROR: %s", $time, msg);
    endfunction

    function automatic bit busy();
        return stuck_busy || $realtime < busy_until;
    endfunction

    function automatic logic [7:0] str1v();
        return {1'b0, prgerr, erserr, 3'b000, wrpgen, busy()};
    endfunction

    function automatic int latency();
        return int'(cfr1v[7:4]) + 5;
    endfunction

    // Interface CRC: one word (2 bytes) of bus traffic while enabled.
    function automatic void track(input logic [15:0] w);
        if (icev[0]) crc = crc32_word(crc, w, CRC32_REFLECT);
    endfunction

    function automatic logic [15:0] reg_rd(input int a, input logic [31:0] crc_val);
        case (a)
            NOR_RA_STR1V: return {8'h00, str1v()};
            NOR_RA_CFR1V: return {8'h00, cfr1v};
            NOR_RA_ICEV:  return {8'h00, icev};
            NOR_RA_ID:    return {NOR_ID[0], NOR_ID[1]};
            NOR_RA_ID + 1:return {NOR_ID[2], 8'h00};
            NOR_RA_CRC:   return (crc_val ^ CRC32_XOROUT) >> 16;
            NOR_RA_CRC + 1: return 16'((crc_val ^ CRC32_XOROUT));
            default:      return 16'h0000;
        endcase
    endfunction

    function automatic void reg_wr(input int a, input logic [7:0] v);
        case (a)
            NOR_RA_CFR1V: begin cfr1v = v; ev("cfr1v"); end
            NOR_RA_ICEV:  begin icev = v;  ev("icev"); end
            default: ;
        endcase
    endfunction

    // ------------------------------------------------------------------ bus helpers
    task automatic rx1(input int n, output logic [31:0] v, output bit ok);
        v = '0;
        for (int i = 0; i < n; i++) begin
            @(posedge ck or posedge cs_n);
            if (cs_n) begin ok = 0; return; end
            v = {v[30:0], io_i[0]};
        end
        ok = 1;
    endtask

    task automatic rx8(output logic [15:0] w, output logic [1:0] m, output bit ok);
        @(posedge ck or posedge cs_n);
        if (cs_n) begin ok = 0; return; end
        w[15:8] = io_i; m[1] = ds_i;
        @(negedge ck or posedge cs_n);
        if (cs_n) begin ok = 0; return; end
        w[7:0] = io_i; m[0] = ds_i;
        ok = 1;
    endtask

    task automatic tx1(input int dummy, input logic [7:0] bytes [$]);
        repeat (dummy) begin
            @(negedge ck or posedge cs_n);
            if (cs_n) return;
        end
        for (int k = 0; ; k++) begin
            logic [7:0] b = (k < bytes.size()) ? bytes[k] : 8'hFF;
            for (int i = 7; i >= 0; i--) begin
                @(negedge ck or posedge cs_n);
                if (cs_n) return;
                bit1 = b[i]; drv1 = 1;
            end
        end
    endtask

    function automatic logic [7:0] sfdp(input int a);
        logic [31:0] dw;
        case (a >> 2)
            0:  dw = 32'h5044_4653;   // "SFDP"
            1:  dw = 32'hFF00_0108;   // rev 1.8, 1 parameter header
            2:  dw = 32'h0901_0000;   // BFPT: ID FF00h, rev 1.0, 9 DWORDs
            3:  dw = 32'hFF00_0030;   //       at 30h
            12: dw = 32'hFFF3_20E5;   // BFPT DWORD 1 (placeholder)
            13: dw = NOR_DENSITY;     // BFPT DWORD 2: density in bits - 1
            default: dw = '1;
        endcase
        return dw[8*(a % 4) +: 8];
    endfunction

    // ------------------------------------------------------------------ transactions
    always @(negedge cs_n) if (rst_n === 1'b1) begin
        if (hyper) txn8(); else txn1();
        drv1 = 0; drv8 = 0;
    end

    task automatic txn1();
        logic [31:0] v, d;
        logic [7:0]  q [$];
        bit ok;
        q.delete();                        // (Verilator keeps the queue between calls otherwise)
        rx1(8, v, ok);
        if (!ok) return;
        case (v[7:0])
            8'h9F: begin ev("spi_9f"); q = '{NOR_ID[0], NOR_ID[1], NOR_ID[2]}; tx1(0, q); end
            8'h05: begin ev("spi_05"); q = '{str1v()}; tx1(0, q); end
            8'h06: begin ev("spi_06"); wrpgen = 1; end
            8'h5A: begin
                rx1(24, v, ok); if (!ok) return;
                ev("spi_5a");
                for (int i = 0; i < 256; i++) q.push_back(sfdp(int'(v[23:0]) + i));
                tx1(8, q);
            end
            8'h71: begin
                rx1(32, v, ok); if (!ok) return;
                rx1(8, d, ok);  if (!ok) return;
                if (!wrpgen) return;
                ev("spi_71");
                wrpgen = 0;
                if (v == NOR_REG_IFMODE && !mode_broken) hyper = d[0];
                if (v == NOR_REG_CFR1V) cfr1v = d[7:0];
                if (v == NOR_REG_ICEV)  icev  = d[7:0];
            end
            default: ;
        endcase
    endtask

    task automatic txn8();
        logic [15:0] w [3], d;
        logic [1:0]  m;
        logic [47:0] ca;
        logic [31:0] crc0, crc_ca;
        int          a, wa;
        bit          ok, rd, rsp, lin;
        crc0 = crc;
        for (int i = 0; i < 3; i++) begin
            rx8(w[i], m, ok);
            if (!ok) return;
            track(w[i]);
        end
        crc_ca = crc;
        ca  = {w[0], w[1], w[2]};
        rd  = ca[47]; rsp = ca[46]; lin = ca[45];
        if (ca[15:3] != '0) bad($sformatf("CA %h: reserved bits 15:3 set", ca));
        if (!rsp) last_mem_ca = ca;
        a   = int'({ca[44:16], ca[2:0]});          // word address; bits above the array are ignored
        wa  = a & (NW - 1);
        if (rd) begin
            bit is_crc = rsp && (a == NOR_RA_CRC);
            logic [31:0] crc_val = rb_cmd ? crc_ca : crc0;
            ev(rsp ? (is_crc ? "rd_crc" : "rd_reg") : "rd_mem");
            repeat (latency()) begin
                @(posedge ck or posedge cs_n);
                if (cs_n) return;
            end
            for (int k = 0; ; k++) begin
                int ad = lin ? a + k : ((a & ~7) | ((a + k) & 7));
                @(posedge ck or posedge cs_n);
                if (cs_n) break;
                dq = rsp ? reg_rd(ad, crc_val) : mem[ad & (NW - 1)];
                drv8 = 1;
                if (!is_crc) track(dq);
            end
            if (is_crc) crc = '1;                  // reading the CRC resets it
        end else begin
            for (int k = 0; ; k++) begin
                int ad = lin ? a + k : ((a & ~7) | ((a + k) & 7));
                rx8(d, m, ok);
                if (!ok) break;
                track(d);
                if (m != 2'b00) begin bad("masked byte in a NOR write"); continue; end
                if (rsp) reg_wr(ad, d[7:0]);
                else     mem_cmd(ad & (NW - 1), d);
            end
        end
    endtask

    // ------------------------------------------------------------------ command decoder
    function automatic void abort_buf();
        prgerr = 1; seq = 0; ev("buf_abort");
    endfunction

    function automatic void mem_cmd(input int a, input logic [15:0] d);
        if (busy()) begin ev("wr_busy"); return; end
        case (seq)
            0: if (a == 'h555 && d == 16'h00AA) seq = 1;
               else if (a == 'h555 && d == 16'h0071) begin prgerr = 0; erserr = 0; ev("clr"); end
            1: seq = (a == 'h2AA && d == 16'h0055) ? 2 : 0;
            2: begin
                seq = 0;
                if (a == 'h555 && d == 16'h0006) begin wrpgen = 1; ev("wren"); end
                else if (a == 'h555 && d == 16'h0004) begin wrpgen = 0; ev("wrdi"); end
                else if (a == 'h555 && d == 16'h00A0) seq = 3;
                else if (a == 'h555 && d == 16'h0080) seq = 5;
                else if (d == 16'h0025) begin buf_sa = a; seq = 4; end
            end
            3: begin seq = 0; program_word(a, d); end
            4: if (a != buf_sa)                  begin seq = 0; end
               else if (int'(d) > 255)           abort_buf();
               else begin
                   buf_left = int'(d) + 1; buf_base = -1; seq = 6;
                   foreach (bufv[i]) bufv[i] = 0;
               end
            6: if (buf_left > 0) begin                   // data words, all in one 256-word page
                   if (buf_base < 0) buf_base = a & ~255;
                   if ((a & ~255) != buf_base) abort_buf();
                   else begin bufw[a & 255] = d; bufv[a & 255] = 1; buf_left--; end
               end else if (a == buf_sa && d == 16'h0029) begin
                   seq = 0; program_buffer();
               end else
                   abort_buf();                         // more words than the count: overflow
            5: seq = (a == 'h555 && d == 16'h00AA) ? 8 : 0;
            8: seq = (a == 'h2AA && d == 16'h0055) ? 9 : 0;
            9: begin seq = 0; if (d == 16'h0030) sector_erase(a); end
            default: seq = 0;
        endcase
    endfunction

    function automatic void program_word(input int a, input logic [15:0] d);
        if (!wrpgen) begin ev("prog_no_wren"); return; end
        wrpgen = 0; prgerr = 0;
        if (bad_sector.exists(a / SECT)) begin prgerr = 1; ev("prog_fail"); end
        else begin mem[a] = mem[a] & d; ev("prog_word"); end
        busy_until = $realtime + T_WORD;
    endfunction

    function automatic void program_buffer();
        if (!wrpgen) begin ev("prog_no_wren"); return; end
        wrpgen = 0; prgerr = 0;
        if (bad_sector.exists(buf_base / SECT)) begin prgerr = 1; ev("prog_fail"); end
        else begin
            for (int i = 0; i < 256; i++) if (bufv[i]) mem[buf_base + i] = mem[buf_base + i] & bufw[i];
            ev("prog_buf");
        end
        busy_until = $realtime + T_BUF;
    endfunction

    function automatic void sector_erase(input int a);
        if (!wrpgen) begin ev("erase_no_wren"); return; end
        wrpgen = 0; erserr = 0;
        if (bad_sector.exists(a / SECT)) begin erserr = 1; ev("erase_fail"); end
        else begin
            for (int i = (a / SECT) * SECT; i < (a / SECT + 1) * SECT; i++) mem[i] = '1;
            ev("erase");
        end
        busy_until = $realtime + T_SE;
    endfunction
endmodule

`default_nettype wire
