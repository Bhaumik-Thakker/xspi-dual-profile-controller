// Generic Profile 2.0 device (testbench model): directed, negative and
// random tests, unchanged except that the controller mode now comes from its settings registers.
// Included inside module xspi_tb.

    // ------------------------------------------------------------------ scoreboard
    logic [15:0] model [2**(AW+1)];
    logic        m_wel;
    int          dep_seq;

    function automatic int idx(input bit regsp, input int a);
        return {regsp, AW'(a)};
    endfunction

    function automatic logic [15:0] merge(input logic [15:0] old, input logic [15:0] d, input logic [1:0] m);
        return {m[1] ? old[15:8] : d[15:8], m[0] ? old[7:0] : d[7:0]};
    endfunction

    function automatic logic [15:0] exp_word(input bit regsp, input int a);
        if (regsp && AW'(a) == 0) return m_cfg;
        if (regsp && AW'(a) == 1) return m_status;
        return model[idx(regsp, a)];
    endfunction

    function automatic void model_write(input bit regsp, input int a, input logic [15:0] d, input logic [1:0] m);
        if (regsp && AW'(a) == 0)      m_cfg    = merge(m_cfg, d, m) & 16'h001F;   // reserved bits read 0
        else if (regsp && AW'(a) == 1) m_status = m_status & ~merge(16'h0000, d, m);   // write 1 to clear
        else                           model[idx(regsp, a)] = merge(model[idx(regsp, a)], d, m);
    endfunction

    // Enter Default Protocol Mode tracker: first word of every committed 8D write.
    function automatic void dep_step(input bit regsp, input int a, input logic [15:0] d, input logic [1:0] m);
        bit m1, m2, m3;
        if (m != 2'b00) return;
        m1 = regsp && a == 'h555 && d == 16'h00AA;
        m2 = regsp && a == 'h2AA && d == 16'h0055;
        m3 = regsp && a == 'h555 && d == 16'h00F5;
        if (dep_seq == 2 && m3) begin
            dep_seq  = 0;
            m_cfg[4] = 1'b0;
            stim(MODE_TO_1S);
        end else
            dep_seq = (dep_seq == 1 && m2) ? 2 : m1 ? 1 : 0;
    endfunction

    function automatic int waddr(input bit wrap, input int addr, input int i);
        return wrap ? ((addr & ~7) | ((addr + i) & 7)) : addr + i;
    endfunction

    // ------------------------------------------------------------------ transaction layer
    // Generic device: settings follow the protocol mode and the target's CFG (CRC, line length).
    task automatic run(input bit sdr, input bit write, input bit regsp, input bit wrap,
                       input logic [7:0] op, input bit has_addr, input int dummy, input int addr, input int len,
                       input logic [MAX_WORDS*16-1:0] wd = '0, input logic [MAX_WORDS*2-1:0] wm = '0);
        if (verbose) $display("[%0t] run sdr=%0d wr=%0d reg=%0d wrap=%0d op=%h addr=%h len=%0d crc=%0d line=%0d lat2x=%0d inj=%0d@%0d",
                              $time, sdr, write, regsp, wrap, op, addr, len, m_cfg[0], m_cfg[2:1], lat_2x, inj_left, inj_edge);
        set_ctrl(0, mode_word(1'b1, !sdr, 1'b0, 1'b0, m_cfg[0] ? CRC16 : CRC_NONE, m_cfg[2:1], 1'b0, 1'b0, reg_wr_lat0));
        xfer(write, regsp, wrap, op, has_addr ? 3 : 0, dummy, addr, len, wd, wm, 0, '0, $urandom_range(0, 3) == 0);
        inj_left = 0;
    endtask

    task automatic check_int();
        if (int_n !== !(m_status[0] && !m_cfg[3])) fail($sformatf("INT# = %b, STATUS = %h, CFG = %h", int_n, m_status, m_cfg));
        if (!int_n) stim(INT_ASSERTED);
        if (m_status[0] && m_cfg[3]) stim(INT_MASKED);
    endtask

    // Byte window base for 8D injection: first data byte = 2 * (CA cycles + latency cycles).
    function automatic int data_edge0(input bit write = 0, input bit regsp = 0);
        return 2 * ((m_cfg[0] ? 4 : 3) + ((write && regsp && reg_wr_lat0) ? 0 : lat_2x ? 2*LAT : LAT));
    endfunction

    typedef enum int {INJ_NONE, INJ_CA, INJ_DATA, INJ_ABORT} inj_e;   // INJ_ABORT: target CS# cut short

    // Data-phase CK cycles of an 8D burst (CRC words and pads included).
    function automatic int n_xfer(input int len);
        int lw = 8 << m_cfg[2:1];
        return m_cfg[0] ? ((len + lw - 1) / lw) * (lw + 1) : len;
    endfunction

    // 8D write. INJ_CA corrupts a CA byte (write dropped), INJ_DATA a byte of CRC line `line` (that
    // line dropped), INJ_ABORT cuts the target's CS# short (only what was committed before stays).
    task automatic wr8d(input bit regsp, input bit wrap, input int addr, input int len,
                        input logic [MAX_WORDS*16-1:0] wd, input logic [MAX_WORDS*2-1:0] wm = '0,
                        input inj_e inj = INJ_NONE, input int line = 0, input int ca_byte = -1);
        int lw = 8 << m_cfg[2:1], base = data_edge0(1, regsp), cut = 0;
        bit crc = m_cfg[0];
        if (inj == INJ_ABORT) begin
            cut = base + $urandom_range(1, 2 * n_xfer(len));
            abort_edge = cut;
        end else if (inj != INJ_NONE) begin
            inj_left = 1; inj_to_ctrl = 0;
            inj_edge = (inj == INJ_CA) ? (ca_byte < 0 ? $urandom_range(0, 7) : ca_byte)
                     : base + 2 * line * (lw + 1) + $urandom_range(0, 2*lw + 1);
        end
        run(0, 1, regsp, wrap, 8'h00, 1, 0, addr, len, wd, wm);
        if (inj == INJ_CA) begin
            m_status |= 16'h0003;
            stim(INJ_CA_WR);
            check_int();
            return;
        end
        for (int i = 0; i < len; i++) begin
            bit keep = (inj == INJ_ABORT) ? (crc ? base + 2 * (i / lw + 1) * (lw + 1) <= cut : base + 2 * i + 2 <= cut)
                                          : !(inj == INJ_DATA && i / lw == line);
            if (keep) begin
                model_write(regsp, waddr(wrap, addr, i), wd[16*i +: 16], wm[2*i +: 2]);
                if (i == 0) dep_step(regsp, addr, wd[15:0], wm[1:0]);
            end
        end
        if (inj == INJ_DATA) begin
            m_status |= 16'h0005;
            stim(INJ_WR_DATA);
            if (line >= 1) stim(bin_e'(X_INJ_LINE2_16B + m_cfg[2:1]));
        end
        if (inj == INJ_ABORT) stim(NEG_ABORT_WRITE);
        check_int();
    endtask

    // 8D read and compare. INJ_DATA corrupts a read byte, INJ_CA a CA byte, INJ_ABORT cuts the
    // target's CS# short so read words go missing; each must be retried once.
    task automatic rd8d(input bit regsp, input bit wrap, input int addr, input int len,
                        input string name, input inj_e inj = INJ_NONE);
        int nx = n_xfer(len);
        cs_falls = 0;
        // Without CRC, a cut inside the last word's DS-HIGH half is undetectable: the released DS
        // falls through the pull-down and strobes a half-driven word. So CRC-off cuts stop before it.
        if (inj == INJ_ABORT)
            abort_edge = data_edge0() + $urandom_range(0, m_cfg[0] ? 2*nx - 1 : 2*nx - 2);
        else if (inj != INJ_NONE) begin
            inj_left    = 1;
            inj_to_ctrl = (inj == INJ_DATA);
            inj_edge    = (inj == INJ_CA) ? $urandom_range(0, 7) : data_edge0() + 1 + $urandom_range(0, 2*nx - 1);
        end
        run(0, 0, regsp, wrap, 8'h00, 1, 0, addr, len);
        if (inj == INJ_CA) m_status |= 16'h0003;   // set before the retried attempt reads it
        if (err) fail({name, ": err flag set"});
        for (int i = 0; i < len; i++)
            if (rd_data[16*i +: 16] !== exp_word(regsp, waddr(wrap, addr, i)))
                fail($sformatf("%s: word %0d = %h, expected %h", name, i, rd_data[16*i +: 16],
                               exp_word(regsp, waddr(wrap, addr, i))));
        if (inj == INJ_DATA && m_cfg[0] && (inj_edge - 1 - data_edge0()) / (2 * ((8 << m_cfg[2:1]) + 1)) >= 1)
            stim(bin_e'(X_INJ_LINE2_16B + m_cfg[2:1]));
        if (inj != INJ_NONE && lat_2x) stim(X_2X_RETRY);
        if (inj != INJ_NONE) begin
            if (cs_falls != 2) fail($sformatf("%s: expected 2 attempts, saw %0d", name, cs_falls));
            case (inj)
                INJ_CA:   stim(INJ_CA_RD);
                INJ_DATA: stim(INJ_RD_DATA);
                default:  stim(NEG_ABORT_READ);
            endcase
            stim(RETRY_RECOVERED);
        end
        check_int();
    endtask

    // Persistent read data corruption (CRC on): every attempt fails, err with code 1.
    task automatic exhaust(input int addr, input int len, input string name);
        cs_falls = 0;
        inj_left = 100; inj_to_ctrl = 1; inj_edge = data_edge0() + 1;
        run(0, 0, 0, 0, 8'h00, 1, 0, addr, len);
        if (!err || err_code != 2'd1) fail($sformatf("%s: err = %b, code %0d after persistent read errors", name, err, err_code));
        if (cs_falls != MAX_RETRY + 1) fail($sformatf("%s: expected %0d attempts, saw %0d", name, MAX_RETRY + 1, cs_falls));
        stim(RETRY_EXHAUSTED);
    endtask

    // 8D command with a broken bits 4:0 field (CRC off): the target must ignore it. A read then
    // gets no DS strobes, times out on every attempt and reports err.
    task automatic bad_cmd_8d(input bit write);
        cs_falls = 0;
        inj_left = 100; inj_to_ctrl = 0; inj_edge = 0;   // IO[0] of the command byte = bit 40
        run(0, write, 0, 0, 8'h00, 1, 0, 'h1230, 4, rand_data());
        if (!write) stim(RETRY_EXHAUSTED);
        if (write ? (err || cs_falls != 1) : (!err || err_code != 2'd1 || cs_falls != MAX_RETRY + 1))
            fail($sformatf("bad 8D command (%s): err = %b after %0d attempts", write ? "write" : "read", err, cs_falls));
        stim(NEG_8D_BAD_CMD);
        rd8d(0, 0, 'h1230, 4, "bad 8D command left memory unchanged");
    endtask

    // Unsupported 1S opcode, with or without address, dummy cycles and data: the target must not
    // drive (monitor), must not change state (scoreboard), and WEL must stay as it was.
    task automatic s1_bad_op();
        logic [7:0] ops [8] = '{8'h9F, 8'h05, 8'h02, 8'h20, 8'h0B, 8'hFF, 8'h66, 8'hC7};
        run(1, $urandom_range(0, 1), 0, 0, ops[$urandom_range(0, 7)], $urandom_range(0, 1), $urandom_range(0, 31),
            $urandom & 24'hFF_FFFF, $urandom_range(0, 16), rand_data());
        if (u_gen.wel !== m_wel) fail("unsupported 1S opcode changed WEL");
    endtask

    // Reset while idle: back to 1S, CFG/STATUS/WEL cleared, memory kept.
    task automatic reset_dut();
        @(negedge clk);
        rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        ctrl_reset_values();
        m_cfg = '0; m_status = '0; m_wel = 0; dep_seq = 0;
        stim(NEG_RESET_MIDRUN);
        check_int();
    endtask

    // 8D CFG write (keeps OCTAL = 1); the controller follows the new CRC settings from the next request.
    task automatic set_cfg(input bit crc, input logic [1:0] line, input bit imask);
        wr8d(1, 0, 0, 1, 16'(5'b10000 | {imask, line, crc}));
    endtask

    // 1S operations
    task automatic s1_wren();
        run(1, 1, 0, 0, OP_WREN, 0, 0, 0, 0);
        m_wel = 1;
    endtask

    task automatic s1_wrvr(input int baddr, input int n, input logic [MAX_WORDS*16-1:0] bytes);
        run(1, 1, 0, 0, OP_WRVR, 1, 0, baddr, n, bytes);
        if (!m_wel) stim(WRVR_NO_WEL);
        else for (int i = 0; i < n; i++) begin
            int b = baddr + i;
            model_write(1, b >> 1, {2{bytes[8*i +: 8]}}, b[0] ? 2'b10 : 2'b01);
        end
        m_wel = 0;
        check_int();
    endtask

    task automatic s1_read(input logic [7:0] op, input int baddr, input int n, input string name);
        logic [7:0] e;
        run(1, 0, 0, 0, op, 1, op == OP_SFDP ? 8 : 0, baddr, n);
        for (int i = 0; i < n; i++) begin
            logic [15:0] w = model[idx(0, (baddr + i) >> 1)];
            e = (op == OP_SFDP) ? sfdp_ref(baddr + i) : ((baddr + i) % 2 ? w[7:0] : w[15:8]);
            if (rd_data[8*i +: 8] !== e)
                fail($sformatf("%s: byte %0d (addr %h) = %h, expected %h", name, i, baddr + i, rd_data[8*i +: 8], e));
        end
    endtask

    // Mode switches
    task automatic enter_8d(input bit crc, input logic [1:0] line, input bit imask);
        s1_wren();
        s1_wrvr(1, 1, 16'(5'b10000 | {imask, line, crc}));   // CFG low byte
        stim(MODE_TO_8D);
    endtask

    task automatic exit_8d(input bit broken);
        if (broken) begin   // a different write between the steps restarts the sequence
            wr8d(1, 0, 'h555, 1, 16'h00AA);
            wr8d(1, 0, 'h2AA, 1, 16'h0056);
            stim(DEP_BROKEN);
            if (!m_cfg[4]) fail("broken sequence left 8D mode");
        end
        wr8d(1, 0, 'h555, 1, 16'h00AA);
        wr8d(1, 0, 'h2AA, 1, 16'h0055);
        wr8d(1, 0, 'h555, 1, 16'h00F5);
        if (m_cfg[4]) fail("model still in 8D after the sequence");
    endtask

    // ------------------------------------------------------------------ directed tests
    task automatic gen_directed();
        // D1. Reset protocol is 1S-1S-1S: read the whole SFDP space, plus past its end.
        s1_read(OP_SFDP, 0, 2*MAX_WORDS, "D1 SFDP 00h-7Fh");
        s1_read(OP_SFDP, 'h7C, 8, "D1 SFDP past the end");

        // D2. 1S 03h Read of memory space, odd start address.
        s1_read(OP_READ, 'h21, 17, "D2 1S read");

        // D3. 81h needs WREN: ignored without it (bytes 24h-27h), written with it (bytes 20h-23h).
        s1_wrvr('h24, 4, 32'hDDCCBBAA);
        s1_wren();
        s1_wrvr('h20, 4, 32'h44332211);
        if (m_wel !== 0 || u_gen.wel !== 0) fail("D3: WEL not cleared by 81h");

        // D4. 1S -> 8D, then read CFG and the bytes written in D3 over 8D.
        enter_8d(0, 2'b00, 0);
        rd8d(1, 0, 0, 1, "D4 CFG after entering 8D");
        rd8d(1, 0, 'h10, 4, "D4 registers written in 1S");

        // D5. CRC off, 1x: register linear write/read; check the stored byte order.
        wr8d(1, 0, 8, 8, pattern(1));
        if (u_gen.mem[idx(1, 8)] !== 16'(pattern(1))) fail("D5: target stored word 0 with the wrong byte order");
        rd8d(1, 0, 8, 8, "D5 reg linear, CRC off, 1x");

        // D6. CRC off, 2x: memory write with byte masks.
        lat_2x = 1;
        wr8d(0, 0, 'h40, 5, pattern(2), 10'b10_01_00_11_00);
        rd8d(0, 0, 'h40, 5, "D6 mem byte-masked write, 2x");

        // D7. CRC on (16-byte lines): CFG readback with CRC, two lines at 2x, padded partial line, wrap.
        lat_2x = 0;
        set_cfg(1, 2'b00, 0);
        rd8d(1, 0, 0, 1, "D7 CFG readback with CRC on");
        lat_2x = 1;
        wr8d(0, 0, 'h80, 16, pattern(3));
        rd8d(0, 0, 'h80, 16, "D7 CRC on, 2 lines, 2x");
        lat_2x = 0;
        wr8d(0, 0, 'h80, 3, pattern(4));
        rd8d(0, 0, 'h80, 8, "D7 padded partial line");
        wr8d(0, 0, 'hA0, 8, pattern(5));
        rd8d(0, 1, 'hA3, 8, "D7 wrapped read");

        // D8. Read retry: one corrupted read byte, then persistent corruption until err.
        rd8d(0, 0, 'h80, 8, "D8 read retry", INJ_DATA);
        exhaust('h80, 8, "D8");

        // D9. CA CRC error on a write: dropped, STATUS = 3, INT# LOW; then write-1-to-clear.
        wr8d(0, 0, 'hA0, 8, pattern(9), '0, INJ_CA, 0, 6);   // high byte of the CA CRC word
        rd8d(1, 0, 1, 1, "D9 STATUS after CA CRC error");
        rd8d(0, 0, 'hA0, 8, "D9 write was not committed");
        wr8d(1, 0, 1, 1, 16'h0007);
        stim(STATUS_W1C);
        rd8d(1, 0, 1, 1, "D9 STATUS cleared");

        // D10. CA CRC error on a read: target corrupts its data CRC, controller retries.
        rd8d(0, 0, 'h80, 8, "D10 read after CA CRC error", INJ_CA);
        wr8d(1, 0, 1, 1, 16'h0007);

        // D11. Every CRC line length; a data error in line 1 drops only that line.
        for (int l = 0; l < 4; l++) begin
            set_cfg(1, 2'(l), l == 3);   // IMASK on for the last one
            wr8d(0, 0, 'h00, MAX_WORDS, pattern(10 + l));
            rd8d(0, 0, 'h00, MAX_WORDS, $sformatf("D11 %0d-byte lines", 16 << l));
            if (l < 3) begin   // 128-byte lines: one line in MAX_WORDS, no line 1
                wr8d(0, 0, 'h00, MAX_WORDS, pattern(20 + l), '0, INJ_DATA, 1);
                rd8d(0, 0, 'h00, MAX_WORDS, $sformatf("D11 %0d-byte lines, line 1 dropped", 16 << l));
            end
        end
        // D11b. CRC on, a wrapped write with some bytes masked.
        wr8d(0, 1, 'h43, 8, pattern(30), 16'h0C21);
        rd8d(0, 1, 'h43, 8, "D11b wrapped masked write");
        wr8d(1, 0, 1, 1, 16'h0007);

        // D12. Enter Default Protocol Mode (broken attempt first), SFDP in 1S, back to 8D.
        set_cfg(1, 2'b00, 0);
        exit_8d(1);
        s1_read(OP_SFDP, 0, 16, "D12 SFDP after returning to 1S");
        enter_8d(1, 2'b01, 0);
        rd8d(1, 0, 0, 2, "D12 CFG/STATUS after re-entering 8D");
    endtask

    // ------------------------------------------------------------------ negative tests
    task automatic gen_negative();
        // N1. Reserved CFG/STATUS bits ignore writes and read 0.
        wr8d(1, 0, 0, 1, 16'hFFE0 | m_cfg);
        wr8d(1, 0, 1, 1, 16'hFFF8);
        rd8d(1, 0, 0, 2, "N1 reserved register bits");
        stim(NEG_RESERVED_BITS);

        // N2. Target CS# cut short mid-burst, with CRC on and off: a write keeps only what was
        //     committed, a read is retried after the controller's timeout.
        for (int k = 0; k < 2; k++) begin
            for (int j = 0; j < 3; j++) begin
                wr8d(0, 0, 'h100 + 64*j, 40, rand_data(), '0, INJ_ABORT);
                rd8d(0, 0, 'h100 + 64*j, 40, "N2 after a cut-short write");
                rd8d(0, 0, 'h100 + 64*j, 40, "N2 cut-short read", INJ_ABORT);
            end
            set_cfg(0, 2'b00, 0);
        end

        // N3. Broken 8D command field (CRC off): ignored on write and read.
        bad_cmd_8d(1);
        bad_cmd_8d(0);

        // N4. Reset mid-run with STATUS set and INT# LOW: back to 1S with everything cleared.
        set_cfg(1, 2'b00, 0);
        wr8d(0, 0, 'h20, 4, rand_data(), '0, INJ_CA);
        reset_dut();
        if (int_n !== 1'b1) fail("N4: INT# still LOW after reset");

        // N5. Unsupported 1S opcodes are ignored; SFDP above the table reads FFh.
        repeat (12) s1_bad_op();
        s1_read(OP_SFDP, 'h80, 16, "N5 SFDP 80h");
        s1_read(OP_SFDP, 'h1000, 8, "N5 SFDP 1000h");
        s1_read(OP_SFDP, 'hFF_FFE0, 32, "N5 SFDP top of the address space");

        // N6. WEL survives other commands until a write uses it.
        s1_wren();
        s1_read(OP_READ, 'h10, 4, "N6 read between WREN and 81h");
        s1_bad_op();
        if (u_gen.wel !== 1'b1) fail("N6: WEL lost before the write");
        stim(NEG_WEL_KEPT);
        s1_wrvr('h30, 2, 16'hBEEF);

        // N7. 1S write of the reserved CFG byte; then back to 8D and read it.
        s1_wren();
        s1_wrvr(0, 1, 8'hFF);
        enter_8d(1, 2'b10, 0);
        rd8d(1, 0, 0, 2, "N7 CFG after a reserved-byte write");
        rd8d(1, 0, 'h18, 1, "N6 register written after WEL was kept");
    endtask

    // ------------------------------------------------------------------ constrained-random operations
    task automatic gen_random_op();
        lat_2x = $urandom_range(0, 1);
        reg_wr_lat0 = $urandom_range(0, 3) == 0;
        rand_cstime();
        if (m_cfg[4]) begin : op_8d
            bit crc = m_cfg[0];
            int r = $urandom_range(0, 99), len = rand_len(), lw = 8 << m_cfg[2:1];
            bit regsp = $urandom_range(0, 3) == 0, wrap = $urandom_range(0, 3) == 0;
            int addr = regsp ? $urandom_range(8, NA - len) : $urandom;
            addr &= 27'h7FF_FFFF;
            if (r < 27)      wr8d(regsp, wrap, addr, len, rand_data(), rand_mask(len));
            else if (r < 54) rd8d(regsp, wrap, regsp ? $urandom_range(0, NA - len) : addr, len, "random read");
            else if (r < 61) rd8d(regsp, wrap, addr, len, "random read, data error", crc ? INJ_DATA : INJ_NONE);
            else if (r < 65) rd8d(regsp, wrap, addr, len, "random read, CA error", crc ? INJ_CA : INJ_NONE);
            else if (r < 69) wr8d(regsp, wrap, addr, len, rand_data(), rand_mask(len), crc ? INJ_CA : INJ_NONE);
            else if (r < 75) wr8d(regsp, wrap, addr, len, rand_data(), rand_mask(len),
                                  crc ? INJ_DATA : INJ_NONE, $urandom_range(0, (len - 1) / lw));
            else if (r < 78) rd8d(regsp, wrap, addr, len, "random read, CS# cut short", INJ_ABORT);
            else if (r < 81) wr8d(regsp, wrap, addr, len, rand_data(), rand_mask(len), INJ_ABORT);
            else if (r < 83) begin if (!crc) bad_cmd_8d($urandom_range(0, 1)); end
            else if (r < 89) set_cfg($urandom_range(0, 1), 2'($urandom_range(0, 3)), $urandom_range(0, 1));
            else if (r < 92) begin wr8d(1, 0, 1, 1, 16'h0007); stim(STATUS_W1C); end
            else if (r < 93) begin if (crc) exhaust(addr, len, "random exhaust"); else bad_cmd_8d(0); end
            else if (r < 95) reset_dut();
            else             exit_8d($urandom_range(0, 1));
        end else begin : op_1s
            int r = $urandom_range(0, 99);
            int n = $urandom_range(0, 3) == 0 ? $urandom_range(41, 2*MAX_WORDS) : $urandom_range(1, 40);
            bit hi = $urandom_range(0, 3) == 0;   // use the upper address bits too
            if (r < 22)      s1_read(OP_SFDP, hi ? $urandom_range(0, 'hFF_FFFF - n) : $urandom_range(0, 'h90), n, "random SFDP read");
            else if (r < 44) s1_read(OP_READ, hi ? $urandom_range(0, 'hFF_FFFF - n) : $urandom_range(0, 2*NA - n), n, "random 03h read");
            else if (r < 56) s1_wren();
            else if (r < 72) s1_wrvr((hi ? $urandom & 24'hFF_FE00 : 0) | $urandom_range(16, 2*NA - n), n, rand_data());
            else if (r < 80) s1_bad_op();
            else if (r < 82) reset_dut();
            else             enter_8d($urandom_range(0, 1), 2'($urandom_range(0, 3)), $urandom_range(0, 1));
        end
    endtask

