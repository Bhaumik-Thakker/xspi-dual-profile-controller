// SEMPER HyperBus NOR: firmware layer, scoreboard, directed, negative and random tests.
// Command sequences and register addresses are placeholders (see xspi_nor_model.sv), kept here
// and in the model only. Included inside module xspi_tb.

`ifdef XSPI_NOR
    localparam int RNW = 2**16;                // model array words

    bit          r_hyper, r_crc32, r_rb_cmd;   // what the firmware believes
    int          r_lat;                        // HyperBus read latency (CFR1V code + 5)
    logic [15:0] sb_nor [int];                 // scoreboard: expected array (absent = FFFFh)
    bit          sb_r_wrpgen, sb_prgerr, sb_erserr;
    bit          sb_r_bad [int];               // failing sectors

    function automatic logic [15:0] sb_nw(input int a);
        a = a & (RNW - 1);
        return sb_nor.exists(a) ? sb_nor[a] : 16'hFFFF;
    endfunction

    function automatic void nor_sb_power_on();
        r_hyper = 0; r_crc32 = 0; r_rb_cmd = 0; r_lat = 16;
        sb_r_wrpgen = 0; sb_prgerr = 0; sb_erserr = 0;
    endfunction

    task automatic nor_settings();
        set_ctrl(0, r_hyper ? mode_word(1'b1, 1'b1, 1'b0, 1'b1, r_crc32 ? CRC32 : CRC_NONE, 2'b00, r_rb_cmd, 1'b1)
                            : mode_word(1'b1, 1'b0, 1'b0, 1'b0, CRC_NONE, 2'b00, 1'b0, 1'b0));
        set_ctrl(1, timing_word(r_lat, 8, c_set[1][31:16]));
        set_ctrl(2, NOR_RA_CRC);
    endtask

    // One HyperBus transaction. expect_err: 0 none, else the expected err_code.
    task automatic hb(input bit write, input bit regsp, input bit wrap, input logic [31:0] addr, input int len,
                      input logic [MAX_WORDS*16-1:0] wd = '0, input bit poll = 0, input int expect_err = 0);
        nor_settings();
        xfer(write, regsp, wrap, 8'h00, 0, 0, addr, len, wd, '0, poll, 16'(NOR_SR_BUSY), $urandom_range(0, 3) == 0);
        if ((err ? int'(err_code) : 0) != expect_err)
            fail($sformatf("NOR %s %s %h: err %b code %0d, expected %0d", write ? "write" : "read",
                           regsp ? "reg" : "mem", addr, err, err_code, expect_err));
        if (r_crc32 && !err) stim(C32_MATCH);
        if (r_crc32 && r_rb_cmd) stim(C32_RB_CMD);
    endtask

    task automatic nor_cmd(input int a, input logic [15:0] d);
        hb(1, 0, 0, a, 1, d);
    endtask
    task automatic nor_unlock();
        nor_cmd('h555, 16'h00AA);
        nor_cmd('h2AA, 16'h0055);
    endtask
    task automatic nor_wren();
        nor_unlock();
        nor_cmd('h555, 16'h0006);
        sb_r_wrpgen = 1;
        stim(R_WREN);
    endtask
    task automatic nor_wrdi();
        nor_unlock();
        nor_cmd('h555, 16'h0004);
        sb_r_wrpgen = 0;
    endtask
    task automatic nor_clear();
        nor_cmd('h555, 16'h0071);
        sb_prgerr = 0; sb_erserr = 0;
    endtask

    function automatic logic [7:0] sb_str1v();
        return {1'b0, sb_prgerr, sb_erserr, 3'b000, sb_r_wrpgen, 1'b0};
    endfunction

    task automatic nor_ready(input string name);
        cs_falls = 0;
        hb(0, 1, 0, NOR_RA_STR1V, 1, '0, 1);
        if (err) begin fail({name, ": NOR busy timeout"}); return; end
        if (cs_falls > (r_crc32 ? 2 : 1)) stim(POLL_BUSY_NOR);
        if (rd_data[7:0] !== sb_str1v())
            fail($sformatf("%s: STR1V %h, expected %h", name, rd_data[7:0], sb_str1v()));
    endtask

    task automatic nor_read(input bit wrap, input int a, input int len, input string name);
        hb(0, 0, wrap, a, len);
        stim(wrap ? R_RD_WRAP : R_RD_LINEAR);
        // CA44:40: address bits 31:27 (HyperBus) or 11111b (JEDEC); the array itself ignores them
        if (u_nor.last_mem_ca[44:40] !== (c_set[0][3] ? 5'(32'(a) >> 27) : 5'b11111))
            fail($sformatf("%s: CA44:40 = %b for address %h", name, u_nor.last_mem_ca[44:40], a));
        for (int i = 0; i < len; i++) begin
            int ad = wrap ? ((a & ~7) | ((a + i) & 7)) : a + i;
            if (rd_data[16*i +: 16] !== sb_nw(ad)) begin
                fail($sformatf("%s: word %h = %h, expected %h", name, ad & (RNW - 1), rd_data[16*i +: 16], sb_nw(ad)));
                break;
            end
        end
    endtask

    function automatic void sb_program(input int a, input logic [15:0] d);
        a = a & (RNW - 1);
        if ((~sb_nw(a) & d) != 0) stim(R_PROG_AND);
        sb_nor[a] = sb_nw(a) & d;
    endfunction

    // A program or erase starts only with WRPGEN set; it then fails on a bad sector.
    function automatic void sb_start(input int sector, output bit started, output bit ok);
        started = sb_r_wrpgen;
        ok = started && !sb_r_bad.exists(sector);
        if (started) sb_r_wrpgen = 0;
    endfunction

    task automatic nor_program_word(input int a, input logic [15:0] d, input string name);
        bit st, ok;
        nor_wren();
        nor_unlock();
        nor_cmd('h555, 16'h00A0);
        nor_cmd(a, d);
        sb_start((a & (RNW - 1)) / 1024, st, ok);
        if (st) sb_prgerr = !ok;
        if (ok) sb_program(a, d);
        nor_ready(name);
    endtask

    // Buffer program of n words (1..256) from word a, within one 256-word page.
    // inj_word >= 0 flips IO[0] of byte inj_byte of that data word on its way to the device.
    task automatic nor_program_buf(input int a, input int n, input string name, input int inj_word = -1,
                                   input bit inj_hi = 0);
        int sa = a & ~255;
        bit st, ok;
        logic [15:0] d [256];
        foreach (d[i]) d[i] = 16'($urandom);
        nor_wren();
        nor_unlock();
        nor_cmd(sa, 16'h0025);
        nor_cmd(sa, 16'(n - 1));
        for (int k = 0; k < n; k += MAX_WORDS) begin
            int c = (n - k > MAX_WORDS) ? MAX_WORDS : n - k;
            logic [MAX_WORDS*16-1:0] wd;
            for (int i = 0; i < c; i++) wd[16*i +: 16] = d[k + i];
            if (inj_word >= k && inj_word < k + c) begin
                inj_left = 1; inj_to_ctrl = 0;
                inj_edge = 6 + 2 * (inj_word - k) + (inj_hi ? 0 : 1);
                hb(1, 0, 0, a + k, c, wd, 0, 2);
                inj_left = 0;
                d[inj_word] ^= inj_hi ? 16'h0100 : 16'h0001;
                stim(C32_WR_MISMATCH);
            end else
                hb(1, 0, 0, a + k, c, wd);
        end
        nor_cmd(sa, 16'h0029);
        sb_start((a & (RNW - 1)) / 1024, st, ok);
        if (st) sb_prgerr = !ok;
        if (ok) for (int i = 0; i < n; i++) sb_program(a + i, d[i]);
        nor_ready(name);
    endtask

    task automatic nor_erase(input int a, input string name);
        bit st, ok;
        nor_wren();
        nor_unlock();
        nor_cmd('h555, 16'h0080);
        nor_unlock();
        nor_cmd(a, 16'h0030);
        sb_start((a & (RNW - 1)) / 1024, st, ok);
        if (st) sb_erserr = !ok;
        if (ok) for (int i = 0; i < 1024; i++) sb_nor.delete(((a & (RNW - 1)) / 1024) * 1024 + i);
        nor_ready(name);
    endtask

    // The device uses the new latency at once, so the CRC32 readback of this very write would
    // run with the old one. Firmware turns CRC32 off for the write, then resynchronises by
    // reading the device CRC (a plain read resets it) and turns CRC32 back on.
    task automatic nor_set_latency(input int code);
        bit c = r_crc32;
        r_crc32 = 0;
        hb(1, 1, 0, NOR_RA_CFR1V, 1, 16'(code << 4));
        r_lat = code + 5;
        if (c) begin
            hb(0, 1, 0, NOR_RA_CRC, 2);
            r_crc32 = 1;
        end
    endtask

    task automatic nor_check_reg(input int ra, input logic [15:0] e, input string name);
        hb(0, 1, 0, ra, 1);
        stim(R_RD_REG);
        if (rd_data[15:0] !== e) fail($sformatf("%s: register %h = %h, expected %h", name, ra, rd_data[15:0], e));
    endtask

    // CRC32 read with one corrupted data byte toward the controller: retried once.
    task automatic nor_read_inj(input bit wrap, input int a, input int len, input string name);
        cs_falls = 0;
        inj_left = 1; inj_to_ctrl = 1;
        inj_edge = 6 + 2 * r_lat + 1 + $urandom_range(0, 2 * len - 1);
        nor_read(wrap, a, len, name);
        inj_left = 0;
        if (cs_falls != 4) fail($sformatf("%s: expected 4 CS# cycles (read, readback, retry, readback), saw %0d", name, cs_falls));
        stim(C32_RD_RETRY_OK);
        stim(RETRY_RECOVERED);
    endtask

    // The readback's CRC word is corrupted: the read is retried although its data was good.
    task automatic nor_rb_corrupt(input int a, input string name);
        cs_falls = 0;
        inj_left = 1; inj_to_ctrl = 1; inj_skip = 1;              // skip the read, hit the readback
        inj_edge = 6 + 2 * r_lat + 1 + $urandom_range(0, 3);
        nor_read(0, a, 1, name);
        inj_left = 0; inj_skip = 0;
        if (cs_falls != 4) fail($sformatf("%s: expected 4 CS# cycles, saw %0d", name, cs_falls));
        stim(C32_RB_CORRUPT);
    endtask

    task automatic nor_exhaust(input int a, input string name);
        cs_falls = 0;
        inj_left = 100; inj_to_ctrl = 1;
        inj_edge = 6 + 2 * r_lat + 1;
        hb(0, 0, 0, a, 4, '0, 0, 1);
        inj_left = 0;
        if (cs_falls != 2 * (MAX_RETRY + 1)) fail($sformatf("%s: expected %0d CS# cycles, saw %0d", name, 2 * (MAX_RETRY + 1), cs_falls));
        stim(C32_RD_EXHAUSTED);
    endtask

    task automatic nor_stuck_busy();
        int found;
        boot_e res;
        set_ctrl(1, timing_word(r_lat, 8, $urandom_range(3, 40)));
        u_nor.stuck_busy = 1;
        hb(0, 1, 0, NOR_RA_STR1V, 1, '0, 1, 3);
        if (!rd_data[0]) fail("NOR busy never clears: RDYBSY not set");
        stim(POLL_TIMEOUT_NOR);
        boot(found, res);
        if (found != DEV_NOR || res != B_OK) fail("NOR boot failed");
    endtask

    function automatic int rand_naddr();
        // a few sectors, so words are reused; sector 7 is bad
        return $urandom_range(0, 7) * 1024 + $urandom_range(0, 1023);
    endfunction

    // ------------------------------------------------------------------ directed
    task automatic nor_directed();
        // RD1. Registers after boot.
        nor_check_reg(NOR_RA_CFR1V, 16'h00B0, "RD1 CFR1V");
        nor_check_reg(NOR_RA_ICEV, 16'h0001, "RD1 ICEV");
        nor_check_reg(NOR_RA_ID, {NOR_ID[0], NOR_ID[1]}, "RD1 ID");
        // RD2. Erase a sector, word program, buffer program, read back linear and wrapped.
        nor_erase('h0400, "RD2 erase");
        nor_read(0, 'h0400, 64, "RD2 erased to FFFFh");
        nor_program_word('h0405, 16'h1234, "RD2 word program");
        nor_program_buf('h0500, 256, "RD2 full buffer program");
        nor_read(0, 'h0500, 64, "RD2 read buffer");
        nor_read(1, 'h0523, 8, "RD2 wrapped read");
        // RD3. Program only clears bits.
        nor_program_word('h0405, 16'hFF0F, "RD3 program over programmed");
        nor_read(0, 'h0400, 8, "RD3 read");
        // RD4. Latency change through CFR1V, controller follows.
        nor_set_latency(3);
        nor_read(0, 'h0500, 16, "RD4 read with 8-cycle latency");
        nor_set_latency(11);
        // RD5. CA bits 44:40 carry the address: high address bits alias on this device.
        nor_read(0, 'h0500 + (1 << 28), 8, "RD5 high address bits");
        // RD6. CRC32: read error retried, readback corrupted, write error reported.
        nor_read_inj(0, 'h0500, 32, "RD6 read error");
        nor_rb_corrupt('h0500, "RD6 readback corrupted");
        nor_program_buf('h0600, 16, "RD6 write error", 5, 1);
        nor_read(0, 'h0600, 16, "RD6 read after write error");
        // RD7. Readback that counts its own CA.
        u_nor.rb_cmd = 1; r_rb_cmd = 1;
        nor_read(0, 'h0500, 8, "RD7 readback with CA");
        nor_program_word('h0410, 16'h00FF, "RD7 program");
        u_nor.rb_cmd = 0; r_rb_cmd = 0;
    endtask

    // ------------------------------------------------------------------ negative
    task automatic nor_negative();
        // RN1. Program and erase a failing sector: PRGERR, ERSERR; data unchanged; clear status.
        nor_program_word('h1C10, 16'h0000, "RN1 program bad sector");
        nor_read(0, 'h1C10, 1, "RN1 unchanged");
        nor_erase('h1C00, "RN1 erase bad sector");
        nor_clear();
        nor_ready("RN1 cleared");
        // RN2. Buffer count above the limit, and more words than the count: PRGERR.
        nor_wren(); nor_unlock();
        nor_cmd('h0700, 16'h0025);
        nor_cmd('h0700, 16'd300);
        sb_prgerr = 1;
        nor_ready("RN2 count above 256");
        nor_clear();
        nor_wren(); nor_unlock();
        nor_cmd('h0700, 16'h0025);
        nor_cmd('h0700, 16'd1);
        hb(1, 0, 0, 'h0700, 3, rand_data());
        sb_prgerr = 1;
        nor_ready("RN2 more words than the count");
        nor_clear();
        // RN3. Program without write enable is ignored.
        nor_wrdi();
        nor_unlock();
        nor_cmd('h555, 16'h00A0);
        nor_cmd('h0420, 16'h0000);
        nor_ready("RN3 program without WREN");
        nor_read(0, 'h0420, 1, "RN3 unchanged");
        // RN4. Writes while busy are ignored.
        nor_wren(); nor_unlock(); nor_cmd('h555, 16'h0080); nor_unlock();
        nor_cmd('h0800, 16'h0030);
        for (int i = 0; i < 1024; i++) sb_nor.delete('h0800 + i);
        sb_r_wrpgen = 0;
        nor_cmd('h555, 16'h00AA);              // ignored: erase in progress
        nor_ready("RN4 write while busy");
        // RN5. Persistent read corruption: CRC32 retries exhausted.
        nor_exhaust('h0500, "RN5 retries exhausted");
        // RN6. Busy that never clears.
        nor_stuck_busy();
    endtask

    // ------------------------------------------------------------------ random
    task automatic nor_random_op();
        int r = $urandom_range(0, 99), a = rand_naddr();
        int len = rand_len();
        bit wrap = $urandom_range(0, 3) == 0;
        if (r < 28)      nor_read(wrap, ($urandom_range(0, 3) == 0) ? a + ($urandom_range(1, 31) << 27) : a, len, "random read");
        else if (r < 38) nor_program_word(a, 16'($urandom), "random word program");
        else if (r < 50) begin
            int n = $urandom_range(1, 256), off = $urandom_range(0, 256 - n);
            nor_program_buf((a & ~255) + off, n, "random buffer program");
        end
        else if (r < 55) nor_erase(a, "random erase");
        else if (r < 60) nor_ready("random status");
        else if (r < 65) nor_read_inj(wrap, a, len, "random read error");
        else if (r < 68) begin
            int n = $urandom_range(1, 64), off = $urandom_range(0, 256 - n);
            nor_program_buf((a & ~255) + off, n, "random write error", $urandom_range(0, n - 1), $urandom_range(0, 1));
        end
        else if (r < 69) nor_exhaust(a, "random exhaust");
        else if (r < 71) nor_rb_corrupt(a, "random readback corrupted");
        else if (r < 74) nor_set_latency($urandom_range(0, 11));
        else if (r < 76) begin u_nor.rb_cmd ^= 1; r_rb_cmd ^= 1; end
        else if (r < 78) nor_clear();
        else if (r < 79) nor_stuck_busy();
        else if (r < 82) nor_check_reg(NOR_RA_CFR1V, 16'((r_lat - 5) << 4), "random CFR1V");
        else             nor_read(0, a, len, "random read 2");
    endtask
`endif
