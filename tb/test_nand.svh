// W35N NAND: firmware layer (command shapes per bus mode), scoreboard, directed, negative and
// random tests. Included inside module xspi_tb.

`ifdef XSPI_NAND
    typedef logic [NAND_PAGE*8-1:0] npage_t;

    bit     n_oct, n_op2_inv;          // bus mode the firmware believes the device is in
    int     n_dummy;                   // 9Dh dummy cycles in 8D (VCR 01h; FFh = 16)
    int     n_dummy1s;                 // 0Bh dummy cycles in 1S (VCR 01h; FFh = 8)
    npage_t sb_pages [int];            // scoreboard: expected array, cache and registers
    npage_t sb_cache;
    bit     sb_wel, sb_pfail, sb_efail;
    logic [7:0] sb_a0, sb_b0;
    bit     sb_bad [int];
    bit     n_dummy_seen [int];

    function automatic npage_t sb_page(input int row);
        return sb_pages.exists(row) ? sb_pages[row] : '1;
    endfunction

    function automatic void nand_sb_power_on();
        n_oct = 0; n_op2_inv = 0; n_dummy = 16; n_dummy1s = 8;
        sb_wel = 0; sb_pfail = 0; sb_efail = 0; sb_a0 = 8'h7C; sb_b0 = 8'h18; sb_cache = '1;
    endfunction

    task automatic nand_settings();
        set_ctrl(0, mode_word(1'b0, n_oct, n_op2_inv, 1'b0, CRC_NONE, 2'b00, 1'b0, 1'b0));
    endtask

    // One NAND command. Data bytes: wd byte i = [8i +: 8]; read bytes come back the same way.
    task automatic ncmd(input logic [7:0] op, input int naddr = 0, input logic [31:0] addr = 0,
                        input int dummy = 0, input int len = 0, input bit write = 0,
                        input logic [MAX_WORDS*16-1:0] wd = '0, input bit poll = 0);
        nand_settings();
        xfer(write, 0, 0, op, naddr, dummy, addr, len, wd, '0, poll, 16'(NAND_SR_BUSY), $urandom_range(0, 3) == 0);
        if (err && !(poll && err_code == 2'd3)) fail($sformatf("NAND %h: err code %0d", op, err_code));
    endtask

    function automatic logic [7:0] rbyte(input int i);
        return rd_data[8*i +: 8];
    endfunction

    task automatic nand_wren();  ncmd(8'h06); sb_wel = 1; endtask
    task automatic nand_wrdi();  ncmd(8'h04); sb_wel = 0; endtask

    task automatic nand_get_feature(input logic [7:0] r, output logic [7:0] v, input bit poll = 0);
        if (n_oct) begin
            ncmd(8'h0F, 2, {16'h0, r, r}, 14, 2, 0, '0, poll);
            if (rbyte(0) !== rbyte(1)) fail($sformatf("NAND 8D 0Fh %h: bytes %h %h differ", r, rbyte(0), rbyte(1)));
        end else
            ncmd(8'h0F, 1, {24'h0, r}, 0, 1, 0, '0, poll);
        v = rbyte(0);
    endtask

    // Poll status until BUSY = 0; timeout = 1 if the poll limit ran out.
    task automatic nand_wait(output logic [7:0] sr, output bit timeout);
        cs_falls = 0;
        nand_get_feature(8'hC0, sr, 1);
        timeout = err && err_code == 2'd3;
        if (cs_falls > 1) stim(POLL_BUSY_NAND);
    endtask

    task automatic nand_ready(input string name);
        logic [7:0] sr;
        bit to;
        nand_wait(sr, to);
        if (to) fail({name, ": NAND busy timeout"});
        if (sr !== {4'b0000, sb_pfail, sb_efail, sb_wel, 1'b0})
            fail($sformatf("%s: NAND status %h, expected P-FAIL %b E-FAIL %b WEL %b", name, sr, sb_pfail, sb_efail, sb_wel));
    endtask

    task automatic nand_set_feature(input logic [7:0] r, input logic [7:0] v);
        if (n_oct) ncmd(8'h1F, 2, {16'h0, r, r}, 0, 2, 1, {2{v}});
        else       ncmd(8'h1F, 1, {24'h0, r}, 0, 1, 1, v);
        if (r == 8'hA0) sb_a0 = v;
        if (r == 8'hB0) sb_b0 = v;
    endtask

    task automatic nand_check_feature(input logic [7:0] r, input logic [7:0] e, input string name);
        logic [7:0] v;
        nand_get_feature(r, v);
        if (v !== e) fail($sformatf("%s: feature %h = %h, expected %h", name, r, v, e));
    endtask

    task automatic nand_write_vcr(input logic [7:0] r, input logic [7:0] v, input bit wren = 1);
        if (wren) nand_wren();
        if (n_oct) ncmd(8'h81, 4, {16'h0, r, 8'h0}, 0, 2, 1, {2{v}});
        else       ncmd(8'h81, 3, {16'h0, r}, 0, 1, 1, v);
        sb_wel = 0;
    endtask

    task automatic nand_set_dummy(input int d);
        nand_write_vcr(8'h01, 8'(d));
        n_dummy = d;
        n_dummy1s = d;
        n_dummy_seen[d] = 1;
        if (n_dummy_seen.size() == 6) stim(N_ALL_DUMMY);
    endtask

    task automatic nand_page_read(input int row, input string name);
        ncmd(8'h13, 3, row);
        if (n_oct && row[16]) stim(N_DIE_2_3);
        sb_cache = sb_page(row);
        nand_ready(name);
    endtask

    task automatic nand_cache_read(input int col, input int n, input string name);
        if (n_oct) begin
            ncmd(8'h9D, 2, col, n_dummy, n);
            if (n % 2) stim(N_ODD_READ_8D);
        end else if ($urandom_range(0, 1)) ncmd(8'h03, 2, col, 8, n);
        else                               ncmd(8'h0B, 2, col, n_dummy1s, n);   // VCR 01h, FFh = 8 in 1S
        for (int i = 0; i < n; i++) begin
            logic [7:0] e = (col + i < NAND_PAGE) ? sb_cache[8*(col + i) +: 8] : 8'hFF;
            if (rbyte(i) !== e) begin
                fail($sformatf("%s: cache byte %0d = %h, expected %h", name, col + i, rbyte(i), e));
                break;
            end
        end
    endtask

    // Program load: fresh = 02h/C2h (cache to FFh first), else 84h/C4h. 8D needs multiples of 4.
    task automatic nand_load(input bit fresh, input int col, input int n, input logic [MAX_WORDS*16-1:0] d);
        ncmd(n_oct ? (fresh ? 8'hC2 : 8'hC4) : (fresh ? 8'h02 : 8'h84), 2, col, 0, n, 1, d);
        if (sb_wel) begin
            if (fresh) sb_cache = '1;
            for (int i = 0; i < n; i++) if (col + i < NAND_PAGE) sb_cache[8*(col + i) +: 8] = d[8*i +: 8];
        end
    endtask

    task automatic nand_exec(input logic [7:0] op, input int row, input string name);
        ncmd(op, 3, row);
        if (n_oct && row[16]) stim(N_DIE_2_3);
        if (sb_wel) begin
            sb_pfail = 0; sb_efail = 0;
            if (sb_bad.exists(row >> 6)) begin
                if (op == 8'h10) sb_pfail = 1; else sb_efail = 1;
            end else if (op == 8'h10)
                sb_pages[row] = sb_page(row) & sb_cache;
            else
                for (int p = 0; p < 64; p++) sb_pages.delete((row & ~63) + p);
            sb_wel = 0;
        end
        nand_ready(name);
    endtask

    // Program `n` bytes from column `col` (8D: multiples of 4), in chunks of up to 128 bytes.
    task automatic nand_program(input int row, input int col, input int n, input string name);
        nand_wren();
        for (int k = 0; k < n; k += 2*MAX_WORDS) begin
            int c = (n - k > 2*MAX_WORDS) ? 2*MAX_WORDS : n - k;
            nand_load(k == 0, col + k, c, rand_data());
        end
        nand_exec(8'h10, row, name);
    endtask

    task automatic nand_erase(input int row, input string name);
        nand_wren();
        nand_exec(8'hD8, row, name);
    endtask

    task automatic nand_read(input int row, input int col, input int n, input string name);
        nand_page_read(row, name);
        for (int k = 0; k < n; k += 2*MAX_WORDS)
            nand_cache_read(col + k, (n - k > 2*MAX_WORDS) ? 2*MAX_WORDS : n - k, name);
    endtask

    task automatic nand_read_id(input string name);
        if (n_oct) ncmd(8'h9F, 0, 0, 8, 4);
        else       ncmd(8'h9F, 0, 0, 8, 3);
        for (int i = 0; i < 3; i++)
            if (rbyte(i) !== NAND_ID[i]) fail($sformatf("%s: ID byte %0d = %h", name, i, rbyte(i)));
    endtask

    task automatic nand_reset(input string name);
        ncmd(8'hFF);
        sb_wel = 0;
        nand_ready(name);
    endtask

    // Bus mode switch through VCR 00h.
    task automatic nand_to_8d();
        nand_write_vcr(8'h00, 8'hE7);
        n_oct = 1;
    endtask
    task automatic nand_to_1s();
        nand_write_vcr(8'h00, 8'hFF);
        n_oct = 0;
        stim(N_8D_TO_1S);
    endtask

    function automatic int rand_row();
        // a few blocks per die, so pages get reused; block 3 of each die can be marked bad
        return {2'($urandom_range(0, 3)), 9'($urandom_range(0, 7)), 6'($urandom_range(0, 63))};
    endfunction

    // ------------------------------------------------------------------ directed
    task automatic nand_directed();
        logic [7:0] sr;
        bit to;
        int row = {2'd0, 9'd1, 6'd5};
        // ND1. Basic page flow in 8D: erase, program a whole page, read it back in pieces.
        nand_erase(row, "ND1 erase");
        nand_read(row, 0, 256, "ND1 erased page");
        nand_program(row, 0, NAND_PAGE, "ND1 program full page");
        nand_read(row, 0, NAND_PAGE, "ND1 read full page");
        nand_read(row, 1001, 77, "ND1 odd column, odd length");
        // ND2. Program again over the same page: bits can only clear.
        nand_program(row, 512, 128, "ND2 re-program");
        nand_read(row, 500, 160, "ND2 read after re-program");
        // ND3. Dies 2 and 3 through the packed 13h/10h/D8h in 8D.
        for (int die = 2; die < 4; die++) begin
            int r = {2'(die), 9'd2, 6'd9};
            nand_erase(r, "ND3 erase die 2/3");
            nand_program(r, 64, 256, "ND3 program die 2/3");
            nand_read(r, 0, 384, "ND3 read die 2/3");
        end
        // ND4. Every VCR dummy setting for 9Dh.
        for (int i = 0; i < 6; i++) begin
            int d = 8 + 4 * i;
            nand_set_dummy(d);
            nand_read(row, 4 * i, 40 + i, $sformatf("ND4 9Dh with %0d dummy cycles", d));
        end
        // ND5. Same flows in 1S, then back to 8D.
        nand_to_1s();
        nand_read_id("ND5 ID in 1S");
        nand_program({2'd1, 9'd1, 6'd0}, 100, 50, "ND5 program in 1S");
        nand_read({2'd1, 9'd1, 6'd0}, 90, 70, "ND5 read in 1S");
        nand_erase({2'd1, 9'd1, 6'd0}, "ND5 erase in 1S");
        nand_set_feature(8'hB0, 8'h10);
        nand_check_feature(8'hB0, 8'h10, "ND5 feature B0 in 1S");
        nand_to_8d();
        nand_set_feature(8'hB0, 8'h18);
        nand_check_feature(8'hB0, 8'h18, "ND5 feature B0 in 8D");
        nand_check_feature(8'hA0, sb_a0, "ND5 feature A0 in 8D");
        nand_read_id("ND5 ID in 8D");
        // ND6. Random load (C4h) keeps the rest of the cache.
        nand_wren();
        nand_load(1, 0, 128, pattern(3));
        nand_load(0, 64, 32, pattern(4));
        nand_exec(8'h10, {2'd0, 9'd4, 6'd1}, "ND6 program after random load");
        nand_read({2'd0, 9'd4, 6'd1}, 0, 128, "ND6 read");
        // ND7. Opcode + inverted opcode (controller setting and a device that expects it).
        u_nand.op2_inv = 1; n_op2_inv = 1;
        nand_read(row, 0, 64, "ND7 inverted opcode");
        nand_program({2'd0, 9'd4, 6'd2}, 0, 64, "ND7 program, inverted opcode");
        u_nand.op2_inv = 0; n_op2_inv = 0;
        // ND8. Reset.
        nand_reset("ND8 reset");
        nand_read(row, 0, 32, "ND8 read after reset");
    endtask

    // ------------------------------------------------------------------ negative
    task automatic nand_negative();
        logic [7:0] sr;
        bit to;
        int e0;
        int brow = {2'd2, 9'd3, 6'd7};                 // block 3: bad on every die
        // NN1. Program to a failing block: P-FAIL, page unchanged. Erase: E-FAIL.
        nand_program(brow, 0, 64, "NN1 program to a bad block");
        if (!sb_pfail) fail("NN1: P-FAIL expected");
        nand_read(brow, 0, 64, "NN1 bad block unchanged");
        nand_erase(brow, "NN1 erase a bad block");
        if (!sb_efail) fail("NN1: E-FAIL expected");
        // NN2. Program without WEL is ignored.
        nand_wren();
        nand_load(1, 0, 32, pattern(7));
        nand_wrdi();
        nand_exec(8'h10, {2'd0, 9'd5, 6'd5}, "NN2 program without WEL");
        nand_read({2'd0, 9'd5, 6'd5}, 0, 32, "NN2 page unchanged");
        stim(N_NO_WEL);
        // NN3. Commands while BUSY are ignored (WREN right after a page read).
        ncmd(8'h13, 3, {2'd0, 9'd1, 6'd5});
        sb_cache = sb_page({2'd0, 9'd1, 6'd5});
        ncmd(8'h06);                                   // ignored: WEL stays 0
        nand_ready("NN3 WREN while busy ignored");
        // NN4. Second opcode byte wrong (device expects the inverted opcode).
        e0 = u_nand.errors;
        u_nand.op2_inv = 1; u_nand.expect_bad = 1;
        ncmd(8'h06);
        if (u_nand.errors != e0 + 1) fail("NN4: model did not flag the opcode byte");
        u_nand.errors = e0;
        u_nand.op2_inv = 0; u_nand.expect_bad = 0;
        nand_ready("NN4 command ignored");
        stim(NEG_OP2_MISMATCH);
        // NN5. BUSY that never clears: the poll times out; power-on reset recovers.
        nand_stuck_busy();
    endtask

    task automatic nand_stuck_busy();
        logic [7:0] sr;
        bit to;
        set_ctrl(1, timing_word(6, 8, $urandom_range(3, 40)));
        u_nand.stuck_busy = 1;
        nand_wait(sr, to);
        if (!to || !sr[0]) fail("busy never clears: no poll timeout");
        stim(POLL_TIMEOUT_NAND);
        nand_boot_ok();
    endtask

    task automatic nand_boot_ok();
        int found;
        boot_e res;
        boot(found, res);
        if (found != DEV_NAND || res != B_OK) fail("NAND boot failed");
    endtask

    // ------------------------------------------------------------------ random
    task automatic nand_random_op();
        int r = $urandom_range(0, 99), row = rand_row();
        int col = n_oct ? 4 * $urandom_range(0, NAND_PAGE / 4 - 1) : $urandom_range(0, NAND_PAGE - 1);
        int n = $urandom_range(1, 3 * MAX_WORDS);
        if (n_oct) n = 4 * ((n + 3) / 4);
        if (col + n > NAND_PAGE) n = NAND_PAGE - col;
        if (r < 30)      nand_read(row, $urandom_range(0, NAND_PAGE - 1), $urandom_range(1, 3 * MAX_WORDS), "random read");
        else if (r < 48) nand_program(row, col, n, "random program");
        else if (r < 55) nand_erase(row, "random erase");
        else if (r < 60) begin
            logic [7:0] f [3] = '{8'hA0, 8'hB0, 8'hC0};
            int k = $urandom_range(0, 2);
            nand_check_feature(f[k], k == 0 ? sb_a0 : k == 1 ? sb_b0 : {4'b0, sb_pfail, sb_efail, sb_wel, 1'b0}, "random feature");
        end
        else if (r < 63) nand_set_feature(8'hB0, 8'($urandom));
        else if (r < 67) begin if (n_oct) nand_set_dummy(4 * $urandom_range(2, 7)); end
        else if (r < 71) begin if (n_oct) nand_to_1s(); else nand_to_8d(); end
        else if (r < 74) begin
            nand_wren(); nand_load(1, col, n, rand_data()); nand_wrdi();
            nand_exec(8'h10, row, "random program without WEL"); stim(N_NO_WEL);
        end
        else if (r < 77) nand_read_id("random ID");
        else if (r < 79) nand_reset("random reset");
        else if (r < 81) begin
            ncmd(8'h13, 3, row); sb_cache = sb_page(row);
            ncmd(8'h06);                               // ignored while busy
            nand_ready("random command while busy");
        end
        else if (r < 83) begin u_nand.op2_inv ^= 1; n_op2_inv ^= 1; end
        else if (r < 84) nand_stuck_busy();
        else if (r < 85) nand_boot_ok();
        else             nand_read(row, col, n, "random read 2");
    endtask
`endif
