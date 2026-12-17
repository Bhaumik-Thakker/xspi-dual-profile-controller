`timescale 1ns/1ps
`default_nettype none

// xSPI controller verification testbench: the RTL controller on a modelled board with three
// behavioural device models, one selected at a time (the others see CS# HIGH):
//   gen  : generic JEDEC Profile 2.0 device with inline CRC-16 (tb/xspi_target.sv)
//   nand : Winbond W35N04JW octal NAND, Profile 1.0 (tb/xspi_nand_model.sv)
//   nor  : Infineon SEMPER S26HS01GT HyperBus NOR with CRC32 readback (tb/xspi_nor_model.sv)
// Each seed runs three phases: generic (directed D1-D12, negative N1-N7, random), NAND and
// NOR (boot, directed, negative, random). +ntx=<n> random operations per phase.
//   Board    : per-bit tri-state IO[7:0], pulled-down DS, DS delayed 1/4 CK toward the controller
//              (stands in for the DQS delay line), one-shot bit-flip fault injector, CS# cut-short.
//   Checkers : xspi_checker (SVA on the pins, all devices), xspi_monitor (generic phase pin
//              decoder), scoreboards per device, the device models' own protocol checks.
//   Coverage : xspi_coverage (pin, request and scenario bins; holes listed at the end).
module xspi_tb;
    import xspi_tb_pkg::*;

    localparam int MAX_WORDS = 64, LAT = 6, MAX_RETRY = 3, AW = 8;
    // CRC32 options must match the NOR model; both are open questions (design note), so the
    // other choice is also run: make ... CRC32_ALT=1 (reflected, final XOR FFFFFFFFh).
`ifdef XSPI_CRC32_ALT
    localparam bit          CRC32_REFLECT = 1'b1;
    localparam logic [31:0] CRC32_XOROUT  = 32'hFFFF_FFFF;
`else
    localparam bit          CRC32_REFLECT = 1'b0;
    localparam logic [31:0] CRC32_XOROUT  = 32'h0;
`endif
    localparam real TCLK = 10.0;                     // clk 100 MHz -> CK 50 MHz
    localparam int  NA = 2**AW;
    localparam int  DEV_GEN = 0, DEV_NAND = 1, DEV_NOR = 2;

    logic clk = 1'b0, smp_clk = 1'b0, rst_n = 1'b1;   // falls at 1 ns, so every async reset sees an edge
    always #(TCLK/2) clk = ~clk;
    initial begin #(TCLK/8); forever #(TCLK/4) smp_clk = ~smp_clk; end   // never on a pin edge

    // ------------------------------------------------------------------ request side
    logic                    req_valid = 0, req_write = 0, req_reg = 0, req_wrap = 0, req_poll = 0;
    logic [7:0]              req_op = '0, req_len = '0;
    logic [2:0]              req_naddr = '0;
    logic [4:0]              req_dummy = '0;
    logic [15:0]             req_poll_mask = '0;
    logic                    req_ready, done, err;
    logic [1:0]              err_code;
    logic [31:0]             req_addr = '0;
    logic [MAX_WORDS*16-1:0] req_wdata = '0, rd_data;
    logic [MAX_WORDS*2-1:0]  req_wmask = '0;
    logic                    cfg_we = 0;
    logic [1:0]              cfg_addr = '0;
    logic [31:0]             cfg_wdata = '0, cfg_rdata;
    logic                    lat_2x = 0;
    logic                    reg_wr_lat0 = 0;   // generic target: register writes without latency
    int                      dev = DEV_GEN;

    // ------------------------------------------------------------------ board
    wire       cs_n, ck, c_ds_o, c_ds_oe, int_n;
    wire [7:0] c_io_o, c_io_oe;
    wire [7:0] g_io_o, g_io_oe, n_io_o, n_io_oe, r_io_o, r_io_oe;
    wire       g_ds_o, g_ds_oe, n_ds_o, n_ds_oe, r_ds_o, r_ds_oe;
    wire [7:0] t_io_oe = g_io_oe | n_io_oe | r_io_oe;
    wire [7:0] t_io_o  = (g_io_oe & g_io_o) | (n_io_oe & n_io_o) | (r_io_oe & r_io_o);
    wire       t_ds_oe = g_ds_oe | n_ds_oe | r_ds_oe;
    wire       t_ds_o  = (g_ds_oe & g_ds_o) | (n_ds_oe & n_ds_o) | (r_ds_oe & r_ds_o);
    wire [7:0] io;
    tri0       ds;
    for (genvar b = 0; b < 8; b++) begin : g_io
        assign io[b] = c_io_oe[b] ? c_io_o[b] : 1'bz;
        assign io[b] = t_io_oe[b] ? t_io_o[b] : 1'bz;
    end
    assign ds = c_ds_oe ? c_ds_o : 1'bz;
    assign ds = t_ds_oe ? t_ds_o : 1'bz;

    wire ds_dly;
    assign #(TCLK/4) ds_dly = ds;                // 1/4 CK period = DQS delay line

    // Fault injector: flips IO[0] for one byte window. Toward the target the window is the byte
    // sampled at CK edge `inj_edge` (counted from 0); toward the controller it is the byte launched
    // at CK edge `inj_edge - 1`. Armed for `inj_left` transactions that it actually hits, after
    // skipping the next `inj_skip` CS# cycles.
    int  edge_cnt = 0, edge_dly = 0, inj_left = 0, inj_edge = 0, inj_skip = 0;
    bit  inj_to_ctrl = 0, inj_hit = 0;
    always @(edge_cnt) edge_dly <= #(TCLK/4) edge_cnt;
    wire inj = inj_left > 0 && inj_skip == 0 && (inj_to_ctrl ? edge_cnt : edge_dly) == inj_edge && !cs_n;
    wire [7:0] c_io_i = io ^ {7'd0, inj &&  inj_to_ctrl};
    wire [7:0] t_io_i = io ^ {7'd0, inj && !inj_to_ctrl};

    // CS# abort: the target's CS# rises 1/4 CK after CK edge `abort_edge` while the controller
    // carries on, i.e. a transaction cut short at the target. One shot.
    int   abort_edge = -1;
    logic t_abort = 1'b0;
    wire  t_cs_n = cs_n | t_abort;
    always @(edge_cnt) if (abort_edge >= 0 && edge_cnt == abort_edge && !cs_n) t_abort <= #(TCLK/4) 1'b1;
    always @(posedge cs_n) begin t_abort = 1'b0; abort_edge = -1; end

    xspi_controller #(.MAX_WORDS(MAX_WORDS), .MAX_RETRY(MAX_RETRY),
                      .CRC32_REFLECT(CRC32_REFLECT), .CRC32_XOROUT(CRC32_XOROUT)) u_ctrl (
        .clk, .rst_n, .cfg_we, .cfg_addr, .cfg_wdata, .cfg_rdata,
        .req_valid, .req_ready, .req_write, .req_reg, .req_wrap,
        .req_op, .req_naddr, .req_dummy, .req_addr, .req_len, .req_wdata, .req_wmask,
        .req_poll, .req_poll_mask, .done, .err, .err_code, .rd_data,
        .cs_n, .ck, .io_o(c_io_o), .io_oe(c_io_oe), .io_i(c_io_i),
        .ds_o(c_ds_o), .ds_oe(c_ds_oe), .ds_i(ds_dly));

    xspi_target #(.LAT_CYCLES(LAT), .AW(AW), .WRAP_WORDS(8)) u_gen (
        .rst_n, .cs_n(t_cs_n || dev != DEV_GEN), .ck, .io_i(t_io_i), .io_o(g_io_o), .io_oe(g_io_oe),
        .ds_i(ds), .ds_o(g_ds_o), .ds_oe(g_ds_oe), .lat_2x, .reg_wr_lat0, .int_n);

`ifdef XSPI_NAND
    xspi_nand_model u_nand (
        .rst_n, .cs_n(t_cs_n || dev != DEV_NAND), .ck, .io_i(t_io_i), .io_o(n_io_o), .io_oe(n_io_oe),
        .ds_o(n_ds_o), .ds_oe(n_ds_oe));
`else
    assign {n_io_o, n_io_oe, n_ds_o, n_ds_oe} = '0;
`endif
`ifdef XSPI_NOR
    xspi_nor_model #(.CRC32_REFLECT(CRC32_REFLECT), .CRC32_XOROUT(CRC32_XOROUT)) u_nor (
        .rst_n, .cs_n(t_cs_n || dev != DEV_NOR), .ck, .io_i(t_io_i), .io_o(r_io_o), .io_oe(r_io_oe),
        .ds_i(ds), .ds_o(r_ds_o), .ds_oe(r_ds_oe));
`else
    assign {r_io_o, r_io_oe, r_ds_o, r_ds_oe} = '0;
`endif

    // ------------------------------------------------------------------ checkers and coverage
    logic [15:0] m_cfg, m_status;               // scoreboard copies of the generic target registers
    txn_t txn;
    int   txn_count, mon_errors, holes, stim_hits [NBINS] = '{default: 0};
    logic cov_report = 0;

    xspi_checker u_chk (.smp_clk, .rst_n, .cs_n, .ck, .ds, .c_io_oe, .t_io_oe, .c_ds_oe, .t_ds_oe);

    xspi_monitor #(.LAT(LAT)) u_mon (
        .rst_n, .cs_n(cs_n || dev != DEV_GEN), .ck, .io, .ds, .ds_dly, .c_io_oe, .t_io_oe,
        .crc_on(m_cfg[0] && m_cfg[4]), .line_sel(m_cfg[2:1]), .reg_wr_lat0, .inj_armed(inj_left > 0 || abort_edge >= 0),
        .txn, .txn_count, .errors(mon_errors));

    xspi_coverage #(.MAX_WORDS(MAX_WORDS)) u_cov (
        .clk, .txn, .txn_count, .req_fire(req_valid && req_ready && dev == DEV_GEN),
        .req_sdr(!u_ctrl.s_oct), .req_write, .req_wrap,
        .req_addr(req_addr[26:0]), .req_len, .req_wmask, .crc_en(u_ctrl.crc16), .crc_line(u_ctrl.s_line),
        .stim_hits, .report(cov_report), .holes);

    function automatic void stim(input bin_e b);
        stim_hits[b]++;
    endfunction

    int errors = 0, cs_falls = 0;
    bit verbose = 0;
    task automatic fail(input string msg);
        errors++;
        $display("[%0t] ERROR: %s", $time, msg);
    endtask

    always @(negedge cs_n) begin edge_cnt = 0; cs_falls++; end

    // CS# timing on the pins against the CSTIME setting (tCSS exact; tCSH and tCSHI minimums).
    // The *_BASE values are what the controller gives with CSTIME = 0.
    localparam realtime CSS_BASE = TCLK/2, CSH_BASE = TCLK/2, CSHI_BASE = 2*TCLK;
    realtime t_cs_fall = 0, t_cs_rise = -1, t_last_ck = 0;
    bit      first_ck = 0, cs_skip = 1;
    realtime min_css = 1e9, min_csh = 1e9, min_cshi = 1e9;   // reported at the end
    always @(negedge rst_n) cs_skip = 1;
    always @(negedge cs_n) begin
        realtime hi = $realtime - t_cs_rise;
        if (!cs_skip && rst_n) begin
            if (c_set[3] == '0 && hi < min_cshi) min_cshi = hi;
            if (hi < CSHI_BASE + c_set[3][11:8] * TCLK - 0.01)
                fail($sformatf("CS# HIGH for %0.1f ns, CSHI = %0d", hi, c_set[3][11:8]));
            if (c_set[3][11:8] != 0) stim(CS_TIMING);
        end
        cs_skip   = !rst_n;
        t_cs_fall = $realtime;
        first_ck  = 1;
    end
    always @(posedge ck) if (!cs_n && first_ck) begin
        realtime css = $realtime - t_cs_fall;
        first_ck = 0;
        if (c_set[3] == '0 && css < min_css) min_css = css;
        if (!cs_skip && (css > CSS_BASE + c_set[3][3:0] * TCLK + 0.01 || css < CSS_BASE + c_set[3][3:0] * TCLK - 0.01))
            fail($sformatf("CS# LOW to first CK %0.1f ns, CSS = %0d", css, c_set[3][3:0]));
    end
    always @(ck) if (!cs_n) t_last_ck = $realtime;
    always @(posedge cs_n) begin
        realtime csh = $realtime - t_last_ck;
        if (!first_ck && !cs_skip && rst_n) begin
            if (c_set[3] == '0 && csh < min_csh) min_csh = csh;
            if (csh < CSH_BASE + c_set[3][7:4] * TCLK - 0.01)
                fail($sformatf("last CK to CS# HIGH %0.1f ns, CSH = %0d", csh, c_set[3][7:4]));
        end
        t_cs_rise = $realtime;
    end
    always @(ck) if (!cs_n) edge_cnt++;
    always @(posedge cs_n) if (inj_hit) begin inj_left--; inj_hit = 0; end
                           else if (inj_skip > 0) inj_skip--;
    always @(posedge inj) inj_hit = 1;

    // ------------------------------------------------------------------ controller access
    logic [31:0] c_set [4];                     // settings as last written
    realtime     t_done = 0;                    // time of the last done pulse
    task automatic ctrl_reset_values();
        c_set = '{32'h0, timing_word(6, 8, 1000), 32'h0, 32'h0};
    endtask

    task automatic set_ctrl(input int a, input logic [31:0] v);
        if (c_set[a] === v) return;
        @(negedge clk);
        cfg_we = 1; cfg_addr = 2'(a); cfg_wdata = v;
        @(negedge clk);
        cfg_we = 0;
        c_set[a] = v;
    endtask

    // Watchdog: the longest legal request (poll limit x status read) is far shorter than 5 ms.
    realtime t_req = -1.0;
    initial forever begin
        #100us;
        if (t_req >= 0 && $realtime - t_req > 5ms) $fatal(1, "[%0t] ERROR: a request never finished", $time);
    end

    // One request; returns when done has pulsed. err/err_code/rd_data hold until the next request.
    task automatic xfer(input bit write, input bit regsp, input bit wrap, input logic [7:0] op,
                        input int naddr, input int dummy, input logic [31:0] addr, input int len,
                        input logic [MAX_WORDS*16-1:0] wd = '0, input logic [MAX_WORDS*2-1:0] wm = '0,
                        input bit poll = 0, input logic [15:0] pmask = '0, input bit b2b = 0);
        logic [31:0] m = c_set[0];
        if (!b2b) @(negedge clk);   // b2b: request right after the last done, no idle cycle
        if ($realtime - t_done <= TCLK) stim(X_BACK_TO_BACK);
        stim(m[1] ? (m[0] ? PATH_8D_P2 : PATH_8D_P1) : (m[0] ? PATH_1S_P2 : PATH_1S_P1));
        if (m[1] && !m[0]) stim(naddr % 2 ? OP2_PACKED : m[2] ? OP2_INVERT : OP2_REPEAT);
        if (m[1] && m[0]) begin
            stim(m[3] ? CA_HYPERBUS : CA_JEDEC);
            if (m[3] && addr[31:27] != 0) stim(CA_HIGH_BITS);
            if (write && m[9]) stim(WR_LAT0);
            if (write && regsp && !m[9] && m[10]) stim(REG_WR_LAT0);
        end
        {req_write, req_reg, req_wrap, req_op, req_naddr, req_dummy} = {write, regsp, wrap, op, 3'(naddr), 5'(dummy)};
        {req_addr, req_len, req_wdata, req_wmask, req_poll, req_poll_mask} = {addr, 8'(len), wd, wm, poll, pmask};
        req_valid = 1;
        @(negedge clk);
        req_valid = 0;
        t_req = $realtime;
        wait (done);
        t_req = -1.0;
        t_done = $realtime;
        @(negedge clk);
    endtask

    // Now and then pick new CS# timing (CSTIME): mostly 0, else random setup/hold/high times.
    task automatic rand_cstime();
        if ($urandom_range(0, 15) == 0)
            set_ctrl(3, $urandom_range(0, 2) == 0 ? 32'h0 : cstime_word($urandom_range(0, 15), $urandom_range(0, 15), $urandom_range(0, 15)));
    endtask

    task automatic hw_reset();
        @(negedge clk);
        rst_n = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        ctrl_reset_values();
    endtask

    function automatic logic [MAX_WORDS*16-1:0] pattern(input int seed);
        for (int i = 0; i < MAX_WORDS; i++) pattern[16*i +: 16] = 16'(seed * 16'h1111 + i * 16'h0203 + 16'h0A05);
    endfunction

    function automatic logic [MAX_WORDS*16-1:0] rand_data();
        for (int i = 0; i < MAX_WORDS; i++) rand_data[16*i +: 16] = 16'($urandom);
    endfunction

    function automatic logic [MAX_WORDS*2-1:0] rand_mask(input int len);
        rand_mask = '0;
        case ($urandom_range(0, 2))
            0: ;
            1: for (int i = 0; i < 2*len; i++) rand_mask[i] = ($urandom_range(0, 7) == 0);
            2: rand_mask[2*$urandom_range(0, len - 1) +: 2] = 2'b11;
        endcase
    endfunction

    function automatic int rand_len();
        case ($urandom_range(0, 4))
            0: return 1;
            1: return $urandom_range(2, 7);
            2: return 8;
            3: return $urandom_range(9, MAX_WORDS - 1);
            default: return MAX_WORDS;
        endcase
    endfunction

`include "test_gen.svh"
`include "test_nand.svh"
`include "test_nor.svh"
`include "boot.svh"

    // Settings registers read back as written; reserved bits read 0; writes while busy are ignored.
    task automatic settings_test();
        logic [31:0] e [4] = '{32'h0000_07FF, 32'hFFFF_FF1F, 32'hFFFF_FFFF, 32'h0000_0FFF};
        for (int a = 0; a < 4; a++) begin
            @(negedge clk); cfg_we = 1; cfg_addr = 2'(a); cfg_wdata = '1;
            @(negedge clk); cfg_we = 0;
            if (cfg_rdata !== e[a]) fail($sformatf("settings register %0d reads %h, expected %h", a, cfg_rdata, e[a]));
        end
        // distinct field values, so a swapped or shifted field shows up
        @(negedge clk); cfg_we = 1; cfg_addr = 2'd3; cfg_wdata = cstime_word(1, 2, 3);
        @(negedge clk); cfg_we = 0;
        if (cfg_rdata !== 32'h0000_0321) fail($sformatf("CSTIME reads %h, expected 00000321", cfg_rdata));
        hw_reset();
        for (int a = 0; a < 4; a++) begin
            cfg_addr = 2'(a); #1;
            if (cfg_rdata !== c_set[a]) fail($sformatf("settings register %0d reset value %h, expected %h", a, cfg_rdata, c_set[a]));
        end
        // a write while a request is running is ignored
        fork
            xfer(0, 0, 0, 8'h05, 0, 0, 0, 2);
            begin
                wait (!req_ready);
                @(negedge clk); cfg_we = 1; cfg_addr = 2'd1; cfg_wdata = '0;
                @(negedge clk); cfg_we = 0;
            end
        join
        cfg_addr = 2'd1; #1;
        if (cfg_rdata !== c_set[1]) fail("settings write while busy was not ignored");
        stim(SET_READBACK);
    endtask

    // Device-model counters into coverage bins, once at the end.
    task automatic model_bins();
`ifdef XSPI_NAND
        stim_hits[N_RESET]         += u_nand.n1s['hFF] + u_nand.n8d['hFF];
        stim_hits[N_ID_1S]         += u_nand.n1s['h9F];
        stim_hits[N_ID_8D]         += u_nand.n8d['h9F];
        stim_hits[N_WREN_WRDI]     += (u_nand.n1s['h04] + u_nand.n8d['h04] > 0) ? u_nand.n1s['h06] + u_nand.n8d['h06] : 0;
        stim_hits[N_GETF_1S]       += u_nand.n1s['h0F];
        stim_hits[N_GETF_8D]       += u_nand.n8d['h0F];
        stim_hits[N_SETF_1S]       += u_nand.n1s['h1F];
        stim_hits[N_SETF_8D]       += u_nand.n8d['h1F];
        stim_hits[N_VCR_1S]        += u_nand.n1s['h81];
        stim_hits[N_VCR_8D]        += u_nand.n8d['h81];
        stim_hits[N_PAGE_READ_1S]  += u_nand.n1s['h13];
        stim_hits[N_PAGE_READ_8D]  += u_nand.n8d['h13];
        stim_hits[N_CACHE_READ_1S] += (u_nand.n1s['h0B] > 0) ? u_nand.n1s['h03] : 0;
        stim_hits[N_CACHE_READ_8D] += u_nand.n8d['h9D];
        stim_hits[N_LOAD_1S]       += u_nand.n1s['h02];
        stim_hits[N_LOAD_8D]       += u_nand.n8d['hC2];
        stim_hits[N_RAND_LOAD]     += (u_nand.n1s['h84] > 0) ? u_nand.n8d['hC4] : 0;
        stim_hits[N_PROG_1S]       += u_nand.n1s['h10];
        stim_hits[N_PROG_8D]       += u_nand.n8d['h10];
        stim_hits[N_ERASE_1S]      += u_nand.n1s['hD8];
        stim_hits[N_ERASE_8D]      += u_nand.n8d['hD8];
        stim_hits[N_PFAIL]         += u_nand.n_pfail;
        stim_hits[N_EFAIL]         += u_nand.n_efail;
        stim_hits[N_BUSY_IGNORED]  += u_nand.n_busy_cmd;
        if (u_nand.errors) fail($sformatf("NAND model flagged %0d protocol error(s)", u_nand.errors));
`endif
`ifdef XSPI_NOR
        foreach (u_nor.n_cmd[k]) case (k)
            "spi_9f":     stim_hits[R_SPI_ID]          += u_nor.n_cmd[k];
            "spi_5a":     stim_hits[R_SPI_SFDP]        += u_nor.n_cmd[k];
            "spi_71":     stim_hits[R_SPI_WRARG]       += u_nor.n_cmd[k];
            "cfr1v":      begin stim_hits[R_LATENCY_SET] += u_nor.n_cmd[k]; stim_hits[R_WR_REG] += u_nor.n_cmd[k]; end
            "icev":       stim_hits[R_WR_REG]          += u_nor.n_cmd[k];
            "prog_word":  stim_hits[R_PROG_WORD]       += u_nor.n_cmd[k];
            "prog_buf":   stim_hits[R_PROG_BUF]        += u_nor.n_cmd[k];
            "buf_abort":  stim_hits[R_BUF_LIMIT]       += u_nor.n_cmd[k];
            "erase":      stim_hits[R_ERASE]           += u_nor.n_cmd[k];
            "prog_fail":  stim_hits[R_PFAIL]           += u_nor.n_cmd[k];
            "erase_fail": stim_hits[R_EFAIL]           += u_nor.n_cmd[k];
            "clr":        stim_hits[R_CLEAR]           += u_nor.n_cmd[k];
            "wr_busy":    stim_hits[R_WR_BUSY_IGNORED] += u_nor.n_cmd[k];
            default: ;
        endcase
        if (u_nor.errors) fail($sformatf("NOR model flagged %0d protocol error(s)", u_nor.errors));
`endif
        if (stim_hits[RETRY_EXHAUSTED] + stim_hits[C32_RD_EXHAUSTED] >= 2) stim(X_EXHAUSTED_TWICE);
    endtask

    // ------------------------------------------------------------------ main
    initial begin
        int seed = 1, ntx = 400;
        void'($value$plusargs("seed=%d", seed));
        void'($value$plusargs("ntx=%d", ntx));
        verbose = $test$plusargs("verbose");
        void'($urandom(seed));
        $display("seed %0d, %0d random operations per device", seed, ntx);
`ifdef XSPI_VCD
        $dumpfile("xspi_tb.vcd");
        $dumpvars(0, xspi_tb);
`endif
        // Phase 1: generic Profile 2.0 device
        dev = DEV_GEN;
        #1 rst_n = 1'b0;
        ctrl_reset_values();
        m_cfg = '0; m_status = '0; m_wel = 0; dep_seq = 0;
        repeat (4) @(negedge clk);
        foreach (model[i]) begin   // backdoor preload so every read has a known answer
            model[i] = 16'($urandom);
            u_gen.mem[i] = model[i];
        end
        rst_n = 1;
        gen_directed();
        gen_negative();
        $display("[%0t] generic: directed and negative tests done, %0d error(s)", $time, errors + mon_errors);
        for (int i = 0; i < ntx; i++) gen_random_op();
        reg_wr_lat0 = 0;
        $display("[%0t] generic: %0d random operations done", $time, ntx);

        settings_test();
        boot_negative();
`ifdef XSPI_NAND
        // Phase 2: W35N NAND. Block 3 of every die fails.
        dev = DEV_NAND;
        for (int d = 0; d < 4; d++) begin u_nand.bad_blk[d * 512 + 3] = 1; sb_bad[d * 512 + 3] = 1; end
        nand_boot_ok();
        nand_directed();
        nand_negative();
        $display("[%0t] NAND: directed and negative tests done, %0d error(s)", $time, errors);
        for (int i = 0; i < ntx; i++) begin rand_cstime(); nand_random_op(); end
        $display("[%0t] NAND: %0d random operations done", $time, ntx);
`endif
`ifdef XSPI_NOR
        // Phase 3: SEMPER NOR. Sector 7 fails.
        dev = DEV_NOR;
        u_nor.bad_sector[7] = 1; sb_r_bad[7] = 1;
        begin
            int found;
            boot_e res;
            boot(found, res);
            if (found != DEV_NOR || res != B_OK) fail("NOR boot failed");
        end
        nor_directed();
        nor_negative();
        $display("[%0t] NOR: directed and negative tests done, %0d error(s)", $time, errors);
        for (int i = 0; i < ntx; i++) begin rand_cstime(); nor_random_op(); end
        $display("[%0t] NOR: %0d random operations done", $time, ntx);
`endif
        model_bins();
        $display("CS# timing with CSTIME = 0: min tCSS %0.1f ns, min tCSH %0.1f ns, min tCSHI %0.1f ns",
                 min_css, min_csh, min_cshi);

        cov_report = 1;
        #1;
        if (errors || mon_errors) $fatal(1, "FAILED: %0d scoreboard and %0d monitor error(s)", errors, mon_errors);
        $display("ALL TESTS PASSED (%0d pin transactions checked, %0d coverage hole(s))", txn_count, holes);
        $finish;
    end

    initial begin
        #2s;
        $fatal(1, "timeout");
    end
endmodule

`default_nettype wire
