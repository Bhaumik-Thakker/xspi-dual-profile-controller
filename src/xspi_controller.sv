`timescale 1ns/1ps
`default_nettype none

// xSPI dual-profile controller: one controller for JESD251 Profile 1.0 (command based, e.g. Winbond
// W35N octal NAND) and Profile 2.0 (48-bit CA frame, e.g. a JEDEC xSPI device or Infineon SEMPER
// HyperBus NOR). Software reads the device ID/SFDP at boot and programs the settings registers;
// the controller never guesses the device.
//
// Three bus paths, chosen by the settings (not by the request):
//   1S-1S-1S        : opcode [+ address bytes] [+ dummy cycles] [+ data], 1 bit per CK on IO[0]
//                     (host to device) and IO[1] (device to host). Both profiles boot here.
//   8D, Profile 1.0 : the same command, on IO[7:0] on both CK edges. The opcode is sent twice
//                     (second byte = opcode or inverted opcode, by setting). With an odd number
//                     of address bytes the top address byte takes the second opcode slot (W35N
//                     "packed" 13h). Read data is captured on DS. No bus CRC.
//   8D, Profile 2.0 : CA frame -> latency (1x/2x from DS) -> data words, with optional
//                     JESD255 inline CRC-16 (16..128-byte lines) or CRC32 readback.
//
// Settings registers (write only while req_ready; other writes are ignored):
//   0 MODE   [0] PROFILE2  0 = Profile 1.0, 1 = Profile 2.0
//            [1] OCTAL     0 = 1S-1S-1S,    1 = 8D-8D-8D
//            [2] OP2_INV   8D Profile 1.0 second opcode byte: 0 = repeat, 1 = inverted
//            [3] CA_ADDR   CA bits 44:40: 0 = 11111b (JEDEC), 1 = address bits 31:27 (HyperBus)
//            [5:4] CRC     00 none, 01 inline CRC-16, 10 CRC32 readback, 11 none (reserved)
//            [7:6] LINE    CRC-16 line: 16/32/64/128 bytes
//            [8] RB_CMD    CRC32: the readback transaction's own CA counts in the compared value
//            [9] WR_LAT0   Profile 2.0 writes have no initial latency (HyperBus flash)
//            [10] REG_WR_LAT0 Profile 2.0 register-space writes have no initial latency
//                          (HyperRAM: memory writes keep latency, register writes do not)
//   1 TIMING [4:0] LATENCY Profile 2.0 1x initial latency in CK cycles (1..31; 2x = double)
//            [15:8] RD_TIMEOUT clk cycles to wait for missing 8D read words (DS edges)
//            [31:16] POLL_LIMIT  extra status reads a poll request may make before timing out
//   2 RBADDR register-space word address of the device CRC32 (read as 2 words, high word first)
//   3 CSTIME CS# timing, all in clk cycles (half a CK period) added to the built-in minimum:
//            [3:0] CSS   CS# LOW before the first CK edge (tCSS)
//            [7:4] CSH   CS# held LOW after the last CK edge or DS word (tCSH)
//            [11:8] CSHI CS# HIGH time between transactions is at least CSHI clk cycles (tCSHI)
//   Reset: MODE 0 (Profile 1.0, 1S, no CRC), LATENCY 6, RD_TIMEOUT 8, POLL_LIMIT 1000, RBADDR 0,
//          CSTIME 0.
//
// Requests: Profile 2.0 uses req_reg/req_wrap/req_addr (word address)/req_len (words)/req_wmask.
// The command paths use req_op/req_naddr (0-4 bytes)/req_dummy/req_addr (byte address, low
// req_naddr bytes sent MSB first)/req_len (bytes). req_poll repeats a read until
// (data word 0 & req_poll_mask) == 0, at most POLL_LIMIT extra times.
// Errors (with done): err_code 1 = read still bad after MAX_RETRY retries (CRC-16, CRC32 or
// missing DS words), 2 = CRC32 mismatch on a write (not retried: repeating a NOR program or
// erase command is unsafe), 3 = poll timed out.
//
// Clocking: clk = 2x CK; CK and all pins change on clk edges in the middle
// of each CK phase; 8D read words are captured on DS into a 2-entry ping-pong buffer and handed
// to clk through a toggle + 2-flop synchronizer. The DS level that asks for 2x latency during the
// CA phase is also sampled through a 2-flop synchronizer (the device drives it from CS# LOW).
module xspi_controller #(
    parameter int          MAX_WORDS     = 64,     // largest 8D burst in words (bytes: 2*MAX_WORDS); multiple of 64
    parameter int          MAX_RETRY     = 3,      // read retries after a CRC mismatch or missing DS words
    parameter bit          CRC32_REFLECT = 1'b0,   // SEMPER interface CRC bit order: to be confirmed
    parameter logic [31:0] CRC32_XOROUT  = 32'h0   // SEMPER interface CRC final XOR: to be confirmed
) (
    input  logic                      clk,
    input  logic                      rst_n,

    // Settings registers (clk domain)
    input  logic                      cfg_we,
    input  logic [1:0]                cfg_addr,
    input  logic [31:0]               cfg_wdata,
    output logic [31:0]               cfg_rdata,

    // Request interface (clk domain). Accepted when req_valid && req_ready.
    input  logic                      req_valid,
    output logic                      req_ready,
    input  logic                      req_write,
    input  logic                      req_reg,     // Profile 2.0: 1 = register space
    input  logic                      req_wrap,    // Profile 2.0: 1 = wrapped burst
    input  logic [7:0]                req_op,      // command paths: opcode
    input  logic [2:0]                req_naddr,   // command paths: address bytes, 0..4
    input  logic [4:0]                req_dummy,   // command paths: dummy CK cycles before data
    input  logic [31:0]               req_addr,
    input  logic [$clog2(2*MAX_WORDS+1)-1:0] req_len,  // Profile 2.0: words 1..MAX_WORDS; else bytes
    input  logic [MAX_WORDS*16-1:0]   req_wdata,   // word i = [16i +: 16]; byte i = [8i +: 8]
    input  logic [MAX_WORDS*2-1:0]    req_wmask,   // Profile 2.0: 1 = byte not written; [2i+1] = high byte
    input  logic                      req_poll,
    input  logic [15:0]               req_poll_mask,
    output logic                      done,        // one-cycle pulse when a request finishes
    output logic                      err,         // valid with done
    output logic [1:0]                err_code,    // valid with done
    output logic [MAX_WORDS*16-1:0]   rd_data,     // same layout as req_wdata

    // xSPI pins
    output logic                      cs_n,
    output logic                      ck,
    output logic [7:0]                io_o,
    output logic [7:0]                io_oe,       // per-bit output enables
    input  logic [7:0]                io_i,
    output logic                      ds_o,
    output logic                      ds_oe,
    input  logic                      ds_i
);
    localparam int ML = 64;                               // longest CRC-16 line, words
    localparam int LW = $clog2(2*MAX_WORDS + 1);
    localparam int GW = $clog2(MAX_WORDS/8 + 1);           // CRC-16 lines per burst
    localparam int CW = $clog2(16*MAX_WORDS + 1);         // longest phase: 1S data bits
    localparam int SW = $clog2(ML + 1);
    localparam int TW = $clog2(MAX_RETRY + 1);

    localparam logic [1:0] CRC_16 = 2'b01, CRC_32 = 2'b10;
    localparam logic [1:0] E_NONE = 2'd0, E_READ = 2'd1, E_WRITE = 2'd2, E_POLL = 2'd3;

    typedef enum logic [3:0] {IDLE, START, PRE, CA, LAT, XFER, RDWAIT, POST, STOP} state_t;
    state_t state;

    // ------------------------------------------------------------------ settings registers
    logic        s_p2, s_oct, s_op2_inv, s_ca_addr, s_rb_cmd, s_wr_lat0, s_reg_wr_lat0;
    logic [3:0]  s_css, s_csh, s_cshi;
    logic [1:0]  s_crc, s_line;
    logic [4:0]  s_lat;
    logic [7:0]  s_rd_to;
    logic [15:0] s_poll_lim;
    logic [31:0] s_rbaddr;

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {s_reg_wr_lat0, s_wr_lat0, s_rb_cmd, s_line, s_crc, s_ca_addr, s_op2_inv, s_oct, s_p2} <= '0;
            {s_cshi, s_csh, s_css} <= '0;
            s_lat <= 5'd6; s_rd_to <= 8'd8; s_poll_lim <= 16'd1000; s_rbaddr <= '0;
        end else if (cfg_we && state == IDLE) begin
            case (cfg_addr)
                2'd0: {s_reg_wr_lat0, s_wr_lat0, s_rb_cmd, s_line, s_crc, s_ca_addr, s_op2_inv, s_oct, s_p2} <= cfg_wdata[10:0];
                2'd1: {s_poll_lim, s_rd_to, s_lat} <= {cfg_wdata[31:8], cfg_wdata[4:0]};
                2'd2: s_rbaddr <= cfg_wdata;
                2'd3: {s_cshi, s_csh, s_css} <= cfg_wdata[11:0];
            endcase
        end

    always_comb
        case (cfg_addr)
            2'd0:    cfg_rdata = {21'd0, s_reg_wr_lat0, s_wr_lat0, s_rb_cmd, s_line, s_crc, s_ca_addr, s_op2_inv, s_oct, s_p2};
            2'd1:    cfg_rdata = {s_poll_lim, s_rd_to, 3'd0, s_lat};
            2'd2:    cfg_rdata = s_rbaddr;
            default: cfg_rdata = {20'd0, s_cshi, s_csh, s_css};
        endcase

    // Bus path for the current request (settings cannot change while busy)
    wire sdr   = !s_oct;                 // 1S command path
    wire cmd8  =  s_oct && !s_p2;        // 8D command path (Profile 1.0)
    wire p2    =  s_oct &&  s_p2;        // 8D CA path (Profile 2.0)
    wire crc16 = p2 && s_crc == CRC_16;
    wire crc32 = p2 && s_crc == CRC_32;

    // ------------------------------------------------------------------ latched request
    logic                    wr, sp, wrap, poll;
    logic [7:0]              op;
    logic [2:0]              naddr;
    logic [4:0]              dummy;
    logic [31:0]             addr;
    logic [LW-1:0]           len;
    logic [MAX_WORDS*16-1:0] wdata;
    logic [MAX_WORDS*2-1:0]  wmask;
    logic [15:0]             pmask;

    logic [47:0]   ca_q;          // command/address, MSB first (8D: 16 bits per CK; 1S: 1 bit per CK)
    logic [CW-1:0] cnt;           // CK cycles left in the current phase
    logic [CW-1:0] rx_left;       // 8D read words still to arrive
    logic [15:0]   crc_q;         // inline CRC-16
    logic [31:0]   c32_q;         // CRC32 of this attempt's bus traffic
    logic [31:0]   rb_q;          // CRC32 read back from the device
    logic [SW-1:0] seg_pos;       // word position inside the current CRC-16 line
    logic [LW-1:0] didx;          // data index (8D: word incl. pads; 1S: byte)
    logic          bad;           // missing words or CRC-16 mismatch in this attempt
    logic          rb;            // this transaction is the CRC32 readback
    logic [TW-1:0] tries;
    logic [15:0]   polls;
    logic          ck_run;
    logic [3:0]    tcnt;          // PRE/POST: clk cycles left (tCSS/tCSH)
    logic [3:0]    hi_cnt;        // clk cycles CS# has been HIGH (saturates)
    logic [1:0]    ds_s;          // DS level synchronizer (2x latency request)

    // DS-domain read capture
    logic [7:0]  cap_hi;
    logic [15:0] cap_buf [2];
    logic        cap_tog;
    logic [1:0]  tog_s;
    logic        tog_seen;

    // ------------------------------------------------------------------ combinational
    // The readback is a 2-word register-space read at RBADDR.
    wire           t_wr   = wr && !rb;
    wire           t_sp   = sp || rb;
    wire           t_wrap = wrap && !rb;
    wire    [31:0] t_addr = rb ? s_rbaddr : addr;
    wire  [LW-1:0] t_len  = rb ? LW'(2) : len;

    wire    [31:0] a_sh   = addr << (6'd32 - {naddr, 3'b000});   // address bytes, left aligned
    wire     [7:0] op2    = s_op2_inv ? ~op : op;
    wire     [4:0] ca_hi  = s_ca_addr ? t_addr[31:27] : 5'b11111;

    wire  [SW-1:0] line   = SW'(8) << s_line;
    wire  [GW-1:0] segs   = GW'((32'(t_len) + 32'(line) - 1) >> (3 + 32'(s_line)));
    wire  [CW-1:0] n_xfer = sdr   ? CW'({len, 3'b000})
                          : cmd8  ? CW'((32'(len) + 1) >> 1)
                          : crc16 ? CW'(32'(segs) * (32'(line) + 1)) : CW'(t_len);
    wire           step   = ck && (state == CA || state == LAT || state == XFER);
    wire           slot   = crc16 && (seg_pos == line);    // 8D data-phase CRC-16 word
    wire           in_len = cmd8 ? {didx, 1'b0} < {1'b0, len} : didx < t_len;
    wire     [2:0] bpos   = 3'(cnt - 1'b1);                 // 1S data: bit within the byte
    wire           rx_take = (tog_s[1] ^ tog_seen) && !t_wr && s_oct && (state == XFER || state == RDWAIT);
    wire    [15:0] rx_word = cap_buf[tog_seen];   // entry written before the toggle we just saw

    logic [15:0] tx_word, crc_d, crc_nx;
    logic [31:0] c32_nx, c32_out;
    logic [1:0]  tx_mask;
    logic        tx_bit, c32_en;
    always_comb begin
        if (state == CA)
            tx_word = (crc16 && cnt == CW'(1)) ? crc_q : ca_q[47:32];
        else if (slot)
            tx_word = crc_q;
        else if (cmd8)  // byte 2i on the rising edge, byte 2i+1 (or FFh past the end) on the falling edge
            tx_word = {in_len ? wdata[16*didx +: 8] : 8'hFF,
                       {didx, 1'b1} < {1'b0, len} ? wdata[16*didx + 8 +: 8] : 8'hFF};
        else
            tx_word = in_len ? wdata[16*didx +: 16] : 16'hFFFF;
        tx_mask = slot ? 2'b00 : (in_len ? wmask[2*didx +: 2] : 2'b11);
        tx_bit  = (state == CA) ? ca_q[47] : wdata[8*didx + 32'(bpos)];
        crc_d   = rx_take ? rx_word : tx_word;
        // CRC32 sees every CA and data word of the transaction, never latency cycles.
        c32_en  = crc32 && (rx_take ? !rb
                          : step && (state == CA ? (!rb || s_rb_cmd) : (state == XFER && t_wr)));
        c32_out = c32_q ^ CRC32_XOROUT;
    end

    xspi_crc16 u_crc16 (.crc_i(crc_q), .data_i(crc_d), .crc_o(crc_nx));
    xspi_crc32 #(.REFLECT(CRC32_REFLECT)) u_crc32 (.crc_i(c32_q), .data_i(crc_d), .crc_o(c32_nx));

    wire fail = bad || (rb && rb_q != c32_out);   // rb is only set while CRC32 is selected
    wire lat0 = t_wr && (s_wr_lat0 || (t_sp && s_reg_wr_lat0));   // Profile 2.0 write without latency
    wire gap_ok = hi_cnt >= s_cshi;
    state_t end_st;
    assign end_st = (s_csh != '0) ? POST : STOP;   // CS# hold before deselect
    wire busy = |(rd_data[15:0] & pmask);

    assign req_ready = (state == IDLE);

    // ------------------------------------------------------------------ CK generation
    always_ff @(negedge clk or negedge rst_n)
        if (!rst_n)      ck <= 1'b0;
        else if (ck_run) ck <= ~ck;

    // ------------------------------------------------------------------ DS-strobed read capture
    always_ff @(posedge ds_i or negedge rst_n)
        if (!rst_n) cap_hi <= '0;
        else        cap_hi <= io_i;

    always_ff @(negedge ds_i or negedge rst_n)
        if (!rst_n) cap_tog <= 1'b0;
        else        cap_tog <= ~cap_tog;

    always_ff @(negedge ds_i)
        cap_buf[cap_tog] <= {cap_hi, io_i};

    // ------------------------------------------------------------------ main FSM (clk domain)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            {wr, sp, wrap, poll} <= '0;
            op <= '0; naddr <= '0; dummy <= '0; addr <= '0; len <= '0;
            wdata <= '0; wmask <= '0; pmask <= '0;
            ca_q <= '0; cnt <= '0; rx_left <= '0; crc_q <= 16'hFFFF; c32_q <= '1; rb_q <= '0;
            seg_pos <= '0; didx <= '0; bad <= 1'b0; rb <= 1'b0; tries <= '0; polls <= '0;
            tog_s <= '0; tog_seen <= 1'b0;
            tcnt <= '0; hi_cnt <= '1; ds_s <= '0;
            cs_n <= 1'b1; ck_run <= 1'b0; io_o <= '0; io_oe <= '0; ds_o <= 1'b0; ds_oe <= 1'b0;
            done <= 1'b0; err <= 1'b0; err_code <= E_NONE; rd_data <= '0;
        end else begin
            done     <= 1'b0;
            tog_s    <= {tog_s[0], cap_tog};
            tog_seen <= tog_s[1];
            ds_s     <= {ds_s[0], ds_i};
            hi_cnt   <= !cs_n ? '0 : (hi_cnt == '1) ? hi_cnt : hi_cnt + 1'b1;

            // Pins are a registered decode of the current state, so each takes effect one clk later.
            cs_n   <= !(state == PRE || state == CA || state == LAT || state == XFER || state == RDWAIT || state == POST);
            ck_run <=   state == CA || state == LAT || state == XFER;
            io_oe  <= (sdr ? 8'h01 : 8'hFF) & {8{state == CA || (state == XFER && t_wr)}};
            ds_oe  <=   state == XFER && t_wr && p2;
            io_o   <= sdr ? {7'd0, tx_bit}
                    : ck  ? tx_word[7:0] : tx_word[15:8];  // CK low now -> next edge rises -> high byte
            ds_o   <= ck ? tx_mask[0] : tx_mask[1];

            if (c32_en) c32_q <= c32_nx;

            case (state)
                IDLE: if (req_valid) begin
                    {wr, sp, wrap} <= {req_write, req_reg, req_wrap};
                    poll  <= req_poll && !req_write;
                    pmask <= req_poll_mask;
                    op    <= req_op;
                    naddr <= (req_naddr > 3'd4) ? 3'd4 : req_naddr;
                    dummy <= req_dummy;
                    addr  <= req_addr;
                    len   <= req_len;
                    wdata <= req_wdata;
                    wmask <= req_wmask;
                    tries <= '0;
                    polls <= '0;
                    state <= START;
                end

                START: if (gap_ok) begin  // first attempt, retries, poll repeats, CRC32 readback
                    if (p2) begin
                        ca_q <= {~t_wr, t_sp, ~t_wrap, ca_hi, t_addr[26:3], 13'd0, t_addr[2:0]};
                        cnt  <= CW'(crc16 ? 4 : 3);
                    end else if (cmd8 && !naddr[0]) begin
                        ca_q <= {op, op2, a_sh};
                        cnt  <= CW'(naddr[2:1]) + CW'(1);
                    end else begin   // 1S, or 8D with the top address byte in the second opcode slot
                        ca_q <= {op, a_sh, 8'd0};
                        cnt  <= sdr ? CW'({naddr, 3'b000}) + CW'(8) : CW'(naddr[2:1]) + CW'(1);
                    end
                    if (!rb) begin
                        c32_q <= '1;
                        bad   <= 1'b0;
                    end
                    crc_q   <= 16'hFFFF;
                    seg_pos <= '0;
                    didx    <= '0;
                    tcnt    <= s_css;
                    state   <= (s_css != '0) ? PRE : CA;
                end

                PRE: begin   // CS# LOW, CK not yet running (tCSS)
                    tcnt <= tcnt - 1'b1;
                    if (tcnt == 4'd1) state <= CA;
                end

                CA: if (step) begin
                    ca_q  <= sdr ? ca_q << 1 : ca_q << 16;
                    crc_q <= (cnt == CW'(1)) ? 16'hFFFF : crc_nx;  // reset after the CA checksum
                    if (cnt != CW'(1))
                        cnt <= cnt - 1'b1;
                    else if (p2 && !lat0) begin
                        cnt   <= ds_s[1] ? CW'({s_lat, 1'b0}) : CW'(s_lat);  // DS HIGH = 2x latency
                        state <= LAT;
                    end else if (!p2 && dummy != '0) begin
                        cnt   <= CW'(dummy);
                        state <= LAT;
                    end else if (t_len != '0) begin
                        cnt     <= n_xfer;
                        rx_left <= n_xfer;
                        state   <= XFER;
                    end else begin
                        tcnt  <= s_csh;
                        state <= end_st;
                    end
                end

                LAT: if (step) begin
                    if (cnt == CW'(1)) begin
                        cnt     <= n_xfer;
                        rx_left <= n_xfer;
                        tcnt    <= s_csh;
                        state   <= (t_len == '0) ? end_st : XFER;
                    end else
                        cnt <= cnt - 1'b1;
                end

                XFER: if (step) begin
                    if (sdr) begin
                        if (!wr) rd_data[8*didx + 32'(bpos)] <= io_i[1];
                        if (bpos == 3'd0) didx <= didx + 1'b1;
                    end else if (t_wr) begin
                        if (slot) begin
                            crc_q   <= 16'hFFFF;
                            seg_pos <= '0;
                        end else begin
                            crc_q   <= crc_nx;
                            seg_pos <= seg_pos + 1'b1;
                            didx    <= didx + 1'b1;
                        end
                    end
                    if (cnt == CW'(1)) begin
                        cnt   <= CW'(s_rd_to);
                        tcnt  <= s_csh;
                        state <= (t_wr || sdr) ? end_st : RDWAIT;
                    end else
                        cnt <= cnt - 1'b1;
                end

                RDWAIT: begin  // CK is stopped; wait for the last DS words, or give up
                    tcnt <= s_csh;
                    if (rx_left == '0)
                        state <= end_st;
                    else if (cnt == '0) begin
                        bad   <= 1'b1;
                        state <= end_st;
                    end else
                        cnt <= cnt - 1'b1;
                end

                POST: begin  // CK stopped, CS# still LOW (tCSH)
                    tcnt <= tcnt - 1'b1;
                    if (tcnt == 4'd1) state <= STOP;
                end

                STOP: begin
                    rb <= 1'b0;
                    if (crc32 && !rb) begin                        // read the device CRC32 back
                        rb    <= 1'b1;
                        state <= START;
                    end else if (fail && !wr && tries < TW'(MAX_RETRY)) begin
                        tries <= tries + 1'b1;
                        state <= START;
                    end else if (poll && !fail && busy && polls != s_poll_lim) begin
                        polls <= polls + 1'b1;
                        tries <= '0;
                        state <= START;
                    end else begin
                        done     <= 1'b1;
                        err      <= fail || (poll && busy);
                        err_code <= fail ? (wr ? E_WRITE : E_READ) : (poll && busy) ? E_POLL : E_NONE;
                        state    <= IDLE;
                    end
                end

                default: state <= IDLE;
            endcase

            // 8D read words arriving from the DS domain
            if (rx_take) begin
                rx_left <= rx_left - 1'b1;
                if (cmd8) begin              // byte 2i was on the rising edge
                    didx <= didx + 1'b1;
                    rd_data[16*didx +: 16] <= {rx_word[7:0], rx_word[15:8]};
                end else if (slot) begin
                    bad     <= bad | (rx_word != crc_q);
                    crc_q   <= 16'hFFFF;
                    seg_pos <= '0;
                end else begin
                    crc_q   <= crc_nx;
                    seg_pos <= seg_pos + 1'b1;
                    didx    <= didx + 1'b1;
                    if (rb)          rb_q <= {rb_q[15:0], rx_word};
                    else if (in_len) rd_data[16*didx +: 16] <= rx_word;
                end
            end
        end
    end

    if (MAX_WORDS % ML != 0) begin : g_bad_params
        $error("MAX_WORDS must be a multiple of 64 (the longest CRC-16 line)");
    end

endmodule

`default_nettype wire
