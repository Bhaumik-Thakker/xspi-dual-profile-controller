`timescale 1ns/1ps
`default_nettype none

// Passive pin monitor. Records every CK edge and every DS read strobe of a transaction, then at
// CS# rise decodes it from the spec, independently of the RTL:
//   8D : command fields and reserved bits, CA CRC, latency (1x/2x from DS), CRC of every line in
//        both directions, line framing, even number of CK edges.
//   1S : opcode, address, dummy cycles before the first data bit, SFDP contents on the pins.
// CRC mismatches, CRC line framing and read latency are not errors while the fault injector or
// the CS# abort is armed for the transaction (the testbench checks the outcome instead).
// Each decoded transaction is published on `txn`, and `txn_count` increments.
module xspi_monitor import xspi_tb_pkg::*; #(
    parameter int LAT = 6
) (
    input  wire        rst_n,
    input  wire        cs_n,
    input  wire        ck,
    input  wire [7:0]  io,
    input  wire        ds,
    input  wire        ds_dly,      // DS as the controller sees it (read capture point)
    input  wire [7:0]  c_io_oe,
    input  wire [7:0]  t_io_oe,
    input  wire        crc_on,      // expected target CFG at CS# fall
    input  wire [1:0]  line_sel,
    input  wire        reg_wr_lat0, // generic target: register writes without latency
    input  wire        inj_armed,
    output txn_t       txn,
    output int         txn_count,
    output int         errors
);
    localparam int N = 4096;
    logic [7:0]  e_io  [N];   // IO at each CK edge
    logic        e_ds  [N];   // DS at each CK edge
    logic [7:0]  e_coe [N];   // controller IO enables at each CK edge
    logic        e_t1  [N];   // target drives IO[1] at each CK edge
    logic [15:0] r_w   [N];   // 8D read words captured on DS
    logic [7:0]  r_hi;
    int          ne, nr, rd_edge;
    logic        m_crc, m_inj;
    logic [1:0]  m_line;

    initial begin txn = '0; txn_count = 0; errors = 0; end

    task automatic fail(input string msg);
        errors++;
        $display("[%0t] MONITOR ERROR: %s", $time, msg);
    endtask

    always @(negedge cs_n) begin
        ne = 0; nr = 0; rd_edge = -1;
        m_crc = crc_on; m_line = line_sel; m_inj = inj_armed;
    end

    always @(negedge rst_n) ne = 0;   // drop anything seen before or during reset

    always @(ck) if (rst_n === 1'b1 && !cs_n && ne < N) begin
        e_io[ne] = io; e_ds[ne] = ds; e_coe[ne] = c_io_oe; e_t1[ne] = t_io_oe[1];
        ne++;
    end

    always @(posedge ds_dly) if (!cs_n && t_io_oe == 8'hFF) begin
        if (rd_edge < 0) rd_edge = ne;
        r_hi = io;
    end
    always @(negedge ds_dly) if (!cs_n && t_io_oe == 8'hFF && nr < N) begin
        r_w[nr] = {r_hi, io};
        nr++;
    end

    always @(posedge cs_n) if (ne > 0) begin
        txn = '0;
        if (ne % 2) fail($sformatf("odd number of CK edges (%0d)", ne));
        txn.sdr = e_coe[0] != 8'hFF;
        if (txn.sdr) decode_1s(); else decode_8d();
        txn_count++;
    end

    // Walk data words framed into CRC lines; returns the number of data words.
    function automatic int check_lines(input logic [15:0] w [N], input int n, input int line_w,
                                       input string dir);
        logic [15:0] c = 16'hFFFF;
        int pos = 0, nd = 0;
        if (!m_crc) return n;
        if (n % (line_w + 1) && !m_inj) fail($sformatf("%s: %0d words is not whole CRC lines of %0d", dir, n, line_w));
        for (int i = 0; i < n; i++)
            if (pos == line_w) begin
                if (w[i] !== c) begin
                    txn.crc_err = 1'b1;
                    if (!m_inj) fail($sformatf("%s: line CRC %h, expected %h", dir, w[i], c));
                end
                c = 16'hFFFF; pos = 0;
            end else begin
                c = crc16(c, w[i]); pos++; nd++;
            end
        return nd;
    endfunction

    task automatic decode_8d();
        logic [47:0] ca;
        logic [15:0] c, w [N];
        int ca_e, d0, line_w, k, nw;
        ca = {e_io[0], e_io[1], e_io[2], e_io[3], e_io[4], e_io[5]};
        if (ca[44:40] != 5'b11111) fail($sformatf("command %h: bits 4:0 must be 11111b", ca[47:40]));
        if (ca[15:3] != '0)        fail("reserved modifier bits 15:3 not zero");
        txn.rd = ca[47]; txn.sp = ca[46]; txn.linear = ca[45];
        txn.addr = {ca[39:16], ca[2:0]};
        txn.crc = m_crc; txn.line_sel = m_line;
        ca_e = m_crc ? 8 : 6;
        if (m_crc) begin
            c = 16'hFFFF;
            for (int i = 0; i < 3; i++) c = crc16(c, ca[47-16*i -: 16]);
            if ({e_io[6], e_io[7]} !== c) begin
                txn.crc_err = 1'b1;
                if (!m_inj) fail($sformatf("CA CRC %h, expected %h", {e_io[6], e_io[7]}, c));
            end
        end
        txn.lat2x = e_ds[ca_e - 1];
        d0     = ca_e + ((!txn.rd && txn.sp && reg_wr_lat0) ? 0 : 2 * LAT * (txn.lat2x ? 2 : 1));
        line_w = 8 << m_line;
        if (!txn.rd) begin
            for (k = ca_e; k < ne && e_coe[k] != 8'hFF; k++) ;
            if (k != d0) fail($sformatf("write data starts at CK edge %0d, latency says %0d", k, d0));
            nw = (ne - d0) / 2;
            for (int i = 0; i < nw; i++) begin
                w[i] = {e_io[d0 + 2*i], e_io[d0 + 2*i + 1]};
                if (e_ds[d0 + 2*i] || e_ds[d0 + 2*i + 1]) txn.any_mask = 1'b1;
            end
            txn.nwords = 8'(check_lines(w, nw, line_w, "write"));
        end else begin
            if (rd_edge != d0 + 1 && !m_inj) fail($sformatf("read strobe starts after CK edge %0d, latency says %0d", rd_edge - 1, d0));
            txn.nwords = 8'(check_lines(r_w, nr, line_w, "read"));
        end
    endtask

    task automatic decode_1s();
        int n = ne / 2, first, dummy;
        logic [7:0] b;
        for (int i = 0; i < 8; i++) txn.op[7-i] = e_io[2*i][0];
        for (int i = 0; i < 24 && 8 + i < n; i++) txn.baddr[23-i] = e_io[2*(8+i)][0];
        dummy = (txn.op == OP_SFDP) ? 8 : 0;
        first = 32 + dummy;
        if (txn.op inside {OP_READ, OP_SFDP}) begin
            for (int i = 0; i < n; i++)
                if (e_t1[2*i] != (i >= first)) begin
                    fail($sformatf("op %h: target IO[1] %s at cycle %0d, data expected from cycle %0d",
                                   txn.op, e_t1[2*i] ? "driven" : "not driven", i, first));
                    break;
                end
            txn.nbytes = 16'((n - first) / 8);
            if (txn.op == OP_SFDP)
                for (int k = 0; k < txn.nbytes; k++) begin
                    for (int j = 0; j < 8; j++) b[7-j] = e_io[2*(first + 8*k + j)][1];
                    if (b !== sfdp_ref(int'(txn.baddr) + k))
                        fail($sformatf("SFDP byte %h on the pins = %h, expected %h", txn.baddr + k, b,
                                       sfdp_ref(int'(txn.baddr) + k)));
                end
        end else begin
            for (int i = 0; i < n; i++)
                if (e_t1[2*i]) begin fail($sformatf("op %h: target drove IO[1]", txn.op)); break; end
            txn.nbytes = (txn.op == OP_WRVR) ? 16'((n - 32) / 8) : '0;
        end
    endtask
endmodule

`default_nettype wire
