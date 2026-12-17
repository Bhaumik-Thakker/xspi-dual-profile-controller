`timescale 1ns/1ps
`default_nettype none

// Functional coverage. Explicit bins (no covergroups, so it runs on Verilator), sampled from:
//   - the monitor's pin-level transactions (protocol features actually seen on the bus),
//   - the controller request port (burst shapes the stimulus asked for),
//   - scenario counts kept by the testbench (fault injection results, mode switches), added at report.
// `report` prints every bin with its hit count and lists the holes.
module xspi_coverage import xspi_tb_pkg::*; #(
    parameter int MAX_WORDS = 64
) (
    input wire                     clk,
    input txn_t                    txn,
    input int                      txn_count,
    input wire                     req_fire,
    input wire                     req_sdr,
    input wire                     req_write,
    input wire                     req_wrap,
    input wire [26:0]              req_addr,
    input wire [7:0]               req_len,
    input wire [MAX_WORDS*2-1:0]   req_wmask,
    input wire                     crc_en,
    input wire [1:0]               crc_line,
    input int                      stim_hits [NBINS],  // scenario bin counts, from the testbench
    input wire                     report,
    output int                     holes
);
    int hits [NBINS];
    initial foreach (hits[i]) hits[i] = 0;

    function automatic void hit(input bin_e b);
        hits[b]++;
    endfunction

    // Pin-level transactions
    always @(txn_count) if (txn_count > 0) begin
        if (txn.sdr) begin
            case (txn.op)
                OP_WREN: hit(OP_06_WREN);
                OP_READ: hit(OP_03_READ);
                OP_SFDP: begin
                    hit(OP_5A_SFDP);
                    if (txn.baddr < 'h18)                          hit(SFDP_HEADER);
                    if (txn.baddr < 'h54 && txn.baddr + txn.nbytes > 'h30) hit(SFDP_BFPT);
                    if (txn.baddr < 'h6C && txn.baddr + txn.nbytes > 'h60) hit(SFDP_PROFILE2);
                    if (txn.baddr + txn.nbytes > 'h6C)             hit(SFDP_UNUSED);
                end
                OP_WRVR: hit(OP_81_WRVR);
                default: hit(NEG_1S_BAD_OP);
            endcase
            if (txn.op == OP_SFDP && txn.baddr >= 'h80) hit(NEG_SFDP_HIGH_ADDR);
        end else begin
            hit(bin_e'((txn.rd ? RD_NOCRC_1X : WR_NOCRC_1X) + 2*txn.crc + txn.lat2x));
            hit(txn.sp ? (txn.rd ? REG_RD : REG_WR) : (txn.rd ? MEM_RD : MEM_WR));
            hit(txn.linear ? BURST_LINEAR : BURST_WRAP);
            if (txn.crc)      hit(bin_e'(LINE_16B + txn.line_sel));
            if (txn.any_mask) hit(DS_MASK_SEEN);
            if (txn.crc_err)  hit(BUS_CRC_ERR);
        end
    end

    // Request port
    always @(posedge clk) if (req_fire && !req_sdr) begin
        logic part, full;
        hit(req_len == 1 ? LEN_1 : req_len < 8 ? LEN_2_7 : req_len == 8 ? LEN_8 :
            req_len < MAX_WORDS ? LEN_9_63 : LEN_64);
        if (req_wrap) hit(bin_e'(WRAP_OFS_0 + req_addr[2:0]));
        if (crc_en && (req_len & ((8 << crc_line) - 1)) != 0) begin
            hit(CRC_PADDED);
            hit(bin_e'(X_PAD_16B + crc_line));   // a 128 B line is padded whenever len < 64
        end
        if (req_write) begin
            part = 0; full = 0;
            for (int i = 0; i < req_len; i++) begin
                part |= ^req_wmask[2*i +: 2];
                full |= &req_wmask[2*i +: 2];
            end
            hit(full ? MASK_WORD : part ? MASK_BYTE : MASK_NONE);
            if (crc_en && req_wrap && (part || full)) hit(X_CRC_WRAP_MASK);
        end
    end

    always @(posedge report) begin
        holes = 0;
        foreach (hits[i]) hits[i] += stim_hits[i];
        $display("\n---------------- functional coverage ----------------");
        for (int i = 0; i < NBINS; i++) begin
            $display("  %-48s %6d%s", bin_name(bin_e'(i)), hits[i], hits[i] ? "" : "   <-- HOLE");
            if (!hits[i]) holes++;
        end
        $display("  %0d of %0d bins hit (%0d%%)", NBINS - holes, NBINS, 100 * (NBINS - holes) / NBINS);
        $display("------------------------------------------------------");
    end
endmodule

`default_nettype wire
