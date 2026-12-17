`timescale 1ns/1ps
`default_nettype none

// Pin-level protocol checker (SVA). Binds to the board signals only, so it checks any
// controller/target pair. Sampled by an oversampling clock (smp_clk) that never coincides with
// a pin edge, so each sample sees settled values and $changed/$past see single pin events.
// Spec references are JESD251D (xSPI) unless noted.
module xspi_checker #(
    parameter int CSH_MIN = 2   // min CS# HIGH time between transactions, in smp_clk periods
) (
    input wire       smp_clk,
    input wire       rst_n,
    input wire       cs_n,
    input wire       ck,
    input wire       ds,
    input wire [7:0] c_io_oe,
    input wire [7:0] t_io_oe,
    input wire       c_ds_oe,
    input wire       t_ds_oe
);
    default clocking cb @(posedge smp_clk); endclocking

    int csh;   // samples since CS# rose
    always @(posedge smp_clk) csh <= cs_n ? csh + 1 : 0;

    // SPI mode 0: CK idles LOW and CS# changes only while CK is LOW (6.1, Fig. 4).
    a_ck_idle_low:    assert property (disable iff (!rst_n) cs_n |-> !ck)
        else $error("CK HIGH while CS# HIGH");
    a_cs_ck_low:      assert property (disable iff (!rst_n) $changed(cs_n) |-> !ck && !$past(ck))
        else $error("CS# changed while CK HIGH");
    a_ck_only_sel:    assert property (disable iff (!rst_n) $changed(ck) |-> !cs_n)
        else $error("CK toggled while CS# HIGH");
    // tCSH: minimum deselect time.
    a_csh_min:        assert property (disable iff (!rst_n) $fell(cs_n) |-> $past(csh) >= CSH_MIN)
        else $error("CS# HIGH time below %0d samples", CSH_MIN);

    // Bus ownership: one driver at a time, nothing driven while deselected.
    a_io_one_driver:  assert property (disable iff (!rst_n) (c_io_oe & t_io_oe) == 8'h00)
        else $error("IO driven by both sides");
    a_ds_one_driver:  assert property (disable iff (!rst_n) !(c_ds_oe && t_ds_oe))
        else $error("DS driven by both sides");
    a_t_quiet_desel:  assert property (disable iff (!rst_n) cs_n |-> t_io_oe == 8'h00 && !t_ds_oe)
        else $error("target drives while CS# HIGH");
    a_c_quiet_desel:  assert property (disable iff (!rst_n) cs_n |-> c_io_oe == 8'h00 && !c_ds_oe)
        else $error("controller drives while CS# HIGH");

    // Lane usage: 1S uses IO[0] host->device and IO[1] device->host (Table 3); 8D uses all 8.
    a_c_lanes:        assert property (disable iff (!rst_n) c_io_oe inside {8'h00, 8'h01, 8'hFF})
        else $error("controller IO enables %h are neither 1S nor 8D", c_io_oe);
    a_t_lanes:        assert property (disable iff (!rst_n) t_io_oe inside {8'h00, 8'h02, 8'hFF})
        else $error("target IO enables %h are neither 1S nor 8D", t_io_oe);

    // 8D read: DS is the read strobe and toggles with CK, edge aligned (6.4, Fig. 8).
    a_rd_strobe:      assert property (disable iff (!rst_n) t_io_oe == 8'hFF |-> t_ds_oe && ds == ck)
        else $error("8D read data without DS = CK");
    // 1S: DS is not used.
    a_1s_no_ds:       assert property (disable iff (!rst_n) c_io_oe == 8'h01 || t_io_oe == 8'h02 |-> !c_ds_oe && !t_ds_oe)
        else $error("DS driven in 1S-1S-1S");
    // 8D: the target only drives once the host has released the bus (turnaround in the latency).
    a_turnaround:     assert property (disable iff (!rst_n) $rose(t_io_oe == 8'hFF) |-> $past(c_io_oe) == 8'h00)
        else $error("no turnaround before target drive");

    c_1s_read:   cover property ($rose(t_io_oe == 8'h02));
    c_8d_read:   cover property ($rose(t_io_oe == 8'hFF));
    c_8d_write:  cover property ($rose(c_ds_oe));
    c_lat_2x:    cover property (t_ds_oe && ds && !(t_io_oe == 8'hFF));
endmodule

`default_nettype wire
