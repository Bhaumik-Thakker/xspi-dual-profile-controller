`timescale 1ns/1ps
`default_nettype none

// CRC-16 step for one 16-bit bus word, per JESD255 Annex B:
// polynomial 0x1021, MSB first, 16-bit input word (byte sent on CK rise = data_i[15:8]).
// Purely combinational. Seeding with 0xFFFF and resetting after each checksum is the caller's job.
module xspi_crc16 (
    input  logic [15:0] crc_i,
    input  logic [15:0] data_i,
    output logic [15:0] crc_o
);
    always_comb begin
        crc_o = crc_i;
        for (int i = 15; i >= 0; i--)
            crc_o = {crc_o[14:0], 1'b0} ^ ((crc_o[15] ^ data_i[i]) ? 16'h1021 : 16'h0000);
    end
endmodule

`default_nettype wire
