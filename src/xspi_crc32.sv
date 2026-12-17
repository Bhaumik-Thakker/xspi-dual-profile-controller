`timescale 1ns/1ps
`default_nettype none

// CRC-32 step for one 16-bit bus word (byte sent on CK rise = data_i[15:8], processed first).
// Polynomial 0x1EDC6F41 (CRC-32C), as used by the SEMPER interface CRC.
//   REFLECT = 0: each byte MSB first, register shifts left.
//   REFLECT = 1: each byte LSB first, register shifts right (reflected polynomial 0x82F63B78).
// Purely combinational. Seeding (FFFFFFFFh) and the final XOR are the caller's job.
module xspi_crc32 #(
    parameter bit REFLECT = 1'b0
) (
    input  logic [31:0] crc_i,
    input  logic [15:0] data_i,
    output logic [31:0] crc_o
);
    localparam logic [31:0] POLY     = 32'h1EDC6F41;
    localparam logic [31:0] POLY_REV = 32'h82F63B78;

    always_comb begin
        crc_o = crc_i;
        for (int k = 1; k >= 0; k--)            // high byte first
            for (int i = 0; i < 8; i++)
                if (REFLECT)
                    crc_o = {1'b0, crc_o[31:1]} ^ ((crc_o[0] ^ data_i[8*k + i]) ? POLY_REV : 32'h0);
                else
                    crc_o = {crc_o[30:0], 1'b0} ^ ((crc_o[31] ^ data_i[8*k + 7 - i]) ? POLY : 32'h0);
    end
endmodule

`default_nettype wire
