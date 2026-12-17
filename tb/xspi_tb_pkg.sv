`timescale 1ns/1ps

// Shared testbench types and reference functions. Everything here is written from the specs,
// independently of the RTL, so the monitor and scoreboard do not inherit RTL mistakes.
package xspi_tb_pkg;

    localparam logic [7:0] OP_WREN = 8'h06, OP_READ = 8'h03, OP_SFDP = 8'h5A, OP_WRVR = 8'h81;

    // One transaction as seen on the pins (built by xspi_monitor at CS# rise).
    typedef struct packed {
        logic        sdr;        // 1S-1S-1S
        // 8D-8D-8D
        logic        rd;         // command R/W# = 1
        logic        sp;         // register space
        logic        linear;     // burst type
        logic [26:0] addr;       // word address
        logic        lat2x;      // DS HIGH at the end of CA
        logic        crc;        // CRC expected for this transaction
        logic [1:0]  line_sel;   // CRC line length code
        logic [7:0]  nwords;     // data words on the bus (pads included, CRC words excluded)
        logic        any_mask;   // a write data byte was masked on DS
        logic        crc_err;    // a CRC on the bus did not match
        // 1S-1S-1S
        logic [7:0]  op;
        logic [23:0] baddr;
        logic [15:0] nbytes;
    } txn_t;

    // JESD255 CRC-16: x^16 + x^12 + x^5 + 1, MSB first.
    function automatic logic [15:0] crc16(input logic [15:0] c, input logic [15:0] d);
        for (int i = 15; i >= 0; i--)
            c = {c[14:0], 1'b0} ^ ((c[15] ^ d[i]) ? 16'h1021 : 16'h0000);
        return c;
    endfunction

    // ------------------------------------------------------------------ device constants
    // Winbond W35N (confirmed: Linux spinand driver, W35N01JW datasheet brief).
    localparam logic [7:0] NAND_ID    [3] = '{8'hEF, 8'hDF, 8'h23};   // W35N04JW
    localparam logic [7:0] NAND_ID_1G [3] = '{8'hEF, 8'hDC, 8'h21};   // W35N01JW (fallback part)
    localparam logic [7:0] NAND_SR_BUSY = 8'h01, NAND_SR_WEL = 8'h02, NAND_SR_EFAIL = 8'h04, NAND_SR_PFAIL = 8'h08;
    localparam int         NAND_PAGE = 4224;

    // Infineon SEMPER S26HS01GT. Manufacturer 34h is Infineon's; the rest are PLACEHOLDERS until the
    // datasheet transaction/register tables are copied in (only the testbench uses them).
    localparam logic [7:0]  NOR_ID [3]     = '{8'h34, 8'h2B, 8'h1B};
    localparam logic [31:0] NOR_DENSITY    = 32'h3FFF_FFFF;           // 1 Gb, in bits - 1
    localparam logic [31:0] NOR_REG_CFR1V  = 32'h0080_0002;           // SPI WRARG addresses
    localparam logic [31:0] NOR_REG_IFMODE = 32'h0080_0006;
    localparam logic [31:0] NOR_REG_ICEV   = 32'h0080_0008;           // confirmed address
    localparam int          NOR_RA_STR1V = 'h00, NOR_RA_CFR1V = 'h02, NOR_RA_ICEV = 'h08,   // HyperBus
                            NOR_RA_ID    = 'h10, NOR_RA_CRC   = 'h20;                       // register words
    localparam logic [7:0]  NOR_SR_BUSY = 8'h01, NOR_SR_WRPGEN = 8'h02, NOR_SR_ERSERR = 8'h20, NOR_SR_PRGERR = 8'h40;

    // Controller settings (see src/xspi_controller.sv), built independently of the RTL.
    localparam logic [1:0] CRC_NONE = 2'b00, CRC16 = 2'b01, CRC32 = 2'b10;
    function automatic logic [31:0] mode_word(input bit p2, input bit oct, input bit op2_inv, input bit ca_addr,
                                              input logic [1:0] crc, input logic [1:0] line, input bit rb_cmd,
                                              input bit wr_lat0, input bit reg_wr_lat0 = 1'b0);
        return {21'd0, reg_wr_lat0, wr_lat0, rb_cmd, line, crc, ca_addr, op2_inv, oct, p2};
    endfunction
    function automatic logic [31:0] cstime_word(input int css, input int csh, input int cshi);
        return {20'd0, 4'(cshi), 4'(csh), 4'(css)};
    endfunction
    function automatic logic [31:0] timing_word(input int lat, input int rd_to, input int poll_lim);
        return {16'(poll_lim), 8'(rd_to), 3'd0, 5'(lat)};
    endfunction

    // CRC-32C (0x1EDC6F41) over one byte; REFLECT/XOROUT must match the controller parameters.
    function automatic logic [31:0] crc32_byte(input logic [31:0] c, input logic [7:0] d, input bit reflect);
        for (int i = 0; i < 8; i++)
            if (reflect) c = (c >> 1) ^ ((c[0] ^ d[i]) ? 32'h82F63B78 : 32'h0);
            else         c = (c << 1) ^ ((c[31] ^ d[7-i]) ? 32'h1EDC6F41 : 32'h0);
        return c;
    endfunction
    function automatic logic [31:0] crc32_word(input logic [31:0] c, input logic [15:0] w, input bit reflect);
        return crc32_byte(crc32_byte(c, w[15:8], reflect), w[7:0], reflect);
    endfunction

    // Expected SFDP contents (JESD216H), for LAT = 6 and a 4096-bit memory space.
    function automatic logic [7:0] sfdp_ref(input int a);
        case (a)
            'h00: return 8'h53;  'h01: return 8'h46;  'h02: return 8'h44;  'h03: return 8'h50;  // "SFDP"
            'h04: return 8'h0C;  'h05: return 8'h01;  'h06: return 8'h01;                       // rev, NPH
            'h08: return 8'h00;  'h09: return 8'h00;  'h0A: return 8'h01;  'h0B: return 8'h09;  // BFPT hdr
            'h0C: return 8'h30;  'h0D: return 8'h00;  'h0E: return 8'h00;
            'h10: return 8'h06;  'h11: return 8'h00;  'h12: return 8'h01;  'h13: return 8'h03;  // FF06 hdr
            'h14: return 8'h60;  'h15: return 8'h00;  'h16: return 8'h00;
            'h30: return 8'hE3;  'h32: return 8'h88;                                            // BFPT
            'h35: return 8'h0F;  'h36: return 8'h00;  'h37: return 8'h00;
            'h38, 'h39, 'h3A, 'h3B, 'h3C, 'h3D, 'h3E, 'h3F: return 8'h00;
            'h40: return 8'hEE;  'h44: return 8'h00;  'h45: return 8'h00;
            'h48: return 8'h00;  'h49: return 8'h00;
            'h4C, 'h4D, 'h4E, 'h4F, 'h50, 'h51, 'h52, 'h53: return 8'h00;
            'h60: return 8'h20;  'h61: return 8'h00;  'h62: return 8'h80;                       // Profile 2.0
            'h64: return 8'h00;  'h65: return 8'h03;  'h66: return 8'h00;  'h67: return 8'h00;
            'h68: return 8'h00;  'h69: return 8'h03;  'h6A: return 8'h0C;  'h6B: return 8'h30;
            default: return 8'hFF;
        endcase
    endfunction

    typedef enum int {B_OK, B_UNKNOWN, B_8D_FAIL} boot_e;   // boot result

    // Functional coverage bins (names and sampling in xspi_coverage).
    typedef enum int {
        // 8D pin-level
        RD_NOCRC_1X, RD_NOCRC_2X, RD_CRC_1X, RD_CRC_2X,
        WR_NOCRC_1X, WR_NOCRC_2X, WR_CRC_1X, WR_CRC_2X,
        REG_RD, REG_WR, MEM_RD, MEM_WR, BURST_LINEAR, BURST_WRAP,
        LINE_16B, LINE_32B, LINE_64B, LINE_128B, DS_MASK_SEEN, BUS_CRC_ERR,
        // 1S pin-level
        OP_06_WREN, OP_03_READ, OP_5A_SFDP, OP_81_WRVR,
        SFDP_HEADER, SFDP_BFPT, SFDP_PROFILE2, SFDP_UNUSED,
        // request port (8D)
        LEN_1, LEN_2_7, LEN_8, LEN_9_63, LEN_64,
        WRAP_OFS_0, WRAP_OFS_1, WRAP_OFS_2, WRAP_OFS_3, WRAP_OFS_4, WRAP_OFS_5, WRAP_OFS_6, WRAP_OFS_7,
        MASK_NONE, MASK_BYTE, MASK_WORD, CRC_PADDED,
        // scenarios (testbench)
        INJ_RD_DATA, INJ_CA_WR, INJ_CA_RD, INJ_WR_DATA, RETRY_RECOVERED, RETRY_EXHAUSTED,
        MODE_TO_8D, MODE_TO_1S, DEP_BROKEN, WRVR_NO_WEL, INT_ASSERTED, INT_MASKED, STATUS_W1C,
        // negative tests
        NEG_1S_BAD_OP, NEG_SFDP_HIGH_ADDR, NEG_8D_BAD_CMD, NEG_ABORT_WRITE, NEG_ABORT_READ,
        NEG_RESET_MIDRUN, NEG_RESERVED_BITS, NEG_WEL_KEPT,
        // cross bins on the generic device
        X_PAD_16B, X_PAD_32B, X_PAD_64B, X_PAD_128B, X_CRC_WRAP_MASK,
        X_INJ_LINE2_16B, X_INJ_LINE2_32B, X_INJ_LINE2_64B,
        X_2X_RETRY, X_EXHAUSTED_TWICE, X_BACK_TO_BACK,
        // controller paths and settings
        SET_READBACK, PATH_1S_P1, PATH_8D_P1, PATH_1S_P2, PATH_8D_P2,
        OP2_REPEAT, OP2_INVERT, OP2_PACKED, CA_JEDEC, CA_HYPERBUS, CA_HIGH_BITS, WR_LAT0,
        REG_WR_LAT0, CS_TIMING,
        // boot and detection
        BOOT_NAND, BOOT_NOR, BOOT_NO_SFDP, BOOT_SFDP, NEG_UNKNOWN_ID, NEG_WRONG_ID,
        NEG_8D_FAIL_NAND, NEG_8D_FAIL_NOR,
        // NAND commands and results
        N_RESET, N_ID_1S, N_ID_8D, N_WREN_WRDI, N_GETF_1S, N_GETF_8D, N_SETF_1S, N_SETF_8D,
        N_VCR_1S, N_VCR_8D, N_PAGE_READ_1S, N_PAGE_READ_8D, N_CACHE_READ_1S, N_CACHE_READ_8D,
        N_LOAD_1S, N_LOAD_8D, N_RAND_LOAD, N_PROG_1S, N_PROG_8D, N_ERASE_1S, N_ERASE_8D,
        N_DIE_2_3, N_ALL_DUMMY, N_8D_TO_1S, N_ODD_READ_8D, N_PFAIL, N_EFAIL, N_BUSY_IGNORED, N_NO_WEL,
        // NOR commands and results
        R_SPI_ID, R_SPI_SFDP, R_SPI_WRARG, R_RD_LINEAR, R_RD_WRAP, R_RD_REG, R_WR_REG, R_WREN,
        R_PROG_WORD, R_PROG_BUF, R_BUF_LIMIT, R_ERASE, R_PROG_AND, R_PFAIL, R_EFAIL, R_CLEAR,
        R_LATENCY_SET, R_WR_BUSY_IGNORED,
        // CRC32 readback and busy polling
        C32_MATCH, C32_RD_RETRY_OK, C32_RD_EXHAUSTED, C32_WR_MISMATCH, C32_RB_CORRUPT, C32_RB_CMD,
        POLL_BUSY_NAND, POLL_BUSY_NOR, POLL_TIMEOUT_NAND, POLL_TIMEOUT_NOR,
        NEG_OP2_MISMATCH,
        NBINS
    } bin_e;

    function automatic string bin_name(input bin_e b);
        case (b)
            RD_NOCRC_1X: return "8D read,  CRC off, 1x";        RD_NOCRC_2X: return "8D read,  CRC off, 2x";
            RD_CRC_1X:   return "8D read,  CRC on,  1x";        RD_CRC_2X:   return "8D read,  CRC on,  2x";
            WR_NOCRC_1X: return "8D write, CRC off, 1x";        WR_NOCRC_2X: return "8D write, CRC off, 2x";
            WR_CRC_1X:   return "8D write, CRC on,  1x";        WR_CRC_2X:   return "8D write, CRC on,  2x";
            REG_RD: return "register space read";   REG_WR: return "register space write";
            MEM_RD: return "memory space read";     MEM_WR: return "memory space write";
            BURST_LINEAR: return "linear burst";    BURST_WRAP: return "wrapped burst";
            LINE_16B: return "CRC line 16 B";  LINE_32B: return "CRC line 32 B";
            LINE_64B: return "CRC line 64 B";  LINE_128B: return "CRC line 128 B";
            DS_MASK_SEEN: return "write byte mask on DS";  BUS_CRC_ERR: return "CRC mismatch on the bus";
            OP_06_WREN: return "1S 06h WREN";  OP_03_READ: return "1S 03h Read";
            OP_5A_SFDP: return "1S 5Ah Read SFDP";  OP_81_WRVR: return "1S 81h Write Volatile Register";
            SFDP_HEADER: return "SFDP header read";  SFDP_BFPT: return "SFDP BFPT read";
            SFDP_PROFILE2: return "SFDP Profile 2.0 table read";  SFDP_UNUSED: return "SFDP unused area read";
            LEN_1: return "length 1 word";  LEN_2_7: return "length 2-7 words";  LEN_8: return "length 8 words";
            LEN_9_63: return "length 9-63 words";  LEN_64: return "length 64 words";
            WRAP_OFS_0: return "wrap start offset 0";  WRAP_OFS_1: return "wrap start offset 1";
            WRAP_OFS_2: return "wrap start offset 2";  WRAP_OFS_3: return "wrap start offset 3";
            WRAP_OFS_4: return "wrap start offset 4";  WRAP_OFS_5: return "wrap start offset 5";
            WRAP_OFS_6: return "wrap start offset 6";  WRAP_OFS_7: return "wrap start offset 7";
            MASK_NONE: return "write, no byte masked";  MASK_BYTE: return "write, some bytes masked";
            MASK_WORD: return "write, a whole word masked";  CRC_PADDED: return "CRC burst padded to the line";
            INJ_RD_DATA: return "inject: read data error";  INJ_CA_WR: return "inject: CA CRC error on write";
            INJ_CA_RD: return "inject: CA CRC error on read";  INJ_WR_DATA: return "inject: write data error";
            RETRY_RECOVERED: return "read retry recovered";  RETRY_EXHAUSTED: return "read retries exhausted";
            MODE_TO_8D: return "switch 1S -> 8D";  MODE_TO_1S: return "switch 8D -> 1S (Enter Default Protocol Mode)";
            DEP_BROKEN: return "broken Enter Default Protocol Mode sequence";  WRVR_NO_WEL: return "81h ignored without WREN";
            INT_ASSERTED: return "INT# asserted";  INT_MASKED: return "INT# masked by CRC_IMASK";
            STATUS_W1C: return "STATUS write-1-to-clear";
            NEG_1S_BAD_OP: return "neg: unsupported 1S opcode ignored";  NEG_SFDP_HIGH_ADDR: return "neg: SFDP read above the table";
            NEG_8D_BAD_CMD: return "neg: bad 8D command ignored";  NEG_ABORT_WRITE: return "neg: CS# cut short during a write";
            NEG_ABORT_READ: return "neg: CS# cut short during a read";  NEG_RESET_MIDRUN: return "neg: reset mid-run";
            NEG_RESERVED_BITS: return "neg: reserved register bits read 0";  NEG_WEL_KEPT: return "neg: WEL kept across other commands";
            X_PAD_16B: return "x: CRC 16 B line, partial padding";   X_PAD_32B: return "x: CRC 32 B line, partial padding";
            X_PAD_64B: return "x: CRC 64 B line, partial padding";   X_PAD_128B: return "x: CRC 128 B line, partial padding";
            X_CRC_WRAP_MASK: return "x: CRC on, wrapped, byte-masked write";
            X_INJ_LINE2_16B: return "x: data error in 2nd+ line, 16 B";    X_INJ_LINE2_32B: return "x: data error in 2nd+ line, 32 B";
            X_INJ_LINE2_64B: return "x: data error in 2nd+ line, 64 B";
            X_2X_RETRY: return "x: 2x latency read retried";  X_EXHAUSTED_TWICE: return "x: retries exhausted twice in a seed";
            X_BACK_TO_BACK: return "x: back-to-back requests, no idle gap";
            SET_READBACK: return "settings registers read back";
            PATH_1S_P1: return "path: 1S, Profile 1.0";  PATH_8D_P1: return "path: 8D, Profile 1.0";
            PATH_1S_P2: return "path: 1S, Profile 2.0";  PATH_8D_P2: return "path: 8D, Profile 2.0";
            OP2_REPEAT: return "8D opcode sent twice";  OP2_INVERT: return "8D opcode + inverted opcode";
            OP2_PACKED: return "8D packed row (odd address bytes)";
            CA_JEDEC: return "CA 44:40 = 11111b";  CA_HYPERBUS: return "CA 44:40 = address";
            CA_HIGH_BITS: return "CA 44:40 address bits non-zero";  WR_LAT0: return "Profile 2.0 write, no latency";
            REG_WR_LAT0: return "Profile 2.0 register write, no latency";
            CS_TIMING: return "CS# setup/hold/high time programmed";
            BOOT_NAND: return "boot: W35N found, 8D";  BOOT_NOR: return "boot: SEMPER found, 8D + CRC32";
            BOOT_NO_SFDP: return "boot: no SFDP, ID table used";  BOOT_SFDP: return "boot: SFDP signature and density";
            NEG_UNKNOWN_ID: return "neg: no/unknown ID stays in 1S";  NEG_WRONG_ID: return "neg: wrong ID stays in 1S";
            NEG_8D_FAIL_NAND: return "neg: NAND 8D switch failed, back to 1S";
            NEG_8D_FAIL_NOR: return "neg: NOR 8D switch failed, back to 1S";
            N_RESET: return "NAND FFh reset";  N_ID_1S: return "NAND 9Fh ID, 1S";  N_ID_8D: return "NAND 9Fh ID, 8D";
            N_WREN_WRDI: return "NAND 06h/04h";  N_GETF_1S: return "NAND 0Fh get feature, 1S";
            N_GETF_8D: return "NAND 0Fh get feature, 8D";  N_SETF_1S: return "NAND 1Fh set feature, 1S";
            N_SETF_8D: return "NAND 1Fh set feature, 8D";  N_VCR_1S: return "NAND 81h VCR, 1S";
            N_VCR_8D: return "NAND 81h VCR, 8D";  N_PAGE_READ_1S: return "NAND 13h page read, 1S";
            N_PAGE_READ_8D: return "NAND 13h page read, 8D";  N_CACHE_READ_1S: return "NAND 03h/0Bh cache read, 1S";
            N_CACHE_READ_8D: return "NAND 9Dh cache read, 8D";  N_LOAD_1S: return "NAND 02h program load, 1S";
            N_LOAD_8D: return "NAND C2h program load, 8D";  N_RAND_LOAD: return "NAND 84h/C4h random load";
            N_PROG_1S: return "NAND 10h program execute, 1S";  N_PROG_8D: return "NAND 10h program execute, 8D";
            N_ERASE_1S: return "NAND D8h erase, 1S";  N_ERASE_8D: return "NAND D8h erase, 8D";
            N_DIE_2_3: return "NAND die 2/3 reached in 8D";  N_ALL_DUMMY: return "NAND all 6 VCR dummy settings";
            N_8D_TO_1S: return "NAND VCR back to 1S";  N_ODD_READ_8D: return "NAND odd-length 8D read";
            N_PFAIL: return "NAND P-FAIL";  N_EFAIL: return "NAND E-FAIL";
            N_BUSY_IGNORED: return "NAND command ignored while busy";  N_NO_WEL: return "NAND program without WEL ignored";
            R_SPI_ID: return "NOR SPI 9Fh";  R_SPI_SFDP: return "NOR SPI 5Ah";  R_SPI_WRARG: return "NOR SPI 71h WRARG";
            R_RD_LINEAR: return "NOR linear memory read";  R_RD_WRAP: return "NOR wrapped memory read";
            R_RD_REG: return "NOR register read";  R_WR_REG: return "NOR register write";  R_WREN: return "NOR write enable";
            R_PROG_WORD: return "NOR word program";  R_PROG_BUF: return "NOR buffer program";
            R_BUF_LIMIT: return "NOR program buffer limit";  R_ERASE: return "NOR sector erase to FFFFh";
            R_PROG_AND: return "NOR program only clears bits";  R_PFAIL: return "NOR PRGERR";  R_EFAIL: return "NOR ERSERR";
            R_CLEAR: return "NOR clear status";  R_LATENCY_SET: return "NOR CFR1V latency changed";
            R_WR_BUSY_IGNORED: return "NOR write ignored while busy";
            C32_MATCH: return "CRC32 readback matched";  C32_RD_RETRY_OK: return "CRC32 read mismatch, retry recovered";
            C32_RD_EXHAUSTED: return "CRC32 read retries exhausted";  C32_WR_MISMATCH: return "CRC32 write mismatch reported";
            C32_RB_CORRUPT: return "CRC32 readback word corrupted";  C32_RB_CMD: return "CRC32 readback CA counted";
            POLL_BUSY_NAND: return "poll: NAND busy, re-read";  POLL_BUSY_NOR: return "poll: NOR busy, re-read";
            POLL_TIMEOUT_NAND: return "poll: NAND busy never clears";  POLL_TIMEOUT_NOR: return "poll: NOR busy never clears";
            NEG_OP2_MISMATCH: return "neg: 8D opcode byte mismatch ignored";
            default: return "?";
        endcase
    endfunction

endpackage
