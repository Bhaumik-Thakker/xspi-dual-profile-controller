// Boot and device detection, as boot firmware would do it. The controller never guesses:
//   1. power-on reset; controller settings at reset = 1S-1S-1S
//   2. 9Fh in 1S with no dummy, 4 bytes: SEMPER answers 34h + ID at once; the W35N answers after
//      8 dummy cycles, so its EFh ID is in bytes 1-3 (byte 0 is a floating bus, not checked)
//   3. 5Ah SFDP header (3 address bytes, 8 dummy): signature and BFPT density if present
//   4. program the device and the controller settings, switch both to 8D
//   5. read the ID again in 8D; if it does not match, go back to 1S and report B_8D_FAIL
// An unknown ID leaves everything in 1S and reports B_UNKNOWN.
// Included inside module xspi_tb.

    task automatic boot(output int found, output boot_e res);
        logic [7:0] b [4];
        hw_reset();
`ifdef XSPI_NAND
        nand_sb_power_on();
        u_nand.op2_inv = 0;
`endif
`ifdef XSPI_NOR
        nor_sb_power_on();
        u_nor.rb_cmd = 0;
`endif
        found = -1;
        set_ctrl(0, mode_word(1'b0, 1'b0, 1'b0, 1'b0, CRC_NONE, 2'b00, 1'b0, 1'b0));
        xfer(0, 0, 0, 8'h9F, 0, 0, 0, 4);
        for (int i = 0; i < 4; i++) b[i] = rd_data[8*i +: 8];
        if (b[0] == NOR_ID[0] && b[1] == NOR_ID[1] && b[2] == NOR_ID[2])
            found = DEV_NOR;
        else if ((b[1] == NAND_ID[0] && b[2] == NAND_ID[1] && b[3] == NAND_ID[2]) ||
                 (b[1] == NAND_ID_1G[0] && b[2] == NAND_ID_1G[1] && b[3] == NAND_ID_1G[2]))
            found = DEV_NAND;
        if (found < 0) begin
            res = B_UNKNOWN;
            if (c_set[0][1]) fail("unknown ID: controller left 1S");
            return;
        end

        // SFDP
        xfer(0, 0, 0, 8'h5A, 3, 8, 0, 16);
        if (verbose) $display("[%0t] boot: ID %h %h %h %h, SFDP %h", $time, b[0], b[1], b[2], b[3], rd_data[127:0]);
        if (rd_data[31:0] == 32'h5044_4653) begin      // "SFDP", byte 0 = 'S'
            xfer(0, 0, 0, 8'h5A, 3, 8, 'h34, 4);
            if (found == DEV_NOR && rd_data[31:0] !== NOR_DENSITY) fail($sformatf("SFDP density %h", rd_data[31:0]));
            stim(BOOT_SFDP);
        end else
            stim(BOOT_NO_SFDP);

        res = B_OK;
`ifdef XSPI_NAND
        if (found == DEV_NAND) begin
            nand_set_feature(8'hA0, 8'h00);            // unlock all blocks
            nand_set_dummy(16);            // 9Dh dummy cycles
            n_dummy = 16;
            nand_to_8d();                              // VCR 00h = E7h, controller to 8D
            nand_settings();
            xfer(0, 0, 0, 8'h9F, 0, 8, 0, 4);           // no DS from a device still in 1S: err
            if (err || rd_data[23:0] != {NAND_ID[2], NAND_ID[1], NAND_ID[0]}) begin
                n_oct = 0;                             // back to 1S and check the device is there
                ncmd(8'h9F, 0, 0, 8, 3);
                if (rd_data[23:0] != {NAND_ID[2], NAND_ID[1], NAND_ID[0]}) fail("NAND lost after a failed 8D switch");
                res = B_8D_FAIL;
            end else
                stim(BOOT_NAND);
        end
`endif
`ifdef XSPI_NOR
        if (found == DEV_NOR) begin
            xfer(1, 0, 0, 8'h06, 0, 0, 0, 0);          // WREN
            xfer(1, 0, 0, 8'h71, 4, 0, NOR_REG_IFMODE, 1, 8'h01);   // WRARG: HyperBus mode
            r_hyper = 1;
            nor_settings();
            xfer(0, 1, 0, 8'h00, 0, 0, NOR_RA_ID, 2);
            if (err || rd_data[31:0] != {NOR_ID[2], 8'h00, NOR_ID[0], NOR_ID[1]}) begin
                r_hyper = 0;
                nor_settings();
                xfer(0, 0, 0, 8'h9F, 0, 0, 0, 3);
                if (rd_data[23:0] != {NOR_ID[2], NOR_ID[1], NOR_ID[0]}) fail("NOR lost after a failed 8D switch");
                res = B_8D_FAIL;
            end else begin
                hb(1, 1, 0, NOR_RA_ICEV, 1, 16'h0001);   // interface CRC on
                hb(0, 1, 0, NOR_RA_CRC, 2);              // plain read of the CRC: resets it
                r_crc32 = 1;
                stim(BOOT_NOR);
            end
        end
`endif
        if (res == B_8D_FAIL && c_set[0][1]) fail("failed 8D switch: controller left in 8D");
    endtask

    // Boot negative tests: no answer, wrong ID, device that ignores the switch.
    task automatic boot_negative();
        int found;
        boot_e res;
        dev = DEV_GEN;                                  // generic device: no 9Fh
        boot(found, res);
        if (res != B_UNKNOWN) fail("boot with no ID did not report unknown");
        stim(NEG_UNKNOWN_ID);
`ifdef XSPI_NAND
        dev = DEV_NAND;
        u_nand.id2 = 8'h99;
        boot(found, res);
        if (res != B_UNKNOWN) fail("boot with a wrong NAND ID did not report unknown");
        stim(NEG_WRONG_ID);
        u_nand.id2 = NAND_ID[2];
        u_nand.vcr_broken = 1;
        boot(found, res);
        if (found != DEV_NAND || res != B_8D_FAIL) fail("NAND failed 8D switch not reported");
        stim(NEG_8D_FAIL_NAND);
        u_nand.vcr_broken = 0;
`endif
`ifdef XSPI_NOR
        dev = DEV_NOR;
        u_nor.mode_broken = 1;
        boot(found, res);
        if (found != DEV_NOR || res != B_8D_FAIL) fail("NOR failed 8D switch not reported");
        stim(NEG_8D_FAIL_NOR);
        u_nor.mode_broken = 0;
`endif
    endtask
