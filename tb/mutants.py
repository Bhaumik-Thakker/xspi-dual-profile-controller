#!/usr/bin/env python3
"""Mutation check for the controller: each mutant makes one small change to the RTL, then the
testbench runs a few short seeds. A mutant is "killed" when any seed fails. Every mutant must be
killed; a survivor means a test is missing.

Usage (from the repo root):  python3 tb/mutants.py [SEEDS] [NTX]      default 2 seeds x 150 ops
       ONLY=3,14 python3 tb/mutants.py   runs only those mutants
The work is done in a scratch copy under /tmp; the sources are never touched.
"""
import concurrent.futures, os, shutil, subprocess, sys, tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEEDS = int(sys.argv[1]) if len(sys.argv) > 1 else 2
NTX = int(sys.argv[2]) if len(sys.argv) > 2 else 150
ONLY = {int(x) for x in os.environ.get("ONLY", "").split(",") if x}
C = "src/xspi_controller.sv"
C32 = "src/xspi_crc32.sv"

# (name, file, original text, mutated text, build with CRC32_ALT=1 (reflected, final XOR))
MUTANTS = [
    ("settings: 2nd opcode never inverted", C, "s_op2_inv ? ~op : op", "op", 0),
    ("settings: JEDEC CA44:40 = 00000", C, ": 5'b11111;", ": 5'b00000;", 0),
    ("settings: CA44:40 from the wrong address bits", C, "t_addr[31:27] : 5'b11111", "t_addr[30:26] : 5'b11111", 0),
    ("settings: writes accepted while busy", C, "cfg_we && state == IDLE", "cfg_we", 0),
    ("settings: latency field read back as 0", C, "{s_poll_lim, s_rd_to, 3'd0, s_lat}", "{s_poll_lim, s_rd_to, 8'd0}", 0),
    ("8D cmd: packed 13h/10h/D8h form never used", C, "cmd8 && !naddr[0]", "cmd8", 0),
    ("8D cmd: one CA cycle short", C, "cnt  <= CW'(naddr[2:1]) + CW'(1);", "cnt  <= CW'(naddr[2:1]);", 0),
    ("8D cmd: read bytes not swapped", C, "{rx_word[7:0], rx_word[15:8]}", "rx_word", 0),
    ("8D cmd: dummy cycles ignored", C, "!p2 && dummy != '0", "sdr && dummy != '0", 0),
    ("1S: one CA bit short", C, "CW'({naddr, 3'b000}) + CW'(8)", "CW'({naddr, 3'b000}) + CW'(7)", 0),
    ("CRC32: register not reset per attempt", C, "                        c32_q <= '1;\n", "", 0),
    ("CRC32: readback compare ignored", C, "(rb && rb_q != c32_out)", "1'b0", 0),
    ("CRC32: readback CA always counted", C, "(!rb || s_rb_cmd)", "1'b1", 0),
    ("CRC32: write data not counted", C, ": (state == XFER && t_wr)));", ": 1'b0));", 0),
    ("CRC32: read data counted during the readback", C, "c32_en  = crc32 && (rx_take ? !rb", "c32_en  = crc32 && (rx_take ? 1'b1", 0),
    ("CRC32: readback reads one word", C, "LW'(2)", "LW'(1)", 0),
    ("CRC32: readback at the request address", C, "rb ? s_rbaddr : addr", "addr", 0),
    ("CRC32: write mismatch retried", C, "fail && !wr && tries", "fail && tries", 0),
    ("CRC32: wrong polynomial", C32, "32'h1EDC6F41", "32'h04C11DB7", 0),
    ("CRC32: reflection ignored", C32, "if (REFLECT)", "if (1'b0)", 1),
    ("CRC32: final XOR ignored", C, "c32_q ^ CRC32_XOROUT", "c32_q", 1),
    ("poll: no timeout", C, "polls != s_poll_lim", "1'b1", 0),
    ("poll: mask ignored", C, "rd_data[15:0] & pmask", "rd_data[15:0]", 0),
    ("poll: timeout reported as read error", C, "(poll && busy) ? E_POLL", "(poll && busy) ? E_READ", 0),
    ("WR_LAT0 setting ignored", C, "(s_wr_lat0 || (t_sp && s_reg_wr_lat0))", "(t_sp && s_reg_wr_lat0)", 0),
    ("2x latency (DS HIGH) ignored", C, "ds_s[1] ? CW'({s_lat, 1'b0}) : CW'(s_lat)", "CW'(s_lat)", 0),
    ("retry limit off by one", C, "tries < TW'(MAX_RETRY)", "tries <= TW'(MAX_RETRY)", 0),
    ("CRC-16: read CRC word not checked", C, "bad     <= bad | (rx_word != crc_q);", "bad     <= bad;", 0),
    ("read timeout never flags", C, "                        bad   <= 1'b1;\n                        state <= end_st;", "                        state <= end_st;", 0),
    ("REG_WR_LAT0 setting ignored", C, "(t_sp && s_reg_wr_lat0)", "1'b0", 0),
    ("REG_WR_LAT0 also drops memory-write latency", C, "(t_sp && s_reg_wr_lat0)", "s_reg_wr_lat0", 0),
    ("CS timing: tCSS setting ignored", C, "state   <= (s_css != '0) ? PRE : CA;", "state   <= CA;", 0),
    ("CS timing: tCSS one cycle short", C, "if (tcnt == 4'd1) state <= CA;", "if (tcnt <= 4'd2) state <= CA;", 0),
    ("CS timing: tCSH setting ignored", C, "assign end_st = (s_csh != '0) ? POST : STOP;", "assign end_st = STOP;", 0),
    ("CS timing: tCSHI setting ignored", C, "START: if (gap_ok) begin", "START: begin", 0),
    ("CS timing: CSTIME fields read back swapped", C, "{20'd0, s_cshi, s_csh, s_css}", "{20'd0, s_csh, s_cshi, s_css}", 0),
]


def run(cmd, cwd, timeout):
    try:
        r = subprocess.run(cmd, cwd=cwd, shell=True, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired:
        return -1, "timeout"


def one(seed, build):
    rc, out = run(f"./vl/Vxspi_tb +seed={seed} +ntx={NTX}", build, 1800)
    return rc == 0 and "ALL TESTS PASSED" in out


def main():
    survivors = []
    for i, (name, path, old, new, alt) in enumerate(MUTANTS, 1):
        if ONLY and i not in ONLY:
            continue
        work = tempfile.mkdtemp(prefix="xspi_mut_")
        try:
            for d in ("src", "tb"):
                shutil.copytree(os.path.join(ROOT, d), os.path.join(work, d))
            shutil.copy(os.path.join(ROOT, "Makefile"), work)
            f = os.path.join(work, path)
            text = open(f).read()
            if text.count(old) != 1:
                print(f"{i:2d}. {name}: pattern found {text.count(old)} times, fix the mutant list")
                survivors.append(name)
                continue
            open(f, "w").write(text.replace(old, new))
            flag = "CRC32_ALT=1" if alt else ""
            rc, out = run(f"make bin {flag}", work, 1800)
            if rc != 0:
                print(f"{i:2d}. {name}: KILLED (does not build)")
                continue
            build = os.path.join(work, "build_alt" if alt else "build")
            with concurrent.futures.ThreadPoolExecutor(SEEDS) as ex:
                passed = list(ex.map(lambda s: one(s, build), range(1, SEEDS + 1)))
            if all(passed):
                print(f"{i:2d}. {name}: SURVIVED")
                survivors.append(name)
            else:
                print(f"{i:2d}. {name}: killed (seeds failing: {passed.count(False)}/{SEEDS})")
        finally:
            shutil.rmtree(work, ignore_errors=True)
        sys.stdout.flush()
    n = len(ONLY) if ONLY else len(MUTANTS)
    print(f"\n{n - len(survivors)}/{n} mutants killed")
    sys.exit(1 if survivors else 0)


if __name__ == "__main__":
    main()
