# xSPI dual-profile controller

[![CI](https://github.com/Bhaumik-Thakker/xspi-dual-profile-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/Bhaumik-Thakker/xspi-dual-profile-controller/actions/workflows/ci.yml)

A synthesizable SystemVerilog xSPI controller that drives two kinds of real flash part from one
RTL block, chosen by settings registers that boot software writes:

- **Octal SPI NAND** in the style of the Winbond W35N04JW (xSPI Profile 1.0, command based, no bus CRC)
- **HyperBus NOR** in the style of the Infineon SEMPER S26HS01GT (Profile 2.0, interface CRC32
  read back after each transfer)

It also drives a generic Profile 2.0 device with inline CRC-16 (JESD255 style), which is included
as a testbench model. The repo comes with a self-checking Verilator testbench: behavioural models
of all three devices, a bus fault injector, functional and code coverage, and a mutation check.

> The device models are written from public datasheet behaviour and are **not** vendor models.
> No JEDEC standard text is included; comments only cite section numbers.

## Features
- Only the controller is RTL; everything under `tb/` is verification code.
- **Settings registers** (written only while idle): profile, bus mode, CRC type, CRC-16 line,
  opcode repeat or invert, CA44:40 source, readback options, latency, read timeout, poll limit.
- **Profile 1.0 in 8D**: the 1S command path on all 8 lines, both edges, read data captured with DS.
  The opcode goes out twice (W35N) or as opcode + inverted opcode. With an odd address byte count
  the top address byte takes the second opcode slot (W35N "packed" 13h page read on dies 2-3).
- **CRC32 engine** (poly 1EDC6F41h): tracks command, address and data words of each attempt, then
  reads the device CRC (2-word register read at RBADDR) and compares. A read that fails is retried
  (MAX_RETRY); a write that fails ends with err_code 2 and is not repeated (NOR program/erase is not
  safe to repeat). Parameters `CRC32_REFLECT`, `CRC32_XOROUT`; setting RB_CMD says whether the
  readback's own CA counts.
- **Busy polling**: a read request with `req_poll` repeats until `rd_data & req_poll_mask` is 0 or
  POLL_LIMIT repeats pass (err_code 3).
- Inline CRC-16 (JESD255 style) for the generic Profile 2.0 model.

## Settings registers (cfg_addr)
| Addr | Name | Bits (reset) |
|---|---|---|
| 0 | MODE | [0] PROFILE2, [1] OCTAL (8D), [2] OP2_INV, [3] CA_ADDR (CA44:40 = address[31:27], else 11111b), [5:4] CRC (00 none, 01 CRC-16, 10 CRC32), [7:6] CRC-16 line (16/32/64/128 B), [8] RB_CMD, [9] WR_LAT0 (Profile 2.0 writes without latency), [10] REG_WR_LAT0 (Profile 2.0 register-space writes without latency, HyperRAM style). Reset 0 = 1S. |
| 1 | TIMING | [4:0] LATENCY (6), [15:8] RD_TIMEOUT in clk (8), [31:16] POLL_LIMIT (1000) |
| 2 | RBADDR | CRC32 readback register address (0) |
| 3 | CSTIME | CS# timing in clk cycles (half a CK) added to the built-in minimum: [3:0] CSS (CS# LOW to first CK edge), [7:4] CSH (last CK edge or DS word to CS# HIGH), [11:8] CSHI (minimum CS# HIGH time between transactions). Reset 0. |

Request port: `req_op`, `req_naddr` (0-4 bytes), `req_dummy` (0-31 cycles) are per request on the
command path, because the NAND changes them per opcode. `err_code`: 1 read bad after retries,
2 CRC32 write mismatch, 3 poll timeout.

## Layout
```
src/xspi_crc16.sv        CRC-16 step (x^16+x^12+x^5+1)
src/xspi_crc32.sv        CRC-32 step, 1EDC6F41h, optional reflection
src/xspi_controller.sv   controller (clk = 2x CK)
tb/xspi_target.sv        generic Profile 2.0 model (inline CRC-16)
tb/xspi_nand_model.sv    W35N behavioural model: 1S + octal DDR, VCR, cache read, program load/
                         execute, erase, BUSY timing, SR3, failing blocks, fault knobs
tb/xspi_nor_model.sv     SEMPER behavioural model: SPI power-up, HyperBus CA, CFR1V latency,
                         STR1V polling, NOR rules (erase to FFFFh, program clears bits, 256-word
                         buffer), CRC32 tracking and readback, fault knobs
tb/xspi_tb_pkg.sv        shared constants, CRC references, coverage bin list
tb/xspi_tb.sv            board, fault injector, CS# abort, request driver, phases, model counters
tb/test_gen.svh          directed/negative/random tests on the generic model
tb/test_nand.svh         NAND firmware tasks, scoreboard, directed ND1-ND8, negative NN1-NN5, random
tb/test_nor.svh          NOR firmware tasks, scoreboard, directed RD1-RD7, negative RN1-RN6, random
tb/boot.svh              boot flow per model and the boot negative tests
tb/xspi_checker.sv, xspi_monitor.sv, xspi_coverage.sv   pin checker, decoder, coverage
results/                 logs from the last full regression, coverage and mutation runs
tb/cov_main.cpp, cov_report.py   code coverage main and RTL-only report
tb/mutants.py            RTL mutants; each must make the testbench fail
```

## Running (Verilator 5.020+, Yosys 0.33+)
```
make lint                      # Verilator -Wall on the controller
make sim SEED=1 NTX=600        # generic, NAND and NOR phases
make regress SEEDS=20 NTX=600  # parallel; a seed passes only with 0 coverage holes
make sim CRC32_ALT=1           # same, with reflected CRC32 and final XOR FFFFFFFFh (build_alt/)
make cov SEEDS=20 NTX=600      # line/branch/toggle coverage of the RTL, holes listed
make mutants                   # 36 mutants, 2 seeds x 150 ops each
make synth                     # Yosys
```

## Boot flow (tb/boot.svh)
1S 9Fh ID + 5Ah SFDP -> pick the device -> program the settings -> switch the chip to 8D
(NAND: WREN + VCR 00h = E7h, VCR 01h dummy; NOR: HyperBus mode, CFR1V latency, ICEV CRC on) ->
switch the controller to 8D -> read the ID again in 8D. Unknown ID stays in 1S and reports an
error; a failed 8D re-read goes back to 1S and reports an error.

## Results (see `results/`)
- 20/20 seeds pass at 600 random ops per phase, 157/157 functional bins hit in every seed.
- 8/8 seeds pass with `CRC32_ALT=1` (reflected CRC32, final XOR FFFFFFFFh).
- Code coverage (20 seeds, measured before the CSTIME/REG_WR_LAT0 change; rerun with `make cov`):
  controller branch 38/38, line 49/50, toggle 1019/1072; CRC-16 and CRC-32 100% line and toggle.
  Waivers below.
- Mutants: 36/36 killed (`mutants.txt`).
- Lint clean (-Wall). Yosys clean, about 32.7k generic cells (MAX_WORDS = 64).

### Coverage waivers
| Point | Why |
|---|---|
| controller `default: state <= IDLE` | 9 states in 4 bits; the other 7 codes are unreachable (safety default) |
| crc32 `if (REFLECT)` branch | parameter; the other side runs in the `CRC32_ALT=1` build |
| `req_poll_mask[15:1]`, `pmask[15:1]` | both chips' busy flag is bit 0; mask logic checked by a mutant |
| `polls[15:7]` | tests use poll limits up to 1000 and time out after at most 40 repeats |
| `ca_q[7:3]`, `a_sh[7:3]`, `a_sh[0]` | only 81h uses 4 address bytes on the command path; its low byte is always 00h |
| `line[2:0]` | line length is 8 << n words, so these bits are constant 0 |

## Placeholders and open questions
- SEMPER ID bytes, the SPI-to-HyperBus switch and the program/erase sequences (datasheet Table
  120 could not be read). The NOR model uses legacy AA/55 command writes; only the testbench
  firmware changes when the real table is filled in.
- SEMPER CRC32 reflection and final XOR: both options are built and run.
- NAND tRD/tPROG/tBERS: scaled model times (3/12/30 us). How D8h/10h reach dies 2-3 in 8D: the
  model assumes the packed form, like 13h.
- 8D opcode with an odd address byte count: the controller puts the top address byte in the second
  opcode slot (the W35N "packed" form). Only the model agrees with this so far; it still has to be
  checked against the W35N datasheet or real silicon.
- CA bits 44:40: 11111b for a JEDEC device, address bits 31:27 for HyperBus. Both are settings, but
  the HyperBus mapping still has to be confirmed against the SEMPER datasheet.
- Inline CRC-16 framing (line lengths, padding, CA CRC position) follows our reading of JESD255;
  it has not been checked against another implementation.

## Known limits
- No TL-UL wrapper; no FPGA timing or DQS delay line; one device per CS#.
- CS# timing (CSTIME) is in clk cycles, so the real tCSS/tCSH/tCSHI in ns depend on the clk frequency.
- The NAND bus has no CRC; bus errors there are only caught by data ECC.

## License
MIT, see [LICENSE](LICENSE).
