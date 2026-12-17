# xSPI dual-profile controller flow (Verilator 5.020+, Yosys 0.33+)
#   make sim        build and run the testbench: generic, NAND and NOR phases (SEED=1 NTX=600)
#   make regress    same build, then SEEDS random seeds; fails if any seed fails
#   make lint       Verilator -Wall on the RTL top (must be clean)
#   make cov        code coverage (line, branch, toggle) over SEEDS seeds; RTL summary + holes
#   make mutants    each RTL mutant in tb/mutants.py must make the testbench fail
#   make synth      Yosys generic synthesis of the controller
#   make wave       run with a VCD trace (build/xspi_tb.vcd) and open GTKWave
#   make clean

RTL   := src/xspi_crc16.sv src/xspi_crc32.sv src/xspi_controller.sv
TB    := tb/xspi_tb_pkg.sv tb/xspi_target.sv tb/xspi_checker.sv tb/xspi_monitor.sv tb/xspi_coverage.sv tb/xspi_tb.sv
TBINC := $(wildcard tb/*.svh) $(wildcard tb/xspi_*_model.sv)
MODELS:= $(wildcard tb/xspi_*_model.sv)
DEFS  := $(if $(wildcard tb/xspi_nand_model.sv),+define+XSPI_NAND) $(if $(wildcard tb/xspi_nor_model.sv),+define+XSPI_NOR)
BUILD := build$(if $(CRC32_ALT),_alt)
SEED  ?= 1
NTX   ?= 600
SEEDS ?= 20
JOBS  ?= $(shell nproc)
VFLAGS := --binary --timing --assert -Wno-fatal -Wno-lint -Wno-style --top-module xspi_tb -j 0 -Itb $(DEFS) \
          $(if $(CRC32_ALT),+define+XSPI_CRC32_ALT)

.PHONY: all bin sim regress cov lint synth mutants wave clean
all: lint sim

bin: $(BUILD)/vl/Vxspi_tb

$(BUILD)/vl/Vxspi_tb: $(RTL) $(TB) $(TBINC)
	mkdir -p $(BUILD)
	verilator $(VFLAGS) -Mdir $(BUILD)/vl $(RTL) $(TB) $(MODELS)

sim: $(BUILD)/vl/Vxspi_tb
	cd $(BUILD) && ./vl/Vxspi_tb +seed=$(SEED) +ntx=$(NTX)

regress: $(BUILD)/vl/Vxspi_tb
	@cd $(BUILD) && seq 1 $(SEEDS) | xargs -P $(JOBS) -I{} sh -c './vl/Vxspi_tb +seed={} +ntx=$(NTX) > seed_{}.log 2>&1'; \
	  fail=0; for s in $$(seq 1 $(SEEDS)); do \
	  if grep -q "ALL TESTS PASSED.* 0 coverage hole" seed_$$s.log; \
	  then echo "seed $$s PASS"; else echo "seed $$s FAIL (build/seed_$$s.log)"; fail=1; fi; done; exit $$fail

cov:
	mkdir -p $(BUILD)
	verilator $(VFLAGS:--binary=--cc --exe --build) --coverage-line --coverage-toggle -Mdir $(BUILD)/vlc $(RTL) $(TB) $(MODELS) $(CURDIR)/tb/cov_main.cpp
	cd $(BUILD) && seq 1 $(SEEDS) | xargs -P $(JOBS) -I{} sh -c './vlc/Vxspi_tb +seed={} +ntx=$(NTX) +covfile=cov_{}.dat > cov_{}.log'
	verilator_coverage --write $(BUILD)/coverage.dat $(BUILD)/cov_*.dat
	verilator_coverage --annotate $(BUILD)/annotated --annotate-min 1 $(BUILD)/coverage.dat
	python3 tb/cov_report.py $(BUILD)/coverage.dat

lint:
	verilator --lint-only -Wall --top-module xspi_controller $(RTL)

synth:
	mkdir -p $(BUILD)
	yosys -q -l $(BUILD)/synth_controller.log -p "read_verilog -sv $(RTL); synth -top xspi_controller; check -assert; stat"

mutants:
	python3 tb/mutants.py

wave:
	mkdir -p $(BUILD)
	verilator $(VFLAGS) --trace +define+XSPI_VCD -Mdir $(BUILD)/vlw $(RTL) $(TB) $(MODELS)
	cd $(BUILD) && ./vlw/Vxspi_tb +seed=$(SEED) +ntx=$(NTX) && gtkwave xspi_tb.vcd

clean:
	rm -rf $(BUILD)
