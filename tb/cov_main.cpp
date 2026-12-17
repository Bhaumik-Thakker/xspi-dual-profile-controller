// Verilator main for code-coverage runs: same as --binary, plus writes coverage.dat at the end.
#include "Vxspi_tb.h"
#include "verilated.h"
#include "verilated_cov.h"
#include <memory>
#include <string>
int main(int argc, char** argv) {
    const std::unique_ptr<VerilatedContext> ctx{new VerilatedContext};
    ctx->commandArgs(argc, argv);
    const std::unique_ptr<Vxspi_tb> top{new Vxspi_tb{ctx.get()}};
    while (!ctx->gotFinish()) {
        top->eval();
        if (!top->eventsPending()) break;
        ctx->time(top->nextTimeSlot());
    }
    top->final();
    // +covfile=<name> lets several seeds run side by side
    std::string arg = ctx->commandArgsPlusMatch("covfile=");
    ctx->coveragep()->write(arg.empty() ? "coverage.dat" : arg.substr(9).c_str());
    return 0;
}
