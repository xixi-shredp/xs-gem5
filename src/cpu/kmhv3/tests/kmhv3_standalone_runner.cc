#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include "cpu/kmhv3/top/sim_top.hh"

namespace {

void printUsage(const char* prog) {
    std::fprintf(stderr,
        "Usage: %s --cpt <workload.bin|cpt.zstd> [options]\n"
        "  --cpt, -i <path>            Workload binary (.bin) or GCPT checkpoint (.zstd/.gz)\n"
        "  --raw-cpt                   Treat --cpt as raw baremetal binary at 0x80000000\n"
        "  --gcpt-restorer, -r <path>  GCPT restorer binary (gcpt.bin) for checkpoint boot\n"
        "  --diff <nemu.so>            Optional NEMU reference .so for commit Difftest\n"
        "  --disable-difftest          Disable NEMU Difftest even if --diff is provided\n"
        "  --trace <out.jsonl>         Emit streaming JSONL commit trace\n"
        "  --max-cycles <N>            Maximum simulation cycles (default: 50000000)\n"
        "  --max-insts <N>             Maximum retired instructions (0 = run to trap)\n"
        "  --quiet, -q                 Suppress banner/summary output\n",
        prog);
}

bool endsWith(const std::string& s, const char* suffix) {
    size_t len = std::strlen(suffix);
    return s.size() >= len && s.compare(s.size() - len, len, suffix) == 0;
}

} // namespace

int main(int argc, char** argv) {
    std::string cpt_path;
    std::string restorer_path;
    std::string diff_so;
    std::string trace_path;
    bool raw_cpt = false;
    bool raw_cpt_set = false;
    bool disable_difftest = false;
    bool quiet = false;
    uint64_t max_cycles = 50000000ULL;
    uint64_t max_insts = 0ULL;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "--cpt" || arg == "-i") && i + 1 < argc) {
            cpt_path = argv[++i];
        } else if (arg == "--raw-cpt") {
            raw_cpt = true;
            raw_cpt_set = true;
        } else if (arg == "--no-raw-cpt") {
            raw_cpt = false;
            raw_cpt_set = true;
        } else if ((arg == "--gcpt-restorer" || arg == "-r") && i + 1 < argc) {
            restorer_path = argv[++i];
        } else if ((arg == "--diff" || arg == "--difftest-ref-so") && i + 1 < argc) {
            diff_so = argv[++i];
        } else if (arg == "--disable-difftest") {
            disable_difftest = true;
        } else if (arg == "--trace" && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (arg == "--max-cycles" && i + 1 < argc) {
            max_cycles = std::strtoull(argv[++i], nullptr, 0);
        } else if (arg == "--max-insts" && i + 1 < argc) {
            max_insts = std::strtoull(argv[++i], nullptr, 0);
        } else if (arg == "--quiet" || arg == "-q") {
            quiet = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
            printUsage(argv[0]);
            return 2;
        }
    }

    if (cpt_path.empty()) {
        printUsage(argv[0]);
        return 2;
    }

    if (!raw_cpt_set) {
        raw_cpt = !(endsWith(cpt_path, ".zstd") || endsWith(cpt_path, ".zst") || endsWith(cpt_path, ".gz"));
    }

    auto sim = std::make_unique<gem5::kmhv3::SimTop>();

    if (!disable_difftest && !diff_so.empty()) {
        if (!sim->initDifftest(diff_so)) {
            std::fprintf(stderr, "[ERROR] Failed to initialize Difftest SO: %s\n", diff_so.c_str());
            return 1;
        }
    }

    if (!trace_path.empty()) {
        if (!sim->openTraceFile(trace_path)) {
            std::fprintf(stderr, "[ERROR] Failed to open trace file: %s\n", trace_path.c_str());
            return 1;
        }
    }

    if (!sim->loadWorkload(cpt_path, raw_cpt, restorer_path)) {
        std::fprintf(stderr, "[ERROR] Failed to load workload: %s\n", cpt_path.c_str());
        return 1;
    }

    while (sim->getCycle() <= max_cycles) {
        auto sum = sim->stepCycle();
        if (sum.difftest_error) {
            std::fprintf(stderr, "[DIFFTEST FAIL] %s\n", sum.difftest_msg.c_str());
            sim->closeTraceFile();
            return 1;
        }
        if (sum.has_trap) {
            sim->closeTraceFile();
            if (!quiet) {
                std::printf("Exiting @ cycle %" PRIu64 " retired %" PRIu64 " because %s (code=0x%" PRIx64 " pc=0x%" PRIx64 ")\n",
                            sim->getCycle(), sim->getRetiredInsts(),
                            (sum.trap_code == 0) ? "GoodTrap" : "BadTrap",
                            sum.trap_code, sum.trap_pc);
            }
            return (sum.trap_code == 0) ? 0 : 1;
        }
        if (max_insts > 0 && sim->getRetiredInsts() >= max_insts) {
            sim->closeTraceFile();
            if (!quiet) {
                std::printf("Exiting @ cycle %" PRIu64 " retired %" PRIu64 " because max_insts reached\n",
                            sim->getCycle(), sim->getRetiredInsts());
            }
            return 0;
        }
    }

    sim->closeTraceFile();
    std::fprintf(stderr, "[TIMEOUT] Reached max_cycles=%" PRIu64 " (retired=%" PRIu64 ")\n",
                 max_cycles, sim->getRetiredInsts());
    return 1;
}
