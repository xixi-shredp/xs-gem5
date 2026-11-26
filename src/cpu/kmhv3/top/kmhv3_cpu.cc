#include "cpu/kmhv3/top/kmhv3_cpu.hh"

#include <algorithm>

#include "base/logging.hh"
#include "cpu/kmhv3/top/sim_top.hh"
#include "sim/sim_exit.hh"

namespace gem5::kmhv3 {

KMHv3CPU::KMHv3CPU(const KMHv3CPUParams &p)
    : ClockedObject(p),
      sim_top(std::make_unique<SimTop>(p.ram_size)),
      max_cycles(p.max_cycles),
      max_insts(p.max_insts),
      tickEvent([this] { tick(); }, name() + ".tick", false, Event::CPU_Tick_Pri) {

    if (max_insts > 0 && max_cycles == 500000ULL) {
        max_cycles = std::max<uint64_t>(max_cycles, max_insts * 32ULL);
    }

    if (!p.trace_file.empty()) {
        if (!sim_top->openTraceFile(p.trace_file)) {
            warn("KMHv3CPU: Could not open trace file '%s' for writing\n",
                 p.trace_file.c_str());
        }
    }

    if (!p.difftest_ref_so.empty()) {
        if (!sim_top->initDifftest(p.difftest_ref_so)) {
            warn("KMHv3CPU: Failed to initialize NEMU Difftest from '%s'\n",
                 p.difftest_ref_so.c_str());
        } else {
            inform("KMHv3CPU: NEMU Difftest active from '%s' (compare-only mode)\n",
                   p.difftest_ref_so.c_str());
        }
    }

    if (!p.generic_rv_cpt.empty()) {
        if (!sim_top->loadWorkload(p.generic_rv_cpt, p.raw_cpt, p.gcpt_restorer)) {
            fatal("KMHv3CPU: Failed to load workload '%s'\n",
                  p.generic_rv_cpt.c_str());
        }
    }
}

KMHv3CPU::~KMHv3CPU() {
    if (sim_top) {
        sim_top->closeTraceFile();
        sim_top->closeDifftest();
    }
}

uint64_t KMHv3CPU::getRetiredInsts() const noexcept {
    return sim_top ? sim_top->getRetiredInsts() : 0;
}

uint64_t KMHv3CPU::getCycle() const noexcept {
    return sim_top ? sim_top->getCycle() : 0;
}

void KMHv3CPU::startup() {
    ClockedObject::startup();
    schedule(tickEvent, clockEdge(Cycles(1)));
}

void KMHv3CPU::tick() {
    if (sim_finished) {
        return;
    }

    static constexpr uint64_t kMaxBatchCycles = 4096ULL;
    const Tick cur_t = curTick();
    const Tick period = clockPeriod();
    uint64_t batch_limit = 1ULL;

    if (period > 0) {
        EventQueue* eq = curEventQueue();
        if (eq->empty()) {
            batch_limit = kMaxBatchCycles;
        } else {
            const Tick next_ev = eq->nextTick();
            if (next_ev > cur_t) {
                const uint64_t safe_steps = ((next_ev - cur_t - 1ULL) / period) + 1ULL;
                batch_limit = std::min<uint64_t>(safe_steps, kMaxBatchCycles);
            }
        }
    }

    uint64_t executed = 0ULL;
    for (uint64_t k = 0; k < batch_limit; ++k) {
        const Tick cur_batch_tick = cur_t + k * period;

        if (max_cycles > 0 && sim_top->getCycle() > max_cycles + 3ULL) {
            sim_top->closeTraceFile();
            sim_finished = true;
            exitSimLoop("KMHv3 max cycles reached", 0, cur_batch_tick);
            return;
        }

        const SimTop::StepSummary sum = sim_top->stepCycle();
        ++executed;

        if (sum.difftest_error) {
            sim_top->closeTraceFile();
            sim_finished = true;
            curEventQueue()->setCurTick(cur_batch_tick);
            fatal("KMHv3 NEMU Difftest ABORT at pc (cycle=%lu): %s\n",
                  sim_top->getCycle(), sum.difftest_msg.c_str());
            return;
        }

        if (sum.has_trap) {
            sim_top->closeTraceFile();
            sim_finished = true;
            if (sum.trap_code == 0) {
                exitSimLoop("KMHv3 workload completed (GOOD TRAP)", 0, cur_batch_tick);
                return;
            } else {
                curEventQueue()->setCurTick(cur_batch_tick);
                fatal("KMHv3 BAD TRAP at pc=0x%lx: a0 = 0x%lx\n",
                      sum.trap_pc, sum.trap_code);
                return;
            }
        }

        if (max_insts > 0 && sim_top->getRetiredInsts() >= max_insts) {
            sim_top->closeTraceFile();
            sim_finished = true;
            exitSimLoop("KMHv3 max instructions reached", 0, cur_batch_tick);
            return;
        }
    }

    schedule(tickEvent, period > 0 ? (cur_t + executed * period) : clockEdge(Cycles(1)));
}

} // namespace gem5::kmhv3
