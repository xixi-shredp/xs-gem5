#ifndef __CPU_KMHV3_TOP_KMHV3_CPU_HH__
#define __CPU_KMHV3_TOP_KMHV3_CPU_HH__

#include <cstdint>
#include <memory>
#include <string>

#include "params/KMHv3CPU.hh"
#include "sim/clocked_object.hh"
#include "sim/eventq.hh"

namespace gem5::kmhv3 {

class SimTop;

/**
 * KMHv3CPU: Thin gem5 ClockedObject wrapper driving the 1:1 cycle-exact SimTop
 * hardware hierarchy (evalComb -> ROB commit/Difftest/trace/trap -> posedge).
 */
class KMHv3CPU : public ClockedObject {
public:
    PARAMS(KMHv3CPU);
    explicit KMHv3CPU(const KMHv3CPUParams &p);
    ~KMHv3CPU() override;

    void startup() override;
    void tick();

    [[nodiscard]] SimTop* getSimTop() noexcept { return sim_top.get(); }
    [[nodiscard]] uint64_t getRetiredInsts() const noexcept;
    [[nodiscard]] uint64_t getCycle() const noexcept;

private:
    std::unique_ptr<SimTop> sim_top;
    uint64_t max_cycles = 0;
    uint64_t max_insts = 0;
    bool sim_finished = false;

    EventFunctionWrapper tickEvent;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_TOP_KMHV3_CPU_HH__
