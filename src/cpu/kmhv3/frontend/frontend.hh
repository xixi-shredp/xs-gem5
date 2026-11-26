#ifndef __CPU_KMHV3_FRONTEND_FRONTEND_HH__
#define __CPU_KMHV3_FRONTEND_FRONTEND_HH__

#include <array>
#include <cstdint>
#include <memory>
#include "cpu/kmhv3/frontend/bpu.hh"
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/frontend/ftq.hh"
#include "cpu/kmhv3/frontend/ibuffer.hh"
#include "cpu/kmhv3/frontend/icache.hh"
#include "cpu/kmhv3/frontend/ifu.hh"
#include "cpu/kmhv3/frontend/itlb.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct FrontendCsrCtrlState {
    bool l1I_pf_enable = false;
    BpuCtrlState bp_ctrl{};
    bool distribute_csr_w_valid = false;
    uint16_t distribute_csr_w_addr = 0;
    uint64_t distribute_csr_w_data = 0;
    bool fsIsOff = false;
    bool trig_upd_valid = false;
    uint8_t trig_upd_addr = 0;
    uint8_t trig_upd_matchType = 0;
    bool trig_upd_select = false;
    uint8_t trig_upd_action = 0;
    bool trig_upd_chain = false;
    uint64_t trig_upd_tdata2 = 0;
    std::array<bool, 4> trig_enable_vec{false, false, false, false};
    bool trig_debug_mode = false;
    bool trig_can_raise_bp = false;
};

class Frontend {
public:
    // Full 1:1 Verilated VFrontend Port Bundle
    FrontendPortIO io{};

    // Legacy standalone fields preserved for SimTop / KMHv3CPU compatibility
    uint64_t pc = 0x10000000ULL;
    bool in_reset = true;
    bool ptw_ready = false;
    bool icache_ctrl_ready = false;
    bool redirect_pending = false;

private:
    std::unique_ptr<IFU> ifu;
    std::unique_ptr<BPU> bpu;
    std::unique_ptr<FTQ> ftq;
    std::unique_ptr<IBuffer> ibuffer;
    std::unique_ptr<ICache> icache;
    std::unique_ptr<ITLB> itlb;

    // FrontendInlinedImp top-level pipeline & DelayN registers (Frontend.scala)
    bool needFlush_q = false, needFlush_d = false;
    DelayN<TlbCsrState, 1> tlbCsrDelay{};
    DelayN<FrontendCsrCtrlState, 2> csrCtrlDelay{};
    DelayN<SfenceState, 2> sfenceDelay{};
    DelayN<bool, 1> wfiReqDelay{};
    DelayN<bool, 1> wfiSafeDelay{};

    bool csrPfEnable_q = false, csrPfEnable_d = false;
    bool fencei_q = false, fencei_d = false;

    bool errReg1_valid_q = false, errReg1_valid_d = false;
    uint64_t errReg1_bits_q = 0, errReg1_bits_d = 0;
    bool errReg2_valid_q = false, errReg2_valid_d = false;
    uint64_t errReg2_bits_q = 0, errReg2_bits_d = 0;

    bool fast_core_mode = false;

public:
    explicit Frontend(uint64_t reset_vec = 0x10000000ULL);
    ~Frontend();

    void reset(bool rst);
    void evalComb();
    void exposeMooreOutputs();
    void posedge();

    void setFastCoreMode(bool v) noexcept { fast_core_mode = v; }
    [[nodiscard]] bool isFastCoreMode() const noexcept { return fast_core_mode; }

    void redirect(uint64_t target);

    [[nodiscard]] bool isPtwRespReady() const noexcept { return io.ptw_resp_ready; }
    [[nodiscard]] bool isICacheCtrlReady() const noexcept { return io.icache_ctrl_a_ready; }

    [[nodiscard]] IFU* getIFU() noexcept { return ifu.get(); }
    [[nodiscard]] BPU* getBPU() noexcept { return bpu.get(); }
    [[nodiscard]] FTQ* getFTQ() noexcept { return ftq.get(); }
    [[nodiscard]] IBuffer* getIBuffer() noexcept { return ibuffer.get(); }
    [[nodiscard]] ICache* getICache() noexcept { return icache.get(); }
    [[nodiscard]] ITLB* getITLB() noexcept { return itlb.get(); }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::Frontend;
}

#endif // __CPU_KMHV3_FRONTEND_FRONTEND_HH__
