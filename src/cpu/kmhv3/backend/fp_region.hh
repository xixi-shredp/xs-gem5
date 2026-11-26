// 1:1 Cycle-Exact Chisel-to-C++ Floating-Point Scheduler/DataPath/EXU Region
// Mirrors rtl/src/main/scala/xiangshan/backend/Region.scala (FpScheduler / Region_1.sv)
#ifndef __CPU_KMHV3_BACKEND_FP_REGION_HH__
#define __CPU_KMHV3_BACKEND_FP_REGION_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/exu_block.hh"
#include "cpu/kmhv3/backend/issue_queue.hh"
#include "cpu/kmhv3/common/bundles.hh"

namespace gem5::kmhv3 {

class FpRegion : public XSModule {
public:
    static constexpr size_t PregCount = DefaultConfigParams::FpPhyRegs; // 256

    // 4 FP IssueQueues (20 entries = 2 Enq + 2 Simp + 16 Comp, 1 Deq; Parameters.scala:405-414)
    using FpIQ = IssueQueue<20, 2, 2, 16, 1>;

    struct FpOg1Entry {
        bool valid = false;
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuType = 0;
        std::array<uint8_t, 3> dataSources{0, 0, 0};
        std::array<uint8_t, 3> exuSources{0, 0, 0};
        std::array<uint64_t, 3> rfData{0, 0, 0};
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    struct FpPipePayload {
        ExuInputBundle exuIn{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuTypeOH = 0;
    };

private:
    bool in_reset = true;
    bool fp_ready = true;
    bool active_q_ = true;
    bool eval_dirty_ = false;
    bool idle_skipped_comb_ = false;
    bool outputs_clean_ = false;

    [[nodiscard]] bool computeActiveQ() const noexcept;
    [[nodiscard]] bool hasActiveInputs() const noexcept;
public:
    bool io_fpIQ0DpReady = true; // DataPath_1.sv:2253 io_fromFpIQ_0_0_ready_0
private:

    std::array<FpIQ, 4> iqs_fp{};
    FpPregFile fpRegFile{};

    // 1-cycle flushCopyReg (Region.scala:163)
    Reg<bool> flushCopyValid_reg{false};
    RegEnable<BackendRedirect> flushCopyBits_reg{};

    // OG0 -> OG1 registers (4 FEX channels) + 7-source FP Bypass Data Registers (4 FEX + 3 LDU)
    std::array<Reg<FpOg1Entry>, 4> fpOg1_regs{};
    std::array<RegEnable<uint64_t>, 7> fpBypassData_regs{};
    std::array<Reg<bool>, 2> lastFdivFire_regs{};

    // OG1 -> E0 NewPipelineConnectPipe (pipeToFEX0..3)
    std::array<NewPipelineConnect<FpPipePayload>, 4> pipeToFEX{};

    // FP ExuBlock Functional Units (FEX0..3)
    std::array<FaluFu, 4> faluFus{};
    std::array<FmacFu, 4> fmacFus{};
    FcvtFu fcvtFu{};
    FcmpFu fcmpFu{};
    IntFPToVecFu f2vFu{};
    std::array<FdivSqrtFu, 2> fdivFus{};

    // 1-cycle cross-region F2I / FCMP output register (CertainLatency extraValue = 1/3)
    Reg<bool> f2iCrossValid_reg{false};
    RegEnable<ExuOutputBundle> f2iCrossBits_reg{};
    Reg<IQWakeupBundle> f2iWakeup_reg{};

public:
    // Flush & Load Cancel
    Valid<RedirectBundle> io_flush{}; // legacy compatibility
    Valid<BackendRedirect> io_toIssueBlock_flush{};
    Valid<BackendRedirect> io_toExuBlock_flush{};
    std::array<LoadCancelBundle, 3> io_ldCancel{};
    uint8_t io_frm = 0;

    // 8-channel Dispatch -> FpRegion IssueBlocks
    std::array<bool, 8> io_fromDispatch_valid{};
    std::array<BackendDispatchUop, 8> io_fromDispatch_bits{};
    std::array<bool, 8> io_fromDispatch_ready{};
    bool io_useDispatchPorts = false;

    // Cross-region I2F writeback & LDU FP writebacks & Wakeups
    Valid<ExuOutputBundle> io_fromI2FWb{};
    Valid<IQWakeupBundle> io_fromI2FWakeup{};
    std::array<Valid<ExuOutputBundle>, 3> io_fromLduFpWb{};
    std::array<IQWakeupBundle, 3> io_wakeupFromLdu{};
    std::array<Valid<ExuOutputBundle>, 2> io_fromVfFpWb{};

    // Cross-region FpRF read ports 12 & 13 for STD0 & STD1
    std::array<uint8_t, 2> io_stdFpRaddr{0, 0};
    std::array<uint64_t, 2> io_stdFpRdata{0, 0};

    // Outputs to IntRegion / CtrlBlock / Dispatch
    std::array<DataPath::FpIQIssueIn, 4> io_fpIQOut{};
    std::array<BypassNetwork::ExuBypassIn, 4> io_fpExuBypassOut{};
    Valid<ExuOutputBundle> io_toIntF2IWb{};
    Valid<ExuOutputBundle> io_toVecF2VWb{};
    bool io_fromIntF2IReady = true;
    IQWakeupBundle io_toIntF2IWakeup{};

    std::array<FpPregFile::WritePort, 8> io_toFpPreg{};
    std::array<BackendWriteBackRobPort, 4> io_wbToCtrlFull{}; // Backend wbToCtrl[16..19]
    std::array<BackendWakeupToDispatch, 4> io_wakeUpToDispatch{};
    std::array<uint8_t, 4> io_IQValidNumVec{};

    FpRegion();
    ~FpRegion() override = default;

    void reset(bool rst) override;
    void evalComb() override;
    void posedge() override;

    [[nodiscard]] bool isReady() const noexcept { return fp_ready; }
    bool enqueueUop(const DynInstUop& uop, size_t iqIdx = 0);
    [[nodiscard]] uint64_t readPreg(uint8_t preg) const noexcept;
    void writePreg(uint8_t preg, uint64_t data) noexcept;
    void flush();

    [[nodiscard]] FpPregFile* getFpPregFile() noexcept { return &fpRegFile; }
    [[nodiscard]] FpIQ* getFpIQ(size_t i) noexcept { return &iqs_fp[i & 3u]; }
    [[nodiscard]] FaluFu* getFaluFu(size_t i = 0) noexcept { return &faluFus[i & 3u]; }
    [[nodiscard]] FmacFu* getFmacFu(size_t i = 0) noexcept { return &fmacFus[i & 3u]; }
    [[nodiscard]] FdivSqrtFu* getFdivFu(size_t i = 0) noexcept { return &fdivFus[i & 1u]; }
    [[nodiscard]] const NewPipelineConnect<FpPipePayload>& getPipeToFEX(size_t i) const noexcept { return pipeToFEX[i & 3u]; }
    [[nodiscard]] Valid<BackendRedirect> getFlushCopy() const noexcept { return {flushCopyValid_reg.read(), flushCopyBits_reg.read()}; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::FpRegion;
}

#endif // __CPU_KMHV3_BACKEND_FP_REGION_HH__
