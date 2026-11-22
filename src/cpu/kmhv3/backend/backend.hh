// 1:1 Cycle-Exact Chisel-to-C++ Master Backend Module
// Mirrors rtl/src/main/scala/xiangshan/backend/Backend.scala & Backend.sv
#ifndef __CPU_KMHV3_BACKEND_BACKEND_HH__
#define __CPU_KMHV3_BACKEND_BACKEND_HH__

#include <array>
#include <cstdint>
#include <memory>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/csr_module.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/exu_block.hh"
#include "cpu/kmhv3/backend/fp_region.hh"
#include "cpu/kmhv3/backend/int_region.hh"
#include "cpu/kmhv3/backend/issue_queue.hh"
#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/backend/vec_region.hh"

namespace gem5::kmhv3 {

class Backend : public XSModule {
public:
    // Legacy compatibility fields
    bool in_reset = true;
    bool iq_ready = true;
    bool exu_valid = false;
    Valid<RedirectBundle> io_flush{};

    // ========================================================================
    // Full 1:1 Backend Top-Level IO Bundle (CtrlBlock <-> Backend <-> MemBlock <-> Frontend)
    // ========================================================================
    struct IO {
        // Hart, CLINT Time, External Interrupts, L2 Flush
        uint8_t hartId = 0;
        Valid<uint64_t> clintTime{};
        BackendExternalInterruptIn extIntr{};
        bool l2FlushDone = false;

        // Mode controls (default = 1:1 full-chip RTL mode)
        bool useDispatchPorts = true;
        bool memConnected = true;

        // Flush & Speculative Load Cancel
        Valid<BackendRedirect> toIssueBlock_flush{};
        Valid<BackendRedirect> toDataPath_flush{};
        Valid<BackendRedirect> toExuBlock_flush{};
        std::array<LoadCancelBundle, 3> ldCancel{};

        // 38-Channel Dispatch -> IssueBlocks (22 Int + 8 Fp + 8 Vf)
        std::array<bool, 22> fromDispatchInt_valid{};
        std::array<BackendDispatchUop, 22> fromDispatchInt_bits{};
        std::array<bool, 22> fromDispatchInt_ready{};

        std::array<bool, 8> fromDispatchFp_valid{};
        std::array<BackendDispatchUop, 8> fromDispatchFp_bits{};
        std::array<bool, 8> fromDispatchFp_ready{};

        std::array<bool, 8> fromDispatchVf_valid{};
        std::array<BackendDispatchUop, 8> fromDispatchVf_bits{};
        std::array<bool, 8> fromDispatchVf_ready{};

        // Scheduler / RegFile -> CtrlBlock Dispatch
        std::array<uint8_t, 22> IQValidNumVec{};
        std::array<BackendWakeupToDispatch, 9> wakeUpToDispatchInt{};
        std::array<BackendWakeupToDispatch, 4> wakeUpToDispatchFp{};
        std::array<Valid<uint8_t>, 9> wbPregsInt{};
        std::array<Valid<uint8_t>, 8> wbPregsFp{};
        std::array<Valid<uint8_t>, 6> wbPregsVec{};
        std::array<Valid<uint8_t>, 4> wbPregsV0{};
        std::array<Valid<uint8_t>, 4> wbPregsVl{};
        std::array<bool, 9> og0Cancel{};
        bool vlFromIntIsZero = false;
        bool vlFromIntIsVlmax = false;
        bool vlFromVfIsZero = false;
        bool vlFromVfIsVlmax = false;

        // DataPath <-> CtrlBlock pcTargetMem (6 PC + 3 TargetPC + 2 storePcRead)
        DataPath::PcTargetMemIO pcTargetMem{};
        std::array<Valid<FtqPtr>, 2> storePcReadReq{};
        std::array<uint8_t, 2> storePcReadOffset{};
        std::array<uint64_t, 2> storePcReadData{};
        std::array<uint64_t, 2> toMemStorePc{};

        // 24-Channel WbDataPath -> CtrlBlock ROB + 1c Oldest Exu Redirect + BJU Resolve
        // 0=ALU0/CSR/Fence, 1=BJU0, 2=ALU1/Div, 3=BJU1, 4=ALU2/I2f/Vset, 5=BJU2,
        // 6=ALU3/Bku, 7=ALU4/Mul0, 8=ALU5/Mul1, 9..11=LDU0..2, 12..13=STA0..1,
        // 14..15=STD0..1, 16..19=FEX0..3, 20..23=VFEX0..1/VLSU0..1
        std::array<BackendWriteBackRobPort, 24> wbToCtrl{};
        Valid<BackendRedirect> delayedOldestExuRedirect{};
        std::array<BackendBJUResolve, 3> bjuResolve{};

        // MemBlock <-> Backend (7 IntIssue, 2 VecIssue, 7 IntWB, 2 VecWB, 3 LoadWakeup, Feedback, LRQ Wakeup)
        std::array<BackendMemIssuePort, 7> toMemExu{}; // 0..2 LDU, 3..4 STA, 5..6 STD
        std::array<VecMemIssueBundle, 2> toMemVecExu{}; // 0..1 VLSU0..1
        std::array<BackendMemWritebackPort, 3> fromMemLduWb{};
        std::array<BackendMemWritebackPort, 2> fromMemStaWb{};
        std::array<BackendMemWritebackPort, 2> fromMemStdWb{};
        std::array<BackendMemWritebackPort, 2> fromMemVecWb{};
        std::array<VecMemWritebackBundle, 2> fromMemVecWbFull{};
        std::array<Valid<IQWakeupBundle>, 3> memWakeup{};
        std::array<BackendMemRSFeedback, 2> staIqFeedback{};
        std::array<BackendMemRSFeedback, 2> stdIqFeedback{};
        std::array<VecMemIqFeedbackBundle, 2> vstuIqFeedback{};
        std::array<BackendLRQWakeup, 4> wakeupToLRQ{};
        std::array<BackendLRQWakeupCancel, 4> wakeupToLRQCancel{};
        LqPtr lqDeqPtr{};
        uint8_t sqDeqPtr_value = 0;

        // MemBlock Exception Address -> CSR mtval/stval
        uint64_t memExceptionVAddr = 0;
        uint64_t memExceptionGPAddr = 0;
        bool memExceptionIsForVSnonLeafPTE = false;

        // CSR & Fence <-> CtrlBlock / MemBlock / Frontend / SoC
        BackendRobExceptionIn robException{};
        BackendRobCommitCsrIn robCommit{};
        BackendCustomCSRCtrl customCtrl{};
        BackendTlbCsrBundle tlbCsr{};
        BackendCsrToDecodeOut csrToDecode{};
        BackendSfenceBundle sfence{};
        bool fencei = false;
        bool flushSb = false;
        bool sbIsEmpty = true;

        bool intrBitSet = false;
        bool wfiEvent = false;
        uint64_t trapTargetPc = 0;
        bool trapTargetRaiseIPF = false;
        bool trapTargetRaiseIAF = false;
        bool trapTargetRaiseIGPF = false;
        bool instrAddrTransType_sv39 = false;
        bool instrAddrTransType_sv48 = false;
        uint64_t vsetvlVType = 0;
        uint8_t vstart = 0;
        uint8_t diffVlRat_0 = 0;
        bool hasDiffVlRat = false;
        uint8_t diffVl = 0;
    } io{};

private:
    std::unique_ptr<IntRegion> int_region;
    std::unique_ptr<FpRegion> fp_region;
    std::unique_ptr<VecRegion> vec_region;
    std::unique_ptr<WbFuBusyTable> wb_fu_busy_table;

    // 1-cycle top-level registers in Backend.scala (clintTime, extIntr, instrAddrTransType, vsetvlVType)
    Reg<bool> clintTimeValid_reg{false};
    RegEnable<uint64_t> clintTimeBits_reg{0};
    Reg<BackendExternalInterruptIn> extIntr_reg{};
    Reg<bool> l2FlushDone_reg{false};
    Reg<bool> instrAddrSv39_reg{false};
    Reg<bool> instrAddrSv48_reg{false};
    RegEnable<uint64_t> vsetvlVType_reg{0};

public:
    Backend();
    ~Backend() override;

    void reset(bool rst) override;
    void evalComb() override;
    void posedge() override;

    void setStandaloneNoMemMode(bool noMem) noexcept { io.memConnected = !noMem; }

    [[nodiscard]] BackendDifftestCSRState getDifftestCSRState() const noexcept {
        return int_region->getCsr()->getDifftestCSRState();
    }
    [[nodiscard]] uint64_t readIntPreg(uint8_t preg) const noexcept {
        return int_region->readPreg(preg);
    }
    [[nodiscard]] uint64_t readFpPreg(uint8_t preg) const noexcept {
        return fp_region->readPreg(preg);
    }
    [[nodiscard]] Vec128 readVfPreg(uint8_t preg) const noexcept {
        return vec_region->readVfPreg(preg);
    }
    [[nodiscard]] Vec128 readV0Preg(uint8_t preg) const noexcept {
        return vec_region->readV0Preg(preg);
    }
    [[nodiscard]] uint8_t readVlPreg(uint8_t preg) const noexcept {
        return vec_region->readVlPreg(preg);
    }

    [[nodiscard]] IntRegion* getIntRegion() noexcept { return int_region.get(); }
    [[nodiscard]] FpRegion* getFpRegion() noexcept { return fp_region.get(); }
    [[nodiscard]] VecRegion* getVecRegion() noexcept { return vec_region.get(); }
    [[nodiscard]] DataPath* getDataPath() noexcept { return int_region->getDataPath(); }
    [[nodiscard]] CsrModule* getCsr() noexcept { return int_region->getCsr(); }
    [[nodiscard]] WbFuBusyTable* getWbFuBusyTable() noexcept { return wb_fu_busy_table.get(); }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::Backend;
    using gem5::kmhv3::DataPath;
}

#endif // __CPU_KMHV3_BACKEND_BACKEND_HH__
