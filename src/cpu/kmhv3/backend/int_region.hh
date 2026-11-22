// 1:1 Cycle-Exact Chisel-to-C++ Integer & Memory Scheduler/DataPath/EXU Region
// Mirrors rtl/src/main/scala/xiangshan/backend/Region.scala (IntScheduler / Region.sv)
#ifndef __CPU_KMHV3_BACKEND_INT_REGION_HH__
#define __CPU_KMHV3_BACKEND_INT_REGION_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/csr_module.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/exu_block.hh"
#include "cpu/kmhv3/backend/issue_queue.hh"
#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/common/bundles.hh"

namespace gem5::kmhv3 {

class IntRegion : public XSModule {
public:
    static constexpr size_t PregCount      = DefaultConfigParams::IntPhyRegs;   // 224
    static constexpr size_t BankCount      = DefaultConfigParams::IntPregBanks; // 4
    static constexpr size_t EntriesPerBank = PregCount / BankCount;             // 56
    static constexpr size_t IssueQueueSize = 128;

    struct ExuResult {
        uint8_t pdest = 0;
        uint64_t data = 0;
        uint16_t rob_idx = 0;
        bool valid = false;
        bool is_branch = false;
        bool branch_taken = false;
        bool mispredict = false;
        uint64_t redirect_target = 0;
    };

    // Exact IssueQueue types per Parameters.scala (DefaultConfig)
    using AluBjuIQ = IssueQueue<18, 2, 6, 10, 2>; // IQ0..2: ALU0..2 + BJU0..2
    using AluExuIQ = IssueQueue<20, 2, 6, 12, 1>; // IQ3..5: ALU3(BKU), ALU4(MUL), ALU5(MUL)
    using LduIQ    = IssueQueue<20, 2, 6, 12, 1>; // IQ6..8: LDU0..2
    using StaIQ    = IssueQueue<16, 2, 2, 12, 1>; // IQ9..10: STA0..1
    using StdIQ    = IssueQueue<16, 2, 2, 12, 1>; // IQ11..12: STD0..1

    struct Og1ExtraInfo {
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
    };

    struct IntPipePayload {
        DataPath::IntExuOut exu{};
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
    };

private:
    bool in_reset = true;
    bool iq_ready = true;

    // 13 IssueQueues in IntScheduler
    std::array<AluBjuIQ, 3> iqs_alu_bju{};
    std::array<AluExuIQ, 3> iqs_alu_exu{};
    std::array<LduIQ, 3>    iqs_ldu{};
    std::array<StaIQ, 2>    iqs_sta{};
    std::array<StdIQ, 2>    iqs_std{};

    RegCacheTagTable rcTagTable{};
    DataPath dataPath{};
    BypassNetwork bypassNet{};

    // Integer ExuBlock Functional Units
    CsrModule csrMod{};
    FenceFu fenceFu{};
    SRT16DividerFu divFu{};
    I2fFu i2fFu{};
    IntFPToVecFu i2vFu{};
    BkuFu bkuFu{};
    std::array<MulFu, 2> mulFus{};

    // 1-cycle flushCopyReg (Region.scala:163)
    Reg<bool> flushCopyValid_reg{false};
    RegEnable<BackendRedirect> flushCopyBits_reg{};

    // Companion OG0 -> OG1 metadata registers synchronized with DataPath s1_toExuData
    std::array<Reg<Og1ExtraInfo>, 16> og1Extra_regs{};

    // 1:1 OG1 -> E0 NewPipelineConnectPipe (pipeToALU0..5 & pipeToBJU0..2, Region.sv:72921)
    std::array<NewPipelineConnect<IntPipePayload>, 6> pipeToALU{};
    std::array<NewPipelineConnect<IntPipePayload>, 3> pipeToBJU{};

    // 1:1 OG1 -> S0 MemBlock Issue Registers (toMemValidReg / toMem_*_bits_r, Region.sv:80528)
    std::array<Reg<bool>, 7> toMemValid_regs{};
    std::array<RegEnable<BackendMemIssuePort>, 7> toMemBits_regs{};

    // 1-cycle Cross-Region I2F Output Register (CertainLatency(2, extraValue = 1))
    Reg<bool> i2fCrossValid_reg{false};
    RegEnable<ExuOutputBundle> i2fCrossBits_reg{};
    Reg<IQWakeupBundle> i2fWakeup_reg{};

    // 1-cycle Registered Oldest Exu Redirect (Region.scala:745-746)
    Reg<bool> delayedOldestRedirValid_reg{false};
    RegEnable<BackendRedirect> delayedOldestRedirBits_reg{};

    std::array<ExuResult, 4> exu_results{};

public:
    uint8_t io_hartId = 0;

    // Flush & Cancel Ports
    Valid<RedirectBundle> io_flush{}; // legacy compatibility
    Valid<BackendRedirect> io_toIssueBlock_flush{};
    Valid<BackendRedirect> io_toDataPath_flush{};
    Valid<BackendRedirect> io_toExuBlock_flush{};
    std::array<LoadCancelBundle, 3> io_ldCancel{};

    // 22-channel Dispatch -> IntRegion IssueBlocks ([0..10][0..1])
    std::array<bool, 22> io_fromDispatch_valid{};
    std::array<BackendDispatchUop, 22> io_fromDispatch_bits{};
    std::array<bool, 22> io_fromDispatch_ready{};
    bool io_useDispatchPorts = false;
    bool io_requireMemFeedback = false;
    bool io_useExternalLoadWakeup = false;

    // MemBlock <-> IntRegion Issue (7 channels: LDU0..2, STA0..1, STD0..1), Writeback, Wakeup, Feedback
    std::array<BackendMemIssuePort, 7> io_toMemIssue{};
    std::array<DataPath::IntExuOut, 7> io_toMemExu{}; // legacy view
    std::array<bool, 7> io_toMemExuReady{};

    std::array<BackendMemWritebackPort, 3> io_fromMemLduWb{};
    std::array<BackendMemWritebackPort, 2> io_fromMemStaWb{};
    std::array<BackendMemWritebackPort, 2> io_fromMemStdWb{};
    std::array<Valid<ExuOutputBundle>, 3> io_fromMemWb{}; // legacy LDU WB fallback

    std::array<Valid<IQWakeupBundle>, 3> io_fromMemLoadWakeup{};
    std::array<BackendMemRSFeedback, 2> io_staFeedback{};
    std::array<BackendMemRSFeedback, 2> io_stdFeedback{};

    std::array<BackendLRQWakeup, 4> io_wakeupToLRQ{};
    std::array<BackendLRQWakeupCancel, 4> io_wakeupToLRQCancel{};

    // Cross-region ports (FpRegion & VecRegion)
    Valid<ExuOutputBundle> io_fromF2IWb{};
    bool io_toFpF2IReady = true;
    IQWakeupBundle io_wakeupFromF2I{};
    std::array<BackendWakeupToDispatch, 4> io_wakeupFromFp{};
    std::array<BypassNetwork::ExuBypassIn, 4> io_fromFpExuBypass{};

    Valid<ExuOutputBundle> io_fromVfToIntWb{};
    Valid<ExuOutputBundle> io_toFpI2FWb{};
    Valid<ExuOutputBundle> io_toVecI2VWb{};
    Valid<IQWakeupBundle> io_toFpI2FWakeup{};
    std::array<Valid<ExuOutputBundle>, 3> io_toFpLduWb{};
    std::array<IQWakeupBundle, 3> io_toFpLduWakeup{};

    VlPregFile::WritePort io_toVecVlWb{};
    Valid<uint64_t> io_vsetVType{};
    bool io_vlIsZero = false;
    bool io_vlIsVlmax = false;

    // Writebacks to CtrlBlock ROB (16 channels: 0..8 IntExu, 9..11 LDU, 12..13 STA, 14..15 STD)
    std::array<DataPath::IntWbIn, 9> io_toIntPreg{};
    std::array<BackendWriteBackRobPort, 16> io_wbToCtrlFull{};
    std::array<Valid<ExuOutputBundle>, 9> io_wbToCtrl{}; // legacy 9-ch view
    std::array<Valid<RedirectBundle>, 3> io_bjuRedirects{};
    std::array<BackendBJUResolve, 3> io_bjuResolve{};
    Valid<BackendRedirect> io_delayedOldestExuRedirect{};

    // Dispatch Wakeups (6 ALU + 3 LDU = 9), IQValidNumVec (14), & og0Cancel (9)
    std::array<BackendWakeupToDispatch, 9> io_wakeUpToDispatch{};
    std::array<uint8_t, 14> io_IQValidNumVec{};
    std::array<bool, 9> io_og0CancelToDispatch{};

    // Store PC Read Request Outputs (STA0..1 S0 -> CtrlBlock pcMem)
    std::array<Valid<FtqPtr>, 2> io_storePcReadReq{};
    std::array<uint8_t, 2> io_storePcReadOffset{};

    IntRegion();
    ~IntRegion() override = default;

    void reset(bool rst) override;
    void preEvalI2F();
    void evalComb() override;
    void posedge() override;

    [[nodiscard]] bool isReady() const noexcept { return iq_ready; }
    [[nodiscard]] size_t getQueueSize() const noexcept;

    bool enqueueUop(const DynInstUop& uop, size_t iqIdx = 0);
    [[nodiscard]] uint64_t readPreg(uint8_t preg) const noexcept;
    void writePreg(uint8_t preg, uint64_t data) noexcept;
    void flush();

    [[nodiscard]] const std::array<ExuResult, 4>& getResults() const noexcept { return exu_results; }

    [[nodiscard]] DataPath* getDataPath() noexcept { return &dataPath; }
    [[nodiscard]] const DataPath* getDataPath() const noexcept { return &dataPath; }
    [[nodiscard]] BypassNetwork* getBypassNetwork() noexcept { return &bypassNet; }
    [[nodiscard]] CsrModule* getCsr() noexcept { return &csrMod; }
    [[nodiscard]] SRT16DividerFu* getDivFu() noexcept { return &divFu; }
    [[nodiscard]] MulFu* getMulFu(size_t i = 0) noexcept { return &mulFus[i & 1u]; }
    [[nodiscard]] BkuFu* getBkuFu() noexcept { return &bkuFu; }
    [[nodiscard]] FenceFu* getFenceFu() noexcept { return &fenceFu; }
    [[nodiscard]] AluBjuIQ* getAluBjuIQ(size_t i) noexcept { return &iqs_alu_bju[i % 3]; }
    [[nodiscard]] AluExuIQ* getAluExuIQ(size_t i) noexcept { return &iqs_alu_exu[i % 3]; }
    [[nodiscard]] LduIQ* getLduIQ(size_t i) noexcept { return &iqs_ldu[i % 3]; }
    [[nodiscard]] StaIQ* getStaIQ(size_t i) noexcept { return &iqs_sta[i & 1u]; }
    [[nodiscard]] StdIQ* getStdIQ(size_t i) noexcept { return &iqs_std[i & 1u]; }
    [[nodiscard]] const NewPipelineConnect<IntPipePayload>& getPipeToALU(size_t i) const noexcept { return pipeToALU[i % 6]; }
    [[nodiscard]] const NewPipelineConnect<IntPipePayload>& getPipeToBJU(size_t i) const noexcept { return pipeToBJU[i % 3]; }
    [[nodiscard]] Valid<BackendRedirect> getFlushCopy() const noexcept { return {flushCopyValid_reg.read(), flushCopyBits_reg.read()}; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::IntRegion;
}

#endif // __CPU_KMHV3_BACKEND_INT_REGION_HH__
