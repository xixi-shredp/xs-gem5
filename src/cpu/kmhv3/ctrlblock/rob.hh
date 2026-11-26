#ifndef __CPU_KMHV3_CTRLBLOCK_ROB_HH__
#define __CPU_KMHV3_CTRLBLOCK_ROB_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/decode.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 Chisel RenameBuffer (Rab) matching rtl/src/main/scala/xiangshan/backend/rob/Rab.scala
 */
class RenameBuffer {
public:
    static constexpr size_t Size = DefaultConfigParams::RabSize; // 352
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth; // 8
    static constexpr size_t RabCommitWidth = DefaultConfigParams::RabCommitWidth; // 8

    enum State : uint8_t { S_IDLE = 0, S_SPECIAL_WALK = 1, S_WALK = 2 };

    struct Entry {
        RabCommitInfo info{};
        RobPtr robIdx{};
    };

    // Inputs
    bool in_redirect_valid = false;
    std::array<Valid<EnqRobUop>, RenameWidth> in_req{};
    uint16_t in_walkSize = 0;
    bool in_walkEnd = false;
    uint16_t in_commitSize = 0;
    bool in_vecLoadExcp_valid = false;
    bool in_vecLoadExcp_isStrided = false;
    bool in_vecLoadExcp_isVlm = false;
    SnapshotPort in_snpt{};

    // Outputs
    bool out_canEnq = true;
    bool out_canEnqForDispatch = true;
    std::array<RabPtr, RenameWidth> out_enqPtrVec{};
    RabCommitIO out_commits{};
    bool out_walkEnd = true;
    bool out_commitEnd = true;
    std::array<Valid<std::pair<uint8_t, uint8_t>>, RabCommitWidth> out_logicPhyRegMap{};

    // Sequential Registers
    RegInit<std::array<RabPtr, RenameWidth>> enqPtrVec_reg{};
    RegInit<std::array<RabPtr, RabCommitWidth>> deqPtrVec_reg{};
    Reg<RabPtr> walkPtr_reg{RabPtr(false, 0)};
    Reg<RabPtr> diffPtr_reg{RabPtr(false, 0)};
    SnapshotGenerator<RabPtr> walkPtrSnapshots{};
    Reg<std::array<Entry, Size>> renameBuffer_reg{};
    Reg<State> state_reg{S_IDLE};
    Reg<bool> robWalkEndReg{false};
    Reg<uint16_t> commitSize_reg{0};
    Reg<uint16_t> walkSize_reg{0};
    Reg<uint16_t> specialWalkSize_reg{0};
    Reg<bool> allowEnqueue_reg{true};
    Reg<bool> allowEnqueueForDispatch_reg{true};
    Reg<bool> vecLoadExcpValid_reg{false};
    Reg<uint8_t> currentVdIdx_reg{0};
    std::array<Reg<bool>, RabCommitWidth> lprm_valid_reg{};
    std::array<RegEnable<uint8_t>, RabCommitWidth> lprm_lreg_reg{};
    std::array<RegEnable<uint8_t>, RabCommitWidth> lprm_preg_reg{};

    void reset();
    void evalComb();
    void posedge();
};

/**
 * 1:1 Chisel VTypeBuffer matching rtl/src/main/scala/xiangshan/backend/rob/VTypeBuffer.scala
 */
class VTypeBuffer {
public:
    static constexpr size_t Size = DefaultConfigParams::VTypeBufferSize; // 64
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth; // 8
    static constexpr size_t RabCommitWidth = DefaultConfigParams::RabCommitWidth; // 8

    enum State : uint8_t { S_IDLE = 0, S_SPCL_WALK = 1, S_WALK = 2 };

    struct Entry {
        RtlVType vtype{};
        bool isVsetvl = false;
        bool vlWen = false;
        uint8_t pdestVl = 0;
    };

    // Inputs
    bool in_redirect_valid = false;
    std::array<Valid<EnqRobUop>, RenameWidth> in_req{};
    uint8_t in_walkSize = 0;
    bool in_walkEnd = false;
    uint8_t in_commitSize = 0;
    SnapshotPort in_snpt{};

    // Outputs
    bool out_canEnq = true;
    bool out_canEnqForDispatch = true;
    VlCommitIO out_commits{};
    bool out_isResumeVType = false;
    bool out_walkToArchVType = false;
    Valid<RtlVType> out_walkVType{};
    Valid<RtlVType> out_commitVType{};
    bool out_commitHasVsetvl = false;
    bool out_walkEnd = true;

    // Sequential Registers
    Reg<State> state_reg{S_IDLE};
    Reg<State> stateLastCycle_reg{S_IDLE};
    Reg<std::array<Entry, Size>> buf_reg{};
    std::array<RegEnable<uint8_t>, RabCommitWidth> readAddr_reg{};
    RegInit<std::array<VTypeBufPtr, RenameWidth>> enqPtrVec_reg{};
    RegInit<std::array<VTypeBufPtr, RabCommitWidth>> deqPtrVec_reg{};
    Reg<VTypeBufPtr> walkPtr_reg{VTypeBufPtr(false, 0)};
    SnapshotGenerator<VTypeBufPtr> walkPtrSnapshots{};
    SnapshotGenerator<RtlVType> walkVTypeSnapshots{};
    Reg<bool> robWalkEndReg{false};
    Reg<uint8_t> commitSize_reg{0};
    Reg<uint8_t> walkSize_reg{0};
    Reg<uint8_t> spclWalkSize_reg{0};
    Reg<bool> useSnapshot_reg{false};
    RegEnable<RtlVType> snapshotVType_reg{};
    Reg<bool> allowEnqueue_reg{true};
    Reg<bool> allowEnqueueForDispatch_reg{true};
    Reg<Valid<RtlVType>> decodeResumeVType_reg{};
    Reg<bool> walkToArchVType_reg{false};

    void reset();
    void evalComb();
    void posedge();
};

/**
 * 1:1 Chisel ExceptionGen matching rtl/src/main/scala/xiangshan/backend/rob/ExceptionGen.scala
 */
class RobExceptionGen {
public:
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth; // 8
    static constexpr size_t NumWbExcpPorts = 10; // [0:ALU0/CSR, 1..3:LDU0..2, 4..5:STA0..1, 6..7:VFEX0..1, 8..9:VLSU0..1]
    static constexpr size_t NumGroups = 5;

    struct ExcpInfo {
        RobPtr robIdx{};
        FtqPtr ftqPtr{};
        uint8_t ftqOffset = 0;
        bool hasException = false;
        bool isEnqExcp = false;
        uint32_t exceptionVec = 0;
        bool satpFlushFirstFetchFault = false;
        bool isFetchMalAddr = false;
        bool flushPipe = false;
        bool satpFlush = false;
        bool isVset = false;
        bool replayInst = false;
        bool singleStep = false;
        bool crossPageIPFFix = false;
        uint8_t trigger = RtlTriggerAction::NONE;
        bool vstartEn = false;
        uint64_t vstart = 0;
        uint8_t vuopIdx = 0;
        bool isVecLoad = false;
        bool isVlm = false;
        bool isStrided = false;
        bool isIndexed = false;
        bool isWhole = false;
        uint8_t nf = 0;
        uint8_t vsew = 0;
        uint8_t veew = 0;
        uint8_t vlmul = 0;

        [[nodiscard]] bool has_exception() const noexcept {
            return hasException || flushPipe || singleStep || replayInst || RtlTriggerAction::isDmode(trigger);
        }
        [[nodiscard]] bool not_commit() const noexcept {
            return hasException || singleStep || replayInst || RtlTriggerAction::isDmode(trigger);
        }
        [[nodiscard]] bool can_writeback() const noexcept {
            return hasException || singleStep || RtlTriggerAction::isDmode(trigger);
        }
    };

    // Inputs
    Valid<RtlRedirect> in_redirect{};
    bool in_flush = false;
    std::array<Valid<ExcpInfo>, RenameWidth> in_enq{};
    std::array<Valid<ExcpInfo>, NumWbExcpPorts> in_wb{};

    // Outputs
    Valid<ExcpInfo> out_state{};
    Valid<ExcpInfo> out_wb{};

    // Registers
    Reg<bool> lastCycleFlush_reg{false};
    std::array<Reg<bool>, NumGroups> s0_out_valid_reg{};
    std::array<RegEnable<ExcpInfo>, NumGroups> s0_out_bits_reg{};
    Reg<bool> s1_out_valid_reg{false};
    RegEnable<ExcpInfo> s1_out_bits_reg{};
    Reg<bool> enq_s1_valid_reg{false};
    RegEnable<ExcpInfo> enq_s1_bits_reg{};
    Reg<bool> currentValid_reg{false};
    Reg<ExcpInfo> current_reg{};

    void reset();
    void evalComb();
    void posedge();
};

/**
 * ROB (Reorder Buffer) — 1:1 Chisel RobImp (352 entries, 8 banks x 44 rows)
 * Mirrors rtl/src/main/scala/xiangshan/backend/rob/{Rob.scala, RobEnqPtrWrapper.scala, RobDeqPtrWrapper.scala}
 */
class ROB : public XSModule {
public:
    static constexpr size_t RobSize = DefaultConfigParams::RobSize; // 352
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth; // 8
    static constexpr size_t CommitWidth = DefaultConfigParams::CommitWidth; // 8
    static constexpr size_t DispatchMargin = 8;
    static constexpr size_t BankNum = 8;
    static constexpr size_t BankEntries = RobSize / BankNum; // 44
    static constexpr size_t NumExuWbPorts = 24;
    static constexpr size_t NumWbExcpPorts = 10;

    using Ptr = RobPtr;

    enum State : uint8_t { S_IDLE = 0, S_WALK = 1 };

    struct HwRobEntry {
        bool valid = false;
        bool vls = false;
        bool interrupt_safe = true;
        bool fpWen = false;
        bool rfWen = false;
        bool wflags = false;
        bool dirtyVs = false;
        uint8_t commitType = 0;
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        bool isRVC = false;
        bool needVTB = false;
        bool isHls = false;
        RtlTracePipe traceBlockInPipe{};
        uint8_t fflags = 0;
        bool mmio = false;
        bool vxsat = false;
        uint8_t realDestSize = 0;
        uint8_t uopNum = 0;
        bool needFlush = false;
        uint8_t debug_ldest = 0;
        uint8_t debug_pdest = 0;
        uint64_t debug_pc = 0;
        uint32_t debug_instr = 0;
        uint64_t debug_fuType = 0;
        uint8_t debug_fusionNum = 0;
        uint64_t debug_exuData = 0;
    };

    // Legacy struct preserved for backward compatibility with standalone tests
    struct RobEntry {
        uint64_t pc = 0;
        uint32_t raw_inst = 0;
        uint8_t ldest = 0;
        uint8_t pdest = 0;
        uint8_t old_pdest = 0;
        uint64_t commit_data = 0;
        uint16_t rob_idx = 0;
        bool rf_wen = false;
        bool fp_wen = false;
        bool is_load = false;
        bool is_store = false;
        bool need_flush = false;
        bool completed = false;
        bool exception = false;
        bool valid = false;
    };

    // =====================================================================
    // 1:1 RTL Hardware IO Ports (matching VRob & RobImp.io)
    // =====================================================================
    uint8_t io_hartId = 0;
    Valid<RtlRedirect> io_redirect{};
    std::array<bool, RenameWidth> io_enq_needAlloc{};
    std::array<Valid<EnqRobUop>, RenameWidth> io_enq_req{};
    bool io_enq_canAccept = true;
    bool io_enq_canAcceptForDispatch = true;
    bool io_enq_isEmpty = true;
    std::array<RobPtr, RenameWidth> io_enq_resp{};

    std::array<WriteBackRobPort, NumExuWbPorts> io_writeback{};
    std::array<WriteBackRobPort, NumExuWbPorts> io_exuWriteback{};
    std::array<Valid<uint8_t>, NumExuWbPorts> io_writebackNums{};
    std::array<bool, NumWbExcpPorts> io_writebackNeedFlush{};

    SnapshotPort io_snpt{};
    bool io_trace_blockCommit = false;
    bool io_csr_intrBitSet = false;
    bool io_csr_wfiEvent = false;
    bool io_csr_criticalErrorState = false;
    bool io_lsq_mmioBusy = false;
    bool io_wfi_safeFromMem = false;
    bool io_wfi_safeFromFrontend = false;
    bool io_wfi_enable = false;
    bool io_fromVecExcpMod_busy = false;
    bool io_vstartIsZero = true;
    uint64_t io_readGPAMemData_gpaddr = 0;
    bool io_readGPAMemData_isForVSnonLeafPTE = false;

    // Hardware Outputs
    Valid<RtlRedirect> io_flushOut{};
    struct ExceptionOut {
        bool valid = false;
        uint64_t pc = 0;
        uint64_t gpaddr = 0;
        bool isForVSnonLeafPTE = false;
        uint32_t instr = 0;
        uint8_t commitType = 0;
        uint32_t exceptionVec = 0;
        bool satpFlushFirstFetchFault = false;
        bool isPcBkpt = false;
        bool isFetchMalAddr = false;
        bool singleStep = false;
        bool crossPageIPFFix = false;
        bool isInterrupt = false;
        bool isHls = false;
        bool vls = false;
        uint8_t trigger = RtlTriggerAction::NONE;
    } io_exception{};

    RobCommitIO io_commits{};
    RabCommitIO io_rabCommits{};
    VlCommitIO io_vlCommits{};
    bool io_isVsetFlushPipe = false;
    RobPtr io_robDeqPtr{};
    bool io_robFull = false;
    bool io_cpu_wfi = false;
    bool io_wfi_wfiReq = false;

    struct LsqOut {
        uint8_t lcommit = 0;
        uint8_t scommit = 0;
        bool commit = false;
        RobPtr pendingPtr{};
        RobPtr pendingPtrNext{};
    } io_lsq{};

    struct CsrOut {
        Valid<uint8_t> fflags{};
        Valid<bool> vxsat{};
        Valid<uint64_t> vstart{};
        bool dirty_fs = false;
        bool dirty_vs = false;
        uint8_t retiredInstr = 0;
    } io_csr{};

    struct ToDecodeOut {
        bool isResumeVType = false;
        bool walkToArchVType = false;
        Valid<RtlVType> walkVType{};
        Valid<RtlVType> commitVType{};
        bool commitHasVsetvl = false;
    } io_toDecode{};

    struct ReadGPAMemAddrOut {
        bool valid = false;
        FtqPtr ftqPtr{};
        uint8_t ftqOffset = 0;
    } io_readGPAMemAddr{};

    std::array<RtlTracePipe, CommitWidth> io_traceCommitBlocks{};
    std::array<FtqPtr, CommitWidth> io_traceCommitFtqIdx{};
    std::array<uint8_t, CommitWidth> io_traceCommitFtqOffset{};
    std::array<bool, CommitWidth> io_traceCommitValid{};

    // =====================================================================
    // Submodules & Registers (1:1 with RobImp)
    // =====================================================================
    RenameBuffer rab{};
    VTypeBuffer vtypeBuffer{};
    RobExceptionGen exceptionGen{};
    SnapshotGenerator<std::array<RobPtr, CommitWidth>> snapshots_gen{};

    Reg<std::array<HwRobEntry, RobSize>> robEntries_reg{};
    std::array<bool, RobSize> robEntries_dirty_mask_{};
    std::array<uint16_t, RobSize> robEntries_dirty_list_{};
    uint16_t robEntries_dirty_count_ = 0;
    RegInit<std::array<RobPtr, RenameWidth>> enqPtrVec_reg{};
    RegInit<std::array<RobPtr, CommitWidth>> deqPtrVec_reg{};
    Reg<std::array<RobPtr, CommitWidth>> walkPtrVec_reg{};
    Reg<std::array<RobPtr, CommitWidth>> walkingPtrVec_reg{};
    Reg<RobPtr> walkPtrTrue_reg{RobPtr(false, 0)};
    Reg<RobPtr> lastWalkPtr_reg{RobPtr(false, 0)};
    Reg<uint8_t> walkPtrLowBits_reg{0};

    Reg<uint8_t> robBanksRaddrThisLine_reg{0}; // 0..43 row index (OH in RTL)
    Reg<std::array<RobCommitEntryBundle, BankNum>> robDeqGroup_reg{};
    Reg<std::array<bool, CommitWidth>> hasCommitted_reg{};
    Reg<std::array<bool, CommitWidth>> donotNeedWalk_reg{};

    Reg<State> state_reg{S_IDLE};
    Reg<bool> allowEnqueue_reg{true};
    Reg<bool> allowEnqueueForDispatch_reg{true};
    Reg<bool> hasBlockBackward_reg{false};
    Reg<bool> hasWaitForward_reg{false};
    Reg<bool> hasWFI_reg{false};
    Reg<uint32_t> wfi_cycles_reg{0};
    Reg<bool> hasWFI_d1_reg{false};
    Reg<bool> wfiEvent_d1_reg{false};
    Reg<bool> wfiEvent_d2_reg{false};

    Reg<bool> isEmpty_reg{true};
    Reg<bool> intrBitSetReg{false};
    Reg<bool> deqHasFlushed_reg{false};
    Reg<bool> lastCycleFlush_reg{false};
    Reg<bool> isVsetFlushPipeReg{false};
    Reg<uint8_t> misPredBlockCounter_reg{0};
    Reg<uint8_t> deqFlushBlockCounter_reg{0};
    Reg<bool> deqHitRedirect_d1_reg{false};
    Reg<bool> deqHitRedirect_d2_reg{false};
    Reg<bool> deqCommitW_d1_reg{false};
    Reg<bool> deqCommitW_d2_reg{false};
    Reg<bool> redirectValid_d1_reg{false};
    Reg<uint16_t> redirectBegin_reg{0};
    Reg<uint16_t> redirectEnd_reg{0};
    Reg<bool> redirectAll_reg{false};

    Reg<bool> deqIsVlsExcpAndW_d1_reg{false};
    Reg<bool> deqIsVlsExcpAndW_d2_reg{false};
    Reg<bool> deqVlsCanCommit_reg{false};
    Reg<bool> deqVlsExcpLock_reg{false};
    Reg<bool> deqVlsExceptionNeedCommit_reg{false};
    Reg<uint8_t> deqVlsExceptionCommitSize_reg{0};
    Reg<bool> rabVecLoadExcpValid_reg{false};
    RegEnable<bool> rabVecLoadExcpStrided_reg{false};
    RegEnable<bool> rabVecLoadExcpVlm_reg{false};

    RegInit<RabCommitIO> rabCommits_reg{};
    RegInit<VlCommitIO> vlCommits_reg{};
    Reg<uint8_t> lsq_lcommit_reg{0};
    Reg<uint8_t> lsq_scommit_reg{0};
    Reg<bool> lsq_commit_reg{false};
    Reg<RobPtr> lsq_pendingPtr_reg{RobPtr(false, 0)};
    Reg<RobPtr> lsq_pendingPtrNext_reg{RobPtr(false, 0)};

    Reg<Valid<uint8_t>> csr_fflags_reg{};
    Reg<bool> csr_dirty_fs_reg{false};
    Reg<bool> csr_dirty_vs_reg{false};
    Reg<Valid<bool>> csr_vxsat_reg{};
    Reg<Valid<uint64_t>> csr_vstart_reg{};
    Reg<bool> isCommitReg_reg{false};
    RegEnable<uint8_t> trueCommitCnt_reg{0};
    Reg<uint64_t> instrCntReg_reg{0};

    Reg<bool> excp_out_valid_reg{false};
    RegEnable<ExceptionOut> excp_out_bits_reg{};

    // =====================================================================
    // Backward-compatible legacy fields/methods for standalone unit tests
    // =====================================================================
    bool in_reset = false;
    bool has_block_backward = false;
    bool wrongpath_block_backward = false;
    uint8_t unblock_delay = 0;
    uint8_t mispred_block_counter = 0;
    int enq_count = 0;
    int commit_count = 0;
    bool redirect_valid = false;
    int redirect_target_count = 0;
    bool legacy_pulse_redirect = false;
    std::array<uint8_t, RobSize> legacy_old_pdest{};

    struct Snapshot {
        uint16_t rob_idx = 0;
        bool valid = false;
    };
    static constexpr size_t SnptSize = 4;
    std::array<Snapshot, SnptSize> snapshots{};
    int snpt_enq_ptr = 0;
    int snpt_count = 0;

    ROB();
    ~ROB() override = default;

    bool legacy_mode = true;
    void setLegacyMode(bool v) noexcept { legacy_mode = v; }

    void reset(bool rst) override;
    void evalComb() override;
    void posedge() override;

    // Legacy helpers preserved for standalone unit tests
    [[nodiscard]] bool canAccept(size_t n = 1) const noexcept {
        (void)n;
        return io_enq_canAccept;
    }
    [[nodiscard]] bool canAcceptForDispatch() const noexcept {
        return io_enq_canAcceptForDispatch;
    }
    [[nodiscard]] bool isEmpty() const noexcept {
        return RobPtr::isEmpty(enqPtrVec_reg.read()[0], deqPtrVec_reg.read()[0]);
    }
    [[nodiscard]] int getCount() const noexcept {
        return static_cast<int>(RobPtr::distanceBetween(enqPtrVec_reg.read()[0], deqPtrVec_reg.read()[0]));
    }
    [[nodiscard]] int getHead() const noexcept { return static_cast<int>(deqPtrVec_reg.read()[0].value); }
    [[nodiscard]] int getTail() const noexcept { return static_cast<int>(enqPtrVec_reg.read()[0].value); }

    bool enqueueUop(const Decode::MicroOp& uop, uint16_t& assigned_idx);
    void setCompleted(uint16_t rob_idx, uint64_t data = 0);
    size_t commitBatch(std::array<RobEntry, CommitWidth>& committed, size_t max_commit = CommitWidth);
    void redirect(uint16_t target_rob_idx);
    void recordSnapshot(uint16_t rob_idx);
    void flushSnapshots(uint16_t target_rob_idx);
    void triggerMispredBlock(uint32_t wrongpath_rob_uops = 0, uint16_t rob_idx = 0);
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::ROB;
}

#endif // __CPU_KMHV3_CTRLBLOCK_ROB_HH__
