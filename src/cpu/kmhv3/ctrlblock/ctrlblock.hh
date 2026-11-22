#ifndef __CPU_KMHV3_CTRLBLOCK_CTRLBLOCK_HH__
#define __CPU_KMHV3_CTRLBLOCK_CTRLBLOCK_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/decode.hh"
#include "cpu/kmhv3/ctrlblock/dispatch.hh"
#include "cpu/kmhv3/ctrlblock/fusion_decoder.hh"
#include "cpu/kmhv3/ctrlblock/lsq_enq_ctrl.hh"
#include "cpu/kmhv3/ctrlblock/mem_ctrl.hh"
#include "cpu/kmhv3/ctrlblock/redirect_gen.hh"
#include "cpu/kmhv3/ctrlblock/rename.hh"
#include "cpu/kmhv3/ctrlblock/rob.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 Chisel PipelineConnectPipe matching PipelineConnectPipe.sv
 */
template <typename T>
class RtlPipelineConnect {
public:
    Reg<bool> valid_reg{false};
    Reg<T> data_reg{};

    void reset() {
        valid_reg.reset();
        data_reg.reset();
    }

    void evalUpdates(bool inValid, const T& inBits, bool outReady, bool rightOutFire, bool isFlush) {
        bool leftFire = inValid && outReady;
        bool curValid = valid_reg.read();
        bool nextValid = !isFlush && (leftFire || (!rightOutFire && curValid));
        valid_reg.write(nextValid);
        if (leftFire) {
            data_reg.write(inBits);
        } else {
            data_reg.write(data_reg.read());
        }
    }

    void posedge(bool rst) {
        if (rst) {
            valid_reg.reset();
        } else {
            valid_reg.posedge();
        }
        data_reg.posedge();
    }

    [[nodiscard]] bool valid() const noexcept { return valid_reg.read(); }
    [[nodiscard]] const T& bits() const noexcept { return data_reg.read(); }
};

/**
 * 1:1 Chisel PipeGroupConnect matching PipeGroupConnect.scala
 */
template <typename T, size_t N>
class RtlPipeGroupConnect {
public:
    Reg<std::array<bool, N>> validVec_reg{};
    Reg<std::array<T, N>> dataVec_reg{};

    void reset() {
        validVec_reg.reset();
        dataVec_reg.reset();
    }

    [[nodiscard]] bool anyValid() const noexcept {
        const auto& v = validVec_reg.read();
        for (size_t i = 0; i < N; ++i) {
            if (v[i]) return true;
        }
        return false;
    }

    [[nodiscard]] bool canAccept(bool outAllFire) const noexcept {
        return outAllFire || !anyValid();
    }

    void evalUpdates(const std::array<bool, N>& inValid,
                     const std::array<T, N>& inBits,
                     const std::array<bool, N>& outReady,
                     bool outAllFire,
                     bool flush) {
        bool canAcc = canAccept(outAllFire);
        const auto& curV = validVec_reg.read();
        const auto& curD = dataVec_reg.read();
        auto nextV = curV;
        auto nextD = curD;

        for (size_t i = 0; i < N; ++i) {
            if (flush) {
                nextV[i] = false;
            } else if (inValid[i] && canAcc) {
                nextV[i] = true;
            } else if (outReady[i]) {
                nextV[i] = false;
            }
            if (inValid[i] && canAcc) {
                nextD[i] = inBits[i];
            }
        }
        validVec_reg.write(nextV);
        dataVec_reg.write(nextD);
    }

    void posedge(bool rst) {
        if (rst) {
            validVec_reg.reset();
        } else {
            validVec_reg.posedge();
        }
        dataVec_reg.posedge();
    }

    [[nodiscard]] const std::array<bool, N>& valids() const noexcept { return validVec_reg.read(); }
    [[nodiscard]] const std::array<T, N>& data() const noexcept { return dataVec_reg.read(); }
};

struct GPAMemEntry {
    uint64_t gpaddr = 0;
    bool isForVSnonLeafPTE = false;
};

/**
 * 1:1 Chisel GPAMem matching GPAMem.scala
 */
class RtlGPAMem {
public:
    RtlSyncDataModule<GPAMemEntry, 64, 1, 1, true> mem{};
    RegEnable<uint8_t> ftqOffset_reg{0};

    GPAMemEntry out_exceptionReadData{};

    void reset() {
        mem.warmReset();
        ftqOffset_reg.en = false;
        out_exceptionReadData = GPAMemEntry{};
    }

    void evalReads() {
        mem.evalComb();
        uint64_t base = mem.io_rdata[0].gpaddr;
        uint64_t off = static_cast<uint64_t>(ftqOffset_reg.read() & 0x1Fu) << 1;
        out_exceptionReadData.gpaddr = base + off;
        out_exceptionReadData.isForVSnonLeafPTE = mem.io_rdata[0].isForVSnonLeafPTE;
    }

    void evalUpdates(bool wen, uint8_t waddr, const GPAMemEntry& wdata,
                     bool ren, uint8_t raddr, uint8_t ftqOffset) {
        mem.io_wen[0] = wen;
        mem.io_waddr[0] = static_cast<uint16_t>(waddr & 0x3Fu);
        mem.io_wdata[0] = wdata;
        mem.io_ren[0] = ren;
        mem.io_raddr[0] = static_cast<uint16_t>(raddr & 0x3Fu);
        mem.evalComb();
        ftqOffset_reg.update(static_cast<uint8_t>(ftqOffset & 0x1Fu), ren);
    }

    void posedge(bool rst) {
        if (!rst) {
            mem.posedge();
            ftqOffset_reg.posedge();
        } else {
            mem.warmReset();
            ftqOffset_reg.en = false;
        }
    }
};

/**
 * 1:1 Chisel Trace + TraceBuffer matching Trace.scala & TraceBuffer.scala
 */
class RtlTrace {
public:
    static constexpr size_t CommitWidth = DefaultConfigParams::CommitWidth; // 8
    static constexpr size_t TraceGroupNum = 3;
    using TracePtr = CircularQueuePtr<CommitWidth>;

    struct TraceBlockEntry {
        bool valid = false;
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        uint8_t itype = 0;
        uint8_t iretire = 0;
        bool ilastsize = false;
    };

    // Inputs
    bool in_enable = false;
    bool in_stall = false;
    std::array<TraceBlockEntry, CommitWidth> in_fromRob{};

    // Outputs
    bool out_blockRobCommit = false;
    std::array<TraceBlockEntry, TraceGroupNum> out_toPcMem{};
    std::array<TraceBlockEntry, TraceGroupNum> out_toEncoder{};

    // Stage 1 regs
    std::array<Reg<bool>, CommitWidth> s1_valid_reg{};
    std::array<RegEnable<TraceBlockEntry>, CommitWidth> s1_bits_reg{};

    // Stage 2 (TraceBuffer) regs
    Reg<std::array<TraceBlockEntry, CommitWidth>> traceEntries_reg{};
    Reg<bool> blockCommit_reg{false};
    Reg<TracePtr> enqPtr_reg{TracePtr(false, 0)};
    Reg<TracePtr> deqPtr_reg{TracePtr(false, 0)};
    Reg<TracePtr> deqPtrPre_reg{TracePtr(false, 0)};

    // Stage 3 regs
    Reg<std::array<TraceBlockEntry, TraceGroupNum>> s3_groups_reg{};

    void reset() {
        for (size_t i = 0; i < CommitWidth; ++i) {
            s1_valid_reg[i].reset();
            s1_bits_reg[i].reset();
        }
        traceEntries_reg.reset();
        blockCommit_reg.reset();
        enqPtr_reg.reset();
        deqPtr_reg.reset();
        deqPtrPre_reg.reset();
        s3_groups_reg.reset();
        in_enable = false;
        in_stall = false;
        in_fromRob.fill(TraceBlockEntry{});
        out_blockRobCommit = false;
        out_toPcMem.fill(TraceBlockEntry{});
        out_toEncoder.fill(TraceBlockEntry{});
    }

    void evalBlockOut() {
        out_blockRobCommit = blockCommit_reg.read();
    }

    void evalComb() {
        bool blk = blockCommit_reg.read();
        out_blockRobCommit = blk;

        // Stage 1 -> Stage 2 input
        std::array<TraceBlockEntry, CommitWidth> s2_in{};
        for (size_t i = 0; i < CommitWidth; ++i) {
            s2_in[i] = s1_bits_reg[i].read();
            s2_in[i].valid = s1_valid_reg[i].read();
        }

        // Stage 2 compress
        std::array<bool, CommitWidth> needPcVec{};
        for (size_t i = 0; i < CommitWidth; ++i) {
            bool rightHasValid = false;
            for (size_t j = i + 1; j < CommitWidth; ++j) {
                if (s2_in[j].valid) rightHasValid = true;
            }
            bool notNone = (s2_in[i].itype != RtlItype::NONE);
            needPcVec[i] = s2_in[i].valid && (notNone || !rightHasValid) && !blk;
        }

        auto blocksUpdate = s2_in;
        for (size_t i = 1; i < CommitWidth; ++i) {
            if (!needPcVec[i - 1]) {
                blocksUpdate[i].iretire = static_cast<uint8_t>(blocksUpdate[i - 1].iretire + s2_in[i].iretire);
                blocksUpdate[i].ftqOffset = blocksUpdate[i - 1].ftqOffset;
                blocksUpdate[i].ftqIdx = blocksUpdate[i - 1].ftqIdx;
            }
        }

        std::array<uint8_t, CommitWidth> countVec{};
        uint8_t running = 0;
        for (size_t i = 0; i < CommitWidth; ++i) {
            if (needPcVec[i]) ++running;
            countVec[i] = running;
        }
        uint8_t numNeedPc = countVec[CommitWidth - 1];

        TracePtr enqPtr = enqPtr_reg.read();
        TracePtr deqPtr = deqPtr_reg.read();
        TracePtr deqPtrPre = deqPtrPre_reg.read();

        TracePtr enqPtrNext = enqPtr + numNeedPc;
        TracePtr deqPlusG = deqPtr + static_cast<uint32_t>(TraceGroupNum);
        TracePtr deqPtrNext = (deqPlusG > enqPtrNext) ? enqPtrNext : deqPlusG;
        bool canNotTraceAll = TracePtr::distanceBetween(enqPtrNext, deqPtrNext) > 0;
        bool nextBlock = in_enable && (canNotTraceAll || in_stall);

        const auto& curEntries = traceEntries_reg.read();
        auto nextEntries = curEntries;
        for (size_t i = 0; i < CommitWidth; ++i) {
            if (needPcVec[i]) {
                TracePtr dst = enqPtr + static_cast<uint32_t>(countVec[i] - 1u);
                nextEntries[dst.value] = blocksUpdate[i];
            }
        }

        std::array<TraceBlockEntry, TraceGroupNum> s2_groups{};
        for (size_t g = 0; g < TraceGroupNum; ++g) {
            TracePtr gp = deqPtrPre + static_cast<uint32_t>(g);
            if (gp < enqPtr) {
                s2_groups[g] = curEntries[gp.value];
            } else {
                s2_groups[g] = TraceBlockEntry{};
                s2_groups[g].valid = false;
            }
        }

        out_toPcMem = s2_groups;
        out_toEncoder = s3_groups_reg.read();

        // Update Stage 1, 2, 3 registers
        for (size_t i = 0; i < CommitWidth; ++i) {
            if (!blk) {
                s1_valid_reg[i].write(in_fromRob[i].valid);
            } else {
                s1_valid_reg[i].write(s1_valid_reg[i].read());
            }
            s1_bits_reg[i].update(in_fromRob[i], in_fromRob[i].valid);
        }
        traceEntries_reg.write(nextEntries);
        blockCommit_reg.write(nextBlock);
        enqPtr_reg.write(enqPtrNext);
        deqPtr_reg.write(deqPtrNext);
        deqPtrPre_reg.write(deqPtr);
        s3_groups_reg.write(s2_groups);
    }

    void posedge(bool rst) {
        if (rst) {
            for (size_t i = 0; i < CommitWidth; ++i) {
                s1_valid_reg[i].reset();
                s1_bits_reg[i].reset();
            }
            blockCommit_reg.reset();
            enqPtr_reg.reset();
            deqPtr_reg.reset();
        } else {
            for (size_t i = 0; i < CommitWidth; ++i) {
                s1_valid_reg[i].posedge();
                s1_bits_reg[i].posedge();
            }
            blockCommit_reg.posedge();
            enqPtr_reg.posedge();
            deqPtr_reg.posedge();
        }
        traceEntries_reg.posedge();
        deqPtrPre_reg.posedge();
        s3_groups_reg.posedge();
    }
};

struct CFIRobIdxSnapshot {
    std::array<RobPtr, 8> robIdx{};
    std::array<bool, 8> isCFI{};
};

struct RtlResolve {
    bool valid = false;
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    bool taken = false;
    bool mispredict = false;
    uint8_t branchType = 0;
    uint8_t rasAction = 0;
    uint64_t target_addr = 0; // 49b PrunedAddr
};

struct RtlCallRetCommit {
    bool valid = false;
    FtqPtr ftqPtr{};
    uint8_t rasAction = 0;
};

struct RtlMdpTrain {
    bool valid = false;
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    bool isRVC = false;
    FtqPtr stFtqIdx{};
    uint8_t stFtqOffset = 0;
    bool stIsRVC = false;

    [[nodiscard]] int64_t getPcOffset() const noexcept {
        int64_t base = static_cast<int64_t>(ftqOffset & 0x1Fu) << 1;
        return isRVC ? base : (base - 2);
    }
    [[nodiscard]] int64_t getStPcOffset() const noexcept {
        int64_t base = static_cast<int64_t>(stFtqOffset & 0x1Fu) << 1;
        return stIsRVC ? base : (base - 2);
    }
};

/**
 * 1:1 Chisel CtrlBlock matching rtl/src/main/scala/xiangshan/backend/CtrlBlock.scala
 */
class CtrlBlock {
public:
    static constexpr size_t DecodeWidth = DefaultConfigParams::DecodeWidth;   // 8
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;   // 8
    static constexpr size_t CommitWidth = DefaultConfigParams::CommitWidth;   // 8
    static constexpr size_t NumExuWbPorts = ROB::NumExuWbPorts;               // 24
    static constexpr size_t NumPcMemRead = 16;

    // Legacy compatibility fields (used by top/kmhv3_cpu.cc & unit tests)
    bool in_reset = true;
    bool resolve_0_valid = false;
    bool resolve_0_mispredict = false;
    bool resolve_0_taken = false;
    bool resolve_1_valid = false;
    bool ftq_ahead_valid = false;
    uint8_t ftq_ahead_flag = 0;
    uint8_t ftq_ahead_value = 0;

    // =====================================================================
    // 1:1 Top-Level Hardware IO Ports (matching VCtrlBlock.h)
    // =====================================================================
    uint8_t io_fromTop_hartId = 0;
    bool io_toTop_cpuWfi = false;

    // Frontend <-> CtrlBlock
    std::array<bool, DecodeWidth> io_frontend_cfVec_valid{};
    std::array<bool, DecodeWidth> io_frontend_cfVec_ready{};
    std::array<DecodeInUop, DecodeWidth> io_frontend_cfVec_bits{};

    bool io_frontend_fromFtq_wen = false;
    uint8_t io_frontend_fromFtq_ftqIdx = 0;       // 6b
    uint64_t io_frontend_fromFtq_startPc_addr = 0; // 50b PrunedAddr (GuardedPc >> 1)

    bool io_frontend_fromIfu_gpAddrMem_wen = false;
    uint8_t io_frontend_fromIfu_gpAddrMem_waddr = 0;
    GPAMemEntry io_frontend_fromIfu_gpAddrMem_wdata{};

    Valid<RtlRedirect> io_frontend_toFtq_redirect{};
    Valid<FtqPtr> io_frontend_toFtq_ftqIdxAhead{};
    std::array<RtlResolve, 3> io_frontend_toFtq_resolve{};
    Valid<FtqPtr> io_frontend_toFtq_commit{};
    std::array<RtlCallRetCommit, CommitWidth> io_frontend_toFtq_callRetCommit{};

    bool io_frontend_toIBuf_decodeCanAccept = true;
    bool io_frontend_toIBuf_resumingVType = false;
    bool io_frontend_toIBuf_walkToArchVType = false;
    Valid<RtlVType> io_frontend_toIBuf_walkVType{};
    RtlVType io_frontend_toIBuf_vsetvlVType{};
    Valid<RtlVType> io_frontend_toIBuf_commitVType{};
    bool io_frontend_toIBuf_commitHasVsetvl = false;

    bool io_frontend_backendEmpty = true;
    bool io_frontend_wfi_wfiReq = false;
    bool io_frontend_wfi_wfiSafe = false;

    // CSR / Decode / BJU Resolve
    CustomCSRCtrl io_csrCtrl{};
    CSRToDecode io_fromCSR_toDecode{};
    bool io_fromCSR_instrAddrTransType_sv39 = false;
    bool io_fromCSR_instrAddrTransType_sv48 = false;
    uint8_t io_fromCSR_traceCSR_lastPriv = 0;
    uint8_t io_fromCSR_traceCSR_currentPriv = 0;
    uint64_t io_fromCSR_traceCSR_cause = 0;
    uint64_t io_fromCSR_traceCSR_tval = 0;
    uint64_t io_fromCSR_traceCSR_mstatus = 0;
    Valid<TrapInstInfo> io_toCSR_trapInstInfo{};

    RtlVType io_toDecode_vsetvlVType{};
    uint8_t io_toDecode_vstart = 0;
    std::array<RtlResolve, 3> io_fromBJUResolve{};

    // Exu Writeback & Redirect
    std::array<WriteBackRobPort, NumExuWbPorts> io_fromWB_wbData{};
    Valid<RtlRedirect> io_fromWB_delayedOldestExuRedirect{};

    // MemBlock <-> CtrlBlock
    std::array<Valid<StoreUnitToLFST>, 2> io_fromMem_stIn{};
    Valid<RtlRedirect> io_fromMem_violation{};
    RtlMdpTrain io_fromMem_mdpTrain{};

    Valid<uint8_t> io_fromMemToLsqEnqCtrl_lqDeq{};
    Valid<uint8_t> io_fromMemToLsqEnqCtrl_sqDeq{};
    Valid<LqPtr> io_fromMemToLsqEnqCtrl_lqRedirectPtr{};
    Valid<SqPtr> io_fromMemToLsqEnqCtrl_sqRedirectPtr{};
    bool io_fromMemToLsqEnqCtrl_lqRecoverStall = false;
    bool io_fromMemToLsqEnqCtrl_sqRecoverStall = false;

    std::array<uint8_t, RenameWidth> io_toMem_lsqEnqIO_needAlloc{};
    std::array<bool, RenameWidth> io_toMem_lsqEnqIO_iqAccept{};
    std::array<Valid<LsqEnqReqBits>, RenameWidth> io_toMem_lsqEnqIO_req{};
    bool io_toMem_lsqEnqIO_canAccept = true;
    bool io_toMem_wfi_wfiReq = false;
    bool io_toMem_wfi_wfiSafe = false;

    // Scheduler / DataPath / IssueBlocks <-> CtrlBlock
    std::array<uint8_t, 22> io_toDispatch_IQValidNumVec{};
    std::array<DispatchWakeUpPort, 9> io_toDispatch_wakeUpInt{};
    std::array<DispatchWakeUpPort, 4> io_toDispatch_wakeUpFp{};
    std::array<Valid<uint8_t>, 9> io_toDispatch_wbPregsInt{};
    std::array<Valid<uint8_t>, 8> io_toDispatch_wbPregsFp{};
    std::array<Valid<uint8_t>, 6> io_toDispatch_wbPregsVec{};
    std::array<Valid<uint8_t>, 4> io_toDispatch_wbPregsV0{};
    std::array<Valid<uint8_t>, 4> io_toDispatch_wbPregsVl{};
    std::array<bool, 9> io_toDispatch_og0Cancel{};
    std::array<bool, 3> io_toDispatch_ldCancel{};
    VlWriteBackInfo io_toDispatch_vlWriteBackInfo{};

    std::array<bool, 22> io_toIssueBlock_intUops_valid{};
    std::array<bool, 22> io_toIssueBlock_intUops_ready{};
    std::array<DispatchOutUop, 22> io_toIssueBlock_intUops_bits{};

    std::array<bool, 8> io_toIssueBlock_fpUops_valid{};
    std::array<bool, 8> io_toIssueBlock_fpUops_ready{};
    std::array<DispatchOutUop, 8> io_toIssueBlock_fpUops_bits{};

    std::array<bool, 8> io_toIssueBlock_vfUops_valid{};
    std::array<bool, 8> io_toIssueBlock_vfUops_ready{};
    std::array<DispatchOutUop, 8> io_toIssueBlock_vfUops_bits{};

    Valid<RtlRedirect> io_toIssueBlock_flush{};
    Valid<RtlRedirect> io_toDataPath_flush{};
    Valid<RtlRedirect> io_toExuBlock_flush{};
    Valid<RtlRedirect> io_redirect{};

    std::array<bool, 6> io_toDataPath_fromDataPathValid{};
    std::array<FtqPtr, 6> io_toDataPath_fromDataPathFtqPtr{};
    std::array<uint8_t, 6> io_toDataPath_fromDataPathFtqOffset{};
    std::array<uint64_t, 3> io_toDataPath_toDataPathTargetPC{};
    std::array<uint64_t, 6> io_toDataPath_toDataPathPC{};

    // ROB / CSR / LSQ / VecExcp / Trace external ports
    bool io_robio_csr_intrBitSet = false;
    bool io_robio_csr_wfiEvent = false;
    bool io_robio_csr_criticalErrorState = false;
    uint64_t io_robio_csr_trapTarget_pc = 0;
    bool io_robio_csr_trapTarget_raiseIPF = false;
    bool io_robio_csr_trapTarget_raiseIAF = false;
    bool io_robio_csr_trapTarget_raiseIGPF = false;

    Valid<uint8_t> io_robio_csr_fflags{};
    Valid<bool> io_robio_csr_vxsat{};
    Valid<uint64_t> io_robio_csr_vstart{};
    bool io_robio_csr_dirty_fs = false;
    bool io_robio_csr_dirty_vs = false;
    uint8_t io_robio_csr_perfinfo_retiredInstr = 0;

    ROB::ExceptionOut io_robio_exception{};
    ROB::LsqOut io_robio_lsq{};
    bool io_robio_lsq_mmioBusy = false;
    RobPtr io_robio_robDeqPtr{};
    Valid<RtlVType> io_robio_commitVType_vtype{};
    bool io_robio_commitVType_hasVsetvl = false;
    bool io_perfInfo_ctrlInfo_robFull = false;
    bool io_fromVecExcpMod_busy = false;
    std::array<Valid<std::pair<uint8_t, uint8_t>>, RenameWidth> io_toVecExcpMod_logicPhyRegMap{};
    std::array<Valid<uint8_t>, RenameWidth> io_toVecExcpMod_ratOldPdest_v0{};
    std::array<Valid<uint8_t>, RenameWidth> io_toVecExcpMod_ratOldPdest_vec{};

    bool io_traceCoreInterface_fromEncoder_enable = false;
    bool io_traceCoreInterface_fromEncoder_stall = false;
    uint8_t io_traceCoreInterface_toEncoder_priv = 0;
    uint64_t io_traceCoreInterface_toEncoder_mstatus = 0;
    uint64_t io_traceCoreInterface_toEncoder_trap_cause = 0;
    uint64_t io_traceCoreInterface_toEncoder_trap_tval = 0;
    std::array<RtlTrace::TraceBlockEntry, 3> io_traceCoreInterface_toEncoder_groups{};
    std::array<uint64_t, 3> io_traceCoreInterface_toEncoder_groups_iaddr{};

    // =====================================================================
    // 1:1 Internal Submodules & Pipeline Registers
    // =====================================================================
private:
    std::unique_ptr<Decode> decode;
    std::unique_ptr<Rename> rename;
    std::unique_ptr<Dispatch> dispatch;
    std::unique_ptr<ROB> rob;
    std::unique_ptr<LsqEnqCtrl> lsq_enq_ctrl;
    std::unique_ptr<RedirectGenerator> redirect_gen;

public:
    FusionDecoder fusion_decoder{};
    MemCtrl mem_ctrl{};
    RtlGPAMem gpa_mem{};
    RtlTrace trace_mod{};
    RtlSyncDataModule<uint64_t, 64, NumPcMemRead, 1, true> pc_mem{};
    SnapshotGenerator<CFIRobIdxSnapshot> snpt{};

    // pcMem write outer RegNext/RegEnable
    Reg<bool> pcMem_wen_d1_reg{false};
    RegEnable<uint8_t> pcMem_waddr_d1_reg{0};
    RegEnable<uint64_t> pcMem_wdata_d1_reg{0};

    // Redirect & ROB flush pipeline registers
    Reg<bool> s1_robFlushValid_reg{false};
    RegEnable<RtlRedirect> s1_robFlushBits_reg{};
    Reg<uint64_t> robFlushPCOffset_reg{0};
    RegEnable<uint64_t> s2_robFlushPc_reg{0};

    Reg<bool> s2_s4_redirectValid_reg{false};
    RegEnable<RtlRedirect> s2_s4_redirectBits_reg{};
    Reg<bool> s3_s5_redirectValid_reg{false};
    RegEnable<RtlRedirect> s3_s5_redirectBits_reg{};
    Reg<bool> s2_s4_pendingRedirectValid_reg{false};
    Reg<bool> toFtq_redirectValid_d1_reg{false};

    std::array<Reg<bool>, 3> robFlushAhead_delay_reg{};
    Reg<bool> s5_flushFromRobValid_reg{false};
    RegEnable<RtlRedirect> frontendFlushBits_reg{};
    std::array<Reg<bool>, 3> csrIsTrap_delay_reg{};
    RegEnable<uint64_t> s5_robFlushTarget_reg{0};
    RegEnable<bool> s5_robFlushIAF_reg{false};
    RegEnable<bool> s5_robFlushIPF_reg{false};
    RegEnable<bool> s5_robFlushIGPF_reg{false};

    // Load violation replay & MDP train registers
    Reg<bool> loadReplayValid_reg{false};
    RegEnable<RtlRedirect> loadReplayBits_reg{};
    Reg<uint64_t> loadRedirectTargetOffset_reg{0};
    Reg<uint64_t> loadRedirectPcOffset_reg{0};
    RegEnable<int64_t> mdpLoadOffset_reg{0};
    RegEnable<int64_t> mdpStoreOffset_reg{0};
    Reg<bool> mdpTrainValid_d1_reg{false};

    // Delayed Exu writeback registers (24 channels)
    std::array<Reg<bool>, NumExuWbPorts> delayedNotFlushedWbValid_reg{};
    std::array<Reg<bool>, NumExuWbPorts> delayedWbValid_reg{};
    std::array<RegEnable<WriteBackRobPort>, NumExuWbPorts> delayedWbBits_reg{};
    std::array<Reg<bool>, NumExuWbPorts> delayedWbNumsValid_reg{};
    std::array<RegEnable<uint8_t>, NumExuWbPorts> delayedWbNumsBits_reg{};

    // Snapshot flushVecNext registers
    std::array<Reg<bool>, 4> snptFlushVecNext_reg{};

    // Decode buffer & pipeline stages
    Reg<std::array<bool, DecodeWidth>> decodeBufValid_reg{};
    Reg<std::array<DecodeInUop, DecodeWidth>> decodeBufBits_reg{};
    std::array<RtlPipelineConnect<DecodeOutUop>, RenameWidth> decodePipeRename{};
    RtlPipeGroupConnect<RenameOutUop, RenameWidth> renamePipeDispatch{};

    // Dispatch -> ROB 1-cycle register stage
    Reg<std::array<bool, RenameWidth>> enqRob_needAlloc_reg{};
    std::array<Reg<bool>, RenameWidth> enqRob_reqValid_reg{};
    std::array<RegEnable<EnqRobUop>, RenameWidth> enqRob_reqBits_reg{};

    // Misc 1-cycle / multi-cycle delayed signals
    Reg<CustomCSRCtrl> csrCtrl_d1_reg{};
    Reg<bool> robFull_d1_reg{false};
    Reg<bool> singleStep_rename_d1_reg{false};
    Reg<bool> singleStep_dispatch_d1_reg{false};
    Reg<bool> frontendCommitValid_reg{false};
    RegEnable<FtqPtr> frontendCommitBits_reg{};
    std::array<Reg<bool>, CommitWidth> callRetValid_reg{};
    std::array<RegEnable<FtqPtr>, CommitWidth> callRetFtqPtr_reg{};
    std::array<RegEnable<uint8_t>, CommitWidth> callRetRasAction_reg{};
    Reg<bool> decodeHasValid_d1_reg{false};
    Reg<bool> renameHasValid_d1_reg{false};
    Reg<bool> dispEnqHasValid_d1_reg{false};
    Reg<bool> robIsEmpty_d1_reg{true};
    Reg<bool> backendEmpty_reg{true};
    std::array<Reg<bool>, 5> cpuWfi_delay_reg{};
    Reg<uint8_t> retiredInstr_d1_reg{0};

public:
    CtrlBlock();
    ~CtrlBlock();

    void reset(bool rst);
    void evalComb();
    void posedge();

    [[nodiscard]] Decode* getDecode() noexcept { return decode.get(); }
    [[nodiscard]] Rename* getRename() noexcept { return rename.get(); }
    [[nodiscard]] Dispatch* getDispatch() noexcept { return dispatch.get(); }
    [[nodiscard]] ROB* getROB() noexcept { return rob.get(); }
    [[nodiscard]] LsqEnqCtrl* getLsqEnqCtrl() noexcept { return lsq_enq_ctrl.get(); }
    [[nodiscard]] RedirectGenerator* getRedirectGen() noexcept { return redirect_gen.get(); }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::CtrlBlock;
}

#endif // __CPU_KMHV3_CTRLBLOCK_CTRLBLOCK_HH__
