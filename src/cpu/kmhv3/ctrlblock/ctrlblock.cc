#include "cpu/kmhv3/ctrlblock/ctrlblock.hh"

namespace gem5::kmhv3 {

namespace {

constexpr uint64_t kMask50 = (1ULL << 50) - 1ULL; // VAddrBits = 50
constexpr uint64_t kMask51 = (1ULL << 51) - 1ULL; // GuardedVAddrBits = 51

inline uint64_t guardedPcToUInt(uint64_t addr50) noexcept {
    return ((addr50 & kMask50) << 1) & kMask51;
}

inline uint64_t unGuardPcToUInt(uint64_t addr50) noexcept {
    return ((addr50 & ((1ULL << 49) - 1ULL)) << 1) & kMask50;
}

inline uint64_t signExtOffset51(int64_t off) noexcept {
    return static_cast<uint64_t>(off) & kMask51;
}

inline Valid<RtlRedirect> findOldestRedirect(const Valid<RtlRedirect>& in1,
                                             const Valid<RtlRedirect>& in2) noexcept {
    if (in1.valid && !in2.valid) return in1;
    if (!in1.valid && in2.valid) return in2;
    if (in1.valid && in2.valid) {
        return RobPtr::isAfter(in1.bits.robIdx, in2.bits.robIdx) ? in2 : in1;
    }
    return in1;
}

inline bool needFlushAny(const RobPtr& ptr,
                         const Valid<RtlRedirect>& r1,
                         const Valid<RtlRedirect>& r2) noexcept {
    return (r1.valid && r1.bits.needFlush(ptr)) ||
           (r2.valid && r2.bits.needFlush(ptr));
}

constexpr std::array<size_t, 10> kWbExcpIndices = {0, 9, 10, 11, 12, 13, 20, 21, 22, 23};

} // namespace

CtrlBlock::CtrlBlock()
    : decode(std::make_unique<Decode>()),
      rename(std::make_unique<Rename>()),
      dispatch(std::make_unique<Dispatch>()),
      rob(std::make_unique<ROB>()),
      lsq_enq_ctrl(std::make_unique<LsqEnqCtrl>()),
      redirect_gen(std::make_unique<RedirectGenerator>())
{
    rob->setLegacyMode(false);
    reset(true);
}

CtrlBlock::~CtrlBlock() = default;

void CtrlBlock::reset(bool rst) {
    in_reset = rst;

    decode->reset(rst);
    rename->reset(rst);
    dispatch->reset(rst);
    rob->reset(rst);
    lsq_enq_ctrl->reset(rst);
    redirect_gen->reset(rst);

    if (rst) {
        fusion_decoder.reset();
        mem_ctrl.reset();
        gpa_mem.reset();
        trace_mod.reset();
        pc_mem.warmReset();
        snpt.reset();

        pcMem_wen_d1_reg.reset();
        pcMem_waddr_d1_reg.reset();
        pcMem_wdata_d1_reg.reset();

        s1_robFlushValid_reg.reset();
        s1_robFlushBits_reg.reset();
        robFlushPCOffset_reg.reset();
        s2_robFlushPc_reg.reset();

        s2_s4_redirectValid_reg.reset();
        s2_s4_redirectBits_reg.reset();
        s3_s5_redirectValid_reg.reset();
        s3_s5_redirectBits_reg.reset();
        s2_s4_pendingRedirectValid_reg.reset();
        toFtq_redirectValid_d1_reg.reset();

        for (auto& r : robFlushAhead_delay_reg) r.reset();
        s5_flushFromRobValid_reg.reset();
        frontendFlushBits_reg.reset();
        for (auto& r : csrIsTrap_delay_reg) r.reset();
        s5_robFlushTarget_reg.reset();
        s5_robFlushIAF_reg.reset();
        s5_robFlushIPF_reg.reset();
        s5_robFlushIGPF_reg.reset();

        loadReplayValid_reg.reset();
        loadReplayBits_reg.reset();
        loadRedirectTargetOffset_reg.reset();
        loadRedirectPcOffset_reg.reset();
        mdpLoadOffset_reg.reset();
        mdpStoreOffset_reg.reset();
        mdpTrainValid_d1_reg.reset();

        for (size_t i = 0; i < NumExuWbPorts; ++i) {
            delayedNotFlushedWbValid_reg[i].reset();
            delayedWbValid_reg[i].reset();
            delayedWbBits_reg[i].reset();
            delayedWbNumsValid_reg[i].reset();
            delayedWbNumsBits_reg[i].reset();
        }
        for (auto& r : snptFlushVecNext_reg) r.reset();

        decodeBufValid_reg.reset();
        decodeBufBits_reg.reset();
        for (auto& p : decodePipeRename) p.reset();
        renamePipeDispatch.reset();

        enqRob_needAlloc_reg.reset();
        for (size_t i = 0; i < RenameWidth; ++i) {
            enqRob_reqValid_reg[i].reset();
            enqRob_reqBits_reg[i].reset();
        }

        csrCtrl_d1_reg.reset();
        robFull_d1_reg.reset();
        singleStep_rename_d1_reg.reset();
        singleStep_dispatch_d1_reg.reset();
        frontendCommitValid_reg.reset();
        frontendCommitBits_reg.reset();
        for (size_t i = 0; i < CommitWidth; ++i) {
            callRetValid_reg[i].reset();
            callRetFtqPtr_reg[i].reset();
            callRetRasAction_reg[i].reset();
        }
        decodeHasValid_d1_reg.reset();
        renameHasValid_d1_reg.reset();
        dispEnqHasValid_d1_reg.reset();
        robIsEmpty_d1_reg = Reg<bool>(true);
        backendEmpty_reg = Reg<bool>(true);
        for (auto& r : cpuWfi_delay_reg) r.reset();
        retiredInstr_d1_reg.reset();

        resolve_0_valid = false;
        resolve_0_mispredict = false;
        resolve_0_taken = false;
        resolve_1_valid = false;
        ftq_ahead_valid = false;
        ftq_ahead_flag = 0;
        ftq_ahead_value = 0;

        io_frontend_cfVec_valid.fill(false);
        io_frontend_cfVec_ready.fill(false);
        io_frontend_cfVec_bits.fill(DecodeInUop{});
        io_toIssueBlock_intUops_ready.fill(true);
        io_toIssueBlock_fpUops_ready.fill(true);
        io_toIssueBlock_vfUops_ready.fill(true);
    }
}

void CtrlBlock::evalComb() {
    // 1. Read pcMem & gpaMem registered outputs from previous cycle's raddr_dup / wen_dup
    pc_mem.evalComb();
    gpa_mem.evalReads();
    trace_mod.evalBlockOut();

    // 2. Expose ROB registered outputs (flushOut, rabCommits, vlCommits, enq ready/isEmpty)
    //    First pass uses registered ROB state before s1_s3_redirect is formed.
    rob->io_hartId = io_fromTop_hartId;
    rob->io_trace_blockCommit = trace_mod.out_blockRobCommit;
    rob->io_csr_intrBitSet = io_robio_csr_intrBitSet;
    rob->io_csr_wfiEvent = io_robio_csr_wfiEvent;
    rob->io_csr_criticalErrorState = io_robio_csr_criticalErrorState;
    rob->io_lsq_mmioBusy = io_robio_lsq_mmioBusy;
    rob->io_wfi_safeFromFrontend = io_frontend_wfi_wfiSafe;
    rob->io_wfi_safeFromMem = io_toMem_wfi_wfiSafe;
    rob->io_wfi_enable = csrCtrl_d1_reg.read().wfi_enable;
    rob->io_fromVecExcpMod_busy = io_fromVecExcpMod_busy;
    rob->io_vstartIsZero = (io_toDecode_vstart == 0);
    rob->io_readGPAMemData_gpaddr = gpa_mem.out_exceptionReadData.gpaddr;
    rob->io_readGPAMemData_isForVSnonLeafPTE = gpa_mem.out_exceptionReadData.isForVSnonLeafPTE;

    for (size_t i = 0; i < RenameWidth; ++i) {
        rob->io_enq_needAlloc[i] = enqRob_needAlloc_reg.read()[i];
        rob->io_enq_req[i].valid = enqRob_reqValid_reg[i].read();
        rob->io_enq_req[i].bits = enqRob_reqBits_reg[i].read();
    }

    std::array<WriteBackRobPort, NumExuWbPorts> delNotFlushedWb{};
    std::array<WriteBackRobPort, NumExuWbPorts> delWb{};
    std::array<Valid<uint8_t>, NumExuWbPorts> delWbNums{};
    for (size_t i = 0; i < NumExuWbPorts; ++i) {
        delNotFlushedWb[i] = delayedWbBits_reg[i].read();
        delNotFlushedWb[i].valid = delayedNotFlushedWbValid_reg[i].read();
        delWb[i] = delayedWbBits_reg[i].read();
        delWb[i].valid = delayedWbValid_reg[i].read();
        delWbNums[i].valid = delayedWbNumsValid_reg[i].read();
        delWbNums[i].bits = delayedWbNumsBits_reg[i].read();
    }
    std::array<bool, ROB::NumWbExcpPorts> delWbNeedFlush{};
    for (size_t k = 0; k < ROB::NumWbExcpPorts; ++k) {
        const auto& wb = delNotFlushedWb[kWbExcpIndices[k]];
        delWbNeedFlush[k] = (wb.exceptionVec != 0) || wb.flushPipe || wb.replay ||
                            RtlTriggerAction::isDmode(wb.trigger);
    }
    rob->io_writeback = delNotFlushedWb;
    rob->io_exuWriteback = delWb;
    rob->io_writebackNums = delWbNums;
    rob->io_writebackNeedFlush = delWbNeedFlush;

    // 3. Redirect pipeline: s1_robFlushRedirect, loadReplay, redirectGen, s1_s3 / s2_s4 / s3_s5
    Valid<RtlRedirect> s1_robFlushRedirect{};
    s1_robFlushRedirect.valid = s1_robFlushValid_reg.read();
    s1_robFlushRedirect.bits = s1_robFlushBits_reg.read();

    uint64_t s1_robFlushPc = (guardedPcToUInt(pc_mem.io_rdata[3]) + robFlushPCOffset_reg.read()) & kMask51;

    Valid<RtlRedirect> loadReplay{};
    loadReplay.valid = loadReplayValid_reg.read();
    loadReplay.bits = loadReplayBits_reg.read();
    loadReplay.bits.debugIsCtrl = false;
    loadReplay.bits.debugIsMemVio = true;
    uint64_t loadStartPc = guardedPcToUInt(pc_mem.io_rdata[0]);
    loadReplay.bits.target = (loadStartPc + loadRedirectTargetOffset_reg.read()) & kMask51;
    loadReplay.bits.pc = (loadStartPc + loadRedirectPcOffset_reg.read()) & kMask50;

    redirect_gen->io_hartId = io_fromTop_hartId;
    redirect_gen->io_oldestExuRedirect = io_fromWB_delayedOldestExuRedirect;
    redirect_gen->io_loadReplay = loadReplay;
    redirect_gen->io_robFlush = s1_robFlushRedirect;
    redirect_gen->evalComb();

    Valid<RtlRedirect> s3_redirectGen = redirect_gen->io_stage2Redirect;
    Valid<RtlRedirect> s1_s3_redirect = s1_robFlushRedirect.valid ? s1_robFlushRedirect : s3_redirectGen;

    Valid<RtlRedirect> s2_s4_redirect{};
    s2_s4_redirect.valid = s2_s4_redirectValid_reg.read();
    s2_s4_redirect.bits = s2_s4_redirectBits_reg.read();

    Valid<RtlRedirect> s3_s5_redirect{};
    s3_s5_redirect.valid = s3_s5_redirectValid_reg.read();
    s3_s5_redirect.bits = s3_s5_redirectBits_reg.read();

    // 4. Snapshot check (useSnpt, snptSelect, flushVec, flushVecNext)
    const auto& snptArr = snpt.snapshots();
    const auto& snptValids = snpt.valids();
    SnptPtr snptEnqPtr = snpt.enqPtr();
    SnptPtr snptDeqPtr = snpt.deqPtr();

    std::array<bool, 4> flushVec{};
    std::array<bool, 4> flushVecNext{};
    for (size_t s = 0; s < 4; ++s) {
        flushVecNext[s] = snptFlushVecNext_reg[s].read();
        bool allMasked = true;
        bool prefixFlush = false;
        for (size_t k = 0; k < RenameWidth; ++k) {
            const RobPtr& r = snptArr[s].robIdx[k];
            bool sf = (r >= s1_s3_redirect.bits.robIdx) ||
                      (r.value == s1_s3_redirect.bits.robIdx.value);
            if (sf) prefixFlush = true;
            bool notCFI = !snptArr[s].isCFI[k];
            if (!(prefixFlush || notCFI)) allMasked = false;
        }
        flushVec[s] = s1_s3_redirect.valid && allMasked;
    }

    const RobPtr& redRobIdx = s1_s3_redirect.bits.robIdx;
    bool useSnpt = false;
    for (size_t s = 0; s < 4; ++s) {
        const RobPtr& sr = snptArr[s].robIdx[0];
        bool match = snptValids[s] &&
                     (((redRobIdx > sr) && (redRobIdx.value != sr.value)) ||
                      (!s1_s3_redirect.bits.flushItself() && (redRobIdx == sr)));
        if (match) useSnpt = true;
    }
    uint8_t snptSelect = 0;
    for (size_t step = 1; step <= 4; ++step) {
        uint8_t idx = static_cast<uint8_t>((snptEnqPtr - static_cast<uint32_t>(step)).value & 0x3u);
        const RobPtr& sr = snptArr[idx].robIdx[0];
        bool match = snptValids[idx] &&
                     (((redRobIdx > sr) && (redRobIdx.value != sr.value)) ||
                      (!s1_s3_redirect.bits.flushItself() && (redRobIdx == sr)));
        if (match) {
            snptSelect = idx;
            break;
        }
    }

    // 5. Evaluate ROB with s1_s3_redirect, then finalize snptDeq
    rob->io_redirect = s1_s3_redirect;
    rob->io_snpt.snptEnq = false;
    rob->io_snpt.snptDeq = false;
    rob->io_snpt.useSnpt = useSnpt;
    rob->io_snpt.snptSelect = snptSelect;
    rob->io_snpt.flushVec = flushVecNext;
    rob->evalComb();

    bool snptDeq = false;
    if (snptValids[snptDeqPtr.value] && rob->io_commits.isCommit) {
        const RobPtr& headSnapRob = snptArr[snptDeqPtr.value].robIdx[0];
        for (size_t c = 0; c < CommitWidth; ++c) {
            if (rob->io_commits.commitValid[c] && rob->io_commits.robIdx[c] == headSnapRob) {
                snptDeq = true;
                break;
            }
        }
    }
    if (snptDeq) {
        rob->io_snpt.snptDeq = true;
        rob->evalComb();
    }

    Valid<RtlRedirect> s0_robFlushRedirect = rob->io_flushOut;

    // 6. FusionDecoder T1 combinational outputs + decodePipeRename -> Rename / Dispatch.renameIn
    const CustomCSRCtrl& csrCtrlD1 = csrCtrl_d1_reg.read();
    bool disableFusion = csrCtrlD1.singlestep || !csrCtrlD1.fusion_enable;
    fusion_decoder.io_disableFusion = disableFusion;
    for (size_t i = 0; i < RenameWidth - 1; ++i) {
        fusion_decoder.io_dec[i] = decodePipeRename[i].bits();
    }
    fusion_decoder.evalComb();

    for (size_t i = 0; i < RenameWidth; ++i) {
        bool dpValid = decodePipeRename[i].valid();
        const auto& dpBits = decodePipeRename[i].bits();
        bool clr = fusion_decoder.io_clear[i];

        rename->io_in_valid[i] = dpValid && !clr;
        rename->io_in_bits[i] = dpBits;
        rename->io_validVec[i] = dpValid;
        rename->io_isFusionVec[i] = false;
        rename->io_fusionCross2FtqVec[i] = false;

        dispatch->io_renameIn[i].valid = dpValid && !clr && !dpBits.isMove;
        dispatch->io_renameIn[i].bits = dpBits;
    }

    for (size_t i = 0; i < RenameWidth - 1; ++i) {
        rename->io_fusionInfo[i] = fusion_decoder.io_info[i];
        if (fusion_decoder.io_out[i].valid) {
            fusion_decoder.io_out[i].bits.update(rename->io_in_bits[i]);
            fusion_decoder.io_out[i].bits.update(dispatch->io_renameIn[i].bits);

            bool last0 = decodePipeRename[i].bits().isLastInFtqEntry;
            bool last1 = decodePipeRename[i + 1].bits().isLastInFtqEntry;
            bool cross2Ftq = false; // robCompressEn == false in BackendParams.scala:44
            bool cross1Ftq = last0 || last1;

            rename->io_in_bits[i + 1].isLastInFtqEntry = cross1Ftq;
            rename->io_in_bits[i + 1].canRobCompress = !cross2Ftq;
            rename->io_in_bits[i + 1].isMove = false;
            rename->io_in_bits[i].isLastInFtqEntry = false;
            rename->io_in_bits[i].canRobCompress = !cross2Ftq;
            rename->io_isFusionVec[i] = true;
            rename->io_fusionCross2FtqVec[i] = cross2Ftq;
        }
    }

    // 7. Dispatch evaluation (drives fromRename_ready, toRenameAllFire, enqRob, lsqEnq, lfstReq, toIssueQueues)
    dispatch->io_fromRename_valid = renamePipeDispatch.valids();
    dispatch->io_fromRename_bits = renamePipeDispatch.data();

    bool enqRobBlock = false;
    bool enqRobAnyValid = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (enqRob_reqValid_reg[i].read()) {
            enqRobAnyValid = true;
            if (enqRob_reqBits_reg[i].read().blockBackward && rob->io_enq_canAccept) {
                enqRobBlock = true;
            }
        }
    }
    dispatch->io_enqRob_canAccept = rob->io_enq_canAcceptForDispatch && !enqRobBlock;
    dispatch->io_enqRob_isEmpty = rob->io_enq_isEmpty && !enqRobAnyValid;

    dispatch->io_IQValidNumVec = io_toDispatch_IQValidNumVec;
    for (size_t i = 0; i < 22; ++i) {
        dispatch->io_toIssueQueues_ready[i] = io_toIssueBlock_intUops_ready[i];
    }
    for (size_t i = 0; i < 8; ++i) {
        dispatch->io_toIssueQueues_ready[22 + i] = io_toIssueBlock_fpUops_ready[i];
        dispatch->io_toIssueQueues_ready[30 + i] = io_toIssueBlock_vfUops_ready[i];
    }

    dispatch->io_wakeUpInt = io_toDispatch_wakeUpInt;
    dispatch->io_wakeUpFp = io_toDispatch_wakeUpFp;
    dispatch->io_wbPregsInt = io_toDispatch_wbPregsInt;
    dispatch->io_wbPregsFp = io_toDispatch_wbPregsFp;
    dispatch->io_wbPregsVec = io_toDispatch_wbPregsVec;
    dispatch->io_wbPregsV0 = io_toDispatch_wbPregsV0;
    dispatch->io_wbPregsVl = io_toDispatch_wbPregsVl;
    dispatch->io_og0Cancel = io_toDispatch_og0Cancel;
    dispatch->io_ldCancel = io_toDispatch_ldCancel;
    dispatch->io_vlWriteBackInfo = io_toDispatch_vlWriteBackInfo;

    dispatch->io_fromLsqEnqCtrl_lsqHeadPtr.lqIdx = lsq_enq_ctrl->lqHeadPtr_reg.read();
    dispatch->io_fromLsqEnqCtrl_lsqHeadPtr.sqIdx = lsq_enq_ctrl->sqHeadPtr_reg.read();
    dispatch->io_toLsqEnqCtrl_canAccept = lsq_enq_ctrl->fromDispatch_canAccept_reg.read();
    dispatch->io_toLsqEnqCtrl_recoverStall = lsq_enq_ctrl->fromDispatch_recoverStall_reg.read();

    dispatch->io_redirect = s1_s3_redirect;
    dispatch->io_singleStep = singleStep_dispatch_d1_reg.read();

    dispatch->evalComb();

    // 8. MemCtrl evaluation (SSIT read + LFST combinational response back to Dispatch)
    mem_ctrl.io_redirect = s1_s3_redirect;
    mem_ctrl.io_csrCtrl = io_csrCtrl;
    mem_ctrl.io_stIn = io_fromMem_stIn;

    uint64_t mdpLdBase = unGuardPcToUInt(pc_mem.io_rdata[1]);
    uint64_t mdpStBase = unGuardPcToUInt(pc_mem.io_rdata[2]);
    uint64_t mdpLdPc = (mdpLdBase + static_cast<uint64_t>(mdpLoadOffset_reg.read())) & kMask50;
    uint64_t mdpStPc = (mdpStBase + static_cast<uint64_t>(mdpStoreOffset_reg.read())) & kMask50;
    mem_ctrl.io_memPredUpdate.valid = mdpTrainValid_d1_reg.read();
    mem_ctrl.io_memPredUpdate.ldpc = SSIT::xorFoldPc(mdpLdPc);
    mem_ctrl.io_memPredUpdate.stpc = SSIT::xorFoldPc(mdpStPc);
    mem_ctrl.io_lfstReq = dispatch->io_lfst_req;
    mem_ctrl.evalComb();

    dispatch->io_lfst_resp = mem_ctrl.io_lfstResp;
    dispatch->applyLfstResp();

    // 9. Rename <-> LsqEnqCtrl combinational precalc + PipeGroupConnect
    bool pipeGroupCanAcc = renamePipeDispatch.canAccept(dispatch->io_toRenameAllFire);
    for (size_t i = 0; i < RenameWidth; ++i) {
        rename->io_out_ready[i] = pipeGroupCanAcc;
    }
    rename->io_redirect = s1_s3_redirect;
    rename->io_rabCommits = rob->io_rabCommits;
    rename->io_vlCommits = rob->io_vlCommits;
    rename->io_singleStep = singleStep_rename_d1_reg.read();
    rename->io_waittable.fill(false);
    rename->io_ssit = mem_ctrl.io_ssit2Rename;

    rename->io_snpt.snptEnq = false;
    rename->io_snpt.snptDeq = snptDeq;
    rename->io_snpt.useSnpt = useSnpt;
    rename->io_snpt.snptSelect = snptSelect;
    rename->io_snpt.flushVec = flushVecNext;

    rename->io_ratSnpt.snptEnq = false;
    rename->io_ratSnpt.snptDeq = snptDeq;
    rename->io_ratSnpt.useSnpt = useSnpt;
    rename->io_ratSnpt.snptSelect = snptSelect;
    rename->io_ratSnpt.flushVec = flushVec;

    bool snptFull = snptValids[0] && snptValids[1] && snptValids[2] && snptValids[3];
    rename->io_snptIsFull = snptFull;
    rename->io_snptLastEnq.valid = !SnptPtr::isEmpty(snptEnqPtr, snptDeqPtr);
    rename->io_snptLastEnq.bits = snptArr[(snptEnqPtr - 1u).value & 0x3u].robIdx[0];

    rename->io_toLsqEnqCtrl_canAccept = (lsq_enq_ctrl->state_reg.read() == LsqEnqCtrl::S_IDLE);
    rename->evalPreLsq();

    lsq_enq_ctrl->io_redirect = s1_s3_redirect;
    lsq_enq_ctrl->io_fromRename_req = rename->io_toLsqEnqCtrl_req;
    lsq_enq_ctrl->io_fromDispatch_needAlloc = dispatch->io_toLsqEnqCtrl_needAlloc;
    lsq_enq_ctrl->io_fromDispatch_req = dispatch->io_toLsqEnqCtrl_req;
    lsq_enq_ctrl->io_fromDispatch_iqAccept = dispatch->io_toLsqEnqCtrl_iqAccept;
    lsq_enq_ctrl->io_lqDeq = io_fromMemToLsqEnqCtrl_lqDeq;
    lsq_enq_ctrl->io_sqDeq = io_fromMemToLsqEnqCtrl_sqDeq;
    lsq_enq_ctrl->io_lqRedirectPtr = io_fromMemToLsqEnqCtrl_lqRedirectPtr;
    lsq_enq_ctrl->io_sqRedirectPtr = io_fromMemToLsqEnqCtrl_sqRedirectPtr;
    lsq_enq_ctrl->io_lqRecoverStall = io_fromMemToLsqEnqCtrl_lqRecoverStall;
    lsq_enq_ctrl->io_sqRecoverStall = io_fromMemToLsqEnqCtrl_sqRecoverStall;
    lsq_enq_ctrl->evalComb();

    rename->io_toLsqEnqCtrl_canAccept = lsq_enq_ctrl->io_fromRename_canAccept;
    rename->io_toLsqEnqCtrl_respStartPtr = lsq_enq_ctrl->io_fromRename_respStartPtr;
    rename->io_toLsqEnqCtrl_respEndPtr = lsq_enq_ctrl->io_fromRename_respEndPtr;
    rename->evalPostLsq();

    bool genSnapshot = false;
    bool anyRenameValidSnapshot = false;
    CFIRobIdxSnapshot snptEnqData{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        snptEnqData.robIdx[i] = rename->io_out_bits[i].robIdx;
        snptEnqData.isCFI[i] = rename->io_out_bits[i].snapshot;
        if (rename->io_out_valid[i] && rename->io_out_bits[i].snapshot) {
            anyRenameValidSnapshot = true;
            if (rename->io_out_ready[i]) genSnapshot = true;
        }
    }
    snpt.evalComb(genSnapshot, snptEnqData, snptDeq, s1_s3_redirect.valid, flushVecNext);

    std::array<RenameOutUop, RenameWidth> renameOutBits = rename->io_out_bits;
    for (size_t i = 1; i < RenameWidth; ++i) {
        renameOutBits[i].snapshot = false;
    }
    renameOutBits[0].snapshot = SnptPtr::isFull(snptEnqPtr, snptDeqPtr) ? false : anyRenameValidSnapshot;

    renamePipeDispatch.evalUpdates(rename->io_out_valid, renameOutBits,
                                   dispatch->io_fromRename_ready,
                                   dispatch->io_toRenameAllFire,
                                   s1_s3_redirect.valid);

    // 10. DecodeBuffer + DecodeStage + RAT read ports + FusionDecoder T0 latch
    bool pendingRed = s2_s4_pendingRedirectValid_reg.read();
    bool decodeRedirectValid = s1_s3_redirect.valid || pendingRed;
    Valid<RtlRedirect> decodeRedirect{};
    decodeRedirect.valid = decodeRedirectValid;
    decodeRedirect.bits = s1_s3_redirect.valid ? s1_s3_redirect.bits : s2_s4_redirect.bits;

    const auto& curBufValid = decodeBufValid_reg.read();
    const auto& curBufBits = decodeBufBits_reg.read();

    decode->io_redirect = decodeRedirect;
    decode->io_csrCtrl = csrCtrlD1;
    decode->io_fromCSR = io_fromCSR_toDecode;
    decode->io_fromRob_isResumeVType = rob->io_toDecode.isResumeVType;
    decode->io_vstart = io_toDecode_vstart;

    for (size_t i = 0; i < DecodeWidth; ++i) {
        decode->io_in_valid[i] = curBufValid[0] ? curBufValid[i] : io_frontend_cfVec_valid[i];
        decode->io_in_bits[i] = curBufValid[i] ? curBufBits[i] : io_frontend_cfVec_bits[i];
        decode->io_out_ready[i] = rename->io_in_ready[i];

        io_frontend_cfVec_ready[i] = io_frontend_cfVec_valid[0] && !curBufValid[0] &&
                                     io_frontend_cfVec_valid[i] && !decodeRedirectValid;
    }
    decode->io_fusion.fill(false); // CtrlBlock.scala:575: decode.io.fusion := 0.U

    // CtrlBlock.scala:567: io.frontend.toIBuf.decodeCanAccept := !decodeBufValid(0) || !decodeFromFrontend(0).valid
    io_frontend_toIBuf_decodeCanAccept = !curBufValid[0] || !io_frontend_cfVec_valid[0];
    decode->io_backendCanAccept = io_frontend_toIBuf_decodeCanAccept;
    decode->evalComb();

    std::array<bool, DecodeWidth> decodeBufNotAccept{};
    std::array<bool, DecodeWidth> decodeFromFrontendNotAccept{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        decodeBufNotAccept[i] = curBufValid[i] && !decode->io_in_ready[i];
        decodeFromFrontendNotAccept[i] = curBufValid[0] ||
                                         (io_frontend_cfVec_valid[i] && !decode->io_in_ready[i]);
    }

    size_t decodeBufAcceptNum = DecodeWidth;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (decodeBufNotAccept[i]) {
            decodeBufAcceptNum = i;
            break;
        }
    }
    size_t decodeFromFrontendAcceptNum = DecodeWidth;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (decodeFromFrontendNotAccept[i]) {
            decodeFromFrontendAcceptNum = i;
            break;
        }
    }

    auto nextBufValid = curBufValid;
    auto nextBufBits = curBufBits;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        bool suffixBufNotAcc = false;
        bool suffixFeNotAcc = false;
        for (size_t j = i; j < DecodeWidth; ++j) {
            if (decodeBufNotAccept[j]) suffixBufNotAcc = true;
            if (decodeFromFrontendNotAccept[j]) suffixFeNotAcc = true;
        }

        if (decodeRedirectValid ||
            (curBufValid[0] && curBufValid[i] && decode->io_in_ready[i] && !suffixBufNotAcc)) {
            nextBufValid[i] = false;
        } else if (curBufValid[i] && suffixBufNotAcc) {
            nextBufValid[i] = (i + decodeBufAcceptNum < DecodeWidth)
                                  ? curBufValid[i + decodeBufAcceptNum]
                                  : false;
        } else if (!curBufValid[0] && suffixFeNotAcc) {
            nextBufValid[i] = (i + decodeFromFrontendAcceptNum < DecodeWidth)
                                  ? io_frontend_cfVec_valid[i + decodeFromFrontendAcceptNum]
                                  : false;
        }

        if (curBufValid[i] && suffixBufNotAcc) {
            nextBufBits[i] = curBufBits[(i + decodeBufAcceptNum) & 0x7u];
        } else if (!curBufValid[0] && suffixFeNotAcc) {
            nextBufBits[i] = io_frontend_cfVec_bits[(i + decodeFromFrontendAcceptNum) & 0x7u];
        }
    }
    decodeBufValid_reg.write(nextBufValid);
    decodeBufBits_reg.write(nextBufBits);

    // Feed Decode's RAT read addresses/hold into Rename's RATs for next cycle
    for (size_t u = 0; u < RenameWidth; ++u) {
        rename->io_intReadPorts[u] = decode->io_intRat[u];
        rename->io_fpReadPorts[u] = decode->io_fpRat[u];
        rename->io_vecReadPorts[u] = decode->io_vecRat[u];
        rename->io_v0ReadPorts[u] = decode->io_v0Rat[u];
        rename->io_vlReadPorts[u] = decode->io_vlRat[u];
        for (size_t s = 0; s < 2; ++s) rename->intRat.io_readPorts[u * 2 + s] = decode->io_intRat[u][s];
        for (size_t s = 0; s < 3; ++s) {
            rename->fpRat.io_readPorts[u * 3 + s] = decode->io_fpRat[u][s];
            rename->vecRat.io_readPorts[u * 3 + s] = decode->io_vecRat[u][s];
        }
        rename->v0Rat.io_readPorts[u] = decode->io_v0Rat[u];
        rename->vlRat.io_readPorts[u] = decode->io_vlRat[u];
    }
    rename->intRat.evalComb();
    rename->fpRat.evalComb();
    rename->vecRat.evalComb();
    rename->v0Rat.evalComb();
    rename->vlRat.evalComb();

    // Update FusionDecoder T0 -> T1 registers & decodePipeRename
    for (size_t i = 0; i < DecodeWidth; ++i) {
        bool hasExcp = (decode->io_out_bits[i].exceptionVec != 0) ||
                       !RtlTriggerAction::isNone(decode->io_out_bits[i].trigger);
        fusion_decoder.io_in[i].valid = decode->io_out_valid[i] && !hasExcp;
        fusion_decoder.io_in[i].bits = decode->io_out_bits[i].instr;
        if (i > 0) {
            fusion_decoder.io_inReady[i - 1] = decode->io_out_ready[i];
        }
        decodePipeRename[i].evalUpdates(decode->io_out_valid[i], decode->io_out_bits[i],
                                        rename->io_in_ready[i], rename->io_in_ready[i],
                                        decodeRedirectValid);

        mem_ctrl.io_mdpFoldPcVecVld[i] = decode->io_out_valid[i] && decode->io_out_ready[i];
        mem_ctrl.io_mdpFlodPcVec[i] = decode->io_out_bits[i].foldpc;
    }
    fusion_decoder.evalComb();
    mem_ctrl.ssit.io_ren = mem_ctrl.io_mdpFoldPcVecVld;
    mem_ctrl.ssit.io_raddr = mem_ctrl.io_mdpFlodPcVec;
    mem_ctrl.ssit.evalComb();

    // 11. Trace evaluation & pcMem / gpaMem next-cycle read/write port setup
    trace_mod.in_enable = io_traceCoreInterface_fromEncoder_enable;
    trace_mod.in_stall = io_traceCoreInterface_fromEncoder_stall;
    for (size_t i = 0; i < CommitWidth; ++i) {
        trace_mod.in_fromRob[i].valid = rob->io_traceCommitValid[i];
        trace_mod.in_fromRob[i].ftqIdx = rob->io_traceCommitFtqIdx[i];
        trace_mod.in_fromRob[i].ftqOffset = rob->io_traceCommitFtqOffset[i];
        trace_mod.in_fromRob[i].itype = rob->io_traceCommitBlocks[i].itype;
        trace_mod.in_fromRob[i].iretire = rob->io_traceCommitBlocks[i].iretire;
        trace_mod.in_fromRob[i].ilastsize = rob->io_traceCommitBlocks[i].ilastsize;
    }
    trace_mod.evalComb();

    // pcMem read ports (0..15)
    pc_mem.io_ren[0] = io_fromMem_violation.valid;
    pc_mem.io_raddr[0] = static_cast<uint16_t>(io_fromMem_violation.bits.ftqIdx.value & 0x3Fu);

    pc_mem.io_ren[1] = io_fromMem_mdpTrain.valid;
    pc_mem.io_raddr[1] = static_cast<uint16_t>(io_fromMem_mdpTrain.ftqIdx.value & 0x3Fu);

    pc_mem.io_ren[2] = io_fromMem_mdpTrain.valid;
    pc_mem.io_raddr[2] = static_cast<uint16_t>(io_fromMem_mdpTrain.stFtqIdx.value & 0x3Fu);

    pc_mem.io_ren[3] = s0_robFlushRedirect.valid;
    pc_mem.io_raddr[3] = static_cast<uint16_t>(s0_robFlushRedirect.bits.ftqIdx.value & 0x3Fu);

    for (size_t i = 0; i < 3; ++i) {
        pc_mem.io_ren[4 + i] = io_toDataPath_fromDataPathValid[i];
        pc_mem.io_raddr[4 + i] = static_cast<uint16_t>(io_toDataPath_fromDataPathFtqPtr[i].value & 0x3Fu);
        io_toDataPath_toDataPathPC[i] = unGuardPcToUInt(pc_mem.io_rdata[4 + i]);

        pc_mem.io_ren[7 + i] = io_toDataPath_fromDataPathValid[i];
        pc_mem.io_raddr[7 + i] = static_cast<uint16_t>((io_toDataPath_fromDataPathFtqPtr[i].value + 1u) & 0x3Fu);
        io_toDataPath_toDataPathTargetPC[i] = unGuardPcToUInt(pc_mem.io_rdata[7 + i]);

        pc_mem.io_ren[10 + i] = io_toDataPath_fromDataPathValid[3 + i];
        pc_mem.io_raddr[10 + i] = static_cast<uint16_t>(io_toDataPath_fromDataPathFtqPtr[3 + i].value & 0x3Fu);
        io_toDataPath_toDataPathPC[3 + i] = unGuardPcToUInt(pc_mem.io_rdata[10 + i]);

        pc_mem.io_ren[13 + i] = trace_mod.out_toPcMem[i].valid;
        pc_mem.io_raddr[13 + i] = static_cast<uint16_t>(trace_mod.out_toPcMem[i].ftqIdx.value & 0x3Fu);
        io_traceCoreInterface_toEncoder_groups_iaddr[i] = unGuardPcToUInt(pc_mem.io_rdata[13 + i]);
    }

    pc_mem.io_wen[0] = pcMem_wen_d1_reg.read();
    pc_mem.io_waddr[0] = static_cast<uint16_t>(pcMem_waddr_d1_reg.read() & 0x3Fu);
    pc_mem.io_wdata[0] = pcMem_wdata_d1_reg.read() & kMask50;
    pc_mem.evalComb();

    pcMem_wen_d1_reg.write(io_frontend_fromFtq_wen);
    pcMem_waddr_d1_reg.update(static_cast<uint8_t>(io_frontend_fromFtq_ftqIdx & 0x3Fu), io_frontend_fromFtq_wen);
    pcMem_wdata_d1_reg.update(io_frontend_fromFtq_startPc_addr & kMask50, io_frontend_fromFtq_wen);

    gpa_mem.evalUpdates(io_frontend_fromIfu_gpAddrMem_wen,
                        io_frontend_fromIfu_gpAddrMem_waddr,
                        io_frontend_fromIfu_gpAddrMem_wdata,
                        rob->io_readGPAMemAddr.valid,
                        static_cast<uint8_t>(rob->io_readGPAMemAddr.ftqPtr.value),
                        rob->io_readGPAMemAddr.ftqOffset);

    // 12. Publish all top-level outputs
    for (size_t i = 0; i < 22; ++i) {
        io_toIssueBlock_intUops_valid[i] = dispatch->io_toIssueQueues_valid[i];
        io_toIssueBlock_intUops_bits[i] = dispatch->io_toIssueQueues_bits[i];
    }
    for (size_t i = 0; i < 8; ++i) {
        io_toIssueBlock_fpUops_valid[i] = dispatch->io_toIssueQueues_valid[22 + i];
        io_toIssueBlock_fpUops_bits[i] = dispatch->io_toIssueQueues_bits[22 + i];
        io_toIssueBlock_vfUops_valid[i] = dispatch->io_toIssueQueues_valid[30 + i];
        io_toIssueBlock_vfUops_bits[i] = dispatch->io_toIssueQueues_bits[30 + i];
    }

    io_toIssueBlock_flush = s1_s3_redirect;
    io_toDataPath_flush = s2_s4_redirect;
    io_toExuBlock_flush = s2_s4_redirect;
    io_redirect = s1_s3_redirect;

    io_toMem_lsqEnqIO_needAlloc = lsq_enq_ctrl->io_enqLsq_needAlloc;
    io_toMem_lsqEnqIO_iqAccept = lsq_enq_ctrl->io_enqLsq_iqAccept;
    io_toMem_lsqEnqIO_req = lsq_enq_ctrl->io_enqLsq_req;
    io_toMem_lsqEnqIO_canAccept = lsq_enq_ctrl->io_fromDispatch_canAccept;

    // Frontend toFtq redirect / ftqIdxAhead / commit / callRetCommit / resolve
    bool s4_flushFromRobValidAhead = robFlushAhead_delay_reg[2].read();
    bool s5_flushFromRobValid = s5_flushFromRobValid_reg.read();

    io_frontend_toFtq_redirect.valid = s5_flushFromRobValid || s3_redirectGen.valid;
    io_frontend_toFtq_redirect.bits = s5_flushFromRobValid ? frontendFlushBits_reg.read()
                                                          : s3_redirectGen.bits;
    if (s5_flushFromRobValid) {
        io_frontend_toFtq_redirect.bits.target = s5_robFlushTarget_reg.read() & kMask51;
        io_frontend_toFtq_redirect.bits.backendIAF = s5_robFlushIAF_reg.read();
        io_frontend_toFtq_redirect.bits.backendIPF = s5_robFlushIPF_reg.read();
        io_frontend_toFtq_redirect.bits.backendIGPF = s5_robFlushIGPF_reg.read();
    }

    io_frontend_toFtq_ftqIdxAhead.valid = io_fromWB_delayedOldestExuRedirect.valid &&
                                          !s1_robFlushRedirect.valid && !s4_flushFromRobValidAhead;
    io_frontend_toFtq_ftqIdxAhead.bits = io_fromWB_delayedOldestExuRedirect.bits.ftqIdx;

    io_frontend_toFtq_resolve = io_fromBJUResolve;
    io_frontend_toFtq_commit.valid = frontendCommitValid_reg.read();
    io_frontend_toFtq_commit.bits = frontendCommitBits_reg.read();
    for (size_t i = 0; i < CommitWidth; ++i) {
        io_frontend_toFtq_callRetCommit[i].valid = callRetValid_reg[i].read();
        io_frontend_toFtq_callRetCommit[i].ftqPtr = callRetFtqPtr_reg[i].read();
        io_frontend_toFtq_callRetCommit[i].rasAction = callRetRasAction_reg[i].read();
    }

    io_frontend_toIBuf_resumingVType = rob->io_toDecode.isResumeVType;
    io_frontend_toIBuf_walkToArchVType = rob->io_toDecode.walkToArchVType;
    io_frontend_toIBuf_walkVType = rob->io_toDecode.walkVType;
    io_frontend_toIBuf_vsetvlVType = io_toDecode_vsetvlVType;
    io_frontend_toIBuf_commitVType = rob->io_toDecode.commitVType;
    io_frontend_toIBuf_commitHasVsetvl = rob->io_toDecode.commitHasVsetvl;
    io_frontend_backendEmpty = backendEmpty_reg.read();
    io_frontend_wfi_wfiReq = rob->io_wfi_wfiReq;
    io_toMem_wfi_wfiReq = rob->io_wfi_wfiReq;
    io_toTop_cpuWfi = cpuWfi_delay_reg[4].read();

    // ROB / CSR / Trace outputs
    io_robio_csr_fflags = rob->io_csr.fflags;
    io_robio_csr_vxsat = rob->io_csr.vxsat;
    io_robio_csr_vstart = rob->io_csr.vstart;
    io_robio_csr_dirty_fs = rob->io_csr.dirty_fs;
    io_robio_csr_dirty_vs = rob->io_csr.dirty_vs;
    io_robio_csr_perfinfo_retiredInstr = retiredInstr_d1_reg.read();

    io_robio_exception = rob->io_exception;
    io_robio_exception.pc = s1_robFlushPc;
    io_robio_lsq = rob->io_lsq;
    io_robio_robDeqPtr = rob->io_robDeqPtr;
    io_robio_commitVType_vtype = rob->io_toDecode.commitVType;
    io_robio_commitVType_hasVsetvl = rob->io_toDecode.commitHasVsetvl;
    io_perfInfo_ctrlInfo_robFull = robFull_d1_reg.read();

    io_toCSR_trapInstInfo = decode->io_toCSR_trapInstInfo;
    io_toVecExcpMod_logicPhyRegMap = rob->rab.out_logicPhyRegMap;
    io_toVecExcpMod_ratOldPdest_v0 = rename->io_ratOldPdest_v0;
    io_toVecExcpMod_ratOldPdest_vec = rename->io_ratOldPdest_vec;

    io_traceCoreInterface_toEncoder_trap_cause = io_fromCSR_traceCSR_cause;
    io_traceCoreInterface_toEncoder_trap_tval = io_fromCSR_traceCSR_tval;
    io_traceCoreInterface_toEncoder_mstatus = io_fromCSR_traceCSR_mstatus;
    io_traceCoreInterface_toEncoder_priv =
        RtlItype::isTrapOrXret(trace_mod.out_toEncoder[0].itype)
            ? io_fromCSR_traceCSR_lastPriv
            : io_fromCSR_traceCSR_currentPriv;
    io_traceCoreInterface_toEncoder_groups = trace_mod.out_toEncoder;

    // Legacy compatibility mirror fields
    resolve_0_valid = io_frontend_toFtq_resolve[0].valid;
    resolve_0_mispredict = io_frontend_toFtq_resolve[0].mispredict;
    resolve_0_taken = io_frontend_toFtq_resolve[0].taken;
    resolve_1_valid = io_frontend_toFtq_resolve[1].valid;
    ftq_ahead_valid = io_frontend_toFtq_ftqIdxAhead.valid;
    ftq_ahead_flag = io_frontend_toFtq_ftqIdxAhead.bits.flag ? 1 : 0;
    ftq_ahead_value = static_cast<uint8_t>(io_frontend_toFtq_ftqIdxAhead.bits.value);

    // 13. Update CtrlBlock sequential next-state registers
    s1_robFlushValid_reg.write(s0_robFlushRedirect.valid);
    s1_robFlushBits_reg.update(s0_robFlushRedirect.bits, s0_robFlushRedirect.valid);
    if (s0_robFlushRedirect.valid) {
        robFlushPCOffset_reg.write(signExtOffset51(s0_robFlushRedirect.bits.getPcOffset()));
    } else {
        robFlushPCOffset_reg.write(robFlushPCOffset_reg.read());
    }

    uint64_t nextRobFlushPc = s1_robFlushRedirect.bits.flushItself()
                                  ? s1_robFlushPc
                                  : ((s1_robFlushPc + (s1_robFlushRedirect.bits.isRVC ? 2ULL : 4ULL)) & kMask51);
    s2_robFlushPc_reg.update(nextRobFlushPc, s1_robFlushRedirect.valid);

    s2_s4_redirectValid_reg.write(s1_s3_redirect.valid);
    s2_s4_redirectBits_reg.update(s1_s3_redirect.bits, s1_s3_redirect.valid);
    s3_s5_redirectValid_reg.write(s2_s4_redirect.valid);
    s3_s5_redirectBits_reg.update(s2_s4_redirect.bits, s2_s4_redirect.valid);

    bool nextPending = pendingRed;
    if (s1_s3_redirect.valid) {
        nextPending = true;
    } else if (toFtq_redirectValid_d1_reg.read()) {
        nextPending = false;
    }
    s2_s4_pendingRedirectValid_reg.write(nextPending);
    toFtq_redirectValid_d1_reg.write(io_frontend_toFtq_redirect.valid);

    robFlushAhead_delay_reg[0].write(s1_robFlushRedirect.valid);
    robFlushAhead_delay_reg[1].write(robFlushAhead_delay_reg[0].read());
    robFlushAhead_delay_reg[2].write(robFlushAhead_delay_reg[1].read());
    s5_flushFromRobValid_reg.write(s4_flushFromRobValidAhead);
    frontendFlushBits_reg.update(s1_robFlushRedirect.bits, s1_robFlushRedirect.valid);

    csrIsTrap_delay_reg[0].write(rob->io_exception.valid);
    csrIsTrap_delay_reg[1].write(csrIsTrap_delay_reg[0].read());
    csrIsTrap_delay_reg[2].write(csrIsTrap_delay_reg[1].read());
    bool s4_csrIsTrap = csrIsTrap_delay_reg[2].read();
    uint64_t flushTarget = s4_csrIsTrap ? io_robio_csr_trapTarget_pc : s2_robFlushPc_reg.read();
    s5_robFlushTarget_reg.update(flushTarget, s4_flushFromRobValidAhead);
    s5_robFlushIAF_reg.update(s4_csrIsTrap && io_robio_csr_trapTarget_raiseIAF, s4_flushFromRobValidAhead);
    s5_robFlushIPF_reg.update(s4_csrIsTrap && io_robio_csr_trapTarget_raiseIPF, s4_flushFromRobValidAhead);
    s5_robFlushIGPF_reg.update(s4_csrIsTrap && io_robio_csr_trapTarget_raiseIGPF, s4_flushFromRobValidAhead);

    // Load violation & MDP train registers
    loadReplayValid_reg.write(io_fromMem_violation.valid);
    loadReplayBits_reg.update(io_fromMem_violation.bits, io_fromMem_violation.valid);
    if (io_fromMem_violation.valid) {
        uint64_t thisOff = signExtOffset51(io_fromMem_violation.bits.getPcOffset());
        uint64_t nextOff = io_fromMem_violation.bits.getNextPcOffset() & kMask51;
        loadRedirectTargetOffset_reg.write(io_fromMem_violation.bits.flushItself() ? thisOff : nextOff);
        loadRedirectPcOffset_reg.write(static_cast<uint64_t>(io_fromMem_violation.bits.getPcOffset()) & kMask50);
    } else {
        loadRedirectTargetOffset_reg.write(loadRedirectTargetOffset_reg.read());
        loadRedirectPcOffset_reg.write(loadRedirectPcOffset_reg.read());
    }
    mdpLoadOffset_reg.update(io_fromMem_mdpTrain.getPcOffset(), io_fromMem_mdpTrain.valid);
    mdpStoreOffset_reg.update(io_fromMem_mdpTrain.getStPcOffset(), io_fromMem_mdpTrain.valid);
    mdpTrainValid_d1_reg.write(io_fromMem_mdpTrain.valid);

    // Delayed writeback registers (24 channels)
    Valid<RtlRedirect> oldestWbRed =
        findOldestRedirect(findOldestRedirect(s2_s4_redirect, s3_s5_redirect), s1_s3_redirect);

    for (size_t i = 0; i < NumExuWbPorts; ++i) {
        const auto& wb = io_fromWB_wbData[i];
        bool killed2 = needFlushAny(wb.robIdx, s1_s3_redirect, s2_s4_redirect);
        delayedNotFlushedWbValid_reg[i].write(wb.valid && !killed2);
        delayedWbValid_reg[i].write(wb.valid);
        delayedWbBits_reg[i].update(wb, wb.valid);

        bool killed3 = oldestWbRed.valid && oldestWbRed.bits.needFlush(wb.robIdx);
        delayedWbNumsValid_reg[i].write(wb.valid && !killed3);

        uint8_t sameCnt = 0;
        if (wb.valid && !killed3) {
            auto countIdx = [&](size_t j) {
                const auto& other = io_fromWB_wbData[j];
                bool otherKilled = oldestWbRed.valid && oldestWbRed.bits.needFlush(other.robIdx);
                if (other.valid && !otherKilled && other.robIdx == wb.robIdx) {
                    ++sameCnt;
                }
            };
            if (i >= 20) {
                // VecScheduler: i2v(4) + f2v(16) + vfSche(20..23)
                countIdx(4);
                countIdx(16);
                for (size_t j = 20; j < 24; ++j) countIdx(j);
            } else if (i == 4 || i == 16) {
                // isi2v / isf2v: intSche(0..15) + fpSche(16..19) + vfSche(20..23)
                for (size_t j = 0; j < 24; ++j) countIdx(j);
            } else {
                // intSche / fpSche: intSche(0..15) + fpSche(16..19)
                for (size_t j = 0; j < 20; ++j) countIdx(j);
            }
        }
        delayedWbNumsBits_reg[i].update(sameCnt, wb.valid);
    }

    for (size_t s = 0; s < 4; ++s) {
        snptFlushVecNext_reg[s].write(flushVec[s] && snptValids[s]);
    }

    // enqRob 1-cycle register stage
    enqRob_needAlloc_reg.write(dispatch->io_enqRob_needAlloc);
    for (size_t i = 0; i < RenameWidth; ++i) {
        bool v = dispatch->io_enqRob_req[i].valid;
        enqRob_reqValid_reg[i].write(v && !s1_s3_redirect.valid);
        enqRob_reqBits_reg[i].update(dispatch->io_enqRob_req[i].bits, v);
    }

    // Misc delayed registers
    csrCtrl_d1_reg.write(io_csrCtrl);
    robFull_d1_reg.write(rob->io_robFull);
    singleStep_rename_d1_reg.write(io_csrCtrl.singlestep);
    singleStep_dispatch_d1_reg.write(io_csrCtrl.singlestep);

    bool anyCommitValid = false;
    FtqPtr lastCommitFtq{};
    for (size_t i = 0; i < CommitWidth; ++i) {
        if (rob->io_commits.commitValid[i]) {
            anyCommitValid = true;
            lastCommitFtq = rob->io_commits.info[i].ftqIdx;
        }
    }
    bool frontendCommit = anyCommitValid && rob->io_commits.isCommit && !s0_robFlushRedirect.valid;
    frontendCommitValid_reg.write(frontendCommit);
    frontendCommitBits_reg.update(lastCommitFtq, frontendCommit);

    for (size_t i = 0; i < CommitWidth; ++i) {
        bool vld = rob->io_commits.isCommit && rob->io_commits.commitValid[i];
        callRetValid_reg[i].write(vld);
        callRetFtqPtr_reg[i].update(rob->io_traceCommitFtqIdx[i], vld);
        callRetRasAction_reg[i].update(RtlItype::rasAction(rob->io_traceCommitBlocks[i].itype), vld);
    }

    bool decAnyV = false, renAnyV = false, dispAnyV = false;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (decode->io_in_valid[i]) decAnyV = true;
        if (rename->io_in_valid[i]) renAnyV = true;
        if (dispatch->io_enqRob_req[i].valid) dispAnyV = true;
    }
    bool isEmptyDelay = !(decodeHasValid_d1_reg.read() ||
                          renameHasValid_d1_reg.read() ||
                          dispEnqHasValid_d1_reg.read()) &&
                        robIsEmpty_d1_reg.read();
    decodeHasValid_d1_reg.write(decAnyV);
    renameHasValid_d1_reg.write(renAnyV);
    dispEnqHasValid_d1_reg.write(dispAnyV);
    robIsEmpty_d1_reg.write(rob->io_enq_isEmpty);
    backendEmpty_reg.write(isEmptyDelay);

    cpuWfi_delay_reg[0].write(rob->io_cpu_wfi);
    for (size_t i = 1; i < 5; ++i) {
        cpuWfi_delay_reg[i].write(cpuWfi_delay_reg[i - 1].read());
    }
    retiredInstr_d1_reg.write(rob->io_csr.retiredInstr);
}

void CtrlBlock::posedge() {
    decode->posedge();
    rename->posedge();
    dispatch->posedge();
    rob->posedge();
    lsq_enq_ctrl->posedge();
    redirect_gen->posedge();

    if (!in_reset) {
        fusion_decoder.posedge();
        mem_ctrl.posedge();
        pc_mem.posedge();
        snpt.posedge();

        pcMem_wen_d1_reg.posedge();
        pcMem_waddr_d1_reg.posedge();
        pcMem_wdata_d1_reg.posedge();

        s1_robFlushValid_reg.posedge();
        s1_robFlushBits_reg.posedge();
        robFlushPCOffset_reg.posedge();
        s2_robFlushPc_reg.posedge();

        s2_s4_redirectValid_reg.posedge();
        s2_s4_redirectBits_reg.posedge();
        s3_s5_redirectValid_reg.posedge();
        s3_s5_redirectBits_reg.posedge();
        s2_s4_pendingRedirectValid_reg.posedge();
        toFtq_redirectValid_d1_reg.posedge();

        for (auto& r : robFlushAhead_delay_reg) r.posedge();
        s5_flushFromRobValid_reg.posedge();
        frontendFlushBits_reg.posedge();
        for (auto& r : csrIsTrap_delay_reg) r.posedge();
        s5_robFlushTarget_reg.posedge();
        s5_robFlushIAF_reg.posedge();
        s5_robFlushIPF_reg.posedge();
        s5_robFlushIGPF_reg.posedge();

        loadReplayValid_reg.posedge();
        loadReplayBits_reg.posedge();
        loadRedirectTargetOffset_reg.posedge();
        loadRedirectPcOffset_reg.posedge();
        mdpLoadOffset_reg.posedge();
        mdpStoreOffset_reg.posedge();
        mdpTrainValid_d1_reg.posedge();

        for (size_t i = 0; i < NumExuWbPorts; ++i) {
            delayedNotFlushedWbValid_reg[i].posedge();
            delayedWbValid_reg[i].posedge();
            delayedWbBits_reg[i].posedge();
            delayedWbNumsValid_reg[i].posedge();
            delayedWbNumsBits_reg[i].posedge();
        }
        for (auto& r : snptFlushVecNext_reg) r.posedge();

        decodeBufValid_reg.posedge();
        decodeBufBits_reg.posedge();
        robFull_d1_reg.posedge();
        singleStep_rename_d1_reg.posedge();
        singleStep_dispatch_d1_reg.posedge();
        for (size_t i = 0; i < CommitWidth; ++i) {
            callRetValid_reg[i].posedge();
            callRetFtqPtr_reg[i].posedge();
            callRetRasAction_reg[i].posedge();
        }
    }

    gpa_mem.posedge(in_reset);
    trace_mod.posedge(in_reset);
    for (auto& p : decodePipeRename) p.posedge(in_reset);
    renamePipeDispatch.posedge(in_reset);

    // Non-reset RegNext registers in CtrlBlock.sv latch even during reset cycles
    csrCtrl_d1_reg.posedge();
    enqRob_needAlloc_reg.posedge();
    for (size_t i = 0; i < RenameWidth; ++i) {
        enqRob_reqValid_reg[i].posedge();
        enqRob_reqBits_reg[i].posedge();
    }
    frontendCommitValid_reg.posedge();
    frontendCommitBits_reg.posedge();
    decodeHasValid_d1_reg.posedge();
    renameHasValid_d1_reg.posedge();
    dispEnqHasValid_d1_reg.posedge();
    robIsEmpty_d1_reg.posedge();
    backendEmpty_reg.posedge();
    for (auto& r : cpuWfi_delay_reg) r.posedge();
    retiredInstr_d1_reg.posedge();
}

} // namespace gem5::kmhv3
