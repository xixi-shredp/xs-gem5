#include "cpu/kmhv3/frontend/ftq.hh"

namespace gem5::kmhv3 {

FTQ::FTQ() {
    reset(true);
}

void FTQ::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        enq_ptr = Ptr{};
        deq_ptr = Ptr{};
        for (auto& e : entries) e = Entry{};

        bpuPtr_q    = Ptr{false, 0u};
        pfPtr_q     = Ptr{false, 0u};
        fetchPtr_q  = Ptr{false, 0u};
        commitPtr_q = Ptr{false, 0u};
        pnrPtr_q    = Ptr{false, 0u};

        entryQueue_q        = {};
        metaQueueRedirect_q = {};
        metaQueueResolve_q  = {};
        metaQueueCommit_q   = {};

        ftqIdxAheadNext_q = {};
        redirectReg_q     = {};
        ifuRedirectReg_q  = {};
        ifuResolveReg_q   = {};
        redirectMetaReg_q = {};

        backendException_q = ExceptionType{ExceptionType::None};
        hasSatpFlush_q     = false;
        backendFlagPtr_q   = Ptr{false, 0u};
        bpTrainStallCnt_q  = 0u;

        rq_mem_q          = {};
        rq_enqPtr_q       = ResolvePtr{false, 0u};
        rq_deqPtr_q       = ResolvePtr{false, 0u};
        rq_backRedir1_q   = false;
        rq_backRedir2_q   = false;
        rq_backRedirPtr_q = Ptr{false, 0u};

        trainCache_q         = {};
        trainIndexCache_q    = Ptr{false, 0u};
        prevBackRedirValid_q = false;
        prevBackRedirPtr_q   = Ptr{false, 0u};

        cq_mem_q    = {};
        cq_enqPtr_q = CommitPtr{false, 0u};
        cq_deqPtr_q = CommitPtr{false, 0u};

        robCommitHold_q = Ptr{true, static_cast<uint32_t>(FtqSize - 1)};
        topdownStage_q  = {};

        bpuPtr_d              = bpuPtr_q;
        pfPtr_d               = pfPtr_q;
        fetchPtr_d            = fetchPtr_q;
        commitPtr_d           = commitPtr_q;
        pnrPtr_d              = pnrPtr_q;
        entryQueue_d          = entryQueue_q;
        metaQueueRedirect_d   = metaQueueRedirect_q;
        metaQueueResolve_d    = metaQueueResolve_q;
        metaQueueCommit_d     = metaQueueCommit_q;
        ftqIdxAheadNext_d     = ftqIdxAheadNext_q;
        redirectReg_d         = redirectReg_q;
        ifuRedirectReg_d      = ifuRedirectReg_q;
        ifuResolveReg_d       = ifuResolveReg_q;
        redirectMetaReg_d     = redirectMetaReg_q;
        backendException_d    = backendException_q;
        hasSatpFlush_d        = hasSatpFlush_q;
        backendFlagPtr_d      = backendFlagPtr_q;
        bpTrainStallCnt_d     = bpTrainStallCnt_q;
        rq_mem_d              = rq_mem_q;
        rq_enqPtr_d           = rq_enqPtr_q;
        rq_deqPtr_d           = rq_deqPtr_q;
        rq_backRedir1_d       = rq_backRedir1_q;
        rq_backRedir2_d       = rq_backRedir2_q;
        rq_backRedirPtr_d     = rq_backRedirPtr_q;
        trainCache_d          = trainCache_q;
        trainIndexCache_d     = trainIndexCache_q;
        prevBackRedirValid_d  = prevBackRedirValid_q;
        prevBackRedirPtr_d    = prevBackRedirPtr_q;
        cq_mem_d              = cq_mem_q;
        cq_enqPtr_d           = cq_enqPtr_q;
        cq_deqPtr_d           = cq_deqPtr_q;
        robCommitHold_d       = robCommitHold_q;
        topdownStage_d        = topdownStage_q;
    }
}

namespace {
template <size_t N>
constexpr uint32_t ftqDist(const CircularQueuePtr<N>& enq, const CircularQueuePtr<N>& deq) noexcept {
    static_assert((N & (N - 1)) == 0, "N must be power of 2");
    return (enq.flag == deq.flag)
        ? ((enq.value - deq.value) & static_cast<uint32_t>(N - 1))
        : ((static_cast<uint32_t>(N) + enq.value - deq.value) & static_cast<uint32_t>(2 * N - 1));
}
} // namespace

void FTQ::evalComb() {}

void FTQ::evalEarlyRedirect(const FrontendPortIO& io) noexcept {
    RedirectBundle inRedir{};
    inRedir.ftqIdx               = Ptr{io.toFtq_redirect_ftqIdx_flag, static_cast<uint32_t>(io.toFtq_redirect_ftqIdx_value & 0x3fu)};
    inRedir.pc                   = io.toFtq_redirect_pc & maskBits(FrontendParams::VAddrBits);
    inRedir.taken                = io.toFtq_redirect_taken;
    inRedir.ftqOffset            = io.toFtq_redirect_ftqOffset & 0x1fu;
    inRedir.isRVC                = io.toFtq_redirect_isRVC;
    inRedir.attribute.branchType = io.toFtq_redirect_branchType & 0x3u;
    inRedir.attribute.rasAction  = io.toFtq_redirect_rasAction & 0x3u;
    inRedir.target               = io.toFtq_redirect_target & maskBits(FrontendParams::GuardedVAddrBits);
    inRedir.level                = io.toFtq_redirect_level;
    inRedir.backendIGPF          = io.toFtq_redirect_backendIGPF;
    inRedir.backendIPF           = io.toFtq_redirect_backendIPF;
    inRedir.backendIAF           = io.toFtq_redirect_backendIAF;
    inRedir.interrupt            = io.toFtq_redirect_interrupt;
    inRedir.isMisPred            = io.toFtq_redirect_isMisPred;
    inRedir.satpFlush            = io.toFtq_redirect_satpFlush;
    inRedir.debugIsCtrl          = io.toFtq_redirect_debugIsCtrl;
    inRedir.debugIsMemVio         = io.toFtq_redirect_debugIsMemVio;

    Valid<Ptr> ftqIdxAhead{};
    ftqIdxAhead.valid = io.toFtq_ftqIdxAhead_valid && !io.toFtq_redirect_valid;
    ftqIdxAhead.bits  = Ptr{io.toFtq_ftqIdxAhead_flag, static_cast<uint32_t>(io.toFtq_ftqIdxAhead_value & 0x3fu)};
    ftqIdxAheadNext_d = ftqIdxAhead;

    bool aheadIdxMatch = ftqIdxAheadNext_q.valid && (inRedir.ftqIdx == ftqIdxAheadNext_q.bits);

    redirectReg_d.valid = io.toFtq_redirect_valid && !aheadIdxMatch;
    redirectReg_d.bits  = inRedir;

    Valid<Ptr> ftqIdx{};
    ftqIdx.valid = io.toFtq_redirect_valid && !aheadIdxMatch;
    ftqIdx.bits  = inRedir.ftqIdx;

    cur_backFtqIdxInAdv = io.toFtq_redirect_valid ? ftqIdx : ftqIdxAhead;
    if (aheadIdxMatch) {
        cur_backendRedirect.valid = io.toFtq_redirect_valid;
        cur_backendRedirect.bits  = inRedir;
    } else {
        cur_backendRedirect = redirectReg_q;
    }

    cur_backendRedirectTopdown.backendRedirect         = cur_backendRedirect.valid;
    cur_backendRedirectTopdown.controlFlowRedirect     = cur_backendRedirect.bits.debugIsCtrl;
    cur_backendRedirectTopdown.memoryViolationRedirect = cur_backendRedirect.bits.debugIsMemVio;
    cur_backendRedirectTopdown.btbMissBubble           = false;
    cur_backendRedirectTopdown.tageMissBubble          = cur_backendRedirect.bits.attribute.isConditional();
    cur_backendRedirectTopdown.scMissBubble            = false;
    cur_backendRedirectTopdown.ittageMissBubble        = cur_backendRedirect.bits.attribute.needIttage();
    cur_backendRedirectTopdown.rasMissBubble           = cur_backendRedirect.bits.attribute.isReturn();
}

void FTQ::evalMain(const FrontendPortIO& io,
                   bool wb_redirect_valid,
                   const FrontendRedirect& wb_redirect_bits) noexcept {
    (void)io;
    // Match Ftq.scala:131 & RasRedirectMeta.topRetAddr (GuardedPc = 51-bit GuardedVAddrBits):
    // preserve bit 50 guard bit on IFU PredChecker return redirects to negative Sv39/Sv48 kernel addresses.
    const uint64_t specTopAddr = maskGuardedPc(metaQueueRedirect_q[wb_redirect_bits.ftqIdx.value].ras.topRetAddr);
    const uint64_t selectedTarget = maskGuardedPc(
        wb_redirect_bits.attribute.isReturn() ? specTopAddr : wb_redirect_bits.target);

    Valid<RedirectBundle> ifuRedirWire{};
    ifuRedirWire.valid          = wb_redirect_valid && !cur_backendRedirect.valid;
    ifuRedirWire.bits.ftqIdx    = wb_redirect_bits.ftqIdx;
    ifuRedirWire.bits.ftqOffset = wb_redirect_bits.ftqOffset & 0x1fu;
    ifuRedirWire.bits.level     = false; // RedirectLevel.flushAfter == 0
    ifuRedirWire.bits.isRVC     = wb_redirect_bits.isRVC;
    ifuRedirWire.bits.attribute = wb_redirect_bits.attribute;
    ifuRedirWire.bits.pc        = wb_redirect_bits.pc & maskBits(FrontendParams::VAddrBits);
    ifuRedirWire.bits.target    = selectedTarget;
    ifuRedirWire.bits.taken     = wb_redirect_bits.taken;
    ifuRedirWire.bits.isMisPred = true;

    Valid<ResolveBundle> ifuResolveWire{};
    ifuResolveWire.valid           = wb_redirect_valid && !cur_backendRedirect.valid && wb_redirect_bits.canTrain;
    ifuResolveWire.bits.ftqIdx     = wb_redirect_bits.ftqIdx;
    ifuResolveWire.bits.ftqOffset  = wb_redirect_bits.ftqOffset & 0x1fu;
    ifuResolveWire.bits.pc         = maskPc(wb_redirect_bits.pc);
    ifuResolveWire.bits.target     = maskPc(selectedTarget);
    ifuResolveWire.bits.taken      = wb_redirect_bits.taken;
    ifuResolveWire.bits.mispredict = true;
    ifuResolveWire.bits.attribute  = wb_redirect_bits.attribute;

    ifuRedirectReg_d = ifuRedirWire;
    ifuResolveReg_d  = ifuResolveWire;

    cur_ifuRedirect = ifuRedirectReg_q;
    cur_redirect    = cur_backendRedirect.valid ? cur_backendRedirect : cur_ifuRedirect;

    Ptr redirectFtqIdxInAdvance = cur_backFtqIdxInAdv.valid
        ? cur_backFtqIdxInAdv.bits
        : wb_redirect_bits.ftqIdx;
    redirectMetaReg_d = metaQueueRedirect_q[redirectFtqIdxInAdvance.value];

    // Drive FtqToBpu
    cur_toBpu_redirect_valid          = cur_redirect.valid;
    cur_toBpu_redirect_bits.cfiPc     = getCfiPcFromOffset(maskPc(cur_redirect.bits.pc), cur_redirect.bits.ftqOffset);
    cur_toBpu_redirect_bits.target    = maskGuardedPc(cur_redirect.bits.target);
    cur_toBpu_redirect_bits.taken     = cur_redirect.bits.taken;
    cur_toBpu_redirect_bits.attribute = cur_redirect.bits.attribute;
    cur_toBpu_redirect_bits.meta      = redirectMetaReg_q;
    cur_toBpu_redirectFromIFU         = cur_ifuRedirect.valid;

    cur_toBpu_bpuPtr = bpuPtr_q;

    cur_fromBpu_pred_ready =
        (ftqDist(bpuPtr_q, commitPtr_q) < FtqSize) &&
        (ftqDist(bpuPtr_q, fetchPtr_q) < BpRunAheadDistance) &&
        (bpTrainStallCnt_q < BpTrainStallLimit);

    bool flushTrainCache = cur_backendRedirect.valid && trainCache_q.valid &&
                           (trainIndexCache_q > cur_backendRedirect.bits.ftqIdx);
    cur_toBpu_train_valid = trainCache_q.valid && !flushTrainCache;
    cur_toBpu_train_bits  = trainCache_q.bits;

    const auto& cqHead = cq_mem_q[cq_deqPtr_q.value];
    cur_toBpu_commit_valid                    = cqHead.valid;
    cur_toBpu_commit_bits.meta                = metaQueueCommit_q[cqHead.bits.ftqPtr_value & 0x3fu];
    cur_toBpu_commit_bits.attribute.branchType = 0u;
    cur_toBpu_commit_bits.attribute.rasAction  = cqHead.bits.rasAction & 0x3u;
}

void FTQ::evalRequests(FrontendPortIO& io,
                       bool bpu_pred_valid,
                       const BpuPredictionBundle& bpu_pred_bits,
                       bool bpu_meta_valid,
                       const Ptr& bpu_s3_ftq_ptr,
                       const BpuRedirectMeta& bpu_redir_meta,
                       const BpuResolveMeta& bpu_resolve_meta,
                       const BpuCommitMeta& bpu_commit_meta,
                       bool bpu_train_ready,
                       const FrontendTopDownBundle& bpu_topdown) noexcept {
    // Default hold
    bpuPtr_d            = bpuPtr_q;
    pfPtr_d             = pfPtr_q;
    fetchPtr_d          = fetchPtr_q;
    commitPtr_d         = commitPtr_q;
    pnrPtr_d            = pnrPtr_q;
    entryQueue_d        = entryQueue_q;
    metaQueueRedirect_d = metaQueueRedirect_q;
    metaQueueResolve_d  = metaQueueResolve_q;
    metaQueueCommit_d   = metaQueueCommit_q;
    backendException_d  = backendException_q;
    hasSatpFlush_d      = hasSatpFlush_q;
    backendFlagPtr_d    = backendFlagPtr_q;
    bpTrainStallCnt_d   = bpTrainStallCnt_q;
    rq_mem_d            = rq_mem_q;
    rq_enqPtr_d         = rq_enqPtr_q;
    rq_deqPtr_d         = rq_deqPtr_q;
    trainCache_d        = trainCache_q;
    trainIndexCache_d   = trainIndexCache_q;
    cq_mem_d            = cq_mem_q;
    cq_enqPtr_d         = cq_enqPtr_q;
    cq_deqPtr_d         = cq_deqPtr_q;

    // Backend exception / satpFlush tracking
    if (cur_backendRedirect.valid) {
        uint8_t ev = ExceptionType::None;
        if (cur_backendRedirect.bits.backendIPF) ev = ExceptionType::Pf;
        else if (cur_backendRedirect.bits.backendIGPF) ev = ExceptionType::Gpf;
        else if (cur_backendRedirect.bits.backendIAF) ev = ExceptionType::Af;
        backendException_d = ExceptionType{ev};
        hasSatpFlush_d     = cur_backendRedirect.bits.satpFlush;
        if (cur_backendRedirect.bits.hasBackendFault() || cur_backendRedirect.bits.satpFlush) {
            backendFlagPtr_d = cur_backendRedirect.bits.newFtqIdx();
        }
    } else if (ftqDist(fetchPtr_q, backendFlagPtr_q) >= 3u) {
        backendException_d = ExceptionType{ExceptionType::None};
        hasSatpFlush_d     = false;
    }

    // bpTrainStallCnt (4-bit register: log2Ceil(8) + 1 = 4)
    if (cur_toBpu_train_valid && !bpu_train_ready) {
        bpTrainStallCnt_d = static_cast<uint8_t>((bpTrainStallCnt_q + 1u) & 0xfu);
    } else {
        bpTrainStallCnt_d = 0u;
    }

    const bool pred_fire     = bpu_pred_valid && cur_fromBpu_pred_ready;
    const bool bpuS3Redirect = bpu_pred_valid && bpu_pred_bits.s3Override;
    const bool bpuEnqueue    = pred_fire && !cur_redirect.valid;
    const Ptr predictionPtr  = bpu_pred_bits.s3Override ? bpu_s3_ftq_ptr : bpuPtr_q;

    cur_s3Override = bpu_pred_bits.s3Override;
    cur_s3FtqPtr   = bpu_s3_ftq_ptr;

    if (bpu_pred_bits.s3Override) {
        bpuPtr_d = bpu_s3_ftq_ptr + 1u;
    } else if (bpuEnqueue) {
        bpuPtr_d = bpuPtr_q + 1u;
    }

    if ((pred_fire || bpuS3Redirect) && !cur_redirect.valid) {
        entryQueue_d[predictionPtr.value].startPc     = maskGuardedPc(bpu_pred_bits.startPc);
        entryQueue_d[predictionPtr.value].taken       = bpu_pred_bits.taken;
        entryQueue_d[predictionPtr.value].endPosition = bpu_pred_bits.endPosition & 0x1fu;
    }

    if (bpu_meta_valid) {
        uint32_t s3Idx = bpu_s3_ftq_ptr.value;
        metaQueueRedirect_d[s3Idx] = bpu_redir_meta;
        metaQueueResolve_d[s3Idx]  = bpu_resolve_meta;
        metaQueueCommit_d[s3Idx]   = bpu_commit_meta;
        pnrPtr_d = bpu_s3_ftq_ptr + 1u;
    }

    // Flush from BPU S3
    cur_bpuFlush.s3Valid = bpu_pred_bits.s3Override;
    cur_bpuFlush.s3Bits  = bpu_s3_ftq_ptr;

    // 2-prefetch request generation
    const bool hasBackendFlag = backendException_q.hasException() || hasSatpFlush_q;
    const Ptr pfPtr0 = pfPtr_q;
    const Ptr pfPtr1 = pfPtr_q + 1u;
    const FtqEntry& pfE0 = entryQueue_q[pfPtr0.value];
    const FtqEntry& pfE1 = entryQueue_q[pfPtr1.value];

    auto makePfReq = [&](const FtqEntry& e, const Ptr& p, bool is_first) -> PrefetchReqBundle {
        PrefetchReqBundle r{};
        r.startVAddr    = maskGuardedPc(e.startPc);
        r.nextLineVAddr = maskGuardedPc(e.startPc + FrontendParams::ICacheBlockBytes);
        uint8_t idx0    = static_cast<uint8_t>((r.startVAddr >> FrontendParams::ICacheBlockOffBits) & 0xffu);
        r.vSetIdx       = {idx0, static_cast<uint8_t>((idx0 + 1u) & 0xffu)};
        r.isCrossLine   = isCrossLineFast(r.startVAddr, e.endPosition);
        r.ftqIdx        = p;
        r.backendException = (is_first && backendFlagPtr_q == p)
            ? backendException_q
            : ExceptionType{ExceptionType::None};
        r.isSoftPrefetch = false;
        return r;
    };

    PrefetchReqBundle pReq0 = makePfReq(pfE0, pfPtr0, true);
    PrefetchReqBundle pReq1 = makePfReq(pfE1, pfPtr1, false);

    uint64_t pfVpn0 = (pReq0.startVAddr >> FrontendParams::PageOffsetWidth);
    uint64_t pfVpn1 = (pReq1.startVAddr >> FrontendParams::PageOffsetWidth);
    bool canTwoPrefetch = (pnrPtr_q > pfPtr1) &&
                          (pfVpn0 == pfVpn1) &&
                          !(hasBackendFlag && (backendFlagPtr_q == pfPtr0 || backendFlagPtr_q == pfPtr1));

    bool sameLine   = (pReq0.vSetIdx[0] == pReq1.vSetIdx[0]);
    bool overlap1   = pReq0.isCrossLine && !pReq1.isCrossLine && (pReq0.vSetIdx[1] == pReq1.vSetIdx[0]);
    bool overlap2   = !pReq0.isCrossLine && pReq1.isCrossLine && (pReq1.vSetIdx[1] == pReq0.vSetIdx[0]);
    bool interleave = !pReq0.isCrossLine && !pReq1.isCrossLine && ((pReq0.vSetIdx[0] & 1u) != (pReq1.vSetIdx[0] & 1u));
    uint8_t rawTwoCase = static_cast<uint8_t>(
        (sameLine ? 1u : 0u) |
        (overlap1 ? 2u : 0u) |
        (overlap2 ? 4u : 0u) |
        (interleave ? 8u : 0u));

    cur_toPrefetch_valid = (bpuPtr_q > pfPtr0) && !cur_redirect.valid;
    cur_toPrefetch_bits.req[0] = pReq0;
    cur_toPrefetch_bits.req[1] = pReq1;
    cur_toPrefetch_bits.twoPrefetchCase = canTwoPrefetch ? rawTwoCase : 0u;

    // 2-fetch request generation
    const Ptr fPtr0 = fetchPtr_q;
    const Ptr fPtr1 = fetchPtr_q + 1u;
    const FtqEntry& fE0 = entryQueue_q[fPtr0.value];
    const FtqEntry& fE1 = entryQueue_q[fPtr1.value];

    auto calcFetchSize = [](const FtqEntry& e) -> uint32_t {
        uint32_t startHalf = static_cast<uint32_t>((e.startPc >> 1) & 0xfu);
        return (static_cast<uint32_t>(e.endPosition) + 1u - startHalf) & 0x3fu;
    };
    uint32_t fSize0 = calcFetchSize(fE0);
    uint32_t fSize1 = calcFetchSize(fE1);
    uint64_t fVpn0  = (maskGuardedPc(fE0.startPc) >> FrontendParams::PageOffsetWidth);
    uint64_t fVpn1  = (maskGuardedPc(fE1.startPc) >> FrontendParams::PageOffsetWidth);

    bool rawTwoFetchValid = (pnrPtr_q > fPtr1) &&
                            ((fSize0 + fSize1) <= FrontendParams::FetchBlockInstNum) &&
                            (fVpn0 == fVpn1) &&
                            !(hasBackendFlag && (backendFlagPtr_q == fPtr0 || backendFlagPtr_q == fPtr1));

    auto makeFetchReq = [&](const FtqEntry& e, const Ptr& p, bool v, bool is_first) -> FtqFetchRequest {
        FtqFetchRequest r{};
        r.valid      = v;
        uint64_t sVa = maskGuardedPc(e.startPc);
        uint64_t nVa = maskGuardedPc(e.startPc + FrontendParams::ICacheBlockBytes);
        r.vAddr      = {sVa, nVa};
        r.taken      = e.taken;
        r.endPosition = e.endPosition & 0x1fu;
        r.bankSel    = getICacheBankSel(sVa, r.endPosition);
        r.ftqIdx     = p;
        uint8_t idx0 = static_cast<uint8_t>((sVa >> FrontendParams::ICacheBlockOffBits) & 0xffu);
        r.vSetIdx    = {idx0, static_cast<uint8_t>((idx0 + 1u) & 0xffu)};
        r.hasBackendException = is_first && (backendFlagPtr_q == p) && backendException_q.hasException();
        r.hasSatpFlush        = is_first && (backendFlagPtr_q == p) && hasSatpFlush_q;
        return r;
    };

    cur_toMainPipe_valid = (bpuPtr_q > fPtr0) && !cur_redirect.valid &&
                           (ftqDist(fPtr0, commitPtr_q) < (FtqSize - 1));
    cur_toMainPipe_bits.req[0] = makeFetchReq(fE0, fPtr0, true, true);
    cur_toMainPipe_bits.req[1] = makeFetchReq(fE1, fPtr1, rawTwoFetchValid, false);

    // Interaction with backend (fromFtq)
    io.fromFtq_wen          = (pred_fire || bpuS3Redirect) && !cur_redirect.valid;
    io.fromFtq_ftqIdx       = predictionPtr.value;
    io.fromFtq_startPc_addr = (maskGuardedPc(bpu_pred_bits.startPc) >> 1) &
                              maskBits(FrontendParams::GuardedVAddrBits - 1);

    // -------------------------------------------------------------------------
    // ResolveQueue (3 backend resolves + 1 IFU resolve)
    // -------------------------------------------------------------------------
    const bool rqFull = ftqDist(rq_enqPtr_q, rq_deqPtr_q) >= (ResolveQueueSize - 4);
    const bool rqAnyBackRedir = cur_backendRedirect.valid || rq_backRedir1_q || rq_backRedir2_q;
    const Ptr rqBackRedirPtr  = cur_backendRedirect.valid ? cur_backendRedirect.bits.ftqIdx : rq_backRedirPtr_q;

    rq_backRedir1_d   = cur_backendRedirect.valid;
    rq_backRedir2_d   = rq_backRedir1_q;
    rq_backRedirPtr_d = rqBackRedirPtr;

    std::array<Valid<ResolveBundle>, 4> resolves{};
    for (size_t i = 0; i < 3; ++i) {
        const auto& br = io.toFtq_resolve[i];
        BranchAttribute attr{static_cast<uint8_t>(br.branchType & 0x3u),
                             static_cast<uint8_t>(br.rasAction & 0x3u)};
        resolves[i].valid = br.valid && !(attr.isDirect() || attr.isReturn());
        resolves[i].bits.ftqIdx     = Ptr{br.ftqIdx_flag, static_cast<uint32_t>(br.ftqIdx_value & 0x3fu)};
        resolves[i].bits.ftqOffset  = br.ftqOffset & 0x1fu;
        resolves[i].bits.pc         = (br.pc_addr & maskBits(FrontendParams::VAddrBits - 1)) << 1;
        resolves[i].bits.target     = (br.target_addr & maskBits(FrontendParams::VAddrBits - 1)) << 1;
        resolves[i].bits.taken      = br.taken;
        resolves[i].bits.mispredict = br.mispredict;
        resolves[i].bits.attribute  = attr;
    }
    resolves[3] = ifuResolveReg_q;

    std::array<bool, 4> rqHit{};
    std::array<size_t, 4> rqHitIdx{};
    std::array<uint32_t, 4> rqHitPrevCnt{};
    std::array<bool, 4> rqNeedNew{};
    std::array<size_t, 4> rqEnqIdx{};

    uint32_t newEntrySoFar = 0;
    for (size_t i = 0; i < 4; ++i) {
        bool h = false;
        size_t hIdx = 0;
        if (resolves[i].valid) {
            for (size_t k = 0; k < ResolveQueueSize; ++k) {
                if (rq_mem_q[k].valid && !rq_mem_q[k].bits.flushed &&
                    rq_mem_q[k].bits.ftqIdx == resolves[i].bits.ftqIdx) {
                    if (!h) {
                        h = true;
                        hIdx = k;
                    }
                }
            }
        }
        rqHit[i]    = h;
        rqHitIdx[i] = hIdx;

        bool anyPrev = false;
        size_t firstPrevJ = 0;
        uint32_t prevCnt = 0;
        for (size_t j = 0; j < i; ++j) {
            if (resolves[j].valid && resolves[i].valid &&
                resolves[j].bits.ftqIdx == resolves[i].bits.ftqIdx) {
                if (!anyPrev) {
                    anyPrev = true;
                    firstPrevJ = j;
                }
                ++prevCnt;
            }
        }
        rqHitPrevCnt[i] = prevCnt;
        rqNeedNew[i]    = resolves[i].valid && !h && !anyPrev;

        size_t newIdx = anyPrev ? rqEnqIdx[firstPrevJ] : (rq_enqPtr_q + newEntrySoFar).value;
        rqEnqIdx[i]   = h ? hIdx : newIdx;
        if (rqNeedNew[i]) ++newEntrySoFar;
    }

    if (!rqFull) {
        rq_enqPtr_d = rq_enqPtr_q + newEntrySoFar;
    }

    for (size_t i = 0; i < 4; ++i) {
        if (resolves[i].valid && !rqFull) {
            size_t idx = rqEnqIdx[i];
            rq_mem_d[idx].valid        = true;
            rq_mem_d[idx].bits.ftqIdx  = resolves[i].bits.ftqIdx;
            rq_mem_d[idx].bits.startPc = resolves[i].bits.pc;

            size_t firstEmpty = ResolveEntryBranchNumber - 1;
            for (size_t s = 0; s < ResolveEntryBranchNumber; ++s) {
                if (!rq_mem_q[idx].bits.branches[s].valid) {
                    firstEmpty = s;
                    break;
                }
            }
            size_t slot = (firstEmpty + rqHitPrevCnt[i]) % ResolveEntryBranchNumber;
            auto& bs = rq_mem_d[idx].bits.branches[slot];
            bs.valid            = true;
            bs.bits.target      = resolves[i].bits.target;
            bs.bits.taken       = resolves[i].bits.taken;
            bs.bits.cfiPosition = getAlignedPosition(resolves[i].bits.pc, resolves[i].bits.ftqOffset);
            bs.bits.attribute   = resolves[i].bits.attribute;
            bs.bits.mispredict  = resolves[i].bits.mispredict;
        }
    }

    for (size_t k = 0; k < ResolveQueueSize; ++k) {
        if (rq_mem_q[k].valid) {
            bool flushByRedir = rqAnyBackRedir && (rq_mem_q[k].bits.ftqIdx > rqBackRedirPtr);
            bool flushByEnq   = bpuEnqueue && (rq_mem_q[k].bits.ftqIdx.value == predictionPtr.value);
            if (flushByRedir || flushByEnq) {
                rq_mem_d[k].bits.flushed = true;
            }
        }
    }

    const auto& rqHead = rq_mem_q[rq_deqPtr_q.value];
    bool sameCycleResolveOnHead = false;
    for (size_t i = 0; i < 4; ++i) {
        if (resolves[i].valid && resolves[i].bits.ftqIdx == rqHead.bits.ftqIdx) {
            sameCycleResolveOnHead = true;
        }
    }
    const bool rqDeqValid     = rqHead.valid && !sameCycleResolveOnHead;
    const bool rqBpuTrainValid = rqDeqValid && !rqHead.bits.flushed;
    const bool toBpuTrainFire  = cur_toBpu_train_valid && bpu_train_ready;
    const bool rqBpuTrainReady = !trainCache_q.valid || toBpuTrainFire;
    const bool rqBpuTrainFire  = rqBpuTrainValid && rqBpuTrainReady;

    if (rqBpuTrainFire || (rqHead.valid && rqHead.bits.flushed)) {
        rq_deqPtr_d = rq_deqPtr_q + 1u;
        rq_mem_d[rq_deqPtr_q.value].valid        = false;
        rq_mem_d[rq_deqPtr_q.value].bits.flushed = false;
        for (auto& b : rq_mem_d[rq_deqPtr_q.value].bits.branches) {
            b.valid = false;
        }
    }

    // trainCache update
    const bool flushTrainCache = cur_backendRedirect.valid && trainCache_q.valid &&
                                 (trainIndexCache_q > cur_backendRedirect.bits.ftqIdx);
    prevBackRedirValid_d = cur_backendRedirect.valid;
    prevBackRedirPtr_d   = cur_backendRedirect.bits.ftqIdx;

    if (flushTrainCache) {
        trainCache_d.valid = false;
    } else if (rqBpuTrainFire) {
        bool needFlush =
            (cur_backendRedirect.valid && (rqHead.bits.ftqIdx > cur_backendRedirect.bits.ftqIdx)) ||
            (prevBackRedirValid_q && (rqHead.bits.ftqIdx > prevBackRedirPtr_q));

        trainCache_d.valid        = !needFlush;
        trainCache_d.bits.startPc = rqHead.bits.startPc;
        trainCache_d.bits.meta    = metaQueueResolve_q[rqHead.bits.ftqIdx.value];

        // CompareMatrix.getLowerElementMask on mispredicted branches
        std::array<bool, ResolveEntryBranchNumber> mispredValid{};
        for (size_t i = 0; i < ResolveEntryBranchNumber; ++i) {
            mispredValid[i] = rqHead.bits.branches[i].valid && rqHead.bits.branches[i].bits.mispredict;
        }
        for (size_t i = 0; i < ResolveEntryBranchNumber; ++i) {
            bool lowerMask = true;
            for (size_t j = 0; j < ResolveEntryBranchNumber; ++j) {
                if (i == j || !mispredValid[j]) continue;
                bool mij = (i < j)
                    ? (rqHead.bits.branches[i].bits.cfiPosition < rqHead.bits.branches[j].bits.cfiPosition)
                    : !(rqHead.bits.branches[j].bits.cfiPosition < rqHead.bits.branches[i].bits.cfiPosition);
                if (!mij) {
                    lowerMask = false;
                    break;
                }
            }
            trainCache_d.bits.branches[i].bits  = rqHead.bits.branches[i].bits;
            trainCache_d.bits.branches[i].valid = rqHead.bits.branches[i].valid && lowerMask;
        }
        trainIndexCache_d = rqHead.bits.ftqIdx;
    } else if (toBpuTrainFire) {
        trainCache_d.valid = false;
    }

    // -------------------------------------------------------------------------
    // Commit & CommitQueue
    // -------------------------------------------------------------------------
    Ptr robCommitPtr = io.toFtq_commit_valid
        ? Ptr{io.toFtq_commit_flag, static_cast<uint32_t>(io.toFtq_commit_value & 0x3fu)}
        : robCommitHold_q;
    robCommitHold_d = robCommitPtr;

    if (commitPtr_q <= robCommitPtr) {
        commitPtr_d = commitPtr_q + 1u;
    }

    const bool cqFull = ftqDist(cq_enqPtr_q, cq_deqPtr_q) >= (CommitQueueSize - 8);
    uint32_t cqEnqCnt = 0;
    for (size_t i = 0; i < CommitWidth; ++i) {
        const auto& cr = io.toFtq_callRetCommit[i];
        bool isCallRet = cr.valid && ((cr.rasAction & 0x3u) != BranchAttribute::RA_None);
        if (isCallRet && !cqFull) {
            size_t enqIdx = (cq_enqPtr_q + cqEnqCnt).value;
            cq_mem_d[enqIdx].valid = true;
            cq_mem_d[enqIdx].bits  = CallRetCommitEntry{
                static_cast<uint8_t>(cr.rasAction & 0x3u),
                static_cast<uint8_t>(cr.ftqPtr_value & 0x3fu)
            };
        }
        if (isCallRet) ++cqEnqCnt;
    }
    if (!cqFull) {
        cq_enqPtr_d = cq_enqPtr_q + cqEnqCnt;
    }
    if (cq_mem_q[cq_deqPtr_q.value].valid) {
        cq_deqPtr_d = cq_deqPtr_q + 1u;
        cq_mem_d[cq_deqPtr_q.value].valid = false;
    }

    // Topdown stage
    cur_toIfu_topdown = topdownStage_q;
    topdownStage_d    = bpu_topdown;
    topdownStage_d.backendRedirectOverride(cur_backendRedirectTopdown);
    if (!(ftqDist(bpuPtr_q, commitPtr_q) < FtqSize)) {
        topdownStage_d.reasons |= (1u << TopDownReason::FtqFullStall);
    } else if (!((ftqDist(bpuPtr_q, fetchPtr_q) < BpRunAheadDistance) &&
                 (bpTrainStallCnt_q < BpTrainStallLimit))) {
        topdownStage_d.reasons |= (1u << TopDownReason::FtqUpdateBubble);
    }
}

void FTQ::evalFinalize(bool icache_to_pf_ready,
                       bool icache_to_mp_ready,
                       bool icache_real_two_fetch) noexcept {
    // 1. Normal advance on ICache fire
    if (cur_toPrefetch_valid && icache_to_pf_ready) {
        bool twoPf = (cur_toPrefetch_bits.twoPrefetchCase != 0u);
        pfPtr_d = twoPf ? (pfPtr_q + 2u) : (pfPtr_q + 1u);
    }
    if (cur_toMainPipe_valid && icache_to_mp_ready) {
        fetchPtr_d = icache_real_two_fetch ? (fetchPtr_q + 2u) : (fetchPtr_q + 1u);
    }

    // 2. BPU S3 override rollback
    if (cur_s3Override) {
        if (pfPtr_q >= cur_s3FtqPtr) {
            pfPtr_d = cur_s3FtqPtr;
        }
        if (fetchPtr_q >= cur_s3FtqPtr) {
            fetchPtr_d = cur_s3FtqPtr;
        }
    }

    // 3. Backend / IFU redirect wins over everything
    if (cur_redirect.valid) {
        Ptr newFtqIdx = cur_redirect.bits.newFtqIdx();
        bpuPtr_d   = newFtqIdx;
        pfPtr_d    = newFtqIdx;
        fetchPtr_d = newFtqIdx;
        pnrPtr_d   = newFtqIdx;
    }
}

void FTQ::posedge() {
    if (in_reset) return;
    bpuPtr_q              = bpuPtr_d;
    pfPtr_q               = pfPtr_d;
    fetchPtr_q            = fetchPtr_d;
    commitPtr_q           = commitPtr_d;
    pnrPtr_q              = pnrPtr_d;
    entryQueue_q          = entryQueue_d;
    metaQueueRedirect_q   = metaQueueRedirect_d;
    metaQueueResolve_q    = metaQueueResolve_d;
    metaQueueCommit_q     = metaQueueCommit_d;
    ftqIdxAheadNext_q     = ftqIdxAheadNext_d;
    redirectReg_q         = redirectReg_d;
    ifuRedirectReg_q      = ifuRedirectReg_d;
    ifuResolveReg_q       = ifuResolveReg_d;
    redirectMetaReg_q     = redirectMetaReg_d;
    backendException_q    = backendException_d;
    hasSatpFlush_q        = hasSatpFlush_d;
    backendFlagPtr_q      = backendFlagPtr_d;
    bpTrainStallCnt_q     = bpTrainStallCnt_d;
    rq_mem_q              = rq_mem_d;
    rq_enqPtr_q           = rq_enqPtr_d;
    rq_deqPtr_q           = rq_deqPtr_d;
    rq_backRedir1_q       = rq_backRedir1_d;
    rq_backRedir2_q       = rq_backRedir2_d;
    rq_backRedirPtr_q     = rq_backRedirPtr_d;
    trainCache_q          = trainCache_d;
    trainIndexCache_q     = trainIndexCache_d;
    prevBackRedirValid_q  = prevBackRedirValid_d;
    prevBackRedirPtr_q    = prevBackRedirPtr_d;
    cq_mem_q              = cq_mem_d;
    cq_enqPtr_q           = cq_enqPtr_d;
    cq_deqPtr_q           = cq_deqPtr_d;
    robCommitHold_q       = robCommitHold_d;
    topdownStage_q        = topdownStage_d;
}

bool FTQ::enqueue(const Entry& entry) {
    if (in_reset || !canEnqueue()) {
        return false;
    }
    entries[enq_ptr.value] = entry;
    entries[enq_ptr.value].valid = true;
    enq_ptr = enq_ptr + 1;
    return true;
}

bool FTQ::dequeue(Entry& entry) {
    if (in_reset || isEmpty()) {
        return false;
    }
    entry = entries[deq_ptr.value];
    entries[deq_ptr.value].valid = false;
    deq_ptr = deq_ptr + 1;
    return true;
}

void FTQ::rollback(Ptr target_ptr) {
    enq_ptr = target_ptr;
}

} // namespace gem5::kmhv3
