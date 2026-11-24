#include "cpu/kmhv3/mem/store_units.hh"

namespace gem5::kmhv3 {

namespace {

inline uint8_t staSize(uint16_t op) {
    return static_cast<uint8_t>(op & 0x3U);
}

inline uint32_t genStaVWmask32(uint64_t vaddr, uint8_t sz) {
    uint8_t nb = (sz >= 4U) ? 16U : static_cast<uint8_t>(1U << (sz & 0x3U));
    uint32_t bm = (nb >= 16U) ? 0xFFFFU : ((1U << nb) - 1U);
    return bm << (vaddr & 0xFULL);
}

inline uint16_t staMask16(uint64_t vaddr, uint8_t sz) {
    return static_cast<uint16_t>(genStaVWmask32(vaddr, sz) & 0xFFFFU);
}

// NewStoreUnit.scala:236-260 alignCheck(vaddr, size)
inline void staAlignCheck(uint64_t vaddr, uint8_t sz, bool &align, bool &cross16Byte, bool &cross4KPage) {
    switch (sz & 0x3U) {
        case 0: align = true; break;
        case 1: align = ((vaddr & 0x1ULL) == 0); break;
        case 2: align = ((vaddr & 0x3ULL) == 0); break;
        case 3: align = ((vaddr & 0x7ULL) == 0); break;
        default: align = ((vaddr & 0xFULL) == 0); break;
    }
    uint16_t low_addr = static_cast<uint16_t>(vaddr & 0xFFFULL);
    uint16_t span     = static_cast<uint16_t>((1U << (sz & 0x3U)) - 1U);
    uint16_t up_addr  = static_cast<uint16_t>(low_addr + span);
    cross16Byte       = (((up_addr >> 4) & 1U) != ((low_addr >> 4) & 1U));
    cross4KPage       = (up_addr >= 0x1000U);
}

} // namespace

StoreUnits::StoreUnits() {
    reset(true);
    reset(false);
}

void StoreUnits::reset(bool rst) {
    in_reset_ = rst;
    if (rst) {
        s1_ = {}; s1_next_ = {};
        s2_ = {}; s2_next_ = {};
        s3_ = {}; s3_next_ = {};
        s4_concat_ = {}; s4_concat_next_ = {};
        s4_ = {}; s4_next_ = {};
        fb_s2_reg_ = {}; fb_s2_next_ = {};
        sq_stout_latch_.reset();
        io = IO{};
    }
}

void StoreUnits::evalComb() {
    if (in_reset_) return;

    const auto &redir = io.redirect;

    // 1. DelayPipeline out (s4_) -> stout[0..1] + excp_info[0..1] + sqStoutLatch on port 0
    for (size_t i = 0; i < StaCnt; ++i) {
        io.stout[i]        = {};
        io.vecstout[i]     = {};
        io.excp_info[i]    = {};
        io.feedbackSlow[i] = fb_s2_reg_[i];

        const auto &p4 = s4_[i];
        if (p4.valid && p4.isVector) {
            auto &vo = io.vecstout[i];
            vo.valid             = true;
            vo.mBIndex           = p4.mbIndex;
            vo.hit               = p4.tlbHit;
            vo.isvec             = true;
            vo.sourceType        = 1; // RSFeedbackType.tlbMiss
            vo.flushState        = false;
            vo.trigger           = 0xFU;
            vo.nc                = p4.nc;
            vo.mmio              = p4.mmio;
            vo.exceptionVec      = p4.exceptionVec;
            vo.hasException      = p4.hasException;
            vo.elemIdx           = p4.elemIdx;
            vo.alignedType       = p4.size;
            vo.mask              = p4.mask;
            vo.vaddr             = p4.fullva;
            vo.vaNeedExt         = p4.vaNeedExt;
            vo.gpaddr            = p4.gpaddr;
            vo.isForVSnonLeafPTE = p4.isForVSnonLeafPTE;
            vo.vstart            = p4.vpu_vstart;
            vo.vecTriggerMask    = 0;
        } else if (p4.valid) {
            io.stout[i].toRob_valid  = true;
            io.stout[i].robIdx       = p4.robIdx;
            io.stout[i].sqIdx        = p4.sqIdx;
            io.stout[i].lqIdx        = p4.lqIdx;
            io.stout[i].exceptionVec = p4.exceptionVec;
            io.stout[i].isMMIO       = p4.mmio;
            io.stout[i].isNCIO       = p4.nc && !p4.memBackTypeMM;
            io.stout[i].isRVC        = p4.isRVC;
            io.stout[i].paddr        = p4.paddr & 0xFFFFFFFFFFFFULL;
            io.stout[i].vaddr        = p4.vaddr & ((1ULL << 50) - 1ULL);

            io.excp_info[i].valid             = true;
            io.excp_info[i].robIdx            = p4.robIdx;
            io.excp_info[i].uopIdx            = 0;
            io.excp_info[i].exceptionVec      = p4.exceptionVec;
            io.excp_info[i].vaddr             = p4.fullva;
            io.excp_info[i].gpaddr            = p4.gpaddr;
            io.excp_info[i].isForVSnonLeafPTE = p4.isForVSnonLeafPTE;
            io.excp_info[i].vaNeedExt         = p4.vaNeedExt;
            io.excp_info[i].isHyper           = p4.isHyper;
        }
    }

    // MMIO store writeback latch arbitrates onto stout[0] when STA0 S4 is idle
    bool latch_out_ready = !io.stout[0].toRob_valid;
    bool latch_in_ready  = false;
    bool latch_out_valid = false;
    MmioStoreWbBundle latch_out_bits{};
    sq_stout_latch_.evalComb(io.mmioStout.valid, io.mmioStout, latch_out_ready,
                             latch_in_ready, latch_out_valid, latch_out_bits, false);
    io.mmioStout.ready = latch_in_ready;
    if (!io.stout[0].toRob_valid && latch_out_valid) {
        io.stout[0].toRob_valid  = true;
        io.stout[0].robIdx       = latch_out_bits.robIdx;
        io.stout[0].sqIdx        = latch_out_bits.sqIdx;
        io.stout[0].exceptionVec = (latch_out_bits.nderr ? (1U << ExcpIdx::storeAccessFault) : 0U) |
                                   (latch_out_bits.hwerr ? (1U << ExcpIdx::hardwareError) : 0U);
        io.stout[0].isMMIO       = latch_out_bits.isMMIO;
        io.stout[0].isNCIO       = latch_out_bits.isNCIO;
        io.stout[0].isRVC        = latch_out_bits.isRVC;
        io.stout[0].paddr        = latch_out_bits.paddr & 0xFFFFFFFFFFFFULL;
        io.stout[0].vaddr        = latch_out_bits.vaddr & ((1ULL << 50) - 1ULL);
    }

    // 2. Stage 3 + StoreUnitS4 (s4_concat_): Unalign Concat -> DelayPipeline(1) (NewStoreUnit.scala:740-885)
    s4_concat_next_ = {};
    s4_next_        = {};
    for (size_t i = 0; i < StaCnt; ++i) {
        const auto &p3   = s3_[i];
        const auto &head = s4_concat_[i];
        const bool s3_kill = robNeedFlush(p3.robIdx, redir);
        if (!p3.valid || s3_kill) continue;

        if (p3.unalignHead) {
            s4_concat_next_[i] = p3;
            continue;
        }

        const bool head_valid   = head.valid;
        const bool head_has_exc = head_valid && head.hasException;

        StaPipeItem wb = p3;
        wb.vaddr        = head_valid ? head.vaddr : p3.vaddr;
        wb.mask         = head_valid ? head.mask  : p3.mask;
        wb.hasException = p3.hasException || head_has_exc;
        if (head_has_exc) {
            wb.fullva            = head.fullva;
            wb.exceptionVec      = head.exceptionVec;
            wb.paddr             = head.paddr;
            wb.gpaddr            = head.gpaddr;
            wb.isForVSnonLeafPTE = head.isForVSnonLeafPTE;
            wb.vaNeedExt         = head.vaNeedExt;
            wb.isHyper           = head.isHyper;
        }

        const bool is_cbo   = !p3.isVector && LSUOp::isCboAll(p3.fuOpType);
        const bool wb_type  = !p3.unalignHead && !p3.needRSReplay;
        const bool wb_valid = ((!p3.mmio && !is_cbo) || p3.hasException) && wb_type;
        if (wb_valid) {
            s4_next_[i] = wb;
        }
    }

    // 3. Stage 2: PMP Check, unalignHeadTlbHit, toSqAddrRe -> Stage 3 (NewStoreUnit.scala:585-728)
    s3_next_ = {};
    std::array<bool, StaCnt> s2_unalign_head_tlb_hit{};
    for (size_t i = 0; i < StaCnt; ++i) {
        io.toSqAddrRe[i]     = {};
        io.dcache[i].s2_kill = true;

        const auto &p2 = s2_[i];
        if (!p2.valid || robNeedFlush(p2.robIdx, redir)) continue;

        StaPipeItem n3       = p2;
        const bool tlb_hit   = n3.tlbHit;
        s2_unalign_head_tlb_hit[i] = n3.unalignHead && tlb_hit;

        if (tlb_hit) {
            const auto &pmp = io.pmp_resp[i];
            bool tlb_inacc  = ((n3.exceptionVec & ((1U << ExcpIdx::storeAccessFault) |
                                                   (1U << ExcpIdx::storePageFault) |
                                                   (1U << ExcpIdx::storeGuestPageFault))) != 0);
            bool tlb_acc    = !tlb_inacc;
            bool is_cbo_nz  = !n3.isVector && LSUOp::isCbo(n3.fuOpType) && !LSUOp::isCboZero(n3.fuOpType);
            bool pmp_inacc  = pmp.st || (pmp.ld && is_cbo_nz);

            bool is_nc      = tlb_acc && (n3.pbmt == 1);
            bool is_mmio    = tlb_acc && ((n3.pbmt == 2) || ((n3.pbmt == 0) && pmp.mmio));
            n3.nc            = is_nc;
            n3.mmio          = is_mmio;
            n3.memBackTypeMM = !(pmp.mmio && tlb_acc);

            bool af = pmp_inacc || ((n3.isVector || (!n3.isVector && LSUOp::isCboAll(n3.fuOpType))) && (is_nc || is_mmio)) ||
                      (is_mmio && !n3.align);
            bool am = !n3.align && !n3.isVector && is_nc && !pmp_inacc;
            if (af) { n3.exceptionVec |= (1U << ExcpIdx::storeAccessFault);    n3.hasException = true; }
            if (am) { n3.exceptionVec |= (1U << ExcpIdx::storeAddrMisaligned); n3.hasException = true; }
        }
        if (n3.isVector) {
            n3.vpu_vstart = static_cast<uint8_t>(n3.vecVaddrOffset >> (n3.vpu_veew & 0x3U));
        }

        if (!p2.needRSReplay && (!p2.unalignHead || p2.tlbHit)) {
            io.toSqAddrRe[i].valid         = true;
            io.toSqAddrRe[i].sqIdx         = n3.sqIdx;
            io.toSqAddrRe[i].paddr         = n3.paddr;
            io.toSqAddrRe[i].mmio          = n3.mmio;
            io.toSqAddrRe[i].nc            = n3.nc;
            io.toSqAddrRe[i].memBackTypeMM = n3.memBackTypeMM;
            io.toSqAddrRe[i].af            = false;
            io.toSqAddrRe[i].hasException  = n3.hasException;
            io.toSqAddrRe[i].isUnalign     = !n3.align;
            io.toSqAddrRe[i].cross16Byte   = n3.unalignHead || n3.unalignTail;
            io.toSqAddrRe[i].isLastRequest = !n3.unalignHead;
        }

        s3_next_[i] = n3;
    }

    // 4. Stage 1: DTLB Resp, UnalignTail Inject, UnalignQueue, toSqAddr, staNuke, feedBackSlow -> Stage 2
    s2_next_     = {};
    fb_s2_next_  = {};
    std::array<bool, StaCnt>        tail_inject_valid{};
    std::array<StaPipeItem, StaCnt> tail_inject_item{};

    for (size_t i = 0; i < StaCnt; ++i) {
        bool uq_rdy = io.toUnalignQueue[i].ready;
        io.toUnalignQueue[i] = {};
        io.toUnalignQueue[i].ready = uq_rdy;

        io.toSqAddr[i]        = {};
        io.staNuke[i]         = {};
        io.updateLFST[i]      = {};
        io.dcache[i].s1_paddr = 0;
        io.dcache[i].s1_kill  = true;

        const auto &p1 = s1_[i];
        if (!p1.valid) continue;

        const bool illegal_issue    = !p1.sqIdx.withInPhysicalQueue(io.sqDeqPtr);
        const bool young_cross_head = !p1.isVector && p1.unalignHead && p1.cross4KPage && !p1.isAddrReadyHead;
        const bool s1_kill          = robNeedFlush(p1.robIdx, redir) || illegal_issue || young_cross_head;
        const bool s1_fire          = !s1_kill;
        const bool force_replay     = !p1.isVector && (illegal_issue || young_cross_head);

        const auto &tr     = io.tlb_resp[i];
        const bool tlb_hit = !tr.miss;

        if (force_replay) {
            fb_s2_next_[i].valid      = true;
            fb_s2_next_[i].hit        = false;
            fb_s2_next_[i].flushState = tr.ptwBack;
            fb_s2_next_[i].robIdx     = p1.robIdx;
            fb_s2_next_[i].sqIdx      = p1.sqIdx;
            fb_s2_next_[i].lqIdx      = p1.lqIdx;
            fb_s2_next_[i].sourceType = 0;
        }

        if (!s1_fire) continue;

        StaPipeItem n2       = p1;
        n2.paddr             = tr.paddr;
        n2.fullva            = tr.fullva;
        n2.gpaddr            = tr.gpaddr;
        n2.pbmt              = tlb_hit ? tr.pbmt : 0;
        n2.tlbHit            = tlb_hit;
        n2.tlbMiss           = tr.miss;
        n2.nc                = tlb_hit && (tr.pbmt == 1);
        n2.isForVSnonLeafPTE = tr.isForVSnonLeafPTE;
        n2.vaNeedExt         = tr.vaNeedExt;
        n2.isHyper           = tr.isHyper;
        n2.illegalSqIdx      = false;

        bool is_cbo_nz = !n2.isVector && LSUOp::isCbo(n2.fuOpType) && !LSUOp::isCboZero(n2.fuOpType);
        if (tlb_hit) {
            if (tr.pf_st || (is_cbo_nz && tr.pf_ld))   { n2.exceptionVec |= (1U << ExcpIdx::storePageFault);      n2.hasException = true; }
            if (tr.gpf_st || (is_cbo_nz && tr.gpf_ld)) { n2.exceptionVec |= (1U << ExcpIdx::storeGuestPageFault); n2.hasException = true; }
            if (tr.af_st || (is_cbo_nz && tr.af_ld))   { n2.exceptionVec |= (1U << ExcpIdx::storeAccessFault);    n2.hasException = true; }
        }

        if (p1.unalignHead) {
            tail_inject_valid[i] = true;
            StaPipeItem t        = p1;
            t.vaddr              = (((p1.vaddr >> 4) + 1ULL) << 4) & ((1ULL << 50) - 1ULL);
            t.fullva             = ((tr.fullva >> 4) + 1ULL) << 4;
            t.size               = p1.size;
            t.mask               = static_cast<uint16_t>((genStaVWmask32(p1.vaddr, staSize(p1.fuOpType)) >> 16) & 0xFFFFU);
            t.align              = false;
            t.unalignHead        = false;
            t.unalignTail        = true;
            t.cross4KPage        = p1.cross4KPage;
            t.exceptionVec       = 0;
            t.hasException       = false;
            tail_inject_item[i]  = t;
        }

        if (p1.isVector) {
            uint8_t first_unm = (p1.mask == 0U) ? 0U : static_cast<uint8_t>(__builtin_ctz(p1.mask));
            n2.vecVaddrOffset = static_cast<uint8_t>((p1.vaddr + first_unm - p1.vecBaseVaddr) & 0xFFULL);
        }
        const bool can_feedback   = !p1.isVector && !p1.unalignHead;
        const bool both_tlb_hit   = tlb_hit && s2_unalign_head_tlb_hit[i];
        const bool tail_hit       = both_tlb_hit && (!p1.cross4KPage || uq_rdy);
        const bool feedback_hit   = (p1.unalignTail ? tail_hit : tlb_hit) && !force_replay;
        const bool feedback_valid = can_feedback || force_replay;
        n2.needRSReplay           = feedback_valid && !feedback_hit;

        if (feedback_valid) {
            fb_s2_next_[i].valid      = true;
            fb_s2_next_[i].hit        = feedback_hit;
            fb_s2_next_[i].flushState = tr.ptwBack;
            fb_s2_next_[i].robIdx     = n2.robIdx;
            fb_s2_next_[i].sqIdx      = n2.sqIdx;
            fb_s2_next_[i].lqIdx      = n2.lqIdx;
            fb_s2_next_[i].sourceType = 0;
        }

        if (p1.unalignTail && p1.cross4KPage && both_tlb_hit) {
            io.toUnalignQueue[i].valid  = true;
            io.toUnalignQueue[i].sqIdx  = n2.sqIdx;
            io.toUnalignQueue[i].paddr  = n2.paddr;
            io.toUnalignQueue[i].robIdx = n2.robIdx;
        }

        if (tlb_hit && !p1.isVector && !p1.unalignTail) {
            io.updateLFST[i].valid       = true;
            io.updateLFST[i].robIdx      = n2.robIdx;
            io.updateLFST[i].ssid        = static_cast<uint8_t>(n2.ssid & 0x3FU);
            io.updateLFST[i].storeSetHit = n2.storeSetHit;
        }

        const bool is_cbo = !n2.isVector && LSUOp::isCboAll(n2.fuOpType);
        if (tlb_hit) {
            io.staNuke[i].valid     = true;
            io.staNuke[i].robIdx    = n2.robIdx;
            io.staNuke[i].sqIdx     = n2.sqIdx;
            io.staNuke[i].paddr     = n2.paddr;
            io.staNuke[i].mask      = n2.mask;
            io.staNuke[i].matchLine = is_cbo;
        }
        io.toSqAddr[i].valid         = true;
        io.toSqAddr[i].isVec         = n2.isVector;
        io.toSqAddr[i].robIdx        = n2.robIdx;
        io.toSqAddr[i].uopIdx        = n2.uopIdx;
        io.toSqAddr[i].sqIdx         = n2.sqIdx;
        io.toSqAddr[i].ftqPtr        = n2.ftqPtr;
        io.toSqAddr[i].ftqOffset     = n2.ftqOffset;
        io.toSqAddr[i].isRVC         = n2.isRVC;
        io.toSqAddr[i].fuOpType      = n2.fuOpType;
        io.toSqAddr[i].vaddr         = is_cbo ? (n2.vaddr & ~0xFULL) : n2.vaddr;
        io.toSqAddr[i].paddr         = is_cbo ? (n2.paddr & ~0xFULL) : n2.paddr;
        io.toSqAddr[i].gpaddr        = n2.gpaddr;
        io.toSqAddr[i].size          = is_cbo ? 4 : n2.size;
        io.toSqAddr[i].mask          = n2.mask;
        io.toSqAddr[i].miss          = !feedback_hit;
        io.toSqAddr[i].hasException  = n2.hasException;
        io.toSqAddr[i].exceptionVec  = n2.exceptionVec;
        io.toSqAddr[i].wlineflag     = is_cbo;
        io.toSqAddr[i].isUnalign     = !n2.align;
        io.toSqAddr[i].cross16Byte   = n2.unalignHead || n2.unalignTail;
        io.toSqAddr[i].isLastRequest = !n2.unalignHead;

        s2_next_[i] = n2;
    }

    // 5. Stage 0: Arbitrate (unalignTail > vectorIssue > scalarIssue) -> DTLB Req -> Stage 1
    s1_next_ = {};
    for (size_t i = 0; i < StaCnt; ++i) {
        const bool vec_v        = io.vecstin[i].valid;
        io.vecstin[i].ready     = !tail_inject_valid[i];
        io.stin[i].ready        = !tail_inject_valid[i] && !vec_v;
        io.tlb_req[i]           = {};
        io.dcache[i].req_valid  = false;

        StaPipeItem s0{};
        if (tail_inject_valid[i]) {
            s0 = tail_inject_item[i];
            if (!robNeedFlush(s0.robIdx, redir)) {
                s0.valid           = true;
                s0.isAddrReadyHead = (s0.sqIdx == io.sqAddrReadyPtr);
            } else {
                s0.valid = false;
            }
            io.tlb_req[i].valid       = true;
            io.tlb_req[i].vaddr       = tail_inject_item[i].vaddr;
            io.tlb_req[i].fullva      = tail_inject_item[i].fullva;
            io.tlb_req[i].checkfullva = true;
            io.tlb_req[i].cmd         = MemOpCmd::M_XWR;
            io.tlb_req[i].hyperinst   = LSUOp::isHsv(tail_inject_item[i].fuOpType);
            io.tlb_req[i].robIdx      = tail_inject_item[i].robIdx;
            io.tlb_req[i].memidx_is_st = true;
            io.tlb_req[i].memidx_idx   = tail_inject_item[i].sqIdx.value;
            if (s0.valid) s1_next_[i] = s0;
            continue;
        }

        if (vec_v) {
            const auto &vin = io.vecstin[i];
            io.tlb_req[i].valid       = true;
            io.tlb_req[i].vaddr       = vin.vaddr;
            io.tlb_req[i].fullva      = vin.fullva;
            io.tlb_req[i].checkfullva = true;
            io.tlb_req[i].cmd         = MemOpCmd::M_XWR;
            io.tlb_req[i].hyperinst   = false;
            io.tlb_req[i].robIdx      = vin.robIdx;
            io.tlb_req[i].memidx_is_st = true;
            io.tlb_req[i].memidx_idx   = vin.sqIdx.value;

            if (robNeedFlush(vin.robIdx, redir)) continue;

            bool al = true, c16 = false, c4k = false;
            staAlignCheck(vin.vaddr, vin.size, al, c16, c4k);

            s0.valid           = true;
            s0.isVector        = true;
            s0.robIdx          = vin.robIdx;
            s0.uopIdx          = vin.uopIdx;
            s0.lqIdx           = vin.lqIdx;
            s0.sqIdx           = vin.sqIdx;
            s0.ftqPtr          = vin.ftqPtr;
            s0.ftqOffset       = vin.ftqOffset;
            s0.isRVC           = vin.isRVC;
            s0.fuType          = vin.fuType;
            s0.fuOpType        = vin.fuOpType;
            s0.vpu_vstart      = vin.vpu_vstart;
            s0.vpu_veew        = vin.vpu_veew;
            s0.vecBaseVaddr    = vin.vecBaseVaddr;
            s0.elemIdx         = vin.elemIdx;
            s0.mbIndex         = vin.mbIndex;
            s0.usSecondInv     = vin.usSecondInv;
            s0.exceptionVec    = vin.exceptionVec;
            s0.hasException    = (vin.exceptionVec != 0U);
            s0.vaddr           = vin.vaddr;
            s0.fullva          = vin.fullva;
            s0.size            = vin.size;
            s0.mask            = vin.mask;
            s0.align           = al;
            s0.unalignHead     = c16;
            s0.unalignTail     = false;
            s0.cross4KPage     = c4k;
            s0.isAddrReadyHead = (vin.sqIdx == io.sqAddrReadyPtr);

            s1_next_[i] = s0;
            continue;
        }

        const auto &in = io.stin[i];
        bool is_amo = ((in.fuType & MemFuTypeOH::MOU) != 0);
        if (!in.valid || is_amo) continue;

        uint64_t va = in.src0 + static_cast<uint64_t>((static_cast<int64_t>(in.imm << 52)) >> 52);
        uint8_t  sz = staSize(in.fuOpType);
        bool is_cbo    = LSUOp::isCboAll(in.fuOpType);
        bool is_cbo_nz = LSUOp::isCbo(in.fuOpType) && !LSUOp::isCboZero(in.fuOpType);

        io.tlb_req[i].valid       = true;
        io.tlb_req[i].vaddr       = va & ((1ULL << 50) - 1ULL);
        io.tlb_req[i].fullva      = va;
        io.tlb_req[i].checkfullva = true;
        io.tlb_req[i].cmd         = is_cbo_nz ? MemOpCmd::M_XRD : MemOpCmd::M_XWR;
        io.tlb_req[i].hyperinst   = LSUOp::isHsv(in.fuOpType);
        io.tlb_req[i].robIdx      = in.robIdx;
        io.tlb_req[i].memidx_is_st = true;
        io.tlb_req[i].memidx_idx   = in.sqIdx.value;

        if (robNeedFlush(in.robIdx, redir)) continue;

        bool al = true, c16 = false, c4k = false;
        staAlignCheck(va, sz, al, c16, c4k);

        s0.valid           = true;
        s0.robIdx          = in.robIdx;
        s0.uopIdx          = in.uopIdx;
        s0.lqIdx           = in.lqIdx;
        s0.sqIdx           = in.sqIdx;
        s0.ftqPtr          = in.ftqPtr;
        s0.ftqOffset       = in.ftqOffset;
        s0.ssid            = in.ssid;
        s0.storeSetHit     = in.storeSetHit;
        s0.isRVC           = in.isRVC;
        s0.fuType          = in.fuType;
        s0.fuOpType        = in.fuOpType;
        s0.vaddr           = va & ((1ULL << 50) - 1ULL);
        s0.fullva          = va;
        s0.size            = sz;
        s0.mask            = is_cbo ? 0xFFFFU : staMask16(va, sz);
        s0.align           = is_cbo ? true : al;
        s0.unalignHead     = is_cbo ? false : c16;
        s0.unalignTail     = false;
        s0.cross4KPage     = is_cbo ? false : c4k;
        s0.isAddrReadyHead = (in.sqIdx == io.sqAddrReadyPtr);

        s1_next_[i] = s0;
    }
}

void StoreUnits::posedge() {
    if (in_reset_) return;
    s1_        = s1_next_;
    s2_        = s2_next_;
    s3_        = s3_next_;
    s4_concat_ = s4_concat_next_;
    s4_        = s4_next_;
    fb_s2_reg_ = fb_s2_next_;
    sq_stout_latch_.posedge();
}

bool StoreUnits::issueStoreAddr(size_t pipe_idx, const StoreAddrReq& /*req*/) {
    return pipe_idx < StaCnt;
}

} // namespace gem5::kmhv3
