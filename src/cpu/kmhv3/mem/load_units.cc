#include "cpu/kmhv3/mem/load_units.hh"
#include <cstring>

namespace gem5::kmhv3 {

namespace {

inline uint8_t lduSize(uint16_t op) {
    return static_cast<uint8_t>(op & 0x3U);
}

inline uint32_t genVWmask32(uint64_t vaddr, uint8_t sz) {
    uint8_t nb = (sz >= 4U) ? 16U : static_cast<uint8_t>(1U << (sz & 0x3U));
    uint32_t bm = (nb >= 16U) ? 0xFFFFU : ((1U << nb) - 1U);
    return bm << (vaddr & 0xFULL);
}

inline uint16_t lduMask16(uint64_t vaddr, uint8_t sz) {
    return static_cast<uint16_t>(genVWmask32(vaddr, sz) & 0xFFFFU);
}

// NewLoadUnit.scala:315-340 alignCheck(bankOffset, size)
inline void lduAlignCheck(uint64_t vaddr, uint8_t sz, bool &align, bool &crossWordInsideBank, bool &crossBank) {
    uint8_t boff = static_cast<uint8_t>(vaddr & 0xFULL);
    switch (sz & 0x7U) {
        case 0: align = true; break;
        case 1: align = ((boff & 0x1U) == 0); break;
        case 2: align = ((boff & 0x3U) == 0); break;
        case 3: align = ((boff & 0x7U) == 0); break;
        default: align = (boff == 0); break;
    }
    uint8_t span = (sz >= 4U) ? 15U : static_cast<uint8_t>((1U << (sz & 0x3U)) - 1U);
    uint8_t upb  = static_cast<uint8_t>(boff + span);
    crossBank    = (upb >= 16U);
    crossWordInsideBank = !crossBank && ((boff & 0x8U) == 0U) && ((upb & 0x8U) != 0U);
}

inline __uint128_t packLane16To128(const std::array<uint8_t, 16> &lane) {
    uint64_t lo = 0, hi = 0;
    std::memcpy(&lo, &lane[0], 8);
    std::memcpy(&hi, &lane[8], 8);
    return (static_cast<__uint128_t>(hi) << 64) | static_cast<__uint128_t>(lo);
}

inline uint64_t formatLoadRdata(uint16_t fuOpType, bool fpWen, uint64_t raw64) {
    if (fuOpType == LSUOp::LBU || fuOpType == LSUOp::HLVBU) {
        return raw64 & 0xFFULL;
    }
    if (fuOpType == LSUOp::LHU || fuOpType == LSUOp::HLVHU || fuOpType == LSUOp::HLVXHU) {
        return raw64 & 0xFFFFULL;
    }
    if (fuOpType == LSUOp::LWU || fuOpType == LSUOp::HLVWU || fuOpType == LSUOp::HLVXWU) {
        return raw64 & 0xFFFFFFFFULL;
    }
    if (fuOpType == LSUOp::LD || fuOpType == LSUOp::HLVD) {
        return raw64;
    }
    if (fuOpType == LSUOp::LB || fuOpType == LSUOp::HLVB) {
        return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(raw64 & 0xFFULL)));
    }
    if ((fuOpType == LSUOp::LH && !fpWen) || fuOpType == LSUOp::HLVH) {
        return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(raw64 & 0xFFFFULL)));
    }
    if ((fuOpType == LSUOp::LW && !fpWen) || fuOpType == LSUOp::HLVW) {
        return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(raw64 & 0xFFFFFFFFULL)));
    }
    if (fuOpType == LSUOp::LH && fpWen) {
        return 0xFFFFFFFFFFFF0000ULL | (raw64 & 0xFFFFULL);
    }
    if (fuOpType == LSUOp::LW && fpWen) {
        return 0xFFFFFFFF00000000ULL | (raw64 & 0xFFFFFFFFULL);
    }
    return raw64;
}

} // namespace

LoadUnits::LoadUnits() {
    reset(true);
    reset(false);
}

void LoadUnits::reset(bool rst) {
    in_reset_ = rst;
    if (rst) {
        legacy_resps_ = {};
        s1_ = {}; s1_next_ = {};
        s2_ = {}; s2_next_ = {};
        s3_ = {}; s3_next_ = {};
        s4_ = {}; s4_next_ = {};
        dp_s4_shift_head_.fill(0);       dp_s4_shift_head_next_.fill(0);
        dp_head_bank_off_.fill(0);       dp_head_bank_off_next_.fill(0);
        dp_s3_head_bank_off_.fill(0);    dp_s3_head_bank_off_next_.fill(0);
        dp_s2_unalign_tail_.fill(false); dp_s2_unalign_tail_next_.fill(false);
        dp_s3_unalign_tail_.fill(false); dp_s3_unalign_tail_next_.fill(false);
        redir_d1_ = {}; redir_d1_next_ = {};
        redir_d2_ = {}; redir_d2_next_ = {};
        rr_bc_arb_.reset();
        pf_train_s3_reg_ = {}; pf_train_s3_next_ = {};
        io = IO{};
    }
}

void LoadUnits::evalComb() {
    if (in_reset_) return;

    const auto &redir = io.redirect;
    redir_d1_next_ = redir;
    redir_d2_next_ = redir_d1_;

    dp_s4_shift_head_next_    = dp_s4_shift_head_;
    dp_head_bank_off_next_    = dp_head_bank_off_;
    dp_s3_head_bank_off_next_ = dp_s3_head_bank_off_;
    dp_s2_unalign_tail_next_  = dp_s2_unalign_tail_;
    dp_s3_unalign_tail_next_  = dp_s3_unalign_tail_;
    pf_train_s3_next_         = pf_train_s3_reg_;
    io.prefetchTrain          = pf_train_s3_reg_;
    io.prefetchTrainHintS1.fill(false);
    io.prefetchTrainHintS2.fill(false);

    // ========================================================================
    // 1. Stage 3 & Stage 4: Unalign Concat, FastReplay, Writeback, Cancel, lqWrite
    // ========================================================================
    s4_next_ = {};
    std::array<bool, LduCnt> fast_replay_valid{};
    std::array<PipeItem, LduCnt> fast_replay_item{};

    for (size_t w = 0; w < LduCnt; ++w) {
        const auto &p3 = s3_[w];
        const auto &h4 = s4_[w];
        const bool h4_valid = h4.valid;
        const bool s2_tail_valid = s2_[w].valid && (s2_[w].entrance == SrcEntrance::UnalignTail);
        const bool end_pipe = !(p3.unalignHead && s2_tail_valid);
        const bool s3_kill  = robNeedFlush(p3.robIdx, redir);

        io.ld1Cancel[w] = false;
        io.ld2Cancel[w] = false;
        io.ldout[w]     = {};
        io.vecldout[w]  = {};
        io.lq_write[w]  = {};
        io.rollback[w]  = {};
        io.excp_info[w] = {};
        io.ld_viol_query[w].s3_revoke_last      = false;
        io.ld_viol_query[w].s3_revoke_last_last = false;

        // LoadUnitDataPath S3 shift & S4 head shift (NewLoadUnit.scala:1886-1906)
        __uint128_t s3_data128 = packLane16To128(p3.s3_lane16);
        __uint128_t s3_shift_head = s3_data128 >> (static_cast<unsigned>(p3.bankOffset & 0xFU) * 8U);
        uint8_t h_off = dp_s3_head_bank_off_[w] & 0xFU;
        __uint128_t s3_shift_tail = (h_off >= 9U && h_off <= 15U)
            ? (s3_data128 << (static_cast<unsigned>(16U - h_off) * 8U))
            : static_cast<__uint128_t>(0);
        if (p3.valid) {
            dp_s4_shift_head_next_[w] = s3_shift_head;
        }
        __uint128_t s3_shift_data = dp_s3_unalign_tail_[w]
            ? (dp_s4_shift_head_[w] | s3_shift_tail)
            : s3_shift_head;
        uint64_t merged_rdata = formatLoadRdata(p3.fuOpType, p3.fpWen, static_cast<uint64_t>(s3_shift_data));

        if (!p3.valid) continue;

        const bool s3_exc        = p3.hasException;
        const bool s3_should_wk  = p3.shouldWakeup;
        const bool s3_should_wb  = p3.shouldWriteback;
        const bool s3_match_inv  = p3.matchInvalid && !s3_exc;
        const bool s3_rar_viol   = p3.rarViolation && io.ldld_vio_check_enable && !s3_exc;

        const bool should_wakeup = s3_should_wk && (!h4_valid || h4.shouldWakeup);
        const bool should_wb     = h4_valid
            ? (h4.headAlwaysWriteback || (h4.writebackDependOnTail && s3_should_wb))
            : s3_should_wb;

        // NewLoadUnit.scala:1469: For unalign head (endPipe = 0), always cancel; scalar only when endPipe
        io.ld2Cancel[w] = !end_pipe || (!should_wakeup && !p3.isPrefetch && !p3.isVector);

        // RAR / RAW revoke (NewLoadUnit.scala:1441-1448)
        const bool s3_revoke = s3_exc || (p3.cause != 0);
        const bool h4_revoke = h4.hasException || (h4.cause != 0);
        io.ld_viol_query[w].s3_revoke_last      = s3_revoke || (h4_valid && h4_revoke);
        io.ld_viol_query[w].s3_revoke_last_last = h4_valid && !h4_revoke && s3_revoke;

        const bool s1_tail_inject_valid = s1_[w].valid && s1_[w].unalignHead;
        const bool fast_can_accept = io.dcache[w].req_ready && !s1_tail_inject_valid &&
                                     !(io.replay_in[w].valid && io.replay_in[w].hiPrio);
        const bool allow_bc_fast   = !p3.rrBcCandidate || p3.rrBcGrant;
        const bool do_fast_rep     = !s3_kill && p3.shouldFastReplay && allow_bc_fast && fast_can_accept;
        if (do_fast_rep) {
            fast_replay_valid[w] = true;
            fast_replay_item[w]  = p3;
        }

        // Advance unalignHead into S4 when !end_pipe (NewLoadUnit.scala:1660-1680)
        if (!s3_kill && !end_pipe) {
            PipeItem n4              = p3;
            n4.hasException          = s3_exc;
            n4.matchInvalid          = s3_match_inv;
            n4.shouldWakeup          = s3_should_wk;
            n4.shouldWriteback       = s3_should_wb;
            n4.headAlwaysWriteback   = s3_exc || s3_match_inv;
            n4.writebackDependOnTail = s3_should_wb && !s3_exc && !s3_match_inv;
            n4.shouldRarViolation    = s3_rar_viol;
            s4_next_[w]              = n4;
            continue;
        }

        // Combined S3 (or S4 head + S3 tail) metadata (NewLoadUnit.scala:1375-1405)
        const uint64_t wb_vaddr  = h4_valid ? h4.vaddr : p3.vaddr;
        const uint64_t wb_paddr  = h4_valid ? h4.paddr : p3.paddr;
        const uint16_t wb_mask   = h4_valid ? h4.mask  : p3.mask;
        const bool h4_take_exc   = h4_valid && h4.hasException;
        const bool wb_has_exc    = h4_take_exc || s3_exc;
        const uint32_t wb_excvec = h4_take_exc ? h4.exceptionVec : p3.exceptionVec;
        const uint64_t exc_fva   = h4_take_exc ? h4.fullva : p3.fullva;
        const uint64_t exc_gpa   = h4_take_exc ? h4.gpaddr : p3.gpaddr;
        const bool exc_vs_nl     = h4_take_exc ? h4.isForVSnonLeafPTE : p3.isForVSnonLeafPTE;
        const bool exc_va_ext    = h4_take_exc ? h4.vaNeedExt : p3.vaNeedExt;

        const bool ldout_valid = should_wb && !p3.isVector && end_pipe;
        if (ldout_valid) {
            bool is_mmio_rep = p3.uncacheReplay && !p3.ncReplay;
            io.ldout[w].toRob_valid  = true;
            io.ldout[w].robIdx       = p3.robIdx;
            io.ldout[w].lqIdx        = p3.lqIdx;
            io.ldout[w].exceptionVec = wb_excvec;
            io.ldout[w].isMMIO       = is_mmio_rep;
            io.ldout[w].isNCIO       = p3.ncReplay && p3.pmp_mmio;
            io.ldout[w].isRVC        = p3.isRVC;
            io.ldout[w].paddr        = wb_paddr & 0xFFFFFFFFFFFFULL;
            io.ldout[w].vaddr        = wb_vaddr & ((1ULL << 50) - 1ULL);

            if (!is_mmio_rep) {
                io.excp_info[w].valid             = true;
                io.excp_info[w].robIdx            = p3.robIdx;
                io.excp_info[w].uopIdx            = 0;
                io.excp_info[w].exceptionVec      = wb_excvec;
                io.excp_info[w].vaddr             = exc_fva;
                io.excp_info[w].gpaddr            = exc_gpa;
                io.excp_info[w].isForVSnonLeafPTE = exc_vs_nl;
                io.excp_info[w].vaNeedExt         = exc_va_ext;
                io.excp_info[w].isHyper           = p3.isHyper;
            }
        }
        if (should_wakeup && end_pipe && p3.rfWen) {
            io.ldout[w].toIntRf_valid = true;
            io.ldout[w].int_pdest     = p3.pdest;
            io.ldout[w].int_data      = merged_rdata;
        }
        if (should_wakeup && end_pipe && p3.fpWen) {
            io.ldout[w].toFpRf_valid = true;
            io.ldout[w].fp_pdest     = p3.pdest;
            io.ldout[w].fp_data      = merged_rdata;
        }

        // NewLoadUnit.scala:1617-1640 Writeback to VLMergeBuffer
        if (!s3_kill && should_wb && p3.isVector && end_pipe) {
            const bool should_rep = (p3.cause != 0) || p3.shouldFastReplay;
            auto &vo = io.vecldout[w];
            vo.valid             = true;
            vo.mBIndex           = p3.mbIndex;
            vo.hit               = !should_rep || true;
            vo.isvec             = true;
            vo.flushState        = false;
            vo.sourceType        = 0;
            vo.trigger           = 0xFU;
            vo.nc                = false;
            vo.mmio              = false;
            vo.exceptionVec      = wb_excvec;
            vo.hasException      = wb_has_exc;
            vo.vaddr             = exc_fva;
            vo.vaNeedExt         = exc_va_ext;
            vo.gpaddr            = exc_gpa;
            vo.isForVSnonLeafPTE = exc_vs_nl;
            vo.vstart            = p3.vpu_vstart;
            vo.vecTriggerMask    = 0;
            vo.elemIdx           = p3.elemIdx;
            vo.mask              = p3.mask;
            vo.alignedType       = p3.size;
            vo.reg_offset        = p3.regOffset;
            vo.elemIdxInsideVd   = p3.elemIdxInsideVd;
            vo.vecdata           = s3_shift_data;
        }

        const bool rar_viol  = s3_rar_viol || (h4_valid && h4.shouldRarViolation);
        const bool match_inv = s3_match_inv || (h4_valid && h4.matchInvalid);
        if (!s3_kill && end_pipe && (rar_viol || match_inv)) {
            io.rollback[w].valid     = true;
            io.rollback[w].robIdx    = p3.robIdx;
            io.rollback[w].ftqIdx    = p3.ftqPtr;
            io.rollback[w].ftqOffset = p3.ftqOffset;
            io.rollback[w].isRVC     = p3.isRVC;
            io.rollback[w].level     = match_inv ? 1 : 0;
        }

        if (!s3_kill && !do_fast_rep && end_pipe) {
            const bool h4_should_rep = (h4.cause != 0);
            const uint16_t lq_cause  = (h4_valid && h4_should_rep) ? h4.cause : p3.cause;
            const uint16_t cause_oh  = static_cast<uint16_t>(lq_cause & (~lq_cause + 1U));
            const bool h4_cmiss      = ((h4.cause & (1U << LoadReplayCause::C_DM)) != 0);

            auto &lw = io.lq_write[w];
            lw.valid               = true;
            lw.robIdx              = p3.robIdx;
            lw.uopIdx              = p3.uopIdx;
            lw.lqIdx               = p3.lqIdx;
            lw.sqIdx               = p3.sqIdx;
            lw.ftqPtr              = p3.ftqPtr;
            lw.ftqOffset           = p3.ftqOffset;
            lw.fuType              = p3.fuType;
            lw.fuOpType            = p3.fuOpType;
            lw.pdest               = p3.pdest;
            lw.rfWen               = p3.rfWen;
            lw.fpWen               = p3.fpWen;
            lw.vecWen              = p3.vecWen;
            lw.v0Wen               = p3.v0Wen;
            lw.vlWen               = p3.vlWen;
            lw.loadWaitBit         = p3.loadWaitBit;
            lw.loadWaitStrict      = p3.loadWaitStrict;
            lw.waitForRobIdx       = p3.waitForRobIdx;
            lw.ssid                = p3.ssid;
            lw.storeSetHit         = p3.storeSetHit;
            lw.isRVC               = p3.isRVC;
            lw.exceptionVec        = wb_excvec;
            lw.vaddr               = wb_vaddr & ((1ULL << 50) - 1ULL);
            lw.fullva              = exc_fva;
            lw.paddr               = wb_paddr;
            lw.gpaddr              = exc_gpa;
            lw.mask                = wb_mask;
            lw.isvec               = p3.isVector;
            lw.is128bit            = (p3.size == 4);
            lw.elemIdx             = p3.elemIdx;
            lw.alignedType         = p3.size;
            lw.mbIndex             = p3.mbIndex;
            lw.reg_offset          = p3.regOffset;
            lw.elemIdxInsideVd     = p3.elemIdxInsideVd;
            lw.usSecondInv         = p3.usSecondInv;
            lw.vecActive           = p3.vecActive;
            lw.vpu_vstart          = p3.vpu_vstart;
            lw.vpu_veew            = p3.vpu_veew;
            lw.isLoadReplay        = p3.isLoadReplay || (h4_valid && h4.isLoadReplay);
            lw.schedIndex          = p3.schedIndex;
            lw.hasException        = wb_has_exc;
            lw.handledByMSHR       = (h4_valid && h4_cmiss) ? h4.handledByMSHR : p3.handledByMSHR;
            lw.rep_need_rep        = (lq_cause != 0);
            lw.rep_cause           = cause_oh;
            lw.rep_mmioOrNc        = ((cause_oh & (1U << LoadReplayCause::C_UNCACHE)) != 0);
            lw.rep_nonCacheable    = p3.nc || p3.ncReplay;
            lw.memBackTypeMM       = !p3.pmp_mmio;
            lw.rep_mshr_id         = (h4_valid && h4_cmiss) ? h4.mshrId : p3.mshrId;
            lw.rep_tlb_id          = p3.tlbId;
            lw.rep_tlb_full        = p3.tlbFull;
            lw.rep_data_inv_sq_idx = p3.dataInvSqIdx;
            lw.rep_addr_inv_sq_idx = p3.addrInvSqIdx;
            lw.updateAddrValid     = ldout_valid;
        }
    }

    // ========================================================================
    // 2. Stage 2: PMP, DCache Resp, Forwarding Merge, Replay Cause, RAR/RAW
    // ========================================================================
    s3_next_ = {};
    for (size_t w = 0; w < LduCnt; ++w) {
        const auto &p2 = s2_[w];
        bool s2_kill = robNeedFlush(p2.robIdx, redir);

        io.dcache[w].s2_kill     = s2_kill || p2.tlbMiss || p2.hasException;
        io.dcache[w].s2_pc_valid = false;
        io.dcache[w].s2_pc       = 0;

        auto &vq = io.ld_viol_query[w];
        vq.s2_kill       = s2_kill;
        vq.s2_valid      = false;
        vq.s2_is_nc      = false;
        vq.s2_data_valid = false;

        if (p2.valid && !s2_kill) {
            uint8_t boff = static_cast<uint8_t>(p2.paddr & 0xFULL);
            dp_s3_unalign_tail_next_[w]  = dp_s2_unalign_tail_[w];
            dp_s3_head_bank_off_next_[w] = dp_head_bank_off_[w];
            dp_s2_unalign_tail_next_[w]  = p2.unalignHead;
            if (p2.unalignHead) {
                dp_head_bank_off_next_[w] = boff;
            }
        } else {
            dp_s2_unalign_tail_next_[w] = false;
        }

        {
            bool pf_exc = p2.hasException;
            bool pf_mmio = p2.mmio;
            if (p2.valid && !p2.tlbMiss && !p2.hasException && !p2.uncacheReplay && (p2.entrance != SrcEntrance::FastReplay)) {
                const auto &pmp = io.pmp_resp[w];
                bool pmp_af = pmp.ld || (LSUOp::isHlvx(p2.fuOpType) && pmp.instr);
                if (pmp_af) {
                    pf_exc = true;
                } else {
                    pf_mmio = pmp.mmio && !p2.nc;
                    if (!p2.align && (pf_mmio || (p2.nc && !p2.isPrefetch))) pf_exc = true;
                }
            }
            // NewLoadUnit.scala:621,728-731,929,963-975,1197:
            // tlbHit = TlbAccessResult.isHit(tlbAccessResult) -> false when noQuery (FastReplay / uncacheReplay / swInstrPrefetch / hwPrefetch)
            for (int ch = 0; ch < 2; ++ch) {
                if (io.forward_D[w][ch].s2_valid && (io.forward_D[w][ch].s2_denied || io.forward_D[w][ch].s2_corrupt))
                    pf_exc = true;
            }
            if (io.forward_mshr[w].s2_valid && (io.forward_mshr[w].s2_denied || io.forward_mshr[w].s2_corrupt))
                pf_exc = true;
            if (p2.uncacheReplay && io.unc_bypass[w].s2_nderr)
                pf_exc = true;
            const bool pf_tlb_hit = !p2.tlbMiss && (p2.entrance != SrcEntrance::FastReplay) &&
                                    !p2.uncacheReplay && !p2.isSwInstrPrefetch &&
                                    !(p2.isPrefetch && !p2.isFirstIssue);
            const bool pf_unc = pf_tlb_hit && (pf_mmio || p2.nc);
            const bool pf_s2_v = p2.valid && pf_tlb_hit && !p2.isVector &&
                                 !pf_exc && !pf_unc && !p2.uncacheReplay && p2.isFirstIssue;
            io.prefetchTrainHintS2[w] = pf_s2_v;
            pf_train_s3_next_[w].valid = pf_s2_v;
            if (pf_s2_v) {
                pf_train_s3_next_[w].robIdx       = p2.robIdx;
                pf_train_s3_next_[w].vaddr        = p2.vaddr;
                pf_train_s3_next_[w].paddr        = p2.paddr;
                pf_train_s3_next_[w].miss         = io.dcache[w].resp_bits.miss;
                pf_train_s3_next_[w].metaSource   = io.dcache[w].resp_bits.meta_prefetch;
                pf_train_s3_next_[w].isFirstIssue = p2.isFirstIssue;
                pf_train_s3_next_[w].isHwPrefetch = p2.isPrefetch && !p2.isFirstIssue;
            }
        }

        if (!p2.valid || s2_kill) continue;

        PipeItem n3 = p2;
        n3.tlbId      = io.tlb_hint_id[w];
        n3.tlbFull    = io.tlb_hint_full[w];
        n3.bankOffset = static_cast<uint8_t>(n3.paddr & 0xFULL);
        if (n3.isVector && !n3.isLoadReplay && (n3.entrance != SrcEntrance::FastReplay)) {
            n3.vpu_vstart = static_cast<uint8_t>(n3.vecVaddrOffset >> (n3.vpu_veew & 0x3U));
        }

        const bool is_unalign_head = n3.unalignHead;
        const bool is_unalign_tail = (n3.entrance == SrcEntrance::UnalignTail);
        const bool is_unalign      = is_unalign_head || is_unalign_tail;
        const bool is_fast_rep     = (n3.entrance == SrcEntrance::FastReplay);

        n3.pmp_mmio = io.pmp_resp[w].mmio;
        if (!n3.tlbMiss && !n3.hasException && !n3.uncacheReplay && !is_fast_rep) {
            const auto &pmp = io.pmp_resp[w];
            bool pmp_af = pmp.ld || (LSUOp::isHlvx(n3.fuOpType) && pmp.instr);
            if (pmp_af) {
                n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
                n3.hasException  = true;
            } else {
                n3.mmio          = pmp.mmio && !n3.nc;
                n3.memBackTypeMM = !pmp.mmio;
                if (n3.isVector && (n3.mmio || n3.nc)) {
                    n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
                    n3.hasException  = true;
                }
                if (!n3.align) {
                    if (n3.mmio) {
                        n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
                        n3.hasException  = true;
                    } else if (n3.nc && !n3.isPrefetch && !n3.isVector) {
                        n3.exceptionVec |= (1U << ExcpIdx::loadAddrMisaligned);
                        n3.hasException  = true;
                    }
                }
            }
        }
        if (n3.mmio || n3.nc || n3.hasException || n3.uncacheReplay) {
            io.dcache[w].s2_kill = true;
        }

        std::array<uint8_t, 16> lane16{};
        if (n3.uncacheReplay && io.unc_bypass[w].s2_nderr) {
            n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
            n3.hasException  = true;
        }
        {
            if (n3.uncacheReplay) {
                std::memcpy(&lane16[0], &io.unc_bypass[w].s2_data, 8);
                std::memcpy(&lane16[8], &io.unc_bypass[w].s2_data, 8);
            } else {
                std::memcpy(&lane16[0], &io.dcache[w].resp_bits.data_lo, 8);
                std::memcpy(&lane16[8], &io.dcache[w].resp_bits.data_hi, 8);
            }

            for (int ch = 0; ch < 2; ++ch) {
                if (io.forward_D[w][ch].s2_valid) {
                    if (io.forward_D[w][ch].s2_denied) {
                        n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
                        n3.hasException  = true;
                    }
                    for (int b = 0; b < 16; ++b) {
                        if (io.forward_D[w][ch].s2_forwardMask & (1U << b))
                            lane16[b] = io.forward_D[w][ch].s2_forwardData[b];
                    }
                }
            }
            if (io.forward_mshr[w].s2_valid) {
                if (io.forward_mshr[w].s2_denied) {
                    n3.exceptionVec |= (1U << ExcpIdx::loadAccessFault);
                    n3.hasException  = true;
                }
                for (int b = 0; b < 16; ++b) {
                    if (io.forward_mshr[w].s2_forwardMask & (1U << b))
                        lane16[b] = io.forward_mshr[w].s2_forwardData[b];
                }
            }
            uint16_t mshr_fwd_mask = io.forward_mshr[w].s2_valid ? io.forward_mshr[w].s2_forwardMask : 0U;
            if (!io.forward_mshr[w].s2_valid && io.forward_mshrStData[w].s2_valid) {
                uint16_t m = io.forward_mshrStData[w].s2_forwardMask;
                mshr_fwd_mask |= m;
                for (int b = 0; b < 16; ++b) if (m & (1U << b)) lane16[b] = io.forward_mshrStData[w].s2_forwardData[b];
            }
            uint16_t stlf_mask = 0;
            if (io.sbuf_fwd_s2[w].valid) {
                uint16_t m = io.sbuf_fwd_s2[w].forwardMask;
                stlf_mask |= m;
                for (int b = 0; b < 16; ++b) if (m & (1U << b)) lane16[b] = io.sbuf_fwd_s2[w].forwardData[b];
            }
            if (n3.ncReplay && io.unc_fwd_s2[w].valid) {
                uint16_t m = io.unc_fwd_s2[w].forwardMask;
                stlf_mask |= m;
                for (int b = 0; b < 16; ++b) if (m & (1U << b)) lane16[b] = io.unc_fwd_s2[w].forwardData[b];
            }
            if (io.sq_fwd[w].s2_valid) {
                uint16_t m = io.sq_fwd[w].s2_forwardMask;
                stlf_mask |= m;
                for (int b = 0; b < 16; ++b) if (m & (1U << b)) lane16[b] = io.sq_fwd[w].s2_forwardData[b];
            }

            n3.s3_lane16    = lane16;
            n3.dataInvSqIdx = io.sq_fwd[w].s2_dataInvalid_sqIdx;
            n3.addrInvSqIdx = io.sq_fwd[w].s2_addrInvalid_sqIdx;

            bool dcache_full_fwd = (((~mshr_fwd_mask) & n3.mask) == 0) ||
                                   io.forward_D[w][0].s2_valid || io.forward_D[w][1].s2_valid;
            bool store_full_fwd  = (((~stlf_mask) & n3.mask) == 0) && !io.sq_fwd[w].s2_dataInvalid_valid;
            bool full_fwd        = store_full_fwd || dcache_full_fwd;
            bool is_uncache      = !n3.uncacheReplay && (n3.mmio || n3.nc);
            bool need_dcache     = !full_fwd && !is_uncache && !n3.uncacheReplay;

            uint16_t cause = 0;
            bool prev_stage_nuke = (p2.cause & (1U << LoadReplayCause::C_NK)) != 0;
            bool nuke = prev_stage_nuke;
            bool fast_nuke_first = p2.fastReplayNukeFirst;
            for (int s = 0; s < 2; ++s) {
                if (io.sta_nuke[s].valid) {
                    if (n3.storeSetHit && io.sta_nuke[s].robIdx == n3.waitForRobIdx) {
                        fast_nuke_first = true;
                    }
                    const bool paddr_match = io.sta_nuke[s].matchLine
                        ? ((io.sta_nuke[s].paddr >> 6) == (n3.paddr >> 6))
                        : ((io.sta_nuke[s].paddr >> 4) == (n3.paddr >> 4));
                    if (!n3.tlbMiss && io.sta_nuke[s].robIdx < n3.robIdx &&
                        paddr_match &&
                        ((io.sta_nuke[s].mask & n3.mask) != 0)) {
                        nuke = true;
                    }
                }
            }

            const bool is_mmio_replay = n3.uncacheReplay && !n3.ncReplay;
            const bool trouble_maker  = !n3.isPrefetch && !n3.hasException && !is_mmio_replay;
            const auto &dc            = io.dcache[w];

            if (trouble_maker) {
                if (n3.uncacheReplay) {
                    if (n3.ncReplay && (io.sq_fwd[w].s2_dataInvalid_valid || io.sq_fwd[w].s2_forwardInvalid || nuke))
                        cause |= (1U << LoadReplayCause::C_UNCACHE);
                } else if (is_uncache && !n3.tlbMiss) {
                    cause |= (1U << LoadReplayCause::C_UNCACHE);
                }
                if (io.sq_fwd[w].s2_forwardInvalid) {
                    cause |= (1U << LoadReplayCause::C_SMF);
                }
                if (n3.storeSetHit && io.sq_fwd[w].s2_addrInvalid_valid) {
                    cause |= (1U << LoadReplayCause::C_MA);
                }
                if (n3.tlbMiss) {
                    cause |= (1U << LoadReplayCause::C_TM);
                }
                if (io.sq_fwd[w].s2_dataInvalid_valid) {
                    cause |= (1U << LoadReplayCause::C_FF);
                }
                if (need_dcache && !n3.tlbMiss) {
                    if (dc.s2_mq_nack)       cause |= (1U << LoadReplayCause::C_DR);
                    if (dc.resp_bits.miss)   cause |= (1U << LoadReplayCause::C_DM);
                    if (dc.s2_bank_conflict) cause |= (1U << LoadReplayCause::C_BC);
                    n3.mshrId        = dc.resp_bits.mshr_id;
                    n3.handledByMSHR = dc.resp_bits.handled;
                }
                if (is_unalign_head && p2.shouldFastReplay) {
                    cause |= (1U << LoadReplayCause::C_BC);
                }
                if (nuke) {
                    cause |= (1U << LoadReplayCause::C_NK);
                }
            }

            // NewLoadUnit.scala:1068, 1189-1192: nukeQueryReqValid = troubleMaker && !prevStageNuke
            // (issued even on tlbMiss / isUncache and revoked in S3 via s3Revoke!)
            if (trouble_maker && !prev_stage_nuke) {
                vq.s2_valid      = true;
                vq.s2_is_nc      = n3.ncReplay;
                vq.s2_data_valid = full_fwd || n3.ncReplay ||
                                   (need_dcache && !dc.resp_bits.miss && !dc.s2_bank_conflict);
                if (vq.s2_rar_nack) {
                    cause |= (1U << LoadReplayCause::C_RAR);
                    if (n3.ncReplay) cause |= (1U << LoadReplayCause::C_UNCACHE);
                }
                if (vq.s2_raw_nack) {
                    cause |= (1U << LoadReplayCause::C_RAW);
                    if (n3.ncReplay) cause |= (1U << LoadReplayCause::C_UNCACHE);
                }
            }

            bool match_inv = trouble_maker && !n3.tlbMiss && !is_uncache &&
                             (io.sq_fwd[w].s2_matchInvalid || io.sbuf_fwd_s2[w].matchInvalid ||
                              (n3.ncReplay && io.unc_fwd_s2[w].matchInvalid));
            n3.matchInvalid = match_inv;
            n3.rarViolation = vq.s2_ld_ld_viol;

            if (is_mmio_replay) {
                cause = 0;
            }

            const bool should_replay = (cause != 0) || p2.shouldFastReplay;
            n3.cause           = cause;
            n3.shouldWakeup    = !should_replay && !is_uncache && !n3.hasException && !n3.isPrefetch;
            n3.shouldWriteback = n3.shouldWakeup || n3.hasException || match_inv || n3.isPrefetch;

            uint16_t nk_patched_cause = cause;
            if (fast_nuke_first) {
                nk_patched_cause &= static_cast<uint16_t>(~(1U << LoadReplayCause::C_MA));
            }
            bool fast_dr = ((cause & (1U << LoadReplayCause::C_DR)) != 0) &&
                           ((cause & ((1U << LoadReplayCause::C_DR) - 1U)) == 0);
            bool fast_bc = ((cause & (1U << LoadReplayCause::C_BC)) != 0) &&
                           ((cause & ((1U << LoadReplayCause::C_BC) - 1U)) == 0);
            bool fast_nk = ((cause & (1U << LoadReplayCause::C_NK)) != 0) &&
                           ((nk_patched_cause & ((1U << LoadReplayCause::C_RAR) - 1U)) == 0);
            bool fast_rep = !is_fast_rep && (fast_dr || fast_bc || fast_nk) &&
                            !is_unalign && !n3.tlbMiss && !n3.hasException;
            n3.shouldFastReplay = p2.shouldFastReplay || fast_rep;
            n3.rrBcCandidate    = fast_rep && fast_bc && io.dcache[w].resp_bits.rr_bank_conflict;
        }

        if (n3.uncacheReplay && !io.unc_bypass[w].s2_valid) {
            n3.cause           = (1U << LoadReplayCause::C_NK);
            n3.shouldWakeup    = false;
            n3.shouldWriteback = false;
        }

        s3_next_[w] = n3;
    }

    // Global S2 rrBankConflictFastReplay RRArbiterInit
    {
        std::array<bool, LduCnt> bc_cand{};
        for (size_t w = 0; w < LduCnt; ++w) {
            bc_cand[w] = s3_next_[w].valid && s3_next_[w].rrBcCandidate;
        }
        std::array<bool, LduCnt> bc_grant{};
        bool bc_out_v = false;
        size_t bc_chosen = 0;
        rr_bc_arb_.evalComb(bc_cand, true, bc_grant, bc_out_v, bc_chosen);
        (void)bc_out_v; (void)bc_chosen;
        for (size_t w = 0; w < LduCnt; ++w) {
            s3_next_[w].rrBcGrant = bc_grant[w];
        }
    }

    // ========================================================================
    // 3. Stage 1: Receive DTLB Resp, UnalignTail Nack, Send PAddr -> S2
    // ========================================================================
    s2_next_ = {};
    for (size_t w = 0; w < LduCnt; ++w) {
        const auto &p1 = s1_[w];
        io.ifetchPrefetch[w] = {};
        if (p1.valid && p1.isSwInstrPrefetch) {
            io.ifetchPrefetch[w].valid        = true;
            io.ifetchPrefetch[w].vaddr        = p1.vaddr & ((1ULL << 50) - 1ULL);
            io.ifetchPrefetch[w].softPrefetch = true;
        }
        const bool is_unalign_tail = (p1.entrance == SrcEntrance::UnalignTail);
        const bool is_fast_rep     = (p1.entrance == SrcEntrance::FastReplay);
        const bool s1_kill = !p1.valid || p1.isSwInstrPrefetch ||
                             robNeedFlush(p1.robIdx, redir) ||
                             robNeedFlush(p1.robIdx, redir_d1_) ||
                             (is_unalign_tail && robNeedFlush(p1.robIdx, redir_d2_));
        io.prefetchTrainHintS1[w] = p1.valid && !s1_kill && p1.isFirstIssue;
        io.tlb_s2xlate_kill[w] = s1_kill;

        uint64_t paddr   = p1.paddr;
        bool tlb_miss    = false;
        uint32_t exc_vec = p1.exceptionVec;
        bool has_exc     = p1.hasException;
        bool is_nc       = p1.nc;

        if (p1.valid) {
            if (p1.uncacheReplay) {
                paddr    = io.unc_bypass[w].s1_paddr;
                tlb_miss = false;
                is_nc    = p1.ncReplay;
            } else if (is_fast_rep) {
                paddr    = p1.paddr;
                tlb_miss = false;
                is_nc    = p1.nc;
            } else {
                const auto &tr = io.tlb_resp[w];
                paddr    = tr.paddr;
                tlb_miss = tr.miss && !p1.isSwInstrPrefetch;
                is_nc    = !tlb_miss && (tr.pbmt == 1);
                if (!tlb_miss && !p1.isSwInstrPrefetch) {
                    if (tr.pf_ld)  { exc_vec |= (1U << ExcpIdx::loadPageFault);      has_exc = true; }
                    if (tr.gpf_ld) { exc_vec |= (1U << ExcpIdx::loadGuestPageFault); has_exc = true; }
                    if (tr.af_ld)  { exc_vec |= (1U << ExcpIdx::loadAccessFault);    has_exc = true; }
                }
            }
        }

        bool kill_fwd    = s1_kill || tlb_miss || has_exc;
        bool kill_dcache = kill_fwd || p1.uncacheReplay || is_nc;

        io.dcache[w].s1_paddr_dup_lsu    = paddr;
        io.dcache[w].s1_paddr_dup_dcache = paddr;
        io.dcache[w].s1_kill             = kill_dcache;
        io.dcache[w].s1_kill_data_read   = kill_dcache;

        io.sq_fwd[w].s1_paddr   = paddr;
        io.sq_fwd[w].s1_kill    = kill_fwd;
        io.sbuf_fwd_s1_paddr[w] = paddr;
        io.sbuf_fwd_s1_kill[w]  = kill_fwd;
        io.unc_fwd_s1_paddr[w]  = paddr;
        io.unc_fwd_s1_kill[w]   = s1_kill;
        io.unc_bypass[w].s1_kill = s1_kill;

        for (int ch = 0; ch < 2; ++ch) io.forward_D[w][ch].s1_paddr = paddr;
        io.forward_mshr[w].s1_paddr       = paddr;
        io.forward_mshrStData[w].s1_paddr = paddr;

        auto &vq = io.ld_viol_query[w];
        vq.s1_valid     = p1.valid && !s1_kill;
        vq.s1_lqIdx     = p1.lqIdx;
        vq.s1_sqIdx     = p1.sqIdx;
        vq.s1_robIdx    = p1.robIdx;
        vq.s1_ftqPtr    = p1.ftqPtr;
        vq.s1_ftqOffset = p1.ftqOffset;
        vq.s1_isRVC     = p1.isRVC;
        vq.s1_paddr     = paddr;
        vq.s1_mask      = p1.mask;

        if (p1.valid && !s1_kill) {
            const bool tail_nack = p1.unalignHead && !io.dcache[w].req_ready;
            PipeItem n2          = p1;
            n2.paddr             = paddr;
            n2.tlbMiss           = tlb_miss;
            n2.exceptionVec      = exc_vec;
            n2.hasException      = has_exc;
            n2.nc                = is_nc;
            n2.shouldFastReplay  = tail_nack && !tlb_miss && !has_exc;
            if (p1.isVector) {
                uint8_t first_unm = (p1.mask == 0U) ? 0U : static_cast<uint8_t>(__builtin_ctz(p1.mask));
                n2.vecVaddrOffset = static_cast<uint8_t>((p1.vaddr + first_unm) & 0xFFULL);
            }
            if (!p1.uncacheReplay && !is_fast_rep) {
                n2.fullva            = io.tlb_resp[w].fullva;
                n2.gpaddr            = io.tlb_resp[w].gpaddr;
                n2.isForVSnonLeafPTE = io.tlb_resp[w].isForVSnonLeafPTE;
                n2.vaNeedExt         = io.tlb_resp[w].vaNeedExt;
                n2.isHyper           = io.tlb_resp[w].isHyper;
            }

            uint16_t s1_cause = 0;
            bool s1_fast_nuke_first = false;
            for (int s = 0; s < 2; ++s) {
                if (io.sta_nuke[s].valid) {
                    if (p1.storeSetHit && io.sta_nuke[s].robIdx == p1.waitForRobIdx) {
                        s1_fast_nuke_first = true;
                    }
                    const bool paddr_match = io.sta_nuke[s].matchLine
                        ? ((io.sta_nuke[s].paddr >> 6) == (paddr >> 6))
                        : ((io.sta_nuke[s].paddr >> 4) == (paddr >> 4));
                    if (!tlb_miss && !has_exc && io.sta_nuke[s].robIdx < p1.robIdx &&
                        paddr_match &&
                        ((io.sta_nuke[s].mask & p1.mask) != 0)) {
                        s1_cause |= (1U << LoadReplayCause::C_NK);
                    }
                }
            }
            n2.cause               = s1_cause;
            n2.fastReplayNukeFirst = s1_fast_nuke_first;
            s2_next_[w] = n2;
        }
    }

    // ========================================================================
    // 4. Stage 0: Arbitrate (UnalignTail > ReplayHiPrio > FastReplay > ReplayLoPrio > Issue)
    // ========================================================================
    s1_next_ = {};

    io.vecldin[0].ready = false;
    io.vecldin[1].ready = false;

    for (size_t w = 0; w < LduCnt; ++w) {
        const uint64_t s1_no_query_pa = s1_[w].uncacheReplay ? io.unc_bypass[w].s1_paddr : s1_[w].paddr;
        io.ldin[w].ready      = false;
        io.replay_in[w].ready = false;
        io.tlb_req[w]          = {};
        io.tlb_req[w].pmp_addr = s1_no_query_pa;
        io.dcache[w].req_valid = false;
        io.dcache[w].req_bits  = {};
        io.sq_fwd[w].s0_valid  = false;
        io.sbuf_fwd_s0[w]      = {};
        io.unc_fwd_s0[w]       = {};
        io.unc_bypass[w].s0_valid = false;
        io.forward_D[w][0].s0_valid = false;
        io.forward_D[w][1].s0_valid = false;
        io.forward_mshr[w].s0_valid = false;
        io.forward_mshrStData[w].s0_valid = false;
        io.wakeup[w] = {};

        bool dcache_rdy = io.dcache[w].req_ready;
        const bool tail_inj_v = s1_[w].valid && s1_[w].unalignHead;
        const auto &rep = io.replay_in[w];
        const bool vec_v = (w < 2) && io.vecldin[w].valid;
        bool rep_stall = (io.ldin[w].valid && (io.ldin[w].lqIdx < rep.lqIdx)) ||
                         (vec_v && (io.vecldin[w].lqIdx < rep.lqIdx));
        bool rep_hi = rep.valid && rep.hiPrio;
        bool rep_lo = rep.valid && !rep.hiPrio && !rep_stall;
        bool fast_v = fast_replay_valid[w];
        bool iss_v  = io.ldin[w].valid;

        PipeItem s0{};
        if (tail_inj_v) {
            if (dcache_rdy) {
                const auto &p1    = s1_[w];
                s0                = p1;
                s0.valid          = true;
                s0.entrance       = SrcEntrance::UnalignTail;
                s0.vaddr          = (((p1.vaddr >> 4) + 1ULL) << 4) & ((1ULL << 50) - 1ULL);
                s0.fullva         = ((p1.fullva >> 4) + 1ULL) << 4;
                s0.size           = 4; // MemorySize.Q
                s0.mask           = static_cast<uint16_t>((genVWmask32(p1.vaddr, lduSize(p1.fuOpType)) >> 16) & 0xFFFFU);
                s0.align          = false;
                s0.unalignHead    = false;
                s0.readWholeBank  = true;
                s0.isFirstIssue   = false;
                s0.uncacheReplay  = false;
                s0.ncReplay       = false;
                s0.forwardD       = false;
                s0.tlbMiss        = false;
                s0.exceptionVec   = 0;
                s0.hasException   = false;
                s0.mmio           = false;
                s0.nc             = false;
                s0.cause          = 0;
                s0.shouldFastReplay = false;
            }
        } else if (rep_hi && dcache_rdy) {
            io.replay_in[w].ready = true;
            s0.valid          = true;
            s0.entrance       = SrcEntrance::ReplayHiPrio;
            s0.robIdx         = rep.robIdx;
            s0.uopIdx         = rep.uopIdx;
            s0.lqIdx          = rep.lqIdx;
            s0.sqIdx          = rep.sqIdx;
            s0.ftqPtr         = rep.ftqPtr;
            s0.ftqOffset      = rep.ftqOffset;
            s0.fuType         = rep.fuType;
            s0.fuOpType       = rep.fuOpType;
            s0.pdest          = rep.pdest;
            s0.rfWen          = rep.rfWen;
            s0.fpWen          = rep.fpWen;
            s0.vecWen         = rep.vecWen;
            s0.v0Wen          = rep.v0Wen;
            s0.vlWen          = rep.vlWen;
            s0.loadWaitBit    = rep.loadWaitBit;
            s0.loadWaitStrict = rep.loadWaitStrict;
            s0.waitForRobIdx  = rep.waitForRobIdx;
            s0.ssid           = rep.ssid;
            s0.storeSetHit    = rep.storeSetHit;
            s0.isRVC          = rep.isRVC;
            s0.isVector       = rep.isvec;
            s0.elemIdx        = rep.elemIdx;
            s0.mbIndex        = rep.mbIndex;
            s0.regOffset      = rep.reg_offset;
            s0.elemIdxInsideVd = rep.elemIdxInsideVd;
            s0.usSecondInv    = rep.usSecondInv;
            s0.vecActive      = rep.vecActive;
            s0.vpu_vstart     = rep.vpu_vstart;
            s0.vpu_veew       = rep.vpu_veew;
            s0.vaddr          = rep.vaddr & ((1ULL << 50) - 1ULL);
            s0.fullva         = rep.vaddr & ((1ULL << 50) - 1ULL);
            s0.size           = rep.size;
            s0.mask           = rep.mask;
            s0.isFirstIssue   = false;
            s0.isLoadReplay   = true;
            s0.schedIndex     = rep.replayQueueIdx;
            s0.mshrId         = rep.mshrId;
            s0.forwardD       = rep.forwardDChannel;
            s0.uncacheReplay  = rep.uncacheReplay;
            s0.ncReplay       = rep.ncReplay;
            bool cw = false, cb = false;
            lduAlignCheck(s0.vaddr, s0.size, s0.align, cw, cb);
            s0.unalignHead    = cb;
            s0.readWholeBank  = cw;
        } else if (fast_v && dcache_rdy) {
            s0                  = fast_replay_item[w];
            s0.valid            = true;
            s0.entrance         = SrcEntrance::FastReplay;
            s0.isFastReplay     = true;
            s0.isFirstIssue     = false;
            s0.cause            = 0;
            s0.shouldFastReplay = false;
            s0.rrBcCandidate    = false;
            s0.rrBcGrant        = false;
            s0.forwardD         = false;
            s0.uncacheReplay    = false;
            s0.ncReplay         = false;
            bool cw = false, cb = false;
            lduAlignCheck(s0.vaddr, s0.size, s0.align, cw, cb);
            s0.unalignHead      = cb;
            s0.readWholeBank    = cw;
        } else if (rep_lo && dcache_rdy) {
            io.replay_in[w].ready = true;
            s0.valid          = true;
            s0.entrance       = SrcEntrance::ReplayLoPrio;
            s0.robIdx         = rep.robIdx;
            s0.uopIdx         = rep.uopIdx;
            s0.lqIdx          = rep.lqIdx;
            s0.sqIdx          = rep.sqIdx;
            s0.ftqPtr         = rep.ftqPtr;
            s0.ftqOffset      = rep.ftqOffset;
            s0.fuType         = rep.fuType;
            s0.fuOpType       = rep.fuOpType;
            s0.pdest          = rep.pdest;
            s0.rfWen          = rep.rfWen;
            s0.fpWen          = rep.fpWen;
            s0.vecWen         = rep.vecWen;
            s0.v0Wen          = rep.v0Wen;
            s0.vlWen          = rep.vlWen;
            s0.loadWaitBit    = rep.loadWaitBit;
            s0.loadWaitStrict = rep.loadWaitStrict;
            s0.waitForRobIdx  = rep.waitForRobIdx;
            s0.ssid           = rep.ssid;
            s0.storeSetHit    = rep.storeSetHit;
            s0.isRVC          = rep.isRVC;
            s0.isVector       = rep.isvec;
            s0.elemIdx        = rep.elemIdx;
            s0.mbIndex        = rep.mbIndex;
            s0.regOffset      = rep.reg_offset;
            s0.elemIdxInsideVd = rep.elemIdxInsideVd;
            s0.usSecondInv    = rep.usSecondInv;
            s0.vecActive      = rep.vecActive;
            s0.vpu_vstart     = rep.vpu_vstart;
            s0.vpu_veew       = rep.vpu_veew;
            s0.vaddr          = rep.vaddr & ((1ULL << 50) - 1ULL);
            s0.fullva         = rep.vaddr & ((1ULL << 50) - 1ULL);
            s0.size           = rep.size;
            s0.mask           = rep.mask;
            s0.isFirstIssue   = false;
            s0.isLoadReplay   = true;
            s0.schedIndex     = rep.replayQueueIdx;
            s0.mshrId         = rep.mshrId;
            bool cw = false, cb = false;
            lduAlignCheck(s0.vaddr, s0.size, s0.align, cw, cb);
            s0.unalignHead    = cb;
            s0.readWholeBank  = cw;
        } else if (!rep_hi && !fast_v && !rep_lo && vec_v) {
            io.vecldin[w].ready = dcache_rdy;
            if (dcache_rdy) {
                const auto &vin   = io.vecldin[w];
                s0.valid           = true;
                s0.entrance        = SrcEntrance::VectorIssue;
                s0.robIdx          = vin.robIdx;
                s0.uopIdx          = vin.uopIdx;
                s0.lqIdx           = vin.lqIdx;
                s0.sqIdx           = vin.sqIdx;
                s0.ftqPtr          = vin.ftqPtr;
                s0.ftqOffset       = vin.ftqOffset;
                s0.fuType          = vin.fuType;
                s0.fuOpType        = vin.fuOpType;
                s0.pdest           = vin.pdest;
                s0.rfWen           = vin.rfWen;
                s0.fpWen           = vin.fpWen;
                s0.vecWen          = vin.vecWen;
                s0.v0Wen           = vin.v0Wen;
                s0.vlWen           = vin.vlWen;
                s0.loadWaitBit     = vin.loadWaitBit;
                s0.loadWaitStrict  = vin.loadWaitStrict;
                s0.waitForRobIdx   = vin.waitForRobIdx;
                s0.ssid            = vin.ssid;
                s0.storeSetHit     = vin.storeSetHit;
                s0.isRVC           = vin.isRVC;
                s0.isVector        = true;
                s0.elemIdx         = vin.elemIdx;
                s0.mbIndex         = vin.mbIndex;
                s0.regOffset       = vin.regOffset;
                s0.elemIdxInsideVd = vin.elemIdxInsideVd;
                s0.usSecondInv     = vin.usSecondInv;
                s0.vecActive       = vin.vecActive;
                s0.vpu_vstart      = vin.vpu_vstart;
                s0.vpu_veew        = vin.vpu_veew;
                s0.vaddr           = vin.vaddr & ((1ULL << 50) - 1ULL);
                s0.fullva          = vin.fullva;
                s0.size            = vin.size;
                s0.mask            = vin.mask;
                s0.exceptionVec    = vin.exceptionVec;
                s0.hasException    = (vin.exceptionVec != 0U);
                s0.isFirstIssue    = true;
                s0.isLoadReplay    = false;
                bool cw = false, cb = false;
                lduAlignCheck(s0.vaddr, s0.size, s0.align, cw, cb);
                s0.unalignHead     = cb;
                s0.readWholeBank   = cw;
            }
        } else if (!rep_hi && !fast_v && !rep_lo) {
            if (w < 2) io.vecldin[w].ready = dcache_rdy;
            io.ldin[w].ready = dcache_rdy;
            if (iss_v && dcache_rdy) {
                const auto &in = io.ldin[w];
                uint64_t va = in.src0 + static_cast<uint64_t>((static_cast<int64_t>(in.imm << 52)) >> 52);
                uint8_t  sz = lduSize(in.fuOpType);

                s0.valid          = true;
                s0.entrance       = SrcEntrance::ScalarIssue;
                s0.robIdx         = in.robIdx;
                s0.uopIdx         = in.uopIdx;
                s0.lqIdx          = in.lqIdx;
                s0.sqIdx          = in.sqIdx;
                s0.ftqPtr         = in.ftqPtr;
                s0.ftqOffset      = in.ftqOffset;
                s0.fuType         = in.fuType;
                s0.fuOpType       = in.fuOpType;
                s0.pdest          = in.pdest;
                s0.rfWen          = in.rfWen;
                s0.fpWen          = in.fpWen;
                s0.vecWen         = in.vecWen;
                s0.v0Wen          = in.v0Wen;
                s0.vlWen          = in.vlWen;
                s0.loadWaitBit    = in.loadWaitBit;
                s0.loadWaitStrict = in.loadWaitStrict;
                s0.waitForRobIdx  = in.waitForRobIdx;
                s0.ssid           = in.ssid;
                s0.storeSetHit    = in.storeSetHit;
                s0.isRVC          = in.isRVC;
                s0.isPrefetch     = LSUOp::isPrefetch(in.fuOpType);
                s0.isSwInstrPrefetch = LSUOp::isPrefetchI(in.fuOpType);
                s0.vaddr          = va & ((1ULL << 50) - 1ULL);
                s0.fullva         = va;
                s0.size           = sz;
                s0.mask           = s0.isPrefetch ? 0 : lduMask16(va, sz);
                s0.isFirstIssue   = true;
                s0.isLoadReplay   = false;
                if (s0.isPrefetch) {
                    s0.align         = true;
                    s0.unalignHead   = false;
                    s0.readWholeBank = false;
                } else {
                    bool cw = false, cb = false;
                    lduAlignCheck(va, sz, s0.align, cw, cb);
                    s0.unalignHead   = cb;
                    s0.readWholeBank = cw;
                }
            }
        }

        if (s0.valid) {
            if (!s0.isPrefetch && !s0.isVector && !s0.unalignHead) {
                io.wakeup[w].valid  = true;
                io.wakeup[w].pdest  = s0.pdest;
                io.wakeup[w].rfWen  = s0.rfWen;
                io.wakeup[w].fpWen  = s0.fpWen;
                io.wakeup[w].vecWen = s0.vecWen;
                io.wakeup[w].v0Wen  = s0.v0Wen;
                io.wakeup[w].vlWen  = s0.vlWen;
            }

            // TLB req valid/vaddr/fuOpType are set outside s0.valid to match needTlbTransSources

            if (!s0.uncacheReplay && !s0.isSwInstrPrefetch) {
                io.dcache[w].req_valid             = true;
                io.dcache[w].req_bits.cmd          = s0.isPrefetch ? MemOpCmd::M_PFR : MemOpCmd::M_XRD;
                io.dcache[w].req_bits.vaddr        = s0.vaddr;
                io.dcache[w].req_bits.vaddr_dup    = s0.vaddr;
                io.dcache[w].req_bits.mask         = s0.mask;
                io.dcache[w].req_bits.instrtype    = s0.isPrefetch ? DCache::DCACHE_PREFETCH_SOURCE : DCache::LOAD_SOURCE;
                io.dcache[w].req_bits.isFirstIssue = s0.isFirstIssue;
                io.dcache[w].req_bits.lqIdx        = s0.lqIdx;
                io.dcache[w].req_bits.is128Req     = s0.readWholeBank;
                io.dcache[w].req_bits.debug_robIdx = s0.robIdx;
            }

            io.sq_fwd[w].s0_valid          = true;
            io.sq_fwd[w].s0_vaddr          = s0.vaddr;
            io.sq_fwd[w].s0_size           = s0.size;
            io.sq_fwd[w].s0_sqIdx          = s0.sqIdx;
            io.sq_fwd[w].s0_loadWaitBit    = s0.loadWaitBit;
            io.sq_fwd[w].s0_loadWaitStrict = s0.loadWaitStrict;
            io.sq_fwd[w].s0_waitForRobIdx  = s0.waitForRobIdx;

            io.sbuf_fwd_s0[w].valid = true;
            io.sbuf_fwd_s0[w].vaddr = s0.vaddr;
            io.sbuf_fwd_s0[w].sqIdx = s0.sqIdx;

            const bool is_rep_hi = (s0.entrance == SrcEntrance::ReplayHiPrio);
            io.unc_fwd_s0[w].valid = is_rep_hi && s0.uncacheReplay;
            io.unc_fwd_s0[w].vaddr = s0.vaddr;

            io.unc_bypass[w].s0_valid = is_rep_hi && s0.uncacheReplay;
            io.unc_bypass[w].s0_lqIdx = s0.lqIdx;

            if (is_rep_hi && s0.forwardD) {
                io.forward_D[w][0].s0_valid  = true;
                io.forward_D[w][0].s0_mshrId = s0.mshrId;
                io.forward_D[w][1].s0_valid  = true;
                io.forward_D[w][1].s0_mshrId = s0.mshrId;
                io.forward_mshr[w].s0_valid  = true;
                io.forward_mshr[w].s0_mshrId = s0.mshrId;
            }
            io.forward_mshrStData[w].s0_valid = true;

            s1_next_[w] = s0;
        }

        // Exact NewLoadUnit.scala:260-272, 425-441: needTlbTransSources = unalignTail, replayHiPrio, replayLoPrio, vectorIssue, scalarIssue
        const bool need_tlb_trans = tail_inj_v || rep_hi || rep_lo || vec_v || iss_v;
        if (need_tlb_trans && dcache_rdy) {
            uint64_t tlb_va = 0;
            uint32_t tlb_fuop = 0;
            if (tail_inj_v) {
                tlb_va   = (((s1_[w].vaddr >> 4) + 1ULL) << 4) & ((1ULL << 50) - 1ULL);
                tlb_fuop = s1_[w].fuOpType;
            } else if (rep_hi) {
                tlb_va   = rep.vaddr & ((1ULL << 50) - 1ULL);
                tlb_fuop = rep.fuOpType;
            } else if (rep_lo) {
                tlb_va   = rep.vaddr & ((1ULL << 50) - 1ULL);
                tlb_fuop = rep.fuOpType;
            } else if (vec_v) {
                tlb_va   = io.vecldin[w].vaddr & ((1ULL << 50) - 1ULL);
                tlb_fuop = io.vecldin[w].fuOpType;
            } else {
                const auto &in = io.ldin[w];
                uint64_t va = in.src0 + static_cast<uint64_t>((static_cast<int64_t>(in.imm << 52)) >> 52);
                tlb_va   = va & ((1ULL << 50) - 1ULL);
                tlb_fuop = in.fuOpType;
            }
            const bool is_fast_rep = (s0.entrance == SrcEntrance::FastReplay);
            const bool s0_no_query = !s0.valid || is_fast_rep || (s0.entrance == SrcEntrance::ReplayHiPrio && s0.uncacheReplay) || s0.isSwInstrPrefetch || (s0.isPrefetch && !s0.isFirstIssue);
            io.tlb_req[w].valid        = true;
            io.tlb_req[w].vaddr        = tlb_va;
            io.tlb_req[w].fullva       = s0.fullva;
            io.tlb_req[w].checkfullva  = s0.valid && s0.isFirstIssue;
            io.tlb_req[w].cmd          = MemOpCmd::M_XRD;
            io.tlb_req[w].hyperinst    = LSUOp::isHlv(tlb_fuop);
            io.tlb_req[w].hlvx         = LSUOp::isHlvx(tlb_fuop);
            io.tlb_req[w].kill         = s0_no_query;
            io.tlb_req[w].memidx_is_ld = true;
            io.tlb_req[w].memidx_is_st = false;
            io.tlb_req[w].memidx_idx   = s0.lqIdx.value;
            io.tlb_req[w].isPrefetch   = s0.isPrefetch;
            io.tlb_req[w].no_translate = s0_no_query;
            io.tlb_req[w].pmp_addr     = s1_no_query_pa;
            io.tlb_req[w].robIdx       = s0.robIdx;
        }
    }
}

void LoadUnits::posedge() {
    if (in_reset_) return;
    s1_ = s1_next_;
    s2_ = s2_next_;
    s3_ = s3_next_;
    s4_ = s4_next_;
    dp_s4_shift_head_    = dp_s4_shift_head_next_;
    dp_head_bank_off_    = dp_head_bank_off_next_;
    dp_s3_head_bank_off_ = dp_s3_head_bank_off_next_;
    dp_s2_unalign_tail_  = dp_s2_unalign_tail_next_;
    dp_s3_unalign_tail_  = dp_s3_unalign_tail_next_;
    redir_d1_            = redir_d1_next_;
    redir_d2_            = redir_d2_next_;
    rr_bc_arb_.posedge();
    pf_train_s3_reg_ = pf_train_s3_next_;
}

bool LoadUnits::issueLoad(size_t pipe_idx, const LoadReq& req) {
    if (pipe_idx >= LduCnt) return false;
    legacy_resps_[pipe_idx] = LoadResp{req.paddr, req.pdest, req.rob_idx, req.valid};
    return true;
}

} // namespace gem5::kmhv3
