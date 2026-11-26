#include "cpu/kmhv3/mem/lsq.hh"
#include <algorithm>
#include <bit>
#include <cstring>

namespace gem5::kmhv3 {

namespace {

inline uint8_t sizeByteOffset(uint8_t sz) {
    // 0->0 (1B), 1->1 (2B), 2->3 (4B), 3->7 (8B), 4->15 (16B)
    switch (sz & 0x7U) {
        case 0: return 0;
        case 1: return 1;
        case 2: return 3;
        case 3: return 7;
        default: return 15;
    }
}

inline uint16_t genVWmask16(uint64_t vaddr, uint8_t sz) {
    uint8_t nbytes = static_cast<uint8_t>(sizeByteOffset(sz) + 1U);
    uint32_t base_mask = (nbytes >= 16) ? 0xFFFFU : ((1U << nbytes) - 1U);
    uint8_t sh = static_cast<uint8_t>(vaddr & 0xFULL);
    return static_cast<uint16_t>((base_mask << sh) & 0xFFFFU);
}

inline uint64_t uintToMask64(uint8_t idx) {
    if (idx == 0) return 0ULL;
    if (idx >= 64) return ~0ULL;
    return (1ULL << idx) - 1ULL;
}

// Exact LoadQueueRAR.scala:55-86 genPartialPAddr(paddr) (16-bit XOR hash)
inline uint16_t genRarPartialPAddr(uint64_t paddr) {
    uint16_t low = 0;
    for (int i = 0; i < 5; ++i) {
        uint16_t b = static_cast<uint16_t>(((paddr >> (6 + i)) & 1ULL) ^ ((paddr >> (15 - i)) & 1ULL));
        low |= static_cast<uint16_t>(b << i);
    }
    uint16_t high = 0;
    for (int i = 0; i < 11; ++i) {
        uint16_t b = static_cast<uint16_t>(((paddr >> (6 + i)) & 1ULL) ^
                                           ((paddr >> (17 + i)) & 1ULL) ^
                                           ((paddr >> (28 + i)) & 1ULL));
        if ((39 + i) < 48) {
            b ^= static_cast<uint16_t>((paddr >> (39 + i)) & 1ULL);
        }
        high |= static_cast<uint16_t>(b << i);
    }
    return static_cast<uint16_t>((high << 5) | low);
}

} // namespace

LSQ::LSQ() {
    reset(true);
    reset(false);
}

void LSQ::reset(bool rst) {
    in_reset_ = rst;
    if (rst) {
        legacy_vlq_count_ = 0;
        legacy_sq_count_  = 0;

        vlq_ = {}; vlq_next_ = {}; vlq_dirty_.reset();
        vlq_enqPtr_ = {}; vlq_enqPtr_next_ = {};
        vlq_deqPtr_ = {}; vlq_deqPtr_next_ = {};
        vlq_lastCommitCount_ = vlq_lastCommitCount_next_ = 0;
        vlq_lqDeq_bits_reg_  = vlq_lqDeq_bits_next_      = 0;
        vlq_lqDeq_valid_reg_ = vlq_lqDeq_valid_next_     = false;
        vlq_lastRedir_       = vlq_lastRedir_next_       = {};
        vlq_lastLastRedir_   = vlq_lastLastRedir_next_   = {};
        vlq_lastNeedCancel_.fill(false);
        vlq_lastNeedCancel_next_.fill(false);
        vlq_lastEnqCancel_ = vlq_lastEnqCancel_next_ = 0;
        vlq_redirectCancelCount_ = vlq_redirectCancelCount_next_ = 0;
        vlq_lqRedir_valid_reg_ = vlq_lqRedir_valid_next_ = false;
        vlq_lqRedir_bits_reg_  = vlq_lqRedir_bits_next_  = {};
        vlq_recoverStall_reg_  = vlq_recoverStall_next_  = false;
        vlq_empty_reg_         = vlq_empty_next_         = true;

        rar_ = {}; rar_next_ = {}; rar_dirty_.reset();
        rar_freelist_.reset();
        rar_rel_d1_valid_ = rar_rel_d1_valid_next_ = false;
        rar_rel_d2_valid_ = rar_rel_d2_valid_next_ = false;
        rar_rel_d1_paddr_ = rar_rel_d1_paddr_next_ = 0;
        rar_rel_set_mask_.fill(false);
        rar_rel_set_mask_next_.fill(false);
        raw_ = {}; raw_next_ = {}; raw_dirty_.reset();
        raw_freelist_.reset();
        raw_rb_s1_ = {}; raw_rb_s1_next_ = {};
        raw_rb_s2_ = {}; raw_rb_s2_next_ = {};
        raw_rb_s3_ = {}; raw_rb_s3_next_ = {};
        viol_s2_reg_ = {}; viol_s2_next_ = {};
        rar_last_acc_.fill(false);  rar_last_acc_next_.fill(false);
        rar_last_idx_.fill(0);      rar_last_idx_next_.fill(0);
        rar_last2_acc_.fill(false); rar_last2_acc_next_.fill(false);
        rar_last2_idx_.fill(0);     rar_last2_idx_next_.fill(0);
        raw_last_acc_.fill(false);  raw_last_acc_next_.fill(false);
        raw_last_idx_.fill(0);      raw_last_idx_next_.fill(0);
        raw_last2_acc_.fill(false); raw_last2_acc_next_.fill(false);
        raw_last2_idx_.fill(0);     raw_last2_idx_next_.fill(0);

        lqr_ = {}; lqr_next_ = {}; lqr_dirty_.reset();
        lqr_freelist_.reset();
        lqr_seq_ = lqr_seq_next_ = 1;
        lqr_tlDLastValid_ = lqr_tlDLastValid_next_ = {};
        lqr_tlDLastMshrId_ = lqr_tlDLastMshrId_next_ = {};
        lqr_s1_ = {}; lqr_s1_next_ = {};
        lqr_s2_ = {}; lqr_s2_next_ = {};
        lqr_coldCnt_.fill(0);
        lqr_coldCnt_next_.fill(0);
        lqr_lastReplay_.fill(false);
        lqr_lastReplay_next_.fill(false);
        lqr_prevRedir_ = lqr_prevRedir_next_ = {};

        lqu_ = {}; lqu_next_ = {};
        lqu_freelist_.reset();
        lqu_nc_arb_.reset();
        lqu_s2_enq_ = {}; lqu_s2_enq_next_ = {};
        lqu_nack_rb_reg_ = lqu_nack_rb_next_ = {};
        lqu_pendingPtr_reg_ = lqu_pendingPtr_next_ = {};
        lqu_req_pipe_.reset();
        bypass_s1_ = {}; bypass_s1_next_ = {};
        bypass_s2_ = {}; bypass_s2_next_ = {};

        vsq_ = {}; vsq_next_ = {}; vsq_dirty_.reset();
        vsq_enqPtr_ = {}; vsq_enqPtr_next_ = {};
        vsq_deqPtr_ = {}; vsq_deqPtr_next_ = {};
        vsq_preCommitPtr_ = {}; vsq_preCommitPtr_next_ = {};
        vsq_physEnqPtr_ = {}; vsq_physEnqPtr_next_ = {};
        vsq_toPhysRetirePtr_ = {}; vsq_toPhysRetirePtr_next_ = {};
        vsq_robHeadPtr_ = {}; vsq_robHeadPtr_next_ = {};
        vsq_state_ = vsq_state_next_ = 0;
        vsq_allowEnq_reg_ = vsq_allowEnq_next_ = true;
        vsq_redir_d1_ = vsq_redir_d1_next_ = false;
        vsq_redir_d2_ = vsq_redir_d2_next_ = false;
        vsq_redir_d3_ = vsq_redir_d3_next_ = false;
        vsq_redirBits_reg_ = vsq_redirBits_next_ = {};
        vsq_redirPtr_reg_  = vsq_redirPtr_next_  = {};
        vsq_retireValid_reg_ = vsq_retireValid_next_ = false;
        vsq_retireNum_reg_   = vsq_retireNum_next_   = 0;
        vsq_preCommitValid_reg_ = vsq_preCommitValid_next_ = false;
        vsq_preCommitSqPtr_reg_ = vsq_preCommitSqPtr_next_ = {};

        psq_ = {}; psq_next_ = {}; psq_dirty_.reset();
        psq_stAddrReadyVec_.fill(false); psq_stAddrReadyVec_next_.fill(false);
        psq_stDataReadyVec_.fill(false); psq_stDataReadyVec_next_.fill(false);
        psq_deqPtr_ = {}; psq_deqPtr_next_ = {};
        psq_rdataPtr_ = {}; psq_rdataPtr_next_ = {};
        psq_commitPtr_ = {}; psq_commitPtr_next_ = {};
        psq_addrReadyPtr_ = {}; psq_addrReadyPtr_next_ = {};
        psq_dataReadyPtr_ = {}; psq_dataReadyPtr_next_ = {};
        psq_virtValidCnt_reg_ = psq_virtValidCnt_next_ = 0;
        psq_forceWrite_reg_   = psq_forceWrite_next_   = false;
        psq_preCommit_v_reg_  = psq_preCommit_v_next_  = false;
        psq_preCommit_ptr_reg_ = psq_preCommit_ptr_next_ = {};
        psq_redir_d4_ = psq_redir_d4_next_ = false;
        psq_redirPtr_d4_ = psq_redirPtr_d4_next_ = {};

        ensbuf_q_.reset();
        uq_ = {}; uq_next_ = {};
        uq_alloc_.fill(false); uq_alloc_next_.fill(false);
        uq_enqPtr_ = UqPtr2(false, 0); uq_enqPtr_next_ = UqPtr2(false, 0);
        uq_deqPtr_ = UqPtr2(false, 0); uq_deqPtr_next_ = UqPtr2(false, 0);
        psq_deqMove_d1_  = psq_deqMove_d1_next_  = 0;
        psq_deqMove0_d1_ = psq_deqMove0_d1_next_ = false;
        psq_sqDeq_v_reg_ = psq_sqDeq_v_next_     = false;
        psq_sqDeq_b_reg_ = psq_sqDeq_b_next_     = 0;

        st_unc_state_  = st_unc_state_next_  = 0;
        st_unc_nderr_  = st_unc_nderr_next_  = false;
        cbo_state_     = cbo_state_next_     = 0;
        st_has_hw_err_ = st_has_hw_err_next_ = false;
        st_has_af_     = st_has_af_next_     = false;

        sq_fwd_s1_ = {}; sq_fwd_s1_next_ = {};
        sq_fwd_s2_ = {}; sq_fwd_s2_next_ = {};

        lsq_unc_state_ = lsq_unc_state_next_ = 0;
        mmio_busy_reg_ = mmio_busy_next_ = false;
        io = IO{};
    }
}

void LSQ::evalComb() {
    if (in_reset_) return;

    vlq_dirty_.rollback(vlq_next_, vlq_);
    rar_dirty_.rollback(rar_next_, rar_);
    raw_dirty_.rollback(raw_next_, raw_);
    lqr_dirty_.rollback(lqr_next_, lqr_);
    lqr_s1_next_    = lqr_s1_;
    lqr_s2_next_    = lqr_s2_;
    lqr_coldCnt_next_ = lqr_coldCnt_;
    lqu_next_       = lqu_;
    lqu_s2_enq_next_ = {};
    vsq_dirty_.rollback(vsq_next_, vsq_);
    psq_dirty_.rollback(psq_next_, psq_);
    sq_fwd_s1_next_ = sq_fwd_s1_;
    sq_fwd_s2_next_ = sq_fwd_s2_;

    const auto &redir = io.redirect;

    // ========================================================================
    // 1. VirtualLoadQueue (120 entries)
    // ========================================================================
    bool vlq_allow_enq = (vlq_enqPtr_ >= vlq_deqPtr_);
    uint32_t vlq_valid_cnt = LqPtr120::distanceBetween(vlq_enqPtr_, vlq_deqPtr_);

    // Cancel check on current redirect
    std::array<bool, VirtualLoadQueueSize> vlq_need_cancel{};
    if (redir.valid) {
        for (size_t i = 0; i < VirtualLoadQueueSize; ++i) {
            vlq_need_cancel[i] = vlq_[i].allocated && robNeedFlush(vlq_[i].robIdx, redir);
            if (vlq_need_cancel[i]) {
                vlq_dirty_.mark(i);
                vlq_next_[i].allocated = false;
                vlq_next_[i].committed = false;
            }
        }
    }
    vlq_lastNeedCancel_next_ = vlq_need_cancel;

    // Dequeue / commit lookup (up to 8 consecutive committed entries from vlq_deqPtr_)
    LqPtr120 vlq_deq_after_prev = vlq_deqPtr_ + vlq_lastCommitCount_;
    vlq_deqPtr_next_ = (vlq_lastCommitCount_ != 0) ? vlq_deq_after_prev : vlq_deqPtr_;

    uint8_t vlq_commit_cnt = 0;
    for (uint8_t k = 0; k < 8; ++k) {
        LqPtr120 p = vlq_deqPtr_ + k;
        size_t idx = p.value;
        if (vlq_[idx].allocated && vlq_[idx].committed && (p != vlq_enqPtr_) && !vlq_need_cancel[idx]) {
            ++vlq_commit_cnt;
            vlq_dirty_.mark(idx);
            vlq_next_[idx].allocated = false;
            vlq_next_[idx].committed = false;
        } else {
            break;
        }
    }
    vlq_lastCommitCount_next_ = vlq_commit_cnt;
    vlq_lqDeq_valid_next_     = (vlq_lastCommitCount_ != 0);
    vlq_lqDeq_bits_next_      = vlq_lastCommitCount_;

    // Enqueue count & enqCancel from dispatch (VirtualLoadQueue.scala:98-128)
    uint32_t vlq_enq_num = 0;
    uint8_t  vlq_enq_cancel_num = 0;
    for (int j = 0; j < 8; ++j) {
        const bool can_enq = io.enq_req[j].valid && ((io.enq_req[j].needAlloc & 1U) != 0);
        if (can_enq) {
            vlq_enq_num += io.enq_req[j].numLsElem;
            if (robNeedFlush(io.enq_req[j].robIdx, redir)) {
                vlq_enq_cancel_num = static_cast<uint8_t>(vlq_enq_cancel_num + io.enq_req[j].numLsElem);
            }
        }
    }
    vlq_lastEnqCancel_next_ = vlq_enq_cancel_num;

    uint8_t cancel_pop = 0;
    if (vlq_lastRedir_.valid) {
        for (size_t i = 0; i < VirtualLoadQueueSize; ++i) if (vlq_lastNeedCancel_[i]) ++cancel_pop;
    }
    vlq_redirectCancelCount_next_ = vlq_lastRedir_.valid
        ? static_cast<uint8_t>(cancel_pop + vlq_lastEnqCancel_)
        : vlq_redirectCancelCount_;

    LqPtr120 vlq_enq_next_vec0 = vlq_lastLastRedir_.valid
        ? (vlq_enqPtr_ - vlq_redirectCancelCount_)
        : (vlq_enqPtr_ + vlq_enq_num);
    LqPtr120 vlq_enq_next = (vlq_enq_next_vec0 > vlq_deqPtr_next_) ? vlq_enq_next_vec0 : vlq_deqPtr_next_;

    vlq_enqPtr_next_        = vlq_enq_next;
    vlq_lastRedir_next_     = redir;
    vlq_lastLastRedir_next_ = vlq_lastRedir_;
    vlq_lqRedir_valid_next_ = vlq_lastLastRedir_.valid;
    vlq_lqRedir_bits_next_  = vlq_lastLastRedir_.valid ? vlq_enq_next : vlq_lqRedir_bits_reg_;
    vlq_recoverStall_next_  = redir.valid || vlq_lastRedir_.valid || vlq_lastLastRedir_.valid;
    vlq_empty_next_         = (vlq_valid_cnt == 0);

    // ========================================================================
    // 2. VirtualStoreQueue (128 entries) & PhysicalStoreQueue (64 entries)
    // ========================================================================
    vsq_allowEnq_next_ = (vsq_state_ == 0) && (vsq_enqPtr_ >= vsq_deqPtr_);
    bool vsq_allow_enq = vsq_allowEnq_reg_;
    bool psq_allow_enq = (psq_virtValidCnt_reg_ <= StoreQueueSize);
    bool sq_can_accept = vsq_allow_enq;

    io.enq_canAccept = vlq_allow_enq && sq_can_accept;

    // Populate dispatch allocations for VLQ & VSQ
    for (int j = 0; j < 8; ++j) {
        io.enq_resp_lqIdx[j] = io.enq_req[j].reqStartLqIdx;
        io.enq_resp_sqIdx[j] = io.enq_req[j].reqStartSqIdx;
    }

    for (int j = 0; j < 8; ++j) {
        const auto &r = io.enq_req[j];
        if (r.valid && (r.needAlloc & 1U) && !robNeedFlush(r.robIdx, redir)) {
            for (uint8_t e = 0; e < r.numLsElem; ++e) {
                LqPtr120 lp = r.reqStartLqIdx + e;
                vlq_dirty_.mark(lp.value);
                vlq_next_[lp.value].allocated = true;
                vlq_next_[lp.value].committed = false;
                vlq_next_[lp.value].isvec     = MemFuTypeOH::isVLoad(r.fuType);
                vlq_next_[lp.value].uopIdx    = r.uopIdx;
                vlq_next_[lp.value].robIdx    = r.robIdx;
            }
        }
    }

    // VirtualLoadQueue.scala:221-232 vector commit from VLMergeBuffer
    for (size_t i = 0; i < VirtualLoadQueueSize; ++i) {
        if (vlq_[i].allocated && vlq_[i].isvec && !vlq_need_cancel[i]) {
            for (int j = 0; j < 2; ++j) {
                if (io.ldvecFeedback[j].valid &&
                    vlq_[i].robIdx == io.ldvecFeedback[j].robIdx &&
                    vlq_[i].uopIdx == io.ldvecFeedback[j].uopIdx) {
                    vlq_dirty_.mark(i);
                    vlq_next_[i].committed = true;
                }
            }
        }
    }

    if (io.enq_canAccept && !redir.valid) {
        uint8_t vsq_slot_off = 0;
        for (int j = 0; j < 8; ++j) {
            const auto &r = io.enq_req[j];
            if (!r.valid) continue;
            if ((r.needAlloc & 2U)) {
                VsqPtr128 vp = vsq_enqPtr_ + vsq_slot_off;
                ++vsq_slot_off;
                vsq_dirty_.mark(vp.value);
                vsq_next_[vp.value].allocated   = true;
                vsq_next_[vp.value].isVec       = MemFuTypeOH::isVStore(r.fuType);
                vsq_next_[vp.value].vecMbCommit = false;
                vsq_next_[vp.value].robIdx      = r.robIdx;
                vsq_next_[vp.value].uopIdx    = r.uopIdx;
                vsq_next_[vp.value].reqNum    = r.numLsElem;
                vsq_next_[vp.value].endSqIdx  = r.reqEndSqIdx;

                // Clear newly allocated PhysicalStoreQueue entries if within physical window
                for (uint8_t e = 0; e < r.numLsElem; ++e) {
                    MultiFlagSqPtr sp = r.reqStartSqIdx + e;
                    if (sp.withInPhysicalQueue(psq_deqPtr_)) {
                        psq_dirty_.mark(sp.value);
                        psq_next_[sp.value] = PsqEntry{};
                        psq_next_[sp.value].robIdx = r.robIdx;
                    }
                }
            }
        }
    }

    // VSQ redirect & robHeadPtr state
    vsq_robHeadPtr_next_ = (vsq_state_ == 0) ? io.rob_pendingPtr : vsq_robHeadPtr_;
    if (redir.valid) vsq_redirBits_next_ = redir;
    else vsq_redirBits_next_ = vsq_redirBits_reg_;

    bool vsq_redir_fire = (vsq_redir_d1_ && vsq_state_ == 0) || (vsq_state_ == 2);
    vsq_redir_d1_next_ = redir.valid;
    vsq_redir_d2_next_ = vsq_redir_fire;
    vsq_redir_d3_next_ = vsq_redir_d2_;
    const bool vsq_head_is_retired = vsq_[vsq_deqPtr_.value].allocated &&
                                     (vsq_[vsq_deqPtr_.value].robIdx < vsq_robHeadPtr_);
    if (vsq_state_ == 0) {
        vsq_state_next_ = (redir.valid && vsq_head_is_retired) ? 1 : 0;
    } else if (vsq_state_ == 1) {
        vsq_state_next_ = (!vsq_head_is_retired) ? 2 : 1;
    } else {
        vsq_state_next_ = 0;
    }

    // Cancel flushed VSQ entries on vsq_redir_fire
    std::array<bool, StoreQueueSize> vsq_need_cancel{};
    if (vsq_redir_fire) {
        for (size_t i = 0; i < StoreQueueSize; ++i) {
            if (vsq_[i].allocated && robNeedFlush(vsq_[i].robIdx, vsq_redirBits_reg_)) {
                vsq_need_cancel[i]       = true;
                vsq_dirty_.mark(i);
                vsq_next_[i].allocated   = false;
                vsq_next_[i].isVec       = false;
                vsq_next_[i].vecMbCommit = false;
            }
        }
    }

    // VSQ retire (exact VirtualStoreQueue.scala:308-333: retireBaseVec || mbCommitVec || preCommitRelease)
    std::array<bool, StoreQueueSize> vsq_deq_cancel{};
    uint8_t vsq_retire_cnt  = 0;
    uint8_t vsq_retire_reqs = 0;
    bool    vsq_carry       = false;
    for (uint8_t k = 0; k < 8; ++k) {
        VsqPtr128 vp = vsq_deqPtr_ + k;
        const auto &ve = vsq_[vp.value];
        bool release_hit = (k < 2) && psq_sqDeq_v_reg_ && (psq_deqPtr_ >= ve.endSqIdx) && ve.allocated;
        bool retire_base = ve.allocated && (ve.robIdx < vsq_robHeadPtr_);
        bool mb_commit   = ve.allocated && (ve.robIdx == vsq_robHeadPtr_) && ve.vecMbCommit;
        vsq_carry = (k == 0) ? ((retire_base || mb_commit) || release_hit)
                             : (((retire_base || mb_commit) && vsq_carry) || release_hit);
        if (vsq_carry) {
            ++vsq_retire_cnt;
            vsq_retire_reqs += ve.reqNum;
            vsq_deq_cancel[vp.value]     = true;
            vsq_dirty_.mark(vp.value);
            vsq_next_[vp.value].allocated   = false;
            vsq_next_[vp.value].isVec       = false;
            vsq_next_[vp.value].vecMbCommit = false;
        }
    }

    // VirtualStoreQueue.scala:206-219 vector feedback from VSMergeBuffer (!needCancel && !deqCancel)
    const bool has_stvec_fb =
        (io.stvecFeedback[0].valid && (io.stvecFeedback[0].isCommit || io.stvecFeedback[0].isFlush)) ||
        (io.stvecFeedback[1].valid && (io.stvecFeedback[1].isCommit || io.stvecFeedback[1].isFlush));
    if (has_stvec_fb) {
        for (size_t i = 0; i < StoreQueueSize; ++i) {
            if (vsq_[i].allocated && !vsq_need_cancel[i] && !vsq_deq_cancel[i]) {
                for (int j = 0; j < 2; ++j) {
                    if (io.stvecFeedback[j].valid &&
                        (io.stvecFeedback[j].isCommit || io.stvecFeedback[j].isFlush) &&
                        vsq_[i].robIdx == io.stvecFeedback[j].robIdx &&
                        vsq_[i].uopIdx == io.stvecFeedback[j].uopIdx) {
                        vsq_dirty_.mark(i);
                        vsq_next_[i].vecMbCommit = true;
                    }
                }
            }
        }
    }
    vsq_deqPtr_next_      = vsq_deqPtr_ + vsq_retire_cnt;
    vsq_retireValid_next_ = (vsq_retire_cnt > 0);
    vsq_retireNum_next_   = vsq_retire_reqs;

    MultiFlagSqPtr vsq_retire_ptr_next = vsq_toPhysRetirePtr_ + (vsq_retireValid_reg_ ? vsq_retireNum_reg_ : 0U);
    vsq_toPhysRetirePtr_next_ = vsq_retire_ptr_next;

    // VSQ preCommitPtr
    const auto &pce = vsq_[vsq_preCommitPtr_.value];
    bool precommit_move = pce.allocated && (!pce.isVec || pce.vecMbCommit) &&
                          (pce.robIdx == vsq_robHeadPtr_) && (vsq_preCommitPtr_ != vsq_enqPtr_);
    VsqPtr128 precommit_next = vsq_preCommitPtr_;
    if (vsq_redir_fire) {
        precommit_next = vsq_deqPtr_next_;
    } else if (precommit_move) {
        precommit_next = vsq_preCommitPtr_ + 1;
    } else if (vsq_preCommitPtr_ <= vsq_deqPtr_) {
        precommit_next = vsq_deqPtr_next_;
    }
    vsq_preCommitPtr_next_   = precommit_next;
    vsq_preCommitValid_next_ = (vsq_preCommitPtr_ > vsq_deqPtr_) || precommit_move;
    vsq_preCommitSqPtr_next_ = precommit_move ? pce.endSqIdx : vsq_preCommitSqPtr_reg_;

    // VSQ enqPtr & physEnqPtr update (exact VirtualStoreQueue.scala:257-288, 391-400)
    uint8_t vsq_enq_slots = 0;
    uint8_t psq_enq_elems = 0;
    if (io.enq_canAccept && !redir.valid) {
        for (int j = 0; j < 8; ++j) {
            if (io.enq_req[j].valid && (io.enq_req[j].needAlloc & 2U) && !robNeedFlush(io.enq_req[j].robIdx, redir)) {
                ++vsq_enq_slots;
                psq_enq_elems += io.enq_req[j].numLsElem;
            }
        }
    }

    uint32_t vsq_cancel_cnt = 0;
    for (bool c : vsq_need_cancel) if (c) ++vsq_cancel_cnt;

    if (vsq_redir_fire) {
        vsq_enqPtr_next_ = vsq_enqPtr_ - vsq_cancel_cnt;
    } else {
        vsq_enqPtr_next_ = vsq_enqPtr_ + vsq_enq_slots;
    }

    if (vsq_redir_d2_) {
        MultiFlagSqPtr last_end = vsq_retire_ptr_next;
        if (vsq_enqPtr_ != vsq_deqPtr_) {
            VsqPtr128 last_vp = vsq_enqPtr_ - 1;
            if (vsq_[last_vp.value].allocated) {
                last_end = vsq_[last_vp.value].endSqIdx;
            }
        }
        vsq_redirPtr_next_ = last_end;
    } else {
        vsq_redirPtr_next_ = vsq_redirPtr_reg_;
    }

    if (vsq_redir_d3_) {
        vsq_physEnqPtr_next_ = vsq_redirPtr_reg_;
    } else if (!redir.valid && psq_enq_elems > 0) {
        vsq_physEnqPtr_next_ = vsq_physEnqPtr_ + psq_enq_elems;
    } else {
        vsq_physEnqPtr_next_ = vsq_physEnqPtr_;
    }

    // ========================================================================
    // 3. PhysicalStoreQueue Updates (STA S1, STA S2, STD S0, Commit, Deq->SBuffer/MMIO)
    // ========================================================================
    psq_redir_d4_next_    = vsq_redir_d3_;
    psq_redirPtr_d4_next_ = vsq_redirPtr_reg_;

    // Cancel PSQ entries on virtualStoreQueueRedirect (NewStoreQueue.scala:1585-1602, 1623, 1794)
    std::array<bool, StoreQueuePhysicalSize> psq_need_cancel{};
    if (psq_redir_d4_) {
        for (uint32_t i = 0; i < StoreQueuePhysicalSize; ++i) {
            uint32_t off = (i + StoreQueuePhysicalSize - psq_deqPtr_.value) & 0x3FU;
            MultiFlagSqPtr sp = psq_deqPtr_ + off;
            if (sp >= psq_redirPtr_d4_ && !psq_[i].committed) {
                psq_need_cancel[i] = true;
                psq_dirty_.mark(i);
                psq_next_[i] = PsqEntry{};
            }
        }
    }

    // STA S1: storeAddrIn (NewStoreQueue.scala:1620-1660, 1882-1904, gated by !needCancel)
    for (int i = 0; i < 2; ++i) {
        const auto &sa = io.storeAddrIn[i];
        if (sa.valid && !psq_need_cancel[sa.sqIdx.value]) {
            uint8_t idx = sa.sqIdx.value;
            psq_dirty_.mark(idx);
            auto &pe = psq_next_[idx];
            const bool is_cbo = !sa.isVec && LSUOp::isCboAll(sa.fuOpType);
            pe.robIdx      = sa.robIdx;
            pe.isRVC       = sa.isRVC;
            pe.cross16Byte = sa.isUnalign && sa.cross16Byte;
            pe.isCbo       = is_cbo;
            if (is_cbo) pe.cboType = static_cast<uint8_t>(sa.fuOpType & 0x3U);
            pe.addrValid   = sa.isLastRequest && !sa.miss;
            pe.waitStoreS2 = true;
            // Save vaddr/paddr/size/byteMask on normal req OR first (head) req of cross-16B unaligned store!
            if (!sa.isLastRequest || !sa.cross16Byte) {
                pe.vaddr    = sa.vaddr & ((1ULL << 50) - 1ULL);
                pe.paddr    = (sa.paddr & ~0xFFFULL) | (sa.vaddr & 0xFFFULL);
                pe.size     = sa.size;
                uint8_t boff = sizeByteOffset(sa.size);
                pe.byteMask = (sa.size == 4) ? sa.mask : static_cast<uint16_t>((1U << (boff + 1U)) - 1U);
            }
            pe.allValid = pe.addrValid && pe.dataValid && !pe.hasException;
        }
    }

    // STA S2: storeAddrInRe (NewStoreQueue.scala:1712-1775, gated by !needCancel)
    for (int i = 0; i < 2; ++i) {
        const auto &sr = io.storeAddrInRe[i];
        if (sr.valid && !psq_need_cancel[sr.sqIdx.value]) {
            uint8_t idx = sr.sqIdx.value;
            psq_dirty_.mark(idx);
            auto &pe = psq_next_[idx];
            pe.hasException = pe.hasException || sr.af || sr.hasException;
            if (sr.isLastRequest) {
                pe.waitStoreS2   = false;
                pe.mmio          = sr.mmio;
                pe.nc            = sr.nc;
                pe.memBackTypeMM = sr.memBackTypeMM;
            }
            if (pe.hasException) pe.allValid = false;
            else pe.allValid = pe.addrValid && pe.dataValid;
        }
    }

    // STD S0: storeDataIn (NewStoreQueue.scala:1794: gated by !needCancel)
    for (int i = 0; i < 2; ++i) {
        const auto &sd = io.storeDataIn[i];
        if (sd.valid && sd.sqIdx.withInPhysicalQueue(psq_deqPtr_) && !psq_need_cancel[sd.sqIdx.value]) {
            uint8_t idx = sd.sqIdx.value;
            psq_dirty_.mark(idx);
            auto &pe = psq_next_[idx];
            pe.data_lo   = LSUOp::isCboZero(sd.fuOpType) ? 0ULL : sd.data;
            pe.data_hi   = LSUOp::isCboZero(sd.fuOpType) ? 0ULL : sd.data_hi;
            pe.dataValid = true;
            pe.allValid  = pe.addrValid && !pe.hasException;
        }
    }

    // PSQ vecInactive & commit marking (exact NewStoreQueue.scala:1703, 1930-1956)
    psq_preCommit_v_next_   = vsq_preCommitValid_reg_ && !vsq_redir_fire;
    psq_preCommit_ptr_next_ = vsq_preCommitSqPtr_reg_;

    for (int k = 0; k < 4; ++k) {
        MultiFlagSqPtr cp = psq_commitPtr_ + k;
        const auto &pe_ck = psq_[cp.value];
        if (!pe_ck.addrValid && !pe_ck.dataValid && (cp < vsq_toPhysRetirePtr_) && !psq_need_cancel[cp.value]) {
            psq_dirty_.mark(cp.value);
            psq_next_[cp.value].vecInactive = true;
        }
    }

    MultiFlagSqPtr psq_upper = psq_deqPtr_ + StoreQueuePhysicalSize;
    MultiFlagSqPtr cur_c = psq_commitPtr_;
    for (int k = 0; k < 4; ++k) {
        bool in_precommit = psq_preCommit_v_reg_ && (cur_c < psq_preCommit_ptr_reg_);
        bool in_retired   = (cur_c < vsq_toPhysRetirePtr_);
        const auto &pe_cur = psq_[cur_c.value];
        if ((((in_precommit || in_retired) && (cur_c != psq_upper) &&
              pe_cur.allValid && !pe_cur.waitStoreS2 && !pe_cur.hasException) ||
             pe_cur.vecInactive)) {
            psq_dirty_.mark(cur_c.value);
            psq_next_[cur_c.value].committed = true;
            cur_c = cur_c + 1;
        } else {
            break;
        }
    }
    if (psq_redir_d4_ && cur_c > psq_redirPtr_d4_) cur_c = psq_redirPtr_d4_;
    psq_commitPtr_next_ = cur_c;

    // Advance addrReadyPtr & dataReadyPtr (IssuePtrMoveStride = 4, registered outputs)
    const bool psq_redir_need_clean = psq_redir_d4_ && (psq_upper > psq_redirPtr_d4_);
    MultiFlagSqPtr ar_next = psq_addrReadyPtr_;
    if (psq_redir_d4_ && ar_next >= psq_redirPtr_d4_) {
        ar_next = psq_redirPtr_d4_;
    } else {
        for (int s = 0; s < 4; ++s) {
            if (ar_next != psq_upper && (psq_[ar_next.value].addrValid || psq_[ar_next.value].vecInactive) &&
                (!psq_redir_need_clean || psq_[ar_next.value].committed)) {
                ar_next = ar_next + 1;
            } else {
                break;
            }
        }
    }
    MultiFlagSqPtr dr_next = psq_dataReadyPtr_;
    if (psq_redir_d4_ && dr_next >= psq_redirPtr_d4_) {
        dr_next = psq_redirPtr_d4_;
    } else {
        for (int s = 0; s < 4; ++s) {
            if (dr_next != psq_upper && (psq_[dr_next.value].dataValid || psq_[dr_next.value].vecInactive) &&
                (!psq_redir_need_clean || psq_[dr_next.value].committed)) {
                dr_next = dr_next + 1;
            } else {
                break;
            }
        }
    }
    psq_addrReadyPtr_next_ = ar_next;
    psq_dataReadyPtr_next_ = dr_next;
    MultiFlagSqPtr ar_ptr = psq_addrReadyPtr_;
    MultiFlagSqPtr dr_ptr = psq_dataReadyPtr_;
    io.issuePtrExt = ar_ptr;

    // PhysicalStoreQueue DeqModule -> 2-wide EnterSbufferQueue (cacheable), CBO, OR Uncache (MMIO/NC)
    st_unc_state_next_  = st_unc_state_;
    st_unc_nderr_next_  = st_unc_nderr_;
    cbo_state_next_     = cbo_state_;
    st_has_hw_err_next_ = st_has_hw_err_;
    st_has_af_next_     = st_has_af_;

    io.cmo_req_valid         = false;
    io.cmo_req_opcode        = 0;
    io.cmo_req_address       = 0;
    io.cmo_resp_ready        = false;
    io.cmo_inval_event_valid = false;
    io.cmo_inval_event_paddr = 0;

    bool st_unc_req_valid = false;
    UncacheWordReq st_unc_req_bits{};
    { bool rdy = io.mmioStout.ready; io.mmioStout = {}; io.mmioStout.ready = rdy; }
    io.stExcpInfo = {};
    io.ldExcpInfo = {};

    const auto &head_psq = psq_[psq_rdataPtr_.value];
    bool head_active = head_psq.committed && head_psq.allValid && !head_psq.hasException;
    bool head_is_cbo = head_active && head_psq.isCbo;
    bool head_is_unc = head_active && !head_psq.isCbo && (head_psq.mmio || head_psq.nc || !head_psq.memBackTypeMM);

    // UnalignQueue (SQUnalignQueueSize = 2: NewStoreQueue.scala:1386-1465)
    uq_next_       = uq_;
    uq_alloc_next_ = uq_alloc_;
    const bool uq_empty = (uq_enqPtr_ == uq_deqPtr_);
    const bool uq_full  = (uq_enqPtr_.value == uq_deqPtr_.value) && (uq_enqPtr_.flag != uq_deqPtr_.flag);
    for (int j = 0; j < 2; ++j) {
        io.unalignQueueReq[j].ready = !uq_full && (ar_ptr == io.unalignQueueReq[j].sqIdx) && !psq_redir_d4_;
    }
    const auto &uq_head       = uq_[uq_deqPtr_.value];
    const bool head_cross_page = !uq_empty && (psq_rdataPtr_ == uq_head.sqIdx);

    // DeqModule Unalign Split -> EnterSbufferQueue2 (NewStoreQueue.scala:885-903, 1117-1265, 1300-1325)
    auto buildRotated16B = [](const PsqEntry &pe, uint64_t &d_lo, uint64_t &d_hi, uint16_t &rot_mask) {
        uint8_t raw16[16];
        std::memcpy(&raw16[0], &pe.data_lo, 8);
        std::memcpy(&raw16[8], &pe.data_hi, 8);
        uint8_t bstart  = static_cast<uint8_t>(pe.vaddr & 0xFULL);
        uint8_t sel_off = static_cast<uint8_t>((0U - bstart) & 0xFU);
        uint8_t out16[16];
        uint16_t m16 = 0;
        for (uint8_t k = 0; k < 16U; ++k) {
            uint8_t src_b = static_cast<uint8_t>((k + sel_off) & 0xFU);
            out16[k] = raw16[src_b];
            if ((pe.byteMask >> src_b) & 1U) m16 |= static_cast<uint16_t>(1U << k);
        }
        std::memcpy(&d_lo, &out16[0], 8);
        std::memcpy(&d_hi, &out16[8], 8);
        rot_mask = m16;
    };

    const auto &pe0 = psq_[psq_rdataPtr_.value];
    const auto &pe1 = psq_[(psq_rdataPtr_ + 1).value];
    const bool head_cross16     = pe0.cross16Byte;
    const bool head_is_cbo_zero = pe0.isCbo && (pe0.cboType == 3U);
    const bool ensbuf_was_empty = ensbuf_q_.empty();
    const bool unc_stall0   = (pe0.mmio || pe0.nc || !pe0.memBackTypeMM) || (st_unc_state_ != 0);
    const bool unc_stall1   = (pe1.mmio || pe1.nc || !pe1.memBackTypeMM) || unc_stall0;
    const bool cbo_stall0   = pe0.isCbo && !((cbo_state_ == 1) && ensbuf_was_empty);
    const bool cbo_stall1   = pe1.isCbo || cbo_stall0;
    const bool unalign_stall1 = pe1.cross16Byte && !head_cross16;

    const bool to_sbuf_v0 = !unc_stall0 && !cbo_stall0 && (!head_cross16 || ensbuf_was_empty) && pe0.committed && !pe0.vecInactive;
    const bool to_sbuf_v1 = (!unc_stall1 && !cbo_stall1 && !unalign_stall1 && pe1.committed && !pe1.vecInactive && to_sbuf_v0) ||
                            (head_cross16 && to_sbuf_v0);

    uint64_t out0_lo = 0, out0_hi = 0, out1_lo = 0, out1_hi = 0;
    uint16_t out0_m  = 0, out1_m  = 0;
    buildRotated16B(pe0, out0_lo, out0_hi, out0_m);
    buildRotated16B(pe1, out1_lo, out1_hi, out1_m);
    const uint16_t unalign_m0 = static_cast<uint16_t>((0xFFFFU << (pe0.vaddr & 0xFU)) & 0xFFFFU);

    std::array<SbufferWriteReq, 2> ensbuf_enq_in{};
    std::array<bool, 2> ensbuf_deq_move{true, true};

    if (to_sbuf_v0) {
        ensbuf_enq_in[0].valid   = true;
        ensbuf_enq_in[0].vaddr   = pe0.vaddr & ~0xFULL;
        ensbuf_enq_in[0].addr    = pe0.paddr & ~0xFULL;
        ensbuf_enq_in[0].mask    = out0_m & unalign_m0;
        ensbuf_enq_in[0].data_lo = out0_lo;
        ensbuf_enq_in[0].data_hi = out0_hi;
        ensbuf_enq_in[0].wline   = head_is_cbo_zero;
        ensbuf_deq_move[0]       = !head_cross16 && !head_is_cbo_zero;
    }
    if (to_sbuf_v1) {
        ensbuf_enq_in[1].valid = true;
        ensbuf_enq_in[1].wline = !head_cross16 && pe1.isCbo && (pe1.cboType == 3U);
        ensbuf_deq_move[1]     = true;
        if (head_cross16) {
            ensbuf_enq_in[1].vaddr   = (pe0.vaddr & ~0xFULL) + 16ULL;
            ensbuf_enq_in[1].addr    = head_cross_page ? uq_head.paddrHigh : ((pe0.paddr & ~0xFULL) + 16ULL);
            ensbuf_enq_in[1].mask    = out0_m & static_cast<uint16_t>(~unalign_m0);
            ensbuf_enq_in[1].data_lo = out0_lo;
            ensbuf_enq_in[1].data_hi = out0_hi;
        } else {
            ensbuf_enq_in[1].vaddr   = pe1.vaddr & ~0xFULL;
            ensbuf_enq_in[1].addr    = pe1.paddr & ~0xFULL;
            ensbuf_enq_in[1].mask    = out1_m;
            ensbuf_enq_in[1].data_lo = out1_lo;
            ensbuf_enq_in[1].data_hi = out1_hi;
        }
    }

    std::array<bool, 2> ensbuf_enq_rdy{};
    std::array<bool, 2> ensbuf_enq_fire{};
    uint8_t ensbuf_fire_cnt = 0;
    uint8_t sbuf_fired_cnt  = 0;
    bool    sbuf_fired_p0   = false;
    ensbuf_q_.evalComb(ensbuf_enq_in, ensbuf_deq_move, io.sbuffer_ready,
                       ensbuf_enq_rdy, ensbuf_enq_fire, io.sbuffer_req,
                       ensbuf_fire_cnt, sbuf_fired_cnt, sbuf_fired_p0);
    // Exact DeqModule.sv:629-643: pipelineConnectFireNum is 0 when headIsCboZero!
    const uint8_t pipe_fire_cnt = head_is_cbo_zero
        ? 0U
        : (head_cross16 ? (ensbuf_enq_fire[0] ? 1U : 0U) : ensbuf_fire_cnt);
    const bool pipe_fire_bit0 = !head_is_cbo_zero && !head_cross16 && ensbuf_enq_fire[1];
    const bool rdata_inact_v0 = pe0.committed && ensbuf_was_empty && pe0.vecInactive;
    const bool rdata_inact_v1 = (pe1.committed && ensbuf_was_empty && pe1.vecInactive) &&
                                (rdata_inact_v0 || pipe_fire_bit0);
    const uint8_t rdata_inact_move = static_cast<uint8_t>((rdata_inact_v0 ? 1U : 0U) + (rdata_inact_v1 ? 1U : 0U));
    uint8_t rdata_move = static_cast<uint8_t>(pipe_fire_cnt + rdata_inact_move);

    // Update UnalignQueue pointers & entries
    const bool uq_deq_fire = head_cross_page && ensbuf_enq_fire[0];
    bool uq_do_enq = false;
    UnalignQueueReqBundle uq_enq_req{};
    for (int j = 0; j < 2; ++j) {
        if (io.unalignQueueReq[j].valid && io.unalignQueueReq[j].ready) {
            uq_do_enq  = true;
            uq_enq_req = io.unalignQueueReq[j];
            break;
        }
    }
    if (uq_do_enq) {
        uq_next_[uq_enqPtr_.value] = UqEntry{uq_enq_req.paddr & ~0xFFFULL, uq_enq_req.sqIdx};
    }
    uint8_t uq_cancel_cnt = 0;
    for (size_t k = 0; k < SQUnalignQueueSize; ++k) {
        bool uq_need_cancel = psq_redir_d4_ && uq_alloc_[k] && (uq_[k].sqIdx >= psq_redirPtr_d4_);
        if (uq_need_cancel) ++uq_cancel_cnt;
        bool uq_deq_cancel = uq_deq_fire && (uq_deqPtr_.value == static_cast<uint8_t>(k));
        if (uq_need_cancel || uq_deq_cancel) {
            uq_alloc_next_[k] = false;
        } else if (uq_do_enq && (uq_enqPtr_.value == static_cast<uint8_t>(k))) {
            uq_alloc_next_[k] = true;
        }
    }
    if (psq_redir_d4_) {
        uq_enqPtr_next_ = uq_enqPtr_ - uq_cancel_cnt;
    } else if (uq_do_enq) {
        uq_enqPtr_next_ = uq_enqPtr_ + 1;
    } else {
        uq_enqPtr_next_ = uq_enqPtr_;
    }
    uq_deqPtr_next_ = uq_deq_fire ? (uq_deqPtr_ + 1) : uq_deqPtr_;

    // Store MMIO state machine (NewStoreQueue.scala:981-1019: uncacheCanHandle starts immediately when committed!)
    uint8_t mmio_deq_move = 0;
    if (st_unc_state_ == 0) {
        if (head_is_unc) {
            st_unc_state_next_ = 1;
        }
    } else if (st_unc_state_ == 1) {
        st_unc_req_valid = true;
        st_unc_req_bits.cmd  = MemOpCmd::M_XWR;
        st_unc_req_bits.addr = head_psq.paddr;
        st_unc_req_bits.vaddr = head_psq.vaddr;
        uint8_t sh8 = static_cast<uint8_t>(head_psq.paddr & 0x7ULL);
        st_unc_req_bits.data = head_psq.data_lo << (8 * sh8);
        st_unc_req_bits.mask = static_cast<uint8_t>((head_psq.byteMask << sh8) & 0xFFU);
        st_unc_req_bits.id   = psq_rdataPtr_.value;
        st_unc_req_bits.robIdx = head_psq.robIdx;
        st_unc_req_bits.nc   = head_psq.nc;
        st_unc_req_bits.memBackTypeMM = head_psq.memBackTypeMM;
    } else if (st_unc_state_ == 3) {
        io.mmioStout.valid  = true;
        io.mmioStout.robIdx = head_psq.robIdx;
        io.mmioStout.sqIdx  = psq_rdataPtr_;
        io.mmioStout.paddr  = head_psq.paddr;
        io.mmioStout.vaddr  = head_psq.vaddr;
        io.mmioStout.isMMIO = head_psq.mmio || !head_psq.nc;
        io.mmioStout.isNCIO = head_psq.nc;
        io.mmioStout.isRVC  = head_psq.isRVC;
        io.mmioStout.nderr  = st_has_af_;
        io.mmioStout.hwerr  = st_has_hw_err_;
        st_has_af_next_     = false;
        st_has_hw_err_next_ = false;

        io.stExcpInfo.valid             = true;
        io.stExcpInfo.robIdx            = head_psq.robIdx;
        io.stExcpInfo.uopIdx            = 0;
        io.stExcpInfo.exceptionVec      = (st_has_af_ ? (1U << ExcpIdx::storeAccessFault) : 0U) |
                                          (st_has_hw_err_ ? (1U << ExcpIdx::hardwareError) : 0U);
        io.stExcpInfo.vaddr             = head_psq.vaddr;
        io.stExcpInfo.gpaddr            = 0;
        io.stExcpInfo.isForVSnonLeafPTE = false;
        io.stExcpInfo.vaNeedExt         = true;
        io.stExcpInfo.isHyper           = false;

        if (io.mmioStout.ready) {
            st_unc_state_next_ = 0;
            rdata_move    = static_cast<uint8_t>(rdata_move + 1U);
            mmio_deq_move = 1;
        }
    } else if (st_unc_state_ == 4) {
        if (io.uncache_idResp_valid && !io.uncache_idResp_bits.is2lq) {
            st_unc_state_next_ = 0;
            rdata_move    = static_cast<uint8_t>(rdata_move + 1U);
            mmio_deq_move = 1;
        }
    }

    // CBO state machine (NewStoreQueue.scala:912-971, DeqModule.sv:716-745)
    if (cbo_state_ == 0) {
        if (head_is_cbo) {
            cbo_state_next_ = (head_psq.cboType == 3U) ? 1 : 2;
        }
    } else if (cbo_state_ == 1) {
        if (io.sbuffer_req[0].valid && io.sbuffer_ready[0]) {
            cbo_state_next_ = 2;
        }
    } else if (cbo_state_ == 2) {
        if (io.sbuffer_empty && ensbuf_was_empty) {
            cbo_state_next_ = (head_psq.cboType == 3U) ? 5 : 3;
        }
    } else if (cbo_state_ == 3) {
        io.cmo_req_valid   = true;
        io.cmo_req_opcode  = head_psq.cboType;
        io.cmo_req_address = head_psq.paddr;
        if (io.cmo_req_ready) {
            cbo_state_next_ = 4;
        }
    } else if (cbo_state_ == 4) {
        io.cmo_resp_ready = true;
        st_has_hw_err_next_ = io.cmo_resp_valid && io.cmo_resp_corrupt;
        st_has_af_next_     = io.cmo_resp_valid && io.cmo_resp_denied;
        if (io.cmo_resp_valid) {
            cbo_state_next_ = 5;
        }
    } else if (cbo_state_ == 5) {
        io.mmioStout.valid  = true;
        io.mmioStout.robIdx = head_psq.robIdx;
        io.mmioStout.sqIdx  = psq_rdataPtr_;
        io.mmioStout.paddr  = head_psq.paddr;
        io.mmioStout.vaddr  = head_psq.vaddr;
        io.mmioStout.isMMIO = head_psq.mmio || (!head_psq.nc && !head_psq.memBackTypeMM);
        io.mmioStout.isNCIO = head_psq.nc;
        io.mmioStout.isRVC  = head_psq.isRVC;
        io.mmioStout.nderr  = st_has_af_;
        io.mmioStout.hwerr  = st_has_hw_err_;
        st_has_af_next_     = false;
        st_has_hw_err_next_ = false;

        io.stExcpInfo.valid             = true;
        io.stExcpInfo.robIdx            = head_psq.robIdx;
        io.stExcpInfo.uopIdx            = 0;
        io.stExcpInfo.exceptionVec      = (st_has_af_ ? (1U << ExcpIdx::storeAccessFault) : 0U) |
                                          (st_has_hw_err_ ? (1U << ExcpIdx::hardwareError) : 0U);
        io.stExcpInfo.vaddr             = head_psq.vaddr;
        io.stExcpInfo.gpaddr            = 0;
        io.stExcpInfo.isForVSnonLeafPTE = false;
        io.stExcpInfo.vaNeedExt         = true;
        io.stExcpInfo.isHyper           = false;

        if (io.mmioStout.ready) {
            cbo_state_next_ = 0;
            rdata_move      = static_cast<uint8_t>(rdata_move + 1U);
            mmio_deq_move   = 1;
            const auto &dq0 = psq_[psq_deqPtr_.value];
            if (dq0.allValid && !dq0.hasException && dq0.isCbo && dq0.cboType == 2U) {
                io.cmo_inval_event_valid = true;
                io.cmo_inval_event_paddr = dq0.paddr;
            }
        }
    }

    psq_rdataPtr_next_ = psq_rdataPtr_ + rdata_move;
    const auto &deq_pe0 = psq_[psq_deqPtr_.value];
    const auto &deq_pe1 = psq_[(psq_deqPtr_ + 1).value];
    const bool deq_inact_v0 = deq_pe0.committed && deq_pe0.vecInactive;
    const bool deq_inact_v1 = (deq_pe1.committed && deq_pe1.vecInactive) &&
                              (deq_inact_v0 || psq_deqMove0_d1_);
    const uint8_t deq_inact_move = static_cast<uint8_t>((deq_inact_v0 ? 1U : 0U) + (deq_inact_v1 ? 1U : 0U));
    uint8_t total_deq_move = static_cast<uint8_t>(psq_deqMove_d1_ + deq_inact_move);
    psq_deqMove_d1_next_   = static_cast<uint8_t>(sbuf_fired_cnt + mmio_deq_move);
    psq_deqMove0_d1_next_  = sbuf_fired_p0;
    psq_deqPtr_next_       = psq_deqPtr_ + total_deq_move;
    for (uint8_t m = 0; m < total_deq_move; ++m) {
        MultiFlagSqPtr fp = psq_deqPtr_ + m;
        psq_dirty_.mark(fp.value);
        psq_next_[fp.value] = PsqEntry{};
    }

    psq_sqDeq_v_next_ = (total_deq_move > 0);
    psq_sqDeq_b_next_ = total_deq_move;
    for (unsigned j = 0; j < StoreQueuePhysicalSize; ++j) {
        psq_stAddrReadyVec_next_[j] = psq_[j].addrValid || psq_[j].vecInactive;
        psq_stDataReadyVec_next_[j] = psq_[j].dataValid || psq_[j].vecInactive;
    }
    psq_virtValidCnt_next_ = static_cast<uint8_t>(vsq_physEnqPtr_.distanceBetween(psq_deqPtr_));

    MultiFlagSqPtr psq_valid_ptr = (ar_ptr < dr_ptr) ? dr_ptr : ar_ptr;
    uint32_t psq_valid_cnt = psq_valid_ptr.distanceBetween(psq_deqPtr_);
    io.physicalStoreQueueFull = (psq_valid_cnt == StoreQueuePhysicalSize);
    io.force_write            = psq_forceWrite_reg_;
    psq_forceWrite_next_      = (psq_valid_cnt >= 60U) ? true : ((psq_valid_cnt >= 55U) && psq_forceWrite_reg_);
    io.flushSbuffer_valid     = (cbo_state_ == 2); // NewStoreQueue.scala:965 cboState === CboState.flushSb

    // ========================================================================
    // 4. PhysicalStoreQueue ForwardModule (S0 -> S1 -> S2)
    // ========================================================================
    for (int i = 0; i < 3; ++i) {
        // Drive S2 outputs from registered sq_fwd_s2_[i]
        const auto &r2 = sq_fwd_s2_[i];
        auto &fo = io.forward[i];
        fo.s2_valid             = r2.valid;
        fo.s2_forwardMask       = r2.forwardMask;
        fo.s2_forwardData       = r2.forwardData;
        fo.s2_addrInvalid_valid = r2.addrInvalid_valid;
        fo.s2_addrInvalid_sqIdx = r2.addrInvalid_sqIdx;
        fo.s2_dataInvalid_valid = r2.dataInvalid_valid;
        fo.s2_dataInvalid_sqIdx = r2.dataInvalid_sqIdx;
        fo.s2_forwardInvalid    = r2.forwardInvalid;
        fo.s2_matchInvalid      = r2.matchInvalid;

        // Evaluate S1 -> S2 next (note in RTL paddr check happens in S2 combinational;
        // computing S2 result as S1->S2 latch using io.forward[i].s1_paddr is identical
        // because io.forward[i].s1_paddr is available in S1!)
        SqFwdS2 s2n{};
        const auto &s1 = sq_fwd_s1_[i];
        if (s1.valid && !fo.s1_kill) {
            s2n.valid = true;
            uint64_t addr_valid_vec = 0;
            uint64_t data_valid_vec = 0;
            uint64_t vaddr_match_vec = 0;
            uint64_t overlap_vec    = 0;
            uint64_t paddr_match_vec = 0;
            uint64_t load_paddr_hi  = fo.s1_paddr >> 4;

            for (unsigned j = 0; j < StoreQueuePhysicalSize; ++j) {
                const auto &pe = psq_[j];
                if (pe.addrValid) addr_valid_vec |= (1ULL << j);
                if (pe.dataValid && (!pe.isCbo || pe.cboType == 3U)) data_valid_vec |= (1ULL << j);

                bool same16_v   = ((pe.vaddr >> 4) == s1.vaddr_hi);
                bool next16_v   = pe.cross16Byte && (((pe.vaddr >> 4) + 1ULL) == s1.vaddr_hi);
                bool sameLine_v = ((pe.vaddr >> 6) == (s1.vaddr_hi >> 2));
                if ((same16_v || next16_v || (pe.isCbo && sameLine_v)) && pe.addrValid) vaddr_match_vec |= (1ULL << j);

                uint8_t l_start = next16_v ? static_cast<uint8_t>(s1.loadStart + 16U) : s1.loadStart;
                uint8_t l_end   = next16_v ? static_cast<uint8_t>(s1.loadEnd + 16U)   : s1.loadEnd;
                uint8_t st_start = static_cast<uint8_t>(pe.vaddr & 0xFULL);
                uint8_t st_end   = static_cast<uint8_t>(st_start + sizeByteOffset(pe.size));
                if (st_start <= l_end && st_end >= l_start) overlap_vec |= (1ULL << j);

                bool same16_p   = ((pe.paddr >> 4) == load_paddr_hi);
                bool next16_p   = pe.cross16Byte && (((pe.paddr >> 4) + 1ULL) == load_paddr_hi);
                bool sameLine_p = ((pe.paddr >> 6) == (fo.s1_paddr >> 6));
                if (same16_p || next16_p || (pe.isCbo && sameLine_p)) paddr_match_vec |= (1ULL << j);
            }

            uint64_t age_mask  = s1.ageMaskLow | s1.ageMaskHigh;
            uint64_t can_fwd_l = s1.ageMaskLow  & overlap_vec & vaddr_match_vec;
            uint64_t can_fwd_h = s1.ageMaskHigh & overlap_vec & vaddr_match_vec;
            uint64_t all_match = can_fwd_l | can_fwd_h;
            bool multi_match   = (std::popcount(all_match) > 1);

            int sel_idx = -1;
            bool from_low = false;
            if (can_fwd_l != 0) {
                sel_idx  = 63 - std::countl_zero(can_fwd_l); // highest index in low segment = youngest
                from_low = true;
            } else if (can_fwd_h != 0) {
                sel_idx  = 63 - std::countl_zero(can_fwd_h); // highest index in high segment = youngest
                from_low = false;
            }

            bool fwd_valid = (sel_idx >= 0);
            uint64_t can_fwd_p = age_mask & overlap_vec & addr_valid_vec;
            bool paddr_no_match = fwd_valid
                ? (((paddr_match_vec & can_fwd_p) & (1ULL << sel_idx)) == 0)
                : ((paddr_match_vec & can_fwd_p) != 0);

            bool full_overlap  = false;
            bool cross_4k_page = false;
            uint8_t def_flag   = psq_deqPtr_.operationFlag();
            s2n.dataInvalid_sqIdx = MultiFlagSqPtr((def_flag >> 1) != 0, def_flag & 1U, 0);
            if (fwd_valid) {
                const auto &se = psq_[sel_idx];
                uint8_t st_start = static_cast<uint8_t>(se.vaddr & 0xFULL);
                uint8_t st_end   = static_cast<uint8_t>(st_start + sizeByteOffset(se.size));
                full_overlap     = (st_start <= s1.loadStart) && (st_end >= s1.loadEnd);
                cross_4k_page    = (st_end >= 16U) && (((se.vaddr >> 4) & 0xFFULL) == 0xFFULL);

                bool data_inv = ((data_valid_vec & (1ULL << sel_idx)) == 0);
                s2n.dataInvalid_valid = data_inv;
                uint8_t op_flag = from_low ? s1.loadSqIdx.operationFlag() : psq_deqPtr_.operationFlag();
                s2n.dataInvalid_sqIdx = MultiFlagSqPtr((op_flag >> 1) != 0, op_flag & 1U, static_cast<uint8_t>(sel_idx));

                // Exact NewStoreQueue.scala:568, 588-605 circular byte rotation + s2LoadMaskEnd + << s2LoadStart
                uint8_t raw16[16];
                std::memcpy(&raw16[0], &se.data_lo, 8);
                std::memcpy(&raw16[8], &se.data_hi, 8);
                uint8_t byte_sel_off = static_cast<uint8_t>((s1.loadStart - st_start) & 0xFU);
                uint8_t load_span    = static_cast<uint8_t>(s1.loadEnd - s1.loadStart + 1U);
                uint16_t load_mask_end = (load_span >= 16U) ? 0xFFFFU : static_cast<uint16_t>((1U << load_span) - 1U);

                uint8_t out_data[16];
                uint16_t out_mask = 0;
                for (uint8_t k = 0; k < 16U; ++k) {
                    uint8_t src_b = static_cast<uint8_t>((k + byte_sel_off) & 0xFU);
                    out_data[k] = raw16[src_b];
                    if ((se.byteMask >> src_b) & 1U) out_mask |= static_cast<uint16_t>(1U << k);
                }
                out_mask &= load_mask_end;
                s2n.forwardMask = static_cast<uint16_t>((static_cast<uint32_t>(out_mask) << s1.loadStart) & 0xFFFFU);
                for (uint8_t k = 0; (s1.loadStart + k) < 16U; ++k) {
                    s2n.forwardData[s1.loadStart + k] = out_data[k];
                }
            }

            bool cbo_fwd_fail = fwd_valid && psq_[sel_idx].isCbo && (psq_[sel_idx].cboType != 3U);
            bool safe_fwd = !multi_match || full_overlap;
            s2n.forwardInvalid = !safe_fwd || cbo_fwd_fail || cross_4k_page;
            s2n.matchInvalid   = paddr_no_match && !cross_4k_page && safe_fwd;

            // MDP strict / precise addrInvalid check
            uint64_t addr_inv_vec = age_mask & (~addr_valid_vec);
            if (s1.loadWaitStrict) {
                s2n.addrInvalid_valid = (addr_inv_vec != 0) || s1.loadOutOfRange;
                s2n.addrInvalid_sqIdx = s1.loadSqIdx - 1;
            } else if (s1.loadWaitBit) {
                // Check VSQ for matching waitForRobIdx
                for (size_t v = 0; v < StoreQueueSize; ++v) {
                    if (vsq_[v].allocated && vsq_[v].robIdx == s1.waitForRobIdx) {
                        MultiFlagSqPtr wait_sq = vsq_[v].endSqIdx - 1;
                        if (!wait_sq.withInPhysicalQueue(psq_deqPtr_) ||
                            ((addr_inv_vec & (1ULL << wait_sq.value)) != 0)) {
                            s2n.addrInvalid_valid = true;
                            s2n.addrInvalid_sqIdx = wait_sq;
                        }
                        break;
                    }
                }
            }
        }
        sq_fwd_s2_next_[i] = s2n;

        // Evaluate S0 -> S1 next
        SqFwdS1 s1n{};
        if (fo.s0_valid) {
            s1n.valid          = true;
            s1n.vaddr_hi       = (fo.s0_vaddr & ((1ULL << 50) - 1ULL)) >> 4;
            s1n.loadStart      = static_cast<uint8_t>(fo.s0_vaddr & 0xFULL);
            s1n.loadEnd        = static_cast<uint8_t>(s1n.loadStart + sizeByteOffset(fo.s0_size));
            s1n.loadWaitBit    = fo.s0_loadWaitBit;
            s1n.loadWaitStrict = fo.s0_loadWaitStrict;
            s1n.waitForRobIdx  = fo.s0_waitForRobIdx;
            s1n.loadSqIdx      = fo.s0_sqIdx;

            MultiFlagSqPtr upper = psq_deqPtr_ + StoreQueuePhysicalSize;
            s1n.loadOutOfRange   = (fo.s0_sqIdx > upper);
            MultiFlagSqPtr fwd_ub = s1n.loadOutOfRange ? upper : fo.s0_sqIdx;

            uint64_t deq_mask = uintToMask64(psq_deqPtr_.value);
            uint64_t fwd_mask = uintToMask64(fwd_ub.value);
            bool diff_flag    = (psq_deqPtr_.operationFlag() != fwd_ub.operationFlag());

            s1n.ageMaskLow  = diff_flag ? (deq_mask & fwd_mask) : 0ULL;
            s1n.ageMaskHigh = (~deq_mask) & (diff_flag ? ~0ULL : fwd_mask);
        }
        sq_fwd_s1_next_[i] = s1n;
    }

    // ========================================================================
    // 5. LoadQueueRAR (96) & LoadQueueRAW (56) (1:1 FreeList + release2Cycle)
    // ========================================================================
    std::array<bool, LoadQueueRARSize> rar_free_mask{};
    std::array<bool, LoadQueueRAWSize> raw_free_mask{};

    const uint16_t rel1_ppaddr = genRarPartialPAddr(io.release_paddr);
    // LoadQueueRAR.scala:133-134 -> LoadQueueRAR.sv:10079-10082:
    // release2Cycle is a Reg whose .valid input is RegNext(io.release.valid) (2-cycle shift),
    // while release2Cycle.bits.paddr latches io.release.bits.paddr on io.release.valid!
    rar_rel_d2_valid_next_     = rar_rel_d1_valid_;
    rar_rel_d1_valid_next_     = io.release_valid;
    rar_rel_d1_paddr_next_     = io.release_valid ? io.release_paddr : rar_rel_d1_paddr_;

    // LoadQueueRAR.scala:206-213, 272-277
    for (size_t i = 0; i < LoadQueueRARSize; ++i) {
        rar_rel_set_mask_next_[i] = rar_[i].allocated && io.release_valid && (rar_[i].ppaddr == rel1_ppaddr);
        if (rar_[i].allocated && (rar_[i].lqIdx <= vlq_deqPtr_ || robNeedFlush(rar_[i].robIdx, redir))) {
            rar_dirty_.mark(i);
            rar_next_[i].allocated = false;
            rar_free_mask[i]       = true;
        }
    }

    // LoadQueueRAW.scala:196-203
    for (size_t i = 0; i < LoadQueueRAWSize; ++i) {
        if (raw_[i].allocated && (raw_[i].sqIdx <= ar_ptr || robNeedFlush(raw_[i].robIdx, redir))) {
            raw_dirty_.mark(i);
            raw_next_[i].allocated = false;
            raw_free_mask[i]       = true;
        }
    }

    // Apply S3 RAR / RAW revokes (LoadQueueRAR.scala:216-230, LoadQueueRAW.scala:207-230)
    std::array<bool, LoadQueueRAWSize> raw_will_revoke{};
    for (int w = 0; w < 3; ++w) {
        const auto &vq = io.ld_viol_query[w];
        if (vq.s3_revoke_last && rar_last_acc_[w] && rar_[rar_last_idx_[w]].allocated) {
            rar_dirty_.mark(rar_last_idx_[w]);
            rar_next_[rar_last_idx_[w]].allocated = false;
            rar_free_mask[rar_last_idx_[w]]       = true;
        }
        if (vq.s3_revoke_last_last && rar_last2_acc_[w] && rar_[rar_last2_idx_[w]].allocated) {
            rar_dirty_.mark(rar_last2_idx_[w]);
            rar_next_[rar_last2_idx_[w]].allocated = false;
            rar_free_mask[rar_last2_idx_[w]]       = true;
        }
        if (vq.s3_revoke_last && raw_last_acc_[w] && raw_[raw_last_idx_[w]].allocated) {
            raw_dirty_.mark(raw_last_idx_[w]);
            raw_next_[raw_last_idx_[w]].allocated = false;
            raw_free_mask[raw_last_idx_[w]]       = true;
            raw_will_revoke[raw_last_idx_[w]]     = true;
        }
        if (vq.s3_revoke_last_last && raw_last2_acc_[w] && raw_[raw_last2_idx_[w]].allocated) {
            raw_dirty_.mark(raw_last2_idx_[w]);
            raw_next_[raw_last2_idx_[w]].allocated = false;
            raw_free_mask[raw_last2_idx_[w]]       = true;
            raw_will_revoke[raw_last2_idx_[w]]     = true;
        }
        rar_last2_acc_next_[w] = rar_last_acc_[w];
        rar_last2_idx_next_[w] = rar_last_idx_[w];
        rar_last_acc_next_[w]  = false;
        rar_last_idx_next_[w]  = rar_last_idx_[w];

        raw_last2_acc_next_[w] = raw_last_acc_[w];
        raw_last2_idx_next_[w] = raw_last_idx_[w];
        raw_last_acc_next_[w]  = false;
        raw_last_idx_next_[w]  = raw_last_idx_[w];
    }

    // Check Load S2 RAR / RAW allocation & Ld-Ld violation (LoadQueueRAR.scala:143-186, 244-258; LoadQueueRAW.scala:133-182)
    uint8_t rar_req_off = 0, rar_num_alloc = 0;
    uint8_t raw_req_off = 0, raw_num_alloc = 0;
    for (int w = 0; w < 3; ++w) {
        auto &vq = io.ld_viol_query[w];
        vq.s2_rar_nack   = false;
        vq.s2_raw_nack   = false;
        vq.s2_ld_ld_viol = false;

        const auto &vs2 = viol_s2_reg_[w];
        const bool s2_active = vs2.s1_valid && vq.s2_valid && !vq.s2_kill;
        if (s2_active) {
            const uint16_t req_ppaddr = genRarPartialPAddr(vs2.s1_paddr);
            for (size_t i = 0; i < LoadQueueRARSize; ++i) {
                if (rar_[i].allocated && (rar_[i].ppaddr == req_ppaddr) &&
                    (rar_[i].robIdx > vs2.s1_robIdx) && rar_[i].released) {
                    vq.s2_ld_ld_viol = true;
                }
            }

            if (!robNeedFlush(vs2.s1_robIdx, redir)) {
                // LoadQueueRAR enqueue when older load not yet writebacked (lqIdx > vlq_deqPtr_)
                if (vs2.s1_lqIdx > vlq_deqPtr_) {
                    bool can_acc = rar_freelist_.canAlloc(rar_req_off);
                    uint8_t slot = rar_freelist_.allocateSlot(rar_req_off);
                    ++rar_req_off;
                    if (can_acc && slot < LoadQueueRARSize) {
                        ++rar_num_alloc;
                        bool init_rel = vq.s2_is_nc ||
                                        (vq.s2_data_valid &&
                                         ((rar_rel_d2_valid_ && ((vs2.s1_paddr >> 6) == (rar_rel_d1_paddr_ >> 6))) ||
                                          (io.release_valid && ((vs2.s1_paddr >> 6) == (io.release_paddr >> 6)))));
                        rar_dirty_.mark(slot);
                        rar_next_[slot]       = RarEntry{true, init_rel, vs2.s1_lqIdx, vs2.s1_robIdx, req_ppaddr};
                        rar_last_acc_next_[w] = true;
                        rar_last_idx_next_[w] = slot;
                    } else {
                        vq.s2_rar_nack = true;
                    }
                }

                // LoadQueueRAW enqueue when older store addr not yet ready (sqIdx > ar_ptr)
                if (vs2.s1_sqIdx > ar_ptr) {
                    bool can_acc = raw_freelist_.canAlloc(raw_req_off);
                    uint8_t slot = raw_freelist_.allocateSlot(raw_req_off);
                    ++raw_req_off;
                    if (can_acc && slot < LoadQueueRAWSize) {
                        ++raw_num_alloc;
                        raw_dirty_.mark(slot);
                        raw_next_[slot]       = RawEntry{true, vq.s2_data_valid, vs2.s1_lqIdx, vs2.s1_sqIdx, vs2.s1_robIdx,
                                                         vs2.s1_ftqPtr, vs2.s1_ftqOffset, vs2.s1_isRVC,
                                                         vs2.s1_paddr, vs2.s1_mask};
                        raw_last_acc_next_[w] = true;
                        raw_last_idx_next_[w] = slot;
                    } else {
                        vq.s2_raw_nack = true;
                    }
                }
            }
        }
        viol_s2_next_[w] = vq;
    }
    // LoadQueueRAR.sv:6998-7003: RegNext(releaseMmask & allocated & release1Cycle.valid) ORs on top of enqueue init_rel
    for (size_t i = 0; i < LoadQueueRARSize; ++i) {
        if (rar_rel_set_mask_[i]) {
            rar_dirty_.mark(i);
            rar_next_[i].released = true;
        }
    }
    rar_freelist_.evalComb(rar_num_alloc, rar_free_mask);
    raw_freelist_.evalComb(raw_num_alloc, raw_free_mask);

    // Store S1 RAW violation detection -> exact 3-stage nuke_rollback + mdpTrain (LoadQueueRAW.scala:320-366)
    for (int s = 0; s < 2; ++s) {
        RollbackOutBundle rb3 = raw_rb_s3_[s];
        if (rb3.valid && robNeedFlush(rb3.robIdx, vlq_lastRedir_)) rb3.valid = false;
        io.nuke_rollback[s] = rb3;

        RollbackOutBundle rb2 = raw_rb_s2_[s];
        if (rb2.valid && robNeedFlush(rb2.robIdx, vlq_lastRedir_)) rb2.valid = false;
        raw_rb_s3_next_[s] = rb2;

        RollbackOutBundle rb1 = raw_rb_s1_[s];
        if (rb1.valid && (robNeedFlush(rb1.robIdx, redir) || robNeedFlush(rb1.robIdx, vlq_lastRedir_))) {
            rb1.valid = false;
        }
        raw_rb_s2_next_[s] = rb1;

        RollbackOutBundle rb0{};
        const auto &sa = io.storeAddrIn[s];
        if (sa.valid && !sa.miss) {
            uint16_t st_mask = sa.mask;
            for (size_t i = 0; i < LoadQueueRAWSize; ++i) {
                const auto &re = raw_[i];
                if (!re.allocated || !re.datavalid || raw_will_revoke[i] || robNeedFlush(re.robIdx, redir)) continue;
                // LoadQueueRAW.scala:324-333: violationCheckLine compares paddr[27:6], else paddr[27:4]
                const bool paddr_match = sa.wlineflag
                    ? (((re.paddr >> 6) & 0x3FFFFFULL) == ((sa.paddr >> 6) & 0x3FFFFFULL))
                    : (((re.paddr >> 4) & 0xFFFFFFULL) == ((sa.paddr >> 4) & 0xFFFFFFULL));
                if (sa.robIdx < re.robIdx && paddr_match && ((re.mask & st_mask) != 0)) {
                    if (!rb0.valid || re.robIdx < rb0.robIdx) {
                        rb0.valid       = true;
                        rb0.robIdx      = re.robIdx;
                        rb0.ftqIdx      = re.ftqPtr;
                        rb0.ftqOffset   = re.ftqOffset;
                        rb0.isRVC       = re.isRVC;
                        rb0.stFtqIdx    = sa.ftqPtr;
                        rb0.stFtqOffset = sa.ftqOffset;
                        rb0.stIsRVC     = sa.isRVC;
                        rb0.level       = 1; // flushItself on offending younger load
                    }
                }
            }
        }
        raw_rb_s1_next_[s] = rb0;
    }
    io.mdpTrain = {};
    if (io.nuke_rollback[0].valid || io.nuke_rollback[1].valid) {
        bool pick1 = io.nuke_rollback[1].valid &&
                     (!io.nuke_rollback[0].valid || (io.nuke_rollback[1].robIdx < io.nuke_rollback[0].robIdx));
        const auto &sel = pick1 ? io.nuke_rollback[1] : io.nuke_rollback[0];
        io.mdpTrain.valid       = true;
        io.mdpTrain.ftqIdx      = sel.ftqIdx;
        io.mdpTrain.ftqOffset   = sel.ftqOffset;
        io.mdpTrain.isRVC       = sel.isRVC;
        io.mdpTrain.stFtqIdx    = sel.stFtqIdx;
        io.mdpTrain.stFtqOffset = sel.stFtqOffset;
        io.mdpTrain.stIsRVC     = sel.stIsRVC;
    }
    io.nack_rollback = lqu_nack_rb_reg_;
    lqu_nack_rb_next_ = {};

    // ========================================================================
    // 6. LoadQueueUncache (4 entries) + Bypass S0..S2 + LsqWrapper Uncache Arbiter
    // ========================================================================
    lqu_pendingPtr_next_ = io.rob_pendingPtr;

    std::array<bool, LoadQueueUncacheSize> lqu_free_mask{};

    // Cancel flushed LQUncache entries (exact LoadQueueUncache.scala:85-169)
    for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
        if (!lqu_[u].valid) continue;
        const bool nf = robNeedFlush(lqu_[u].robIdx, redir);
        if (lqu_[u].state == 0 || lqu_[u].state == 1 || lqu_[u].state == 4) {
            if (nf) {
                lqu_next_[u]     = LqUncacheEntry{};
                lqu_free_mask[u] = true;
            }
        } else if (lqu_[u].state == 3) {
            if (nf || lqu_[u].needFlushReg) {
                lqu_next_[u]     = LqUncacheEntry{};
                lqu_free_mask[u] = true;
            }
        } else if (lqu_[u].state == 2) {
            if (nf) {
                lqu_next_[u].needFlushReg = true;
            }
        }
    }

    // S2 enqueue allocation & full rollback detection via FreeList (LoadQueueUncache.scala:344-374, 593-623)
    uint8_t lqu_num_alloc = 0;
    {
        RollbackOutBundle oldest_rb{};
        uint8_t enq_offset = 0;
        for (int w = 0; w < 3; ++w) {
            const auto &s2e = lqu_s2_enq_[w];
            if (!s2e.valid) continue;
            if (robNeedFlush(s2e.entry.robIdx, redir) || robNeedFlush(s2e.entry.robIdx, vlq_lastRedir_)) continue;
            bool can_alloc = lqu_freelist_.canAllocReg[enq_offset];
            uint8_t slot   = lqu_freelist_.allocateSlot(enq_offset);
            ++enq_offset;
            if (can_alloc && slot < LoadQueueUncacheSize) {
                lqu_next_[slot] = s2e.entry;
                ++lqu_num_alloc;
            } else {
                if (!oldest_rb.valid || s2e.entry.robIdx < oldest_rb.robIdx) {
                    oldest_rb.valid     = true;
                    oldest_rb.robIdx    = s2e.entry.robIdx;
                    oldest_rb.ftqIdx    = s2e.ftqPtr;
                    oldest_rb.ftqOffset = s2e.ftqOffset;
                    oldest_rb.isRVC     = s2e.isRVC;
                    oldest_rb.level     = 1; // RedirectLevel.flush (flushItself)
                }
            }
        }
        if (oldest_rb.valid &&
            !robNeedFlush(oldest_rb.robIdx, redir) &&
            !robNeedFlush(oldest_rb.robIdx, vlq_lastRedir_) &&
            !robNeedFlush(oldest_rb.robIdx, vlq_lastLastRedir_)) {
            lqu_nack_rb_next_ = oldest_rb;
        }
    }

    // LoadQueueUncache.scala:173, 388, 444: mmioSelect blocks ncReqArb whenever ANY MMIO entry is in s_req..s_wait!
    bool lqu_mmio_select = false;
    for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
        if (lqu_[u].valid && lqu_[u].state != 0 && !lqu_[u].nc) {
            lqu_mmio_select = true;
            break;
        }
    }

    // Advance LQUncache entries (idle -> req -> resp -> wakeup -> wait -> free on replay S0 match)
    bool mmio_req_valid = false;
    size_t mmio_req_idx = 0;
    uint16_t nc_req_valids = 0;
    bool mmio_wakeup_valid = false;
    LqPtr120 mmio_wakeup_lqIdx{};
    bool nc_wakeup_valid = false;
    LqPtr120 nc_wakeup_lqIdx{};

    for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
        const auto &ue = lqu_[u];
        if (!ue.valid) continue;
        const bool nf = robNeedFlush(ue.robIdx, redir);
        if (ue.state == 0) {
            if (!nf && (ue.nc || (ue.robIdx == lqu_pendingPtr_reg_))) {
                lqu_next_[u].state = 1;
            }
        } else if (ue.state == 1) {
            if (!nf) {
                if (!ue.nc) {
                    mmio_req_valid = true;
                    mmio_req_idx   = u;
                } else {
                    nc_req_valids |= static_cast<uint16_t>(1U << u);
                }
            }
        } else if (ue.state == 3) {
            if (!nf && !ue.needFlushReg) {
                bool fired = false;
                if (ue.nc && !nc_wakeup_valid) {
                    nc_wakeup_valid = true;
                    nc_wakeup_lqIdx = ue.lqIdx;
                    fired = true;
                } else if (!ue.nc && !mmio_wakeup_valid) {
                    mmio_wakeup_valid = true;
                    mmio_wakeup_lqIdx = ue.lqIdx;
                    fired = true;
                }
                if (fired) {
                    lqu_next_[u].state = 4;
                }
            }
        }
    }

    // LoadQueueUncache.scala:451 AddPipelineReg(uncacheReq, io.uncache.req, false.B)
    bool lqu_pipe_out_valid = false;
    UncacheWordReq lqu_pipe_out_bits{};
    bool lqu_pipe_in_r_dummy = false;
    lqu_req_pipe_.evalComb(false, UncacheWordReq{}, false, lqu_pipe_in_r_dummy, lqu_pipe_out_valid, lqu_pipe_out_bits);
    (void)lqu_pipe_in_r_dummy;

    // LsqWrapper Uncache Arbiter (s_idle=0, s_load=1, s_store=2)
    lsq_unc_state_next_ = lsq_unc_state_;
    bool select_lq = (lqu_pipe_out_valid && !st_unc_req_valid) ||
                     (lqu_pipe_out_valid && st_unc_req_valid && (lqu_pipe_out_bits.robIdx < head_psq.robIdx));

    bool lqu_pipe_out_ready = false;
    io.uncache_req_valid = false;
    io.uncache_req_bits  = {};
    if (lsq_unc_state_ == 0) {
        if (select_lq && lqu_pipe_out_valid) {
            io.uncache_req_valid = true;
            io.uncache_req_bits  = lqu_pipe_out_bits;
            lqu_pipe_out_ready   = io.uncache_req_ready;
            if (io.uncache_req_ready) {
                lsq_unc_state_next_ = (io.uncacheOutstanding && lqu_pipe_out_bits.nc) ? 0 : 1;
            }
        } else if (st_unc_req_valid) {
            io.uncache_req_valid = true;
            io.uncache_req_bits  = st_unc_req_bits;
            if (io.uncache_req_ready) {
                st_unc_state_next_  = st_unc_req_bits.nc ? 4 : 2;
                lsq_unc_state_next_ = (io.uncacheOutstanding && st_unc_req_bits.nc) ? 0 : 2;
            }
        }
    }

    const bool lqu_pipe_can_accept = !lqu_req_pipe_.valid.read() || lqu_pipe_out_ready;
    int nc_chosen_idx = lqu_nc_arb_.evalComb(nc_req_valids, !lqu_mmio_select && lqu_pipe_can_accept);
    bool lqu_req_valid = false;
    size_t lqu_req_idx = 0;
    if (lqu_mmio_select) {
        if (mmio_req_valid) {
            lqu_req_valid = true;
            lqu_req_idx   = mmio_req_idx;
        }
    } else if (nc_chosen_idx >= 0) {
        lqu_req_valid = true;
        lqu_req_idx   = static_cast<size_t>(nc_chosen_idx);
    }

    UncacheWordReq lqu_req_bits{};
    if (lqu_req_valid) {
        const auto &ue = lqu_[lqu_req_idx];
        lqu_req_bits.cmd  = MemOpCmd::M_XRD;
        lqu_req_bits.addr = ue.paddr;
        lqu_req_bits.vaddr = ue.vaddr;
        lqu_req_bits.mask = static_cast<uint8_t>((ue.mask >> (ue.paddr & 0x8ULL)) & 0xFFU);
        if (lqu_req_bits.mask == 0) lqu_req_bits.mask = static_cast<uint8_t>(ue.mask & 0xFFU);
        lqu_req_bits.id     = static_cast<uint8_t>(lqu_req_idx);
        lqu_req_bits.robIdx = ue.robIdx;
        lqu_req_bits.nc     = ue.nc;
        lqu_req_bits.memBackTypeMM = ue.memBackTypeMM;
    }

    bool lqu_pipe_in_ready = false;
    lqu_req_pipe_.evalComb(lqu_req_valid, lqu_req_bits, lqu_pipe_out_ready,
                           lqu_pipe_in_ready, lqu_pipe_out_valid, lqu_pipe_out_bits);
    if (lqu_req_valid && lqu_pipe_in_ready) {
        lqu_next_[lqu_req_idx].state = 2;
    }

    if (io.uncache_idResp_valid && io.uncache_idResp_bits.is2lq) {
        uint8_t uid = io.uncache_idResp_bits.mid & 0xFU;
        if (lqu_[uid].valid) {
            lqu_next_[uid].slaveAccept = true;
            lqu_next_[uid].sid         = io.uncache_idResp_bits.sid;
        }
    }

    io.uncache_resp_ready = true;
    if (io.uncache_resp_valid) {
        if (io.uncache_resp_bits.is2lq) {
            // Match sid or single in-flight LQUncache entry
            for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
                if (lqu_[u].valid && lqu_[u].state == 2 &&
                    lqu_[u].slaveAccept && lqu_[u].sid == io.uncache_resp_bits.id) {
                    const bool nf = robNeedFlush(lqu_[u].robIdx, redir);
                    if (nf || lqu_[u].needFlushReg) {
                        lqu_next_[u]     = LqUncacheEntry{};
                        lqu_free_mask[u] = true;
                    } else {
                        lqu_next_[u].resp_data  = io.uncache_resp_bits.data;
                        lqu_next_[u].resp_nderr = (io.uncache_resp_bits.denied || io.uncache_resp_bits.corrupt);
                        lqu_next_[u].state      = 3; // s_wakeup
                    }
                    break;
                }
            }
            if (lsq_unc_state_ == 1) lsq_unc_state_next_ = 0;
        } else {
            if (st_unc_state_ == 2) {
                st_unc_nderr_next_  = (io.uncache_resp_bits.denied || io.uncache_resp_bits.corrupt);
                st_has_af_next_     = io.uncache_resp_bits.denied;
                st_has_hw_err_next_ = io.uncache_resp_bits.corrupt;
                st_unc_state_next_  = 3; // writeback
            }
            if (lsq_unc_state_ == 2) lsq_unc_state_next_ = 0;
        }
    }

    // Uncache Bypass S0 -> S1 -> S2 to LoadUnit (LoadQueueUncache.scala:501-547)
    for (int w = 0; w < 3; ++w) {
        io.bypass[w].s1_valid = bypass_s1_[w].valid;
        io.bypass[w].s1_paddr = bypass_s1_[w].paddr;
        io.bypass[w].s2_valid = bypass_s2_[w].valid;
        io.bypass[w].s2_data  = bypass_s2_[w].data;
        io.bypass[w].s2_nderr = bypass_s2_[w].nderr;

        bypass_s2_next_[w] = {bypass_s1_[w].valid, bypass_s1_[w].data, bypass_s1_[w].nderr};

        BypassS1 b1n{};
        if (io.bypass[w].s0_valid) {
            for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
                if (lqu_[u].valid && lqu_[u].state == 4 && !robNeedFlush(lqu_[u].robIdx, redir) &&
                    lqu_[u].lqIdx == io.bypass[w].s0_lqIdx) {
                    b1n.valid = true;
                    b1n.paddr = lqu_[u].paddr;
                    b1n.data  = lqu_[u].resp_data;
                    b1n.nderr = lqu_[u].resp_nderr;
                    if (!io.ldExcpInfo.valid) {
                        io.ldExcpInfo.valid             = true;
                        io.ldExcpInfo.robIdx            = lqu_[u].robIdx;
                        io.ldExcpInfo.uopIdx            = 0;
                        io.ldExcpInfo.exceptionVec      = lqu_[u].resp_nderr ? (1U << ExcpIdx::loadAccessFault) : 0U;
                        io.ldExcpInfo.vaddr             = lqu_[u].fullva;
                        io.ldExcpInfo.gpaddr            = 0;
                        io.ldExcpInfo.isForVSnonLeafPTE = false;
                        io.ldExcpInfo.vaNeedExt         = true;
                        io.ldExcpInfo.isHyper           = false;
                    }
                    lqu_next_[u]     = LqUncacheEntry{};
                    lqu_free_mask[u] = true;
                    break;
                }
            }
        }
        bypass_s1_next_[w] = b1n;
    }
    lqu_freelist_.evalComb(lqu_num_alloc, lqu_free_mask);

    // ========================================================================
    // 7. LoadUnit S3 Writeback (ldin[0..2]) -> VLQ Commit, LQUncache Enq, LQR Enq/Free
    // ========================================================================
    io.ldin_ready = {true, true, true};

    for (int w = 0; w < 3; ++w) {
        const auto &lw = io.ldin[w];
        if (!lw.valid) continue;
        bool flushed = robNeedFlush(lw.robIdx, redir);

        // 7a. VLQ commit marking when load finishes without replay (and not uncache initial miss)
        if (!lw.rep_need_rep && lw.updateAddrValid && !lw.isvec && !flushed) {
            if (lw.lqIdx.value < VirtualLoadQueueSize) {
                vlq_dirty_.mark(lw.lqIdx.value);
                vlq_next_[lw.lqIdx.value].committed = true;
            }
        }

        // 7b. S1 stage into LoadQueueUncache s2_req (LoadQueueUncache.scala:335-356)
        if (lw.rep_mmioOrNc && !lw.hasException && !flushed) {
            LqUncacheEntry ue{};
            ue.valid         = true;
            ue.state         = 0;
            ue.robIdx        = lw.robIdx;
            ue.lqIdx         = lw.lqIdx;
            ue.fuOpType      = lw.fuOpType;
            ue.vaddr         = lw.vaddr;
            ue.fullva        = lw.fullva;
            ue.paddr         = lw.paddr;
            ue.mask          = lw.mask;
            ue.nc            = lw.rep_nonCacheable;
            ue.memBackTypeMM = lw.memBackTypeMM;
            lqu_s2_enq_next_[w] = {true, lw.ftqPtr, lw.ftqOffset, lw.isRVC, ue};
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = i + 1; j < 3; ++j) {
            bool swap_ij = (!lqu_s2_enq_next_[i].valid && lqu_s2_enq_next_[j].valid) ||
                           (lqu_s2_enq_next_[i].valid && lqu_s2_enq_next_[j].valid &&
                            (lqu_s2_enq_next_[j].entry.robIdx < lqu_s2_enq_next_[i].entry.robIdx));
            if (swap_ij) std::swap(lqu_s2_enq_next_[i], lqu_s2_enq_next_[j]);
        }
    }

    // ========================================================================
    // 8. LoadQueueReplay (120 entries, FreeList, Wakeups, modulo-3 Select S0..S2)
    // ========================================================================
    lqr_tlDLastValid_next_  = io.loadWakeup_valid;
    lqr_tlDLastMshrId_next_ = io.loadWakeup_mshrId;

    auto tlDHitNow = [&](uint8_t mid) -> bool {
        return (io.loadWakeup_valid[0] && io.loadWakeup_mshrId[0] == mid) ||
               (io.loadWakeup_valid[1] && io.loadWakeup_mshrId[1] == mid);
    };
    auto tlDHitLast = [&](uint8_t mid) -> bool {
        return (lqr_tlDLastValid_[0] && lqr_tlDLastMshrId_[0] == mid) ||
               (lqr_tlDLastValid_[1] && lqr_tlDLastMshrId_[1] == mid);
    };
    auto l2HintHit = [&](uint8_t mid) -> bool {
        return (io.l2_hint[0].valid && io.l2_hint[0].sourceId == mid) ||
               (io.l2_hint[1].valid && io.l2_hint[1].sourceId == mid);
    };
    auto l2HintIsKeyword = [&](uint8_t mid) -> bool {
        if (io.l2_hint[0].valid && io.l2_hint[0].sourceId == mid) return io.l2_hint[0].isKeyword;
        if (io.l2_hint[1].valid && io.l2_hint[1].sourceId == mid) return io.l2_hint[1].isKeyword;
        return false;
    };

    std::array<bool, LoadQueueReplaySize> s0_loadHintSelMask{};
    for (size_t j = 0; j < LoadQueueReplaySize; ++j) {
        const auto &ce = lqr_[j];
        bool wake = ce.allocated && !ce.scheduled &&
                    ((ce.cause & (1U << LoadReplayCause::C_DM)) != 0) &&
                    ce.blocking && !robNeedFlush(ce.robIdx, redir) &&
                    l2HintHit(ce.missMSHRId);
        if (wake) {
            s0_loadHintSelMask[j] = l2HintIsKeyword(ce.missMSHRId) ? ce.dataInLastBeat : !ce.dataInLastBeat;
        }
    }

    std::array<bool, LoadQueueReplaySize> lqr_free_mask{};
    const bool sq_empty_now = (vsq_deqPtr_ == vsq_enqPtr_) && (psq_deqPtr_ == psq_commitPtr_) && (psq_deqPtr_ == vsq_toPhysRetirePtr_);

    for (size_t j = 0; j < LoadQueueReplaySize; ++j) {
        if (!lqr_[j].allocated) continue;
        if (robNeedFlush(lqr_[j].robIdx, redir)) {
            lqr_dirty_.mark(j);
            lqr_next_[j].allocated = false;
            lqr_free_mask[j]       = true;
            continue;
        }
        if (!lqr_[j].blocking) continue;

        uint16_t c = lqr_[j].cause;
        bool unblock = false;
        if (c & (1U << LoadReplayCause::C_TM)) {
            if (io.tlb_hint_valid && (io.tlb_hint_full || io.tlb_hint_id == lqr_[j].tlbHintId)) unblock = true;
            if (lqr_[j].tlbHintId == 0xFFU) unblock = true;
        }
        if (c & (1U << LoadReplayCause::C_DM)) {
            if (tlDHitNow(lqr_[j].missMSHRId)) unblock = true;
            if (!lqr_[j].scheduled && l2HintHit(lqr_[j].missMSHRId)) unblock = true;
        }
        if (c & (1U << LoadReplayCause::C_FF)) {
            if (dr_ptr > lqr_[j].blockSqIdx || sq_empty_now ||
                psq_stDataReadyVec_[lqr_[j].blockSqIdx.value]) {
                unblock = true;
            }
            for (int s = 0; s < 2; ++s) {
                if (io.ooo_wakeupToLRQ_valid[2 + s] &&
                    io.ooo_wakeupToLRQ_sqIdx[2 + s] == lqr_[j].blockSqIdx) {
                    unblock = true;
                }
            }
        }
        if (c & (1U << LoadReplayCause::C_MA)) {
            if (ar_ptr > lqr_[j].blockSqIdx || sq_empty_now ||
                (!lqr_[j].strict && psq_stAddrReadyVec_[lqr_[j].blockSqIdx.value] && (lqr_[j].blockSqIdx < psq_upper))) {
                unblock = true;
            }
            for (int s = 0; s < 2; ++s) {
                if (io.ooo_wakeupToLRQ_valid[s] &&
                    io.ooo_wakeupToLRQ_sqIdx[s].withInPhysicalQueue(psq_deqPtr_) &&
                    io.ooo_wakeupToLRQ_sqIdx[s] == lqr_[j].blockSqIdx) {
                    unblock = true;
                }
            }
        }
        if (c & (1U << LoadReplayCause::C_SMF)) {
            if (lqr_[j].blockSqIdx <= psq_deqPtr_) unblock = true;
        }
        if (c & (1U << LoadReplayCause::C_UNCACHE)) {
            if ((mmio_wakeup_valid && mmio_wakeup_lqIdx == lqr_[j].lqIdx) ||
                (nc_wakeup_valid && nc_wakeup_lqIdx == lqr_[j].lqIdx)) unblock = true;
        }
        if (c & (1U << LoadReplayCause::C_RAR)) {
            if (!rar_freelist_.empty() || lqr_[j].lqIdx <= vlq_deqPtr_) unblock = true;
        }
        if (c & (1U << LoadReplayCause::C_RAW)) {
            if (!raw_freelist_.empty() || lqr_[j].blockSqIdx <= ar_ptr) unblock = true;
        }
        if (unblock) {
            lqr_dirty_.mark(j);
            lqr_next_[j].blocking = false;
        }
    }

    // Enqueue / update / free LQR entries from LoadUnit S3 (ldin[0..2]) using FreeList
    uint8_t lqr_num_alloc = 0;
    uint64_t next_seq = lqr_seq_;
    for (int w = 0; w < 3; ++w) {
        const auto &lw = io.ldin[w];
        if (!lw.valid) continue;
        bool cancel_enq = robNeedFlush(lw.robIdx, redir);
        bool need_enq   = !cancel_enq && lw.rep_need_rep;
        bool new_enq    = need_enq && !lw.isLoadReplay;

        if (lw.isLoadReplay) {
            if (!lw.rep_need_rep) {
                if (lw.schedIndex < LoadQueueReplaySize) {
                    lqr_dirty_.mark(lw.schedIndex);
                    lqr_next_[lw.schedIndex].allocated = false;
                    lqr_next_[lw.schedIndex].scheduled = false;
                    lqr_free_mask[lw.schedIndex]       = true;
                }
            } else if (!need_enq && lw.schedIndex < LoadQueueReplaySize) {
                lqr_dirty_.mark(lw.schedIndex);
                lqr_next_[lw.schedIndex].scheduled = false;
            }
        }

        if (need_enq) {
            uint16_t eff_cause = lw.rep_cause;

            uint8_t slot = lw.isLoadReplay ? lw.schedIndex : lqr_freelist_.allocateSlot(lqr_num_alloc);
            if (new_enq) ++lqr_num_alloc;

            if (slot < LoadQueueReplaySize) {
                lqr_dirty_.mark(slot);
                auto &re = lqr_next_[slot];
                re.allocated  = true;
                re.scheduled  = false;
                re.cause      = eff_cause;
                re.isNC       = lw.rep_nonCacheable && ((eff_cause & (1U << LoadReplayCause::C_UNCACHE)) != 0);
                if (lw.handledByMSHR) re.missMSHRId = lw.rep_mshr_id;
                re.tlbHintId  = lw.rep_tlb_full ? 0xFFU : lw.rep_tlb_id;
                re.strict     = ((eff_cause & (1U << LoadReplayCause::C_MA)) != 0) ? lw.loadWaitStrict : false;
                if (eff_cause & (1U << LoadReplayCause::C_MA)) re.blockSqIdx = lw.rep_addr_inv_sq_idx;
                else if (eff_cause & (1U << LoadReplayCause::C_FF)) re.blockSqIdx = lw.rep_data_inv_sq_idx;
                else re.blockSqIdx = lw.sqIdx;

                // Exact LoadQueueReplay.scala:831-858 initial blocking state
                bool blk = true;
                if (eff_cause & ((1U << LoadReplayCause::C_BC) |
                                 (1U << LoadReplayCause::C_NK) |
                                 (1U << LoadReplayCause::C_DR) |
                                 (1U << LoadReplayCause::C_WF))) {
                    blk = false;
                } else if (eff_cause & (1U << LoadReplayCause::C_TM)) {
                    bool hint_now = io.tlb_hint_valid && (io.tlb_hint_full || io.tlb_hint_id == lw.rep_tlb_id);
                    blk = !lw.rep_tlb_full && !hint_now;
                } else if (eff_cause & (1U << LoadReplayCause::C_DM)) {
                    if (lw.handledByMSHR) {
                        blk = !tlDHitNow(lw.rep_mshr_id) && !tlDHitLast(lw.rep_mshr_id);
                    }
                }
                re.blocking = blk;

                re.robIdx         = lw.robIdx;
                re.uopIdx         = lw.uopIdx;
                re.lqIdx          = lw.lqIdx;
                re.sqIdx          = lw.sqIdx;
                re.ftqPtr         = lw.ftqPtr;
                re.ftqOffset      = lw.ftqOffset;
                re.fuType         = lw.fuType;
                re.fuOpType       = lw.fuOpType;
                re.pdest          = lw.pdest;
                re.rfWen          = lw.rfWen;
                re.fpWen          = lw.fpWen;
                re.vecWen         = lw.vecWen;
                re.v0Wen          = lw.v0Wen;
                re.vlWen          = lw.vlWen;
                re.loadWaitBit    = lw.loadWaitBit;
                re.loadWaitStrict = lw.loadWaitStrict;
                re.waitForRobIdx  = lw.waitForRobIdx;
                re.ssid           = lw.ssid;
                re.storeSetHit    = lw.storeSetHit;
                re.isRVC          = lw.isRVC;
                re.dataInLastBeat  = ((lw.paddr >> 5) & 1ULL) != 0;
                re.vaddr           = lw.vaddr;
                re.mask            = lw.mask;
                re.isvec           = lw.isvec;
                re.is128bit        = lw.is128bit;
                re.elemIdx         = lw.elemIdx;
                re.alignedType     = lw.alignedType;
                re.mbIndex         = lw.mbIndex;
                re.reg_offset      = lw.reg_offset;
                re.elemIdxInsideVd = lw.elemIdxInsideVd;
                re.usSecondInv     = lw.usSecondInv;
                re.vecActive       = lw.vecActive;
                re.vpu_vstart      = lw.vpu_vstart;
                re.vpu_veew        = lw.vpu_veew;
                if (new_enq) re.enqSeq = next_seq++;
            }
        }
    }
    lqr_seq_next_ = next_seq;
    lqr_freelist_.evalComb(lqr_num_alloc, lqr_free_mask);

    // LQR Stage 2 -> io.replay_out[0..2], Stage 1 -> Stage 2, Stage 0 -> Stage 1
    static constexpr uint8_t ColdDownThreshold = 12;
    for (int rem = 0; rem < 3; ++rem) {
        // S2 output
        auto &ro = io.replay_out[rem];
        bool s2_cancel = lqr_s2_[rem].valid && robNeedFlush(lqr_s2_[rem].entry.robIdx, redir);
        { bool rdy = ro.ready; ro = {}; ro.ready = rdy; }
        if (lqr_s2_[rem].valid && !s2_cancel) {
            const auto &e  = lqr_s2_[rem].entry;
            uint8_t sz     = static_cast<uint8_t>(e.fuOpType & 0x3U);
            ro.valid       = true;
            ro.hiPrio      = ((e.cause & ((1U << LoadReplayCause::C_DM) | (1U << LoadReplayCause::C_UNCACHE))) != 0);
            ro.robIdx      = e.robIdx;
            ro.uopIdx      = e.uopIdx;
            ro.lqIdx       = e.lqIdx;
            ro.sqIdx       = e.sqIdx;
            ro.ftqPtr      = e.ftqPtr;
            ro.ftqOffset   = e.ftqOffset;
            ro.fuType      = e.fuType;
            ro.fuOpType    = e.fuOpType;
            ro.pdest       = e.pdest;
            ro.rfWen       = e.rfWen;
            ro.fpWen       = e.fpWen;
            ro.vecWen      = e.vecWen;
            ro.v0Wen       = e.v0Wen;
            ro.vlWen       = e.vlWen;
            ro.loadWaitBit = e.loadWaitBit;
            ro.loadWaitStrict = e.loadWaitStrict;
            ro.waitForRobIdx  = e.waitForRobIdx;
            ro.ssid        = e.ssid;
            ro.storeSetHit = e.storeSetHit;
            ro.isRVC       = e.isRVC;
            ro.vaddr           = e.vaddr;
            ro.size            = e.isvec ? e.alignedType : sz;
            ro.mask            = e.isvec ? e.mask : genVWmask16(e.vaddr, sz);
            ro.mshrId          = e.missMSHRId;
            ro.replayQueueIdx  = lqr_s2_[rem].idx;
            ro.cause           = e.cause;
            ro.forwardDChannel = ((e.cause & (1U << LoadReplayCause::C_DM)) != 0);
            ro.uncacheReplay   = ((e.cause & (1U << LoadReplayCause::C_UNCACHE)) != 0);
            ro.ncReplay        = ro.uncacheReplay && e.isNC;
            ro.isvec           = e.isvec;
            ro.elemIdx         = e.elemIdx;
            ro.mbIndex         = e.mbIndex;
            ro.reg_offset      = e.reg_offset;
            ro.elemIdxInsideVd = e.elemIdxInsideVd;
            ro.usSecondInv     = e.usSecondInv;
            ro.vecActive       = e.vecActive;
            ro.vpu_vstart      = e.vpu_vstart;
            ro.vpu_veew        = e.vpu_veew;
        }

        bool replay_fired = ro.valid && io.replay_out[rem].ready;
        lqr_lastReplay_next_[rem] = replay_fired;

        // Exact LoadQueueReplay.scala:633-640, 729-738 4-bit coldCounter
        bool cold_down_now = (lqr_coldCnt_[rem] >= ColdDownThreshold);
        if (lqr_lastReplay_[rem] && replay_fired) {
            lqr_coldCnt_next_[rem] = static_cast<uint8_t>((lqr_coldCnt_[rem] + 1U) & 0xFU);
        } else if (cold_down_now) {
            lqr_coldCnt_next_[rem] = static_cast<uint8_t>((lqr_coldCnt_[rem] + 1U) & 0xFU);
        } else {
            lqr_coldCnt_next_[rem] = 0;
        }

        bool can_fire_cold = (lqr_coldCnt_[rem] < ColdDownThreshold);
        bool s1_cancel = robNeedFlush(lqr_[lqr_s1_[rem].idx].robIdx, redir) ||
                         robNeedFlush(lqr_[lqr_s1_[rem].idx].robIdx, lqr_prevRedir_);
        bool s1_val = lqr_s1_[rem].valid && !s1_cancel && lqr_[lqr_s1_[rem].idx].allocated;
        bool s1_can_go = (can_fire_cold && (!lqr_s2_[rem].valid || replay_fired)) || s2_cancel;

        if (s1_can_go || replay_fired) {
            lqr_s2_next_[rem].valid = s1_can_go ? s1_val : false;
        }
        if (s1_can_go) {
            lqr_s2_next_[rem].idx   = lqr_s1_[rem].idx;
            lqr_s2_next_[rem].entry = lqr_[lqr_s1_[rem].idx];
        }

        bool s0_can_go = s1_can_go || s1_cancel;
        if (s0_can_go) {
            // Exact LoadQueueReplay.scala:525-628 selection in bank `rem`:
            // 1. issOldest: lqIdx == ldWbPtr (exact head), else lqIdx in {ldWbPtr+1..3}, with l2HintFirst priority
            // 2. ageOldest: oldest enqSeq within highest active priority tier (HintSel > HiPrio > LoPrio)
            int oldest0_hint_j = -1;
            int oldest0_j      = -1;
            int older13_hint_j = -1;
            int older13_j      = -1;
            int hint_age_j     = -1;
            int hi_age_j       = -1;
            int lo_age_j       = -1;
            for (size_t j = rem; j < LoadQueueReplaySize; j += 3) {
                const auto &ce = lqr_[j];
                bool is_hint = s0_loadHintSelMask[j];
                bool unblocked_cand = ce.allocated && !ce.scheduled && !ce.blocking;
                bool is_hi = unblocked_cand &&
                             ((ce.cause & ((1U << LoadReplayCause::C_DM) |
                                           (1U << LoadReplayCause::C_FF) |
                                           (1U << LoadReplayCause::C_UNCACHE))) != 0);
                bool is_lo = unblocked_cand &&
                             ((ce.cause & ((1U << LoadReplayCause::C_DM) |
                                           (1U << LoadReplayCause::C_FF))) == 0);
                if (!is_hint && !is_hi && !is_lo) continue;

                if (ce.lqIdx == vlq_deqPtr_) {
                    if (oldest0_j < 0) oldest0_j = static_cast<int>(j);
                    if (is_hint && oldest0_hint_j < 0) oldest0_hint_j = static_cast<int>(j);
                } else if (ce.lqIdx == (vlq_deqPtr_ + 1) ||
                           ce.lqIdx == (vlq_deqPtr_ + 2) ||
                           ce.lqIdx == (vlq_deqPtr_ + 3)) {
                    if (older13_j < 0) older13_j = static_cast<int>(j);
                    if (is_hint && older13_hint_j < 0) older13_hint_j = static_cast<int>(j);
                }

                if (is_hint) {
                    if (hint_age_j < 0 || ce.enqSeq < lqr_[hint_age_j].enqSeq) hint_age_j = static_cast<int>(j);
                }
                if (is_hi) {
                    if (hi_age_j < 0 || ce.enqSeq < lqr_[hi_age_j].enqSeq) hi_age_j = static_cast<int>(j);
                } else if (is_lo) {
                    if (lo_age_j < 0 || ce.enqSeq < lqr_[lo_age_j].enqSeq) lo_age_j = static_cast<int>(j);
                }
            }
            int iss_oldest_j = -1;
            if (oldest0_j >= 0) {
                iss_oldest_j = (oldest0_hint_j >= 0) ? oldest0_hint_j : oldest0_j;
            } else if (older13_j >= 0) {
                iss_oldest_j = (older13_hint_j >= 0) ? older13_hint_j : older13_j;
            }
            int age_oldest_j = (hint_age_j >= 0) ? hint_age_j :
                               (hi_age_j   >= 0) ? hi_age_j   : lo_age_j;
            int best_j = (iss_oldest_j >= 0) ? iss_oldest_j : age_oldest_j;
            if (best_j >= 0) {
                lqr_s1_next_[rem] = {true, static_cast<uint8_t>(best_j)};
                lqr_dirty_.mark(static_cast<size_t>(best_j));
                lqr_next_[best_j].scheduled = true;
            } else {
                lqr_s1_next_[rem] = {false, 0};
            }
        }
    }
    lqr_prevRedir_next_ = redir;

    // ========================================================================
    // 9. Drive LsqWrapper Status & EnqCtrl Outputs
    // ========================================================================
    io.lqDeq_valid      = vlq_lqDeq_valid_reg_;
    io.lqDeq_bits       = vlq_lqDeq_bits_reg_;
    io.sqDeq_valid      = psq_sqDeq_v_reg_;
    io.sqDeq_bits       = psq_sqDeq_b_reg_;
    io.lqRedirect_valid = vlq_lqRedir_valid_reg_;
    io.lqRedirect_bits  = vlq_lqRedir_bits_reg_;
    io.sqRedirect_valid = vsq_redir_d3_;
    io.sqRedirect_bits  = vsq_redirPtr_reg_;
    io.lqRecoverStall   = vlq_recoverStall_reg_;
    io.sqRecoverStall   = (vsq_state_ != 0) || vsq_redir_d2_ || vsq_redir_d3_;

    io.lqDeqPtr = vlq_deqPtr_;
    io.sqDeqPtr = psq_deqPtr_;
    io.lqFull   = !vlq_allow_enq;
    io.sqFull   = !psq_allow_enq;
    io.lqEmpty  = vlq_empty_reg_;
    io.sqEmpty  = (vsq_deqPtr_ == vsq_enqPtr_) && (psq_deqPtr_ == psq_commitPtr_) && (psq_deqPtr_ == vsq_toPhysRetirePtr_);

    bool any_lqu_busy = false;
    for (size_t u = 0; u < LoadQueueUncacheSize; ++u) {
        if (lqu_[u].valid && lqu_[u].state != 0 && !lqu_[u].nc) any_lqu_busy = true;
    }
    mmio_busy_next_ = any_lqu_busy || (st_unc_state_ != 0);
    io.mmioBusy     = mmio_busy_reg_;
}

void LSQ::posedge() {
    if (in_reset_) return;

    vlq_dirty_.commit(vlq_, vlq_next_);
    vlq_enqPtr_          = vlq_enqPtr_next_;
    vlq_deqPtr_          = vlq_deqPtr_next_;
    vlq_lastCommitCount_ = vlq_lastCommitCount_next_;
    vlq_lqDeq_bits_reg_  = vlq_lqDeq_bits_next_;
    vlq_lqDeq_valid_reg_ = vlq_lqDeq_valid_next_;
    vlq_lastRedir_       = vlq_lastRedir_next_;
    vlq_lastLastRedir_   = vlq_lastLastRedir_next_;
    vlq_lastNeedCancel_  = vlq_lastNeedCancel_next_;
    vlq_lastEnqCancel_   = vlq_lastEnqCancel_next_;
    vlq_redirectCancelCount_ = vlq_redirectCancelCount_next_;
    vlq_lqRedir_valid_reg_ = vlq_lqRedir_valid_next_;
    vlq_lqRedir_bits_reg_  = vlq_lqRedir_bits_next_;
    vlq_recoverStall_reg_  = vlq_recoverStall_next_;
    vlq_empty_reg_         = vlq_empty_next_;

    rar_dirty_.commit(rar_, rar_next_);
    rar_freelist_.posedge();
    rar_rel_d1_valid_ = rar_rel_d1_valid_next_;
    rar_rel_d2_valid_ = rar_rel_d2_valid_next_;
    rar_rel_d1_paddr_ = rar_rel_d1_paddr_next_;
    rar_rel_set_mask_ = rar_rel_set_mask_next_;
    raw_dirty_.commit(raw_, raw_next_);
    raw_freelist_.posedge();
    raw_rb_s1_   = raw_rb_s1_next_;
    raw_rb_s2_   = raw_rb_s2_next_;
    raw_rb_s3_   = raw_rb_s3_next_;
    viol_s2_reg_   = viol_s2_next_;
    rar_last_acc_  = rar_last_acc_next_;
    rar_last_idx_  = rar_last_idx_next_;
    rar_last2_acc_ = rar_last2_acc_next_;
    rar_last2_idx_ = rar_last2_idx_next_;
    raw_last_acc_  = raw_last_acc_next_;
    raw_last_idx_  = raw_last_idx_next_;
    raw_last2_acc_ = raw_last2_acc_next_;
    raw_last2_idx_ = raw_last2_idx_next_;

    lqr_dirty_.commit(lqr_, lqr_next_);
    lqr_freelist_.posedge();
    lqr_seq_       = lqr_seq_next_;
    lqr_tlDLastValid_  = lqr_tlDLastValid_next_;
    lqr_tlDLastMshrId_ = lqr_tlDLastMshrId_next_;
    lqr_s1_        = lqr_s1_next_;
    lqr_s2_        = lqr_s2_next_;
    lqr_coldCnt_   = lqr_coldCnt_next_;
    lqr_lastReplay_ = lqr_lastReplay_next_;
    lqr_prevRedir_ = lqr_prevRedir_next_;

    lqu_                = lqu_next_;
    lqu_freelist_.posedge();
    lqu_nc_arb_.posedge();
    lqu_s2_enq_         = lqu_s2_enq_next_;
    lqu_nack_rb_reg_    = lqu_nack_rb_next_;
    lqu_pendingPtr_reg_ = lqu_pendingPtr_next_;
    lqu_req_pipe_.posedge();
    bypass_s1_          = bypass_s1_next_;
    bypass_s2_          = bypass_s2_next_;

    vsq_dirty_.commit(vsq_, vsq_next_);
    vsq_enqPtr_             = vsq_enqPtr_next_;
    vsq_deqPtr_             = vsq_deqPtr_next_;
    vsq_preCommitPtr_       = vsq_preCommitPtr_next_;
    vsq_physEnqPtr_         = vsq_physEnqPtr_next_;
    vsq_toPhysRetirePtr_    = vsq_toPhysRetirePtr_next_;
    vsq_robHeadPtr_         = vsq_robHeadPtr_next_;
    vsq_state_              = vsq_state_next_;
    vsq_allowEnq_reg_       = vsq_allowEnq_next_;
    vsq_redir_d1_           = vsq_redir_d1_next_;
    vsq_redir_d2_           = vsq_redir_d2_next_;
    vsq_redir_d3_           = vsq_redir_d3_next_;
    vsq_redirBits_reg_      = vsq_redirBits_next_;
    vsq_redirPtr_reg_       = vsq_redirPtr_next_;
    vsq_retireValid_reg_    = vsq_retireValid_next_;
    vsq_retireNum_reg_      = vsq_retireNum_next_;
    vsq_preCommitValid_reg_ = vsq_preCommitValid_next_;
    vsq_preCommitSqPtr_reg_ = vsq_preCommitSqPtr_next_;

    psq_dirty_.commit(psq_, psq_next_);
    psq_deqPtr_            = psq_deqPtr_next_;
    psq_rdataPtr_          = psq_rdataPtr_next_;
    psq_commitPtr_         = psq_commitPtr_next_;
    psq_addrReadyPtr_      = psq_addrReadyPtr_next_;
    psq_dataReadyPtr_      = psq_dataReadyPtr_next_;
    psq_stAddrReadyVec_    = psq_stAddrReadyVec_next_;
    psq_stDataReadyVec_    = psq_stDataReadyVec_next_;
    psq_virtValidCnt_reg_  = psq_virtValidCnt_next_;
    psq_forceWrite_reg_    = psq_forceWrite_next_;
    psq_preCommit_v_reg_   = psq_preCommit_v_next_;
    psq_preCommit_ptr_reg_ = psq_preCommit_ptr_next_;
    psq_redir_d4_          = psq_redir_d4_next_;
    psq_redirPtr_d4_       = psq_redirPtr_d4_next_;

    ensbuf_q_.posedge();
    uq_        = uq_next_;
    uq_alloc_  = uq_alloc_next_;
    uq_enqPtr_ = uq_enqPtr_next_;
    uq_deqPtr_ = uq_deqPtr_next_;
    psq_deqMove_d1_  = psq_deqMove_d1_next_;
    psq_deqMove0_d1_ = psq_deqMove0_d1_next_;
    psq_sqDeq_v_reg_ = psq_sqDeq_v_next_;
    psq_sqDeq_b_reg_ = psq_sqDeq_b_next_;

    st_unc_state_  = st_unc_state_next_;
    st_unc_nderr_  = st_unc_nderr_next_;
    cbo_state_     = cbo_state_next_;
    st_has_hw_err_ = st_has_hw_err_next_;
    st_has_af_     = st_has_af_next_;

    sq_fwd_s1_ = sq_fwd_s1_next_;
    sq_fwd_s2_ = sq_fwd_s2_next_;

    lsq_unc_state_ = lsq_unc_state_next_;
    mmio_busy_reg_ = mmio_busy_next_;

    legacy_vlq_count_ = static_cast<int>(LqPtr120::distanceBetween(vlq_enqPtr_, vlq_deqPtr_));
    legacy_sq_count_  = static_cast<int>(vsq_physEnqPtr_.distanceBetween(psq_deqPtr_));
}

bool LSQ::allocLoad(uint16_t /*rob_idx*/, uint8_t /*pdest*/, uint16_t& vlq_idx) {
    if (legacy_vlq_count_ >= static_cast<int>(VirtualLoadQueueSize)) return false;
    vlq_idx = static_cast<uint16_t>(legacy_vlq_count_++);
    return true;
}

bool LSQ::allocStore(uint16_t /*rob_idx*/, uint16_t& sq_idx) {
    if (legacy_sq_count_ >= static_cast<int>(StoreQueuePhysicalSize)) return false;
    sq_idx = static_cast<uint16_t>(legacy_sq_count_++);
    return true;
}

void LSQ::rollback() {
    legacy_vlq_count_ = 0;
    legacy_sq_count_  = 0;
}

void LSQ::flush() {
    reset(true);
    reset(false);
}

} // namespace gem5::kmhv3
