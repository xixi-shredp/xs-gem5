#include "cpu/kmhv3/mem/memblock.hh"

namespace gem5::kmhv3 {

namespace {

inline bool samePmpResp(const PMPRespBundle& a, const PMPRespBundle& b) noexcept {
    return a.ld == b.ld && a.st == b.st && a.instr == b.instr &&
           a.mmio == b.mmio && a.atomic == b.atomic;
}

inline bool sameL1TlbResp(const L1TlbResp& a, const L1TlbResp& b) noexcept {
    return a.valid == b.valid && a.paddr == b.paddr && a.gpaddr == b.gpaddr &&
           a.fullva == b.fullva && a.pbmt == b.pbmt && a.miss == b.miss &&
           a.fastMiss == b.fastMiss && a.ptwBack == b.ptwBack &&
           a.isForVSnonLeafPTE == b.isForVSnonLeafPTE && a.vaNeedExt == b.vaNeedExt &&
           a.isHyper == b.isHyper && a.pf_ld == b.pf_ld && a.pf_st == b.pf_st &&
           a.pf_instr == b.pf_instr && a.gpf_ld == b.gpf_ld && a.gpf_st == b.gpf_st &&
           a.gpf_instr == b.gpf_instr && a.af_ld == b.af_ld && a.af_st == b.af_st &&
           a.af_instr == b.af_instr;
}

inline bool samePtwSectorResp(const PtwSectorRespBundle& a, const PtwSectorRespBundle& b) noexcept {
    return a.s2xlate == b.s2xlate && a.getGpa == b.getGpa &&
           a.s1_entry_tag == b.s1_entry_tag && a.s1_entry_asid == b.s1_entry_asid &&
           a.s1_entry_vmid == b.s1_entry_vmid && a.s1_entry_n == b.s1_entry_n &&
           a.s1_entry_pbmt == b.s1_entry_pbmt && a.s1_entry_perm_d == b.s1_entry_perm_d &&
           a.s1_entry_perm_a == b.s1_entry_perm_a && a.s1_entry_perm_g == b.s1_entry_perm_g &&
           a.s1_entry_perm_u == b.s1_entry_perm_u && a.s1_entry_perm_x == b.s1_entry_perm_x &&
           a.s1_entry_perm_w == b.s1_entry_perm_w && a.s1_entry_perm_r == b.s1_entry_perm_r &&
           a.s1_entry_level == b.s1_entry_level && a.s1_entry_v == b.s1_entry_v &&
           a.s1_entry_ppn == b.s1_entry_ppn && a.s1_addr_low == b.s1_addr_low &&
           a.s1_ppn_low == b.s1_ppn_low && a.s1_valididx == b.s1_valididx &&
           a.s1_pteidx == b.s1_pteidx && a.s1_pf == b.s1_pf && a.s1_af == b.s1_af &&
           a.s2_entry_tag == b.s2_entry_tag && a.s2_entry_vmid == b.s2_entry_vmid &&
           a.s2_entry_n == b.s2_entry_n && a.s2_entry_pbmt == b.s2_entry_pbmt &&
           a.s2_entry_ppn == b.s2_entry_ppn && a.s2_entry_perm_d == b.s2_entry_perm_d &&
           a.s2_entry_perm_a == b.s2_entry_perm_a && a.s2_entry_perm_g == b.s2_entry_perm_g &&
           a.s2_entry_perm_u == b.s2_entry_perm_u && a.s2_entry_perm_x == b.s2_entry_perm_x &&
           a.s2_entry_perm_w == b.s2_entry_perm_w && a.s2_entry_perm_r == b.s2_entry_perm_r &&
           a.s2_entry_level == b.s2_entry_level && a.s2_gpf == b.s2_gpf &&
           a.s2_gaf == b.s2_gaf && a.memidx_is_ld == b.memidx_is_ld &&
           a.memidx_is_st == b.memidx_is_st && a.memidx_idx == b.memidx_idx;
}

inline bool sameMmioStoreWb(const MmioStoreWbBundle& a, const MmioStoreWbBundle& b) noexcept {
    // Compare all producer-driven fields; exclude ready (driven by StoreUnits).
    return a.valid == b.valid && a.robIdx == b.robIdx && a.sqIdx == b.sqIdx &&
           a.paddr == b.paddr && a.vaddr == b.vaddr && a.isMMIO == b.isMMIO &&
           a.isNCIO == b.isNCIO && a.isRVC == b.isRVC && a.nderr == b.nderr &&
           a.hwerr == b.hwerr;
}

inline bool sameLoadReplayIssue(const LoadReplayIssueReq& a, const LoadReplayIssueReq& b) noexcept {
    // Compare all LSQ-driven fields; exclude ready (driven by LoadUnits).
    return a.valid == b.valid && a.hiPrio == b.hiPrio && a.robIdx == b.robIdx &&
           a.uopIdx == b.uopIdx && a.lqIdx == b.lqIdx && a.sqIdx == b.sqIdx &&
           a.ftqPtr == b.ftqPtr && a.ftqOffset == b.ftqOffset && a.fuType == b.fuType &&
           a.fuOpType == b.fuOpType && a.pdest == b.pdest && a.rfWen == b.rfWen &&
           a.fpWen == b.fpWen && a.vecWen == b.vecWen && a.v0Wen == b.v0Wen &&
           a.vlWen == b.vlWen && a.loadWaitBit == b.loadWaitBit &&
           a.loadWaitStrict == b.loadWaitStrict && a.waitForRobIdx == b.waitForRobIdx &&
           a.ssid == b.ssid && a.storeSetHit == b.storeSetHit && a.isRVC == b.isRVC &&
           a.vaddr == b.vaddr && a.size == b.size && a.mask == b.mask &&
           a.mshrId == b.mshrId && a.replayQueueIdx == b.replayQueueIdx &&
           a.cause == b.cause && a.forwardDChannel == b.forwardDChannel &&
           a.uncacheReplay == b.uncacheReplay && a.ncReplay == b.ncReplay &&
           a.isvec == b.isvec && a.elemIdx == b.elemIdx && a.mbIndex == b.mbIndex &&
           a.reg_offset == b.reg_offset && a.elemIdxInsideVd == b.elemIdxInsideVd &&
           a.usSecondInv == b.usSecondInv && a.vecActive == b.vecActive &&
           a.vpu_vstart == b.vpu_vstart && a.vpu_veew == b.vpu_veew;
}

inline bool sameSqForwardOut(const SqForwardQueryIO& a, const SqForwardQueryIO& b) noexcept {
    return a.s2_valid == b.s2_valid && a.s2_forwardMask == b.s2_forwardMask &&
           a.s2_forwardData == b.s2_forwardData &&
           a.s2_addrInvalid_valid == b.s2_addrInvalid_valid &&
           a.s2_addrInvalid_sqIdx == b.s2_addrInvalid_sqIdx &&
           a.s2_dataInvalid_valid == b.s2_dataInvalid_valid &&
           a.s2_dataInvalid_sqIdx == b.s2_dataInvalid_sqIdx &&
           a.s2_forwardInvalid == b.s2_forwardInvalid &&
           a.s2_matchInvalid == b.s2_matchInvalid;
}

inline bool sameUncacheBypassOut(const UncacheBypassQueryIO& a, const UncacheBypassQueryIO& b) noexcept {
    return a.s1_valid == b.s1_valid && a.s1_paddr == b.s1_paddr &&
           a.s2_valid == b.s2_valid && a.s2_data == b.s2_data &&
           a.s2_nderr == b.s2_nderr;
}

inline bool sameUncacheFwdS2(const UncacheForwardRespS2& a, const UncacheForwardRespS2& b) noexcept {
    return a.valid == b.valid && a.forwardData == b.forwardData &&
           a.forwardMask == b.forwardMask && a.matchInvalid == b.matchInvalid;
}

inline bool sameSbufferFwdS2(const SbufferForwardRespS2& a, const SbufferForwardRespS2& b) noexcept {
    return a.valid == b.valid && a.forwardData == b.forwardData &&
           a.forwardMask == b.forwardMask && a.matchInvalid == b.matchInvalid;
}

inline bool sameUncacheWordResp(const UncacheWordResp& a, const UncacheWordResp& b) noexcept {
    return a.data == b.data && a.id == b.id && a.nc == b.nc &&
           a.is2lq == b.is2lq && a.denied == b.denied && a.corrupt == b.corrupt;
}

inline bool sameUncacheIdResp(const UncacheIdResp& a, const UncacheIdResp& b) noexcept {
    return a.mid == b.mid && a.sid == b.sid && a.is2lq == b.is2lq && a.nc == b.nc;
}

inline bool sameMainPipeAmoResp(const MainPipeAmoResp& a, const MainPipeAmoResp& b) noexcept {
    return a.data == b.data && a.data_hi == b.data_hi && a.id == b.id &&
           a.miss == b.miss && a.error == b.error && a.replay == b.replay &&
           a.isAMO == b.isAMO;
}

inline bool sameDcacheLoadResp(const DcacheLoadResp& a, const DcacheLoadResp& b) noexcept {
    return a.data_lo == b.data_lo && a.data_hi == b.data_hi && a.miss == b.miss &&
           a.mshr_id == b.mshr_id && a.meta_prefetch == b.meta_prefetch &&
           a.handled == b.handled && a.error_delayed == b.error_delayed &&
           a.replay == b.replay && a.bank_conflict == b.bank_conflict &&
           a.rr_bank_conflict == b.rr_bank_conflict;
}

struct DcacheLoadOutSnapshot {
    bool req_ready = false;
    bool s1_disable_fast_wakeup = false;
    bool s1_bank_conflict = false;
    bool resp_valid = false;
    DcacheLoadResp resp_bits{};
    bool s2_hit = false;
    bool s2_bank_conflict = false;
    bool s2_mq_nack = false;
};

struct DcacheFwdDOutSnapshot {
    bool s2_valid = false;
    uint16_t s2_forwardMask = 0;
    std::array<uint8_t, 16> s2_forwardData{};
    bool s2_corrupt = false;
    bool s2_denied = false;
};

struct DcacheFwdMshrOutSnapshot {
    bool s2_valid = false;
    uint16_t s2_forwardMask = 0;
    std::array<uint8_t, 16> s2_forwardData{};
};

struct MemBlockBackwardSnapshot {
    // LoadUnits / StoreUnits vector ready
    std::array<bool, 2> vecldin_ready{};
    std::array<bool, 2> vecstin_ready{};

    // LSQ outputs
    LqPtr120 lqDeqPtr{};
    MultiFlagSqPtr sqDeqPtr{};
    MultiFlagSqPtr issuePtrExt{};
    std::array<bool, 2> unalign_ready{};
    MmioStoreWbBundle mmioStout{};
    std::array<LoadReplayIssueReq, 3> replay_out{};
    std::array<SqForwardQueryIO, 3> sq_fwd{};
    std::array<UncacheBypassQueryIO, 3> unc_bypass{};
    std::array<bool, 3> ld_viol_rar_nack{};
    std::array<bool, 3> ld_viol_raw_nack{};
    std::array<bool, 3> ld_viol_ld_ld{};

    // DTLB + PMP responses
    std::array<L1TlbResp, 4> dtlb_ld_resp{};
    std::array<L1TlbResp, 2> dtlb_st_resp{};
    L1TlbResp dtlb_pf_resp2{};
    std::array<PMPRespBundle, 7> pmp_resp{};

    // PTWNewFilter (dtlb_filter)
    std::array<TlbHintReq, 3> hint_req{};
    bool filter_resp_valid = false;
    PtwSectorRespBundle filter_resp_data{};
    uint16_t filter_resp_vec = 0;
    uint16_t filter_resp_gpa = 0;
    std::array<bool, 9> filter_req_ready{};

    // L2TLBWrapper (l2tlb)
    std::array<bool, 2> l2tlb_req_ready{};
    std::array<bool, 2> l2tlb_resp_valid{};
    std::array<PtwSectorRespBundle, 2> l2tlb_resp_bits{};

    // UncacheSubsystem
    bool unc_flush_empty = false;
    std::array<UncacheForwardRespS2, 3> unc_fwd_s2{};
    bool unc_lsq_req_ready = false;
    bool unc_lsq_resp_valid = false;
    UncacheWordResp unc_lsq_resp_bits{};
    bool unc_lsq_id_resp_valid = false;
    UncacheIdResp unc_lsq_id_resp_bits{};

    // SBuffer
    bool sb_flush_empty = false;
    std::array<SbufferForwardRespS2, 3> sb_fwd_s2{};
    std::array<bool, 2> sb_in_req_ready{};
    bool sb_empty = false;

    // DCache
    bool amo_resp_valid = false;
    MainPipeAmoResp amo_resp_bits{};
    bool amo_req_ready = false;
    bool amo_block_lr = false;
    std::array<DcacheLoadOutSnapshot, 3> dcache_load{};
    std::array<std::array<DcacheFwdDOutSnapshot, 2>, 3> forward_D{};
    std::array<DcacheFwdMshrOutSnapshot, 3> forward_mshr{};
    std::array<DcacheFwdMshrOutSnapshot, 3> forward_mshrStData{};
    bool pf_req_ready = false;
    bool sms_agt_evict_valid = false;
    uint64_t sms_agt_evict_vaddr = 0;
    std::array<bool, 2> loadWakeup_valid{};
    std::array<uint8_t, 2> loadWakeup_mshrId{};
    bool release_valid = false;
    uint64_t release_paddr = 0;
    bool cmo_req_ready = false;
    bool cmo_resp_valid = false;
    bool cmo_resp_denied = false;
    bool cmo_resp_corrupt = false;
    bool store_req_ready = false;
    bool store_main_pipe_hit_resp_valid = false;
    uint8_t store_main_pipe_hit_resp_id = 0;
    bool store_replay_resp_valid = false;
    uint8_t store_replay_resp_id = 0;
    bool mshr_store_empty = false;
};

inline bool sameBackwardEdges(const MemBlockBackwardSnapshot& a,
                              const MemBlockBackwardSnapshot& b) noexcept {
    if (a.vecldin_ready != b.vecldin_ready || a.vecstin_ready != b.vecstin_ready) return false;
    if (a.lqDeqPtr != b.lqDeqPtr || a.sqDeqPtr != b.sqDeqPtr || a.issuePtrExt != b.issuePtrExt) return false;
    if (a.unalign_ready != b.unalign_ready) return false;
    if (!sameMmioStoreWb(a.mmioStout, b.mmioStout)) return false;
    for (size_t w = 0; w < 3; ++w) {
        if (!sameLoadReplayIssue(a.replay_out[w], b.replay_out[w])) return false;
        if (!sameSqForwardOut(a.sq_fwd[w], b.sq_fwd[w])) return false;
        if (!sameUncacheBypassOut(a.unc_bypass[w], b.unc_bypass[w])) return false;
    }
    if (a.ld_viol_rar_nack != b.ld_viol_rar_nack ||
        a.ld_viol_raw_nack != b.ld_viol_raw_nack ||
        a.ld_viol_ld_ld != b.ld_viol_ld_ld) return false;

    for (size_t i = 0; i < 4; ++i) {
        if (!sameL1TlbResp(a.dtlb_ld_resp[i], b.dtlb_ld_resp[i])) return false;
    }
    for (size_t i = 0; i < 2; ++i) {
        if (!sameL1TlbResp(a.dtlb_st_resp[i], b.dtlb_st_resp[i])) return false;
    }
    if (!sameL1TlbResp(a.dtlb_pf_resp2, b.dtlb_pf_resp2)) return false;
    for (size_t i = 0; i < 7; ++i) {
        if (!samePmpResp(a.pmp_resp[i], b.pmp_resp[i])) return false;
    }

    for (size_t i = 0; i < 3; ++i) {
        if (a.hint_req[i].id != b.hint_req[i].id || a.hint_req[i].full != b.hint_req[i].full) return false;
    }
    if (a.filter_resp_valid != b.filter_resp_valid ||
        a.filter_resp_vec != b.filter_resp_vec ||
        a.filter_resp_gpa != b.filter_resp_gpa ||
        a.filter_req_ready != b.filter_req_ready ||
        !samePtwSectorResp(a.filter_resp_data, b.filter_resp_data)) return false;

    if (a.l2tlb_req_ready != b.l2tlb_req_ready ||
        a.l2tlb_resp_valid != b.l2tlb_resp_valid ||
        !samePtwSectorResp(a.l2tlb_resp_bits[0], b.l2tlb_resp_bits[0]) ||
        !samePtwSectorResp(a.l2tlb_resp_bits[1], b.l2tlb_resp_bits[1])) return false;

    if (a.unc_flush_empty != b.unc_flush_empty ||
        a.unc_lsq_req_ready != b.unc_lsq_req_ready ||
        a.unc_lsq_resp_valid != b.unc_lsq_resp_valid ||
        a.unc_lsq_id_resp_valid != b.unc_lsq_id_resp_valid ||
        !sameUncacheWordResp(a.unc_lsq_resp_bits, b.unc_lsq_resp_bits) ||
        !sameUncacheIdResp(a.unc_lsq_id_resp_bits, b.unc_lsq_id_resp_bits)) return false;
    for (size_t w = 0; w < 3; ++w) {
        if (!sameUncacheFwdS2(a.unc_fwd_s2[w], b.unc_fwd_s2[w])) return false;
        if (!sameSbufferFwdS2(a.sb_fwd_s2[w], b.sb_fwd_s2[w])) return false;
    }

    if (a.sb_flush_empty != b.sb_flush_empty ||
        a.sb_in_req_ready != b.sb_in_req_ready ||
        a.sb_empty != b.sb_empty) return false;

    if (a.amo_resp_valid != b.amo_resp_valid ||
        !sameMainPipeAmoResp(a.amo_resp_bits, b.amo_resp_bits) ||
        a.amo_req_ready != b.amo_req_ready ||
        a.amo_block_lr != b.amo_block_lr) return false;

    for (size_t w = 0; w < 3; ++w) {
        const auto& la = a.dcache_load[w];
        const auto& lb = b.dcache_load[w];
        if (la.req_ready != lb.req_ready ||
            la.s1_disable_fast_wakeup != lb.s1_disable_fast_wakeup ||
            la.s1_bank_conflict != lb.s1_bank_conflict ||
            la.resp_valid != lb.resp_valid ||
            !sameDcacheLoadResp(la.resp_bits, lb.resp_bits) ||
            la.s2_hit != lb.s2_hit ||
            la.s2_bank_conflict != lb.s2_bank_conflict ||
            la.s2_mq_nack != lb.s2_mq_nack) return false;
        for (size_t ch = 0; ch < 2; ++ch) {
            const auto& da = a.forward_D[w][ch];
            const auto& db = b.forward_D[w][ch];
            if (da.s2_valid != db.s2_valid ||
                da.s2_forwardMask != db.s2_forwardMask ||
                da.s2_forwardData != db.s2_forwardData ||
                da.s2_corrupt != db.s2_corrupt ||
                da.s2_denied != db.s2_denied) return false;
        }
        if (a.forward_mshr[w].s2_valid != b.forward_mshr[w].s2_valid ||
            a.forward_mshr[w].s2_forwardMask != b.forward_mshr[w].s2_forwardMask ||
            a.forward_mshr[w].s2_forwardData != b.forward_mshr[w].s2_forwardData) return false;
        if (a.forward_mshrStData[w].s2_valid != b.forward_mshrStData[w].s2_valid ||
            a.forward_mshrStData[w].s2_forwardMask != b.forward_mshrStData[w].s2_forwardMask ||
            a.forward_mshrStData[w].s2_forwardData != b.forward_mshrStData[w].s2_forwardData) return false;
    }

    if (a.pf_req_ready != b.pf_req_ready ||
        a.sms_agt_evict_valid != b.sms_agt_evict_valid ||
        a.sms_agt_evict_vaddr != b.sms_agt_evict_vaddr ||
        a.loadWakeup_valid != b.loadWakeup_valid ||
        a.loadWakeup_mshrId != b.loadWakeup_mshrId ||
        a.release_valid != b.release_valid ||
        a.release_paddr != b.release_paddr ||
        a.cmo_req_ready != b.cmo_req_ready ||
        a.cmo_resp_valid != b.cmo_resp_valid ||
        a.cmo_resp_denied != b.cmo_resp_denied ||
        a.cmo_resp_corrupt != b.cmo_resp_corrupt ||
        a.store_req_ready != b.store_req_ready ||
        a.store_main_pipe_hit_resp_valid != b.store_main_pipe_hit_resp_valid ||
        a.store_main_pipe_hit_resp_id != b.store_main_pipe_hit_resp_id ||
        a.store_replay_resp_valid != b.store_replay_resp_valid ||
        a.store_replay_resp_id != b.store_replay_resp_id ||
        a.mshr_store_empty != b.mshr_store_empty) return false;

    return true;
}

} // namespace

MemBlock::MemBlock()
    : load_units(std::make_unique<LoadUnits>()),
      store_units(std::make_unique<StoreUnits>()),
      std_units(std::make_unique<StdUnits>()),
      lsq(std::make_unique<LSQ>()),
      sbuffer(std::make_unique<SBuffer>()),
      dcache(std::make_unique<DCache>()),
      ptw(std::make_unique<PTW>()),
      dtlb(std::make_unique<DTLB>()),
      l2tlb(std::make_unique<L2TLBWrapper>()),
      itlb_rep(std::make_unique<PTWRepeaterNB<2>>()),
      dtlb_filter(std::make_unique<PTWNewFilter>()),
      uncache(std::make_unique<UncacheSubsystem>()),
      atomics(std::make_unique<AtomicsUnit>()) {
    reset(true);
    reset(false);
}

MemBlock::~MemBlock() = default;

void MemBlock::reset(bool rst) {
    in_reset = rst;
    load_units->reset(rst);
    store_units->reset(rst);
    std_units->reset(rst);
    lsq->reset(rst);
    sbuffer->reset(rst);
    if (rst) dcache->reset();
    ptw->reset(rst);
    dtlb->reset(rst);
    l2tlb->reset(rst);

    if (rst) {
        itlb_rep->reset();
        dtlb_filter->reset();
        uncache->reset();
        atomics->reset();
        prefetcher.reset();
        for (int i = 0; i < 2; ++i) {
            vl_split_[i].reset();
            vs_split_[i].reset();
            vl_split_pipe_[i].reset();
            vs_split_pipe_[i].reset();
            vs_merge_buf_[i].reset();
        }
        vl_merge_buf_.reset();
        vfof_buf_.reset();

        redirect_valid_reg_.reset();
        redirect_bits_reg_.reset();
        sfence_delay_.reset({});
        tlbcsr_delay_.reset({});
        csr_delay_.reset({});

        sb_empty_reg_.reset();
        unc_wfi_safe_reg_.reset();
        ptw_wfi_req_d1_reg_.reset();
        ptw_wfi_safe_reg_.reset();
        sbuf_flush_valid_reg_.reset();
        sbuf_flush_cmo_reg_.reset();
        amo_state_reg_.reset();
        mb_unc_state_reg_.reset();
        for (auto &r : l2_hint_reg_) r.reset();
        excp_gen_.reset();
        lsq_vaddr_reg_.reset();
        lsq_gpaddr_reg_.reset();
        lsq_vl_reg_.reset();
        lsq_vstart_reg_.reset();
        lsq_vs_nonleaf_reg_.reset();
        lsq_excp_valid_reg_.reset();
        outer_l2pf_delay_.reset({});

        can_accept_lsq = true;
        issue_ready    = true;
        vlq_count      = 0;
        sq_count       = 0;
        io             = IO{};
    }
}

void MemBlock::evalComb() {
    if (in_reset) return;

    // Top-level registered redirect (MemBlock.scala: redirect = RegNextWithEnable(io.redirect))
    RedirectMemBundle redir_reg = redirect_bits_reg_.read();
    redir_reg.valid             = redirect_valid_reg_.read();
    redirect_valid_reg_.write(io.redirect.valid);
    redirect_bits_reg_.update(io.redirect, io.redirect.valid);

    // Top-level 1-cycle registered l2_hint (MemBlock.scala:964)
    std::array<L2ToL1HintBundle, 2> l2_hint_r{l2_hint_reg_[0].read(), l2_hint_reg_[1].read()};
    l2_hint_reg_[0].write(io.l2_hint[0]);
    l2_hint_reg_[1].write(io.l2_hint[1]);

    // Top-level 2-cycle delayed sfence, tlbCsr, csrCtrl, outer_l2PfCtrl
    const MemSfenceBundle     sfence_d = sfence_delay_.evalComb(io.sfence);
    const MemTlbCsrBundle     tlbcsr_d = tlbcsr_delay_.evalComb(io.tlbCsr);
    const CustomCsrCtrlBundle csr_d    = csr_delay_.evalComb(io.csrCtrl);

    L2PfCtrlBundle l2pf_in{io.csrCtrl.l2_pf_enable || io.pf_l2_enable,
                           io.pf_l2_tp_en,
                           io.pf_l2_bop_en,
                           io.csrCtrl.l2_pf_vbop_enable || io.pf_l2_vbop_en,
                           io.csrCtrl.l2_pf_pbop_enable || io.pf_l2_pbop_en};
    const L2PfCtrlBundle l2pf_d = outer_l2pf_delay_.evalComb(l2pf_in);
    io.outer_l2Pf_en      = l2pf_d.en;
    io.outer_l2Pf_tp_en   = l2pf_d.tp;
    io.outer_l2Pf_bop_en  = l2pf_d.bop;
    io.outer_l2Pf_vbop_en = l2pf_d.vbop;
    io.outer_l2Pf_pbop_en = l2pf_d.pbop;

    std::array<MemExceptionInfoBundle, 2> vl_excp_info{};
    std::array<MemExceptionInfoBundle, 1> vs_excp_info0{}, vs_excp_info1{};

    auto captureBackwardEdges = [&]() -> MemBlockBackwardSnapshot {
        MemBlockBackwardSnapshot s{};
        for (int i = 0; i < 2; ++i) {
            s.vecldin_ready[i] = load_units->io.vecldin[i].ready;
            s.vecstin_ready[i] = store_units->io.vecstin[i].ready;
            s.unalign_ready[i] = lsq->io.unalignQueueReq[i].ready;
            s.dtlb_st_resp[i]  = dtlb->dtlb_st.resp_out[i];
            s.l2tlb_req_ready[i]  = l2tlb->io_tlb_req_ready[i];
            s.l2tlb_resp_valid[i] = l2tlb->io_tlb_resp_valid[i];
            s.l2tlb_resp_bits[i]  = l2tlb->io_tlb_resp_bits[i];
            s.sb_in_req_ready[i]  = sbuffer->in_req_ready[i];
        }
        s.lqDeqPtr    = lsq->io.lqDeqPtr;
        s.sqDeqPtr    = lsq->io.sqDeqPtr;
        s.issuePtrExt = lsq->io.issuePtrExt;
        s.mmioStout   = lsq->io.mmioStout;
        s.replay_out  = lsq->io.replay_out;
        s.sq_fwd      = lsq->io.forward;
        s.unc_bypass  = lsq->io.bypass;
        for (int w = 0; w < 3; ++w) {
            s.ld_viol_rar_nack[w] = lsq->io.ld_viol_query[w].s2_rar_nack;
            s.ld_viol_raw_nack[w] = lsq->io.ld_viol_query[w].s2_raw_nack;
            s.ld_viol_ld_ld[w]    = lsq->io.ld_viol_query[w].s2_ld_ld_viol;
            s.hint_req[w]         = dtlb_filter->hint_out.req[w];
            s.unc_fwd_s2[w]       = uncache->forward_s2_resp[w];
            s.sb_fwd_s2[w]        = sbuffer->forward_s2_resp[w];
            s.dcache_load[w]      = {
                dcache->io.load[w].req_ready,
                dcache->io.load[w].s1_disable_fast_wakeup,
                dcache->io.load[w].s1_bank_conflict,
                dcache->io.load[w].resp_valid,
                dcache->io.load[w].resp_bits,
                dcache->io.load[w].s2_hit,
                dcache->io.load[w].s2_bank_conflict,
                dcache->io.load[w].s2_mq_nack,
            };
            for (int ch = 0; ch < 2; ++ch) {
                s.forward_D[w][ch] = {
                    dcache->io.forward_D[w][ch].s2_valid,
                    dcache->io.forward_D[w][ch].s2_forwardMask,
                    dcache->io.forward_D[w][ch].s2_forwardData,
                    dcache->io.forward_D[w][ch].s2_corrupt,
                    dcache->io.forward_D[w][ch].s2_denied,
                };
            }
            s.forward_mshr[w] = {
                dcache->io.forward_mshr[w].s2_valid,
                dcache->io.forward_mshr[w].s2_forwardMask,
                dcache->io.forward_mshr[w].s2_forwardData,
            };
            s.forward_mshrStData[w] = {
                dcache->io.forward_mshrStData[w].s2_valid,
                dcache->io.forward_mshrStData[w].s2_forwardMask,
                dcache->io.forward_mshrStData[w].s2_forwardData,
            };
        }
        for (int i = 0; i < 4; ++i) {
            s.dtlb_ld_resp[i] = dtlb->dtlb_ld.resp_out[i];
        }
        s.dtlb_pf_resp2 = dtlb->dtlb_pf.resp_out[2];
        static constexpr std::array<size_t, 7> kPmpIdx{0, 1, 2, 3, 4, 5, 8};
        for (size_t i = 0; i < 7; ++i) {
            s.pmp_resp[i] = dtlb->pmp_checkers[kPmpIdx[i]].resp;
        }
        s.filter_resp_valid = dtlb_filter->tlb_resp_valid;
        s.filter_resp_data  = dtlb_filter->tlb_resp_data;
        s.filter_resp_vec   = dtlb_filter->tlb_resp_vec;
        s.filter_resp_gpa   = dtlb_filter->tlb_resp_gpa;
        s.filter_req_ready  = dtlb_filter->tlb_req_ready;

        s.unc_flush_empty      = uncache->flush_empty;
        s.unc_lsq_req_ready    = uncache->lsq_req_ready;
        s.unc_lsq_resp_valid   = uncache->lsq_resp_valid;
        s.unc_lsq_resp_bits    = uncache->lsq_resp_bits;
        s.unc_lsq_id_resp_valid = uncache->lsq_id_resp_valid;
        s.unc_lsq_id_resp_bits  = uncache->lsq_id_resp_bits;

        s.sb_flush_empty = sbuffer->flush_empty;
        s.sb_empty       = sbuffer->sb_empty;

        s.amo_resp_valid = dcache->io.amo_resp_valid;
        s.amo_resp_bits  = dcache->io.amo_resp_bits;
        s.amo_req_ready  = dcache->io.amo_req_ready;
        s.amo_block_lr   = dcache->io.amo_block_lr;

        s.pf_req_ready        = dcache->io.pf_req_ready;
        s.sms_agt_evict_valid = dcache->io.sms_agt_evict_valid;
        s.sms_agt_evict_vaddr = dcache->io.sms_agt_evict_vaddr;
        s.loadWakeup_valid    = dcache->io.loadWakeup_valid;
        s.loadWakeup_mshrId   = dcache->io.loadWakeup_mshrId;
        s.release_valid       = dcache->io.release_valid;
        s.release_paddr       = dcache->io.release_paddr;
        s.cmo_req_ready       = dcache->io.cmo_req_ready;
        s.cmo_resp_valid      = dcache->io.cmo_resp_valid;
        s.cmo_resp_denied     = dcache->io.cmo_resp_denied;
        s.cmo_resp_corrupt    = dcache->io.cmo_resp_corrupt;
        s.store_req_ready                 = dcache->io.store_req_ready;
        s.store_main_pipe_hit_resp_valid  = dcache->io.store_main_pipe_hit_resp_valid;
        s.store_main_pipe_hit_resp_id     = dcache->io.store_main_pipe_hit_resp_id;
        s.store_replay_resp_valid         = dcache->io.store_replay_resp_valid;
        s.store_replay_resp_id            = dcache->io.store_replay_resp_id;
        s.mshr_store_empty                = dcache->io.mshr_store_empty;
        return s;
    };

    // Dynamic fixed-point combinational settle across internal module wires (1..4 passes)
    MemBlockBackwardSnapshot prev_bw = captureBackwardEdges();
    for (int pass = 0; pass < 4; ++pass) {
        const uint8_t amo_state = amo_state_reg_.read(); // 0=normal, 1=sta0, 2=sta1

        // ====================================================================
        // 0. Vector Split (VLSplitImp x2, VSSplitImp x2) & NewPipelineConnects
        // ====================================================================
        const bool is_segment = io.vecIssue[0].valid && VlsuOp::isVsegls(io.vecIssue[0].fuType);
        std::array<VlsuMergeBufferReq, 2> vl_mb_reqs{};
        std::array<VecLoadInBundle, 2>    vl_split_out{};
        std::array<VSplitImpHw<false>::EvalContext, 2> vl_ctx{};

        std::array<VlsuMergeBufferReq, 2> vs_mb_reqs{};
        std::array<VecStoreInBundle, 2>   vs_split_out{};
        std::array<StoreDataInBundle, 2>  vstd_out{};
        std::array<VSplitImpHw<true>::EvalContext, 2> vs_ctx{};

        for (int i = 0; i < 2; ++i) {
            bool vl_pipe_rdy = vl_split_pipe_[i].leftReady(load_units->io.vecldin[i].ready);
            StoreDataInBundle dummy_vstd{};
            vl_split_[i].evalPass1(redir_reg, io.vecIssue[i], vl_pipe_rdy,
                                   vl_merge_buf_.thresholdReached(), lsq->io.lqDeqPtr,
                                   lsq->io.sqDeqPtr, vl_mb_reqs[i], vl_split_out[i], dummy_vstd, vl_ctx[i]);

            bool vs_pipe_rdy = vs_split_pipe_[i].leftReady(store_units->io.vecstin[i].ready);
            vs_split_[i].evalPass1(redir_reg, io.vecIssue[i], vs_pipe_rdy,
                                   false, lsq->io.lqDeqPtr, lsq->io.sqDeqPtr,
                                   vs_mb_reqs[i], vs_split_out[i], vstd_out[i], vs_ctx[i]);
        }

        std::array<VlsuMergeBufferResp, 2> vl_mb_resps{};
        vl_merge_buf_.getSplitRespWithReqs(redir_reg, vl_mb_reqs, vl_mb_resps);

        for (int i = 0; i < 2; ++i) {
            std::array<VlsuMergeBufferReq, 1>  single_req{vs_mb_reqs[i]};
            std::array<VlsuMergeBufferResp, 1> single_resp{};
            vs_merge_buf_[i].getSplitRespWithReqs(redir_reg, single_req, single_resp);

            const bool vl_in_rdy = vl_split_[i].canAcceptIn(vl_mb_resps[i], vl_ctx[i]);
            const bool vs_in_rdy = vs_split_[i].canAcceptIn(single_resp[0], vs_ctx[i]);
            const bool vload_can_accept  = vl_in_rdy && VlsuOp::isVecLd(io.vecIssue[i].fuOpType);
            const bool vstore_can_accept = vs_in_rdy && VlsuOp::isVecSt(io.vecIssue[i].fuOpType);
            const bool is_fix_vl = io.vecIssue[i].valid && io.vecIssue[i].vpu_isVleff && io.vecIssue[i].vpu_lastUop;

            io.vecIssue[i].ready = vload_can_accept || vstore_can_accept;

            const bool vl_in_valid = io.vecIssue[i].valid && vload_can_accept && !is_segment && !is_fix_vl;
            const bool vs_in_valid = io.vecIssue[i].valid && vstore_can_accept && !is_segment;

            bool vl_pipe_rdy = vl_split_pipe_[i].leftReady(load_units->io.vecldin[i].ready);
            StoreDataInBundle dummy_vstd{};
            vl_split_[i].evalPass2(redir_reg, vl_in_valid, io.vecIssue[i], vl_pipe_rdy,
                                   vl_mb_resps[i], dummy_vstd, vl_ctx[i]);

            bool vs_pipe_rdy = vs_split_pipe_[i].leftReady(store_units->io.vecstin[i].ready);
            vs_split_[i].evalPass2(redir_reg, vs_in_valid, io.vecIssue[i], vs_pipe_rdy,
                                   single_resp[0], vstd_out[i], vs_ctx[i]);

            // VlSplitConnectLdu[i] -> LoadUnits::vecldin[i]
            bool vl_left_fire  = vl_split_out[i].valid && vl_pipe_rdy;
            bool vl_right_fire = vl_split_pipe_[i].rightValid() && load_units->io.vecldin[i].ready;
            bool vl_flush      = vl_left_fire
                ? robNeedFlush(vl_split_out[i].robIdx, redir_reg)
                : robNeedFlush(vl_split_pipe_[i].rightBits().robIdx, redir_reg);
            vl_split_pipe_[i].evalComb(vl_split_out[i].valid, vl_split_out[i],
                                       load_units->io.vecldin[i].ready, vl_right_fire, vl_flush);
            {
                bool rdy = load_units->io.vecldin[i].ready;
                load_units->io.vecldin[i]       = vl_split_pipe_[i].rightBits();
                load_units->io.vecldin[i].valid = vl_split_pipe_[i].rightValid();
                load_units->io.vecldin[i].ready = rdy;
            }

            // VsSplitConnectStu[i] -> StoreUnits::vecstin[i]
            bool vs_left_fire  = vs_split_out[i].valid && vs_pipe_rdy;
            bool vs_right_fire = vs_split_pipe_[i].rightValid() && store_units->io.vecstin[i].ready;
            bool vs_flush      = vs_left_fire
                ? robNeedFlush(vs_split_out[i].robIdx, redir_reg)
                : robNeedFlush(vs_split_pipe_[i].rightBits().robIdx, redir_reg);
            vs_split_pipe_[i].evalComb(vs_split_out[i].valid, vs_split_out[i],
                                       store_units->io.vecstin[i].ready, vs_right_fire, vs_flush);
            {
                bool rdy = store_units->io.vecstin[i].ready;
                store_units->io.vecstin[i]       = vs_split_pipe_[i].rightBits();
                store_units->io.vecstin[i].valid = vs_split_pipe_[i].rightValid();
                store_units->io.vecstin[i].ready = rdy;
            }
        }

        // ====================================================================
        // 1. AtomicsUnit issue detection & execution
        // ====================================================================
        std::array<bool, 2> st_is_amo{};
        for (int i = 0; i < 2; ++i) {
            st_is_amo[i] = io.intIssue_sta[i].valid && ((io.intIssue_sta[i].fuType & MemFuTypeOH::MOU) != 0);
        }

        AmoIssueIn amo_in{};
        int amo_src_idx = st_is_amo[0] ? 0 : (st_is_amo[1] ? 1 : -1);
        if (amo_src_idx >= 0) {
            const auto &si = io.intIssue_sta[amo_src_idx];
            amo_in.valid    = true;
            amo_in.fuType   = si.fuType;
            amo_in.fuOpType = si.fuOpType;
            amo_in.src0     = si.src0;
            amo_in.robIdx   = si.robIdx;
            amo_in.lqIdx    = si.lqIdx;
            amo_in.sqIdx    = si.sqIdx;
            amo_in.pdest    = si.pdest;
            amo_in.rfWen    = si.rfWen;
            amo_in.isRVC    = si.isRVC;
        }

        std::array<AmoStdIn, 2> amo_std{};
        for (int i = 0; i < 2; ++i) {
            if (!vstd_out[i].valid && io.intIssue_std[i].valid && ((io.intIssue_std[i].fuType & MemFuTypeOH::MOU) != 0)) {
                amo_std[i].valid    = true;
                amo_std[i].fuOpType = io.intIssue_std[i].fuOpType;
                amo_std[i].data     = io.intIssue_std[i].src0;
            }
        }

        const bool st_is_empty = sbuffer->flush_empty && uncache->flush_empty;
        L1TlbResp amo_tlb_resp = (amo_state != 0) ? dtlb->dtlb_ld.resp_out[0] : L1TlbResp{};
        PMPRespBundle amo_pmp_resp = dtlb->pmp_checkers[0].resp;

        AtomicDCacheResp amo_dc_resp{};
        amo_dc_resp.valid   = dcache->io.amo_resp_valid;
        amo_dc_resp.data    = dcache->io.amo_resp_bits.data;
        amo_dc_resp.data_hi = dcache->io.amo_resp_bits.data_hi;
        amo_dc_resp.id      = (dcache->io.amo_resp_bits.id != 0);
        amo_dc_resp.miss    = dcache->io.amo_resp_bits.miss;
        amo_dc_resp.error   = dcache->io.amo_resp_bits.error;
        amo_dc_resp.replay  = dcache->io.amo_resp_bits.replay;

        atomics->evalComb(amo_in, amo_std, amo_tlb_resp, amo_pmp_resp,
                          st_is_empty, dcache->io.amo_req_ready, dcache->io.amo_block_lr,
                          amo_dc_resp, redir_reg, csr_d.cache_error_enable);

        // Exact MemBlock.sv:9080-9085
        uint8_t next_amo_state = amo_state;
        if (atomics->wb_out.toRob_valid) next_amo_state = 0;
        else if (st_is_amo[1]) next_amo_state = 2;
        else if (st_is_amo[0]) next_amo_state = 1;
        amo_state_reg_.write(next_amo_state);

        // ====================================================================
        // 2. StdUnits & StoreUnits
        // ====================================================================
        std_units->io.sqDeqPtr  = lsq->io.sqDeqPtr;
        std_units->io.stdin_req = io.intIssue_std;
        std_units->io.vstd_in   = vstd_out;
        std_units->evalComb();

        store_units->io.redirect       = redir_reg;
        store_units->io.sqDeqPtr       = lsq->io.sqDeqPtr;
        store_units->io.sqAddrReadyPtr = lsq->io.issuePtrExt;
        store_units->io.stin           = io.intIssue_sta;
        for (int i = 0; i < 2; ++i) {
            if (st_is_amo[i]) store_units->io.stin[i].valid = false;
            store_units->io.tlb_resp[i] = dtlb->dtlb_st.resp_out[i];
            store_units->io.pmp_resp[i] = dtlb->pmp_checkers[4 + i].resp;
            store_units->io.toUnalignQueue[i].ready = lsq->io.unalignQueueReq[i].ready;
        }
        store_units->io.mmioStout = lsq->io.mmioStout;
        store_units->evalComb();

        // ====================================================================
        // 3. LoadUnits
        // ====================================================================
        load_units->io.redirect           = redir_reg;
        load_units->io.ldin               = io.intIssue_lda;
        load_units->io.replay_in          = lsq->io.replay_out;

        for (int w = 0; w < 3; ++w) {
            load_units->io.tlb_resp[w] = dtlb->dtlb_ld.resp_out[w];
            load_units->io.pmp_resp[w] = dtlb->pmp_checkers[w].resp;
            load_units->io.tlb_hint_id[w]   = dtlb_filter->hint_out.req[w].id;
            load_units->io.tlb_hint_full[w] = dtlb_filter->hint_out.req[w].full || dtlb->getTlbReplayHint(w);

            // Pull DCache outputs into LoadUnits
            load_units->io.dcache[w].req_ready              = dcache->io.load[w].req_ready;
            load_units->io.dcache[w].s1_disable_fast_wakeup = dcache->io.load[w].s1_disable_fast_wakeup;
            load_units->io.dcache[w].s1_bank_conflict       = dcache->io.load[w].s1_bank_conflict;
            load_units->io.dcache[w].resp_valid             = dcache->io.load[w].resp_valid;
            load_units->io.dcache[w].resp_bits              = dcache->io.load[w].resp_bits;
            load_units->io.dcache[w].s2_hit                 = dcache->io.load[w].s2_hit;
            load_units->io.dcache[w].s2_bank_conflict       = dcache->io.load[w].s2_bank_conflict;
            load_units->io.dcache[w].s2_mq_nack             = dcache->io.load[w].s2_mq_nack;

            for (int ch = 0; ch < 2; ++ch) {
                load_units->io.forward_D[w][ch].s2_valid       = dcache->io.forward_D[w][ch].s2_valid;
                load_units->io.forward_D[w][ch].s2_forwardMask = dcache->io.forward_D[w][ch].s2_forwardMask;
                load_units->io.forward_D[w][ch].s2_forwardData = dcache->io.forward_D[w][ch].s2_forwardData;
                load_units->io.forward_D[w][ch].s2_corrupt     = dcache->io.forward_D[w][ch].s2_corrupt;
                load_units->io.forward_D[w][ch].s2_denied      = dcache->io.forward_D[w][ch].s2_denied;
            }
            load_units->io.forward_mshr[w].s2_valid       = dcache->io.forward_mshr[w].s2_valid;
            load_units->io.forward_mshr[w].s2_forwardMask = dcache->io.forward_mshr[w].s2_forwardMask;
            load_units->io.forward_mshr[w].s2_forwardData = dcache->io.forward_mshr[w].s2_forwardData;
            load_units->io.forward_mshrStData[w].s2_valid       = dcache->io.forward_mshrStData[w].s2_valid;
            load_units->io.forward_mshrStData[w].s2_forwardMask = dcache->io.forward_mshrStData[w].s2_forwardMask;
            load_units->io.forward_mshrStData[w].s2_forwardData = dcache->io.forward_mshrStData[w].s2_forwardData;

            // Pull SQ / SBuffer / Uncache forwarding S2 responses
            load_units->io.sq_fwd[w].s2_valid             = lsq->io.forward[w].s2_valid;
            load_units->io.sq_fwd[w].s2_forwardMask       = lsq->io.forward[w].s2_forwardMask;
            load_units->io.sq_fwd[w].s2_forwardData       = lsq->io.forward[w].s2_forwardData;
            load_units->io.sq_fwd[w].s2_addrInvalid_valid = lsq->io.forward[w].s2_addrInvalid_valid;
            load_units->io.sq_fwd[w].s2_addrInvalid_sqIdx = lsq->io.forward[w].s2_addrInvalid_sqIdx;
            load_units->io.sq_fwd[w].s2_dataInvalid_valid = lsq->io.forward[w].s2_dataInvalid_valid;
            load_units->io.sq_fwd[w].s2_dataInvalid_sqIdx = lsq->io.forward[w].s2_dataInvalid_sqIdx;
            load_units->io.sq_fwd[w].s2_forwardInvalid    = lsq->io.forward[w].s2_forwardInvalid;
            load_units->io.sq_fwd[w].s2_matchInvalid      = lsq->io.forward[w].s2_matchInvalid;

            load_units->io.sbuf_fwd_s2[w] = sbuffer->forward_s2_resp[w];

            load_units->io.unc_fwd_s2[w].valid        = uncache->forward_s2_resp[w].valid;
            load_units->io.unc_fwd_s2[w].forwardData  = uncache->forward_s2_resp[w].forwardData;
            load_units->io.unc_fwd_s2[w].forwardMask  = uncache->forward_s2_resp[w].forwardMask;
            load_units->io.unc_fwd_s2[w].matchInvalid = uncache->forward_s2_resp[w].matchInvalid;

            load_units->io.unc_bypass[w].s1_valid = lsq->io.bypass[w].s1_valid;
            load_units->io.unc_bypass[w].s1_paddr = lsq->io.bypass[w].s1_paddr;
            load_units->io.unc_bypass[w].s2_valid = lsq->io.bypass[w].s2_valid;
            load_units->io.unc_bypass[w].s2_data  = lsq->io.bypass[w].s2_data;
            load_units->io.unc_bypass[w].s2_nderr = lsq->io.bypass[w].s2_nderr;

            load_units->io.ld_viol_query[w].s2_rar_nack   = lsq->io.ld_viol_query[w].s2_rar_nack;
            load_units->io.ld_viol_query[w].s2_raw_nack   = lsq->io.ld_viol_query[w].s2_raw_nack;
            load_units->io.ld_viol_query[w].s2_ld_ld_viol = lsq->io.ld_viol_query[w].s2_ld_ld_viol;
        }
        load_units->io.ldld_vio_check_enable = csr_d.ldld_vio_check_enable;
        load_units->io.sta_nuke = store_units->io.staNuke;
        load_units->evalComb();

        // ====================================================================
        // 3b. Vector MergeBuffers (VLMergeBuffer, VSMergeBuffer x2, VfofBuffer)
        // ====================================================================
        VecMemWritebackBundle vfof_wb = vfof_buf_.getWriteback(redir_reg);
        std::array<VecMemWritebackBundle, 2>  vl_wb{};
        std::array<VecMemIqFeedbackBundle, 2> vl_fb{};
        vl_merge_buf_.getRegisteredOutputs(vl_wb, vl_fb);

        std::array<VecMemWritebackBundle, 1>  vs_wb0{}, vs_wb1{};
        std::array<VecMemIqFeedbackBundle, 1> vs_fb0{}, vs_fb1{};
        vs_merge_buf_[0].getRegisteredOutputs(vs_wb0, vs_fb0);
        vs_merge_buf_[1].getRegisteredOutputs(vs_wb1, vs_fb1);

        // writebackVldu[0..1] fixed-priority arbiters (MemBlock.scala:1342-1356, out.ready == true)
        std::array<bool, 2> vl_wb_rdy{true, !vfof_wb.valid};
        bool vs_wb0_rdy  = !vl_wb[0].valid;
        bool vs_wb1_rdy  = !vfof_wb.valid && !vl_wb[1].valid;
        bool vfof_wb_rdy = true;

        io.vecWb[0] = vl_wb[0].valid ? vl_wb[0] : (vs_wb0[0].valid ? vs_wb0[0] : VecMemWritebackBundle{});
        io.vecWb[1] = vfof_wb.valid  ? vfof_wb  : (vl_wb[1].valid  ? vl_wb[1]  : (vs_wb1[0].valid ? vs_wb1[0] : VecMemWritebackBundle{}));
        io.vstuIqFeedback[0] = vs_fb0[0];
        io.vstuIqFeedback[1] = vs_fb1[0];
        io.vlduIqFeedback    = vl_fb;

        std::array<FeedbackToLsqBundle, 2> ldvec_fb{};
        vl_merge_buf_.evalComb(redir_reg, vl_mb_reqs, load_units->io.vecldout, vl_wb_rdy, ldvec_fb, vl_excp_info);

        std::array<FeedbackToLsqBundle, 1> stvec_fb0{}, stvec_fb1{};
        vs_merge_buf_[0].evalComb(redir_reg, {vs_mb_reqs[0]}, {store_units->io.vecstout[0]}, {vs_wb0_rdy}, stvec_fb0, vs_excp_info0);
        vs_merge_buf_[1].evalComb(redir_reg, {vs_mb_reqs[1]}, {store_units->io.vecstout[1]}, {vs_wb1_rdy}, stvec_fb1, vs_excp_info1);

        vfof_buf_.evalComb(redir_reg, io.vecIssue, vl_excp_info, vfof_wb_rdy);

        lsq->io.ldvecFeedback    = ldvec_fb;
        lsq->io.stvecFeedback[0] = stvec_fb0[0];
        lsq->io.stvecFeedback[1] = stvec_fb1[0];

        // ====================================================================
        // 4. L1StridePrefetcher + DTLB + Repeaters + L2TLBWrapper
        // ====================================================================
        CustomCsrCtrlBundle pf_csr = io.csrCtrl;
        if (io.pf_l1D_enable)        pf_csr.l1D_pf_enable        = true;
        if (io.pf_l1D_enable_stride) pf_csr.l1D_pf_stride_enable = true;
        if (io.pf_l1D_enable_stream) pf_csr.l1D_pf_stream_enable = true;
        if (io.pf_l1D_enable_agt)    pf_csr.l1D_pf_enable_agt    = true;
        if (io.pf_l1D_enable_pht)    pf_csr.l1D_pf_enable_pht    = true;
        if (io.pf_l2_enable)         pf_csr.l2_pf_enable         = true;

        std::array<uint64_t, 3> s0_lda_pc{io.intIssue_lda[0].pc, io.intIssue_lda[1].pc, io.intIssue_lda[2].pc};
        L1TlbReq stream_tlb_req{}, sms_tlb_req{};
        bool dc_pf_valid = false;
        uint64_t dc_pf_paddr = 0, dc_pf_vaddr = 0;
        uint8_t dc_pf_src = 0;
        prefetcher.evalComb(pf_csr,
                            s0_lda_pc,
                            load_units->io.prefetchTrainHintS1,
                            load_units->io.prefetchTrainHintS2,
                            load_units->io.prefetchTrain,
                            dtlb->dtlb_ld.resp_out[3], dtlb->pmp_checkers[3].resp,
                            dtlb->dtlb_pf.resp_out[2], dtlb->pmp_checkers[8].resp,
                            dcache->io.pf_req_ready,
                            dcache->io.sms_agt_evict_valid, dcache->io.sms_agt_evict_vaddr,
                            stream_tlb_req,
                            sms_tlb_req,
                            dc_pf_valid, dc_pf_paddr, dc_pf_vaddr, dc_pf_src,
                            io.l2_pf_sender_out);

        std::array<L1TlbReq, 4> dtlb_ld_reqs{};
        std::array<bool, 4>     dtlb_ld_kills{false, false, false, false};
        for (int w = 0; w < 3; ++w) {
            dtlb_ld_reqs[w]  = load_units->io.tlb_req[w];
            dtlb_ld_kills[w] = load_units->io.tlb_s2xlate_kill[w];
        }
        dtlb_ld_reqs[3] = stream_tlb_req;
        if (amo_state != 0) {
            dtlb_ld_reqs[0]  = atomics->dtlb_req;
            dtlb_ld_kills[0] = false;
        }

        std::array<L1TlbReq, 2> dtlb_st_reqs = store_units->io.tlb_req;
        std::array<bool, 2>     dtlb_st_kills{false, false};
        std::array<L1TlbReq, 3> dtlb_pf_reqs{};
        if (io.l2_tlb_req.req_valid) {
            dtlb_pf_reqs[0].valid        = true;
            dtlb_pf_reqs[0].vaddr        = io.l2_tlb_req.req_vaddr & ((1ULL << 50) - 1ULL);
            dtlb_pf_reqs[0].fullva       = dtlb_pf_reqs[0].vaddr;
            dtlb_pf_reqs[0].checkfullva  = false;
            dtlb_pf_reqs[0].cmd          = 0;
            dtlb_pf_reqs[0].isPrefetch   = io.l2_tlb_req.req_isPrefetch;
            dtlb_pf_reqs[0].no_translate = false;
        }
        dtlb_pf_reqs[2] = sms_tlb_req;

        dtlb->evalComb(dtlb_ld_reqs, dtlb_ld_kills, dtlb_st_reqs, dtlb_st_kills, dtlb_pf_reqs,
                       dtlb_filter->tlb_resp_valid, dtlb_filter->tlb_resp_data,
                       dtlb_filter->tlb_resp_vec, dtlb_filter->tlb_resp_gpa,
                       dtlb_filter->tlb_req_ready,
                       sfence_d, tlbcsr_d, csr_d, redir_reg);

        const bool raw_tlb_flush = sfence_d.valid || tlbcsr_d.satp_changed ||
                                   tlbcsr_d.vsatp_changed || tlbcsr_d.hgatp_changed || tlbcsr_d.priv_virt_changed;

        itlb_rep->evalComb(io.itlb_req_valid, io.itlb_req_bits,
                           l2tlb->io_tlb_req_ready[0],
                           l2tlb->io_tlb_resp_valid[0], l2tlb->io_tlb_resp_bits[0],
                           io.itlb_resp_ready, raw_tlb_flush);

        dtlb_filter->evalComb(dtlb->ptw_reqs,
                              l2tlb->io_tlb_req_ready[1],
                              l2tlb->io_tlb_resp_valid[1], l2tlb->io_tlb_resp_bits[1],
                              sfence_d, tlbcsr_d);

        std::array<bool, 2>        l2_req_v{itlb_rep->ptw_req_valid, dtlb_filter->ptw_req_valid};
        std::array<TlbToPtwReq, 2> l2_req_b{itlb_rep->ptw_req_bits, dtlb_filter->ptw_req_bits};
        std::array<bool, 2>        l2_resp_r{itlb_rep->ptw_resp_ready, dtlb_filter->ptw_resp_ready};

        l2tlb->wfi_req_d1 = ptw_wfi_req_d1_reg_.read();
        l2tlb->evalComb(l2_req_v, l2_req_b, l2_resp_r,
                        io.ptw_tl_a_ready, io.ptw_tl_d_valid, io.ptw_tl_d_bits,
                        sfence_d, tlbcsr_d, csr_d);

        // ====================================================================
        // 5. LSQ
        // ====================================================================
        lsq->io.redirect            = redir_reg;
        lsq->io.rob_pendingPtr      = io.lsq_pendingPtr;
        lsq->io.enq_req             = io.enqLsq_req;
        lsq->io.ldin                = load_units->io.lq_write;
        lsq->io.mmioStout.ready     = store_units->io.mmioStout.ready;
        lsq->io.ooo_wakeupToLRQ_valid     = io.wakeupToLRQ_valid;
        lsq->io.ooo_wakeupToLRQ_sqIdx     = io.wakeupToLRQ_sqIdx;
        lsq->io.ooo_wakeupToLRQ_og1Cancel = io.wakeupToLRQ_og1Cancel;
        lsq->io.storeAddrIn         = store_units->io.toSqAddr;
        lsq->io.storeAddrInRe       = store_units->io.toSqAddrRe;
        for (int i = 0; i < 2; ++i) {
            lsq->io.unalignQueueReq[i].valid  = store_units->io.toUnalignQueue[i].valid;
            lsq->io.unalignQueueReq[i].sqIdx  = store_units->io.toUnalignQueue[i].sqIdx;
            lsq->io.unalignQueueReq[i].paddr  = store_units->io.toUnalignQueue[i].paddr;
            lsq->io.unalignQueueReq[i].robIdx = store_units->io.toUnalignQueue[i].robIdx;
        }
        lsq->io.storeDataIn         = std_units->io.sqData;

        for (int w = 0; w < 3; ++w) {
            lsq->io.replay_out[w].ready = load_units->io.replay_in[w].ready;

            lsq->io.forward[w].s0_valid          = load_units->io.sq_fwd[w].s0_valid;
            lsq->io.forward[w].s0_vaddr          = load_units->io.sq_fwd[w].s0_vaddr;
            lsq->io.forward[w].s0_size           = load_units->io.sq_fwd[w].s0_size;
            lsq->io.forward[w].s0_sqIdx          = load_units->io.sq_fwd[w].s0_sqIdx;
            lsq->io.forward[w].s0_loadWaitBit    = load_units->io.sq_fwd[w].s0_loadWaitBit;
            lsq->io.forward[w].s0_loadWaitStrict = load_units->io.sq_fwd[w].s0_loadWaitStrict;
            lsq->io.forward[w].s0_waitForRobIdx  = load_units->io.sq_fwd[w].s0_waitForRobIdx;
            lsq->io.forward[w].s1_kill           = load_units->io.sq_fwd[w].s1_kill;
            lsq->io.forward[w].s1_paddr          = load_units->io.sq_fwd[w].s1_paddr;

            lsq->io.bypass[w].s0_valid = load_units->io.unc_bypass[w].s0_valid;
            lsq->io.bypass[w].s0_lqIdx = load_units->io.unc_bypass[w].s0_lqIdx;
            lsq->io.bypass[w].s1_kill  = load_units->io.unc_bypass[w].s1_kill;

            lsq->io.ld_viol_query[w].s1_valid     = load_units->io.ld_viol_query[w].s1_valid;
            lsq->io.ld_viol_query[w].s1_lqIdx     = load_units->io.ld_viol_query[w].s1_lqIdx;
            lsq->io.ld_viol_query[w].s1_sqIdx     = load_units->io.ld_viol_query[w].s1_sqIdx;
            lsq->io.ld_viol_query[w].s1_robIdx    = load_units->io.ld_viol_query[w].s1_robIdx;
            lsq->io.ld_viol_query[w].s1_ftqPtr    = load_units->io.ld_viol_query[w].s1_ftqPtr;
            lsq->io.ld_viol_query[w].s1_ftqOffset = load_units->io.ld_viol_query[w].s1_ftqOffset;
            lsq->io.ld_viol_query[w].s1_isRVC     = load_units->io.ld_viol_query[w].s1_isRVC;
            lsq->io.ld_viol_query[w].s1_paddr     = load_units->io.ld_viol_query[w].s1_paddr;
            lsq->io.ld_viol_query[w].s1_mask      = load_units->io.ld_viol_query[w].s1_mask;
            lsq->io.ld_viol_query[w].s2_kill             = load_units->io.ld_viol_query[w].s2_kill;
            lsq->io.ld_viol_query[w].s2_valid            = load_units->io.ld_viol_query[w].s2_valid;
            lsq->io.ld_viol_query[w].s2_is_nc            = load_units->io.ld_viol_query[w].s2_is_nc;
            lsq->io.ld_viol_query[w].s2_data_valid       = load_units->io.ld_viol_query[w].s2_data_valid;
            lsq->io.ld_viol_query[w].s3_revoke_last      = load_units->io.ld_viol_query[w].s3_revoke_last;
            lsq->io.ld_viol_query[w].s3_revoke_last_last = load_units->io.ld_viol_query[w].s3_revoke_last_last;
        }

        lsq->io.loadWakeup_valid  = dcache->io.loadWakeup_valid;
        lsq->io.loadWakeup_mshrId = dcache->io.loadWakeup_mshrId;
        lsq->io.l2_hint           = l2_hint_r;
        lsq->io.tlb_hint_valid    = dtlb_filter->hint_out.resp_valid;
        lsq->io.tlb_hint_id       = dtlb_filter->hint_out.resp_id;
        lsq->io.tlb_hint_full     = dtlb_filter->hint_out.resp_replay_all;
        lsq->io.release_valid     = dcache->io.release_valid;
        lsq->io.release_paddr     = dcache->io.release_paddr;

        lsq->io.sbuffer_ready      = sbuffer->in_req_ready;
        lsq->io.sbuffer_empty      = sbuffer->sb_empty;
        lsq->io.cmo_req_ready      = dcache->io.cmo_req_ready;
        lsq->io.cmo_resp_valid     = dcache->io.cmo_resp_valid;
        lsq->io.cmo_resp_denied    = dcache->io.cmo_resp_denied;
        lsq->io.cmo_resp_corrupt   = dcache->io.cmo_resp_corrupt;
        lsq->io.uncacheOutstanding = io.csrCtrl.uncache_write_outstanding_enable;

        // MemBlock uncacheState arbiter (MemBlock.scala:1114-1154: s_idle = 0, s_scalar_uncache = 1)
        const uint8_t mb_unc_st = mb_unc_state_reg_.read();
        bool allow_lsq_unc_req  = true;
        bool allow_lsq_unc_resp = io.csrCtrl.uncache_write_outstanding_enable ? true : (mb_unc_st == 1);

        lsq->io.uncache_req_ready    = allow_lsq_unc_req && uncache->lsq_req_ready;
        lsq->io.uncache_resp_valid   = allow_lsq_unc_resp && uncache->lsq_resp_valid;
        lsq->io.uncache_resp_bits    = uncache->lsq_resp_bits;
        lsq->io.uncache_idResp_valid = allow_lsq_unc_resp && uncache->lsq_id_resp_valid;
        lsq->io.uncache_idResp_bits  = uncache->lsq_id_resp_bits;

        lsq->evalComb();

        uint8_t next_mb_unc_st = mb_unc_st;
        if (mb_unc_st == 0) {
            if (lsq->io.uncache_req_valid && uncache->lsq_req_ready &&
                (!lsq->io.uncache_req_bits.nc || !io.csrCtrl.uncache_write_outstanding_enable)) {
                next_mb_unc_st = 1;
            }
        } else if (mb_unc_st == 1) {
            if (uncache->lsq_resp_valid && (allow_lsq_unc_resp && lsq->io.uncache_resp_ready)) {
                next_mb_unc_st = 0;
            }
        }
        mb_unc_state_reg_.write(next_mb_unc_st);

        // ====================================================================
        // 6. UncacheSubsystem & SBuffer & DCache
        // ====================================================================
        const bool cmo_flush   = lsq->io.flushSbuffer_valid;
        const bool fence_flush = io.flushSb;
        const bool amo_flush   = atomics->flush_sbuffer_valid;
        sbuf_flush_valid_reg_.write(fence_flush || amo_flush || cmo_flush);
        sbuf_flush_cmo_reg_.write(cmo_flush);

        uncache->wfi_req = io.wfiReq;
        uncache->evalComb(allow_lsq_unc_req && lsq->io.uncache_req_valid,
                          lsq->io.uncache_req_bits,
                          allow_lsq_unc_resp && lsq->io.uncache_resp_ready,
                          csr_d.uncache_write_outstanding_enable,
                          sbuf_flush_valid_reg_.read(),
                          load_units->io.unc_fwd_s0,
                          load_units->io.unc_fwd_s1_paddr,
                          load_units->io.unc_fwd_s1_kill,
                          io.uncache_tl_a_ready,
                          io.uncache_tl_d_valid,
                          io.uncache_tl_d_bits);

        DCacheToSbufferResp sb_hit_resp{dcache->io.store_main_pipe_hit_resp_valid,
                                        dcache->io.store_main_pipe_hit_resp_id, false, false};
        DCacheToSbufferResp sb_rep_resp{dcache->io.store_replay_resp_valid,
                                        dcache->io.store_replay_resp_id, true, true};
        uint32_t sb_timeout = (csr_d.sbuffer_timeout == 0) ? (1U << 20) : csr_d.sbuffer_timeout;

        sbuffer->evalComb(lsq->io.sbuffer_req,
                          dcache->io.store_req_ready,
                          sb_hit_resp,
                          sb_rep_resp,
                          load_units->io.sbuf_fwd_s0,
                          load_units->io.sbuf_fwd_s1_paddr,
                          load_units->io.sbuf_fwd_s1_kill,
                          lsq->io.sqEmpty,
                          lsq->io.physicalStoreQueueFull,
                          dcache->io.mshr_store_empty,
                          sbuf_flush_valid_reg_.read(),
                          sbuf_flush_cmo_reg_.read(),
                          lsq->io.force_write,
                          sb_timeout,
                          {false, false});

        sb_empty_reg_.write(sbuffer->flush_empty && uncache->flush_empty);

        // Wire DCache inputs
        for (int w = 0; w < 3; ++w) {
            dcache->io.load[w].req_valid           = load_units->io.dcache[w].req_valid;
            dcache->io.load[w].req_bits            = load_units->io.dcache[w].req_bits;
            dcache->io.load[w].s1_paddr_dup_lsu    = load_units->io.dcache[w].s1_paddr_dup_lsu;
            dcache->io.load[w].s1_paddr_dup_dcache = load_units->io.dcache[w].s1_paddr_dup_dcache;
            dcache->io.load[w].s1_kill             = load_units->io.dcache[w].s1_kill;
            dcache->io.load[w].s1_kill_data_read   = load_units->io.dcache[w].s1_kill_data_read;
            dcache->io.load[w].s2_kill             = load_units->io.dcache[w].s2_kill;

            for (int ch = 0; ch < 2; ++ch) {
                dcache->io.forward_D[w][ch].s0_valid  = load_units->io.forward_D[w][ch].s0_valid;
                dcache->io.forward_D[w][ch].s0_mshrId = load_units->io.forward_D[w][ch].s0_mshrId;
                dcache->io.forward_D[w][ch].s1_paddr  = load_units->io.forward_D[w][ch].s1_paddr;
            }
            dcache->io.forward_mshr[w].s0_valid  = load_units->io.forward_mshr[w].s0_valid;
            dcache->io.forward_mshr[w].s0_mshrId = load_units->io.forward_mshr[w].s0_mshrId;
            dcache->io.forward_mshr[w].s1_paddr  = load_units->io.forward_mshr[w].s1_paddr;

            dcache->io.forward_mshrStData[w].s0_valid = load_units->io.forward_mshrStData[w].s0_valid;
            dcache->io.forward_mshrStData[w].s1_paddr = load_units->io.forward_mshrStData[w].s1_paddr;
        }
        dcache->io.store_req_valid    = sbuffer->dcache_req.valid;
        dcache->io.store_req_bits.vaddr = sbuffer->dcache_req.vaddr;
        dcache->io.store_req_bits.addr  = sbuffer->dcache_req.addr;
        dcache->io.store_req_bits.data  = sbuffer->dcache_req.data;
        dcache->io.store_req_bits.mask  = sbuffer->dcache_req.mask;
        dcache->io.store_req_bits.id    = sbuffer->dcache_req.id;
        dcache->io.force_write          = lsq->io.force_write;

        dcache->io.amo_req_valid            = atomics->dcache_req.valid;
        dcache->io.amo_req_bits.cmd         = atomics->dcache_req.cmd;
        dcache->io.amo_req_bits.vaddr       = atomics->dcache_req.vaddr;
        dcache->io.amo_req_bits.addr        = atomics->dcache_req.addr;
        dcache->io.amo_req_bits.word_idx    = static_cast<uint8_t>((atomics->dcache_req.addr >> 3) & 0x7ULL);
        dcache->io.amo_req_bits.amo_data    = atomics->dcache_req.amo_data;
        dcache->io.amo_req_bits.amo_data_hi = atomics->dcache_req.amo_data_hi;
        dcache->io.amo_req_bits.amo_mask    = atomics->dcache_req.amo_mask;
        dcache->io.amo_req_bits.amo_cmp     = atomics->dcache_req.amo_cmp;
        dcache->io.amo_req_bits.amo_cmp_hi  = atomics->dcache_req.amo_cmp_hi;

        dcache->io.pf_req_valid  = dc_pf_valid;
        dcache->io.pf_req_paddr  = dc_pf_paddr;
        dcache->io.pf_req_vaddr  = dc_pf_vaddr;
        dcache->io.pf_req_source = dc_pf_src;

        dcache->io.cmo_req_valid    = lsq->io.cmo_req_valid;
        dcache->io.cmo_req_opcode   = lsq->io.cmo_req_opcode;
        dcache->io.cmo_req_address  = lsq->io.cmo_req_address;
        dcache->io.cmo_resp_ready   = lsq->io.cmo_resp_ready;
        dcache->io.lqEmpty          = lsq->io.lqEmpty;
        dcache->io.l2_pf_store_only = io.pf_l2_pf_store_only;
        dcache->io.wfiReq           = io.wfiReq;
        dcache->io.l2_hint          = l2_hint_r;

        for (int ch = 0; ch < 2; ++ch) {
            dcache->io.tl_out[ch].a_ready = io.dcache_tl[ch].a_ready;
            dcache->io.tl_out[ch].c_ready = io.dcache_tl[ch].c_ready;
            dcache->io.tl_out[ch].e_ready = io.dcache_tl[ch].e_ready;
            dcache->io.tl_out[ch].b_valid = io.dcache_tl[ch].b_valid;
            dcache->io.tl_out[ch].b_bits  = io.dcache_tl[ch].b_bits;
            dcache->io.tl_out[ch].d_valid = io.dcache_tl[ch].d_valid;
            dcache->io.tl_out[ch].d_bits  = io.dcache_tl[ch].d_bits;
        }
        dcache->evalComb();

        if (pass < 3) {
            MemBlockBackwardSnapshot cur_bw = captureBackwardEdges();
            if (sameBackwardEdges(prev_bw, cur_bw)) {
                break;
            }
            prev_bw = cur_bw;
        }
    }

    // ========================================================================
    // Drive Top-Level MemBlock Outputs
    // ========================================================================
    io.enqLsq_canAccept  = lsq->io.enq_canAccept;
    io.enqLsq_resp_lqIdx = lsq->io.enq_resp_lqIdx;
    io.enqLsq_resp_sqIdx = lsq->io.enq_resp_sqIdx;

    for (int w = 0; w < 3; ++w) {
        io.intIssue_lda[w].ready = load_units->io.ldin[w].ready;
        io.intWb_ld[w]           = load_units->io.ldout[w];
        io.wakeup[w]             = load_units->io.wakeup[w];
        io.ld1Cancel[w]          = load_units->io.ld1Cancel[w];
        io.ld2Cancel[w]          = load_units->io.ld2Cancel[w];
        io.ifetchPrefetch[w]     = load_units->io.ifetchPrefetch[w];
    }
    // AtomicsUnit writeback overrides intWb_ld[0] when valid!
    if (atomics->wb_out.toRob_valid) {
        io.intWb_ld[0]               = {};
        io.intWb_ld[0].toRob_valid   = true;
        io.intWb_ld[0].robIdx        = atomics->wb_out.robIdx;
        io.intWb_ld[0].lqIdx         = LqPtr120{};
        io.intWb_ld[0].exceptionVec  = atomics->wb_out.exceptionVec;
        io.intWb_ld[0].isMMIO        = atomics->wb_out.isMMIO;
        io.intWb_ld[0].isRVC         = atomics->wb_out.isRVC;
        io.intWb_ld[0].paddr         = atomics->wb_out.paddr;
        io.intWb_ld[0].vaddr         = atomics->wb_out.vaddr;
        io.intWb_ld[0].toIntRf_valid  = atomics->wb_out.toIntRf_valid;
        io.intWb_ld[0].isFromLoadUnit = false;
        io.intWb_ld[0].int_pdest      = atomics->wb_out.pdest;
        io.intWb_ld[0].int_data       = atomics->wb_out.data;
    }

    for (int i = 0; i < 2; ++i) {
        bool is_amo = io.intIssue_sta[i].valid && ((io.intIssue_sta[i].fuType & MemFuTypeOH::MOU) != 0);
        io.intIssue_sta[i].ready = is_amo ? atomics->in_ready : store_units->io.stin[i].ready;
        io.intWb_st[i]           = store_units->io.stout[i];
        io.updateLFST[i]         = store_units->io.updateLFST[i];
        io.staIqFeedback[i]      = store_units->io.feedbackSlow[i];
        if (amo_state_reg_.read() == static_cast<uint8_t>(i + 1)) {
            io.staIqFeedback[i]        = {};
            io.staIqFeedback[i].valid  = atomics->feedback_slow_valid;
            io.staIqFeedback[i].hit    = atomics->feedback_slow_hit;
            io.staIqFeedback[i].robIdx = atomics->feedback_slow_robIdx;
            io.staIqFeedback[i].sqIdx  = atomics->feedback_slow_sqIdx;
            io.staIqFeedback[i].lqIdx  = atomics->feedback_slow_lqIdx;
        }

        io.intIssue_std[i].ready = std_units->io.stdin_req[i].ready;
        io.intWb_std_valid[i]    = std_units->io.wb_toRob_valid[i];
        io.intWb_std_robIdx[i]   = std_units->io.wb_robIdx[i];
        io.stdIqFeedback[i]      = std_units->io.feedbackSlow[i];
    }

    io.sbIsEmpty      = sb_empty_reg_.read();
    io.mmioBusy       = lsq->io.mmioBusy;
    io.lqFull         = lsq->io.lqFull;
    io.sqFull         = lsq->io.sqFull;
    io.dcacheMSHRFull = dcache->io.mshrFull;
    io.lqDeqPtr       = lsq->io.lqDeqPtr;
    io.sqDeqPtr       = lsq->io.sqDeqPtr;
    io.stIssuePtr     = lsq->io.issuePtrExt;

    io.lqDeq_valid      = lsq->io.lqDeq_valid;
    io.lqDeq_bits       = lsq->io.lqDeq_bits;
    io.sqDeq_valid      = lsq->io.sqDeq_valid;
    io.sqDeq_bits       = lsq->io.sqDeq_bits;
    io.lqRedirect_valid = lsq->io.lqRedirect_valid;
    io.lqRedirect_bits  = lsq->io.lqRedirect_bits;
    io.sqRedirect_valid = lsq->io.sqRedirect_valid;
    io.sqRedirect_bits  = lsq->io.sqRedirect_bits;
    io.lqRecoverStall   = lsq->io.lqRecoverStall;
    io.sqRecoverStall   = lsq->io.sqRecoverStall;

    // Oldest memoryViolation across load_units[0..2], lsq->nack_rollback, lsq->nuke_rollback[0..1]
    RollbackOutBundle best_viol{};
    auto considerViol = [&](const RollbackOutBundle &cand) {
        if (!cand.valid) return;
        if (!best_viol.valid || cand.robIdx < best_viol.robIdx) best_viol = cand;
    };
    for (int w = 0; w < 3; ++w) considerViol(load_units->io.rollback[w]);
    considerViol(lsq->io.nack_rollback);
    for (int s = 0; s < 2; ++s) considerViol(lsq->io.nuke_rollback[s]);
    io.memoryViolation = best_viol;
    io.mdpTrain        = lsq->io.mdpTrain;

    // CoupledL2 TLB & PMP responses (dtlb_pf port 0 + pmp_checkers[6])
    {
        const auto &r0 = dtlb->dtlb_pf.resp_out[0];
        io.l2_tlb_req.resp_valid   = r0.valid;
        io.l2_tlb_req.resp_paddr_0 = r0.paddr & 0xFFFFFFFFFFFFULL;
        io.l2_tlb_req.resp_pbmt_0  = r0.pbmt & 0x3U;
        io.l2_tlb_req.resp_miss    = r0.miss;
        io.l2_tlb_req.resp_gpf_ld  = r0.gpf_ld;
        io.l2_tlb_req.resp_pf_ld   = r0.pf_ld;
        io.l2_tlb_req.resp_af_ld   = r0.af_ld;
        io.l2_pmp_resp             = dtlb->pmp_checkers[6].resp;
    }

    // ExceptionInfoGen -> RegNext outputs (MemBlock.scala:1445-1460)
    io.lsq_vaddr             = lsq_vaddr_reg_.read();
    io.lsq_gpaddr            = lsq_gpaddr_reg_.read();
    io.lsq_vl                = lsq_vl_reg_.read();
    io.lsq_vstart            = lsq_vstart_reg_.read();
    io.lsq_isForVSnonLeafPTE = lsq_vs_nonleaf_reg_.read();
    io.lsq_excp_valid        = lsq_excp_valid_reg_.read();
    {
        std::array<MemExceptionInfoBundle, ExceptionInfoGenHw::NumReqs> excp_reqs{};
        for (int w = 0; w < 3; ++w) excp_reqs[w] = load_units->io.excp_info[w];
        for (int s = 0; s < 2; ++s) excp_reqs[3 + s] = store_units->io.excp_info[s];
        excp_reqs[5]  = vl_excp_info[0];
        excp_reqs[6]  = vl_excp_info[1];
        excp_reqs[7]  = vs_excp_info0[0];
        excp_reqs[8]  = vs_excp_info1[0];
        excp_reqs[9]  = lsq->io.stExcpInfo;
        excp_reqs[10] = lsq->io.ldExcpInfo;
        // [11] vSegmentUnit = idle
        excp_reqs[12] = atomics->excp_info;
        uint64_t gen_va = 0, gen_gpa = 0;
        uint8_t gen_vl = 0, gen_vstart = 0;
        bool gen_vs_nonleaf = false;
        excp_gen_.evalComb(excp_reqs, redir_reg, tlbcsr_d, gen_va, gen_gpa, gen_vs_nonleaf, gen_vl, gen_vstart);
        lsq_vaddr_reg_.write(gen_va);
        lsq_gpaddr_reg_.write(gen_gpa);
        lsq_vl_reg_.write(gen_vl);
        lsq_vstart_reg_.write(gen_vstart);
        lsq_vs_nonleaf_reg_.write(gen_vs_nonleaf);
        lsq_excp_valid_reg_.write(excp_gen_.isValid());
    }

    // ITLB repeater outputs
    io.itlb_req_ready  = itlb_rep->tlb_req_ready;
    io.itlb_resp_valid = itlb_rep->tlb_resp_valid;
    io.itlb_resp_bits  = itlb_rep->tlb_resp_bits;

    // Outer TileLink outputs
    for (int ch = 0; ch < 2; ++ch) {
        io.dcache_tl[ch].a_valid = dcache->io.tl_out[ch].a_valid;
        io.dcache_tl[ch].a_bits  = dcache->io.tl_out[ch].a_bits;
        io.dcache_tl[ch].b_ready = dcache->io.tl_out[ch].b_ready;
        io.dcache_tl[ch].c_valid = dcache->io.tl_out[ch].c_valid;
        io.dcache_tl[ch].c_bits  = dcache->io.tl_out[ch].c_bits;
        io.dcache_tl[ch].d_ready = dcache->io.tl_out[ch].d_ready;
        io.dcache_tl[ch].e_valid = dcache->io.tl_out[ch].e_valid;
        io.dcache_tl[ch].e_bits  = dcache->io.tl_out[ch].e_bits;
    }

    io.uncache_tl_a_valid = uncache->out_a_valid;
    io.uncache_tl_a_bits  = uncache->out_a_bits;
    io.uncache_tl_d_ready = uncache->out_d_ready;

    io.ptw_tl_a_valid = l2tlb->out_a_valid;
    io.ptw_tl_a_bits  = l2tlb->out_a_bits;
    io.ptw_tl_d_ready = l2tlb->out_d_ready;

    ptw_wfi_req_d1_reg_.write(io.wfiReq);
    unc_wfi_safe_reg_.write(uncache->allNoPending() && io.wfiReq);
    ptw_wfi_safe_reg_.write(!l2tlb->hasWaitingResp() && ptw_wfi_req_d1_reg_.read());
    io.wfiSafe     = dcache->io.wfiSafe && unc_wfi_safe_reg_.read() && ptw_wfi_safe_reg_.read();
    can_accept_lsq = io.enqLsq_canAccept;
    issue_ready    = io.intIssue_lda[0].ready;
}

void MemBlock::posedge() {
    if (in_reset) return;

    redirect_valid_reg_.posedge();
    redirect_bits_reg_.posedge();
    sfence_delay_.posedge();
    tlbcsr_delay_.posedge();
    csr_delay_.posedge();
    sb_empty_reg_.posedge();
    unc_wfi_safe_reg_.posedge();
    ptw_wfi_req_d1_reg_.posedge();
    ptw_wfi_safe_reg_.posedge();
    sbuf_flush_valid_reg_.posedge();
    sbuf_flush_cmo_reg_.posedge();
    amo_state_reg_.posedge();
    mb_unc_state_reg_.posedge();
    for (auto &r : l2_hint_reg_) r.posedge();
    excp_gen_.posedge();
    lsq_vaddr_reg_.posedge();
    lsq_gpaddr_reg_.posedge();
    lsq_vl_reg_.posedge();
    lsq_vstart_reg_.posedge();
    lsq_vs_nonleaf_reg_.posedge();
    lsq_excp_valid_reg_.posedge();
    outer_l2pf_delay_.posedge();

    for (int i = 0; i < 2; ++i) {
        vl_split_[i].posedge();
        vs_split_[i].posedge();
        vl_split_pipe_[i].posedge();
        vs_split_pipe_[i].posedge();
        vs_merge_buf_[i].posedge();
    }
    vl_merge_buf_.posedge();
    vfof_buf_.posedge();

    load_units->posedge();
    store_units->posedge();
    std_units->posedge();
    lsq->posedge();
    sbuffer->posedge();
    dcache->posedge();
    dtlb->posedge();
    itlb_rep->posedge(false);
    dtlb_filter->posedge(false);
    l2tlb->posedge();
    uncache->posedge(false);
    atomics->posedge(false);
    prefetcher.posedge();

    vlq_count = lsq->getVlqCount();
    sq_count  = lsq->getSqCount();
}

} // namespace gem5::kmhv3
