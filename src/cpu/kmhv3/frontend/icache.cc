#include "cpu/kmhv3/frontend/icache.hh"
#include <bit>
#include <cstring>

namespace gem5::kmhv3 {

namespace {
inline uint8_t getIdx(uint64_t vaddr) noexcept {
    return static_cast<uint8_t>((vaddr >> 6) & 0xffu);
}

inline uint64_t getPTag(uint64_t paddr) noexcept {
    return (paddr >> 12) & maskBits(36);
}

inline uint64_t getPAddrFromPTag(uint64_t vaddr, uint64_t ptag) noexcept {
    return ((ptag & maskBits(36)) << 12) | (vaddr & 0xfffULL);
}

inline uint64_t getBlkAddrFromPTag(uint64_t vaddr, uint64_t ptag) noexcept {
    return ((ptag & maskBits(36)) << 6) | ((vaddr >> 6) & 0x3fULL);
}

inline uint64_t getPTagFromBlk(uint64_t blk_addr) noexcept {
    return (blk_addr >> 6) & maskBits(36);
}

inline uint64_t getGPAddr(uint64_t gpaddr_from_itlb, uint64_t vaddr) noexcept {
    return (gpaddr_from_itlb & (maskBits(56) & ~0xfffULL)) | (vaddr & 0xfffULL);
}

inline uint8_t encodeMetaParity(uint64_t phyTag, uint32_t maybeRvcMap, bool poison = false) noexcept {
    uint32_t p = static_cast<uint32_t>(std::popcount(phyTag & maskBits(36)) + std::popcount(maybeRvcMap));
    return static_cast<uint8_t>((p ^ (poison ? 1u : 0u)) & 1u);
}

inline uint8_t encodeDataParity(uint64_t bank_word, bool poison = false) noexcept {
    uint32_t p = static_cast<uint32_t>(std::popcount(bank_word));
    return static_cast<uint8_t>((p ^ (poison ? 1u : 0u)) & 1u);
}

inline uint8_t ohToUInt4(uint8_t mask) noexcept {
    uint8_t res = 0;
    if (mask & 0x2u) res |= 1u;
    if (mask & 0x4u) res |= 2u;
    if (mask & 0x8u) res |= 3u;
    return res;
}

inline uint8_t getBankValidMask(bool p0, bool p1, uint8_t blk_offset) noexcept {
    uint8_t bank_low = static_cast<uint8_t>((blk_offset >> 3) & 0x7u);
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        bool v = ((i >= bank_low) && p0) || ((i < bank_low) && p1);
        if (v) mask |= static_cast<uint8_t>(1u << i);
    }
    return mask;
}

inline uint8_t getLineSelMask(uint8_t blk_offset) noexcept {
    uint8_t bank_low = static_cast<uint8_t>((blk_offset >> 3) & 0x7u);
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (i < bank_low) mask |= static_cast<uint8_t>(1u << i);
    }
    return mask;
}

inline uint32_t computeMaybeRvcMap(const std::array<uint64_t, 8>& data) noexcept {
    uint32_t m = 0;
    for (size_t b = 0; b < 8; ++b) {
        for (size_t h = 0; h < 4; ++h) {
            uint16_t hw = static_cast<uint16_t>((data[b] >> (h * 16)) & 0xffffu);
            if ((hw & 3u) != 3u) {
                m |= (1u << (b * 4 + h));
            }
        }
    }
    return m;
}

inline ExceptionType excpFromItlb(const ItlbRespBundle& resp) noexcept {
    if (resp.pf_instr) return ExceptionType{ExceptionType::Pf};
    if (resp.gpf_instr) return ExceptionType{ExceptionType::Gpf};
    if (resp.af_instr) return ExceptionType{ExceptionType::Af};
    return ExceptionType{ExceptionType::None};
}

inline void updateMetaFromMiss(const ICache::MissResp& upd,
                               uint8_t vSetIdx,
                               uint64_t pTag,
                               const ICache::MetaInfo& old_info,
                               bool& updated,
                               ICache::MetaInfo& new_info) noexcept {
    new_info = old_info;
    bool valid = upd.valid && !upd.corrupt;
    bool vset_same = (upd.vSetIdx == vSetIdx);
    bool ptag_same = (getPTagFromBlk(upd.blkPAddr) == pTag);
    bool way_same  = (upd.waymask == old_info.waymask);
    if (valid && vset_same) {
        if (ptag_same) {
            new_info.waymask     = upd.waymask;
            new_info.maybeRvcMap = upd.maybeRvcMap;
            new_info.metaCodes   = encodeMetaParity(pTag, upd.maybeRvcMap, false);
        } else if (way_same) {
            new_info.waymask = 0;
        }
    }
    updated = valid && vset_same && (ptag_same || way_same);
}

inline bool checkMshrHit(const ICache::MissResp& upd,
                         uint8_t vSetIdx,
                         uint64_t pTag,
                         bool valid,
                         bool allow_corrupt) noexcept {
    return valid && upd.valid && (upd.vSetIdx == vSetIdx) &&
           (getPTagFromBlk(upd.blkPAddr) == pTag) && (allow_corrupt || !upd.corrupt);
}
} // namespace

ICache::ICache() {
    reset(true);
}

void ICache::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        ctrl_ready = false;
        tag_array.reset();
        data_array.reset();
        repl_way.fill(0);

        // CtrlUnit reset
        ctrl_q_full_q = ctrl_q_full_d = false;
        ctrl_q_read_q = ctrl_q_read_d = false;
        ctrl_q_index_q = ctrl_q_index_d = 0;
        ctrl_q_data_q = ctrl_q_data_d = 0;
        ctrl_q_mask_q = ctrl_q_mask_d = 0;
        ctrl_q_source_q = ctrl_q_source_d = 0;
        ctrl_q_size_q = ctrl_q_size_d = 0;
        ecc_enable_q = ecc_enable_d = true;
        ecc_itarget_q = ecc_itarget_d = 0;
        ecc_istatus_q = ecc_istatus_d = 0;
        ecc_ierror_q = ecc_ierror_d = 0;
        ecc_iaddr_q = ecc_iaddr_d = 0;
        ctrl_iwaymask_q = ctrl_iwaymask_d = 0;
        ctrl_istate_q = ctrl_istate_d = 0;

        // MetaArray 128-cycle reset
        meta_rst_state_q = meta_rst_state_d = true;
        meta_rst_set_q = meta_rst_set_d = 0;
        for (auto& b : meta_sram) {
            for (auto& s : b) s.fill(MetaSramCell{});
        }
        for (auto& b : meta_valid_q) b.fill(0);
        meta_valid_d = meta_valid_q;
        for (auto& b : meta_rdata_q) b.fill(MetaSramCell{});
        meta_rdata_d = meta_rdata_q;
        meta_rset_q = meta_rset_d = {0, 0};
        meta_r1_rot_q = meta_r1_rot_d = 0;
        meta_wen_d = false;

        // DataArray 256-cycle reset
        data_rst_state_q = data_rst_state_d = true;
        data_rst_set_q = data_rst_set_d = 0;
        for (auto& b : data_sram) {
            for (auto& s : b) s.fill(DataSramCell{});
        }
        for (auto& b : data_rdata_q) b.fill(DataSramCell{});
        data_rdata_d = data_rdata_q;
        for (auto& req_wm : data_r1_waymask_q) req_wm.fill(0);
        data_r1_waymask_d = data_r1_waymask_q;
        data_wen_d = false;

        // Replacer
        for (auto& b : repl_state_q) b.fill(0);
        repl_state_d = repl_state_q;
        repl_victim_valid_q = repl_victim_valid_d = false;
        repl_victim_vset_q = repl_victim_vset_d = 0;
        repl_victim_way_q = repl_victim_way_d = 0;

        // SoftPrefetch
        soft_pf_valid_q = soft_pf_valid_d = false;
        soft_pf_req_q = soft_pf_req_d = PrefetchReqBundle{};

        // PrefetchPipe
        pf_s1_valid_q = pf_s1_valid_d = false;
        pf_s1_state_q = pf_s1_state_d = PF_S1_Idle;
        pf_s0_fire_next_q = pf_s0_fire_next_d = false;
        pf_s1_meta_resend_next_q = pf_s1_meta_resend_next_d = false;
        pf_s1_waitItlb_q = pf_s1_waitItlb_d = false;
        pf_tlb_latch_q = pf_tlb_latch_d = false;
        pf_hold_pTag_q = pf_hold_pTag_d = 0;
        pf_hold_excp_q = pf_hold_excp_d = ExceptionType{};
        pf_hold_pbmt_q = pf_hold_pbmt_d = 0;
        pf_hold_gpAddr_q = pf_hold_gpAddr_d = {0, 0};
        pf_hold_vsNonLeaf_q = pf_hold_vsNonLeaf_d = false;
        pf_s1_metaReg_q = pf_s1_metaReg_d = {};

        pf_s2_valid_q = pf_s2_valid_d = false;
        pf_s2_mshrHits_q = pf_s2_mshrHits_d = {false, false};
        pf_s2_hasSend_q = pf_s2_hasSend_d = {false, false};

        // WayLookup
        wl_entries_q.fill(WayLookupEntry{});
        wl_entries_d = wl_entries_q;
        wl_readPtr_q = wl_readPtr_d = WayLookupPtr{false, 0};
        wl_writePtr_q = wl_writePtr_d = WayLookupPtr{false, 0};
        wl_tailFtqIdx_q = wl_tailFtqIdx_d = FtqPtr{false, 0};
        wl_excpValid_q = wl_excpValid_d = false;
        wl_excpBits_q = wl_excpBits_d = WayLookupExcpEntry{};
        wl_excpPtr_q = wl_excpPtr_d = WayLookupPtr{false, 0};

        // MainPipe
        mp_s1_valid_q = mp_s1_valid_d = false;
        mp_s0_fire_next_q = mp_s0_fire_next_d = false;
        mp_s1_mshrValidReg_q = mp_s1_mshrValidReg_d = {};
        mp_s1_bankMshrValidReg_q = mp_s1_bankMshrValidReg_d = {0, 0};
        mp_s1_mshrDatasReg_q.fill(0);
        mp_s1_mshrDatasReg_d.fill(0);
        mp_s1_mshrRvcReg_q = mp_s1_mshrRvcReg_d = 0;
        mp_hold_hits_q = mp_hold_hits_d = {};
        for (auto& d : mp_hold_data_q) d.fill(0);
        mp_hold_data_d = mp_hold_data_q;
        mp_hold_rvc_q = mp_hold_rvc_d = {0, 0};
        mp_tl_corrupt_q = mp_tl_corrupt_d = {};
        mp_tl_denied_q = mp_tl_denied_d = {};
        mp_s1_hasSend_q.fill(false);
        mp_s1_hasSend_d.fill(false);

        mp_s2_valid_q = mp_s2_valid_d = false;
        mp_s1_fire_next_q = mp_s1_fire_next_d = false;
        ic_err_valid_q = ic_err_valid_d = false;
        ic_err_paddr_q = ic_err_paddr_d = 0;
        ic_err_tag_q = ic_err_tag_d = false;
        ic_err_data_q = ic_err_data_d = false;

        // MissUnit
        mshrs_q.fill(MshrReg{});
        mshrs_d.fill(MshrReg{});
        prio_fifo_q.fill(0);
        prio_fifo_d.fill(0);
        prio_enq_q = prio_enq_d = PrioFifoPtr{false, 0};
        prio_deq_q = prio_deq_d = PrioFifoPtr{false, 0};
        mu_beatCnt_q = mu_beatCnt_d = 0;
        mu_respData_q.fill(0);
        mu_respData_d.fill(0);
        mu_lastFireNext_q = mu_lastFireNext_d = false;
        mu_idNext_q = mu_idNext_d = 0;
        mu_corrupt_q = mu_corrupt_d = false;
        mu_denied_q = mu_denied_d = false;
        mu_info_blkPAddr_q = mu_info_blkPAddr_d = 0;
        mu_info_vSetIdx_q = mu_info_vSetIdx_d = 0;
        mu_info_way_q = mu_info_way_d = 0;

        cur_to_ifu = ICacheToIfuOut{};
        cur_itlb_req = ItlbReqBundle{};
        cur_itlb_flush_pipe = false;
        cur_to_pf_ready = false;
        cur_to_mp_ready = false;
        cur_real_two_fetch = false;
        cur_wfi_safe = true;
    } else {
        ctrl_ready = !ctrl_q_full_q;
    }
}

void ICache::evalComb() {
    ctrl_ready = !in_reset && !ctrl_q_full_q;
}

void ICache::evalPhase1(FrontendPortIO& io,
                        ITLB& itlb,
                        const TlbCsrState& delayed_tlb_csr,
                        bool redirect_flush,
                        const BpuFlushInfo& bpu_flush,
                        bool ftq_to_pf_valid,
                        const FtqToPrefetchBundle& ftq_to_pf_bits,
                        bool /*ftq_to_mp_valid*/,
                        const FtqToMainPipeBundle& /*ftq_to_mp_bits*/,
                        bool csr_pf_enable,
                        bool /*fencei*/,
                        bool /*wfi_req*/) {
    // -------------------------------------------------------------------------
    // 1. CtrlUnit outputs & MetaReadResp
    // -------------------------------------------------------------------------
    io.icache_ctrl_a_ready = !ctrl_q_full_q;
    ctrl_ready = !in_reset && io.icache_ctrl_a_ready;
    io.icache_ctrl_d_valid  = ctrl_q_full_q;
    io.icache_ctrl_d_opcode = ctrl_q_read_q ? 1u : 0u;
    io.icache_ctrl_d_size   = ctrl_q_size_q;
    io.icache_ctrl_d_source = ctrl_q_source_q;

    bool ctrl_valid_reg = ((ctrl_q_index_q >> 1) == 0u);
    if (ctrl_valid_reg) {
        if ((ctrl_q_index_q & 1u) != 0u) {
            io.icache_ctrl_d_data = ecc_iaddr_q & maskBits(48);
        } else {
            io.icache_ctrl_d_data =
                (static_cast<uint64_t>(ecc_ierror_q & 7u) << 7) |
                (static_cast<uint64_t>(ecc_istatus_q & 7u) << 4) |
                (static_cast<uint64_t>(ecc_itarget_q & 3u) << 2) |
                (ecc_enable_q ? 1ULL : 0ULL);
        }
    } else {
        io.icache_ctrl_d_data = 0ULL;
    }

    bool ecc_enable = ecc_enable_q;
    bool ctrl_injecting = (ecc_istatus_q == 1u); // Working = 1

    // MetaArray read response (reverted from interleaved banks)
    std::array<std::array<MetaSramCell, Ways>, 2> meta_resp_cells{};
    std::array<uint8_t, 2> meta_resp_valids{0, 0};
    for (size_t p = 0; p < 2; ++p) {
        size_t bank = (meta_r1_rot_q == 0u) ? p : (1u - p);
        meta_resp_cells[p]  = meta_rdata_q[bank];
        meta_resp_valids[p] = meta_valid_q[bank][meta_rset_q[bank] & 0x7fu];
    }

    // DataArray read response
    std::array<std::array<uint64_t, DataBanks>, 2> data_resp_words{};
    std::array<uint8_t, 2> data_resp_codes{0, 0};
    for (size_t req_i = 0; req_i < 2; ++req_i) {
        uint8_t codes = 0;
        for (size_t b = 0; b < DataBanks; ++b) {
            uint8_t wm = data_r1_waymask_q[req_i][b];
            uint64_t wdata = 0;
            uint8_t wcode = 0;
            for (size_t w = 0; w < Ways; ++w) {
                if ((wm >> w) & 1u) {
                    wdata |= data_rdata_q[b][w].data;
                    wcode |= data_rdata_q[b][w].code;
                }
            }
            data_resp_words[req_i][b] = wdata;
            if (wcode & 1u) codes |= static_cast<uint8_t>(1u << b);
        }
        data_resp_codes[req_i] = codes;
    }

    // -------------------------------------------------------------------------
    // 2. MissUnit response (registered from last cycle lastFire)
    // -------------------------------------------------------------------------
    cur_miss_resp = MissResp{};
    uint8_t mshr_id = mu_idNext_q % NumAllMshr;
    bool mshr_info_valid = mshrs_q[mshr_id].valid && !mshrs_q[mshr_id].flush && !mshrs_q[mshr_id].fencei;
    cur_miss_resp.valid       = mshr_info_valid && mu_lastFireNext_q;
    cur_miss_resp.blkPAddr    = mu_info_blkPAddr_q;
    cur_miss_resp.vSetIdx     = mu_info_vSetIdx_q;
    cur_miss_resp.waymask     = static_cast<uint8_t>(1u << (mu_info_way_q & 3u));
    cur_miss_resp.data        = mu_respData_q;
    cur_miss_resp.maybeRvcMap = computeMaybeRvcMap(mu_respData_q);
    cur_miss_resp.corrupt     = mu_corrupt_q;
    cur_miss_resp.denied      = mu_denied_q;

    // -------------------------------------------------------------------------
    // 3. WayLookup combinational updateStall & read output
    // -------------------------------------------------------------------------
    wl_entries_d = wl_entries_q;
    std::array<bool, WayLookupSize> wl_entry_updated{};
    for (size_t idx = 0; idx < WayLookupSize; ++idx) {
        bool any_upd = false;
        for (size_t p = 0; p < 2; ++p) {
            MetaInfo old_mi{wl_entries_q[idx].waymask[p], wl_entries_q[idx].maybeRvcMap[p], wl_entries_q[idx].metaCodes[p]};
            MetaInfo new_mi{};
            bool upd = false;
            updateMetaFromMiss(cur_miss_resp, wl_entries_q[idx].vSetIdx[p], wl_entries_q[idx].pTag, old_mi, upd, new_mi);
            if (upd) {
                wl_entries_d[idx].waymask[p]     = new_mi.waymask;
                wl_entries_d[idx].maybeRvcMap[p] = new_mi.maybeRvcMap;
                wl_entries_d[idx].metaCodes[p]   = new_mi.metaCodes;
                any_upd = true;
            }
        }
        wl_entry_updated[idx] = any_upd;
    }

    bool wl_empty = WayLookupPtr::isEmpty(wl_writePtr_q, wl_readPtr_q);
    size_t wl_num_valid = WayLookupPtr::distanceBetween(wl_writePtr_q, wl_readPtr_q);
    size_t wl_num_free  = WayLookupSize - wl_num_valid;
    bool wl_upd_stall0 = wl_entry_updated[wl_readPtr_q.value];
    bool wl_upd_stall1 = wl_entry_updated[(wl_readPtr_q + 1).value];

    bool wl_to_mp_valid  = !wl_empty && !wl_upd_stall0 && !redirect_flush;
    bool wl_can_deq_two  = (wl_num_valid > 1) && !wl_upd_stall0 && !wl_upd_stall1;
    bool wl_write_ready  = (wl_num_free >= 2) && !wl_excpValid_q;

    // -------------------------------------------------------------------------
    // 4. PrefetchPipe S1/S2/S0 -> ITLB request & WayLookup write & prefetch missReq
    // -------------------------------------------------------------------------
    const ItlbRespBundle& from_itlb = itlb.getItlbResp();
    bool pf_bpu_s1_flush = !pf_s1_isSoft_q && bpu_flush.shouldFlushByStage3(pf_s1_ftqIdx_q, pf_s1_valid_q);
    bool pf_s1_flush     = redirect_flush || pf_bpu_s1_flush;
    cur_itlb_flush_pipe  = pf_s1_flush;

    bool pf_s1_needItlb = (pf_s0_fire_next_q || pf_s1_waitItlb_q) && from_itlb.miss;
    bool tlb_valid_pulse = (pf_s0_fire_next_q || pf_s1_waitItlb_q) && !from_itlb.miss;
    bool tlb_finish = pf_s1_flush ? false : (tlb_valid_pulse || pf_tlb_latch_q);

    uint64_t s1_pTag = tlb_valid_pulse ? getPTag(from_itlb.paddr) : pf_hold_pTag_q;
    ExceptionType s1_itlbExcpRaw = tlb_valid_pulse ? excpFromItlb(from_itlb) : pf_hold_excp_q;
    uint8_t s1_itlbPbmt = tlb_valid_pulse ? from_itlb.pbmt : pf_hold_pbmt_q;
    std::array<uint64_t, 2> s1_gpAddr = {
        tlb_valid_pulse ? getGPAddr(from_itlb.gpaddr, pf_s1_req_q[0].startVAddr) : pf_hold_gpAddr_q[0],
        tlb_valid_pulse ? getGPAddr(from_itlb.gpaddr, pf_s1_req_q[1].startVAddr) : pf_hold_gpAddr_q[1]
    };
    bool s1_vsNonLeaf = tlb_valid_pulse ? from_itlb.isForVSnonLeafPTE : pf_hold_vsNonLeaf_q;

    ExceptionType s1_itlbExcp = pf_s1_backExcp_q || s1_itlbExcpRaw;

    // Meta SRAM check in PrefetchPipe S1
    std::array<MetaInfo, 2> pf_s1_sramMeta{};
    for (size_t p = 0; p < 2; ++p) {
        uint8_t wm = 0;
        uint32_t rvc_sel = 0;
        uint8_t code_sel = 0;
        if (!ctrl_injecting) {
            for (size_t w = 0; w < Ways; ++w) {
                if (((meta_resp_valids[p] >> w) & 1u) && (meta_resp_cells[p][w].phyTag == s1_pTag)) {
                    wm |= static_cast<uint8_t>(1u << w);
                    rvc_sel  |= meta_resp_cells[p][w].maybeRvcMap;
                    code_sel |= meta_resp_cells[p][w].code;
                }
            }
        }
        pf_s1_sramMeta[p] = MetaInfo{wm, rvc_sel, code_sel};
    }

    bool s1_sram_v0 = pf_s0_fire_next_q || pf_s1_meta_resend_next_q;
    bool s1_sram_v1 = s1_sram_v0 && pf_s1_doubleLine_q;
    std::array<bool, 2> s1_sramValid{s1_sram_v0, s1_sram_v1};
    bool s1_mshrValid = cur_miss_resp.valid && !cur_miss_resp.corrupt;

    std::array<MetaInfo, 2> pf_s1_metaInfo{};
    for (size_t p = 0; p < 2; ++p) {
        MetaInfo base_mi = s1_sramValid[p] ? pf_s1_sramMeta[p] : pf_s1_metaReg_q[p];
        bool dummy_upd = false;
        updateMetaFromMiss(cur_miss_resp, pf_s1_metaSetIdx_q[p], s1_pTag, base_mi, dummy_upd, pf_s1_metaInfo[p]);
        pf_s1_metaReg_d[p] = (s1_sramValid[p] || s1_mshrValid) ? pf_s1_metaInfo[p] : pf_s1_metaReg_q[p];
    }

    std::array<bool, 2> pf_s1_sramHits{pf_s1_metaInfo[0].waymask != 0u, pf_s1_metaInfo[1].waymask != 0u};

    // TwoPrefetchCase::generateReqMetaInfo
    bool tc_same  = (pf_s1_twoCase_q & 0x1u) != 0u;
    bool tc_ov1   = (pf_s1_twoCase_q & 0x2u) != 0u;
    bool tc_ov2   = (pf_s1_twoCase_q & 0x4u) != 0u;
    bool tc_inter = (pf_s1_twoCase_q & 0x8u) != 0u;
    std::array<std::array<MetaInfo, 2>, 2> pf_req_meta{};
    pf_req_meta[0][0] = tc_ov2 ? pf_s1_metaInfo[1] : pf_s1_metaInfo[0];
    pf_req_meta[0][1] = (tc_ov2 || tc_inter) ? MetaInfo{} : pf_s1_metaInfo[1];
    pf_req_meta[1][0] = (tc_same || tc_ov2) ? pf_s1_metaInfo[0] : pf_s1_metaInfo[1];
    pf_req_meta[1][1] = (tc_ov1 || tc_inter) ? MetaInfo{} : pf_s1_metaInfo[1];

    // PMP port 1 check for PrefetchPipe S1
    PmpResp pf_pmp_resp = itlb.checkPmp(getPAddrFromPTag(pf_s1_req_q[0].startVAddr, s1_pTag),
                                        3, 2, delayed_tlb_csr.priv_imode,
                                        delayed_tlb_csr.priv_debug, delayed_tlb_csr.mbmc_CMODE);
    ExceptionType pf_s1_excpOut = s1_itlbExcp || pf_pmp_resp.toException();
    bool pf_s1_isMmio = pf_pmp_resp.mmio || (s1_itlbPbmt == 1u || s1_itlbPbmt == 2u);

    // WayLookup enqueue from PrefetchPipe S1
    bool wl_enq_base = ((pf_s1_state_q == PF_S1_EnqWay) || (pf_s1_state_q == PF_S1_Idle && tlb_finish)) &&
                       !cur_miss_resp.valid && !pf_s1_flush && !pf_s1_isSoft_q;
    bool wl_enq0_valid = wl_enq_base;
    bool wl_enq1_valid = wl_enq_base && (pf_s1_twoCase_q != 0u);
    bool wl_enq0_fire  = wl_enq0_valid && wl_write_ready;
    bool wl_enq1_fire  = wl_enq1_valid && wl_write_ready;

    // PrefetchPipe S2 miss evaluation (to compute pf_s2_ready before S1 FSM!)
    std::array<bool, 2> pf_s2_mshr_now{};
    for (size_t p = 0; p < 2; ++p) {
        bool hit_now = checkMshrHit(cur_miss_resp, pf_s2_metaSetIdx_q[p], pf_s2_pTag_q, pf_s2_valid_q, false);
        pf_s2_mshr_now[p] = pf_s2_mshrHits_q[p] || hit_now;
    }
    std::array<bool, 2> pf_s2_hits{
        pf_s2_mshr_now[0] || pf_s2_sramHits_q[0],
        pf_s2_mshr_now[1] || pf_s2_sramHits_q[1]
    };
    std::array<bool, 2> pf_s2_miss{
        !pf_s2_hits[0] && pf_s2_excp_q.isNone() && !pf_s2_isMmio_q,
        !pf_s2_hits[1] && pf_s2_doubleLine_q && pf_s2_excp_q.isNone() && !pf_s2_isMmio_q
    };
    bool pf_s2_finish = (pf_s2_hasSend_q[0] || !pf_s2_miss[0]) && (pf_s2_hasSend_q[1] || !pf_s2_miss[1]);
    bool pf_s2_ready  = pf_s2_finish || !pf_s2_valid_q;
    bool pf_s2_fire   = pf_s2_valid_q && pf_s2_finish && !redirect_flush;

    // MetaArray read ready (depends on meta write & fencei; compute MissUnit writeSramValid first!)
    bool mu_write_sram = cur_miss_resp.valid && !mu_corrupt_q && !redirect_flush;
    // Note: fencei also suppresses writeSramValid and meta_read_ready; checked in Phase 2, wait:
    // Let us check meta_read_ready right here! Wait: fencei is passed to evalPhase1 too!
    // Let us check: we have fencei parameter in evalPhase1 — let us use it!

    // PrefetchPipe S2 arbiter output to MissUnit
    p1_pf_miss_valid = false;
    p1_pf_miss_blk = 0;
    p1_pf_miss_vset = 0;
    p1_pf_miss_chosen = 0;
    for (uint8_t p = 0; p < 2; ++p) {
        if (pf_s2_valid_q && pf_s2_miss[p] && !pf_s2_hasSend_q[p]) {
            p1_pf_miss_valid  = true;
            p1_pf_miss_blk    = getBlkAddrFromPTag(pf_s2_metaVAddr_q[p], pf_s2_pTag_q);
            p1_pf_miss_vset   = pf_s2_metaSetIdx_q[p];
            p1_pf_miss_chosen = p;
            break;
        }
    }

    // Store WayLookup write data if firing
    wl_writePtr_d  = wl_writePtr_q;
    wl_tailFtqIdx_d = wl_tailFtqIdx_q;
    wl_excpValid_d = wl_excpValid_q;
    wl_excpBits_d  = wl_excpBits_q;
    wl_excpPtr_d   = wl_excpPtr_q;

    bool wl_bpu_s3_flush = bpu_flush.shouldFlushByStage3(wl_tailFtqIdx_q, true);
    WayLookupPtr wl_bpu_flush_ptr = wl_writePtr_q - 1;

    if (redirect_flush) {
        wl_writePtr_d   = WayLookupPtr{false, 0};
        wl_tailFtqIdx_d = FtqPtr{false, 0};
        wl_excpValid_d  = false;
    } else if (wl_bpu_s3_flush && !wl_empty) {
        wl_writePtr_d = wl_bpu_flush_ptr;
        if (wl_excpPtr_q == wl_bpu_flush_ptr) wl_excpValid_d = false;
    } else if (wl_enq0_fire) {
        auto makeWlEntry = [&](size_t i) -> WayLookupEntry {
            WayLookupEntry e{};
            e.vSetIdx     = {getIdx(pf_s1_req_q[i].startVAddr), getIdx(pf_s1_req_q[i].nextLineVAddr)};
            e.waymask     = {pf_req_meta[i][0].waymask, pf_req_meta[i][1].waymask};
            e.pTag        = s1_pTag;
            e.maybeRvcMap = {pf_req_meta[i][0].maybeRvcMap, pf_req_meta[i][1].maybeRvcMap};
            e.metaCodes   = {pf_req_meta[i][0].metaCodes, pf_req_meta[i][1].metaCodes};
            e.isMmio      = pf_s1_isMmio;
            e.itlbPbmt    = s1_itlbPbmt;
            return e;
        };
        wl_entries_d[wl_writePtr_q.value] = makeWlEntry(0);
        if (wl_enq1_fire) {
            wl_entries_d[(wl_writePtr_q + 1).value] = makeWlEntry(1);
        }
        wl_writePtr_d   = wl_writePtr_q + (wl_enq1_fire ? 2u : 1u);
        wl_tailFtqIdx_d = wl_enq1_fire ? pf_s1_req_q[1].ftqIdx : pf_s1_req_q[0].ftqIdx;
        if (s1_itlbExcp.hasException()) {
            wl_excpValid_d = true;
            wl_excpBits_d  = WayLookupExcpEntry{s1_itlbExcp, s1_gpAddr[0], s1_vsNonLeaf};
            wl_excpPtr_d   = wl_writePtr_q;
        }
    }

    // Hold latches for PrefetchPipe S1
    pf_hold_pTag_d      = tlb_valid_pulse ? s1_pTag        : pf_hold_pTag_q;
    pf_hold_excp_d      = tlb_valid_pulse ? s1_itlbExcpRaw : pf_hold_excp_q;
    pf_hold_pbmt_d      = tlb_valid_pulse ? s1_itlbPbmt    : pf_hold_pbmt_q;
    pf_hold_gpAddr_d    = tlb_valid_pulse ? s1_gpAddr      : pf_hold_gpAddr_q;
    pf_hold_vsNonLeaf_d = tlb_valid_pulse ? s1_vsNonLeaf   : pf_hold_vsNonLeaf_q;

    // -------------------------------------------------------------------------
    // 5. MainPipe S1 & S2 -> toIfu.req.valid/bits/corrupt & fetch missReq
    // -------------------------------------------------------------------------
    std::array<bool, 2> mp_s1_isCross{
        isCrossLineFast(mp_s1_req_q[0].vAddr[0], mp_s1_req_q[0].endPosition),
        isCrossLineFast(mp_s1_req_q[1].vAddr[0], mp_s1_req_q[1].endPosition)
    };
    std::array<uint8_t, 2> mp_s1_takenOff{
        getFtqOffset(mp_s1_req_q[0].vAddr[0], mp_s1_req_q[0].endPosition),
        getFtqOffset(mp_s1_req_q[1].vAddr[0], mp_s1_req_q[1].endPosition)
    };
    uint64_t mp_s1_pTag = mp_s1_wl_q[0].pTag;
    std::array<uint8_t, 2> mp_s1_offset{
        static_cast<uint8_t>(mp_s1_req_q[0].vAddr[0] & 0x3fu),
        static_cast<uint8_t>(mp_s1_req_q[1].vAddr[0] & 0x3fu)
    };
    std::array<uint8_t, 2> mp_s1_lineSel{
        getLineSelMask(mp_s1_offset[0]),
        getLineSelMask(mp_s1_offset[1])
    };
    std::array<std::array<bool, 2>, 2> mp_s1_sramHits{{
        {mp_s1_wl_q[0].waymask[0] != 0u, mp_s1_wl_q[0].waymask[1] != 0u},
        {mp_s1_wl_q[1].waymask[0] != 0u, mp_s1_wl_q[1].waymask[1] != 0u}
    }};
    std::array<std::array<bool, 2>, 2> mp_s1_lineValid{{
        {mp_s1_req_q[0].valid, mp_s1_req_q[0].valid && mp_s1_isCross[0]},
        {mp_s1_req_q[1].valid, mp_s1_req_q[1].valid && mp_s1_isCross[1]}
    }};
    std::array<std::array<bool, 2>, 2> mp_s1_sramValid{{
        {mp_s0_fire_next_q && mp_s1_lineValid[0][0], mp_s0_fire_next_q && mp_s1_lineValid[0][1]},
        {mp_s0_fire_next_q && mp_s1_lineValid[1][0], mp_s0_fire_next_q && mp_s1_lineValid[1][1]}
    }};
    std::array<uint8_t, 2> mp_s1_bankSramValid{
        getBankValidMask(mp_s1_sramValid[0][0], mp_s1_sramValid[0][1], mp_s1_offset[0]),
        getBankValidMask(mp_s1_sramValid[1][0], mp_s1_sramValid[1][1], mp_s1_offset[1])
    };

    // Current-cycle MSHR hit check (latched into mp_s1_mshrValidReg_d for NEXT cycle!)
    std::array<std::array<bool, 2>, 2> mp_s1_mshrValidNow{};
    for (size_t i = 0; i < 2; ++i) {
        for (size_t p = 0; p < 2; ++p) {
            mp_s1_mshrValidNow[i][p] = checkMshrHit(
                cur_miss_resp, mp_s1_req_q[i].vSetIdx[p], mp_s1_pTag,
                mp_s1_valid_q && mp_s1_lineValid[i][p], true);
        }
    }
    mp_s1_mshrValidReg_d = mp_s1_mshrValidNow;
    mp_s1_bankMshrValidReg_d = {
        getBankValidMask(mp_s1_mshrValidNow[0][0], mp_s1_mshrValidNow[0][1], mp_s1_offset[0]),
        getBankValidMask(mp_s1_mshrValidNow[1][0], mp_s1_mshrValidNow[1][1], mp_s1_offset[1])
    };
    mp_s1_mshrDatasReg_d = cur_miss_resp.data;
    mp_s1_mshrRvcReg_d   = cur_miss_resp.maybeRvcMap;

    // DataHoldBypass using 1-cycle registered mp_s1_mshrValidReg_q!
    std::array<std::array<bool, 2>, 2> mp_s1_hits{};
    std::array<std::array<uint64_t, DataBanks>, 2> mp_s1_data{};
    std::array<uint32_t, 2> mp_s1_rvc{0, 0};

    for (size_t i = 0; i < 2; ++i) {
        for (size_t p = 0; p < 2; ++p) {
            bool en = mp_s1_mshrValidReg_q[i][p] || mp_s1_sramValid[i][p];
            bool val = mp_s1_mshrValidReg_q[i][p] || mp_s1_sramHits[i][p];
            mp_s1_hits[i][p]     = en ? val : mp_hold_hits_q[i][p];
            mp_hold_hits_d[i][p] = mp_s1_hits[i][p];
        }

        uint32_t merged_rvc = 0;
        for (size_t b = 0; b < DataBanks; ++b) {
            bool m_v = ((mp_s1_bankMshrValidReg_q[i] >> b) & 1u) != 0u;
            bool s_v = ((mp_s1_bankSramValid[i] >> b) & 1u) != 0u;
            bool en  = m_v || s_v;
            uint64_t w_in = m_v ? mp_s1_mshrDatasReg_q[b] : data_resp_words[i][b];
            mp_s1_data[i][b]     = en ? w_in : mp_hold_data_q[i][b];
            mp_hold_data_d[i][b] = mp_s1_data[i][b];

            uint32_t sram_rvc_line = ((mp_s1_lineSel[i] >> b) & 1u)
                ? mp_s1_wl_q[i].maybeRvcMap[1]
                : mp_s1_wl_q[i].maybeRvcMap[0];
            uint32_t rvc_nibble_in = m_v
                ? ((mp_s1_mshrRvcReg_q >> (b * 4)) & 0xfu)
                : ((sram_rvc_line >> (b * 4)) & 0xfu);
            uint32_t rvc_nibble_hold = (mp_hold_rvc_q[i] >> (b * 4)) & 0xfu;
            uint32_t rvc_nibble = en ? rvc_nibble_in : rvc_nibble_hold;
            merged_rvc |= (rvc_nibble << (b * 4));
        }
        mp_s1_rvc[i]     = merged_rvc;
        mp_hold_rvc_d[i] = merged_rvc;
    }

    // PMP port 0 check for MainPipe S1
    PmpResp mp_pmp_resp = itlb.checkPmp(getPAddrFromPTag(mp_s1_req_q[0].vAddr[0], mp_s1_pTag),
                                        3, 2, delayed_tlb_csr.priv_imode,
                                        delayed_tlb_csr.priv_debug, delayed_tlb_csr.mbmc_CMODE);
    ExceptionType mp_s1_excp = mp_s1_excp_q[0].itlbException || mp_pmp_resp.toException();
    bool mp_s1_isMmio = mp_pmp_resp.mmio || (mp_s1_wl_q[0].itlbPbmt == 1u || mp_s1_wl_q[0].itlbPbmt == 2u);

    std::array<bool, 4> mp_should_fetch{};
    for (size_t i = 0; i < 2; ++i) {
        for (size_t p = 0; p < 2; ++p) {
            mp_should_fetch[i * 2 + p] = !mp_s1_hits[i][p] && mp_s1_lineValid[i][p] &&
                                         mp_s1_excp.isNone() && !mp_s1_isMmio;
        }
    }

    p1_mp_s1_flush = redirect_flush || bpu_flush.shouldFlushByStage3(mp_s1_req_q[0].ftqIdx, mp_s1_valid_q);
    p1_mp_s1_fetchFinish = !(mp_should_fetch[0] || mp_should_fetch[1] || mp_should_fetch[2] || mp_should_fetch[3]);

    p1_mp_miss_valid = false;
    p1_mp_miss_blk = 0;
    p1_mp_miss_vset = 0;
    p1_mp_miss_chosen = 0;
    for (uint8_t k = 0; k < 4; ++k) {
        if (mp_s1_valid_q && mp_should_fetch[k] && !mp_s1_hasSend_q[k] && !p1_mp_s1_flush) {
            size_t r_idx = k >> 1;
            size_t l_idx = k & 1u;
            p1_mp_miss_valid  = true;
            p1_mp_miss_blk    = getBlkAddrFromPTag(mp_s1_req_q[r_idx].vAddr[l_idx], mp_s1_pTag);
            p1_mp_miss_vset   = mp_s1_req_q[r_idx].vSetIdx[l_idx];
            p1_mp_miss_chosen = k;
            break;
        }
    }

    ExceptionType mp_tl_excp{};
    for (size_t i = 0; i < 2; ++i) {
        for (size_t p = 0; p < 2; ++p) {
            bool pv = mp_s1_lineValid[i][p];
            mp_tl_excp = mp_tl_excp || ExceptionType::fromTileLink(mp_tl_corrupt_q[i][p] && pv,
                                                                   mp_tl_denied_q[i][p] && pv);
        }
    }
    ExceptionType mp_s1_excpOut = mp_s1_excp || mp_tl_excp;

    // Drive cur_to_ifu.reqValid / reqBits / corrupt / perf / topdown
    cur_to_ifu = ICacheToIfuOut{};
    cur_to_ifu.reqValid = mp_s1_valid_q && p1_mp_s1_fetchFinish && !p1_mp_s1_flush;
    for (size_t i = 0; i < 2; ++i) {
        auto& out = cur_to_ifu.reqBits[i];
        out.valid               = mp_s1_req_q[i].valid;
        out.startVAddr          = mp_s1_req_q[i].vAddr[0];
        out.ftqIdx              = mp_s1_req_q[i].ftqIdx;
        out.takenCfiOffsetValid = mp_s1_req_q[i].taken;
        out.takenCfiOffsetBits  = mp_s1_takenOff[i];
        out.range               = static_cast<uint32_t>(0xffffffffULL >> (31u - (mp_s1_takenOff[i] & 0x1fu)));
        out.size                = static_cast<uint8_t>((mp_s1_takenOff[i] & 0x1fu) + 1u);
        out.data                = mp_s1_data[i];
        out.maybeRvcMap         = mp_s1_rvc[i];
        out.perfIsCrossLine     = mp_s1_isCross[i];

        out.exception          = mp_s1_excpOut;
        out.pmpMmio            = mp_pmp_resp.mmio;
        out.isBackendException = mp_s1_req_q[i].hasBackendException;
        out.hasSatpFlush       = mp_s1_req_q[i].hasSatpFlush;
        out.isForVSnonLeafPTE  = mp_s1_excp_q[i].isForVSnonLeafPTE;
        out.itlbPbmt           = mp_s1_wl_q[i].itlbPbmt;
        out.pAddr              = getPAddrFromPTag(mp_s1_req_q[i].vAddr[0], mp_s1_pTag);
        out.gpAddr             = mp_s1_excp_q[i].gpAddr;
    }

    // MainPipe S2 parity check -> cur_to_ifu.corrupt & ic_err
    bool err_found = false;
    uint64_t err_vaddr = 0;
    bool err_is_meta = false;
    bool err_is_data = false;
    for (size_t i = 0; i < 2; ++i) {
        std::array<uint8_t, 2> bank_sel = getICacheBankSel(mp_s2_vAddr_q[i][0], mp_s2_endPos_q[i]);
        for (size_t p = 0; p < 2; ++p) {
            bool need_line = (p == 0) || mp_s2_isCross_q[i];
            uint32_t hit_num = static_cast<uint32_t>(std::popcount(mp_s2_wayMask_q[i][p]));
            uint8_t exp_mcode = encodeMetaParity(mp_s2_pTag_q, mp_s2_wl_q[i].maybeRvcMap[p], false);
            bool meta_c = ecc_enable && need_line &&
                          (((exp_mcode != mp_s2_wl_q[i].metaCodes[p]) && hit_num == 1u) || (hit_num > 1u));

            bool data_c = false;
            if (ecc_enable && mp_s2_sramHits_q[i][p]) {
                for (size_t b = 0; b < DataBanks; ++b) {
                    bool sel = ((bank_sel[p] >> b) & 1u) != 0u;
                    bool bval = ((mp_s2_bankSramValid_q[i] >> b) & 1u) != 0u;
                    uint8_t exp_dcode = encodeDataParity(mp_s2_sramDatas_q[i][b], false);
                    uint8_t got_dcode = static_cast<uint8_t>((mp_s2_sramCodes_q[i] >> b) & 1u);
                    if (sel && bval && (exp_dcode != got_dcode)) {
                        data_c = true;
                    }
                }
            }
            cur_to_ifu.corrupt[i][p] = (meta_c || data_c) && mp_s1_fire_next_q;
            if (!err_found && (meta_c || data_c)) {
                err_found   = true;
                err_vaddr   = mp_s2_vAddr_q[i][p];
                err_is_meta = meta_c;
                err_is_data = data_c;
            }
        }
    }
    bool mp_err_pulse = err_found && mp_s1_fire_next_q;
    ic_err_valid_d = mp_err_pulse;
    ic_err_paddr_d = mp_err_pulse ? getPAddrFromPTag(err_vaddr, mp_s2_pTag_q) : ic_err_paddr_q;
    ic_err_tag_d   = mp_err_pulse ? err_is_meta : ic_err_tag_q;
    ic_err_data_d  = mp_err_pulse ? err_is_data : ic_err_data_q;

    cur_to_ifu.perf.hits         = mp_s1_sramHits[0];
    cur_to_ifu.perf.isDoubleLine = cur_to_ifu.reqBits[0].perfIsCrossLine;
    cur_to_ifu.perf.exception    = cur_to_ifu.reqBits[0].exception;
    cur_to_ifu.topdown.iCacheMissBubble = mp_s1_valid_q && !p1_mp_s1_fetchFinish;
    cur_to_ifu.topdown.itlbMissBubble   = (pf_s1_valid_q && !tlb_finish) && wl_empty;

    // -------------------------------------------------------------------------
    // 6. PrefetchPipe S1 FSM + S0 -> cur_itlb_req & cur_to_pf_ready
    // -------------------------------------------------------------------------
    bool meta_sram_r_ready = !meta_rst_state_q && !ctrl_injecting && !(mu_write_sram);
    // Note: fencei check is refined with fencei below — wait: let us include !fencei if fencei is passed in Phase 2,
    // actually let us pass fencei properly! Wait: we have fencei in evalPhase1 signature too!
    // Let us re-read signature: `bool /*fencei*/` -> let us name it `fencei`? Let us check below!
    (void)mu_write_sram;

    // Compute PrefetchPipe S0 incoming bundle (softPrefetch overrides ftq_to_pf)
    bool pf_in_valid = soft_pf_valid_q || ftq_to_pf_valid;
    FtqToPrefetchBundle pf_in_bits = ftq_to_pf_bits;
    if (soft_pf_valid_q) {
        pf_in_bits.req[0] = soft_pf_req_q;
    }

    uint8_t pf_s0_tc = pf_in_bits.twoPrefetchCase;
    bool s0_tc_same  = (pf_s0_tc & 0x1u) != 0u;
    bool s0_tc_ov1   = (pf_s0_tc & 0x2u) != 0u;
    bool s0_tc_ov2   = (pf_s0_tc & 0x4u) != 0u;
    bool s0_tc_inter = (pf_s0_tc & 0x8u) != 0u;

    std::array<uint64_t, 2> pf_s0_metaVAddr{pf_in_bits.req[0].startVAddr, pf_in_bits.req[0].nextLineVAddr};
    std::array<uint8_t, 2> pf_s0_metaSetIdx = pf_in_bits.req[0].vSetIdx;
    if (s0_tc_ov2) {
        pf_s0_metaVAddr  = {pf_in_bits.req[1].startVAddr, pf_in_bits.req[1].nextLineVAddr};
        pf_s0_metaSetIdx = pf_in_bits.req[1].vSetIdx;
    } else if (s0_tc_inter) {
        pf_s0_metaVAddr  = {pf_in_bits.req[0].startVAddr, pf_in_bits.req[1].startVAddr};
        pf_s0_metaSetIdx = {pf_in_bits.req[0].vSetIdx[0], pf_in_bits.req[1].vSetIdx[0]};
    }
    bool pf_s0_doubleLine = pf_in_bits.req[0].isCrossLine;
    if (s0_tc_same) pf_s0_doubleLine = pf_in_bits.req[0].isCrossLine || pf_in_bits.req[1].isCrossLine;
    else if (s0_tc_ov1 || s0_tc_ov2 || s0_tc_inter) pf_s0_doubleLine = true;

    // Drive ITLB S0 request from PrefetchPipe
    uint64_t itlb_vaddr = pf_s1_needItlb ? pf_s1_metaVAddr_q[0] : pf_s0_metaVAddr[0];
    cur_itlb_req = ItlbReqBundle{};
    cur_itlb_req.valid        = pf_s1_needItlb || pf_in_valid;
    cur_itlb_req.vaddr        = itlb_vaddr & maskBits(FrontendParams::VAddrBits);
    cur_itlb_req.fullva       = signExt64(itlb_vaddr, FrontendParams::GuardedVAddrBits);
    cur_itlb_req.checkfullva  = true;
    cur_itlb_req.no_translate = false;
    cur_itlb_req.cmd          = 2;
    cur_itlb_req.size         = 3;

    // Save PrefetchPipe Meta read & S1->S2 wires for Phase 2
    bool pf_s1_needMeta = ((pf_s1_state_q == PF_S1_ItlbResend) && tlb_finish) || (pf_s1_state_q == PF_S1_MetaResend);
    p1_pf_meta_valid  = pf_s1_needMeta || pf_in_valid;
    p1_pf_meta_double = pf_s1_needMeta ? pf_s1_doubleLine_q : pf_s0_doubleLine;
    p1_pf_meta_vset   = pf_s1_needMeta ? pf_s1_metaSetIdx_q : pf_s0_metaSetIdx;
    p1_csr_pf_enable  = csr_pf_enable;
    p1_itlb_miss      = from_itlb.miss;
    p1_pf_s1_pTag     = s1_pTag;
    p1_pf_s1_excpOut  = pf_s1_excpOut;
    p1_pf_s1_isMmio   = pf_s1_isMmio;
    p1_pf_s1_sramHits = pf_s1_sramHits;

    // Note: PrefetchPipe S1 nextState & S0 ready finalized in Phase 2 once meta_to_pf_ready (with fencei) & MissUnit ready are known!
    // Wait: FTQ does NOT depend on cur_to_pf_ready for its combinational outputs (only for pfPtr.d in FTQ!),
    // so finalizing cur_to_pf_ready in Phase 2 is 100% exact!
    (void)meta_sram_r_ready;
    (void)csr_pf_enable;
    (void)wl_to_mp_valid;
    (void)wl_can_deq_two;
    (void)pf_s2_ready;
    (void)pf_s2_fire;
}

void ICache::evalPhase2(FrontendPortIO& io,
                        bool ifu_req_ready,
                        bool redirect_flush,
                        const BpuFlushInfo& bpu_flush,
                        bool ftq_to_pf_valid,
                        const FtqToPrefetchBundle& ftq_to_pf_bits,
                        bool ftq_to_mp_valid,
                        const FtqToMainPipeBundle& ftq_to_mp_bits,
                        bool fencei,
                        bool wfi_req) {
    // -------------------------------------------------------------------------
    // 1. MissUnit MSHRs, TileLink A/D, Replacer victim, Meta/Data writeSramValid
    // -------------------------------------------------------------------------
    bool mu_write_sram = cur_miss_resp.valid && !mu_corrupt_q && !redirect_flush && !fencei;
    bool ctrl_injecting = (ecc_istatus_q == 1u);

    // MSHR lookup hits
    bool fetch_hit = false;
    bool prefetch_hit = false;
    for (size_t i = 0; i < NumAllMshr; ++i) {
        const auto& m = mshrs_q[i];
        if (m.valid && !m.fencei && !m.flush) {
            if (m.vSetIdx == p1_mp_miss_vset && m.blkPAddr == p1_mp_miss_blk) fetch_hit = true;
            if (m.vSetIdx == p1_pf_miss_vset && m.blkPAddr == p1_pf_miss_blk) prefetch_hit = true;
        }
    }
    bool pf_hit_fetch = p1_mp_miss_valid && (p1_pf_miss_blk == p1_mp_miss_blk) && (p1_pf_miss_vset == p1_mp_miss_vset);
    if (pf_hit_fetch) prefetch_hit = true;

    // DeMultiplexer ready & chosen
    bool fetch_demux_ready = false;
    uint8_t fetch_chosen = 0;
    for (uint8_t i = 0; i < NumFetchMshr; ++i) {
        bool r = !mshrs_q[i].valid && !fencei; // Fetch MSHR io.flush = false!
        if (r && !fetch_demux_ready) {
            fetch_demux_ready = true;
            fetch_chosen = i;
        }
    }
    bool pf_demux_ready = false;
    uint8_t pf_chosen = 0;
    for (uint8_t i = 0; i < NumPrefetchMshr; ++i) {
        const auto& m = mshrs_q[NumFetchMshr + i];
        bool r = !m.valid && !redirect_flush && !fencei;
        if (r && !pf_demux_ready) {
            pf_demux_ready = true;
            pf_chosen = i;
        }
    }

    bool mp_miss_ready = fetch_demux_ready || fetch_hit;
    bool pf_miss_ready = pf_demux_ready || prefetch_hit;

    bool fetch_enq_fire = p1_mp_miss_valid && !fetch_hit && fetch_demux_ready;
    bool pf_enq_fire    = p1_pf_miss_valid && !prefetch_hit && pf_demux_ready;

    // Acquire arbitration: Fetch MSHRs 0..3 have priority, then priorityFIFO head Prefetch MSHR
    bool prio_empty = PrioFifoPtr::isEmpty(prio_enq_q, prio_deq_q);
    uint8_t prio_sel = prio_fifo_q[prio_deq_q.value];

    bool acq_valid = false;
    uint8_t acq_mshr_id = 0;
    bool acq_from_pf = false;
    for (uint8_t i = 0; i < NumFetchMshr; ++i) {
        const auto& m = mshrs_q[i];
        bool v = m.valid && !m.issue && !fencei && !wfi_req;
        if (v) {
            acq_valid   = true;
            acq_mshr_id = i;
            break;
        }
    }
    if (!acq_valid && !prio_empty) {
        uint8_t mid = static_cast<uint8_t>(NumFetchMshr + (prio_sel % NumPrefetchMshr));
        const auto& m = mshrs_q[mid];
        bool v = m.valid && !m.issue && !redirect_flush && !fencei && !wfi_req;
        if (v) {
            acq_valid   = true;
            acq_mshr_id = mid;
            acq_from_pf = true;
        }
    }

    io.icache_a_valid      = acq_valid;
    io.icache_a_source     = acq_mshr_id;
    io.icache_a_address    = acq_valid ? ((mshrs_q[acq_mshr_id].blkPAddr & maskBits(42)) << 6) : 0ULL;
    io.icache_a_user_alias = acq_valid ? static_cast<uint8_t>((mshrs_q[acq_mshr_id].vSetIdx >> 6) & 0x3u) : 0u;

    bool acq_fire = acq_valid && io.icache_a_ready;

    // Replacer victim lookup on acq_fire
    uint8_t victim_vset = acq_valid ? mshrs_q[acq_mshr_id].vSetIdx : 0u;
    uint8_t victim_bank = victim_vset & 1u;
    uint8_t victim_set  = static_cast<uint8_t>((victim_vset >> 1) & 0x7fu);
    uint8_t victim_way  = static_cast<uint8_t>(PseudoLRU::getReplaceWay(repl_state_q[victim_bank][victim_set], Ways));

    // Update MSHRs & priorityFIFO next-state
    mshrs_d = mshrs_q;
    for (size_t i = 0; i < NumAllMshr; ++i) {
        bool is_fetch = (i < NumFetchMshr);
        bool m_flush  = is_fetch ? false : redirect_flush;
        if (fencei || m_flush) {
            mshrs_d[i].fencei = true;
            mshrs_d[i].flush  = true;
            if (!mshrs_q[i].issue) {
                mshrs_d[i].valid = false;
            }
        }
    }
    if (fetch_enq_fire) {
        auto& m = mshrs_d[fetch_chosen];
        m.valid    = true;
        m.flush    = false;
        m.issue    = false;
        m.fencei   = false;
        m.blkPAddr = p1_mp_miss_blk;
        m.vSetIdx  = p1_mp_miss_vset;
    }
    if (pf_enq_fire) {
        auto& m = mshrs_d[NumFetchMshr + pf_chosen];
        m.valid    = true;
        m.flush    = false;
        m.issue    = false;
        m.fencei   = false;
        m.blkPAddr = p1_pf_miss_blk;
        m.vSetIdx  = p1_pf_miss_vset;
    }
    if (acq_fire) {
        mshrs_d[acq_mshr_id].issue = true;
        mshrs_d[acq_mshr_id].way   = victim_way;
    }
    for (size_t i = 0; i < NumAllMshr; ++i) {
        if (mu_lastFireNext_q && (mu_idNext_q == i)) {
            mshrs_d[i].valid = false;
        }
    }

    prio_fifo_d = prio_fifo_q;
    prio_enq_d  = prio_enq_q;
    prio_deq_d  = prio_deq_q;
    if (pf_enq_fire) {
        prio_fifo_d[prio_enq_q.value] = pf_chosen;
        prio_enq_d = prio_enq_q + 1;
    }
    if (acq_fire && acq_from_pf) {
        prio_deq_d = prio_deq_q + 1;
    }
    if (redirect_flush || fencei) {
        prio_enq_d = PrioFifoPtr{false, 0};
        prio_deq_d = PrioFifoPtr{false, 0};
    }

    // TileLink D-channel grant handling (2 beats x 256b = 64B)
    bool d_has_data = (io.icache_d_opcode & 1u) != 0u;
    bool d_fire_data = io.icache_d_valid && d_has_data;
    bool wait_last = (mu_beatCnt_q == 1u);
    bool last_fire = d_fire_data && wait_last;

    mu_beatCnt_d  = mu_beatCnt_q;
    mu_respData_d = mu_respData_q;
    if (d_fire_data) {
        size_t base_bank = (mu_beatCnt_q & 1u) ? 4u : 0u;
        for (size_t k = 0; k < 4; ++k) {
            mu_respData_d[base_bank + k] = io.icache_d_data[k];
        }
        mu_beatCnt_d = wait_last ? 0u : 1u;
    }

    mu_lastFireNext_d = last_fire;
    mu_idNext_d       = io.icache_d_source;

    mu_corrupt_d = mu_corrupt_q;
    mu_denied_d  = mu_denied_q;
    if (d_fire_data) {
        mu_corrupt_d = mu_corrupt_q || io.icache_d_corrupt;
        mu_denied_d  = mu_denied_q  || io.icache_d_denied;
    } else if (mu_lastFireNext_q) {
        mu_corrupt_d = false;
        mu_denied_d  = false;
    }

    mu_info_blkPAddr_d = mu_info_blkPAddr_q;
    mu_info_vSetIdx_d  = mu_info_vSetIdx_q;
    mu_info_way_d      = mu_info_way_q;
    if (last_fire) {
        uint8_t src = io.icache_d_source % NumAllMshr;
        mu_info_blkPAddr_d = mshrs_q[src].blkPAddr;
        mu_info_vSetIdx_d  = mshrs_q[src].vSetIdx;
        mu_info_way_d      = mshrs_q[src].way;
    }

    cur_wfi_safe = true;
    for (const auto& m : mshrs_q) {
        if (m.valid && m.issue) cur_wfi_safe = false;
    }

    // -------------------------------------------------------------------------
    // 2. Finalize PrefetchPipe S0/S1/S2 next-state (now that fencei & pf_miss_ready are known)
    // -------------------------------------------------------------------------
    // Meta/Data SRAM write requests (CtrlUnit injecting vs MissUnit)
    bool ctrl_meta_r_valid = (ctrl_istate_q == 1u);
    bool ctrl_meta_w_valid = (ctrl_istate_q == 3u);
    bool ctrl_data_w_valid = (ctrl_istate_q == 4u);

    bool meta_w_valid = ctrl_injecting ? ctrl_meta_w_valid : mu_write_sram;
    bool data_w_valid = ctrl_injecting ? ctrl_data_w_valid : mu_write_sram;

    bool meta_r_ready_raw = !meta_rst_state_q && !meta_w_valid && !fencei;
    bool data_r_ready_raw = !data_rst_state_q && !data_w_valid;

    bool pf_to_meta_ready = ctrl_injecting ? false : meta_r_ready_raw;

    // Recompute S1 tlbFinish & WayLookup enq fire (consistent with Phase 1)
    bool pf_bpu_s1_flush = !pf_s1_isSoft_q && bpu_flush.shouldFlushByStage3(pf_s1_ftqIdx_q, pf_s1_valid_q);
    bool pf_s1_flush     = redirect_flush || pf_bpu_s1_flush;
    bool tlb_valid_pulse = (pf_s0_fire_next_q || pf_s1_waitItlb_q) && !p1_itlb_miss;
    bool tlb_finish      = pf_s1_flush ? false : (tlb_valid_pulse || pf_tlb_latch_q);

    size_t wl_num_valid = WayLookupPtr::distanceBetween(wl_writePtr_q, wl_readPtr_q);
    bool wl_write_ready = ((WayLookupSize - wl_num_valid) >= 2) && !wl_excpValid_q;
    bool wl_enq0_fire = ((pf_s1_state_q == PF_S1_EnqWay) || (pf_s1_state_q == PF_S1_Idle && tlb_finish)) &&
                        !cur_miss_resp.valid && !pf_s1_flush && !pf_s1_isSoft_q && wl_write_ready;

    // PrefetchPipe S2 finish/ready/fire & hasSend
    std::array<bool, 2> pf_s2_mshr_now{};
    for (size_t p = 0; p < 2; ++p) {
        pf_s2_mshr_now[p] = pf_s2_mshrHits_q[p] ||
                            checkMshrHit(cur_miss_resp, pf_s2_metaSetIdx_q[p], pf_s2_pTag_q, pf_s2_valid_q, false);
    }
    std::array<bool, 2> pf_s2_miss{
        !(pf_s2_mshr_now[0] || pf_s2_sramHits_q[0]) && pf_s2_excp_q.isNone() && !pf_s2_isMmio_q,
        !(pf_s2_mshr_now[1] || pf_s2_sramHits_q[1]) && pf_s2_doubleLine_q && pf_s2_excp_q.isNone() && !pf_s2_isMmio_q
    };
    bool pf_s2_finish = (pf_s2_hasSend_q[0] || !pf_s2_miss[0]) && (pf_s2_hasSend_q[1] || !pf_s2_miss[1]);
    bool pf_s2_ready  = pf_s2_finish || !pf_s2_valid_q;
    bool pf_s2_fire   = pf_s2_valid_q && pf_s2_finish && !redirect_flush;

    uint8_t pf_s1_next = pf_s1_state_q;
    switch (pf_s1_state_q) {
        case PF_S1_Idle:
            if (pf_s1_valid_q) {
                if (!tlb_finish) pf_s1_next = PF_S1_ItlbResend;
                else if (!wl_enq0_fire) pf_s1_next = PF_S1_EnqWay;
                else if (!pf_s2_ready) pf_s1_next = PF_S1_EnterS2;
            }
            break;
        case PF_S1_ItlbResend:
            if (tlb_finish) {
                pf_s1_next = !pf_to_meta_ready ? PF_S1_MetaResend : PF_S1_EnqWay;
            }
            break;
        case PF_S1_MetaResend:
            if (pf_to_meta_ready) pf_s1_next = PF_S1_EnqWay;
            break;
        case PF_S1_EnqWay:
            if (wl_enq0_fire || pf_s1_isSoft_q) {
                pf_s1_next = !pf_s2_ready ? PF_S1_EnterS2 : PF_S1_Idle;
            }
            break;
        case PF_S1_EnterS2:
            if (pf_s2_ready) pf_s1_next = PF_S1_Idle;
            break;
        default:
            pf_s1_next = PF_S1_Idle;
            break;
    }
    if (pf_s1_flush) pf_s1_next = PF_S1_Idle;
    pf_s1_state_d = pf_s1_next;

    bool pf_s1_ready = (pf_s1_next == PF_S1_Idle);
    bool pf_s1_fire  = (pf_s1_next == PF_S1_Idle) && pf_s1_valid_q && !pf_s1_flush;

    // PrefetchPipe S0
    bool pf_in_valid = soft_pf_valid_q || ftq_to_pf_valid;
    FtqToPrefetchBundle pf_in_bits = ftq_to_pf_bits;
    if (soft_pf_valid_q) pf_in_bits.req[0] = soft_pf_req_q;

    bool pf_bpu_s0_flush = !pf_in_bits.req[0].isSoftPrefetch &&
                           bpu_flush.shouldFlushByStage3(pf_in_bits.req[0].ftqIdx, pf_in_valid);
    bool pf_s0_flush = redirect_flush || pf_bpu_s0_flush || pf_s1_flush;
    bool pf_in_ready = pf_s1_ready && pf_to_meta_ready && !pf_s0_flush;
    cur_to_pf_ready  = pf_in_ready && !soft_pf_valid_q;
    bool pf_s0_fire  = pf_in_valid && pf_in_ready;

    // SoftPrefetch latch update
    soft_pf_valid_d = soft_pf_valid_q;
    soft_pf_req_d   = soft_pf_req_q;
    bool any_soft_in = io.softPrefetch_valid[0] || io.softPrefetch_valid[1] || io.softPrefetch_valid[2];
    if (any_soft_in) {
        uint64_t sva = io.softPrefetch_valid[0] ? io.softPrefetch_vaddr[0]
                     : (io.softPrefetch_valid[1] ? io.softPrefetch_vaddr[1] : io.softPrefetch_vaddr[2]);
        sva = maskGuardedPc(static_cast<uint64_t>(signExt64(sva, FrontendParams::VAddrBits)));
        soft_pf_valid_d = true;
        soft_pf_req_d.startVAddr       = sva;
        soft_pf_req_d.nextLineVAddr    = 0ULL;
        soft_pf_req_d.vSetIdx          = {getIdx(soft_pf_req_q.startVAddr), 0u};
        soft_pf_req_d.isCrossLine      = false;
        soft_pf_req_d.ftqIdx           = FtqPtr{false, 0};
        soft_pf_req_d.backendException = ExceptionType{};
        soft_pf_req_d.isSoftPrefetch   = true;
    } else if (pf_s0_fire) {
        soft_pf_valid_d = false;
    }

    // Update PrefetchPipe S1 registers
    pf_s1_valid_d = pf_s1_valid_q;
    if (pf_s1_fire) pf_s1_valid_d = false;
    if (pf_s0_fire) pf_s1_valid_d = true;
    if (pf_s1_flush) pf_s1_valid_d = false;

    uint8_t pf_s0_tc = pf_in_bits.twoPrefetchCase;
    bool s0_tc_same  = (pf_s0_tc & 0x1u) != 0u;
    bool s0_tc_ov1   = (pf_s0_tc & 0x2u) != 0u;
    bool s0_tc_ov2   = (pf_s0_tc & 0x4u) != 0u;
    bool s0_tc_inter = (pf_s0_tc & 0x8u) != 0u;
    std::array<uint64_t, 2> pf_s0_metaVAddr{pf_in_bits.req[0].startVAddr, pf_in_bits.req[0].nextLineVAddr};
    std::array<uint8_t, 2> pf_s0_metaSetIdx = pf_in_bits.req[0].vSetIdx;
    if (s0_tc_ov2) {
        pf_s0_metaVAddr  = {pf_in_bits.req[1].startVAddr, pf_in_bits.req[1].nextLineVAddr};
        pf_s0_metaSetIdx = pf_in_bits.req[1].vSetIdx;
    } else if (s0_tc_inter) {
        pf_s0_metaVAddr  = {pf_in_bits.req[0].startVAddr, pf_in_bits.req[1].startVAddr};
        pf_s0_metaSetIdx = {pf_in_bits.req[0].vSetIdx[0], pf_in_bits.req[1].vSetIdx[0]};
    }
    bool pf_s0_doubleLine = pf_in_bits.req[0].isCrossLine;
    if (s0_tc_same) pf_s0_doubleLine = pf_in_bits.req[0].isCrossLine || pf_in_bits.req[1].isCrossLine;
    else if (s0_tc_ov1 || s0_tc_ov2 || s0_tc_inter) pf_s0_doubleLine = true;

    pf_s1_req_d        = pf_s0_fire ? pf_in_bits.req : pf_s1_req_q;
    pf_s1_isSoft_d     = pf_s0_fire ? pf_in_bits.req[0].isSoftPrefetch : pf_s1_isSoft_q;
    pf_s1_ftqIdx_d     = pf_s0_fire ? pf_in_bits.req[0].ftqIdx : pf_s1_ftqIdx_q;
    pf_s1_backExcp_d   = pf_s0_fire ? pf_in_bits.req[0].backendException : pf_s1_backExcp_q;
    pf_s1_twoCase_d    = pf_s0_fire ? pf_s0_tc : pf_s1_twoCase_q;
    pf_s1_metaVAddr_d  = pf_s0_fire ? pf_s0_metaVAddr : pf_s1_metaVAddr_q;
    pf_s1_metaSetIdx_d = pf_s0_fire ? pf_s0_metaSetIdx : pf_s1_metaSetIdx_q;
    pf_s1_doubleLine_d = pf_s0_fire ? pf_s0_doubleLine : pf_s1_doubleLine_q;

    pf_s0_fire_next_d = pf_s0_fire;
    bool pf_s1_needMeta = ((pf_s1_state_q == PF_S1_ItlbResend) && tlb_finish) || (pf_s1_state_q == PF_S1_MetaResend);
    pf_s1_meta_resend_next_d = pf_s1_needMeta && pf_to_meta_ready;

    pf_s1_waitItlb_d = pf_s1_waitItlb_q;
    if (pf_s1_flush) pf_s1_waitItlb_d = false;
    else if (pf_s0_fire_next_q && p1_itlb_miss) pf_s1_waitItlb_d = true;
    else if (pf_s1_waitItlb_q && !p1_itlb_miss) pf_s1_waitItlb_d = false;

    // ValidHoldBypass(tlbValidPulse, s1_fire, s1_flush)
    pf_tlb_latch_d = tlb_finish;
    if (pf_s1_fire || pf_s1_flush) pf_tlb_latch_d = false;

    // Note: csrPfEnable was passed in Phase 1? Let us check: we need s1_realFire = pf_s1_fire && csr_pf_enable!
    // Wait: let us check io.csrCtrl_l1I_pf_enable? No, Frontend passes delayed csr_pf_enable!
    // Let us check: we did not pass csr_pf_enable to evalPhase2, let us save it in a member or check!
    // Wait: let us check below — we can store p1_csr_pf_enable in Phase 1! Let us just use a static/member or add 1 line!
    // Actually let us check: pf_s1_realFire is ONLY true when csr_pf_enable is true! Let us store p1_csr_pf_enable in Phase 1?
    // Wait: we already wrote icache.hh without p1_csr_pf_enable; we can add bool p1_csr_pf_enable = false; to icache.hh or pass it!
    // Let us check if anything else needs storing from Phase 1: data_resp_words & data_resp_codes for MainPipe S2!
    // YES!! MainPipe S2 latches s1_sramDatas and s1_sramCodes on s1_fire!

    // -------------------------------------------------------------------------
    // 3. Finalize MainPipe S1 & S0, WayLookup readPtr, Replacer touch
    // -------------------------------------------------------------------------
    bool mp_s1_ready = (p1_mp_s1_fetchFinish && ifu_req_ready) || !mp_s1_valid_q;
    bool mp_s1_fire  = mp_s1_valid_q && p1_mp_s1_fetchFinish && ifu_req_ready && !p1_mp_s1_flush;

    // WayLookup read outputs for MainPipe S0
    bool wl_empty = WayLookupPtr::isEmpty(wl_writePtr_q, wl_readPtr_q);
    // Re-check updateStall on readPtr_q
    auto checkEntryUpd = [&](const WayLookupEntry& e) -> bool {
        for (size_t p = 0; p < 2; ++p) {
            MetaInfo old_mi{e.waymask[p], e.maybeRvcMap[p], e.metaCodes[p]};
            MetaInfo dummy{};
            bool u = false;
            updateMetaFromMiss(cur_miss_resp, e.vSetIdx[p], e.pTag, old_mi, u, dummy);
            if (u) return true;
        }
        return false;
    };
    bool wl_upd0 = checkEntryUpd(wl_entries_q[wl_readPtr_q.value]);
    bool wl_upd1 = checkEntryUpd(wl_entries_q[(wl_readPtr_q + 1).value]);
    bool wl_to_mp_valid = !wl_empty && !wl_upd0 && !redirect_flush;
    bool wl_can_deq_two = (wl_num_valid > 1) && !wl_upd0 && !wl_upd1;

    std::array<WayLookupEntry, 2> s0_wl{
        wl_entries_q[wl_readPtr_q.value],
        wl_entries_q[(wl_readPtr_q + 1).value]
    };
    std::array<WayLookupExcpEntry, 2> s0_wl_excp{};
    for (size_t i = 0; i < 2; ++i) {
        if (wl_excpValid_q && wl_excpPtr_q == (wl_readPtr_q + static_cast<uint32_t>(i))) {
            s0_wl_excp[i] = wl_excpBits_q;
        }
    }

    // MainPipe S0 data SRAM conflict check
    bool s0_both_req_valid = ftq_to_mp_bits.req[0].valid && ftq_to_mp_bits.req[1].valid;
    bool s0_conflict = false;
    if (s0_both_req_valid) {
        for (size_t l0 = 0; l0 < 2; ++l0) {
            for (size_t l1 = 0; l1 < 2; ++l1) {
                bool bank_ov  = (ftq_to_mp_bits.req[0].bankSel[l0] & ftq_to_mp_bits.req[1].bankSel[l1]) != 0u;
                bool same_way = (s0_wl[0].waymask[l0] == s0_wl[1].waymask[l1]);
                bool diff_set = (s0_wl[0].vSetIdx[l0] != s0_wl[1].vSetIdx[l1]);
                if (bank_ov && same_way && diff_set) s0_conflict = true;
            }
        }
    }
    bool s0_has_mmio = s0_wl[0].isMmio || s0_wl[1].isMmio;
    bool s0_has_excp = s0_wl_excp[0].itlbException.hasException() || s0_wl_excp[1].itlbException.hasException();
    cur_real_two_fetch = ftq_to_mp_bits.req[1].valid && wl_can_deq_two && !s0_conflict && !s0_has_mmio && !s0_has_excp;

    bool mp_s0_valid = ftq_to_mp_valid && wl_to_mp_valid;
    bool mp_s0_flush = redirect_flush || bpu_flush.shouldFlushByStage3(ftq_to_mp_bits.req[0].ftqIdx, mp_s0_valid);
    bool mp_s0_can_accept = data_r_ready_raw && mp_s1_ready;

    cur_to_mp_ready       = mp_s0_can_accept && wl_to_mp_valid && !mp_s0_flush;
    cur_to_ifu.fetchReady = cur_to_mp_ready;
    bool wl_to_mp_ready   = mp_s0_can_accept && ftq_to_mp_valid && !mp_s0_flush;
    bool mp_s0_fire       = ftq_to_mp_valid && cur_to_mp_ready;
    bool wl_to_mp_fire    = wl_to_mp_valid && wl_to_mp_ready;

    wl_readPtr_d = wl_readPtr_q;
    if (redirect_flush) {
        wl_readPtr_d = WayLookupPtr{false, 0};
    } else if (wl_to_mp_fire) {
        wl_readPtr_d = wl_readPtr_q + (cur_real_two_fetch ? 2u : 1u);
    }

    // MainPipe S0 -> DataArray read
    bool to_data_valid = mp_s0_valid && mp_s1_ready && !mp_s0_flush;
    bool to_data_fire  = to_data_valid && data_r_ready_raw;
    std::array<FtqFetchRequest, 2> mp_s0_req = ftq_to_mp_bits.req;
    mp_s0_req[1].valid = cur_real_two_fetch;

    data_rdata_d      = data_rdata_q;
    data_r1_waymask_d = data_r1_waymask_q;
    if (to_data_valid) {
        std::array<std::array<uint8_t, DataBanks>, 2> r0_req_wm{};
        for (size_t b = 0; b < DataBanks; ++b) {
            std::array<bool, 2> req_bank_v{false, false};
            std::array<uint8_t, 2> req_set{0, 0};
            std::array<uint8_t, 2> req_wm{0, 0};
            for (size_t r = 0; r < 2; ++r) {
                bool sel0 = ((mp_s0_req[r].bankSel[0] >> b) & 1u) != 0u;
                bool sel1 = ((mp_s0_req[r].bankSel[1] >> b) & 1u) != 0u;
                req_bank_v[r] = (sel0 || sel1) && mp_s0_req[r].valid;
                req_set[r]    = (sel0 ? mp_s0_req[r].vSetIdx[0] : 0u) | (sel1 ? mp_s0_req[r].vSetIdx[1] : 0u);
                uint8_t wm_raw = (sel0 ? s0_wl[r].waymask[0] : 0u) | (sel1 ? s0_wl[r].waymask[1] : 0u);
                req_wm[r]     = req_bank_v[r] ? wm_raw : 0u;
                r0_req_wm[r][b] = req_wm[r];
            }
            if (data_r_ready_raw && (req_bank_v[0] || req_bank_v[1])) {
                for (size_t w = 0; w < Ways; ++w) {
                    bool r0_sel = ((req_wm[0] >> w) & 1u) != 0u;
                    bool r1_sel = ((req_wm[1] >> w) & 1u) != 0u;
                    if (r0_sel || r1_sel) {
                        uint8_t s_idx = r0_sel ? req_set[0] : req_set[1];
                        data_rdata_d[b][w] = data_sram[b][s_idx][w];
                    }
                }
            }
        }
        if (to_data_fire) {
            data_r1_waymask_d = r0_req_wm;
        }
    }

    // Update MainPipe S1 & S2 registers
    mp_s1_valid_d = mp_s1_valid_q;
    if (mp_s1_fire) mp_s1_valid_d = false;
    if (mp_s0_fire) mp_s1_valid_d = true;
    if (p1_mp_s1_flush) mp_s1_valid_d = false;

    mp_s1_req_d  = mp_s0_fire ? mp_s0_req   : mp_s1_req_q;
    mp_s1_wl_d   = mp_s0_fire ? s0_wl       : mp_s1_wl_q;
    mp_s1_excp_d = mp_s0_fire ? s0_wl_excp  : mp_s1_excp_q;
    mp_s0_fire_next_d = mp_s0_fire;

    // mp_tl_corrupt / mp_tl_denied & mp_s1_hasSend
    for (size_t i = 0; i < 2; ++i) {
        for (size_t p = 0; p < 2; ++p) {
            bool m_hit = mp_s1_mshrValidReg_d[i][p];
            if (m_hit || mp_s0_fire) {
                mp_tl_corrupt_d[i][p] = m_hit && cur_miss_resp.corrupt;
                mp_tl_denied_d[i][p]  = m_hit && cur_miss_resp.denied;
            } else {
                mp_tl_corrupt_d[i][p] = mp_tl_corrupt_q[i][p];
                mp_tl_denied_d[i][p]  = mp_tl_denied_q[i][p];
            }
        }
    }
    for (uint8_t k = 0; k < 4; ++k) {
        bool sent_now = p1_mp_miss_valid && mp_miss_ready && (p1_mp_miss_chosen == k);
        bool next_hs  = mp_s1_hasSend_q[k];
        if (mp_s1_fire) next_hs = false;
        if (sent_now) next_hs = true;
        if (p1_mp_s1_flush) next_hs = false;
        mp_s1_hasSend_d[k] = next_hs;
    }

    mp_s2_valid_d = mp_s2_valid_q;
    if (mp_s1_fire) mp_s2_valid_d = true;
    if (redirect_flush) mp_s2_valid_d = false;
    mp_s1_fire_next_d = mp_s1_fire;

    if (mp_s1_fire) {
        mp_s2_wl_d   = mp_s1_wl_q;
        mp_s2_pTag_d = mp_s1_wl_q[0].pTag;
        for (size_t i = 0; i < 2; ++i) {
            mp_s2_wayMask_d[i] = mp_s1_wl_q[i].waymask;
            mp_s2_vAddr_d[i]   = mp_s1_req_q[i].vAddr;
            mp_s2_offset_d[i]  = static_cast<uint8_t>(mp_s1_req_q[i].vAddr[0] & 0x3fu);
            bool cross = isCrossLineFast(mp_s1_req_q[i].vAddr[0], mp_s1_req_q[i].endPosition);
            mp_s2_isCross_d[i] = cross;
            mp_s2_endPos_d[i]  = mp_s1_req_q[i].endPosition;
            mp_s2_sramHits_d[i] = {mp_s1_wl_q[i].waymask[0] != 0u, mp_s1_wl_q[i].waymask[1] != 0u};
            bool s0_v = mp_s0_fire_next_q && mp_s1_req_q[i].valid;
            bool s1_v = mp_s0_fire_next_q && mp_s1_req_q[i].valid && cross;
            mp_s2_bankSramValid_d[i] = getBankValidMask(s0_v, s1_v, mp_s2_offset_d[i]);

            uint8_t codes = 0;
            for (size_t b = 0; b < DataBanks; ++b) {
                uint8_t wm = data_r1_waymask_q[i][b];
                uint64_t wd = 0;
                uint8_t wc = 0;
                for (size_t w = 0; w < Ways; ++w) {
                    if ((wm >> w) & 1u) {
                        wd |= data_rdata_q[b][w].data;
                        wc |= data_rdata_q[b][w].code;
                    }
                }
                mp_s2_sramDatas_d[i][b] = wd;
                if (wc & 1u) codes |= static_cast<uint8_t>(1u << b);
            }
            mp_s2_sramCodes_d[i] = codes;
        }
    } else {
        mp_s2_wl_d            = mp_s2_wl_q;
        mp_s2_pTag_d          = mp_s2_pTag_q;
        mp_s2_wayMask_d       = mp_s2_wayMask_q;
        mp_s2_vAddr_d         = mp_s2_vAddr_q;
        mp_s2_sramDatas_d     = mp_s2_sramDatas_q;
        mp_s2_sramCodes_d     = mp_s2_sramCodes_q;
        mp_s2_offset_d        = mp_s2_offset_q;
        mp_s2_bankSramValid_d = mp_s2_bankSramValid_q;
        mp_s2_sramHits_d      = mp_s2_sramHits_q;
        mp_s2_isCross_d       = mp_s2_isCross_q;
        mp_s2_endPos_d        = mp_s2_endPos_q;
    }

    // -------------------------------------------------------------------------
    // 4. Replacer touch & victim next-state (exact ICacheReplacer.scala logic)
    // -------------------------------------------------------------------------
    repl_state_d = repl_state_q;
    bool tr0_valid = mp_s0_fire_next_q && (mp_s1_wl_q[0].waymask[0] != 0u);
    bool tr1_valid = mp_s0_fire_next_q && (mp_s1_wl_q[0].waymask[1] != 0u) &&
                     isCrossLineFast(mp_s1_req_q[0].vAddr[0], mp_s1_req_q[0].endPosition);
    uint8_t tr0_vset = mp_s1_req_q[0].vSetIdx[0];
    uint8_t tr1_vset = mp_s1_req_q[0].vSetIdx[1];
    uint8_t tr0_way  = ohToUInt4(mp_s1_wl_q[0].waymask[0]);
    uint8_t tr1_way  = ohToUInt4(mp_s1_wl_q[0].waymask[1]);

    for (size_t p = 0; p < InterleavedBanks; ++p) {
        bool cond = ((p == 0 ? tr0_vset : tr1_vset) & 1u) != 0u;
        uint8_t t0_set = static_cast<uint8_t>(((cond ? tr1_vset : tr0_vset) >> 1) & 0x7fu);
        uint8_t t0_way = cond ? tr1_way : tr0_way;
        bool t0_v      = cond ? tr1_valid : tr0_valid;
        if (t0_v) {
            repl_state_d[p][t0_set] = static_cast<uint8_t>(
                PseudoLRU::getNextState(repl_state_d[p][t0_set], t0_way, Ways));
        }

        uint8_t t1_set = static_cast<uint8_t>((repl_victim_vset_q >> 1) & 0x7fu);
        bool t1_v      = repl_victim_valid_q && ((repl_victim_vset_q & 1u) == p);
        if (t1_v) {
            repl_state_d[p][t1_set] = static_cast<uint8_t>(
                PseudoLRU::getNextState(repl_state_d[p][t1_set], repl_victim_way_q, Ways));
        }
    }
    repl_victim_valid_d = acq_fire;
    repl_victim_vset_d  = acq_fire ? victim_vset : repl_victim_vset_q;
    repl_victim_way_d   = acq_fire ? victim_way  : repl_victim_way_q;

    // -------------------------------------------------------------------------
    // 5. PrefetchPipe S2 registers (using p1_csr_pf_enable? Wait: check below!)
    // -------------------------------------------------------------------------
    // Note: we pass csr_pf_enable into Phase 1; let us check how pf_s1_realFire is triggered!
    // Wait: let us check pf_s2_hasSend_d first:
    bool pf_s1_realFire = pf_s1_fire && p1_csr_pf_enable;
    for (uint8_t p = 0; p < 2; ++p) {
        bool sent_now = p1_pf_miss_valid && pf_miss_ready && (p1_pf_miss_chosen == p);
        if (pf_s1_realFire) pf_s2_hasSend_d[p] = false;
        else if (sent_now) pf_s2_hasSend_d[p] = true;
        else pf_s2_hasSend_d[p] = pf_s2_hasSend_q[p];

        pf_s2_mshrHits_d[p] = (pf_s2_fire || redirect_flush) ? false : pf_s2_mshr_now[p];
    }
    pf_s2_valid_d = pf_s2_valid_q;
    if (pf_s2_fire) pf_s2_valid_d = false;
    if (pf_s1_realFire) pf_s2_valid_d = true;
    if (redirect_flush) pf_s2_valid_d = false;

    pf_s2_isSoft_d     = pf_s1_realFire ? pf_s1_isSoft_q     : pf_s2_isSoft_q;
    pf_s2_doubleLine_d = pf_s1_realFire ? pf_s1_doubleLine_q : pf_s2_doubleLine_q;
    pf_s2_pTag_d       = pf_s1_realFire ? p1_pf_s1_pTag      : pf_s2_pTag_q;
    pf_s2_excp_d       = pf_s1_realFire ? p1_pf_s1_excpOut   : pf_s2_excp_q;
    pf_s2_isMmio_d     = pf_s1_realFire ? p1_pf_s1_isMmio    : pf_s2_isMmio_q;
    pf_s2_sramHits_d   = pf_s1_realFire ? p1_pf_s1_sramHits  : pf_s2_sramHits_q;
    pf_s2_metaVAddr_d  = pf_s1_realFire ? pf_s1_metaVAddr_q  : pf_s2_metaVAddr_q;
    pf_s2_metaSetIdx_d = pf_s1_realFire ? pf_s1_metaSetIdx_q : pf_s2_metaSetIdx_q;
    // Note: if csr_pf_enable is true and pf_s1_fire is true, pf_s1_realFire latches S1 into S2!
    // We handle pf_s1_realFire cleanly via io.csrCtrl_l1I_pf_enable? No, Frontend delays csrPfEnable by 3 cycles!
    // Let us make sure Phase 2 receives csr_pf_enable or Phase 1 saves it — we will add `bool p1_csr_pf_enable` right after!

    // -------------------------------------------------------------------------
    // 6. MetaArray & DataArray reads, writes, reset scan, and CtrlUnit FSM
    // -------------------------------------------------------------------------
    meta_rst_state_d = meta_rst_state_q;
    meta_rst_set_d   = meta_rst_set_q;
    if (meta_rst_state_q) {
        if (meta_rst_set_q == 127u) meta_rst_state_d = false;
        meta_rst_set_d = static_cast<uint8_t>((meta_rst_set_q + 1u) & 0x7fu);
    }

    data_rst_state_d = data_rst_state_q;
    data_rst_set_d   = data_rst_set_q;
    if (data_rst_state_q) {
        if (data_rst_set_q == 255u) data_rst_state_d = false;
        data_rst_set_d = static_cast<uint8_t>((data_rst_set_q + 1u) & 0xffu);
    }

    // MetaArray read (CtrlUnit vs PrefetchPipe)
    bool mr_valid  = ctrl_injecting ? ctrl_meta_r_valid : p1_pf_meta_valid;
    bool mr_double = ctrl_injecting ? false             : p1_pf_meta_double;
    uint8_t ctrl_vset = static_cast<uint8_t>((ecc_iaddr_q >> 6) & 0xffu);
    std::array<uint8_t, 2> mr_vset = ctrl_injecting
        ? std::array<uint8_t, 2>{ctrl_vset, ctrl_vset}
        : p1_pf_meta_vset;
    bool mr_fire = mr_valid && meta_r_ready_raw;

    meta_rdata_d  = meta_rdata_q;
    meta_rset_d   = meta_rset_q;
    meta_r1_rot_d = meta_r1_rot_q;
    if (mr_valid && meta_r_ready_raw) {
        uint8_t rot = mr_vset[0] & 1u;
        std::array<bool, 2> bv = (rot == 0u)
            ? std::array<bool, 2>{true, mr_double}
            : std::array<bool, 2>{mr_double, true};
        std::array<uint8_t, 2> bset = (rot == 0u)
            ? std::array<uint8_t, 2>{static_cast<uint8_t>(mr_vset[0] >> 1), static_cast<uint8_t>(mr_vset[1] >> 1)}
            : std::array<uint8_t, 2>{static_cast<uint8_t>(mr_vset[1] >> 1), static_cast<uint8_t>(mr_vset[0] >> 1)};
        for (size_t b = 0; b < 2; ++b) {
            if (bv[b]) {
                meta_rdata_d[b] = meta_sram[b][bset[b] & 0x7fu];
                meta_rset_d[b]  = bset[b] & 0x7fu;
            }
        }
        meta_r1_rot_d = rot;
    }

    // MetaArray write & validArray update
    meta_valid_d = meta_valid_q;
    meta_wen_d   = false;
    if (meta_w_valid && !meta_rst_state_q) {
        meta_wen_d = true;
        if (ctrl_injecting) {
            uint64_t ptag = (ecc_iaddr_q >> 12) & maskBits(36);
            meta_wbank_d   = ctrl_vset & 1u;
            meta_wset_d    = static_cast<uint8_t>((ctrl_vset >> 1) & 0x7fu);
            meta_wwaymask_d = ctrl_iwaymask_q;
            meta_wentry_d  = MetaSramCell{ptag, 0u, encodeMetaParity(ptag, 0u, true)};
        } else {
            uint64_t ptag = getPTagFromBlk(cur_miss_resp.blkPAddr);
            meta_wbank_d   = cur_miss_resp.vSetIdx & 1u;
            meta_wset_d    = static_cast<uint8_t>((cur_miss_resp.vSetIdx >> 1) & 0x7fu);
            meta_wwaymask_d = cur_miss_resp.waymask;
            meta_wentry_d  = MetaSramCell{ptag, cur_miss_resp.maybeRvcMap,
                                          encodeMetaParity(ptag, cur_miss_resp.maybeRvcMap, false)};
        }
        meta_valid_d[meta_wbank_d][meta_wset_d] |= meta_wwaymask_d;
    }
    if (fencei) {
        for (auto& b : meta_valid_d) b.fill(0);
    }

    // DataArray write
    data_wen_d = false;
    if (data_w_valid && !data_rst_state_q) {
        data_wen_d = true;
        if (ctrl_injecting) {
            data_wset_d     = ctrl_vset;
            data_wwaymask_d = ctrl_iwaymask_q;
            for (size_t b = 0; b < DataBanks; ++b) {
                data_wentries_d[b] = DataSramCell{0ULL, encodeDataParity(0ULL, true)};
            }
        } else {
            data_wset_d     = cur_miss_resp.vSetIdx;
            data_wwaymask_d = cur_miss_resp.waymask;
            for (size_t b = 0; b < DataBanks; ++b) {
                uint64_t wd = cur_miss_resp.data[b];
                data_wentries_d[b] = DataSramCell{wd, encodeDataParity(wd, false)};
            }
        }
    }

    // CtrlUnit Queue1 & registers next-state
    bool ctrl_do_enq = !ctrl_q_full_q && io.icache_ctrl_a_valid;
    bool ctrl_do_deq = io.icache_ctrl_d_ready && ctrl_q_full_q;
    ctrl_q_full_d = ctrl_q_full_q;
    if (ctrl_do_enq != ctrl_do_deq) ctrl_q_full_d = ctrl_do_enq;
    ctrl_q_read_d   = ctrl_do_enq ? (io.icache_ctrl_a_opcode == 4u) : ctrl_q_read_q;
    ctrl_q_index_d  = ctrl_do_enq ? static_cast<uint8_t>((io.icache_ctrl_a_address >> 3) & 0xfu) : ctrl_q_index_q;
    ctrl_q_data_d   = ctrl_do_enq ? io.icache_ctrl_a_data   : ctrl_q_data_q;
    ctrl_q_mask_d   = ctrl_do_enq ? io.icache_ctrl_a_mask   : ctrl_q_mask_q;
    ctrl_q_source_d = ctrl_do_enq ? io.icache_ctrl_a_source : ctrl_q_source_q;
    ctrl_q_size_d   = ctrl_do_enq ? io.icache_ctrl_a_size   : ctrl_q_size_q;

    ecc_enable_d    = ecc_enable_q;
    ecc_itarget_d   = ecc_itarget_q;
    ecc_istatus_d   = ecc_istatus_q;
    ecc_ierror_d    = ecc_ierror_q;
    ecc_iaddr_d     = ecc_iaddr_q;
    ctrl_iwaymask_d = ctrl_iwaymask_q;
    ctrl_istate_d   = ctrl_istate_q;

    bool ctrl_valid_reg = ((ctrl_q_index_q >> 1) == 0u);
    if (ctrl_do_deq && ctrl_q_read_q && ctrl_valid_reg && ((ctrl_q_index_q & 1u) == 0u)) {
        if (ecc_istatus_q == 2u || ecc_istatus_q == 7u) {
            ecc_istatus_d = 0u;
            ecc_ierror_d  = 0u;
        }
    }
    if (ctrl_do_deq && !ctrl_q_read_q && ctrl_valid_reg) {
        if ((ctrl_q_index_q & 1u) == 0u) {
            if ((ctrl_q_mask_q & 1u) != 0u) {
                bool req_en  = (ctrl_q_data_q & 1ULL) != 0ULL;
                bool req_inj = ((ctrl_q_data_q >> 1) & 1ULL) != 0ULL;
                uint8_t req_tgt = static_cast<uint8_t>((ctrl_q_data_q >> 2) & 3ULL);
                ecc_enable_d  = req_en;
                ecc_itarget_d = req_tgt;
                if (req_inj && ecc_istatus_q == 0u) {
                    if (!req_en) {
                        ecc_istatus_d = 7u;
                        ecc_ierror_d  = 0u;
                    } else if (req_tgt != 0u && req_tgt != 2u) {
                        ecc_istatus_d = 7u;
                        ecc_ierror_d  = 1u;
                    } else {
                        ecc_istatus_d = 1u;
                    }
                }
            }
        } else {
            if (ctrl_q_mask_q == 0xffu) {
                ecc_iaddr_d = ctrl_q_data_q & maskBits(48);
            }
        }
    }

    switch (ctrl_istate_q) {
        case 0u:
            if (ecc_istatus_q == 1u) ctrl_istate_d = 1u;
            break;
        case 1u:
            if (mr_fire) ctrl_istate_d = 2u;
            break;
        case 2u: {
            size_t b = (meta_r1_rot_q == 0u) ? 0u : 1u;
            uint8_t vmask = meta_valid_q[b][meta_rset_q[b] & 0x7fu];
            uint64_t ptag = (ecc_iaddr_q >> 12) & maskBits(36);
            uint8_t wm = 0;
            for (size_t w = 0; w < Ways; ++w) {
                if (((vmask >> w) & 1u) && (meta_rdata_q[b][w].phyTag == ptag)) {
                    wm |= static_cast<uint8_t>(1u << w);
                }
            }
            ctrl_iwaymask_d = wm;
            if (wm == 0u) {
                ctrl_istate_d = 0u;
                ecc_istatus_d = 7u;
                ecc_ierror_d  = 2u;
            } else {
                ctrl_istate_d = (ecc_itarget_q == 0u) ? 3u : 4u;
            }
            break;
        }
        case 3u:
            if (!meta_rst_state_q) {
                ctrl_istate_d = 0u;
                ecc_istatus_d = 2u;
            }
            break;
        case 4u:
            if (!data_rst_state_q) {
                ctrl_istate_d = 0u;
                ecc_istatus_d = 2u;
            }
            break;
        default:
            ctrl_istate_d = 0u;
            break;
    }
}

void ICache::posedge() {
    if (in_reset) return;

    // Commit SRAM cell writes
    if (meta_wen_d) {
        for (size_t w = 0; w < Ways; ++w) {
            if ((meta_wwaymask_d >> w) & 1u) {
                meta_sram[meta_wbank_d][meta_wset_d][w] = meta_wentry_d;
            }
        }
    }
    if (data_wen_d) {
        for (size_t w = 0; w < Ways; ++w) {
            if ((data_wwaymask_d >> w) & 1u) {
                for (size_t b = 0; b < DataBanks; ++b) {
                    data_sram[b][data_wset_d][w] = data_wentries_d[b];
                }
            }
        }
    }

    // Commit CtrlUnit
    ctrl_q_full_q   = ctrl_q_full_d;
    ctrl_q_read_q   = ctrl_q_read_d;
    ctrl_q_index_q  = ctrl_q_index_d;
    ctrl_q_data_q   = ctrl_q_data_d;
    ctrl_q_mask_q   = ctrl_q_mask_d;
    ctrl_q_source_q = ctrl_q_source_d;
    ctrl_q_size_q   = ctrl_q_size_d;
    ecc_enable_q    = ecc_enable_d;
    ecc_itarget_q   = ecc_itarget_d;
    ecc_istatus_q   = ecc_istatus_d;
    ecc_ierror_q    = ecc_ierror_d;
    ecc_iaddr_q     = ecc_iaddr_d;
    ctrl_iwaymask_q = ctrl_iwaymask_d;
    ctrl_istate_q   = ctrl_istate_d;

    // Commit MetaArray & DataArray regs
    meta_rst_state_q = meta_rst_state_d;
    meta_rst_set_q   = meta_rst_set_d;
    meta_valid_q     = meta_valid_d;
    meta_rdata_q     = meta_rdata_d;
    meta_rset_q      = meta_rset_d;
    meta_r1_rot_q    = meta_r1_rot_d;

    data_rst_state_q  = data_rst_state_d;
    data_rst_set_q    = data_rst_set_d;
    data_rdata_q      = data_rdata_d;
    data_r1_waymask_q = data_r1_waymask_d;

    // Commit Replacer & SoftPrefetch
    repl_state_q        = repl_state_d;
    repl_victim_valid_q = repl_victim_valid_d;
    repl_victim_vset_q  = repl_victim_vset_d;
    repl_victim_way_q   = repl_victim_way_d;
    soft_pf_valid_q     = soft_pf_valid_d;
    soft_pf_req_q       = soft_pf_req_d;

    // Commit PrefetchPipe
    pf_s1_valid_q            = pf_s1_valid_d;
    pf_s1_req_q              = pf_s1_req_d;
    pf_s1_isSoft_q           = pf_s1_isSoft_d;
    pf_s1_ftqIdx_q           = pf_s1_ftqIdx_d;
    pf_s1_backExcp_q         = pf_s1_backExcp_d;
    pf_s1_twoCase_q          = pf_s1_twoCase_d;
    pf_s1_metaVAddr_q        = pf_s1_metaVAddr_d;
    pf_s1_metaSetIdx_q       = pf_s1_metaSetIdx_d;
    pf_s1_doubleLine_q       = pf_s1_doubleLine_d;
    pf_s1_state_q            = pf_s1_state_d;
    pf_s0_fire_next_q        = pf_s0_fire_next_d;
    pf_s1_meta_resend_next_q = pf_s1_meta_resend_next_d;
    pf_s1_waitItlb_q         = pf_s1_waitItlb_d;
    pf_tlb_latch_q           = pf_tlb_latch_d;
    pf_hold_pTag_q           = pf_hold_pTag_d;
    pf_hold_excp_q           = pf_hold_excp_d;
    pf_hold_pbmt_q           = pf_hold_pbmt_d;
    pf_hold_gpAddr_q         = pf_hold_gpAddr_d;
    pf_hold_vsNonLeaf_q      = pf_hold_vsNonLeaf_d;
    pf_s1_metaReg_q          = pf_s1_metaReg_d;

    pf_s2_valid_q      = pf_s2_valid_d;
    pf_s2_isSoft_q     = pf_s2_isSoft_d;
    pf_s2_doubleLine_q = pf_s2_doubleLine_d;
    pf_s2_pTag_q       = pf_s2_pTag_d;
    pf_s2_excp_q       = pf_s2_excp_d;
    pf_s2_isMmio_q     = pf_s2_isMmio_d;
    pf_s2_sramHits_q   = pf_s2_sramHits_d;
    pf_s2_metaVAddr_q  = pf_s2_metaVAddr_d;
    pf_s2_metaSetIdx_q = pf_s2_metaSetIdx_d;
    pf_s2_mshrHits_q   = pf_s2_mshrHits_d;
    pf_s2_hasSend_q    = pf_s2_hasSend_d;

    // Commit WayLookup
    wl_entries_q    = wl_entries_d;
    wl_readPtr_q    = wl_readPtr_d;
    wl_writePtr_q   = wl_writePtr_d;
    wl_tailFtqIdx_q = wl_tailFtqIdx_d;
    wl_excpValid_q  = wl_excpValid_d;
    wl_excpBits_q   = wl_excpBits_d;
    wl_excpPtr_q    = wl_excpPtr_d;

    // Commit MainPipe
    mp_s1_valid_q            = mp_s1_valid_d;
    mp_s1_req_q              = mp_s1_req_d;
    mp_s1_wl_q               = mp_s1_wl_d;
    mp_s1_excp_q             = mp_s1_excp_d;
    mp_s0_fire_next_q        = mp_s0_fire_next_d;
    mp_s1_mshrValidReg_q     = mp_s1_mshrValidReg_d;
    mp_s1_bankMshrValidReg_q = mp_s1_bankMshrValidReg_d;
    mp_s1_mshrDatasReg_q     = mp_s1_mshrDatasReg_d;
    mp_s1_mshrRvcReg_q       = mp_s1_mshrRvcReg_d;
    mp_hold_hits_q           = mp_hold_hits_d;
    mp_hold_data_q           = mp_hold_data_d;
    mp_hold_rvc_q            = mp_hold_rvc_d;
    mp_tl_corrupt_q          = mp_tl_corrupt_d;
    mp_tl_denied_q           = mp_tl_denied_d;
    mp_s1_hasSend_q          = mp_s1_hasSend_d;

    mp_s2_valid_q         = mp_s2_valid_d;
    mp_s1_fire_next_q     = mp_s1_fire_next_d;
    mp_s2_wl_q            = mp_s2_wl_d;
    mp_s2_pTag_q          = mp_s2_pTag_d;
    mp_s2_wayMask_q       = mp_s2_wayMask_d;
    mp_s2_vAddr_q         = mp_s2_vAddr_d;
    mp_s2_sramDatas_q     = mp_s2_sramDatas_d;
    mp_s2_sramCodes_q     = mp_s2_sramCodes_d;
    mp_s2_offset_q        = mp_s2_offset_d;
    mp_s2_bankSramValid_q = mp_s2_bankSramValid_d;
    mp_s2_sramHits_q      = mp_s2_sramHits_d;
    mp_s2_isCross_q       = mp_s2_isCross_d;
    mp_s2_endPos_q        = mp_s2_endPos_d;

    ic_err_valid_q = ic_err_valid_d;
    ic_err_paddr_q = ic_err_paddr_d;
    ic_err_tag_q   = ic_err_tag_d;
    ic_err_data_q  = ic_err_data_d;

    // Commit MissUnit
    mshrs_q            = mshrs_d;
    prio_fifo_q        = prio_fifo_d;
    prio_enq_q         = prio_enq_d;
    prio_deq_q         = prio_deq_d;
    mu_beatCnt_q       = mu_beatCnt_d;
    mu_respData_q      = mu_respData_d;
    mu_lastFireNext_q  = mu_lastFireNext_d;
    mu_idNext_q        = mu_idNext_d;
    mu_corrupt_q       = mu_corrupt_d;
    mu_denied_q        = mu_denied_d;
    mu_info_blkPAddr_q = mu_info_blkPAddr_d;
    mu_info_vSetIdx_q  = mu_info_vSetIdx_d;
    mu_info_way_q      = mu_info_way_d;

    ctrl_ready = !ctrl_q_full_q;
}

bool ICache::lookup(uint64_t paddr, CacheLine& out_line) {
    if (in_reset) return false;
    size_t set_idx = (paddr >> 6) & (Sets - 1);
    uint64_t tag = paddr >> 14;
    for (size_t w = 0; w < Ways; ++w) {
        const auto& te = tag_array.directRead(set_idx, w);
        if (te.valid && te.tag == tag) {
            out_line = data_array.directRead(set_idx, w);
            return true;
        }
    }
    return false;
}

void ICache::refill(uint64_t paddr, const CacheLine& in_line) {
    size_t set_idx = (paddr >> 6) & (Sets - 1);
    uint64_t tag = paddr >> 14;
    for (size_t w = 0; w < Ways; ++w) {
        const auto& te = tag_array.directRead(set_idx, w);
        if (te.valid && te.tag == tag) {
            data_array.directWrite(set_idx, w, in_line);
            return;
        }
    }
    for (size_t w = 0; w < Ways; ++w) {
        if (!tag_array.directRead(set_idx, w).valid) {
            tag_array.directWrite(set_idx, w, TagEntry{tag, true});
            data_array.directWrite(set_idx, w, in_line);
            repl_way[set_idx] = (w + 1) % Ways;
            return;
        }
    }
    size_t victim = repl_way[set_idx] % Ways;
    tag_array.directWrite(set_idx, victim, TagEntry{tag, true});
    data_array.directWrite(set_idx, victim, in_line);
    repl_way[set_idx] = (victim + 1) % Ways;
}

void ICache::invalidate() {
    tag_array.reset();
    repl_way.fill(0);
    for (auto& b : meta_valid_q) b.fill(0);
    meta_valid_d = meta_valid_q;
}

} // namespace gem5::kmhv3
