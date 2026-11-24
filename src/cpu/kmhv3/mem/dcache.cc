#include "cpu/kmhv3/mem/dcache.hh"
#include <algorithm>

namespace gem5::kmhv3 {

namespace {

inline uint64_t readU64LE(const uint8_t *p) {
    uint64_t v = 0;
    std::memcpy(&v, p, 8);
    return v;
}

inline void writeU64LE(uint8_t *p, uint64_t v) {
    std::memcpy(p, &v, 8);
}

inline uint32_t byteMask64ToBankMask32(uint64_t byte_mask) {
    uint32_t bm = 0;
    for (int b = 0; b < 32; ++b) {
        if (((byte_mask >> (2 * b)) & 0x3ULL) != 0) bm |= (1U << b);
    }
    return bm;
}

// Exact 1:1 implementation of AMOALU.sv (supports B, H, W, D!)
inline uint64_t execAmoAlu64(uint8_t mask8, uint8_t cmd, uint64_t lhs, uint64_t rhs) {
    uint64_t wmask = 0;
    for (int b = 0; b < 8; ++b) {
        if (mask8 & (1U << b)) wmask |= (0xFFULL << (8 * b));
    }
    int bc = __builtin_popcount(mask8);
    bool logic_and = (cmd == MemOpCmd::M_XA_OR)  || (cmd == MemOpCmd::M_XA_AND);
    bool logic_xor = (cmd == MemOpCmd::M_XA_XOR) || (cmd == MemOpCmd::M_XA_OR);
    bool is_signed = (cmd == MemOpCmd::M_XA_MIN) || (cmd == MemOpCmd::M_XA_MAX);

    uint64_t core_out = rhs;
    if (cmd == MemOpCmd::M_XA_ADD) {
        if (bc == 1) {
            uint64_t r = 0;
            for (int b = 0; b < 8; ++b) {
                uint8_t s = static_cast<uint8_t>(((lhs >> (8 * b)) + (rhs >> (8 * b))) & 0xFFULL);
                r |= (static_cast<uint64_t>(s) << (8 * b));
            }
            core_out = r;
        } else if (bc == 2) {
            uint64_t r = 0;
            for (int h = 0; h < 4; ++h) {
                uint16_t s = static_cast<uint16_t>(((lhs >> (16 * h)) + (rhs >> (16 * h))) & 0xFFFFULL);
                r |= (static_cast<uint64_t>(s) << (16 * h));
            }
            core_out = r;
        } else {
            uint64_t add_m = (mask8 & 0x08U) ? ~0ULL : 0xFFFFFFFF7FFFFFFFULL;
            core_out = (lhs & add_m) + (rhs & add_m);
        }
    } else if (logic_and || logic_xor) {
        core_out = (logic_and ? (lhs & rhs) : 0ULL) | (logic_xor ? (lhs ^ rhs) : 0ULL);
    } else if (cmd == MemOpCmd::M_XA_SWAP) {
        core_out = rhs;
    } else {
        bool less = false;
        if (bc == 1) {
            for (int b = 0; b < 8; ++b) {
                if (mask8 & (1U << b)) {
                    uint8_t la = static_cast<uint8_t>(lhs >> (8 * b));
                    uint8_t rb = static_cast<uint8_t>(rhs >> (8 * b));
                    if (is_signed ? (static_cast<int8_t>(la) < static_cast<int8_t>(rb)) : (la < rb)) less = true;
                }
            }
        } else if (bc == 2) {
            for (int h = 0; h < 4; ++h) {
                if (mask8 & (1U << (2 * h))) {
                    uint16_t la = static_cast<uint16_t>(lhs >> (16 * h));
                    uint16_t rb = static_cast<uint16_t>(rhs >> (16 * h));
                    if (is_signed ? (static_cast<int16_t>(la) < static_cast<int16_t>(rb)) : (la < rb)) less = true;
                }
            }
        } else if (mask8 & 0x10U) {
            less = is_signed ? (static_cast<int64_t>(lhs) < static_cast<int64_t>(rhs)) : (lhs < rhs);
        } else {
            uint32_t la = static_cast<uint32_t>(lhs);
            uint32_t rb = static_cast<uint32_t>(rhs);
            less = is_signed ? (static_cast<int32_t>(la) < static_cast<int32_t>(rb)) : (la < rb);
        }
        bool pick_lhs = less ? (cmd == MemOpCmd::M_XA_MIN || cmd == MemOpCmd::M_XA_MINU)
                             : (cmd == MemOpCmd::M_XA_MAX || cmd == MemOpCmd::M_XA_MAXU);
        core_out = pick_lhs ? lhs : rhs;
    }
    return (wmask & core_out) | (~wmask & lhs);
}

} // namespace

void DCache::reset() {
    for (auto &s : sets_) s = SetArrays{};
    for (auto &p : plru_) p.reset();

    bda_write_valid_reg_ = bda_write_valid_next_ = false;
    bda_write_mask_reg_  = bda_write_mask_next_  = 0;
    bda_write_set_reg_   = bda_write_set_next_   = 0;
    bda_write_way_en_reg_ = bda_write_way_en_next_ = 0;
    bda_write_data_reg_.fill(0);
    bda_write_data_next_.fill(0);

    lp_s1_ = {}; lp_s1_next_ = {};
    lp_s2_ = {}; lp_s2_next_ = {};
    lp_s3_ = {}; lp_s3_next_ = {};
    mp_s1_ = {}; mp_s1_next_ = {};
    mp_s2_ = {}; mp_s2_next_ = {};
    mp_s3_ = {}; mp_s3_next_ = {};

    mshr_handled_store_miss_s3_ = mshr_handled_store_miss_s3_next_ = false;
    mshr_handled_store_id_s3_   = mshr_handled_store_id_s3_next_   = 0;
    store_replay_reg_valid_     = store_replay_reg_valid_next_     = false;
    store_replay_reg_id_        = store_replay_reg_id_next_        = 0;
    amo_resp_reg_valid_         = amo_resp_reg_valid_next_         = false;
    amo_resp_reg_bits_          = amo_resp_reg_bits_next_          = {};

    lrsc_count_ = lrsc_count_next_ = 0;
    lrsc_valid_ = lrsc_valid_next_ = false;
    lrsc_addr_  = lrsc_addr_next_  = 0;
    amo_block_lr_reg_ = amo_block_lr_next_ = false;
    invalid_resv_set_reg_ = invalid_resv_set_reg_next_ = false;
    mp_s3_sc_fail_comb_  = false;
    mp_s3_cas_fail_comb_ = false;

    mq_pipe_regs_ = {}; mq_pipe_regs_next_ = {};
    mq_primary_fire_prev_.fill(false);
    mq_primary_fire_prev_next_.fill(false);
    mshrs_ = {}; mshrs_next_ = {};

    probe_q_ = {}; probe_q_next_ = {};
    probe_sel_valid_ = probe_sel_valid_next_ = false;
    probe_sel_bits_  = probe_sel_bits_next_  = {};
    resvset_probe_block_ = resvset_probe_block_next_ = false;

    wbq_ = {}; wbq_next_ = {};
    wbq_req_data_reg_.fill(0);
    wbq_req_data_reg_next_.fill(0);
    release_valid_reg_ = release_valid_reg_next_ = false;
    release_paddr_reg_ = release_paddr_reg_next_ = 0;

    d_beat_cnt_.fill(0);
    d_beat_cnt_next_.fill(0);

    fwd_d_s1_ = {}; fwd_d_s1_next_ = {};
    fwd_d_s2_ = {}; fwd_d_s2_next_ = {};
    fwd_mshr_s1_ = {}; fwd_mshr_s1_next_ = {};
    fwd_mshr_s2_ = {}; fwd_mshr_s2_next_ = {};
    fwd_st_s1_   = {}; fwd_st_s1_next_   = {};
    fwd_st_s2_   = {}; fwd_st_s2_next_   = {};

    for (auto &b : tl_buf_) b.reset();
    l2_pf_store_only_reg_ = l2_pf_store_only_reg_next_ = false;
    l2_hint_reg_ = {}; l2_hint_next_ = {};
    mp_s2_no_data_waited_reg_ = mp_s2_no_data_waited_next_ = false;
    wfi_safe_entries_.fill(false);
    wfi_safe_entries_next_.fill(false);
    sms_agt_evict_valid_ = sms_agt_evict_valid_next_ = false;
    sms_agt_evict_vaddr_ = sms_agt_evict_vaddr_next_ = 0;
    wbq_c_beats_left_.fill(false); wbq_c_beats_left_next_.fill(false);
    wbq_c_state_oh_.fill(0);       wbq_c_state_oh_next_.fill(0);
    cmo_state_ = cmo_state_next_ = 0;
    cmo_req_opcode_ = cmo_req_opcode_next_ = 0;
    cmo_req_address_ = cmo_req_address_next_ = 0;
    cmo_denied_ = cmo_denied_next_ = false;
    cmo_corrupt_ = cmo_corrupt_next_ = false;
    cmo_no_pending_ = cmo_no_pending_next_ = true;
    cmo_chan_sel_reg_ = cmo_chan_sel_reg_next_ = false;
    cmo_wfi_safe_reg_ = cmo_wfi_safe_reg_next_ = false;
    io = IO{};
}

void DCache::evalComb() {
    lp_s1_next_ = lp_s1_;
    lp_s2_next_ = lp_s2_;
    lp_s3_next_ = {};
    mp_s1_next_ = mp_s1_;
    mp_s1_next_.first_s1 = false;
    mp_s2_next_ = mp_s2_;
    mp_s3_next_ = mp_s3_;
    mp_s3_next_.refill_resp_pulse = false;
    mp_s3_next_.plru_touch_pulse  = false;
    mshrs_next_ = mshrs_;
    mq_pipe_regs_next_ = {};
    mq_primary_fire_prev_next_.fill(false);
    probe_q_next_ = probe_q_;
    probe_sel_valid_next_ = probe_sel_valid_;
    probe_sel_bits_next_  = probe_sel_bits_;
    wbq_next_ = wbq_;
    wbq_req_data_reg_next_ = wbq_req_data_reg_;
    wbq_c_beats_left_next_ = wbq_c_beats_left_;
    wbq_c_state_oh_next_   = wbq_c_state_oh_;
    cmo_state_next_        = cmo_state_;
    cmo_req_opcode_next_   = cmo_req_opcode_;
    cmo_req_address_next_  = cmo_req_address_;
    cmo_denied_next_       = cmo_denied_;
    cmo_corrupt_next_      = cmo_corrupt_;
    cmo_no_pending_next_   = cmo_no_pending_;
    cmo_chan_sel_reg_next_ = false;
    d_beat_cnt_next_ = d_beat_cnt_;
    l2_pf_store_only_reg_next_ = io.l2_pf_store_only;

    io.cmo_req_ready    = (cmo_state_ == 0);
    io.cmo_resp_valid   = (cmo_state_ == 3);
    io.cmo_resp_denied  = cmo_denied_;
    io.cmo_resp_corrupt = cmo_corrupt_;

    for (int i = 0; i < 2; ++i) {
        io.sta[i].req_ready  = false;
        io.sta[i].resp_valid = false;
        io.sta[i].resp_miss  = false;
    }

    io.store_replay_resp_valid = store_replay_reg_valid_;
    io.store_replay_resp_id    = store_replay_reg_id_;
    io.amo_resp_valid          = amo_resp_reg_valid_;
    io.amo_resp_bits           = amo_resp_reg_bits_;
    io.release_valid           = release_valid_reg_;
    io.release_paddr           = release_paddr_reg_;

    const bool lrsc_locked = (lrsc_count_ > LRSCBackOff);
    io.amo_block_lr        = amo_block_lr_reg_;
    amo_block_lr_next_     = (lrsc_count_ > 0);
    lrsc_addr_next_        = lrsc_addr_;
    if (invalid_resv_set_reg_) {
        lrsc_count_next_ = 0;
    } else if (lrsc_count_ > 0) {
        lrsc_count_next_ = static_cast<uint8_t>(lrsc_count_ - 1);
    } else {
        lrsc_count_next_ = 0;
    }

    // 1. Dual-Channel Outer TileLink D & B Ingress via TLBuffer_7 (Queue2)
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        io.tl_out[ch].d_ready = tl_buf_[ch].d.canEnq();
        io.tl_out[ch].b_ready = tl_buf_[ch].b.canEnq();

        io.tl_out[ch].a_valid = tl_buf_[ch].a.deqValid();
        if (io.tl_out[ch].a_valid) io.tl_out[ch].a_bits = tl_buf_[ch].a.deqBits();
        else io.tl_out[ch].a_bits = {};

        io.tl_out[ch].c_valid = tl_buf_[ch].c.deqValid();
        if (io.tl_out[ch].c_valid) io.tl_out[ch].c_bits = tl_buf_[ch].c.deqBits();
        else io.tl_out[ch].c_bits = {};

        io.tl_out[ch].e_valid = tl_buf_[ch].e.deqValid();
        if (io.tl_out[ch].e_valid) io.tl_out[ch].e_bits = tl_buf_[ch].e.deqBits();
        else io.tl_out[ch].e_bits = {};
    }

    std::array<bool, NChannels> bus_d_valid{};
    std::array<DCacheTLD, NChannels> bus_d_bits{};
    std::array<bool, NChannels> bus_d_ready{};
    std::array<bool, NChannels> bus_d_done{};
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        bus_d_valid[ch] = tl_buf_[ch].d.deqValid();
        if (bus_d_valid[ch]) bus_d_bits[ch] = tl_buf_[ch].d.deqBits();
        bool has_data = (bus_d_bits[ch].opcode == TLOpcodes::GrantData);
        bus_d_done[ch] = !has_data || (d_beat_cnt_[ch] == 1);

        bool is_grant = bus_d_valid[ch] &&
                        (bus_d_bits[ch].opcode == TLOpcodes::GrantData ||
                         bus_d_bits[ch].opcode == TLOpcodes::Grant);
        io.loadWakeup_valid[ch]  = is_grant;
        io.loadWakeup_mshrId[ch] = is_grant ? (bus_d_bits[ch].source & 0xFU) : 0;
    }

    // 2. MissQueue free count & status
    unsigned free_mshr_cnt = 0;
    bool any_store_mshr = false;
    for (unsigned e = 0; e < NMshr; ++e) {
        bool busy = mshrs_[e].valid || mq_primary_fire_prev_[e];
        if (!busy) ++free_mshr_cnt;
        if (mshrs_[e].valid && mshrs_[e].hasStore) any_store_mshr = true;
    }
    for (int p = 0; p < 4; ++p) {
        if ((mq_pipe_regs_[p].merge || mq_pipe_regs_[p].alloc) && mq_pipe_regs_[p].req.isFromStore)
            any_store_mshr = true;
    }
    io.mshrFull = (free_mshr_cnt == 0);
    io.mshr_store_empty = !any_store_mshr;

    bool all_wfi_safe = cmo_wfi_safe_reg_;
    for (unsigned e = 0; e < NMshr; ++e) {
        if (!wfi_safe_entries_[e]) all_wfi_safe = false;
    }
    io.wfiSafe = all_wfi_safe;
    io.sms_agt_evict_valid = sms_agt_evict_valid_;
    io.sms_agt_evict_vaddr = sms_agt_evict_vaddr_;
    sms_agt_evict_valid_next_ = false;
    sms_agt_evict_vaddr_next_ = sms_agt_evict_vaddr_;

    // 3. BankedDataArray S1 Conflict & Read Logic + LoadPipe S1 -> S2
    bool tag_rst = (tag_rst_cnt_ < NSets);
    tag_rst_cnt_next_ = tag_rst ? static_cast<uint16_t>(tag_rst_cnt_ + 1U) : tag_rst_cnt_;
    bool tag_write_intend = mp_s3_.valid && mp_s3_.req.miss;

    struct BdaReadReq {
        bool     valid = false;
        uint8_t  set   = 0;
        uint8_t  way_en = 0;
        uint32_t bank_mask = 0;
        LqPtr120 lqIdx = {};
        bool     is128 = false;
    };
    std::array<BdaReadReq, 3> bda_read{};
    std::array<uint8_t, 3> lp_s1_way_en{};
    std::array<bool, 3> lp_s1_tag_match{};
    std::array<uint8_t, 3> lp_s1_hit_coh{};
    std::array<uint8_t, 3> lp_s1_hit_pf{};
    std::array<bool, 3> lp_s1_real_hit{};

    for (int w = 0; w < 3; ++w) {
        if (lp_s1_[w].valid) {
            uint64_t ptag = getTag(io.load[w].s1_paddr_dup_dcache);
            uint8_t match_mask = 0;
            for (unsigned way = 0; way < NWays; ++way) {
                if (lp_s1_[w].coh_resp[way] != COH_NOTHING && lp_s1_[w].tag_resp[way] == ptag) {
                    match_mask |= static_cast<uint8_t>(1U << way);
                }
            }
            lp_s1_way_en[w]    = match_mask;
            lp_s1_tag_match[w] = (match_mask != 0);
            uint8_t coh = COH_NOTHING;
            uint8_t pf  = 0;
            for (unsigned way = 0; way < NWays; ++way) {
                if (match_mask & (1U << way)) {
                    coh = lp_s1_[w].coh_resp[way];
                    pf  = lp_s1_[w].pf_resp[way];
                }
            }
            lp_s1_hit_coh[w] = coh;
            lp_s1_hit_pf[w]  = pf;
            auto tr = cohOnAccess(coh, lp_s1_[w].req.cmd);
            lp_s1_real_hit[w] = lp_s1_tag_match[w] && tr.has_perm && (tr.next_coh == coh);

            bool is_pf = (lp_s1_[w].req.instrtype == DCACHE_PREFETCH_SOURCE);
            if (!is_pf) {
                bda_read[w].valid     = true;
                bda_read[w].set       = lp_s1_[w].idx;
                bda_read[w].way_en    = match_mask;
                bda_read[w].bank_mask = getLoadBankMask(lp_s1_[w].req.vaddr, lp_s1_[w].req.mask, lp_s1_[w].req.is128Req);
                bda_read[w].lqIdx     = lp_s1_[w].req.lqIdx;
                bda_read[w].is128     = lp_s1_[w].req.is128Req;
            }
        }
    }

    bool     mp_s1_readline_valid = false;
    uint8_t  mp_s1_readline_set   = getIdx(mp_s1_.req.vaddr);
    uint8_t  mp_s1_readline_way   = 0; (void)mp_s1_readline_way;
    uint32_t mp_s1_readline_rmask = mp_s1_.rmask;

    bool     mp_s1_tag_match        = false;
    uint8_t  mp_s1_tag_match_way_en = 0;
    uint8_t  mp_s1_hit_coh          = COH_NOTHING;
    uint64_t mp_s1_hit_tag          = 0;
    uint8_t  mp_s1_repl_way         = 0;
    uint8_t  mp_s1_repl_coh         = COH_NOTHING;
    uint64_t mp_s1_repl_tag         = 0;
    bool     mp_s1_need_replacement = false;
    bool     mp_s1_need_eviction    = false;
    uint8_t  mp_s1_way              = 0;
    uint8_t  mp_s1_way_en           = 0;
    bool     mp_s1_has_perm         = false;
    uint8_t  mp_s1_new_hit_coh      = COH_NOTHING;
    bool     mp_s1_pregen_mq        = false;

    if (mp_s1_.valid) {
        uint64_t ptag = getTag(mp_s1_.req.addr);
        for (unsigned way = 0; way < NWays; ++way) {
            if (mp_s1_.coh_resp[way] != COH_NOTHING && mp_s1_.tag_resp[way] == ptag) {
                mp_s1_tag_match = true;
                mp_s1_tag_match_way_en |= static_cast<uint8_t>(1U << way);
                mp_s1_hit_coh = mp_s1_.coh_resp[way];
                mp_s1_hit_tag = mp_s1_.tag_resp[way];
            }
        }
        if (mp_s1_.first_s1) {
            mp_s1_repl_way = static_cast<uint8_t>(plru_[mp_s1_readline_set].way());
            mp_s1_next_.latched_repl_way = mp_s1_repl_way;
        } else {
            mp_s1_repl_way = mp_s1_.latched_repl_way;
        }
        mp_s1_repl_coh = mp_s1_.coh_resp[mp_s1_repl_way];
        mp_s1_repl_tag = mp_s1_.tag_resp[mp_s1_repl_way];

        mp_s1_need_replacement = mp_s1_.req.miss && !mp_s1_tag_match;
        mp_s1_need_eviction    = mp_s1_.req.miss && !mp_s1_tag_match && (mp_s1_repl_coh != COH_NOTHING);
        if (mp_s1_need_replacement) {
            mp_s1_way    = mp_s1_repl_way;
            mp_s1_way_en = static_cast<uint8_t>(1U << mp_s1_repl_way);
        } else {
            mp_s1_way_en = mp_s1_tag_match_way_en;
            for (unsigned way = 0; way < NWays; ++way) {
                if (mp_s1_way_en & (1U << way)) { mp_s1_way = static_cast<uint8_t>(way); break; }
            }
        }
        auto tr = cohOnAccess(mp_s1_hit_coh, mp_s1_.req.cmd);
        mp_s1_has_perm    = tr.has_perm;
        mp_s1_new_hit_coh = tr.next_coh;
        bool s1_hit       = mp_s1_tag_match && mp_s1_has_perm;
        bool s1_is_store  = !mp_s1_.req.replace && !mp_s1_.req.probe && !mp_s1_.req.miss && mp_s1_.req.isStore;
        bool s1_is_amo    = !mp_s1_.req.replace && !mp_s1_.req.probe && !mp_s1_.req.miss && mp_s1_.req.isAMO &&
                            (mp_s1_.req.cmd != MemOpCmd::M_XSC);
        bool s1_is_pf     = !mp_s1_.req.replace && !mp_s1_.req.probe && !mp_s1_.req.miss && mp_s1_.req.isPrefetch;
        mp_s1_pregen_mq   = (s1_is_store || s1_is_amo || s1_is_pf) && !s1_hit;

        bool eff_s1_need_data = mp_s1_.req.miss ? (mp_s1_repl_coh == COH_DIRTY) : mp_s1_.need_data;
        if (eff_s1_need_data) {
            mp_s1_readline_valid = true;
            mp_s1_readline_way   = mp_s1_way;
        }
    }

    bool wrl_bank_conflict = mp_s1_readline_valid && bda_write_valid_reg_ &&
                             ((bda_write_mask_reg_ & mp_s1_readline_rmask) != 0);
    bool bda_readline_ready = !wrl_bank_conflict;

    std::array<std::array<bool, 3>, 3> rr_conflict{};
    std::array<bool, 3> has_rr_conflict{};
    for (int x = 0; x < 3; ++x) {
        for (int y = 0; y < 3; ++y) {
            if (x != y) {
                rr_conflict[x][y] = bda_read[x].valid && bda_read[y].valid &&
                                    ((bda_read[x].bank_mask & bda_read[y].bank_mask) != 0) &&
                                    (bda_read[x].set != bda_read[y].set);
                if (rr_conflict[x][y]) has_rr_conflict[x] = true;
            }
        }
    }

    int oldest_port = -1;
    LqPtr120 oldest_lq{};
    for (int i = 0; i < 3; ++i) {
        if (has_rr_conflict[i]) {
            if (oldest_port < 0 || (oldest_lq > bda_read[i].lqIdx)) {
                oldest_port = i;
                oldest_lq   = bda_read[i].lqIdx;
            }
        }
    }

    std::array<bool, 3> rr_conflict_oldest{};
    std::array<bool, 3> rrl_conflict{};
    std::array<bool, 3> wr_conflict{};
    for (int i = 0; i < 3; ++i) {
        rr_conflict_oldest[i] = has_rr_conflict[i] && (i != oldest_port);
        bool judge = bda_read[i].valid &&
                     ((mp_s1_readline_rmask & bda_read[i].bank_mask) != 0) &&
                     (bda_read[i].set != mp_s1_readline_set);
        rrl_conflict[i] = judge && mp_s1_readline_valid;
        wr_conflict[i]  = bda_read[i].valid && bda_write_valid_reg_ &&
                          ((bda_write_mask_reg_ & bda_read[i].bank_mask) != 0);

        bool earlier_rr = false;
        for (int j = 0; j < i; ++j) if (rr_conflict[j][i]) earlier_rr = true;
        io.load[i].s1_disable_fast_wakeup = wr_conflict[i] || rrl_conflict[i] || earlier_rr;
        io.load[i].s1_bank_conflict = wr_conflict[i] || rrl_conflict[i] || rr_conflict_oldest[i];
    }

    // 4. WritebackQueue Conflict Check & MainPipe S3
    auto wbqConflictsAddr = [&](uint64_t blk_addr) -> bool {
        for (unsigned e = 0; e < NWbq; ++e) {
            if (wbq_[e].state != 0 && wbq_[e].addr == blk_addr) return true;
        }
        return false;
    };

    bool wbq_has_free = false;
    int  wbq_free_idx = -1;
    for (unsigned e = 0; e < NWbq; ++e) {
        if (wbq_[e].state == 0) { wbq_has_free = true; wbq_free_idx = static_cast<int>(e); break; }
    }

    bool mp_s3_fire = false;
    mp_s3_fire_next_ = false;
    bool mp_s3_data_write_valid = false;
    uint32_t mp_s3_data_write_bmask = 0;
    bool mp_meta_write_valid = false;
    uint8_t mp_meta_write_idx = 0;
    uint8_t mp_meta_write_way_en = 0;
    uint8_t mp_meta_write_coh = COH_NOTHING;
    std::array<uint8_t, 64> mp_s3_data_write_line{};
    WbqEntry wbq_enq_entry{};

    bda_write_valid_next_ = false;
    release_valid_reg_next_ = false;
    release_paddr_reg_next_ = release_paddr_reg_;
    amo_resp_reg_valid_next_ = false;
    amo_resp_reg_bits_next_  = amo_resp_reg_bits_;
    invalid_resv_set_reg_next_ = false;

    mp_s3_sc_fail_comb_  = false;
    mp_s3_cas_fail_comb_ = false;

    if (mp_s3_.valid) {
        const bool s3_is_amo   = mp_s3_.req.isAMO && !mp_s3_.req.probe;
        const bool s3_is_lr    = s3_is_amo && (mp_s3_.req.cmd == MemOpCmd::M_XLR);
        const bool s3_is_sc    = s3_is_amo && (mp_s3_.req.cmd == MemOpCmd::M_XSC);
        const bool s3_is_cas   = s3_is_amo && isAmoCasCmd(mp_s3_.req.cmd);
        const bool s3_can_amo  = (mp_s3_.req.miss && s3_is_amo) || (s3_is_amo && mp_s3_.s2_hit);
        const bool lrsc_match  = lrsc_locked && (lrsc_addr_ == getBlockAddr(mp_s3_.req.addr));
        const bool s3_sc_fail  = s3_is_sc && (!lrsc_match || !mp_s3_.s2_hit);

        const uint8_t amo_off = (mp_s3_.req.word_idx & 7U) * 8U;
        const uint64_t amo_old_lo = readU64LE(&mp_s3_.merged_line[amo_off]);
        const uint64_t amo_old_hi = (amo_off + 8 < 64) ? readU64LE(&mp_s3_.merged_line[amo_off + 8]) : 0ULL;

        bool s3_cas_fail = false;
        if (s3_is_cas) {
            for (int b = 0; b < 16; ++b) {
                if (mp_s3_.req.amo_mask & (1U << b)) {
                    uint8_t cur_b = (amo_off + b < 64) ? mp_s3_.merged_line[amo_off + b] : 0U;
                    uint8_t cmp_b = (b < 8)
                        ? static_cast<uint8_t>((mp_s3_.req.amo_cmp >> (8 * b)) & 0xFFULL)
                        : static_cast<uint8_t>((mp_s3_.req.amo_cmp_hi >> (8 * (b - 8))) & 0xFFULL);
                    if (cur_b != cmp_b) s3_cas_fail = true;
                }
            }
        }
        mp_s3_sc_fail_comb_  = s3_sc_fail;
        mp_s3_cas_fail_comb_ = s3_cas_fail;

        // MainPipe.scala:708-714: update lrsc_count on s3_valid && (s3_lr || s3_sc)
        if (s3_is_lr || s3_is_sc) {
            if (s3_can_amo && s3_is_lr) {
                lrsc_count_next_ = LRSCCycles - 1;
                lrsc_addr_next_  = getBlockAddr(mp_s3_.req.addr);
            } else {
                lrsc_count_next_ = 0;
            }
        }

        const bool amo_wait_alu = s3_is_amo && !s3_is_lr && !s3_is_sc && !s3_is_cas &&
                                  isAmoArithOrSwapCmd(mp_s3_.req.cmd);

        bool do_amoalu = amo_wait_alu && !mp_s3_.s_amoalu;
        if (do_amoalu) {
            uint64_t res = execAmoAlu64(static_cast<uint8_t>(mp_s3_.req.amo_mask & 0xFFU),
                                        mp_s3_.req.cmd, amo_old_lo, mp_s3_.req.amo_data);
            auto line = mp_s3_.merged_line;
            for (int b = 0; b < 8; ++b) {
                if (mp_s3_.req.amo_mask & (1U << b)) {
                    line[amo_off + b] = static_cast<uint8_t>((res >> (8 * b)) & 0xFFU);
                }
            }
            mp_s3_next_.amo_line_reg = line;
            mp_s3_next_.s_amoalu     = true;
        }

        bool miss_wb  = mp_s3_.req.miss && mp_s3_.need_replacement && (mp_s3_.coh != COH_NOTHING);
        bool probe_wb = mp_s3_.req.probe;
        bool repl_wb  = mp_s3_.req.replace && (mp_s3_.coh != COH_NOTHING);
        bool need_wb  = miss_wb || probe_wb || repl_wb;

        uint64_t wb_addr = probe_wb ? getBlockAddr(mp_s3_.req.addr)
                                    : ((mp_s3_.evict_tag << 12) | (mp_s3_.req.vaddr & 0xFC0ULL));
        // MainPipe.scala:830-842 & WritebackQueue.scala:382-385:
        // io.wb.ready is driven by free entry availability & address conflict check unconditionally;
        // s3_miss_can_go and s3_probe_can_go gate on io.wb.ready even when need_wb is false.
        bool io_wb_ready = wbq_has_free && !wbqConflictsAddr(wb_addr);

        bool s3_can_go = false;
        if (mp_s3_.req.probe) {
            s3_can_go = io_wb_ready;
        } else if (mp_s3_.req.miss) {
            s3_can_go = io_wb_ready && (!amo_wait_alu || mp_s3_.s_amoalu);
        } else if (mp_s3_.req.replace) {
            s3_can_go = (mp_s3_.coh == COH_NOTHING) || io_wb_ready;
        } else if (mp_s3_.req.isStore) {
            s3_can_go = true;
        } else if (mp_s3_.req.isAMO) {
            s3_can_go = s3_sc_fail || (!amo_wait_alu || mp_s3_.s_amoalu);
        } else if (mp_s3_.req.isPrefetch) {
            s3_can_go = true;
        }

        if (s3_can_go) {
            mp_s3_fire = true;
            mp_s3_fire_next_ = true;
            mp_s3_next_.valid    = false;
            mp_s3_next_.s_amoalu = false;

            uint8_t set_idx = getIdx(mp_s3_.req.vaddr);
            // MainPipe.scala:645-668, 864-876, 1005-1008: io.meta_write (L1CohMetaArray s0_way_wen)
            if (!mp_s3_.req.replace) {
                mp_meta_write_idx    = set_idx;
                mp_meta_write_way_en = mp_s3_.way_en;
                if (mp_s3_.req.miss) {
                    mp_meta_write_valid = true;
                    mp_meta_write_coh   = cohOnGrant(mp_s3_.req.cmd, mp_s3_.grant_param);
                } else if (mp_s3_.req.probe && mp_s3_.tag_match) {
                    uint8_t prb_coh = cohOnProbe(mp_s3_.coh, mp_s3_.req.probe_param).next_coh;
                    if (mp_s3_.coh != prb_coh) {
                        mp_meta_write_valid = true;
                        mp_meta_write_coh   = prb_coh;
                    }
                } else if (mp_s3_.req.isStore && !mp_s3_.req.probe && !mp_s3_.req.miss) {
                    if (mp_s3_.coh != mp_s3_.new_hit_coh) {
                        mp_meta_write_valid = true;
                        mp_meta_write_coh   = mp_s3_.new_hit_coh;
                    }
                } else if (mp_s3_.req.isAMO && !mp_s3_.req.probe && !mp_s3_.req.miss && !s3_sc_fail) {
                    if (mp_s3_.coh != mp_s3_.new_hit_coh) {
                        mp_meta_write_valid = true;
                        mp_meta_write_coh   = mp_s3_.new_hit_coh;
                    }
                }
            }

            auto buildScCasLine = [&]() {
                auto line = mp_s3_.merged_line;
                if ((s3_is_sc && !s3_sc_fail) || (s3_is_cas && !s3_cas_fail)) {
                    for (int b = 0; b < 16 && (amo_off + b) < 64; ++b) {
                        if (mp_s3_.req.amo_mask & (1U << b)) {
                            uint8_t wbyte = (b < 8)
                                ? static_cast<uint8_t>((mp_s3_.req.amo_data >> (8 * b)) & 0xFFULL)
                                : static_cast<uint8_t>((mp_s3_.req.amo_data_hi >> (8 * (b - 8))) & 0xFFULL);
                            line[amo_off + b] = wbyte;
                        }
                    }
                }
                return line;
            };

            if (mp_s3_.req.miss) {
                mp_s3_data_write_valid = true;
                mp_s3_data_write_bmask = 0xFFFFFFFFU;
                mp_s3_data_write_line  = amo_wait_alu ? mp_s3_.amo_line_reg : buildScCasLine();
            } else if (mp_s3_.req.isStore) {
                mp_s3_data_write_valid = true;
                mp_s3_data_write_bmask = byteMask64ToBankMask32(mp_s3_.req.store_mask);
                mp_s3_data_write_line  = mp_s3_.merged_line;
            } else if (s3_is_amo && !s3_is_lr && !s3_sc_fail && !s3_cas_fail) {
                mp_s3_data_write_valid = true;
                mp_s3_data_write_bmask = (mp_s3_.req.cmd == MemOpCmd::M_XA_CASQ)
                    ? (0xFFU << (((mp_s3_.req.word_idx >> 1) & 3U) * 8U))
                    : (0xFU << ((mp_s3_.req.word_idx & 7U) * 4U));
                mp_s3_data_write_line  = amo_wait_alu ? mp_s3_.amo_line_reg : buildScCasLine();
            }

            if (mp_s3_data_write_valid) {
                bda_write_valid_next_  = true;
                bda_write_mask_next_   = mp_s3_data_write_bmask;
                bda_write_set_next_    = set_idx;
                bda_write_way_en_next_ = mp_s3_.way_en;
                bda_write_data_next_   = mp_s3_data_write_line;
            }

            if (s3_is_amo) {
                amo_resp_reg_valid_next_        = true;
                amo_resp_reg_bits_next_         = {};
                amo_resp_reg_bits_next_.data    = s3_is_sc ? (s3_sc_fail ? 1ULL : 0ULL) : amo_old_lo;
                amo_resp_reg_bits_next_.data_hi = s3_is_sc ? 0ULL : amo_old_hi;
                amo_resp_reg_bits_next_.id      = lrsc_locked ? 1U : 0U;
                amo_resp_reg_bits_next_.miss    = false;
                amo_resp_reg_bits_next_.error   = false;
                amo_resp_reg_bits_next_.replay  = false;
                amo_resp_reg_bits_next_.isAMO   = true;
                if (mp_s3_.req.miss) {
                    mshrs_next_[mp_s3_.req.miss_id & 0xFU].w_mainpipe_resp = true;
                }
            }



            if (need_wb && wbq_free_idx >= 0) {
                wbq_enq_entry.state = 1;
                wbq_enq_entry.s_data_override = false;
                wbq_enq_entry.addr  = wb_addr;
                wbq_enq_entry.vaddr = mp_s3_.req.vaddr;
                if (probe_wb) {
                    CohTransition tr = mp_s3_.tag_match
                        ? cohOnProbe(mp_s3_.coh, mp_s3_.req.probe_param)
                        : CohTransition{true, TLPerm::NtoN, COH_NOTHING, false};
                    wbq_enq_entry.voluntary = false;
                    wbq_enq_entry.param     = tr.param;
                    wbq_enq_entry.hasData   = (mp_s3_.tag_match && mp_s3_.req.probe_need_data) || (mp_s3_.coh == COH_DIRTY);
                    wbq_enq_entry.dirty     = (mp_s3_.coh == COH_DIRTY);
                } else {
                    CohTransition tr = cohOnEvict(mp_s3_.coh);
                    wbq_enq_entry.voluntary = true;
                    wbq_enq_entry.param     = tr.param;
                    wbq_enq_entry.hasData   = (mp_s3_.coh == COH_DIRTY);
                    wbq_enq_entry.dirty     = (mp_s3_.coh == COH_DIRTY);
                }
                wbq_enq_entry.remain = wbq_enq_entry.hasData ? 0x3U : 0x1U;
                wbq_req_data_reg_next_ = mp_s3_.old_line;
                wbq_next_[wbq_free_idx] = wbq_enq_entry;

                release_valid_reg_next_ = true;
                release_paddr_reg_next_ = wb_addr;
                if (lrsc_locked && wb_addr == lrsc_addr_) {
                    invalid_resv_set_reg_next_ = true;
                }
            }
        }
    }

    bool s3_store_hit_fire = mp_s3_fire && mp_s3_.req.isStore && !mp_s3_.req.miss && !mp_s3_.req.probe;
    io.store_main_pipe_hit_resp_valid = s3_store_hit_fire || mshr_handled_store_miss_s3_;
    io.store_main_pipe_hit_resp_id    = mshr_handled_store_miss_s3_ ? mshr_handled_store_id_s3_ : mp_s3_.req.id;

    // 5. MissQueue Query Ports (0 = MainPipe S2, 1..3 = LoadPipe S2 0..2)
    std::array<MissQueryReq, 4> mq_queries{};
    std::array<bool, 4> wbq_block_miss{};

    if (mp_s2_.valid && mp_s2_.can_go_to_mq) {
        auto &q = mq_queries[0];
        q.valid        = true;
        q.source       = mp_s2_.req.source;
        q.isFromStore  = mp_s2_.req.isStore;
        q.isFromAMO    = mp_s2_.req.isAMO;
        q.isFromPrefetch = mp_s2_.req.isPrefetch;
        q.pf_source    = mp_s2_.req.pf_source;
        q.cmd          = mp_s2_.req.cmd;
        q.addr         = getBlockAddr(mp_s2_.req.addr);
        q.vaddr        = mp_s2_.req.vaddr;
        q.req_coh      = mp_s2_.hit_coh;
        q.isBtoT       = mp_s2_.tag_match && !mp_s2_.has_permission && (mp_s2_.hit_coh == COH_BRANCH);
        q.occupy_way   = mp_s2_.way_en;
        q.full_overwrite = mp_s2_.req.isStore && (mp_s2_.req.store_mask == ~0ULL);
        q.word_idx     = mp_s2_.req.word_idx;
        q.amo_data     = mp_s2_.req.amo_data;
        q.amo_data_hi  = mp_s2_.req.amo_data_hi;
        q.amo_mask     = mp_s2_.req.amo_mask;
        q.amo_cmp      = mp_s2_.req.amo_cmp;
        q.amo_cmp_hi   = mp_s2_.req.amo_cmp_hi;
        q.id           = mp_s2_.req.id;
        q.store_data   = mp_s2_.req.store_data;
        q.store_mask   = mp_s2_.req.store_mask;
        q.cancel       = false;
        wbq_block_miss[0] = wbqConflictsAddr(q.addr);
    }

    for (int w = 0; w < 3; ++w) {
        if (lp_s2_[w].valid && !lp_s2_[w].real_hit) {
            auto &q = mq_queries[w + 1];
            q.valid        = true;
            q.source       = lp_s2_[w].req.instrtype;
            q.isFromLoad   = (lp_s2_[w].req.instrtype == LOAD_SOURCE);
            q.isFromPrefetch = (lp_s2_[w].req.instrtype == DCACHE_PREFETCH_SOURCE);
            q.cmd          = lp_s2_[w].req.cmd;
            q.addr         = getBlockAddr(lp_s2_[w].paddr);
            q.vaddr        = lp_s2_[w].req.vaddr;
            q.req_coh      = lp_s2_[w].hit_coh;
            q.cancel       = io.load[w].s2_kill;
            wbq_block_miss[w + 1] = wbqConflictsAddr(q.addr);
        }
    }

    struct MQResp {
        bool    ready   = false;
        bool    handled = false;
        bool    merged  = false;
        uint8_t id      = 0;
    };
    if (mp_s3_.valid && mp_s3_.refill_resp_pulse) {
        mshrs_next_[mp_s3_.req.miss_id & 0xFU].w_refill_resp = true;
    }

    std::array<MQResp, 4> mq_resp{};

    // 1:1 MissQueue primary_ready, free_entry_list, entry_valid, and primary_fire (MissQueue.scala:620-628, 910-917, 1297-1350, 1731-1738)
    bool q0_pf = mq_queries[0].valid && mq_queries[0].isFromPrefetch;
    std::array<bool, NMshr> primary_ready{};
    for (unsigned e = 0; e < NMshr; ++e) {
        if (e >= (NMshr - NMaxPrefetch)) {
            primary_ready[e] = !mshrs_[e].valid && !mq_primary_fire_prev_[e];
        } else {
            primary_ready[e] = !mshrs_[e].valid && !q0_pf && !mq_primary_fire_prev_[e];
        }
    }
    io.mshrFull = true;
    for (unsigned e = 0; e < NMshr; ++e) {
        if (primary_ready[e]) io.mshrFull = false;
    }

    bool any_mq_fire_cand   = false;
    bool any_mq_accept_cand = false;
    for (int i = 0; i < 4; ++i) {
        if (mq_queries[i].valid && !mq_queries[i].cancel) {
            any_mq_accept_cand = true;
            if (!wbq_block_miss[i]) any_mq_fire_cand = true;
        }
    }

    std::array<uint8_t, NMshr> free_list{};
    unsigned free_cnt = 0;
    unsigned former_rdy_cnt = 0;
    bool any_handled_by_entry = false;
    for (unsigned e = 0; e < NMshr; ++e) {
        bool entry_valid = (former_rdy_cnt < 4);
        if (primary_ready[e]) {
            free_list[free_cnt++] = static_cast<uint8_t>(e);
            ++former_rdy_cnt;
            if (any_mq_accept_cand) any_handled_by_entry = true;
        }
        mq_primary_fire_prev_next_[e] = entry_valid && primary_ready[e] && any_mq_fire_cand;
    }

    // 1:1 secondary_ready_vec & block_match_entry (MissQueue.scala:868-881, 921-925, 642-648)
    std::array<std::array<bool, NMshr>, 4> secondary_ready_vec{};
    std::array<bool, 4> block_match_entry{};
    for (int i = 0; i < 4; ++i) {
        const auto &q = mq_queries[i];
        for (unsigned e = 0; e < NMshr; ++e) {
            if (!mshrs_[e].valid) continue;
            bool blk_m   = (mshrs_[e].req.addr == q.addr);
            bool alias_m = (getAlias(mshrs_[e].req.vaddr) == getAlias(q.vaddr));
            if (blk_m) block_match_entry[i] = true;

            bool mp_refill_resp_e = mp_s3_.valid && mp_s3_.refill_resp_pulse &&
                                    ((mp_s3_.req.miss_id & 0xFU) == e);
            bool before_refill_merge = (!mshrs_[e].w_grantfirst && q.isFromLoad) ||
                                       (!mp_refill_resp_e && !mshrs_[e].w_refill_resp &&
                                        q.isFromStore && mshrs_[e].alloc_is_store);
            // MissQueue.scala:1728-1734 -> MissQueue.sv:12660-18416:
            // e.io.miss_req_pipe_reg := DontCare only explicitly zeroes .merge and .alloc,
            // leaving the r=0 fallback of .cancel wired directly to parallel_pipe_regs_0_cancel.
            bool pipe_cancel_e = mq_pipe_regs_[0].cancel;
            for (int r = 1; r < 4; ++r) {
                if ((mq_pipe_regs_[r].alloc || mq_pipe_regs_[r].merge) && mq_pipe_regs_[r].mshr_id == e) {
                    pipe_cancel_e = mq_pipe_regs_[r].cancel;
                }
            }
            bool sec_rdy = blk_m && alias_m && before_refill_merge && !pipe_cancel_e;
            secondary_ready_vec[i][e] = sec_rdy;
            if (sec_rdy && q.valid && !q.cancel) any_handled_by_entry = true;
        }
    }

    // 1:1 addr_conflicts, req_reject_vec, pipe_reg match/merge (MissQueue.scala:1352-1406)
    std::array<std::array<bool, 4>, 4> addr_conflicts{};
    std::array<bool, 4> req_reject_vec{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            addr_conflicts[i][j] = mq_queries[j].valid && mq_queries[i].valid && (j != i) &&
                                   (mq_queries[i].addr == mq_queries[j].addr) &&
                                   (getAlias(mq_queries[i].vaddr) == getAlias(mq_queries[j].vaddr));
            if (j < i && mq_queries[j].valid && mq_queries[i].valid &&
                (mq_queries[i].addr == mq_queries[j].addr) &&
                (getAlias(mq_queries[i].vaddr) != getAlias(mq_queries[j].vaddr))) {
                req_reject_vec[i] = true;
            }
        }
    }

    std::array<bool, 4> can_merge_from_pipe{};
    std::array<uint8_t, 4> can_merge_from_pipe_mshr{};
    std::array<bool, 4> match_from_pipe{};
    for (int i = 0; i < 4; ++i) {
        const auto &q = mq_queries[i];
        for (int j = 3; j >= 0; --j) {
            const auto &pr = mq_pipe_regs_[j];
            bool blk_m   = (pr.req.addr == q.addr);
            bool alias_m = (getAlias(pr.req.vaddr) == getAlias(q.vaddr));
            bool m_ld    = (pr.req.isFromLoad || pr.req.isFromStore || pr.req.isFromPrefetch) && q.isFromLoad;
            bool m_st    = (pr.req.isFromLoad || pr.req.isFromPrefetch) && q.isFromStore;
            bool pr_merge_req = pr.alloc && blk_m && alias_m && (m_ld || m_st);
            if (pr_merge_req && !pr.cancel) {
                can_merge_from_pipe[i]      = true;
                can_merge_from_pipe_mshr[i] = pr.mshr_id;
            }
            if (pr.alloc && !pr.cancel && blk_m) {
                match_from_pipe[i] = true;
            }
        }
    }

    std::array<bool, 4> can_allocate_vec{};
    std::array<bool, 4> can_merge_vec{};
    for (int i = 0; i < 4; ++i) {
        can_allocate_vec[i] = (free_cnt != 0) && !req_reject_vec[i] &&
                              !block_match_entry[i] && !match_from_pipe[i];
        bool merge_entry = false;
        for (unsigned e = 0; e < NMshr; ++e) if (secondary_ready_vec[i][e]) merge_entry = true;
        can_merge_vec[i] = merge_entry || can_merge_from_pipe[i];
    }

    // 1:1 compress_group, needs_allocate, alloc_order, strategy, target_mshr (MissQueue.scala:1410-1619)
    std::array<uint8_t, 4> compress_group{0, 1, 2, 3};
    std::array<bool, 4> has_addr_conflict{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) if (addr_conflicts[i][j]) has_addr_conflict[i] = true;
        if (mq_queries[i].valid && has_addr_conflict[i]) {
            uint8_t cg = static_cast<uint8_t>(i);
            for (int j = i - 1; j >= 0; --j) {
                if (addr_conflicts[i][j]) cg = static_cast<uint8_t>(j);
            }
            compress_group[i] = cg;
        }
    }

    std::array<bool, 4> needs_allocate{};
    for (int i = 0; i < 4; ++i) {
        if (mq_queries[i].valid) {
            if (has_addr_conflict[i]) {
                needs_allocate[i] = can_allocate_vec[i] && (compress_group[i] == i);
            } else if (can_allocate_vec[i]) {
                needs_allocate[i] = true;
            }
        }
    }
    std::array<unsigned, 4> alloc_order{};
    for (int i = 1; i < 4; ++i) {
        alloc_order[i] = alloc_order[i - 1] + (needs_allocate[i - 1] ? 1U : 0U);
    }

    std::array<uint8_t, 4> strategy{};
    std::array<uint8_t, 4> target_mshr{};
    std::array<bool, 4> analysis_valid{};
    for (int i = 0; i < 4; ++i) {
        if (!mq_queries[i].valid) continue;
        uint8_t merge_target_id = 0;
        for (int e = static_cast<int>(NMshr) - 1; e >= 0; --e) {
            if (secondary_ready_vec[i][e]) merge_target_id = static_cast<uint8_t>(e);
            else if (can_merge_from_pipe[i]) merge_target_id = can_merge_from_pipe_mshr[i];
        }
        if (has_addr_conflict[i]) {
            strategy[i] = 4U;
            target_mshr[i] = 0;
            if (can_merge_vec[i]) {
                strategy[i] = 6U;
                target_mshr[i] = merge_target_id;
            } else if (can_allocate_vec[i]) {
                if (alloc_order[i] < free_cnt) {
                    strategy[i] = 5U;
                    target_mshr[i] = free_list[alloc_order[i]];
                }
            }
            analysis_valid[i] = (compress_group[i] == i);
        } else if (can_merge_vec[i]) {
            strategy[i] = 2U;
            analysis_valid[i] = true;
            target_mshr[i] = merge_target_id;
        } else if (can_allocate_vec[i]) {
            if (alloc_order[i] < free_cnt) {
                strategy[i] = 1U;
                analysis_valid[i] = true;
                target_mshr[i] = free_list[alloc_order[i]];
            }
        }
    }

    for (int i = 0; i < 4; ++i) {
        bool has_compress = (strategy[i] & 4U) != 0;
        bool has_merge    = (strategy[i] & 2U) != 0;
        bool has_alloc    = (strategy[i] & 1U) != 0;
        uint8_t tg        = compress_group[i];
        bool compress_rdy = has_compress && ((tg == i) ? (has_merge || has_alloc) : ((strategy[tg] & 3U) != 0));
        bool merge_rdy    = has_merge && !has_compress && analysis_valid[i];
        bool alloc_rdy    = has_alloc && !has_compress && !has_merge && analysis_valid[i];
        bool q_ready      = (compress_rdy || merge_rdy || alloc_rdy) &&
                            !(wbq_block_miss[i] || wbq_block_miss[tg] || mq_queries[tg].cancel);
        bool q_fire       = mq_queries[i].valid && q_ready;

        if (mq_queries[i].valid) {
            mq_pipe_regs_next_[i].req     = mq_queries[i];
            mq_pipe_regs_next_[i].alloc   = has_alloc && (tg == i) && !mq_queries[i].cancel && !wbq_block_miss[i];
            mq_pipe_regs_next_[i].merge   = has_merge && (tg == i) && !mq_queries[i].cancel && !wbq_block_miss[i];
            mq_pipe_regs_next_[i].mshr_id = target_mshr[i];
            mq_pipe_regs_next_[i].cancel  = wbq_block_miss[i];
        } else {
            mq_pipe_regs_next_[i] = {};
        }

        uint8_t actual_mshr = (tg == i) ? target_mshr[i] : target_mshr[tg];
        mq_resp[i].ready   = q_ready;
        mq_resp[i].id      = can_merge_from_pipe[i] ? can_merge_from_pipe_mshr[i] : actual_mshr;
        mq_resp[i].handled = (any_handled_by_entry || can_merge_from_pipe[i]) && q_fire;
        mq_resp[i].merged  = has_merge;
    }

    // 6. LoadPipe S2 Outputs & S0->S1->S2 Advancement
    for (int w = 0; w < 3; ++w) {
        auto &out = io.load[w];
        out.resp_valid       = lp_s2_[w].valid;
        out.resp_bits        = {};
        out.s2_hit           = false;
        out.s2_bank_conflict = lp_s2_[w].bank_conflict;
        out.s2_mq_nack       = false;
        out.s2_wpu_pred_fail = false;

        if (lp_s2_[w].valid) {
            bool real_miss = !lp_s2_[w].real_hit;
            bool handled   = mq_resp[w + 1].ready && mq_resp[w + 1].handled;
            bool mq_nack   = real_miss && (lp_s2_[w].nack_no_mshr || io.load[w].s2_kill || wbq_block_miss[w + 1] || !mq_resp[w + 1].ready);

            out.resp_bits.data_lo          = lp_s2_[w].data_lo;
            out.resp_bits.data_hi          = lp_s2_[w].data_hi;
            out.resp_bits.miss             = real_miss;
            out.resp_bits.mshr_id          = mq_resp[w + 1].id;
            out.resp_bits.meta_prefetch    = lp_s2_[w].hit_pf;
            out.resp_bits.handled          = handled;
            out.resp_bits.bank_conflict    = lp_s2_[w].bank_conflict;
            out.resp_bits.rr_bank_conflict = lp_s2_[w].rr_bank_conflict;
            out.resp_bits.replay           = (real_miss && !handled) || lp_s2_[w].bank_conflict || mq_nack;

            out.s2_hit     = !out.resp_bits.miss;
            out.s2_mq_nack = mq_nack;

            if (lp_s2_[w].real_hit && !io.load[w].s2_kill) {
                uint8_t way = 0;
                for (unsigned k = 0; k < NWays; ++k) if (lp_s2_[w].way_en & (1U << k)) way = static_cast<uint8_t>(k);
                const bool is_demand_ld = (lp_s2_[w].req.instrtype != DCACHE_PREFETCH_SOURCE);
                const bool is_from_l1pf = (lp_s2_[w].hit_pf > 1U) && (lp_s2_[w].hit_pf <= 5U);
                lp_s3_next_[w] = {true, lp_s2_[w].idx, way, is_demand_ld, is_demand_ld && is_from_l1pf};
            }
        }
    }

    for (int w = 0; w < 3; ++w) {
        if (lp_s1_[w].valid && !io.load[w].s1_kill) {
            auto &s2 = lp_s2_next_[w];
            s2.valid         = true;
            s2.req           = lp_s1_[w].req;
            s2.paddr         = io.load[w].s1_paddr_dup_dcache;
            s2.idx           = lp_s1_[w].idx;
            s2.way_en        = lp_s1_way_en[w];
            s2.tag_match     = lp_s1_tag_match[w];
            s2.hit_coh       = lp_s1_hit_coh[w];
            s2.hit_pf        = lp_s1_hit_pf[w];
            s2.real_hit      = lp_s1_real_hit[w];
            s2.bank_conflict = wr_conflict[w] || rrl_conflict[w] || rr_conflict_oldest[w];
            s2.rr_bank_conflict = rr_conflict_oldest[w];
            s2.nack_no_mshr  = false;
            s2.data_lo       = 0;
            s2.data_hi       = 0;
            if (lp_s1_way_en[w] != 0 && !s2.bank_conflict) {
                unsigned way = 0;
                for (unsigned k = 0; k < NWays; ++k) if (lp_s1_way_en[w] & (1U << k)) way = k;
                uint8_t vword_off = static_cast<uint8_t>(lp_s1_[w].req.vaddr & 0x30ULL);
                s2.data_lo = readU64LE(&sets_[lp_s1_[w].idx].data[way][vword_off]);
                s2.data_hi = readU64LE(&sets_[lp_s1_[w].idx].data[way][vword_off + 8]);
            }
        } else {
            lp_s2_next_[w] = {};
        }
    }

    for (int w = 0; w < 3; ++w) {
        io.load[w].req_ready = !tag_write_intend;
        bool s0_fire = io.load[w].req_valid && io.load[w].req_ready;
        if (s0_fire) {
            auto &s1 = lp_s1_next_[w];
            s1.valid = true;
            s1.req   = io.load[w].req_bits;
            if (s1.req.is128Req) s1.req.vaddr &= ~0xFULL;
            s1.idx   = getIdx(s1.req.vaddr);
            s1.tag_resp = sets_[s1.idx].tags;
            s1.coh_resp = sets_[s1.idx].coh;
            // AsynchronousMetaArray.scala:73-96: L1CohMetaArray s0_way_wen write-to-read bypass
            if (mp_meta_write_valid && s1.idx == mp_meta_write_idx) {
                for (unsigned way = 0; way < NWays; ++way) {
                    if ((mp_meta_write_way_en >> way) & 1U) {
                        s1.coh_resp[way] = mp_meta_write_coh;
                    }
                }
            }
            s1.pf_resp  = sets_[s1.idx].pf_src;
        } else {
            lp_s1_next_[w] = {};
        }
    }

    // 7. MainPipe S2 -> S3, S1 -> S2, and S0 Arbitration
    bool mp_s3_ready = !mp_s3_.valid || mp_s3_fire;
    bool mp_s2_fire  = false;
    mshr_handled_store_miss_s3_next_ = false;
    mshr_handled_store_id_s3_next_   = mshr_handled_store_id_s3_;
    store_replay_reg_valid_next_     = false;
    store_replay_reg_id_next_        = store_replay_reg_id_;
    mp_s2_no_data_waited_next_       = mp_s2_no_data_waited_reg_;

    if (mp_s2_.valid) {
        bool s2_sc   = (mp_s2_.req.cmd == MemOpCmd::M_XSC) && !mp_s2_.req.probe && !mp_s2_.req.miss;
        bool s2_hit  = mp_s2_.tag_match && mp_s2_.has_permission;
        bool refill_valid = mp_s2_.req.miss && mshrs_[mp_s2_.req.miss_id & 0xFU].valid &&
                            mshrs_[mp_s2_.req.miss_id & 0xFU].w_grantlast;
        bool s2_miss_no_data          = mp_s2_.req.miss && !refill_valid;
        bool s2_can_go_to_mq_no_data  = s2_miss_no_data && mp_s2_no_data_waited_reg_;
        mp_s2_no_data_waited_next_    = s2_miss_no_data && !s2_can_go_to_mq_no_data;
        bool s2_replace_block = false;
        if (mp_s2_.need_eviction) {
            uint64_t ev_blk = (mp_s2_.tag << 12) | (mp_s2_.req.vaddr & 0xFC0ULL);
            uint8_t ev_alias = static_cast<uint8_t>((mp_s2_.req.vaddr >> 12) & 0x3ULL);
            for (unsigned k = 0; k < NMshr; ++k) {
                if (mshrs_[k].valid && getBlockAddr(mshrs_[k].req.addr) == ev_blk &&
                    static_cast<uint8_t>((mshrs_[k].req.vaddr >> 12) & 0x3ULL) == ev_alias) {
                    s2_replace_block = true;
                }
            }
            for (unsigned r = 0; r < 4; ++r) {
                const auto &pr = mq_pipe_regs_[r];
                if ((pr.alloc || pr.merge) && !pr.cancel && getBlockAddr(pr.req.addr) == ev_blk &&
                    static_cast<uint8_t>((pr.req.vaddr >> 12) & 0x3ULL) == ev_alias) {
                    s2_replace_block = true;
                }
            }
        }

        bool can_go_s3 = mp_s3_ready && (
            s2_sc || mp_s2_.req.replace || mp_s2_.req.probe ||
            (mp_s2_.req.miss ? (refill_valid && !s2_replace_block)
                             : ((mp_s2_.req.isStore || mp_s2_.req.isAMO || mp_s2_.req.isPrefetch) && s2_hit))
        );

        if (can_go_s3) {
            mp_s2_fire = true;
            mp_s2_next_.valid = false;
            if (mp_s2_.req.miss) {
                sms_agt_evict_valid_next_ = true;
                sms_agt_evict_vaddr_next_ = (((mp_s2_.repl_tag & 0xFFFFFFFFFULL) >> 2) << 16) |
                                            (((mp_s2_.req.vaddr >> 12) & 0x3ULL) << 14);
            }

            auto &s3 = mp_s3_next_;
            s3 = {};
            s3.valid            = true;
            s3.req              = mp_s2_.req;
            s3.tag_match        = mp_s2_.tag_match;
            s3.s2_hit           = s2_hit;
            s3.way_en           = mp_s2_.way_en;
            s3.way              = mp_s2_.way;
            s3.evict_tag        = mp_s2_.tag;
            s3.coh              = mp_s2_.coh;
            s3.new_hit_coh      = mp_s2_.new_hit_coh;
            s3.need_replacement  = mp_s2_.need_replacement;
            s3.refill_resp_pulse = mp_s2_.req.miss;
            s3.plru_touch_pulse  = !mp_s2_.req.probe &&
                                   (mp_s2_.req.miss || ((mp_s2_.req.isAMO || mp_s2_.req.isStore) && s2_hit));
            s3.old_line         = mp_s2_.readline_data;

            if (mp_s2_.req.miss) {
                const auto &me = mshrs_[mp_s2_.req.miss_id & 0xFU];
                s3.grant_param = me.grant_param;
                s3.merged_line = me.refill_and_store_data;
            } else if (mp_s2_.req.isStore) {
                s3.merged_line = sets_[getIdx(mp_s2_.req.vaddr)].data[mp_s2_.way];
                for (int b = 0; b < 64; ++b) {
                    if (mp_s2_.req.store_mask & (1ULL << b)) {
                        s3.merged_line[b] = mp_s2_.req.store_data[b];
                    }
                }
            } else {
                s3.merged_line = mp_s2_.readline_data;
            }

            if (mp_s2_.req.isAMO && !mp_s2_.req.probe) {
                uint8_t off = (mp_s2_.req.word_idx & 7U) * 8U;
                s3.amo_old_lo = readU64LE(&s3.merged_line[off]);
                s3.amo_old_hi = (off + 8 < 64) ? readU64LE(&s3.merged_line[off + 8]) : 0;
            }
        } else if (mp_s2_.req.miss && (s2_replace_block || s2_can_go_to_mq_no_data)) {
            mp_s2_fire = true;
            mp_s2_next_.valid = false;
            mshrs_next_[mp_s2_.req.miss_id & 0xFU].s_mainpipe_req = false;
        } else if (mp_s2_.can_go_to_mq) {
            mp_s2_fire = true;
            mp_s2_next_.valid = false;
            if (mq_resp[0].ready && !wbq_block_miss[0]) {
                if (mp_s2_.req.isStore) {
                    mshr_handled_store_miss_s3_next_ = true;
                    mshr_handled_store_id_s3_next_   = mp_s2_.req.id;
                }
            } else {
                if (mp_s2_.req.isStore) {
                    store_replay_reg_valid_next_ = true;
                    store_replay_reg_id_next_    = mp_s2_.req.id;
                } else if (mp_s2_.req.isAMO) {
                    amo_resp_reg_valid_next_       = true;
                    amo_resp_reg_bits_next_        = {};
                    amo_resp_reg_bits_next_.miss   = true;
                    amo_resp_reg_bits_next_.replay = true;
                    amo_resp_reg_bits_next_.isAMO  = true;
                    amo_resp_reg_bits_next_.id     = mp_s2_.req.id;
                }
            }
        }
    }

    bool mp_s2_ready = !mp_s2_.valid || mp_s2_fire;
    bool mp_s1_eff_need_data = mp_s1_.req.miss ? (mp_s1_repl_coh == COH_DIRTY) : mp_s1_.need_data;
    bool mp_s1_can_go = mp_s2_ready && (!mp_s1_eff_need_data || bda_readline_ready);
    bool mp_s1_fire   = mp_s1_.valid && mp_s1_can_go;

    if (mp_s1_fire) {
        mp_s1_next_.valid = false;
        auto &s2 = mp_s2_next_;
        s2 = {};
        s2.valid            = true;
        s2.req              = mp_s1_.req;
        s2.tag_match        = mp_s1_tag_match;
        s2.way_en           = mp_s1_way_en;
        s2.way              = mp_s1_way;
        s2.tag              = mp_s1_need_replacement ? mp_s1_repl_tag : mp_s1_hit_tag;
        s2.repl_tag         = mp_s1_repl_tag;
        s2.coh              = mp_s1_need_replacement ? mp_s1_repl_coh : mp_s1_hit_coh;
        s2.hit_coh          = mp_s1_hit_coh;
        s2.has_permission   = mp_s1_has_perm;
        s2.new_hit_coh      = mp_s1_new_hit_coh;
        s2.need_replacement = mp_s1_need_replacement;
        s2.need_eviction    = mp_s1_need_eviction;
        s2.need_data        = mp_s1_eff_need_data;
        s2.can_go_to_mq     = mp_s1_pregen_mq;
        if (mp_s1_eff_need_data) {
            s2.readline_data = sets_[mp_s1_readline_set].data[mp_s1_way];
        }
    }

    bool mp_s0_tag_ready = !tag_rst && !(mp_s3_fire && mp_s3_.req.miss);
    bool mp_s1_ready = (!mp_s1_.valid || mp_s1_fire) && mp_s0_tag_ready;
    bool probe_pipe_valid = probe_sel_valid_ && !resvset_probe_block_;
    int mq_mp_idx = -1;
    for (unsigned e = 0; e < NMshr; ++e) {
        if (mshrs_[e].valid && !mshrs_[e].s_mainpipe_req && (mshrs_[e].w_l2hint || mshrs_[e].w_grantlast)) {
            mq_mp_idx = static_cast<int>(e);
            break;
        }
    }

    auto isPlainPrefetch = [](const MainPipeReq &r) -> bool {
        return !r.replace && !r.probe && !r.miss && r.isPrefetch;
    };
    auto hasMainPipeSetConflict = [&](uint8_t cand_idx) -> bool {
        if (mp_s1_.valid && getIdx(mp_s1_.req.vaddr) == cand_idx && !isPlainPrefetch(mp_s1_.req)) return true;
        if (mp_s2_.valid && !mp_s2_.req.replace && getIdx(mp_s2_.req.vaddr) == cand_idx && !isPlainPrefetch(mp_s2_.req)) return true;
        if (mp_s3_.valid && !mp_s3_.req.replace && getIdx(mp_s3_.req.vaddr) == cand_idx && !isPlainPrefetch(mp_s3_.req)) return true;
        return false;
    };

    bool probe_s0_fire = false;
    io.store_req_ready = false;
    io.amo_req_ready   = false;
    io.pf_req_ready    = false;

    MainPipeReq s0_req{};
    bool s0_valid = false;

    if (probe_pipe_valid) {
        uint8_t idx = getIdx(probe_sel_bits_.vaddr);
        if (mp_s1_ready && !hasMainPipeSetConflict(idx)) {
            s0_valid = true;
            s0_req   = probe_sel_bits_;
            probe_s0_fire = true;
        }
    } else if (mq_mp_idx >= 0) {
        const auto &me = mshrs_[mq_mp_idx];
        uint8_t idx = getIdx(me.req.vaddr);
        if (mp_s1_ready && !hasMainPipeSetConflict(idx)) {
            s0_valid          = true;
            s0_req.miss       = true;
            s0_req.miss_id    = static_cast<uint8_t>(mq_mp_idx);
            s0_req.source     = me.req.source;
            s0_req.isStore    = me.req.isFromStore;
            s0_req.isAMO      = me.req.isFromAMO;
            s0_req.isPrefetch = me.req.isFromPrefetch;
            s0_req.cmd        = me.req.cmd;
            s0_req.vaddr      = me.req.vaddr;
            s0_req.addr       = me.req.addr;
            s0_req.word_idx   = me.req.word_idx;
            s0_req.amo_data   = me.req.amo_data;
            s0_req.amo_data_hi = me.req.amo_data_hi;
            s0_req.amo_mask   = me.req.amo_mask;
            s0_req.amo_cmp    = me.req.amo_cmp;
            s0_req.amo_cmp_hi = me.req.amo_cmp_hi;
            s0_req.id         = me.req.id;
            s0_req.pf_source  = me.req.pf_source;
            s0_req.access     = me.access;
            mshrs_next_[mq_mp_idx].s_mainpipe_req = true;
        }
    } else {
        uint64_t arb_vaddr = io.pf_req_valid
            ? io.pf_req_vaddr
            : (io.store_req_valid ? io.store_req_bits.vaddr : io.amo_req_bits.vaddr);
        uint8_t s0_idx = getIdx(arb_vaddr);
        bool s0_can_go = mp_s1_ready && !hasMainPipeSetConflict(s0_idx);
        io.pf_req_ready = s0_can_go;
        uint8_t st_idx = getIdx(io.store_req_bits.vaddr);
        io.store_req_ready = !io.pf_req_valid && mp_s1_ready && !hasMainPipeSetConflict(st_idx);
        io.amo_req_ready = !io.pf_req_valid && !io.store_req_valid && s0_can_go;

        if (io.pf_req_valid && io.pf_req_ready) {
            s0_valid          = true;
            s0_req.source     = DCACHE_PREFETCH_SOURCE;
            s0_req.isPrefetch = true;
            s0_req.cmd        = MemOpCmd::M_PFR;
            s0_req.vaddr      = io.pf_req_vaddr;
            s0_req.addr       = io.pf_req_paddr;
            s0_req.pf_source  = io.pf_req_source;
        } else if (!io.pf_req_valid && io.store_req_valid && io.store_req_ready) {
            s0_valid          = true;
            s0_req.source     = STORE_SOURCE;
            s0_req.isStore    = true;
            s0_req.cmd        = MemOpCmd::M_XWR;
            s0_req.vaddr      = io.store_req_bits.vaddr;
            s0_req.addr       = io.store_req_bits.addr;
            s0_req.store_data = io.store_req_bits.data;
            s0_req.store_mask = io.store_req_bits.mask;
            s0_req.id         = io.store_req_bits.id;
        } else if (!io.pf_req_valid && !io.store_req_valid && io.amo_req_valid && io.amo_req_ready) {
            s0_valid           = true;
            s0_req.source      = AMO_SOURCE;
            s0_req.isAMO       = true;
            s0_req.cmd         = io.amo_req_bits.cmd;
            s0_req.vaddr       = io.amo_req_bits.vaddr;
            s0_req.addr        = io.amo_req_bits.addr;
            s0_req.word_idx    = io.amo_req_bits.word_idx;
            s0_req.amo_data    = io.amo_req_bits.amo_data;
            s0_req.amo_data_hi = io.amo_req_bits.amo_data_hi;
            s0_req.amo_mask    = io.amo_req_bits.amo_mask;
            s0_req.amo_cmp     = io.amo_req_bits.amo_cmp;
            s0_req.amo_cmp_hi  = io.amo_req_bits.amo_cmp_hi;
        }
    }

    if (s0_valid) {
        uint8_t idx = getIdx(s0_req.vaddr);
        uint32_t bw = 0, bfw = 0;
        for (int b = 0; b < 32; ++b) {
            uint8_t m2 = static_cast<uint8_t>((s0_req.store_mask >> (2 * b)) & 0x3ULL);
            if (m2 != 0) bw |= (1U << b);
            if (m2 == 3) bfw |= (1U << b);
        }
        uint32_t st_rmask = bw & ~bfw;
        bool st_need_data = !s0_req.probe && s0_req.isStore && !s0_req.miss && (st_rmask != 0);
        bool amo_need_data = !s0_req.probe && s0_req.isAMO && !s0_req.miss;
        uint32_t amo_rmask = (s0_req.cmd == MemOpCmd::M_XA_CASQ)
            ? (0xFFU << (((s0_req.word_idx >> 1) & 3U) * 8U))
            : (0xFU << ((s0_req.word_idx & 7U) * 4U));
        mp_s1_next_.valid     = true;
        mp_s1_next_.first_s1  = true;
        mp_s1_next_.req       = s0_req;
        mp_s1_next_.need_data = st_need_data || s0_req.miss || s0_req.probe || s0_req.replace || amo_need_data;
        mp_s1_next_.rmask     = st_need_data ? st_rmask
                              : (amo_need_data ? amo_rmask
                              : ((s0_req.probe || s0_req.miss || s0_req.replace) ? 0xFFFFFFFFU : 0U));
        mp_s1_next_.tag_resp  = sets_[idx].tags;
        mp_s1_next_.coh_resp  = sets_[idx].coh;
        // AsynchronousMetaArray.scala:73-96: L1CohMetaArray s0_way_wen write-to-read bypass
        if (mp_meta_write_valid && idx == mp_meta_write_idx) {
            for (unsigned way = 0; way < NWays; ++way) {
                if ((mp_meta_write_way_en >> way) & 1U) {
                    mp_s1_next_.coh_resp[way] = mp_meta_write_coh;
                }
            }
        }
        mp_s1_next_.pf_resp   = sets_[idx].pf_src;
    }

    // 8. ProbeQueue
    int bus_b_ch = -1;
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (tl_buf_[ch].b.deqValid()) { bus_b_ch = static_cast<int>(ch); break; }
    }
    bool mq_probe_block = false;
    uint64_t probe_vaddr = 0;
    DCacheTLB probe_in{};
    if (bus_b_ch >= 0) {
        probe_in = tl_buf_[bus_b_ch].b.deqBits();
        uint64_t alias_frag = (probe_in.data[0] >> 1) & 0x3ULL;
        probe_vaddr = (alias_frag << 12) | (probe_in.address & 0xFFFULL);
        for (unsigned e = 0; e < NMshr; ++e) {
            if (mshrs_[e].valid && mshrs_[e].w_grantlast &&
                mshrs_[e].req.addr == getBlockAddr(probe_in.address) &&
                getAlias(mshrs_[e].req.vaddr) == getAlias(probe_vaddr)) {
                mq_probe_block = true;
            }
        }
    }

    int free_probe = -1;
    for (unsigned p = 0; p < NProbe; ++p) {
        if (probe_q_[p].state == 0) { free_probe = static_cast<int>(p); break; }
    }
    bool probe_enq_fire = (bus_b_ch >= 0) && !mq_probe_block && (free_probe >= 0);
    if (probe_enq_fire) {
        auto &pe = probe_q_next_[free_probe];
        pe.state    = 1;
        pe.source   = probe_in.source;
        pe.opcode   = probe_in.opcode;
        pe.param    = probe_in.param;
        pe.addr     = probe_in.address;
        pe.vaddr    = probe_vaddr;
        pe.needData = (probe_in.data[0] & 1ULL) != 0;
        pe.lrsc_blocked_reg = lrsc_locked && (getBlockAddr(probe_in.address) == lrsc_addr_);
    }

    if (probe_s0_fire) {
        probe_sel_valid_next_ = false;
        probe_q_next_[probe_sel_bits_.id & 7U].state = 0;
    }

    bool probe_arb_ready = !probe_sel_valid_ || probe_s0_fire;
    int  probe_arb_win   = -1;
    for (unsigned p = 0; p < NProbe; ++p) {
        if (probe_q_[p].state == 1 && !probe_q_[p].lrsc_blocked_reg) {
            probe_arb_win = static_cast<int>(p);
            break;
        }
    }
    bool probe_arb_fire = (probe_arb_win >= 0) && probe_arb_ready;
    if (probe_arb_fire) {
        const auto &pe = probe_q_[probe_arb_win];
        probe_q_next_[probe_arb_win].state = 2;
        MainPipeReq pr{};
        pr.probe           = true;
        pr.probe_param     = pe.param;
        pr.probe_need_data = pe.needData;
        pr.addr            = pe.addr;
        pr.vaddr           = pe.vaddr;
        pr.id              = static_cast<uint8_t>(probe_arb_win);
        probe_sel_valid_next_ = true;
        probe_sel_bits_next_  = pr;
    }

    bool update_resv_set = mp_s3_fire && mp_s3_.req.isAMO && (mp_s3_.req.cmd == MemOpCmd::M_XLR) && !mp_s3_.req.probe;
    uint64_t sel_probe_addr = probe_arb_fire ? probe_q_[probe_arb_win].addr : probe_sel_bits_.addr;
    bool sel_lrsc_blocked = lrsc_locked && (getBlockAddr(sel_probe_addr) == lrsc_addr_) &&
                            (probe_arb_fire || probe_sel_valid_);
    resvset_probe_block_next_ = update_resv_set || sel_lrsc_blocked;
    for (unsigned p = 0; p < NProbe; ++p) {
        if (probe_q_next_[p].state == 1) {
            probe_q_next_[p].lrsc_blocked_reg = lrsc_locked && (getBlockAddr(probe_q_next_[p].addr) == lrsc_addr_);
        }
    }

    // 9. MissQueue TileLink A (Acquire), E (GrantAck), D (Grant/GrantData), C (Release/ProbeAck)
    auto buildAcquireTLA = [&](const MissQueryReq &r, uint8_t mshr_id, bool full_ow, bool is_pf) -> DCacheTLA {
        DCacheTLA a{};
        auto tr = cohOnAccess(r.req_coh, r.cmd);
        a.opcode        = full_ow ? TLOpcodes::AcquirePerm : TLOpcodes::AcquireBlock;
        a.param         = tr.param;
        a.size          = 6;
        a.source        = mshr_id;
        a.address       = r.addr;
        a.user_alias    = getAlias(r.vaddr);
        a.user_vaddr    = (r.vaddr >> 6) & 0xFFFFFFFFFFFULL;
        a.user_needHint = l2_pf_store_only_reg_ ? r.isFromStore : true;
        if (is_pf) a.user_reqSource = MemReqSrc::L1DataPrefetch;
        else if (r.isFromStore) a.user_reqSource = MemReqSrc::CPUStoreData;
        else if (r.isFromLoad)  a.user_reqSource = MemReqSrc::CPULoadData;
        else if (r.isFromAMO)   a.user_reqSource = MemReqSrc::CPUAtomicData;
        else a.user_reqSource = MemReqSrc::L1DataPrefetch;
        a.mask = 0xFFFFFFFFU;
        return a;
    };

    std::array<bool, 4> pipe_reg_wait_store_merge{};
    for (int j = 0; j < 4; ++j) {
        if (mq_pipe_regs_[j].alloc && !mq_pipe_regs_[j].cancel) {
            for (int i = 0; i < 4; ++i) {
                if (mq_queries[i].valid && mq_queries[i].isFromStore &&
                    mq_queries[i].addr == mq_pipe_regs_[j].req.addr &&
                    getAlias(mq_queries[i].vaddr) == getAlias(mq_pipe_regs_[j].req.vaddr)) {
                    pipe_reg_wait_store_merge[j] = true;
                }
            }
        }
    }

    std::array<bool, 4> pipe_acq_fired{};
    std::array<bool, NChannels> ch_a_enq_valid{};
    std::array<DCacheTLA, NChannels> ch_a_enq_bits{};

    const bool cmo_req_fire = (cmo_state_ == 0) && io.cmo_req_valid;
    cmo_chan_sel_reg_next_ = cmo_req_fire;
    if (cmo_state_ == 0) {
        if (cmo_req_fire) {
            cmo_state_next_       = 1;
            cmo_req_opcode_next_  = io.cmo_req_opcode & 0x7U;
            cmo_req_address_next_ = io.cmo_req_address;
        }
        cmo_denied_next_  = !cmo_req_fire && cmo_denied_;
        cmo_corrupt_next_ = !cmo_req_fire && cmo_corrupt_;
    } else if (cmo_state_ == 3) {
        if (io.cmo_resp_ready) {
            cmo_state_next_ = 0;
        }
    }
    cmo_wfi_safe_reg_next_ = cmo_no_pending_ && io.wfiReq;
    const unsigned cmo_ch = (cmo_chan_sel_reg_ && (((cmo_req_address_ >> 6) & 1ULL) != 0)) ? 1U : 0U;
    const bool cmo_a_valid = (cmo_state_ == 1) && !io.wfiReq;

    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (!tl_buf_[ch].a.canEnq() || io.wfiReq) continue;
        bool sent = false;
        if (cmo_a_valid && cmo_ch == ch) {
            DCacheTLA a{};
            a.opcode         = (cmo_req_opcode_ == 2U) ? 0xEU
                               : static_cast<uint8_t>(0xCU | ((cmo_req_opcode_ == 1U) ? 1U : 0U));
            a.param          = 0;
            a.size           = 6;
            a.source         = static_cast<uint8_t>(NMshr + 1U);
            a.address        = cmo_req_address_ & ((1ULL << 48) - 1ULL);
            a.user_alias     = 0;
            a.user_vaddr     = 0;
            a.user_reqSource = 0;
            a.user_needHint  = false;
            a.mask           = 0xFFFFFFFFU;
            ch_a_enq_valid[ch] = true;
            ch_a_enq_bits[ch]  = a;
            cmo_state_next_      = 2;
            cmo_no_pending_next_ = false;
            sent = true;
        }
        if (!sent)
        for (int p = 0; p < 4; ++p) {
            const auto &pr = mq_pipe_regs_[p];
            if (pr.alloc && !pr.cancel && !pipe_reg_wait_store_merge[p] &&
                getChannel(pr.req.addr) == ch) {
                ch_a_enq_valid[ch] = true;
                ch_a_enq_bits[ch]  = buildAcquireTLA(pr.req, pr.mshr_id, pr.req.full_overwrite, pr.req.isFromPrefetch);
                pipe_acq_fired[p]  = true;
                sent = true;
                break;
            }
        }
        if (!sent) {
            for (unsigned e = 0; e < NMshr; ++e) {
                const auto &me = mshrs_[e];
                bool pending_st_merge = false;
                for (int p = 0; p < 4; ++p) {
                    if (mq_pipe_regs_[p].merge && !mq_pipe_regs_[p].cancel &&
                        mq_pipe_regs_[p].mshr_id == e && mq_pipe_regs_[p].req.isFromStore)
                        pending_st_merge = true;
                }
                if (me.valid && !me.s_acquire && !pending_st_merge && getChannel(me.req.addr) == ch) {
                    ch_a_enq_valid[ch] = true;
                    ch_a_enq_bits[ch]  = buildAcquireTLA(me.req, static_cast<uint8_t>(e),
                                                         me.full_overwrite, me.prefetch && !me.secondary_fired);
                    mshrs_next_[e].s_acquire = true;
                    break;
                }
            }
        }
    }

    for (int p = 0; p < 4; ++p) {
        const auto &pr = mq_pipe_regs_[p];
        if (pr.alloc && !pr.cancel) {
            auto &me = mshrs_next_[pr.mshr_id];
            me = {};
            me.valid           = true;
            me.req             = pr.req;
            me.alloc_is_store  = pr.req.isFromStore;
            me.hasStore        = pr.req.isFromStore;
            me.full_overwrite  = pr.req.isFromStore && pr.req.full_overwrite;
            const bool pf_late_en = mq_queries[0].valid && !mq_queries[0].isFromPrefetch &&
                                    pr.req.isFromPrefetch && (pr.req.addr == mq_queries[0].addr);
            me.prefetch        = pr.req.isFromPrefetch && !pf_late_en;
            me.access          = false;
            me.secondary_fired = false;
            me.s_acquire       = pipe_acq_fired[p];
            me.s_grantack      = false;
            me.s_mainpipe_req  = false;
            me.w_grantfirst    = false;
            me.w_grantlast     = false;
            me.w_mainpipe_resp = !pr.req.isFromAMO;
            me.w_refill_resp   = pr.req.isFromAMO;
            me.w_l2hint        = false;
            me.store_mask      = pr.req.isFromStore ? pr.req.store_mask : 0ULL;
            if (pr.req.isFromStore) me.refill_and_store_data = pr.req.store_data;
        } else if (pr.merge && !pr.cancel) {
            auto &me = mshrs_next_[pr.mshr_id];
            me.req.req_coh     = pr.req.req_coh;
            me.secondary_fired = true;
            if (!pr.req.isFromPrefetch) me.access = true;
            if (pr.req.isFromStore) {
                me.req            = pr.req;
                me.hasStore       = true;
                me.full_overwrite = me.full_overwrite || pr.req.full_overwrite;
                me.store_mask    |= pr.req.store_mask;
                for (int b = 0; b < 64; ++b) {
                    if (pr.req.store_mask & (1ULL << b)) {
                        me.refill_and_store_data[b] = pr.req.store_data[b];
                    }
                }
            }
        }
    }

    // 1:1 MissQueue.scala:1103-1115 (MissEntry.sv:959-972,1287-1288,1776-1777):
    // Demand query matching an active prefetch MSHR clears prefetch & sets req.pf_source = L1_HW_PREFETCH_CLEAR (1)
    for (unsigned e = 0; e < NMshr; ++e) {
        if (mshrs_[e].valid && mshrs_[e].prefetch) {
            bool hit_pf = false;
            for (int i = 0; i < 4; ++i) {
                if (mq_queries[i].valid && !mq_queries[i].isFromPrefetch &&
                    (mshrs_[e].req.addr == mq_queries[i].addr)) {
                    hit_pf = true;
                }
            }
            if (hit_pf) {
                mshrs_next_[e].prefetch      = false;
                mshrs_next_[e].req.pf_source = 1U;
            }
        }
    }

    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (l2_hint_reg_[ch].valid) {
            mshrs_next_[l2_hint_reg_[ch].sourceId & 0xFU].w_l2hint = true;
        }
    }
    l2_hint_next_ = io.l2_hint;

    std::array<bool, NChannels> ch_e_enq_valid{};
    std::array<DCacheTLE, NChannels> ch_e_enq_bits{};
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (!tl_buf_[ch].e.canEnq()) continue;
        for (unsigned e = 0; e < NMshr; ++e) {
            const auto &me = mshrs_[e];
            if (me.valid && !me.s_grantack && me.w_grantfirst && getChannel(me.req.addr) == ch) {
                ch_e_enq_valid[ch]      = true;
                ch_e_enq_bits[ch].sink  = me.grant_sink;
                mshrs_next_[e].s_grantack = true;
                break;
            }
        }
    }

    std::array<bool, NChannels> ch_c_enq_valid{};
    std::array<DCacheTLC, NChannels> ch_c_enq_bits{};
    for (unsigned e = 0; e < NWbq; ++e) {
        if (!wbq_[e].s_data_override) {
            wbq_next_[e].data            = wbq_req_data_reg_;
            wbq_next_[e].s_data_override = true;
        }
    }

    for (unsigned ch = 0; ch < NChannels; ++ch) {
        uint32_t valid_mask = 0;
        for (unsigned e = 0; e < NWbq; ++e) {
            const auto &we = wbq_[e];
            bool busy = (we.state == 1) && (we.remain != 0) && we.s_data_override;
            if (busy && getChannel(we.addr) == ch) {
                valid_mask |= (1U << e);
            }
        }
        uint32_t winner_oh    = valid_mask & (~valid_mask + 1U);
        bool     beats_left   = wbq_c_beats_left_[ch];
        uint32_t mux_state_oh = beats_left ? wbq_c_state_oh_[ch] : winner_oh;
        bool     out_valid    = (valid_mask & mux_state_oh) != 0;
        bool     out_ready    = tl_buf_[ch].c.canEnq();

        bool winner_has_data = false;
        if (winner_oh != 0) {
            unsigned we_idx = static_cast<unsigned>(__builtin_ctz(winner_oh));
            winner_has_data = wbq_[we_idx].hasData;
        }
        if (!beats_left) {
            wbq_c_state_oh_next_[ch]   = winner_oh;
            wbq_c_beats_left_next_[ch] = out_ready ? winner_has_data : false;
        } else {
            wbq_c_state_oh_next_[ch]   = wbq_c_state_oh_[ch];
            wbq_c_beats_left_next_[ch] = !(out_ready && out_valid);
        }

        if (out_valid && out_ready) {
            unsigned e = static_cast<unsigned>(__builtin_ctz(mux_state_oh));
            const auto &we = wbq_[e];
            uint8_t beat = (we.remain & 1U) ? 0 : 1;
            DCacheTLC c{};
            if (we.voluntary) {
                c.opcode = we.hasData ? TLOpcodes::ReleaseData : TLOpcodes::Release;
            } else {
                c.opcode = we.hasData ? TLOpcodes::ProbeAckData : TLOpcodes::ProbeAck;
            }
            c.param             = we.param;
            c.size              = 6;
            c.source            = static_cast<uint8_t>(ReleaseIdBase + e);
            c.address           = we.addr;
            c.user_alias        = getAlias(we.vaddr);
            c.user_vaddr        = (we.vaddr >> 6) & 0xFFFFFFFFFFFULL;
            c.echo_blockisdirty = we.dirty;
            if (we.hasData) {
                for (int w = 0; w < 4; ++w) {
                    c.data[w] = readU64LE(&we.data[beat * 32 + w * 8]);
                }
            }
            ch_c_enq_valid[ch] = true;
            ch_c_enq_bits[ch]  = c;

            uint8_t new_rem = we.remain & static_cast<uint8_t>(~(1U << beat));
            wbq_next_[e].remain = new_rem;
            if (new_rem == 0) {
                wbq_next_[e].state = we.voluntary ? 2 : 0;
            }
        }
    }

    int cmo_d_ch = -1;
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (bus_d_valid[ch] && bus_d_bits[ch].opcode == TLOpcodes::CBOAck) {
            cmo_d_ch = static_cast<int>(ch);
        }
    }
    if (cmo_d_ch >= 0 && cmo_state_ == 2) {
        bus_d_ready[cmo_d_ch] = true;
        cmo_state_next_       = 3;
        cmo_denied_next_      = bus_d_bits[cmo_d_ch].denied;
        cmo_corrupt_next_     = bus_d_bits[cmo_d_ch].corrupt;
        cmo_no_pending_next_  = true;
    }
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        if (!bus_d_valid[ch]) continue;
        const auto &d = bus_d_bits[ch];
        if (d.opcode == TLOpcodes::Grant || d.opcode == TLOpcodes::GrantData) {
            bus_d_ready[ch] = true;
            uint8_t eid = d.source & 0xFU;
            auto &me = mshrs_next_[eid];
            uint8_t beat = d_beat_cnt_[ch];
            me.w_grantfirst = true;
            me.grant_param  = d.param;
            me.grant_sink   = d.sink;
            me.denied       = me.denied || d.denied;
            me.corrupt      = me.corrupt || d.corrupt;
            if (d.opcode == TLOpcodes::GrantData) {
                for (int w = 0; w < 4; ++w) {
                    uint8_t raw[8];
                    writeU64LE(raw, d.data[w]);
                    for (int b = 0; b < 8; ++b) {
                        unsigned idx = beat * 32U + w * 8U + b;
                        if (!(me.store_mask & (1ULL << idx))) {
                            me.refill_and_store_data[idx] = raw[b];
                        }
                    }
                }
                if (bus_d_done[ch]) {
                    me.w_grantlast       = true;
                    d_beat_cnt_next_[ch] = 0;
                } else {
                    d_beat_cnt_next_[ch] = 1;
                }
            } else {
                me.w_grantlast       = true;
                d_beat_cnt_next_[ch] = 0;
            }
        } else if (d.opcode == TLOpcodes::ReleaseAck) {
            unsigned idx = (d.source >= ReleaseIdBase) ? (d.source - ReleaseIdBase) : NWbq;
            if (idx < NWbq && wbq_[idx].state == 2) {
                bus_d_ready[ch]      = true;
                wbq_next_[idx].state = 0;
            }
        }
    }

    for (unsigned e = 0; e < NMshr; ++e) {
        const auto &cur = mshrs_[e];
        if (cur.valid && cur.s_grantack && cur.w_mainpipe_resp && cur.w_refill_resp) {
            mshrs_next_[e].valid = false;
        }
        bool no_pending = !cur.valid || (!cur.s_acquire) || cur.w_grantlast;
        wfi_safe_entries_next_[e] = no_pending && io.wfiReq;
    }

    // 10. Forwarding Pipelines (forward_D, forward_mshr, forward_mshrStData)
    for (int i = 0; i < 3; ++i) {
        for (unsigned ch = 0; ch < NChannels; ++ch) {
            io.forward_D[i][ch].s2_valid       = fwd_d_s2_[i][ch].valid;
            io.forward_D[i][ch].s2_forwardMask = fwd_d_s2_[i][ch].mask;
            io.forward_D[i][ch].s2_forwardData = fwd_d_s2_[i][ch].data;
            io.forward_D[i][ch].s2_corrupt     = fwd_d_s2_[i][ch].corrupt;
            io.forward_D[i][ch].s2_denied      = fwd_d_s2_[i][ch].denied;

            bool s1_hit = false;
            ForwardPipeS2 s2n{};
            if (fwd_d_s1_[i][ch].valid && bus_d_valid[ch] && bus_d_bits[ch].opcode == TLOpcodes::GrantData) {
                uint8_t mid = fwd_d_s1_[i][ch].mshrId & 0xFU;
                uint64_t paddr = io.forward_D[i][ch].s1_paddr;
                bool mshr_match  = (mid == (bus_d_bits[ch].source & 0xFU));
                bool beat_match  = (bus_d_done[ch] == (((paddr >> 5) & 1ULL) != 0));
                bool paddr_match = mshrs_[mid].valid && (mshrs_[mid].req.addr == getBlockAddr(paddr));
                if (mshr_match && beat_match && paddr_match) {
                    s1_hit = true;
                    unsigned hi16 = ((paddr >> 4) & 1ULL) ? 2U : 0U;
                    writeU64LE(&s2n.data[0], bus_d_bits[ch].data[hi16]);
                    writeU64LE(&s2n.data[8], bus_d_bits[ch].data[hi16 + 1]);
                }
            }
            s2n.valid   = s1_hit;
            s2n.mask    = s1_hit ? 0xFFFFU : 0U;
            s2n.corrupt = s1_hit && bus_d_bits[ch].corrupt;
            s2n.denied  = s1_hit && bus_d_bits[ch].denied;
            fwd_d_s2_next_[i][ch] = s2n;

            fwd_d_s1_next_[i][ch].valid  = io.forward_D[i][ch].s0_valid;
            fwd_d_s1_next_[i][ch].mshrId = io.forward_D[i][ch].s0_mshrId;
        }

        io.forward_mshr[i].s2_valid       = fwd_mshr_s2_[i].valid;
        io.forward_mshr[i].s2_forwardMask = fwd_mshr_s2_[i].mask;
        io.forward_mshr[i].s2_forwardData = fwd_mshr_s2_[i].data;
        io.forward_mshr[i].s2_corrupt     = fwd_mshr_s2_[i].corrupt;
        io.forward_mshr[i].s2_denied      = fwd_mshr_s2_[i].denied;
        {
            ForwardPipeS2 s2n{};
            if (fwd_mshr_s1_[i].valid) {
                uint64_t paddr = fwd_st_s1_[i].valid ? io.forward_mshrStData[i].s1_paddr : io.forward_mshr[i].s1_paddr;
                uint64_t blk   = getBlockAddr(paddr);
                bool need_last = ((paddr & 0x20ULL) != 0);
                for (unsigned e = 0; e < NMshr; ++e) {
                    const auto &me = mshrs_[e];
                    bool beat_ok = need_last ? me.w_grantlast : me.w_grantfirst;
                    if (me.valid && beat_ok && me.req.addr == blk) {
                        s2n.valid   = true;
                        s2n.mask    = 0xFFFFU;
                        uint8_t off = static_cast<uint8_t>(paddr & 0x30ULL);
                        std::memcpy(s2n.data.data(), &me.refill_and_store_data[off], 16);
                        s2n.corrupt = me.corrupt;
                        s2n.denied  = me.denied;
                        break;
                    }
                }
            }
            fwd_mshr_s2_next_[i] = s2n;
            fwd_mshr_s1_next_[i] = {io.forward_mshr[i].s0_valid, io.forward_mshr[i].s0_mshrId};
        }

        io.forward_mshrStData[i].s2_valid       = fwd_st_s2_[i].valid;
        io.forward_mshrStData[i].s2_forwardMask = fwd_st_s2_[i].mask;
        io.forward_mshrStData[i].s2_forwardData = fwd_st_s2_[i].data;
        {
            ForwardPipeS2 s2n{};
            if (fwd_st_s1_[i].valid) {
                uint64_t paddr = io.forward_mshrStData[i].s1_paddr;
                uint64_t blk   = getBlockAddr(paddr);
                uint8_t  off   = static_cast<uint8_t>(paddr & 0x30ULL);
                for (unsigned e = 0; e < NMshr; ++e) {
                    const auto &me = mshrs_[e];
                    if (me.valid && me.hasStore && me.req.addr == blk) {
                        uint16_t m16 = static_cast<uint16_t>((me.store_mask >> off) & 0xFFFFULL);
                        if (m16 != 0) {
                            s2n.valid = true;
                            s2n.mask |= m16;
                            for (int b = 0; b < 16; ++b) {
                                if (m16 & (1U << b)) s2n.data[b] = me.refill_and_store_data[off + b];
                            }
                        }
                    }
                }
            }
            fwd_st_s2_next_[i] = s2n;
            fwd_st_s1_next_[i] = {io.forward_mshrStData[i].s0_valid, 0};
        }
    }

    // 11. Stage TLBuffer_7 Queue2 Enqueues & Dequeues via ChiselQueue::evalComb
    for (unsigned ch = 0; ch < NChannels; ++ch) {
        bool dummy_r = false, dummy_v = false;
        DCacheTLA dummy_a{}; DCacheTLB dummy_b{}; DCacheTLC dummy_c{};
        DCacheTLD dummy_d{}; DCacheTLE dummy_e{};
        tl_buf_[ch].a.evalComb(ch_a_enq_valid[ch], ch_a_enq_bits[ch], io.tl_out[ch].a_ready,
                               dummy_r, io.tl_out[ch].a_valid, io.tl_out[ch].a_bits);
        tl_buf_[ch].c.evalComb(ch_c_enq_valid[ch], ch_c_enq_bits[ch], io.tl_out[ch].c_ready,
                               dummy_r, io.tl_out[ch].c_valid, io.tl_out[ch].c_bits);
        tl_buf_[ch].e.evalComb(ch_e_enq_valid[ch], ch_e_enq_bits[ch], io.tl_out[ch].e_ready,
                               dummy_r, io.tl_out[ch].e_valid, io.tl_out[ch].e_bits);
        tl_buf_[ch].d.evalComb(io.tl_out[ch].d_valid, io.tl_out[ch].d_bits, bus_d_ready[ch],
                               io.tl_out[ch].d_ready, dummy_v, dummy_d);
        bool b_deq_ready = probe_enq_fire && (static_cast<unsigned>(bus_b_ch) == ch);
        tl_buf_[ch].b.evalComb(io.tl_out[ch].b_valid, io.tl_out[ch].b_bits, b_deq_ready,
                               io.tl_out[ch].b_ready, dummy_v, dummy_b);
        (void)dummy_r; (void)dummy_v; (void)dummy_a; (void)dummy_c; (void)dummy_e;
    }
}

void DCache::posedge() {
    if (bda_write_valid_reg_) {
        unsigned way = 0;
        for (unsigned k = 0; k < NWays; ++k) if (bda_write_way_en_reg_ & (1U << k)) way = k;
        auto &line = sets_[bda_write_set_reg_].data[way];
        for (unsigned b = 0; b < NBanks; ++b) {
            if (bda_write_mask_reg_ & (1U << b)) {
                line[2 * b]     = bda_write_data_reg_[2 * b];
                line[2 * b + 1] = bda_write_data_reg_[2 * b + 1];
            }
        }
    }

    // LoadPipe S3 prefetch_flag_write & access_flag_write (ports 0..2; MainPipe port 3 has higher priority)
    for (int w = 0; w < 3; ++w) {
        if (lp_s3_[w].touch_valid) {
            if (lp_s3_[w].set_access) {
                sets_[lp_s3_[w].idx].access[lp_s3_[w].way] = true;
            }
            if (lp_s3_[w].clear_pf) {
                sets_[lp_s3_[w].idx].pf_src[lp_s3_[w].way] = 1U; // L1_HW_PREFETCH_CLEAR
            }
        }
    }

    bool mp_s3_fired = mp_s3_fire_next_;
    if (mp_s3_fired) {
        uint8_t set_idx = getIdx(mp_s3_.req.vaddr);
        uint8_t way     = mp_s3_.way;
        if (mp_s3_.req.miss) {
            sets_[set_idx].tags[way]   = getTag(mp_s3_.req.addr);
            sets_[set_idx].coh[way]    = cohOnGrant(mp_s3_.req.cmd, mp_s3_.grant_param);
            sets_[set_idx].pf_src[way] = mp_s3_.req.pf_source;
            sets_[set_idx].access[way] = mp_s3_.req.access;
        } else if (!mp_s3_.req.replace && mp_s3_.req.probe && mp_s3_.tag_match) {
            sets_[set_idx].coh[way] = cohOnProbe(mp_s3_.coh, mp_s3_.req.probe_param).next_coh;
        } else if (!mp_s3_.req.replace && !mp_s3_.req.probe && mp_s3_.req.isStore && !mp_s3_.req.miss) {
            sets_[set_idx].coh[way] = mp_s3_.new_hit_coh;
        } else if (!mp_s3_.req.replace && !mp_s3_.req.probe && mp_s3_.req.isAMO && !mp_s3_sc_fail_comb_) {
            sets_[set_idx].coh[way] = mp_s3_.new_hit_coh;
        }
    }

    for (int w = 0; w < 3; ++w) {
        if (lp_s3_[w].touch_valid) {
            plru_[lp_s3_[w].idx].access(lp_s3_[w].way);
        }
    }
    if (mp_s3_.valid && mp_s3_.plru_touch_pulse) {
        plru_[getIdx(mp_s3_.req.vaddr)].access(mp_s3_.way);
    }

    bda_write_valid_reg_  = bda_write_valid_next_;
    bda_write_mask_reg_   = bda_write_mask_next_;
    bda_write_set_reg_    = bda_write_set_next_;
    bda_write_way_en_reg_ = bda_write_way_en_next_;
    bda_write_data_reg_   = bda_write_data_next_;

    lp_s1_ = lp_s1_next_;
    lp_s2_ = lp_s2_next_;
    lp_s3_ = lp_s3_next_;
    mp_s1_ = mp_s1_next_;
    mp_s2_ = mp_s2_next_;
    mp_s3_ = mp_s3_next_;

    mshr_handled_store_miss_s3_ = mshr_handled_store_miss_s3_next_;
    mshr_handled_store_id_s3_   = mshr_handled_store_id_s3_next_;
    store_replay_reg_valid_     = store_replay_reg_valid_next_;
    store_replay_reg_id_        = store_replay_reg_id_next_;
    amo_resp_reg_valid_         = amo_resp_reg_valid_next_;
    amo_resp_reg_bits_          = amo_resp_reg_bits_next_;

    lrsc_count_ = lrsc_count_next_;
    lrsc_valid_ = (lrsc_count_next_ > LRSCBackOff);
    lrsc_addr_  = lrsc_addr_next_;
    amo_block_lr_reg_     = amo_block_lr_next_;
    invalid_resv_set_reg_ = invalid_resv_set_reg_next_;

    mq_pipe_regs_         = mq_pipe_regs_next_;
    mq_primary_fire_prev_ = mq_primary_fire_prev_next_;
    mshrs_                = mshrs_next_;

    probe_q_             = probe_q_next_;
    probe_sel_valid_     = probe_sel_valid_next_;
    probe_sel_bits_      = probe_sel_bits_next_;
    resvset_probe_block_ = resvset_probe_block_next_;

    wbq_              = wbq_next_;
    wbq_req_data_reg_ = wbq_req_data_reg_next_;
    wbq_c_beats_left_ = wbq_c_beats_left_next_;
    wbq_c_state_oh_   = wbq_c_state_oh_next_;
    cmo_state_        = cmo_state_next_;
    cmo_req_opcode_   = cmo_req_opcode_next_;
    cmo_req_address_  = cmo_req_address_next_;
    cmo_denied_       = cmo_denied_next_;
    cmo_corrupt_      = cmo_corrupt_next_;
    cmo_no_pending_   = cmo_no_pending_next_;
    cmo_chan_sel_reg_ = cmo_chan_sel_reg_next_;
    cmo_wfi_safe_reg_ = cmo_wfi_safe_reg_next_;
    release_valid_reg_ = release_valid_reg_next_;
    release_paddr_reg_ = release_paddr_reg_next_;

    d_beat_cnt_ = d_beat_cnt_next_;

    fwd_d_s1_    = fwd_d_s1_next_;
    fwd_d_s2_    = fwd_d_s2_next_;
    fwd_mshr_s1_ = fwd_mshr_s1_next_;
    fwd_mshr_s2_ = fwd_mshr_s2_next_;
    fwd_st_s1_   = fwd_st_s1_next_;
    fwd_st_s2_   = fwd_st_s2_next_;

    for (auto &b : tl_buf_) b.posedge();
    l2_pf_store_only_reg_     = l2_pf_store_only_reg_next_;
    l2_hint_reg_              = l2_hint_next_;
    mp_s2_no_data_waited_reg_ = mp_s2_no_data_waited_next_;
    wfi_safe_entries_         = wfi_safe_entries_next_;
    sms_agt_evict_valid_      = sms_agt_evict_valid_next_;
    sms_agt_evict_vaddr_      = sms_agt_evict_vaddr_next_;
    tag_rst_cnt_          = tag_rst_cnt_next_;
}

bool DCache::read(uint64_t paddr, uint64_t &data, size_t size, uint64_t /*cur_cycle*/) {
    uint64_t tag = getTag(paddr);
    uint8_t off  = static_cast<uint8_t>(paddr & 0x3FULL);
    for (int alias = 0; alias < 4; ++alias) {
        uint8_t set_idx = static_cast<uint8_t>((alias << 6) | ((paddr >> 6) & 0x3FULL));
        for (unsigned way = 0; way < NWays; ++way) {
            if (sets_[set_idx].coh[way] != COH_NOTHING && sets_[set_idx].tags[way] == tag) {
                data = 0;
                unsigned n = std::min<unsigned>(size, 8U);
                for (unsigned b = 0; b < n && (off + b) < 64U; ++b) {
                    data |= static_cast<uint64_t>(sets_[set_idx].data[way][off + b]) << (8 * b);
                }
                plru_[set_idx].access(way);
                return true;
            }
        }
    }
    return false;
}

bool DCache::write(uint64_t paddr, uint64_t data, uint64_t byte_mask) {
    uint64_t tag = getTag(paddr);
    uint8_t off  = static_cast<uint8_t>(paddr & 0x38ULL);
    for (int alias = 0; alias < 4; ++alias) {
        uint8_t set_idx = static_cast<uint8_t>((alias << 6) | ((paddr >> 6) & 0x3FULL));
        for (unsigned way = 0; way < NWays; ++way) {
            if (sets_[set_idx].coh[way] != COH_NOTHING && sets_[set_idx].tags[way] == tag) {
                for (unsigned b = 0; b < 8 && (off + b) < 64U; ++b) {
                    if (byte_mask & (1ULL << b)) {
                        sets_[set_idx].data[way][off + b] = static_cast<uint8_t>((data >> (8 * b)) & 0xFFU);
                    }
                }
                sets_[set_idx].coh[way] = COH_DIRTY;
                plru_[set_idx].access(way);
                return true;
            }
        }
    }
    return false;
}

void DCache::refill(uint64_t paddr, uint64_t /*complete_cycle*/) {
    uint8_t set_idx = getIdx(paddr);
    uint64_t tag    = getTag(paddr);
    for (unsigned way = 0; way < NWays; ++way) {
        if (sets_[set_idx].coh[way] != COH_NOTHING && sets_[set_idx].tags[way] == tag) {
            plru_[set_idx].access(way);
            return;
        }
    }
    unsigned victim = 0;
    bool found_inv = false;
    for (unsigned way = 0; way < NWays; ++way) {
        if (sets_[set_idx].coh[way] == COH_NOTHING) { victim = way; found_inv = true; break; }
    }
    if (!found_inv) victim = plru_[set_idx].way();
    sets_[set_idx].tags[victim] = tag;
    sets_[set_idx].coh[victim]  = COH_TRUNK;
    sets_[set_idx].data[victim].fill(0);
    plru_[set_idx].access(victim);
}

uint64_t DCache::getRefillCycle(uint64_t /*paddr*/) const {
    return 0;
}

void DCache::flush() {
    reset();
}

} // namespace gem5::kmhv3
