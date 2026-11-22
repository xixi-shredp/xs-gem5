#include "cpu/kmhv3/mem/sbuffer.hh"
#include <bit>

namespace gem5::kmhv3 {

SBuffer::SBuffer() {
    reset(true);
}

void SBuffer::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        mask_ram.fill(0);
        next_mask_ram.fill(0);
        for (size_t i = 0; i < EnsbufferWidth; ++i) {
            for (size_t l = 0; l < StoreBufferSize; ++l) {
                line_write_pipes[i][l].s2_wen.reset();
            }
            plru_enq_v[i].reset();
        }
        for (size_t l = 0; l < StoreBufferSize; ++l) {
            line_mask_clean_flag[l].reset();
            state_vec[l] = HwEntryState{};
            coh_count[l] = 0;
            missq_replay_count[l] = 0;
        }
        next_state_vec = state_vec;
        next_coh_count = coh_count;
        next_missq_replay_count = missq_replay_count;

        plru.reset();
        coh_timeout_mask.reset();
        missq_replay_has_timeout_gen_reg.reset();
        s0_fire_prev_reg.reset();

        do_eviction_reg.reset();
        sb_empty_reg.reset();
        sb_full_reg.reset();
        flush_empty_reg.reset();
        sb_state = SbState::Idle;
        next_sb_state = SbState::Idle;

        fwd_uarch_drain_d1.reset();
        mrg_uarch_drain_d1.reset();
        mrg_uarch_drain_d2.reset();

        should_wait_write_finish.reset();
        out_s1_valid.reset();
        hit_resp_fire_d1.reset();

        for (auto& fp : fwd_pipes) {
            fp.s1_v.reset();
            fp.s2_v.reset();
        }
    }
}

void SBuffer::evalComb() {
    std::array<SbufferWriteReq, EnsbufferWidth> in_r{};
    std::array<StoreForwardReqS0, 3> fs0{};
    std::array<uint64_t, 3> fpaddr{};
    std::array<bool, 3> fkill{};
    std::array<bool, 2> spf_rdy{true, true};
    evalComb(in_r, true, DCacheToSbufferResp{}, DCacheToSbufferResp{},
             fs0, fpaddr, fkill, true, false, true, false, false, false,
             (1u << 20), spf_rdy);
}

void SBuffer::evalComb(const std::array<SbufferWriteReq, EnsbufferWidth>& in_reqs,
                       bool dcache_req_ready,
                       const DCacheToSbufferResp& dcache_hit_resp,
                       const DCacheToSbufferResp& dcache_replay_resp,
                       const std::array<StoreForwardReqS0, 3>& fwd_s0,
                       const std::array<uint64_t, 3>& fwd_s1_paddr,
                       const std::array<bool, 3>& fwd_s1_kill,
                       bool sq_empty,
                       bool /*phys_sq_full*/,
                       bool mshr_store_empty,
                       bool flush_valid,
                       bool flush_is_cmo,
                       bool force_write,
                       uint32_t sbuffer_timeout_csr,
                       const std::array<bool, 2>& /*store_prefetch_ready*/) {
    next_data_ram = data_ram;
    next_mask_ram = mask_ram;
    next_ptag = ptag;
    next_vtag = vtag;
    next_wait_inflight_mask = wait_inflight_mask;
    next_state_vec = state_vec;
    next_coh_count = coh_count;
    next_missq_replay_count = missq_replay_count;
    next_sb_state = sb_state;

    // 1. SbufferData stage 2: apply buffered writes and 2-cycle line_mask_clean_flag
    for (size_t l = 0; l < StoreBufferSize; ++l) {
        if (line_mask_clean_flag[l].read()) {
            next_mask_ram[l] = 0;
        }
    }
    for (size_t i = 0; i < EnsbufferWidth; ++i) {
        for (size_t l = 0; l < StoreBufferSize; ++l) {
            const auto& wp = line_write_pipes[i][l];
            if (wp.s2_wen.read()) {
                const uint64_t dlo = wp.data_lo.read();
                const uint64_t dhi = wp.data_hi.read();
                const uint16_t m16 = wp.mask.read();
                const uint8_t vw = wp.vword_off.read() & 0x3u;
                const bool wl = wp.wline.read();
                for (size_t word = 0; word < 4; ++word) {
                    for (size_t b = 0; b < 16; ++b) {
                        bool wb = (((m16 >> b) & 1u) != 0 && (vw == word)) || wl;
                        if (wb) {
                            uint8_t byte_val = (b < 8)
                                ? static_cast<uint8_t>((dlo >> (b * 8)) & 0xFFu)
                                : static_cast<uint8_t>((dhi >> ((b - 8) * 8)) & 0xFFu);
                            next_data_ram[l][word * 16 + b] = byte_val;
                            next_mask_ram[l] |= (1ULL << (word * 16 + b));
                        }
                    }
                }
            }
        }
    }

    // 2. Compute masks & counts
    uint16_t active_mask = 0, valid_mask = 0, inflight_mask = 0, invalid_mask = 0;
    std::array<bool, StoreBufferSize> cand_vec{};
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isActive())   active_mask   |= static_cast<uint16_t>(1u << i);
        if (state_vec[i].isValid())    valid_mask    |= static_cast<uint16_t>(1u << i);
        if (state_vec[i].isInflight()) inflight_mask |= static_cast<uint16_t>(1u << i);
        if (state_vec[i].isInvalid())  invalid_mask  |= static_cast<uint16_t>(1u << i);
        cand_vec[i] = state_vec[i].isDcacheReqCandidate();
    }

    // Increment cohCount for active entries, missqReplayCount for w_timeout entries
    uint16_t coh_to_wire = 0;
    uint16_t replay_to_mask = 0;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isActive()) {
            next_coh_count[i] = (coh_count[i] + 1) & 0x1FFFFFu;
            if (coh_count[i] >= sbuffer_timeout_csr) {
                coh_to_wire |= static_cast<uint16_t>(1u << i);
            }
        }
        if (state_vec[i].w_timeout) {
            if ((missq_replay_count[i] >> 4) & 1u) {
                replay_to_mask |= static_cast<uint16_t>(1u << i);
            } else if (state_vec[i].state_inflight) {
                next_missq_replay_count[i] = static_cast<uint8_t>((missq_replay_count[i] + 1) & 0x1Fu);
            }
        }
    }
    coh_timeout_mask.write(coh_to_wire);

    const uint16_t q_coh_to_mask = coh_timeout_mask.read();
    const bool coh_has_timeout = (q_coh_to_mask != 0);
    size_t coh_timeout_idx = 0;
    if (coh_has_timeout) {
        for (size_t i = 0; i < StoreBufferSize; ++i) {
            if ((q_coh_to_mask >> i) & 1u) { coh_timeout_idx = i; break; }
        }
    }

    const bool replay_has_to_gen = (replay_to_mask != 0);
    uint8_t replay_to_idx_gen = 0;
    if (replay_has_to_gen) {
        for (size_t i = 0; i < StoreBufferSize; ++i) {
            if ((replay_to_mask >> i) & 1u) { replay_to_idx_gen = static_cast<uint8_t>(i); break; }
        }
    }
    const bool missq_replay_has_timeout = missq_replay_has_timeout_gen_reg.read() && !s0_fire_prev_reg.read();
    const uint8_t missq_replay_timeout_idx = missq_replay_timeout_idx_reg.read();
    missq_replay_has_timeout_gen_reg.write(replay_has_to_gen);
    missq_replay_timeout_idx_reg.update(replay_to_idx_gen, replay_has_to_gen);

    // 3. Even/Odd Bank Allocation & Merge Detection
    std::array<uint64_t, EnsbufferWidth> in_ptags{in_reqs[0].addr >> 6, in_reqs[1].addr >> 6};
    std::array<uint64_t, EnsbufferWidth> in_vtags{(in_reqs[0].vaddr & ((1ULL << 50) - 1ULL)) >> 6, (in_reqs[1].vaddr & ((1ULL << 50) - 1ULL)) >> 6};
    const bool same_tag = (in_ptags[0] == in_ptags[1]) &&
                          in_reqs[0].valid && in_reqs[1].valid &&
                          in_reqs[0].vecValid && in_reqs[1].vecValid;

    std::array<uint16_t, EnsbufferWidth> merge_vec{};
    std::array<size_t, EnsbufferWidth> merge_idx{};
    std::array<bool, EnsbufferWidth> can_merge{};
    for (size_t i = 0; i < EnsbufferWidth; ++i) {
        uint16_t mv = 0;
        size_t mi = 0;
        bool found = false;
        for (size_t j = 0; j < StoreBufferSize; ++j) {
            if (((active_mask >> j) & 1u) && ptag[j] == in_ptags[i]) {
                mv |= static_cast<uint16_t>(1u << j);
                if (!found) { mi = j; found = true; }
            }
        }
        merge_vec[i] = mv;
        merge_idx[i] = mi;
        can_merge[i] = found;
    }

    uint8_t even_inv = 0, odd_inv = 0;
    for (size_t k = 0; k < 8; ++k) {
        if ((invalid_mask >> (2 * k)) & 1u)     even_inv |= static_cast<uint8_t>(1u << k);
        if ((invalid_mask >> (2 * k + 1)) & 1u) odd_inv  |= static_cast<uint8_t>(1u << k);
    }
    const bool even_can_ins = (even_inv != 0);
    const bool odd_can_ins  = (odd_inv != 0);
    size_t even_raw_idx = 0, odd_raw_idx = 0;
    for (size_t k = 0; k < 8; ++k) { if ((even_inv >> k) & 1u) { even_raw_idx = k; break; } }
    for (size_t k = 0; k < 8; ++k) { if ((odd_inv >> k) & 1u)  { odd_raw_idx = k;  break; } }
    const uint16_t even_ins_vec = even_can_ins ? static_cast<uint16_t>(1u << (2 * even_raw_idx)) : 0;
    const uint16_t odd_ins_vec  = odd_can_ins  ? static_cast<uint16_t>(1u << (2 * odd_raw_idx + 1)) : 0;

    const bool first_even = std::popcount(even_inv) >= std::popcount(odd_inv);
    const uint16_t first_ins_vec = first_even ? even_ins_vec : odd_ins_vec;
    const size_t first_ins_idx   = first_even ? (2 * even_raw_idx) : (2 * odd_raw_idx + 1);
    const bool first_can_ins     = first_even ? even_can_ins : odd_can_ins;

    const uint16_t second_ins_vec = same_tag ? first_ins_vec : ((!first_even) ? even_ins_vec : odd_ins_vec);
    const size_t second_ins_idx   = same_tag ? first_ins_idx : ((!first_even) ? (2 * even_raw_idx) : (2 * odd_raw_idx + 1));
    const bool second_can_ins     = same_tag ? first_can_ins : ((!first_even) ? even_can_ins : odd_can_ins);

    const bool enq_allowed = (sb_state != SbState::DrainSbuffer);
    in_req_ready[0] = (first_can_ins || can_merge[0]) && enq_allowed;
    in_req_ready[1] = (second_can_ins || can_merge[1]) && in_req_ready[0];

    // 4. Eviction / Drain Selection (sbuffer_out_s0 -> sbuffer_out_s1)
    size_t drain_idx = StoreBufferSize - 1;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if ((active_mask >> i) & 1u) { drain_idx = i; break; }
    }
    const size_t replace_idx = plru.validWay(cand_vec).second;

    const bool need_drain = (sb_state == SbState::DrainAll || sb_state == SbState::DrainSbuffer);
    const bool need_replace = do_eviction_reg.read() || (sb_state == SbState::Replace);
    size_t out_s0_evict_idx = replace_idx;
    if (missq_replay_has_timeout) out_s0_evict_idx = missq_replay_timeout_idx;
    else if (need_drain) out_s0_evict_idx = drain_idx;
    else if (coh_has_timeout) out_s0_evict_idx = coh_timeout_idx;

    const bool block_dcache_write = should_wait_write_finish.read();
    const bool out_s1_ready = (dcache_req_ready && !block_dcache_write) || !out_s1_valid.read();
    const bool out_s0_valid = missq_replay_has_timeout ||
                              (state_vec[out_s0_evict_idx].isDcacheReqCandidate() &&
                               (need_drain || coh_has_timeout || need_replace));
    const bool out_s0_cango = out_s1_ready;
    const bool out_s0_fire  = out_s0_valid && out_s0_cango;
    s0_fire_prev_reg.write(out_s0_fire);

    // Drive dcache_req from out_s1
    dcache_req = SbufferToDCacheReq{};
    dcache_req.valid = out_s1_valid.read() && !block_dcache_write;
    dcache_req.ready = dcache_req_ready;
    dcache_req.cmd   = MemOpCmd::M_XWR;
    dcache_req.addr  = out_s1_ptag.read() << 6;
    dcache_req.vaddr = out_s1_vtag.read() << 6;
    dcache_req.id    = out_s1_idx.read() & 0xFu;
    dcache_req.data  = data_ram[dcache_req.id];
    dcache_req.mask  = mask_ram[dcache_req.id];

    const bool out_s1_fire = dcache_req.valid && dcache_req_ready;
    if (out_s0_cango) {
        out_s1_valid.write(out_s0_valid);
    } else if (out_s1_fire) {
        out_s1_valid.write(false);
    } else {
        out_s1_valid.write(out_s1_valid.read());
    }
    out_s1_idx.update(static_cast<uint8_t>(out_s0_evict_idx), out_s0_fire);
    out_s1_ptag.update(ptag[out_s0_evict_idx], out_s0_fire);
    out_s1_vtag.update(vtag[out_s0_evict_idx], out_s0_fire);

    if (out_s0_fire) {
        next_state_vec[out_s0_evict_idx].state_inflight = true;
        next_state_vec[out_s0_evict_idx].w_timeout = false;
    }

    // 5. Handle Enqueue (SbufferData s1 writeReq + meta update)
    bool merge_need_uarch_drain = false;
    std::array<uint16_t, EnsbufferWidth> write_wvec{0, 0};
    std::array<bool, EnsbufferWidth> write_valid{false, false};

    for (size_t i = 0; i < EnsbufferWidth; ++i) {
        const bool in_fire = in_reqs[i].valid && in_req_ready[i];
        const bool acc_v = in_fire && in_reqs[i].vecValid;
        const uint16_t ins_vec = (i == 0) ? first_ins_vec : second_ins_vec;
        const size_t ins_idx   = (i == 0) ? first_ins_idx : second_ins_idx;
        const size_t target_idx = can_merge[i] ? merge_idx[i] : ins_idx;
        const uint16_t target_vec = can_merge[i] ? merge_vec[i] : ins_vec;

        write_valid[i] = acc_v;
        write_wvec[i]  = target_vec;
        plru_enq_v[i].write(acc_v);
        plru_enq_idx[i].update(static_cast<uint8_t>(target_idx), acc_v);

        // Store prefetch output (EnableStorePrefetchAtCommit && EnableAtCommitMissTrigger)
        store_prefetch_valid[i] = acc_v && in_reqs[i].prefetch;
        store_prefetch_vaddr[i] = in_reqs[i].vaddr;

        if (acc_v) {
            if (can_merge[i]) {
                next_coh_count[target_idx] = 0;
                if (in_vtags[i] != vtag[target_idx]) {
                    merge_need_uarch_drain = true;
                }
            } else {
                uint16_t same_blk_inflight = 0;
                for (size_t k = 0; k < StoreBufferSize; ++k) {
                    if (((inflight_mask >> k) & 1u) && ptag[k] == in_ptags[i]) {
                        same_blk_inflight |= static_cast<uint16_t>(1u << k);
                    }
                }
                next_state_vec[target_idx].state_valid = true;
                next_state_vec[target_idx].w_sameblock_inflight = (same_blk_inflight != 0);
                if (same_blk_inflight != 0) {
                    next_wait_inflight_mask[target_idx] = same_blk_inflight;
                }
                next_coh_count[target_idx] = 0;
                next_ptag[target_idx] = in_ptags[i];
                next_vtag[target_idx] = in_vtags[i];
            }
        }

        // SbufferData s1 -> s2 pipe registers
        const uint8_t vword = static_cast<uint8_t>((in_reqs[i].addr >> 4) & 0x3u);
        for (size_t l = 0; l < StoreBufferSize; ++l) {
            const bool s1_wen = acc_v && (((target_vec >> l) & 1u) != 0);
            line_write_pipes[i][l].s2_wen.write(s1_wen);
            line_write_pipes[i][l].data_lo.update(in_reqs[i].data_lo, s1_wen);
            line_write_pipes[i][l].data_hi.update(in_reqs[i].data_hi, s1_wen);
            line_write_pipes[i][l].mask.update(in_reqs[i].mask, s1_wen);
            line_write_pipes[i][l].vword_off.update(vword, s1_wen);
            line_write_pipes[i][l].wline.update(in_reqs[i].wline, s1_wen);
        }
    }

    // shouldWaitWriteFinish = GatedValidRegNext(writeReq(i).valid && wvec(out_s0_evict_idx))
    bool wait_wf = false;
    for (size_t i = 0; i < EnsbufferWidth; ++i) {
        if (write_valid[i] && (((write_wvec[i] >> out_s0_evict_idx) & 1u) != 0)) {
            wait_wf = true;
        }
    }
    should_wait_write_finish.write(wait_wf);

    // Update PLRU (ports 0..1 from 1-cycle delayed enq, port 2 from replace)
    std::array<Valid<size_t>, 3> plru_touches{};
    plru_touches[0] = Valid<size_t>(plru_enq_v[0].read(), plru_enq_idx[0].read());
    plru_touches[1] = Valid<size_t>(plru_enq_v[1].read(), plru_enq_idx[1].read());
    const bool repl_touch = need_replace && !need_drain && !coh_has_timeout &&
                            !missq_replay_has_timeout && out_s0_cango && (((active_mask >> replace_idx) & 1u) != 0);
    plru_touches[2] = Valid<size_t>(repl_touch, replace_idx);
    plru.evalCombAccess(plru_touches);

    // 6. Handle DCache Hit / Replay Responses
    for (size_t l = 0; l < StoreBufferSize; ++l) {
        line_mask_clean_flag[l].write(dcache_hit_resp.valid && ((dcache_hit_resp.id & 0xFu) == l));
    }
    if (dcache_hit_resp.valid) {
        const size_t hid = dcache_hit_resp.id & 0xFu;
        next_state_vec[hid].state_inflight = false;
        next_state_vec[hid].state_valid = false;
    }
    // 1-cycle delayed w_sameblock_inflight clear
    if (hit_resp_fire_d1.read()) {
        const uint16_t cleared_oh = static_cast<uint16_t>(1u << (hit_resp_id_d1.read() & 0xFu));
        for (size_t i = 0; i < StoreBufferSize; ++i) {
            if (state_vec[i].w_sameblock_inflight && state_vec[i].state_valid &&
                wait_inflight_mask[i] == cleared_oh) {
                next_state_vec[i].w_sameblock_inflight = false;
            }
        }
    }
    hit_resp_fire_d1.write(dcache_hit_resp.valid);
    hit_resp_id_d1.update(dcache_hit_resp.id & 0xFu, dcache_hit_resp.valid);

    if (dcache_replay_resp.valid) {
        const size_t rid = dcache_replay_resp.id & 0xFu;
        next_missq_replay_count[rid] = 0;
        next_state_vec[rid].w_timeout = true;
    }


    // 7. Forwarding S0 -> S1 -> S2
    bool fwd_need_uarch_drain = false;
    for (size_t p = 0; p < 3; ++p) {
        auto& fp = fwd_pipes[p];

        // S2 Output from latched registers
        SbufferForwardRespS2 r2{};
        const bool s2_val = fp.s2_v.read();
        uint16_t ptag_match_oh = 0;
        for (size_t w = 0; w < StoreBufferSize; ++w) {
            if (fp.s2_ent_ptag[w].read() == fp.s2_req_ptag.read()) {
                ptag_match_oh |= static_cast<uint16_t>(1u << w);
            }
        }
        const uint16_t diff_oh = (fp.s2_vtag_match_oh.read() ^ ptag_match_oh) & fp.s2_active_or_inflight_oh.read();
        const bool tag_mismatch = s2_val && (diff_oh != 0) && !fp.s2_kill.read();
        if (tag_mismatch) fwd_need_uarch_drain = true;

        uint16_t sel_val_mask = 0, sel_inf_mask = 0;
        std::array<uint8_t, 16> sel_val_data{}, sel_inf_data{};
        for (size_t w = 0; w < StoreBufferSize; ++w) {
            if ((fp.s2_valid_match_oh.read() >> w) & 1u) {
                sel_val_mask |= fp.s2_cand_mask[w].read();
                const auto& cd = fp.s2_cand_data[w].read();
                for (size_t b = 0; b < 16; ++b) sel_val_data[b] |= cd[b];
            }
            if ((fp.s2_inflight_match_oh.read() >> w) & 1u) {
                sel_inf_mask |= fp.s2_cand_mask[w].read();
                const auto& cd = fp.s2_cand_data[w].read();
                for (size_t b = 0; b < 16; ++b) sel_inf_data[b] |= cd[b];
            }
        }

        r2.valid = s2_val;
        r2.matchInvalid = tag_mismatch;
        for (size_t b = 0; b < 16; ++b) {
            if ((sel_inf_mask >> b) & 1u) {
                r2.forwardMask |= static_cast<uint16_t>(1u << b);
                r2.forwardData[b] = sel_inf_data[b];
            }
            if ((sel_val_mask >> b) & 1u) {
                r2.forwardMask |= static_cast<uint16_t>(1u << b);
                r2.forwardData[b] = sel_val_data[b];
            }
        }
        forward_s2_resp[p] = r2;

        // S1 -> S2 Latch
        const bool s1_val = fp.s1_v.read();
        const uint64_t s1_vtag = (fp.s1_req.read().vaddr & ((1ULL << 50) - 1ULL)) >> 6;
        const uint64_t s1_pa = fwd_s1_paddr[p];
        const size_t s1_vword = static_cast<size_t>((s1_pa >> 4) & 0x3u);

        uint16_t vmatch_oh = 0, val_match_oh = 0, inf_match_oh = 0;
        for (size_t w = 0; w < StoreBufferSize; ++w) {
            if (vtag[w] == s1_vtag) {
                vmatch_oh |= static_cast<uint16_t>(1u << w);
                if ((active_mask >> w) & 1u)   val_match_oh |= static_cast<uint16_t>(1u << w);
                if ((inflight_mask >> w) & 1u) inf_match_oh |= static_cast<uint16_t>(1u << w);
            }
            fp.s2_ent_ptag[w].update(ptag[w], s1_val);
            uint16_t m16 = static_cast<uint16_t>((mask_ram[w] >> (s1_vword * 16)) & 0xFFFFu);
            std::array<uint8_t, 16> d16{};
            for (size_t b = 0; b < 16; ++b) d16[b] = data_ram[w][s1_vword * 16 + b];
            fp.s2_cand_mask[w].update(m16, s1_val);
            fp.s2_cand_data[w].update(d16, s1_val);
        }
        fp.s2_v.write(s1_val);
        fp.s2_valid_match_oh.update(val_match_oh, s1_val);
        fp.s2_inflight_match_oh.update(inf_match_oh, s1_val);
        fp.s2_vtag_match_oh.update(vmatch_oh, s1_val);
        fp.s2_active_or_inflight_oh.update(active_mask | inflight_mask, s1_val);
        fp.s2_kill.update(fwd_s1_kill[p], s1_val);
        fp.s2_req_ptag.update(s1_pa >> 6, s1_val);

        // S0 -> S1 Latch
        fp.s1_v.write(fwd_s0[p].valid);
        fp.s1_req.update(fwd_s0[p], fwd_s0[p].valid);
    }

    // 8. State Machine & Empty/Threshold Registers
    const bool do_uarch_drain = fwd_uarch_drain_d1.read() || mrg_uarch_drain_d2.read();
    fwd_uarch_drain_d1.write(fwd_need_uarch_drain);
    mrg_uarch_drain_d2.write(mrg_uarch_drain_d1.read());
    mrg_uarch_drain_d1.write(merge_need_uarch_drain);

    const bool sbuf_empty_wire = (invalid_mask == 0xFFFFu);
    const bool sbuf_mshr_empty = sbuf_empty_wire && mshr_store_empty;
    const bool in_req_empty    = !in_reqs[0].valid && !in_reqs[1].valid;
    const bool cmo_empty       = sbuf_mshr_empty && in_req_empty;
    const bool all_empty       = cmo_empty && sq_empty;

    const size_t active_cnt = static_cast<size_t>(std::popcount(active_mask));
    const size_t valid_cnt  = static_cast<size_t>(std::popcount(valid_mask));
    const size_t force_thresh = force_write ? (StoreBufferThreshold - 1) : StoreBufferThreshold;
    const bool do_evict_next = (active_cnt >= force_thresh) ||
                               (active_cnt == StoreBufferSize - 1) ||
                               (valid_cnt == StoreBufferSize);

    sb_empty    = sb_empty_reg.read();
    sb_full     = sb_full_reg.read();
    flush_empty = flush_empty_reg.read();

    do_eviction_reg.write(do_evict_next);
    sb_empty_reg.write(cmo_empty);
    sb_full_reg.write(valid_cnt == StoreBufferSize);
    flush_empty_reg.write(all_empty);

    switch (sb_state) {
    case SbState::Idle:
        if (flush_valid) next_sb_state = SbState::DrainAll;
        else if (do_uarch_drain) next_sb_state = SbState::DrainSbuffer;
        else if (do_eviction_reg.read()) next_sb_state = SbState::Replace;
        break;
    case SbState::DrainAll:
        if (flush_is_cmo ? cmo_empty : all_empty) next_sb_state = SbState::Idle;
        break;
    case SbState::DrainSbuffer:
        if (flush_valid) next_sb_state = SbState::DrainAll;
        else if (sbuf_empty_wire) next_sb_state = SbState::Idle;
        break;
    case SbState::Replace:
        if (flush_valid) next_sb_state = SbState::DrainAll;
        else if (do_uarch_drain) next_sb_state = SbState::DrainSbuffer;
        else if (!do_eviction_reg.read()) next_sb_state = SbState::Idle;
        break;
    }
}

void SBuffer::posedge() {
    data_ram = next_data_ram;
    ptag = next_ptag;
    vtag = next_vtag;
    wait_inflight_mask = next_wait_inflight_mask;

    for (size_t i = 0; i < EnsbufferWidth; ++i) {
        for (size_t l = 0; l < StoreBufferSize; ++l) {
            line_write_pipes[i][l].data_lo.posedge();
            line_write_pipes[i][l].data_hi.posedge();
            line_write_pipes[i][l].mask.posedge();
            line_write_pipes[i][l].vword_off.posedge();
            line_write_pipes[i][l].wline.posedge();
        }
        plru_enq_idx[i].posedge();
    }
    missq_replay_timeout_idx_reg.posedge();
    out_s1_idx.posedge();
    out_s1_ptag.posedge();
    out_s1_vtag.posedge();
    hit_resp_id_d1.posedge();

    for (auto& fp : fwd_pipes) {
        fp.s1_req.posedge();
        fp.s2_valid_match_oh.posedge();
        fp.s2_inflight_match_oh.posedge();
        fp.s2_vtag_match_oh.posedge();
        fp.s2_active_or_inflight_oh.posedge();
        fp.s2_kill.posedge();
        fp.s2_req_ptag.posedge();
        for (size_t w = 0; w < StoreBufferSize; ++w) {
            fp.s2_ent_ptag[w].posedge();
            fp.s2_cand_mask[w].posedge();
            fp.s2_cand_data[w].posedge();
        }
    }

    if (in_reset) {
        reset(true);
    } else {
        mask_ram = next_mask_ram;
        state_vec = next_state_vec;
        coh_count = next_coh_count;
        missq_replay_count = next_missq_replay_count;
        sb_state = next_sb_state;

        for (size_t i = 0; i < EnsbufferWidth; ++i) {
            for (size_t l = 0; l < StoreBufferSize; ++l) {
                line_write_pipes[i][l].s2_wen.posedge();
            }
            plru_enq_v[i].posedge();
        }
        for (size_t l = 0; l < StoreBufferSize; ++l) {
            line_mask_clean_flag[l].posedge();
        }
        plru.posedge(false);
        coh_timeout_mask.posedge();
        missq_replay_has_timeout_gen_reg.posedge();
        s0_fire_prev_reg.posedge();

        do_eviction_reg.posedge();
        sb_empty_reg.posedge();
        sb_full_reg.posedge();
        flush_empty_reg.posedge();

        fwd_uarch_drain_d1.posedge();
        mrg_uarch_drain_d1.posedge();
        mrg_uarch_drain_d2.posedge();

        should_wait_write_finish.posedge();
        out_s1_valid.posedge();
        hit_resp_fire_d1.posedge();

        for (auto& fp : fwd_pipes) {
            fp.s1_v.posedge();
            fp.s2_v.posedge();
        }
    }
}

// ============================================================================
// Legacy Compatibility Helpers (zero magic latency formulas, zero L2 header deps)
// ============================================================================

void SBuffer::syncCompatEntries() const noexcept {
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        compat_entries[i].line_addr = ptag[i] << 6;
        compat_entries[i].refill_ready_cycle = 0;
        compat_entries[i].alloc_seq = i;
        compat_entries[i].coh_count = coh_count[i];
        compat_entries[i].byte_mask = mask_ram[i];
        compat_entries[i].valid = state_vec[i].state_valid;
        compat_entries[i].inflight = state_vec[i].state_inflight;
    }
}

bool SBuffer::canAccept() const noexcept { return getCount() < StoreBufferSize; }

bool SBuffer::canAccept(uint64_t paddr) const noexcept {
    const uint64_t pt = paddr >> 6;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isActive() && ptag[i] == pt) return true;
    }
    return getCount() < StoreBufferSize;
}

bool SBuffer::hasLine(uint64_t paddr) const noexcept {
    const uint64_t pt = paddr >> 6;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isValid() && ptag[i] == pt) return true;
    }
    return false;
}

bool SBuffer::hasBytes(uint64_t paddr, size_t size) const noexcept {
    const uint64_t pt = paddr >> 6;
    const size_t off = paddr & 63ULL;
    if (off + size > 64) return false;
    const uint64_t req_mask = (size >= 64) ? ~0ULL : (((1ULL << size) - 1ULL) << off);
    uint64_t cov = 0;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isValid() && ptag[i] == pt) cov |= mask_ram[i];
    }
    return (cov & req_mask) == req_mask;
}

bool SBuffer::hasActiveLine(uint64_t paddr) const noexcept {
    const uint64_t pt = paddr >> 6;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isActive() && ptag[i] == pt) return true;
    }
    return false;
}

bool SBuffer::needsDrain() const noexcept { return getActiveCount() >= StoreBufferThreshold; }

size_t SBuffer::getCount() const noexcept {
    size_t c = 0;
    for (const auto& s : state_vec) if (s.isValid()) ++c;
    return c;
}

size_t SBuffer::getActiveCount() const noexcept {
    size_t c = 0;
    for (const auto& s : state_vec) if (s.isActive()) ++c;
    return c;
}

size_t SBuffer::getInflightCount() const noexcept {
    size_t c = 0;
    for (const auto& s : state_vec) if (s.isInflight()) ++c;
    return c;
}

const std::array<SBuffer::SBufferEntry, SBuffer::StoreBufferSize>& SBuffer::getEntries() const noexcept {
    syncCompatEntries();
    return compat_entries;
}

bool SBuffer::push(uint64_t paddr, uint64_t data, uint8_t mask) {
    if (in_reset) return false;
    const uint64_t pt = paddr >> 6;
    const size_t off = paddr & 56ULL;
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].isActive() && ptag[i] == pt) {
            mask_ram[i] |= (static_cast<uint64_t>(mask) << off);
            for (size_t b = 0; b < 8; ++b) {
                if ((mask >> b) & 1u) data_ram[i][off + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFu);
            }
            return true;
        }
    }
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (!state_vec[i].state_valid) {
            state_vec[i] = HwEntryState{true, false, false, false};
            ptag[i] = pt;
            vtag[i] = pt;
            coh_count[i] = 0;
            mask_ram[i] = static_cast<uint64_t>(mask) << off;
            for (size_t b = 0; b < 8; ++b) {
                if ((mask >> b) & 1u) data_ram[i][off + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFu);
            }
            return true;
        }
    }
    return false;
}

bool SBuffer::drainOne(uint64_t& paddr, uint64_t& data, uint8_t& mask) {
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        if (state_vec[i].state_valid) {
            paddr = ptag[i] << 6;
            data = 0;
            mask = 0xFFu;
            state_vec[i] = HwEntryState{};
            mask_ram[i] = 0;
            return true;
        }
    }
    return false;
}

void SBuffer::tick(uint64_t /*cur_cycle*/, CoupledL2* /*l2*/, DCache* /*dcache*/) {
    // Hardware two-phase evalComb()/posedge() drives cycle-exact SBuffer eviction to DCache.
}

void SBuffer::flush() {
    for (size_t i = 0; i < StoreBufferSize; ++i) {
        state_vec[i] = HwEntryState{};
        mask_ram[i] = 0;
    }
}

} // namespace gem5::kmhv3
