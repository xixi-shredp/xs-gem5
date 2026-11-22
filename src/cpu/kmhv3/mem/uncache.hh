#ifndef __CPU_KMHV3_MEM_UNCACHE_HH__
#define __CPU_KMHV3_MEM_UNCACHE_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"

namespace gem5::kmhv3 {

struct UncacheWordReq {
    uint8_t cmd = 0;        // M_XRD=0, M_XWR=1
    uint64_t addr = 0;      // 48b
    uint64_t vaddr = 0;     // 50b
    uint64_t data = 0;      // 64b
    uint8_t mask = 0;       // 8b
    uint8_t id = 0;         // 7b
    RobPtr352 robIdx{};
    bool nc = false;
    bool memBackTypeMM = false;
};

struct UncacheWordResp {
    uint64_t data = 0;
    uint8_t id = 0;
    bool nc = false;
    bool is2lq = false;
    bool denied = false;
    bool corrupt = false;
};

struct UncacheIdResp {
    uint8_t mid = 0;
    uint8_t sid = 0;
    bool is2lq = false;
    bool nc = false;
};

struct UncacheTlBundleA {
    uint8_t opcode = 0; // PutFullData=0, PutPartialData=1, Get=4
    uint8_t param = 0;
    uint8_t size = 0;   // 0..3 (1B..8B)
    uint8_t source = 0; // 4b
    uint64_t address = 0;
    bool user_memBackType_MM = false;
    bool user_memPageType_NC = false;
    uint8_t mask = 0;
    uint64_t data = 0;
    bool corrupt = false;
};

struct UncacheTlBundleD {
    uint8_t opcode = 0; // AccessAck=0, AccessAckData=1
    uint8_t param = 0;
    uint8_t size = 0;
    uint8_t source = 0;
    uint8_t sink = 0;
    bool denied = false;
    uint64_t data = 0;
    bool corrupt = false;
};

struct StoreForwardReqS0 {
    bool valid = false;
    uint64_t vaddr = 0;
    MultiFlagSqPtr sqIdx{};
    uint8_t size = 0;
    bool loadWaitBit = false;
    bool loadWaitStrict = false;
    uint8_t ssid = 0;
    bool storeSetHit = false;
    RobPtr352 waitForRobIdx{};
};

struct UncacheForwardRespS2 {
    bool valid = false;
    std::array<uint8_t, 16> forwardData{};
    uint16_t forwardMask = 0;
    bool matchInvalid = false;
};

/**
 * UncacheSubsystem: Exact 1:1 hardware model of:
 *   AddPipelineReg -> Uncache(4 entries) -> TLBuffer_9(Queue2) -> TLXbar_4 -> TLBuffer_10(Queue2) -> TLBuffer_10(Queue2)
 *   and return path: Queue2 x3 -> Uncache -> AddPipelineReg -> lsqResp!
 */
class UncacheSubsystem {
public:
    static constexpr size_t NumEntries = 4;

    enum class UState : uint8_t { Idle = 0, Inflight = 1, WaitReturn = 2 };

    struct EntryState {
        bool valid = false;
        bool inflight = false;
        bool sameCycle = false;
        bool waitSame = false;
        bool waitReturn = false;

        [[nodiscard]] bool can2Bus() const noexcept {
            return valid && !inflight && !waitSame && !waitReturn;
        }
        [[nodiscard]] bool canMerge() const noexcept {
            return valid && !inflight && !waitReturn;
        }
    };

    struct EntryData {
        uint8_t cmd = 0;
        uint64_t addr = 0;
        uint64_t vaddr = 0;
        uint64_t data = 0;
        uint8_t mask = 0;
        uint8_t id = 0;
        bool nc = false;
        bool memBackTypeMM = false;
        bool denied = false;
        bool corrupt = false;
    };

private:
    // PipelineReg between MemBlock uncacheReq/Resp and Uncache.io.lsq
    PipelineReg<UncacheWordReq> req_pipe_reg{};
    PipelineReg<UncacheWordResp> resp_pipe_reg{};

    UState u_state = UState::Idle;
    UState next_u_state = UState::Idle;

    std::array<EntryState, NumEntries> states{};
    std::array<EntryState, NumEntries> next_states{};
    std::array<EntryData, NumEntries> entries{};
    std::array<EntryData, NumEntries> next_entries{};

    // e1 idResp registers & do_uarch_drain
    Reg<bool> do_uarch_drain{false};
    Reg<bool> id_resp_v{false};
    RegEnable<UncacheIdResp> id_resp_b{};

    // Forwarding S0(fn1) -> S1(f0) -> S2(f1) pipeline (Uncache.scala:504-574)
    std::array<Reg<bool>, 3> f0_valid{};
    std::array<RegEnable<uint64_t>, 3> f0_vaddr{};
    std::array<RegEnable<uint64_t>, NumEntries> f1_fwd_data{};
    std::array<RegEnable<uint8_t>, NumEntries> f1_fwd_mask{};
    std::array<Reg<bool>, 3> f1_valid{};
    std::array<RegEnable<uint8_t>, 3> f1_fly_oh{};
    std::array<RegEnable<uint8_t>, 3> f1_idle_oh{};
    std::array<RegEnable<uint8_t>, 3> f1_vtag_oh{};
    std::array<RegEnable<uint8_t>, 3> f1_vmask_oh{};
    std::array<RegEnable<uint64_t>, 3> f1_paddr{};
    std::array<RegEnable<bool>, 3> f1_kill{};
    std::array<std::array<RegEnable<uint64_t>, NumEntries>, 3> f1_ent_addr{};

    // 3 chained Queue2 buffers on A and D (TLBuffer_9 + TLBuffer_10 + TLBuffer_10)
    ChiselQueue<UncacheTlBundleA, 2> q_a0{}, q_a1{}, q_a2{};
    ChiselQueue<UncacheTlBundleD, 2> q_d0{}, q_d1{}, q_d2{};

    static constexpr bool isContiguousAligned(uint8_t mask) noexcept {
        return mask == 0x01u || mask == 0x02u || mask == 0x04u || mask == 0x08u ||
               mask == 0x10u || mask == 0x20u || mask == 0x40u || mask == 0x80u ||
               mask == 0x03u || mask == 0x0Cu || mask == 0x30u || mask == 0xC0u ||
               mask == 0x0Fu || mask == 0xF0u || mask == 0xFFu;
    }

public:
    bool lsq_req_ready = true;
    bool lsq_id_resp_valid = false;
    UncacheIdResp lsq_id_resp_bits{};
    bool lsq_resp_valid = false;
    UncacheWordResp lsq_resp_bits{};

    bool flush_empty = true;
    bool wfi_req = false;
    [[nodiscard]] bool allNoPending() const noexcept {
        for (size_t i = 0; i < NumEntries; ++i) if (states[i].inflight) return false;
        return true;
    }
    std::array<UncacheForwardRespS2, 3> forward_s2_resp{};

    // Outer TileLink A/D (auto_inner_buffers_out)
    bool out_a_valid = false;
    UncacheTlBundleA out_a_bits{};
    bool out_d_ready = true;

    void reset() {
        req_pipe_reg.reset();
        resp_pipe_reg.reset();
        u_state = UState::Idle;
        next_u_state = UState::Idle;
        for (size_t i = 0; i < NumEntries; ++i) {
            states[i] = EntryState{};
            entries[i] = EntryData{};
        }
        next_states = states;
        next_entries = entries;
        do_uarch_drain.reset();
        id_resp_v.reset();
        for (auto& r : f0_valid) r.reset();
        for (auto& r : f1_valid) r.reset();
        q_a0.reset(); q_a1.reset(); q_a2.reset();
        q_d0.reset(); q_d1.reset(); q_d2.reset();
    }

    void evalComb(bool lsq_req_valid, const UncacheWordReq& lsq_req_bits,
                  bool lsq_resp_ready,
                  bool enable_outstanding,
                  bool flush_valid,
                  const std::array<StoreForwardReqS0, 3>& fwd_s0,
                  const std::array<uint64_t, 3>& fwd_s1_paddr,
                  const std::array<bool, 3>& fwd_s1_kill,
                  bool auto_out_a_ready,
                  bool auto_out_d_valid,
                  const UncacheTlBundleD& auto_out_d_bits) {
        next_u_state = u_state;
        next_states = states;
        next_entries = entries;

        // Clear transient sameCycle flag every cycle
        for (size_t i = 0; i < NumEntries; ++i) {
            next_states[i].sameCycle = false;
        }

        // ---------------- Return D-channel through 3 Queue2 buffers ----------------
        bool d2_in_r = false, d2_out_v = false; (void)d2_in_r; UncacheTlBundleD d2_out_b{};
        bool d1_in_r = false, d1_out_v = false; UncacheTlBundleD d1_out_b{};
        bool d0_in_r = false, mem_grant_valid = false; UncacheTlBundleD mem_grant_bits{};

        // mem_grant.ready is always true inside Uncache.scala!
        q_d0.evalComb(false, UncacheTlBundleD{}, true, d0_in_r, mem_grant_valid, mem_grant_bits);
        q_d1.evalComb(false, UncacheTlBundleD{}, d0_in_r, d1_in_r, d1_out_v, d1_out_b);
        q_d2.evalComb(auto_out_d_valid, auto_out_d_bits, d1_in_r, out_d_ready, d2_out_v, d2_out_b);
        q_d1.evalComb(d2_out_v, d2_out_b, d0_in_r, d1_in_r, d1_out_v, d1_out_b);
        q_d0.evalComb(d1_out_v, d1_out_b, true, d0_in_r, mem_grant_valid, mem_grant_bits);

        // ---------------- q0: Select entry to send to TileLink A ----------------
        bool q0_has_cand = false;
        size_t q0_idx = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (states[i].can2Bus()) { q0_has_cand = true; q0_idx = i; break; }
        }
        const bool q0_can_sent = q0_has_cand && (enable_outstanding || u_state == UState::Idle);
        UncacheTlBundleA mem_acq_bits{};
        if (q0_can_sent) {
            const auto& qe = entries[q0_idx];
            const bool is_st = (qe.cmd == MemOpCmd::M_XWR);
            const unsigned pop = static_cast<unsigned>(std::popcount(qe.mask));
            const uint8_t lg_size = (pop >= 8) ? 3 : ((pop >= 4) ? 2 : ((pop >= 2) ? 1 : 0));
            const uint64_t aligned_8b = qe.addr & ~7ULL;
            // Reconstruct exact RocketChip edge.Get / edge.Put address & mask:
            int lowest_byte = 0;
            for (int b = 0; b < 8; ++b) { if ((qe.mask >> b) & 1u) { lowest_byte = b; break; } }
            uint64_t sz_align_mask = ~((1ULL << lg_size) - 1ULL);
            uint64_t tl_addr = (aligned_8b | static_cast<uint64_t>(lowest_byte)) & sz_align_mask;

            (void)tl_addr;
            mem_acq_bits.opcode = is_st ? TLOpcodes::PutPartialData : TLOpcodes::Get;
            mem_acq_bits.param = 0;
            mem_acq_bits.size = lg_size;
            mem_acq_bits.source = static_cast<uint8_t>(q0_idx);
            mem_acq_bits.address = qe.addr;
            mem_acq_bits.user_memBackType_MM = qe.memBackTypeMM;
            mem_acq_bits.user_memPageType_NC = qe.nc;
            mem_acq_bits.mask = qe.mask;
            mem_acq_bits.data = is_st ? qe.data : 0;
            mem_acq_bits.corrupt = false;
        }

        // Forward A-channel through 3 Queue2 buffers (q_a0 -> q_a1 -> q_a2 -> out_a)
        bool a2_in_r = false;
        bool a1_in_r = false, a1_out_v = false; UncacheTlBundleA a1_out_b{};
        bool mem_acq_ready = false, a0_out_v = false; UncacheTlBundleA a0_out_b{};

        q_a2.evalComb(false, UncacheTlBundleA{}, auto_out_a_ready, a2_in_r, out_a_valid, out_a_bits);
        q_a1.evalComb(false, UncacheTlBundleA{}, a2_in_r, a1_in_r, a1_out_v, a1_out_b);
        const bool mem_acq_valid = q0_can_sent && !wfi_req;
        q_a0.evalComb(mem_acq_valid, mem_acq_bits, a1_in_r, mem_acq_ready, a0_out_v, a0_out_b);
        q_a1.evalComb(a0_out_v, a0_out_b, a2_in_r, a1_in_r, a1_out_v, a1_out_b);
        q_a2.evalComb(a1_out_v, a1_out_b, auto_out_a_ready, a2_in_r, out_a_valid, out_a_bits);

        const bool mem_acq_fire = mem_acq_valid && mem_acq_ready;
        if (mem_acq_fire) {
            next_states[q0_idx].inflight = true;
            const uint64_t q0_blk = entries[q0_idx].addr >> 3;
            for (size_t j = 0; j < NumEntries; ++j) {
                if (j != q0_idx && states[j].valid && !states[j].waitReturn &&
                    (entries[j].addr >> 3) == q0_blk) {
                    next_states[j].waitSame = true;
                }
            }
        }

        // ---------------- Return response from waitReturn entry -> resp_pipe_reg ----------------
        bool has_wait_ret = false;
        size_t ret_idx = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (states[i].valid && states[i].waitReturn) { has_wait_ret = true; ret_idx = i; break; }
        }
        UncacheWordResp raw_resp{};
        if (has_wait_ret) {
            const auto& re = entries[ret_idx];
            raw_resp.data = re.data;
            raw_resp.id = static_cast<uint8_t>(ret_idx);
            raw_resp.nc = re.nc;
            raw_resp.is2lq = (re.cmd != MemOpCmd::M_XWR);
            raw_resp.denied = re.denied;
            raw_resp.corrupt = re.corrupt;
        }
        bool raw_resp_ready = false;
        resp_pipe_reg.evalComb(has_wait_ret, raw_resp, lsq_resp_ready,
                               raw_resp_ready, lsq_resp_valid, lsq_resp_bits, false);
        const bool raw_resp_fire = has_wait_ret && raw_resp_ready;
        if (raw_resp_fire) {
            next_states[ret_idx] = EntryState{};
        }

        // Handle mem_grant (Uncache.scala:469-482: updateUncacheResp & clear waitSame!)
        if (mem_grant_valid && mem_grant_bits.source < NumEntries) {
            const size_t gid = mem_grant_bits.source;
            if (states[gid].valid && states[gid].inflight) {
                next_states[gid].inflight = false;
                next_states[gid].waitReturn = true;
                next_entries[gid].data = mem_grant_bits.data;
                next_entries[gid].denied = mem_grant_bits.denied;
                next_entries[gid].corrupt = mem_grant_bits.corrupt;
                const uint64_t freed_blk = entries[gid].addr >> 3;
                for (size_t k = 0; k < NumEntries; ++k) {
                    if (k != gid && states[k].valid && states[k].waitSame &&
                        (entries[k].addr >> 3) == freed_blk) {
                        next_states[k].waitSame = false;
                    }
                }
            }
        }

        // Update uState
        if (u_state == UState::Idle) {
            if (mem_acq_fire) next_u_state = UState::Inflight;
        } else if (u_state == UState::Inflight) {
            if (mem_grant_valid) next_u_state = UState::WaitReturn;
        } else {
            if (raw_resp_fire) next_u_state = UState::Idle;
        }

        // ---------------- e0: Accept request from req_pipe_reg ----------------
        bool e0_valid = false;
        UncacheWordReq e0_req{};
        // First inspect req_pipe_reg output to compute e0_ready
        e0_valid = req_pipe_reg.valid.read();
        e0_req   = req_pipe_reg.bits.read();

        bool any_reject = false;
        bool can_merge = false;
        size_t merge_idx = 0;
        bool alloc_wait_same = false;
        bool has_free = false;
        size_t alloc_idx = 0;

        for (size_t i = 0; i < NumEntries; ++i) {
            if (!states[i].valid) {
                if (!has_free) { has_free = true; alloc_idx = i; }
            } else if (e0_valid && (entries[i].addr >> 3) == (e0_req.addr >> 3)) {
                bool m1 = ((e0_req.vaddr >> 3) == (entries[i].vaddr >> 3)) &&
                          (e0_req.cmd == entries[i].cmd) && e0_req.nc && entries[i].nc &&
                          (e0_req.memBackTypeMM == entries[i].memBackTypeMM) &&
                          isContiguousAligned(e0_req.mask | entries[i].mask) &&
                          !((mem_grant_valid && mem_grant_bits.source == i) || states[i].waitReturn);
                bool m2 = states[i].canMerge() && !(q0_can_sent && q0_idx == i);
                if (!m1) any_reject = true;
                else if (m2 && !can_merge) { can_merge = true; merge_idx = i; }
                else if (!m2) alloc_wait_same = true;
            }
        }

        const bool e0_reject = do_uarch_drain.read() || (!can_merge && !has_free) || any_reject;
        const bool e0_ready = !e0_reject;
        req_pipe_reg.evalComb(lsq_req_valid, lsq_req_bits, e0_ready,
                              lsq_req_ready, e0_valid, e0_req, false);

        const bool e0_fire = e0_valid && e0_ready;
        const uint8_t e0_sid = static_cast<uint8_t>(can_merge ? merge_idx : alloc_idx);
        if (can_merge && e0_valid && !e0_reject) {
            auto& me = next_entries[merge_idx];
            for (int b = 0; b < 8; ++b) {
                if ((e0_req.mask >> b) & 1u) {
                    uint64_t byte_mask = 0xFFULL << (b * 8);
                    me.data = (me.data & ~byte_mask) | (e0_req.data & byte_mask);
                }
            }
            me.mask |= e0_req.mask;
            for (int b = 0; b < 8; ++b) {
                if ((me.mask >> b) & 1u) {
                    me.addr  = (me.addr & ~7ULL)  | static_cast<uint64_t>(b);
                    me.vaddr = (me.vaddr & ~7ULL) | static_cast<uint64_t>(b);
                    break;
                }
            }
        } else if (has_free && e0_fire) {
            next_entries[alloc_idx] = EntryData{
                e0_req.cmd, e0_req.addr, e0_req.vaddr,
                e0_req.data, e0_req.mask, e0_req.id,
                e0_req.nc, e0_req.memBackTypeMM, false, false
            };
            next_states[alloc_idx] = EntryState{true, false, true, alloc_wait_same, false};
        }

        // e1 idResp
        lsq_id_resp_valid = id_resp_v.read();
        lsq_id_resp_bits  = id_resp_b.read();
        id_resp_v.write(e0_fire);
        id_resp_b.update(UncacheIdResp{
            e0_req.id, e0_sid, (e0_req.cmd != MemOpCmd::M_XWR), e0_req.nc
        }, e0_fire);

        // flush.empty
        bool all_inv = true;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (states[i].valid) all_inv = false;
        }
        flush_empty = all_inv;

        // ---------------- Forwarding fn1(S0) -> f0(S1) -> f1(S2) (Uncache.scala:504-574) ----------------
        for (size_t w = 0; w < NumEntries; ++w) {
            bool f0_val_w = states[w].valid && (entries[w].cmd == MemOpCmd::M_XWR);
            f1_fwd_data[w].update(entries[w].data, f0_val_w);
            f1_fwd_mask[w].update(entries[w].mask, f0_val_w);
        }
        for (size_t p = 0; p < 3; ++p) {
            // S2 (f1) response from latched f1 registers
            UncacheForwardRespS2 r2{};
            const bool f1_v = f1_valid[p].read();
            r2.valid = f1_v;
            uint64_t fly_data = 0, idle_data = 0;
            uint8_t fly_mask = 0, idle_mask = 0;
            for (size_t w = 0; w < NumEntries; ++w) {
                if ((f1_fly_oh[p].read() >> w) & 1u) {
                    fly_data |= f1_fwd_data[w].read();
                    fly_mask |= f1_fwd_mask[w].read();
                }
                if ((f1_idle_oh[p].read() >> w) & 1u) {
                    idle_data |= f1_fwd_data[w].read();
                    idle_mask |= f1_fwd_mask[w].read();
                }
            }
            uint64_t merged_data = fly_data;
            uint8_t merged_mask = fly_mask | idle_mask;
            for (int b = 0; b < 8; ++b) {
                if ((idle_mask >> b) & 1u) {
                    uint64_t bm = 0xFFULL << (b * 8);
                    merged_data = (merged_data & ~bm) | (idle_data & bm);
                }
            }
            const bool hi_half = ((f1_paddr[p].read() >> 3) & 1ULL) != 0;
            uint16_t mask16 = hi_half ? (static_cast<uint16_t>(merged_mask) << 8) : static_cast<uint16_t>(merged_mask);
            for (size_t b = 0; b < 8; ++b) {
                uint8_t byte_val = static_cast<uint8_t>((merged_data >> (b * 8)) & 0xFFu);
                r2.forwardData[b]     = byte_val;
                r2.forwardData[b + 8] = byte_val;
            }
            r2.forwardMask = f1_v ? mask16 : 0;

            bool mismatch = false;
            const bool fv = f1_v && !f1_kill[p].read();
            for (size_t w = 0; w < NumEntries; ++w) {
                bool pm = ((f1_ent_addr[p][w].read() >> 3) == (f1_paddr[p].read() >> 3));
                bool vm = ((f1_vtag_oh[p].read() >> w) & 1u) != 0;
                bool val_w = ((f1_vmask_oh[p].read() >> w) & 1u) != 0;
                if (fv && val_w && (pm != vm)) mismatch = true;
            }
            r2.matchInvalid = mismatch;
            forward_s2_resp[p] = r2;

            // S1 (f0) vaddr CAM match -> latch into f1
            const bool f0_v = f0_valid[p].read();
            const uint64_t f0_va = f0_vaddr[p].read();
            uint8_t fly_oh = 0, idle_oh = 0, vtag_oh = 0, vmask_oh = 0;
            for (size_t w = 0; w < NumEntries; ++w) {
                bool store_valid = states[w].valid && (entries[w].cmd == MemOpCmd::M_XWR);
                if (store_valid) vmask_oh |= static_cast<uint8_t>(1u << w);
                if (((entries[w].vaddr & ((1ULL << 50) - 1ULL)) >> 3) == ((f0_va & ((1ULL << 50) - 1ULL)) >> 3)) {
                    vtag_oh |= static_cast<uint8_t>(1u << w);
                    if (store_valid && f0_v && (states[w].inflight || states[w].waitReturn))
                        fly_oh |= static_cast<uint8_t>(1u << w);
                    if (store_valid && f0_v && !states[w].inflight && !states[w].waitReturn)
                        idle_oh |= static_cast<uint8_t>(1u << w);
                }
                f1_ent_addr[p][w].update(entries[w].addr, f0_v);
            }
            f1_valid[p].write(f0_v);
            f1_fly_oh[p].update(fly_oh, f0_v);
            f1_idle_oh[p].update(idle_oh, f0_v);
            f1_vtag_oh[p].update(vtag_oh, f0_v);
            f1_vmask_oh[p].update(vmask_oh, f0_v);
            f1_paddr[p].update(fwd_s1_paddr[p], f0_v);
            f1_kill[p].update(fwd_s1_kill[p], f0_v);

            // S0 (fn1) -> latch into f0
            f0_valid[p].write(fwd_s0[p].valid);
            f0_vaddr[p].update(fwd_s0[p].vaddr, fwd_s0[p].valid);
        }
        const bool f1_need_drain = (forward_s2_resp[0].matchInvalid || forward_s2_resp[1].matchInvalid ||
                                    forward_s2_resp[2].matchInvalid) && !all_inv;
        do_uarch_drain.write((f1_need_drain || flush_valid) && !all_inv);
    }

    void posedge(bool in_reset = false) {
        req_pipe_reg.posedge(in_reset);
        resp_pipe_reg.posedge(in_reset);
        id_resp_b.posedge();
        for (size_t w = 0; w < NumEntries; ++w) {
            f1_fwd_data[w].posedge();
            f1_fwd_mask[w].posedge();
        }
        for (size_t p = 0; p < 3; ++p) {
            f0_vaddr[p].posedge();
            f1_fly_oh[p].posedge();
            f1_idle_oh[p].posedge();
            f1_vtag_oh[p].posedge();
            f1_vmask_oh[p].posedge();
            f1_paddr[p].posedge();
            f1_kill[p].posedge();
            for (size_t w = 0; w < NumEntries; ++w) f1_ent_addr[p][w].posedge();
        }
        q_a0.posedge(in_reset); q_a1.posedge(in_reset); q_a2.posedge(in_reset);
        q_d0.posedge(in_reset); q_d1.posedge(in_reset); q_d2.posedge(in_reset);

        entries = next_entries;
        if (in_reset) {
            u_state = UState::Idle;
            for (auto& s : states) s = EntryState{};
            do_uarch_drain.reset();
            id_resp_v.reset();
            for (auto& r : f0_valid) r.reset();
        for (auto& r : f1_valid) r.reset();
        } else {
            u_state = next_u_state;
            states = next_states;
            do_uarch_drain.posedge();
            id_resp_v.posedge();
            for (auto& r : f0_valid) r.posedge();
            for (auto& r : f1_valid) r.posedge();
        }
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_UNCACHE_HH__
