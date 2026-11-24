#ifndef __CPU_KMHV3_MEM_L2TLB_HH__
#define __CPU_KMHV3_MEM_L2TLB_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"
#include "cpu/kmhv3/mem/ptw.hh"

namespace gem5::kmhv3 {

struct L2TlbInnerReq {
    uint64_t vpn = 0;     // 38b
    uint8_t s2xlate = 0;  // 2b
    uint8_t source = 0;   // 0: ITLB, 1: DTLB, 2: Prefetch
};

struct PtwTlBundleA {
    uint8_t opcode = TLOpcodes::Get; // 4
    uint8_t param = 0;
    uint8_t size = 6;                // 2^6 = 64B
    uint8_t source = 0;              // 4b [0..15]
    uint64_t address = 0;            // 48b (64B-aligned)
    uint8_t user_reqSource = MemReqSrc::PTW; // 7
    uint32_t mask = 0xFFFFFFFFu;
    std::array<uint64_t, 4> data{};
    bool corrupt = false;
};

struct PtwTlBundleD {
    uint8_t opcode = 0; // AccessAckData=1, GrantData=5
    uint8_t param = 0;
    uint8_t size = 6;
    uint8_t source = 0; // 4b
    uint16_t sink = 0;
    bool denied = false;
    bool corrupt = false;
    std::array<uint64_t, 4> data{}; // 256-bit beat
};

/**
 * PTWRepeaterNB: Exact 1:1 match with Repeater.scala (used for itlbRepeater3, passReady=false, FenceDelay=2).
 */
template <size_t FenceDelay = 2>
class PTWRepeaterNB {
private:
    DelayN<bool, FenceDelay> flush_delay{false};
    RegEnable<TlbToPtwReq> req_reg{};
    ValidHold sent_sw{false};

    RegEnable<PtwSectorRespBundle> resp_reg{};
    ValidHold recv_sw{false};

public:
    bool tlb_req_ready = true;
    bool ptw_req_valid = false;
    TlbToPtwReq ptw_req_bits{};

    bool ptw_resp_ready = true;
    bool tlb_resp_valid = false;
    PtwSectorRespBundle tlb_resp_bits{};

    void reset() {
        flush_delay.reset(false);
        sent_sw.reset();
        recv_sw.reset();
    }

    void evalComb(bool tlb_req_valid, const TlbToPtwReq& tlb_req_in,
                  bool ptw_req_ready,
                  bool ptw_resp_valid, const PtwSectorRespBundle& ptw_resp_in,
                  bool tlb_resp_ready,
                  bool raw_flush) {
        const bool flush = flush_delay.evalComb(raw_flush);
        const bool q_sent = sent_sw.valid();
        const bool q_recv = recv_sw.valid();

        tlb_req_ready = !q_sent;
        ptw_req_valid = q_sent;
        ptw_req_bits  = req_reg.read();

        ptw_resp_ready = !q_recv;
        tlb_resp_valid = q_recv;
        tlb_resp_bits  = resp_reg.read();

        const bool req_in_fire  = tlb_req_valid && tlb_req_ready;
        const bool ptw_req_fire = ptw_req_valid && ptw_req_ready;
        const bool ptw_rsp_fire = ptw_resp_valid && ptw_resp_ready;
        const bool tlb_rsp_fire = tlb_resp_valid && tlb_resp_ready;

        req_reg.update(tlb_req_in, req_in_fire);
        (void)sent_sw.evalComb(req_in_fire, ptw_req_fire || flush, false);

        resp_reg.update(ptw_resp_in, ptw_rsp_fire);
        (void)recv_sw.evalComb(ptw_rsp_fire, tlb_rsp_fire || flush, false);
    }

    void posedge(bool in_reset = false) {
        flush_delay.posedge();
        req_reg.posedge();
        resp_reg.posedge();
        if (in_reset) {
            sent_sw.reset();
            recv_sw.reset();
        } else {
            sent_sw.posedge();
            recv_sw.posedge();
        }
    }
};

/**
 * PTWFilterEntry<Width, Size, HasHint>: Exact 1:1 match with Repeater.scala PTWFilterEntry.
 * Note firstValidIndex iterates 0..Size-1 overwriting index, so it picks the LAST matching index!
 */
template <size_t Width, size_t Size, bool HasHint = false>
class PTWFilterEntry {
private:
    std::array<bool, Size> v{};
    std::array<bool, Size> sent{};
    std::array<uint64_t, Size> vpn{};
    std::array<uint8_t, Size> s2xlate{};
    std::array<bool, Size> getGpa{};
    std::array<bool, Size> memidx_ld{};
    std::array<bool, Size> memidx_st{};
    std::array<uint8_t, Size> memidx_idx{};

    std::array<bool, Size> next_v{};
    std::array<bool, Size> next_sent{};
    std::array<uint64_t, Size> next_vpn{};
    std::array<uint8_t, Size> next_s2xlate{};
    std::array<bool, Size> next_getGpa{};
    std::array<bool, Size> next_memidx_ld{};
    std::array<bool, Size> next_memidx_st{};
    std::array<uint8_t, Size> next_memidx_idx{};

    static size_t lastMatchIndex(const bool* arr, size_t len, bool target) noexcept {
        size_t idx = 0;
        for (size_t i = 0; i < len; ++i) {
            if (arr[i] == target) idx = i;
        }
        return idx;
    }

public:
    bool ptw_req_valid = false;
    uint64_t ptw_req_vpn = 0;
    uint8_t ptw_req_s2xlate = 0;

    bool refill = false;
    bool out_getGpa = false;
    bool out_memidx_ld = false;
    bool out_memidx_st = false;
    uint8_t out_memidx_idx = 0;
    TlbHintBundle hint_out{};

    void reset() {
        v.fill(false);
        sent.fill(false);
        next_v = v;
        next_sent = sent;
    }

    void evalComb(const std::array<TlbToPtwReq, Width>& reqs,
                  bool ptw_req_ready,
                  bool ptw_resp_valid, const PtwSectorRespBundle& ptw_resp_bits,
                  bool flush,
                  const MemTlbCsrBundle& csr) {
        next_v = v;
        next_sent = sent;
        next_vpn = vpn;
        next_s2xlate = s2xlate;
        next_getGpa = getGpa;
        next_memidx_ld = memidx_ld;
        next_memidx_st = memidx_st;
        next_memidx_idx = memidx_idx;

        std::array<bool, Size> resp_entry_match{};
        bool any_resp_entry_match = false;
        size_t resp_match_cnt = 0;
        for (size_t i = 0; i < Size; ++i) {
            resp_entry_match[i] = v[i] && (s2xlate[i] == ptw_resp_bits.s2xlate) &&
                ptw_resp_bits.hit(vpn[i], csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
            if (resp_entry_match[i]) {
                any_resp_entry_match = true;
                ++resp_match_cnt;
            }
        }
        const size_t resp_match_first = lastMatchIndex(resp_entry_match.data(), Size, true);
        refill = ptw_resp_valid && any_resp_entry_match;

        std::array<bool, Width> resp_req_match{};
        for (size_t i = 0; i < Width; ++i) {
            resp_req_match[i] = ptw_resp_valid && (reqs[i].s2xlate == ptw_resp_bits.s2xlate) &&
                ptw_resp_bits.hit(reqs[i].vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
        }

        const size_t step = Size / Width;
        std::array<bool, Width> canenq{};
        std::array<size_t, Width> enqidx{};
        for (size_t i = 0; i < Width - 1; ++i) {
            bool all_v = true;
            for (size_t k = i * step; k < (i + 1) * step; ++k) all_v = all_v && v[k];
            canenq[i] = !all_v;
            enqidx[i] = lastMatchIndex(&v[i * step], step, false) + i * step;
        }
        {
            const size_t base = (Width - 1) * step;
            const size_t rem = Size - base;
            bool all_v = true;
            for (size_t k = base; k < Size; ++k) all_v = all_v && v[k];
            canenq[Width - 1] = !all_v;
            enqidx[Width - 1] = lastMatchIndex(&v[base], rem, false) + base;
        }

        std::array<bool, Width> enqvalid{};
        for (size_t i = 0; i < Width; ++i) {
            std::array<bool, Size> ematch{};
            bool any_ematch = false;
            for (size_t k = 0; k < Size; ++k) {
                ematch[k] = v[k] && (s2xlate[k] == reqs[i].s2xlate) && (vpn[k] == reqs[i].vpn);
                if (ematch[k]) any_ematch = true;
            }
            const size_t ematch_idx = lastMatchIndex(ematch.data(), Size, true);
            enqvalid[i] = reqs[i].valid && !resp_req_match[i] && !any_ematch && canenq[i];
            if (!enqvalid[i]) {
                enqidx[i] = ematch_idx;
            }
            for (size_t j = 0; j < i; ++j) {
                bool new_match = (reqs[i].vpn == reqs[j].vpn) && (reqs[i].s2xlate == reqs[j].s2xlate);
                if (new_match && reqs[j].valid) {
                    enqidx[i] = enqidx[j];
                    canenq[i] = canenq[j];
                    enqvalid[i] = false;
                }
            }
            if (enqvalid[i]) {
                const size_t idx = enqidx[i];
                next_v[idx] = true;
                next_sent[idx] = false;
                next_vpn[idx] = reqs[i].vpn;
                next_s2xlate[idx] = reqs[i].s2xlate;
                next_getGpa[idx] = reqs[i].getGpa;
                next_memidx_ld[idx] = reqs[i].memidx_is_ld;
                next_memidx_st[idx] = reqs[i].memidx_is_st;
                next_memidx_idx[idx] = reqs[i].memidx_idx;
            }
        }

        std::array<bool, Size> issue_vec{};
        bool can_issue = false;
        for (size_t k = 0; k < Size; ++k) {
            issue_vec[k] = v[k] && !sent[k];
            if (issue_vec[k]) can_issue = true;
        }
        const size_t issue_idx = lastMatchIndex(issue_vec.data(), Size, true);
        ptw_req_valid = can_issue;
        ptw_req_vpn = vpn[issue_idx];
        ptw_req_s2xlate = s2xlate[issue_idx];
        if (ptw_req_valid && ptw_req_ready) {
            next_sent[issue_idx] = true;
        }

        out_getGpa = false;
        out_memidx_ld = false;
        out_memidx_st = false;
        out_memidx_idx = 0;
        if (ptw_resp_valid) {
            for (size_t k = 0; k < Size; ++k) {
                if (resp_entry_match[k]) next_v[k] = false;
            }
            out_getGpa = getGpa[resp_match_first];
            out_memidx_ld = memidx_ld[resp_match_first];
            out_memidx_st = memidx_st[resp_match_first];
            out_memidx_idx = memidx_idx[resp_match_first];
        }

        if (flush) {
            next_v.fill(false);
        }

        hint_out = TlbHintBundle{};
        if constexpr (HasHint) {
            for (size_t i = 0; i < 3 && i < Width; ++i) {
                hint_out.req[i].id = static_cast<uint8_t>(enqidx[i]);
                hint_out.req[i].full = !canenq[i] || resp_req_match[i];
            }
            hint_out.resp_valid = refill;
            hint_out.resp_id = static_cast<uint8_t>(resp_match_first);
            hint_out.resp_replay_all = (resp_match_cnt > 1);
        }
    }

    void posedge(bool in_reset = false) {
        vpn = next_vpn;
        s2xlate = next_s2xlate;
        getGpa = next_getGpa;
        memidx_ld = next_memidx_ld;
        memidx_st = next_memidx_st;
        memidx_idx = next_memidx_idx;
        if (in_reset) {
            v.fill(false);
            sent.fill(false);
        } else {
            v = next_v;
            sent = next_sent;
        }
    }
};

/**
 * PTWNewFilter: Exact 1:1 match with Repeater.scala PTWNewFilter (9 DTLB ports -> load/store/pf filters -> RRArbiterInit(3)).
 */
class PTWNewFilter {
private:
    PTWFilterEntry<4, 16, true> load_filter{};
    PTWFilterEntry<2, 8, false> store_filter{};
    PTWFilterEntry<3, 16, false> pf_filter{};
    RRArbiterInit<3> ptw_arb{};

    DelayN<bool, 2> flush_delay{false};
    Reg<bool> filter_ptw_resp_v{false};
    RegEnable<PtwSectorRespBundle> ptw_resp_reg{};

    // 1-cycle registered TlbHintIO (Repeater.scala:388-393)
    std::array<Reg<TlbHintReq>, 3> hint_req_regs{};
    Reg<bool> hint_resp_v_reg{false};
    RegEnable<uint8_t> hint_resp_id_reg{0};
    RegEnable<bool> hint_resp_all_reg{false};

public:
    std::array<bool, 9> tlb_req_ready{};
    bool tlb_resp_valid = false;
    PtwSectorRespBundle tlb_resp_data{};
    uint16_t tlb_resp_vec = 0;
    uint16_t tlb_resp_gpa = 0;

    bool ptw_req_valid = false;
    TlbToPtwReq ptw_req_bits{};
    bool ptw_resp_ready = true;
    TlbHintBundle hint_out{};

    void reset() {
        load_filter.reset();
        store_filter.reset();
        pf_filter.reset();
        ptw_arb.reset();
        flush_delay.reset(false);
        filter_ptw_resp_v.reset();
        for (auto& r : hint_req_regs) r.reset();
        hint_resp_v_reg.reset();
    }

    void evalComb(const std::array<TlbToPtwReq, 9>& tlb_reqs,
                  bool ptw_req_ready,
                  bool ptw_resp_valid, const PtwSectorRespBundle& ptw_resp_in,
                  const MemSfenceBundle& sfence,
                  const MemTlbCsrBundle& csr) {
        tlb_req_ready.fill(true);
        ptw_resp_ready = true;

        const bool raw_flush = sfence.valid || csr.satp_changed || csr.vsatp_changed ||
                               csr.hgatp_changed || csr.priv_virt_changed;
        const bool flush = flush_delay.evalComb(raw_flush);

        std::array<TlbToPtwReq, 4> ld_r{tlb_reqs[0], tlb_reqs[1], tlb_reqs[2], tlb_reqs[3]};
        std::array<TlbToPtwReq, 2> st_r{tlb_reqs[4], tlb_reqs[5]};
        std::array<TlbToPtwReq, 3> pf_r{tlb_reqs[6], tlb_reqs[7], tlb_reqs[8]};

        // First evaluate filters with dummy ready=false to get candidate valid signals for RRArbiterInit,
        // then re-evaluate with exact RRArbiterInit grant ready!
        load_filter.evalComb(ld_r, false, filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);
        store_filter.evalComb(st_r, false, filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);
        pf_filter.evalComb(pf_r, false, filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);

        std::array<bool, 3> arb_in_v{load_filter.ptw_req_valid, store_filter.ptw_req_valid, pf_filter.ptw_req_valid};
        std::array<bool, 3> arb_in_r{};
        bool arb_out_v = false;
        size_t arb_chosen = 0;
        ptw_arb.evalComb(arb_in_v, ptw_req_ready, arb_in_r, arb_out_v, arb_chosen);

        load_filter.evalComb(ld_r, arb_in_r[0], filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);
        store_filter.evalComb(st_r, arb_in_r[1], filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);
        pf_filter.evalComb(pf_r, arb_in_r[2], filter_ptw_resp_v.read(), ptw_resp_reg.read(), flush, csr);

        ptw_req_valid = arb_out_v;
        ptw_req_bits = TlbToPtwReq{};
        ptw_req_bits.valid = arb_out_v;
        if (arb_chosen == 0) {
            ptw_req_bits.vpn = load_filter.ptw_req_vpn;
            ptw_req_bits.s2xlate = load_filter.ptw_req_s2xlate;
        } else if (arb_chosen == 1) {
            ptw_req_bits.vpn = store_filter.ptw_req_vpn;
            ptw_req_bits.s2xlate = store_filter.ptw_req_s2xlate;
        } else {
            ptw_req_bits.vpn = pf_filter.ptw_req_vpn;
            ptw_req_bits.s2xlate = pf_filter.ptw_req_s2xlate;
        }

        tlb_resp_valid = load_filter.refill || store_filter.refill || pf_filter.refill;
        tlb_resp_data  = ptw_resp_reg.read();
        tlb_resp_vec   = 0;
        tlb_resp_gpa   = 0;
        if (load_filter.refill) {
            tlb_resp_vec |= (1u << 0);
            if (load_filter.out_getGpa) tlb_resp_gpa |= (1u << 0);
            tlb_resp_data.memidx_is_ld = load_filter.out_memidx_ld;
            tlb_resp_data.memidx_is_st = load_filter.out_memidx_st;
            tlb_resp_data.memidx_idx   = load_filter.out_memidx_idx;
        }
        if (store_filter.refill) {
            tlb_resp_vec |= (1u << 4);
            if (store_filter.out_getGpa) tlb_resp_gpa |= (1u << 4);
            tlb_resp_data.memidx_is_ld = store_filter.out_memidx_ld;
            tlb_resp_data.memidx_is_st = store_filter.out_memidx_st;
            tlb_resp_data.memidx_idx   = store_filter.out_memidx_idx;
        }
        if (pf_filter.refill) {
            tlb_resp_vec |= (1u << 6);
            if (pf_filter.out_getGpa) tlb_resp_gpa |= (1u << 6);
            tlb_resp_data.memidx_is_ld = false;
            tlb_resp_data.memidx_is_st = false;
            tlb_resp_data.memidx_idx   = 0;
        }

        // Registered TlbHintIO output
        for (size_t i = 0; i < 3; ++i) {
            hint_out.req[i] = hint_req_regs[i].read();
            hint_req_regs[i].write(load_filter.hint_out.req[i]);
        }
        hint_out.resp_valid = hint_resp_v_reg.read();
        hint_out.resp_id    = hint_resp_id_reg.read();
        hint_out.resp_replay_all = hint_resp_all_reg.read();

        hint_resp_v_reg.write(load_filter.hint_out.resp_valid);
        hint_resp_id_reg.update(load_filter.hint_out.resp_id, load_filter.hint_out.resp_valid);
        hint_resp_all_reg.update(load_filter.hint_out.resp_replay_all, load_filter.hint_out.resp_valid);

        filter_ptw_resp_v.write(ptw_resp_valid);
        ptw_resp_reg.update(ptw_resp_in, ptw_resp_valid);
    }

    void posedge(bool in_reset = false) {
        load_filter.posedge(in_reset);
        store_filter.posedge(in_reset);
        pf_filter.posedge(in_reset);
        ptw_arb.posedge(in_reset);
        flush_delay.posedge();
        ptw_resp_reg.posedge();
        for (auto& r : hint_req_regs) r.posedge();
        hint_resp_id_reg.posedge();
        hint_resp_all_reg.posedge();
        if (in_reset) {
            filter_ptw_resp_v.reset();
            hint_resp_v_reg.reset();
        } else {
            filter_ptw_resp_v.posedge();
            hint_resp_v_reg.posedge();
        }
    }
};

/**
 * L2TLBWrapper: Exact 1:1 hardware L2TLB + PtwCache (3-stage) + MissQueue + L2TlbPrefetch + PTW + LLPTW(6) + TLBuffer_6.
 * Mirrors L2TLB.scala, PageTableCache.scala, L2TLBMissQueue.scala, L2TlbPrefetch.scala, and PageTableWalker.scala.
 */
class L2TLBWrapper {
public:
    static constexpr size_t MissQueueSize = 40;
    static constexpr size_t LLPTWSize     = 6;
    static constexpr size_t MemReqWidth   = 16; // 0..5: LLPTW, 6: PTW, 7: HPTW, 8..15: Bitmap

    struct CacheReq {
        L2TlbInnerReq req_info{};
        bool isFirst = false;
        bool isHptwReq = false;
        uint8_t hptwId = 0;
    };

    struct CacheStageResult {
        CacheReq req{};
        bool hit = false;
        bool l0Hit = false;
        bool spHit = false;
        bool prefetch = false;
        bool l3Hit = false;
        bool l2Hit = false;
        bool l1Hit = false;
        uint8_t l3HitWay = 0;
        uint8_t l2HitWay = 0;
        uint8_t l1HitWay = 0;
        uint8_t l0HitWay = 0;
        uint8_t spHitWay = 0;
        uint64_t ppn = 0;
        std::array<bool, 4> bypassed{};
        PtwSectorRespBundle sector_resp{};
    };

    struct MqEntry {
        L2TlbInnerReq req_info{};
        bool isLLptw = false;
    };

    enum class LLState : uint8_t {
        Idle = 0,
        AddrCheck = 1,
        MemReq = 2,
        MemWaiting = 3,
        MemOut = 4,
        Cache = 5
    };

    struct LLEntry {
        L2TlbInnerReq req_info{};
        uint64_t ppn = 0;
        uint8_t wait_id = 0;
        bool af = false;
    };

    PTW ptw_fsm{};
    bool wfi_req_d1 = false;
    [[nodiscard]] bool hasWaitingResp() const noexcept {
        for (bool w : waiting_resp) if (w) return true;
        return false;
    }

private:
    // 2-cycle sfence/csr delay inside L2TLBImp (DelayN(1) + RegNext)
    DelayN<MemSfenceBundle, 2> sfence_dup{};
    DelayN<MemTlbCsrBundle, 2> csr_dup{};
    PMPModule l2_pmp{};

    // tlbCounter
    Reg<uint8_t> tlb_counter{0};

    // PtwCache storage: L3 (16), L2 (16), L1 (4x2=8), L0 (64x4=256), SP (16)
    struct NonLeafPteEntry {
        bool valid = false;
        uint64_t tag = 0;
        uint16_t asid = 0;
        uint8_t s2xlate = 0;
        uint64_t ppn = 0;
        bool perm_g = false;
        bool prefetched = false;
    };
    struct LeafSectorCacheEntry {
        bool valid = false;
        uint64_t tag_sector = 0; // vpn >> 3
        uint16_t asid = 0;
        uint8_t s2xlate = 0;
        uint8_t level = 0; // 0 for L0, 1/2/3 for SP
        std::array<uint64_t, 8> raw_ptes{};
        bool prefetched = false;
    };
    std::array<NonLeafPteEntry, 16> l3_cache{};
    std::array<NonLeafPteEntry, 16> l2_cache{};
    std::array<std::array<NonLeafPteEntry, 2>, 4> l1_cache{}; // 4 sets x 2 ways, each stores 8 PDEs? Store per-PDE or sector:
    struct L1SectorEntry {
        bool valid = false;
        uint64_t tag_sector = 0; // (vpn >> 9) >> 3
        uint16_t asid = 0;
        uint8_t s2xlate = 0;
        std::array<uint64_t, 8> raw_ptes{};
        bool prefetched = false;
    };
    std::array<std::array<L1SectorEntry, 2>, 4> l1_sec_cache{};
    std::array<std::array<LeafSectorCacheEntry, 4>, 64> l0_cache{};
    std::array<LeafSectorCacheEntry, 16> sp_cache{};
    MemPseudoLRU<16> l3_plru{};
    MemPseudoLRU<16> l2_plru{};
    std::array<MemPseudoLRU<2>, 4> l1_plru{};
    std::array<MemPseudoLRU<4>, 64> l0_plru{};
    MemPseudoLRU<16> sp_plru{};

    bool next_l3_hit_touch = false; uint8_t next_l3_hit_way = 0;
    bool next_l2_hit_touch = false; uint8_t next_l2_hit_way = 0;
    bool next_sp_hit_touch = false; uint8_t next_sp_hit_way = 0;
    bool next_l1_hit_touch = false; uint8_t next_l1_hit_set = 0; uint8_t next_l1_hit_way = 0;
    bool next_l0_hit_touch = false; uint8_t next_l0_hit_set = 0; uint8_t next_l0_hit_way = 0;

    // PtwCache 3-stage PipelineConnect (stageDelay, stageCheck, stageResp)
    Reg<bool> c_s1_v{false}, c_s2_v{false}, c_s3_v{false};
    Reg<bool> c_s1_v1cycle{false}, c_s2_v1cycle{false};
    std::array<Reg<bool>, 4> c_s1_byp_reg{}, c_s2_byp_reg{};
    RegEnable<CacheStageResult> c_s1_res{}, c_s2_res{};
    RegEnable<CacheStageResult> c_s3_res{};
    // Refill 1-cycle register (cache.io.refill.valid = GatedValidRegNext(refill_valid))
    Reg<bool> cache_refill_v{false};
    RegEnable<L2TlbInnerReq> cache_refill_info{};
    RegEnable<uint8_t> cache_refill_level{0};
    RegEnable<std::array<uint64_t, 8>> cache_refill_ptes{};

    // MissQueue (40 entries) + BlockHelper(3)
    ChiselQueue<MqEntry, MissQueueSize> miss_queue{};
    Reg<uint8_t> blockmq_cnt{0};
    Reg<bool> blockmq_valid{false};
    Reg<bool> blockmq_work{true};

    // L2TlbPrefetch (OldRecordSize = 4)
    std::array<uint64_t, 4> pf_old_reqs{};
    std::array<bool, 4> pf_old_v{};
    uint8_t pf_old_idx = 0;
    RegEnable<uint64_t> pf_next_req{0};
    ValidHold pf_v_sw{false};

    // LLPTW (6 entries)
    std::array<LLState, LLPTWSize> ll_state{};
    std::array<LLState, LLPTWSize> next_ll_state{};
    std::array<LLEntry, LLPTWSize> ll_entries{};
    std::array<LLEntry, LLPTWSize> next_ll_entries{};
    RRArbiterInit<LLPTWSize> ll_mem_arb{};
    Reg<uint8_t> ll_enq_ptr_reg{0};
    Reg<bool> ll_need_addr_check{false};
    RegEnable<uint64_t> ll_addr_reg{0};

    // Memory interface tracking (16 sources)
    std::array<bool, MemReqWidth> waiting_resp{};
    std::array<bool, MemReqWidth> flush_latch{};
    std::array<uint8_t, MemReqWidth> req_addr_low{};
    std::array<bool, MemReqWidth> next_waiting_resp{};
    std::array<bool, MemReqWidth> next_flush_latch{};
    std::array<uint8_t, MemReqWidth> next_req_addr_low{};

    Reg<uint8_t> d_beat_cnt{0}; // 0 for beat 0, 1 for beat 1 (64B = 2 x 256b beats)
    std::array<uint64_t, 8> refill_data_64b{};
    std::array<uint64_t, 8> next_refill_data_64b{};
    RegEnable<uint64_t> ptw_resp_pte_reg{0};
    RegEnable<uint8_t> ptw_refill_level_reg{0};
    std::array<std::array<uint64_t, 8>, LLPTWSize> ll_resp_sector_reg{};
    std::array<std::array<uint64_t, 8>, LLPTWSize> next_ll_resp_sector_reg{};

    // TLBuffer_6 (Queue2 on A, Queue2 on D)
    ChiselQueue<PtwTlBundleA, 2> tl_buf_a{};
    ChiselQueue<PtwTlBundleD, 2> tl_buf_d{};

    bool next_do_refill_commit = false;
    L2TlbInnerReq next_refill_commit_info{};
    uint8_t next_refill_commit_level = 0;
    std::array<uint64_t, 8> next_refill_commit_ptes{};

    std::array<uint64_t, 4> next_pf_old_reqs{};
    std::array<bool, 4> next_pf_old_v{};
    uint8_t next_pf_old_idx = 0;

    [[nodiscard]] CacheStageResult lookupCache(const CacheReq& r, const MemTlbCsrBundle& csr) const noexcept {
        CacheStageResult out{};
        out.req = r;
        const uint64_t vpn = r.req_info.vpn;
        const uint8_t s2x = r.req_info.s2xlate;
        const uint16_t asid = (s2x != 0) ? csr.vsatp_asid : csr.satp_asid;
        const bool mPBMTE = csr.mPBMTE;
        const bool hPBMTE = csr.hPBMTE;
        const bool eff_pbmte = (s2x != 0) ? hPBMTE : mPBMTE;

        auto buildSectorFromPtes = [&](const std::array<uint64_t, 8>& ptes, uint8_t level, bool is_sp) {
            PtwSectorRespBundle sec{};
            sec.s2xlate = s2x;
            sec.s1_entry_tag = vpn >> 3;
            sec.s1_entry_asid = asid;
            sec.s1_entry_vmid = csr.hgatp_vmid & 0x3FFFu;
            sec.s1_entry_level = level;
            sec.s1_addr_low = static_cast<uint8_t>(vpn & 0x7u);
            const size_t sel_lane = is_sp ? 0 : static_cast<size_t>(vpn & 0x7u);
            const auto sel_p = PTW::PteDecoded::fromUInt64(ptes[sel_lane]);
            sec.s1_entry_n = (!is_sp && sel_p.n && ((sel_p.ppn & 0xFULL) == 0x8ULL)) ? 1 : 0;
            sec.s1_entry_pbmt = sel_p.pbmt;
            sec.s1_entry_perm_d = sel_p.perm_d;
            sec.s1_entry_perm_a = sel_p.perm_a;
            sec.s1_entry_perm_g = sel_p.perm_g;
            sec.s1_entry_perm_u = sel_p.perm_u;
            sec.s1_entry_perm_x = sel_p.perm_x;
            sec.s1_entry_perm_w = sel_p.perm_w;
            sec.s1_entry_perm_r = sel_p.perm_r;
            uint64_t full_ppn = ((static_cast<uint64_t>(sel_p.ppn_high) << 36) | sel_p.ppn) & 0xFFFFFFFFFFFULL;
            sec.s1_entry_ppn = (full_ppn >> 3) & 0x1FFFFFFFFFFULL;

            auto isPtePf = [&](const PTW::PteDecoded& p, uint8_t lvl) -> bool {
                if (!p.perm_v || (!p.perm_r && p.perm_w)) return true;
                if (!(p.perm_r || p.perm_x)) return true; // non-leaf at L0/SP
                if (p.reserved != 0 || p.ppn_high != 0) return true;
                if (p.n && (lvl != 0 || (p.ppn & 0xFULL) != 0x8ULL)) return true;
                if ((p.pbmt != 0 && !eff_pbmte) || p.pbmt == 3) return true;
                if (lvl >= 1 && (p.ppn & 0x1FFULL) != 0) return true;
                if (lvl >= 2 && (p.ppn & 0x3FFFFULL) != 0) return true;
                if (lvl >= 3 && (p.ppn & 0x7FFFFFFULL) != 0) return true;
                return false;
            };
            const bool sel_pf = isPtePf(sel_p, level);
            const bool sel_af = sel_p.perm_v && (sel_p.ppn_high != 0) && (s2x == 0 || s2x == 1) && !sel_pf;
            sec.s1_pf = sel_pf;
            sec.s1_af = sel_af;
            sec.s1_entry_v = sel_pf ? 0 : 1;
            const bool not_super = !is_sp && (sec.s1_entry_n == 0);
            const bool not_merge = (s2x != 0);

            for (size_t k = 0; k < 8; ++k) {
                sec.s1_pteidx[k] = (k == (vpn & 0x7u)) ? 1 : 0;
                if (is_sp) {
                    sec.s1_ppn_low[k] = static_cast<uint8_t>(full_ppn & 0x7u);
                    sec.s1_valididx[k] = (k == (vpn & 0x7u) || !not_merge) ? 1 : 0;
                } else {
                    const auto kp = PTW::PteDecoded::fromUInt64(ptes[k]);
                    sec.s1_ppn_low[k] = static_cast<uint8_t>(kp.ppn & 0x7u);
                    const bool k_pf = isPtePf(kp, 0);
                    const bool k_af = kp.perm_v && (kp.ppn_high != 0) && (s2x == 0 || s2x == 1) && !k_pf;
                    const uint8_t k_v = k_pf ? 0 : 1;
                    const uint64_t k_full_ppn = ((static_cast<uint64_t>(kp.ppn_high) << 36) | kp.ppn) & 0xFFFFFFFFFFFULL;
                    const uint64_t k_ppn_hi = (k_full_ppn >> 3) & 0x1FFFFFFFFFFULL;
                    bool eq = (k_ppn_hi == sec.s1_entry_ppn) &&
                              (kp.pbmt == sel_p.pbmt) &&
                              (kp.perm_d == sel_p.perm_d && kp.perm_a == sel_p.perm_a &&
                               kp.perm_g == sel_p.perm_g && kp.perm_u == sel_p.perm_u &&
                               kp.perm_x == sel_p.perm_x && kp.perm_w == sel_p.perm_w &&
                               kp.perm_r == sel_p.perm_r) &&
                              (k_v == sec.s1_entry_v) &&
                              (k_af == sec.s1_af) &&
                              (k_pf == sec.s1_pf);
                    sec.s1_valididx[k] = (k == sel_lane || ((eq || !not_super) && !not_merge)) ? 1 : 0;
                }
            }
            return sec;
        };

        auto checkLeafPf = [&](const PTW::PteDecoded& p, uint8_t lvl) -> bool {
            if (!p.perm_v || (!p.perm_r && p.perm_w)) return true;
            if (!(p.perm_r || p.perm_x)) return true;
            if (p.reserved != 0 || p.ppn_high != 0) return true;
            if (p.n && (lvl != 0 || (p.ppn & 0xFULL) != 0x8ULL)) return true;
            if ((p.pbmt != 0 && !eff_pbmte) || p.pbmt == 3) return true;
            if (lvl >= 1 && (p.ppn & 0x1FFULL) != 0) return true;
            if (lvl >= 2 && (p.ppn & 0x3FFFFULL) != 0) return true;
            if (lvl >= 3 && (p.ppn & 0x7FFFFFFULL) != 0) return true;
            return false;
        };

        const uint8_t h_s2x = (s2x == 3) ? 1 : s2x;

        // 1. Check L0 4KB sector cache (ParallelPriorityMux for way/data, ParallelOR for hit)
        const size_t l0_set = static_cast<size_t>((vpn >> 3) & 0x3Fu);
        for (size_t w = 0; w < 4; ++w) {
            const auto& e = l0_cache[l0_set][w];
            if (e.valid && e.tag_sector == (vpn >> 3) && e.s2xlate == h_s2x) {
                const auto p = PTW::PteDecoded::fromUInt64(e.raw_ptes[vpn & 0x7u]);
                const bool is_leaf_ok = p.perm_v && (p.perm_r || p.perm_x) && !checkLeafPf(p, 0);
                const bool is_only_pf = (s2x == 0) && !(p.perm_v && p.ppn_high != 0) && checkLeafPf(p, 0);
                const bool g_ok = (h_s2x == 2) || (p.perm_g && h_s2x != 2) || (e.asid == asid);
                if ((is_leaf_ok || is_only_pf) && g_ok) {
                    if (!out.l0Hit) {
                        out.l0Hit = true;
                        out.l0HitWay = static_cast<uint8_t>(w);
                        out.hit = true;
                        out.prefetch = e.prefetched;
                        out.sector_resp = buildSectorFromPtes(e.raw_ptes, 0, false);
                    }
                }
            }
        }

        // 2. Check SP superpage & invalid cache IN PARALLEL (PageTableCache.scala:645-665, PtwCache.sv:26450-26512)
        for (size_t w = 0; w < 16; ++w) {
            const auto& e = sp_cache[w];
            if (!e.valid || e.s2xlate != h_s2x) continue;
            const auto p = PTW::PteDecoded::fromUInt64(e.raw_ptes[0]);
            bool lvl_match = false;
            if (e.level == 0) {
                lvl_match = p.n ? ((vpn >> 4) == (e.tag_sector >> 4)) : (vpn == e.tag_sector);
            } else {
                uint64_t shift = (e.level == 1) ? 9 : ((e.level == 2) ? 18 : 27);
                lvl_match = ((vpn >> shift) == (e.tag_sector >> shift));
            }
            const bool g_ok = (h_s2x == 2) || (p.perm_g && h_s2x != 2) || (e.asid == asid);
            if (lvl_match && g_ok) {
                out.spHitWay |= static_cast<uint8_t>(w); // OHToUInt(hitVec)
                if (!out.spHit) {
                    out.spHit = true;
                    if (!out.l0Hit) {
                        out.hit = true;
                        out.prefetch = e.prefetched;
                        out.sector_resp = buildSectorFromPtes(e.raw_ptes, e.level, true);
                    }
                }
            }
        }

        uint64_t l1_ppn = 0, l2_ppn = 0, l3_ppn = 0;
        // 3. Check L1 PDE sector cache (vpn >> 9)
        const uint64_t l1_vpn = vpn >> 9;
        const size_t l1_set = static_cast<size_t>((l1_vpn >> 3) & 0x3u);
        for (size_t w = 0; w < 2; ++w) {
            const auto& e = l1_sec_cache[l1_set][w];
            bool all_g = true;
            for (uint64_t rpte : e.raw_ptes) if ((rpte & 0x20ULL) == 0) all_g = false;
            const bool g_ok = (h_s2x == 2) || (all_g && h_s2x != 2) || (e.asid == asid);
            if (e.valid && e.tag_sector == (l1_vpn >> 3) && e.s2xlate == h_s2x && g_ok) {
                const auto p = PTW::PteDecoded::fromUInt64(e.raw_ptes[l1_vpn & 0x7u]);
                if (p.perm_v && !(p.perm_r || p.perm_w || p.perm_x) &&
                    !(p.perm_u || p.perm_a || p.perm_d || p.n || p.pbmt != 0) &&
                    p.reserved == 0 && p.ppn_high == 0) {
                    if (!out.l1Hit) {
                        out.l1Hit = true;
                        out.l1HitWay = static_cast<uint8_t>(w);
                        l1_ppn = p.ppn;
                    }
                }
            }
        }

        // 4. Check L2 PDE cache (vpn >> 18)
        for (size_t w = 0; w < 16; ++w) {
            const auto& e = l2_cache[w];
            const bool g_ok = (h_s2x == 2) || (e.perm_g && h_s2x != 2) || (e.asid == asid);
            if (e.valid && e.tag == (vpn >> 18) && e.s2xlate == h_s2x && g_ok) {
                out.l2HitWay |= static_cast<uint8_t>(w); // OHToUInt(hitVec)
                if (!out.l2Hit) {
                    out.l2Hit = true;
                    l2_ppn = e.ppn;
                }
            }
        }

        // 5. Check L3 PDE cache (vpn >> 27, EnableSv48 = true)
        for (size_t w = 0; w < 16; ++w) {
            const auto& e = l3_cache[w];
            const bool g_ok = (h_s2x == 2) || (e.perm_g && h_s2x != 2) || (e.asid == asid);
            if (e.valid && e.tag == (vpn >> 27) && e.s2xlate == h_s2x && g_ok) {
                out.l3HitWay |= static_cast<uint8_t>(w); // OHToUInt(hitVec)
                if (!out.l3Hit) {
                    out.l3Hit = true;
                    l3_ppn = e.ppn;
                }
            }
        }

        out.ppn = out.l1Hit ? l1_ppn : (out.l2Hit ? l2_ppn : l3_ppn);
        return out;
    }

    struct RefillPlruEvent {
        bool l3 = false; size_t l3_idx = 0;
        bool l2 = false; size_t l2_idx = 0;
        bool l1 = false; size_t l1_set = 0; size_t l1_way = 0;
        bool l0 = false; size_t l0_set = 0; size_t l0_way = 0;
        bool sp = false; size_t sp_idx = 0;
    };

    RefillPlruEvent commitRefill(const L2TlbInnerReq& info, uint8_t level, const std::array<uint64_t, 8>& ptes,
                                 const MemTlbCsrBundle& csr) noexcept {
        RefillPlruEvent ev{};
        const uint64_t vpn = info.vpn;
        const uint8_t s2x = info.s2xlate;
        const uint8_t h_s2x = (s2x == 3) ? 1 : s2x;
        const uint16_t asid = (s2x != 0) ? csr.vsatp_asid : csr.satp_asid;
        const bool is_pf = (info.source == 2);
        const bool eff_pbmte = (s2x != 0) ? csr.hPBMTE : csr.mPBMTE;

        auto checkPtePf = [&](const PTW::PteDecoded& p, uint8_t lvl) -> bool {
            const bool is_next = p.perm_v && !(p.perm_r || p.perm_w || p.perm_x);
            if (p.reserved != 0 || p.pbmt == 3 || (!eff_pbmte && p.pbmt != 0)) return true;
            if (is_next) return (p.perm_u || p.perm_a || p.perm_d || p.n || p.pbmt != 0);
            if (!p.perm_v || (!p.perm_r && p.perm_w)) return true;
            if (p.n && (lvl != 0 || (p.ppn & 0xFULL) != 0x8ULL)) return true;
            if ((lvl == 1 && (p.ppn & 0x1FFULL) != 0) ||
                (lvl == 2 && (p.ppn & 0x3FFFFULL) != 0) ||
                (lvl == 3 && (p.ppn & 0x7FFFFFFULL) != 0)) return true;
            return false;
        };

        if (level == 0) {
            const auto p0 = PTW::PteDecoded::fromUInt64(ptes[vpn & 0x7u]);
            const bool is_af0 = p0.perm_v && (p0.ppn_high != 0);
            const bool is_pf0 = checkPtePf(p0, 0);
            const bool can_ref0 = !is_af0 && !is_pf0;
            const bool only_pf0 = (s2x == 0) && is_pf0 && !is_af0;
            const bool is_napot0 = p0.perm_v && (p0.perm_r || p0.perm_x) && p0.n && ((p0.ppn & 0xFULL) == 0x8ULL);
            if (is_napot0) {
                if (can_ref0 || only_pf0) {
                    const size_t way = sp_plru.way();
                    std::array<uint64_t, 8> sp_ptes{};
                    sp_ptes[0] = ptes[vpn & 0x7u];
                    sp_cache[way] = LeafSectorCacheEntry{true, vpn, asid, h_s2x, 0, sp_ptes, is_pf};
                    ev.sp = true;
                    ev.sp_idx = way;
                }
            } else {
                const size_t set = static_cast<size_t>((vpn >> 3) & 0x3Fu);
                size_t way = l0_plru[set].way();
                for (size_t w = 0; w < 4; ++w) {
                    if (!l0_cache[set][w].valid) { way = w; break; }
                }
                l0_cache[set][way] = LeafSectorCacheEntry{true, vpn >> 3, asid, h_s2x, 0, ptes, is_pf};
                ev.l0 = true;
                ev.l0_set = set;
                ev.l0_way = way;
            }
        } else {
            // PageTableCache.scala:953: l1Refill = !flush_dup(1) && refill.levelOH.l1
            if (level == 1) {
                const uint64_t l1_vpn = vpn >> 9;
                const size_t set = static_cast<size_t>((l1_vpn >> 3) & 0x3u);
                size_t way = l1_plru[set].way();
                for (size_t w = 0; w < 2; ++w) {
                    if (!l1_sec_cache[set][w].valid) { way = w; break; }
                }
                l1_sec_cache[set][way] = L1SectorEntry{true, l1_vpn >> 3, asid, h_s2x, ptes, is_pf};
                ev.l1 = true;
                ev.l1_set = set;
                ev.l1_way = way;
            }
            const size_t lane = static_cast<size_t>((vpn >> (level * 9)) & 0x7u);
            const auto p = PTW::PteDecoded::fromUInt64(ptes[lane]);
            const bool is_af = p.perm_v && (p.ppn_high != 0);
            const bool is_next = p.perm_v && !(p.perm_r || p.perm_w || p.perm_x);
            const bool is_leaf = p.perm_v && (p.perm_r || p.perm_w || p.perm_x);
            const bool is_pf_pte = checkPtePf(p, level);
            const bool can_refill = !is_af && !is_pf_pte;
            const bool only_pf = (s2x == 0) && is_pf_pte && !is_af;
            if ((is_leaf && can_refill) || only_pf) {
                // Superpage leaf or invalid/onlyPf -> SP cache (spRefillIdx = spreplace.way, NO replaceWrapper!)
                const size_t way = sp_plru.way();
                std::array<uint64_t, 8> sp_ptes{};
                sp_ptes[0] = ptes[lane];
                sp_cache[way] = LeafSectorCacheEntry{true, vpn, asid, h_s2x, level, sp_ptes, is_pf};
                ev.sp = true;
                ev.sp_idx = way;
            } else if (is_next && can_refill) {
                if (level == 2) {
                    size_t way = l2_plru.way();
                    for (size_t w = 0; w < 16; ++w) {
                        if (!l2_cache[w].valid) { way = w; break; }
                    }
                    l2_cache[way] = NonLeafPteEntry{true, vpn >> 18, asid, h_s2x, p.ppn, (p.perm_g != 0) && (h_s2x != 2), is_pf};
                    ev.l2 = true;
                    ev.l2_idx = way;
                } else if (level == 3) {
                    size_t way = l3_plru.way();
                    for (size_t w = 0; w < 16; ++w) {
                        if (!l3_cache[w].valid) { way = w; break; }
                    }
                    l3_cache[way] = NonLeafPteEntry{true, vpn >> 27, asid, h_s2x, p.ppn, (p.perm_g != 0) && (h_s2x != 2), is_pf};
                    ev.l3 = true;
                    ev.l3_idx = way;
                }
            }
        }
        return ev;
    }

public:
    // Top-level ports to itlbRepeater3 (port 0) & dtlbRepeater (port 1)
    std::array<bool, 2> io_tlb_req_ready{true, true};
    std::array<bool, 2> io_tlb_resp_valid{false, false};
    std::array<PtwSectorRespBundle, 2> io_tlb_resp_bits{};

    // Outer TileLink port (auto_inner_ptw_to_l2_buffer_out)
    bool out_a_valid = false;
    PtwTlBundleA out_a_bits{};
    bool out_d_ready = true;

    L2TLBWrapper() { reset(true); }

    void reset(bool rst) {
        ptw_fsm.reset(rst);
        if (rst) {
            sfence_dup.reset();
            csr_dup.reset();
            l2_pmp.reset();
            tlb_counter.reset();
            for (auto& e : l3_cache) e = NonLeafPteEntry{};
            for (auto& e : l2_cache) e = NonLeafPteEntry{};
            for (auto& s : l1_sec_cache) for (auto& e : s) e = L1SectorEntry{};
            for (auto& s : l0_cache) for (auto& e : s) e = LeafSectorCacheEntry{};
            for (auto& e : sp_cache) e = LeafSectorCacheEntry{};
            l3_plru.reset();
            l2_plru.reset();
            for (auto& r : l1_plru) r.reset();
            for (auto& r : l0_plru) r.reset();
            sp_plru.reset();

            c_s1_v.reset();
            c_s2_v.reset();
            c_s3_v.reset();
            c_s1_v1cycle.reset();
            c_s2_v1cycle.reset();
            for (auto& r : c_s1_byp_reg) r.reset();
            for (auto& r : c_s2_byp_reg) r.reset();
            cache_refill_v.reset();
            miss_queue.reset();
            blockmq_cnt.reset();
            blockmq_valid.reset();
            blockmq_work = Reg<bool>{true};

            pf_old_reqs.fill(0);
            pf_old_v.fill(false);
            pf_old_idx = 0;
            next_pf_old_reqs = pf_old_reqs;
            next_pf_old_v = pf_old_v;
            next_pf_old_idx = 0;
            pf_v_sw.reset();

            ll_state.fill(LLState::Idle);
            next_ll_state = ll_state;
            for (auto& e : ll_entries) e = LLEntry{};
            next_ll_entries = ll_entries;
            ll_mem_arb.reset();
            ll_enq_ptr_reg.reset();
            ll_need_addr_check.reset();

            waiting_resp.fill(false);
            flush_latch.fill(false);
            req_addr_low.fill(0);
            next_waiting_resp = waiting_resp;
            next_flush_latch = flush_latch;
            next_req_addr_low = req_addr_low;

            d_beat_cnt.reset();
            refill_data_64b.fill(0);
            next_refill_data_64b.fill(0);
            for (auto& s : ll_resp_sector_reg) s.fill(0);
            next_ll_resp_sector_reg = ll_resp_sector_reg;

            tl_buf_a.reset();
            tl_buf_d.reset();
            next_do_refill_commit = false;
        }
    }

    void evalComb(const std::array<bool, 2>& tlb_req_valid,
                  const std::array<TlbToPtwReq, 2>& tlb_req_bits,
                  const std::array<bool, 2>& tlb_resp_ready,
                  bool auto_out_a_ready,
                  bool auto_out_d_valid,
                  const PtwTlBundleD& auto_out_d_bits,
                  const MemSfenceBundle& sfence_in,
                  const MemTlbCsrBundle& tlbcsr_in,
                  const CustomCsrCtrlBundle& csrCtrl_in) {
        const MemSfenceBundle sf = sfence_dup.evalComb(sfence_in);
        const MemTlbCsrBundle csr = csr_dup.evalComb(tlbcsr_in);
        l2_pmp.evalComb(csrCtrl_in.distribute_csr_w_valid,
                        csrCtrl_in.distribute_csr_w_addr,
                        csrCtrl_in.distribute_csr_w_data);

        const bool flush = sf.valid || csr.satp_changed || csr.vsatp_changed ||
                           csr.hgatp_changed || csr.priv_virt_changed;

        // ---------------- Inner TileLink D from TLBuffer_6 ----------------
        bool mem_d_valid = false;
        PtwTlBundleD mem_d_bits{};
        tl_buf_d.evalComb(auto_out_d_valid, auto_out_d_bits, true /* mem.d.ready := true.B */,
                          out_d_ready, mem_d_valid, mem_d_bits, false);

        // 2-beat burst assembly (64B = 2 x 256b beats when size == 6 and opcode has data)
        const bool d_has_data = (mem_d_bits.opcode == TLOpcodes::AccessAckData ||
                                 mem_d_bits.opcode == TLOpcodes::GrantData);
        const uint8_t cur_beat = d_beat_cnt.read();
        const bool is_multi_beat = d_has_data && (mem_d_bits.size >= 6);
        const bool mem_resp_done = mem_d_valid && (!is_multi_beat || cur_beat == 1);

        next_refill_data_64b = refill_data_64b;
        std::array<uint64_t, 8> refill_data_tmp = refill_data_64b;
        if (mem_d_valid) {
            size_t base = (cur_beat == 1) ? 4 : 0;
            for (size_t k = 0; k < 4; ++k) {
                refill_data_tmp[base + k] = mem_d_bits.data[k];
                next_refill_data_64b[base + k] = mem_d_bits.data[k];
            }
            if (is_multi_beat) {
                d_beat_cnt.write(cur_beat == 0 ? 1 : 0);
            } else {
                d_beat_cnt.write(0);
            }
        } else {
            d_beat_cnt.write(cur_beat);
        }

        const uint8_t d_src = mem_d_bits.source & 0xFu;
        const bool mem_resp_from_llptw = (d_src < LLPTWSize);
        const bool mem_resp_from_ptw   = (d_src == LLPTWSize); // source == 6

        // ---------------- Evaluate PTW FSM ----------------
        ptw_fsm.io_sfence_valid = sf.valid;
        ptw_fsm.io_csr_satp_mode = csr.satp_mode;
        ptw_fsm.io_csr_satp_asid = csr.satp_asid;
        ptw_fsm.io_csr_satp_ppn = csr.satp_ppn;
        ptw_fsm.io_csr_satp_changed = csr.satp_changed;
        ptw_fsm.io_csr_vsatp_mode = csr.vsatp_mode;
        ptw_fsm.io_csr_vsatp_asid = csr.vsatp_asid;
        ptw_fsm.io_csr_vsatp_ppn = csr.vsatp_ppn;
        ptw_fsm.io_csr_vsatp_changed = csr.vsatp_changed;
        ptw_fsm.io_csr_hgatp_mode = csr.hgatp_mode;
        ptw_fsm.io_csr_hgatp_vmid = csr.hgatp_vmid & 0x3FFFu;
        ptw_fsm.io_csr_hgatp_changed = csr.hgatp_changed;
        ptw_fsm.io_csr_mbmc_BME = csr.mbmc_BME;
        ptw_fsm.io_csr_mbmc_CMODE = csr.mbmc_CMODE;
        ptw_fsm.io_csr_priv_mxr = csr.priv_mxr;
        ptw_fsm.io_csr_priv_virt_changed = csr.priv_virt_changed;
        ptw_fsm.io_csr_mPBMTE = csr.mPBMTE;
        ptw_fsm.io_csr_hPBMTE = csr.hPBMTE;

        ptw_fsm.io_mem_mask = waiting_resp[LLPTWSize];
        ptw_fsm.io_mem_resp_valid = mem_resp_done && mem_resp_from_ptw;
        uint64_t ptw_sel_pte = ptw_resp_pte_reg.read();
        if (mem_resp_done && mem_resp_from_ptw) {
            ptw_sel_pte = refill_data_tmp[req_addr_low[LLPTWSize] & 0x7u];
        }
        ptw_fsm.io_mem_resp_bits = ptw_resp_pte_reg.read();
        ptw_resp_pte_reg.update(ptw_sel_pte, mem_resp_done && mem_resp_from_ptw);

        // Two-pass combinational settle on PTW so same-cycle PMP & ready signals settle cleanly
        ptw_fsm.io_req_valid = false;
        ptw_fsm.io_resp_ready = true;
        ptw_fsm.io_llptw_ready = true;
        ptw_fsm.io_mem_req_ready = false;
        ptw_fsm.evalComb();
        {
            auto presp = l2_pmp.checkComb(ptw_fsm.io_pmp_req_bits_addr, 0, 1 /*ModeS*/, csr.priv_debug);
            ptw_fsm.io_pmp_resp_ld = presp.ld;
            ptw_fsm.io_pmp_resp_mmio = presp.mmio;
        }
        ptw_fsm.evalComb();

        // ---------------- Evaluate LLPTW Output & MergeArb / OutArb ----------------
        bool ll_has_having = false;
        size_t ll_mem_ptr = 0;
        for (size_t i = 0; i < LLPTWSize; ++i) {
            if (ll_state[i] == LLState::MemOut) {
                ll_has_having = true;
                ll_mem_ptr = i;
                break;
            }
        }
        const bool ll_out_valid = ll_has_having;
        const LLEntry& ll_out_ent = ll_entries[ll_mem_ptr];

        const bool c3_valid = c_s3_v.read();
        const CacheStageResult& c3 = c_s3_res.read();

        auto convertPtwFsmToSector = [&]() -> PtwSectorRespBundle {
            PtwSectorRespBundle sec{};
            sec.s2xlate = ptw_fsm.io_resp_bits_s2xlate;
            const auto& e0 = ptw_fsm.io_resp_bits_resp_entry[0];
            size_t sel = 0;
            for (size_t k = 0; k < 8; ++k) {
                sec.s1_pteidx[k] = ptw_fsm.io_resp_bits_resp_pteidx[k];
                if (sec.s1_pteidx[k]) sel = k;
            }
            const auto& es = ptw_fsm.io_resp_bits_resp_entry[sel];
            sec.s1_entry_tag = es.tag;
            sec.s1_entry_asid = es.asid;
            sec.s1_entry_vmid = es.vmid;
            sec.s1_entry_n = es.n;
            sec.s1_entry_pbmt = es.pbmt;
            sec.s1_entry_perm_d = es.perm_d;
            sec.s1_entry_perm_a = es.perm_a;
            sec.s1_entry_perm_g = es.perm_g;
            sec.s1_entry_perm_u = es.perm_u;
            sec.s1_entry_perm_x = es.perm_x;
            sec.s1_entry_perm_w = es.perm_w;
            sec.s1_entry_perm_r = es.perm_r;
            sec.s1_entry_level = es.level;
            sec.s1_entry_v = es.v;
            sec.s1_entry_ppn = es.ppn;
            sec.s1_addr_low = static_cast<uint8_t>(sel);
            sec.s1_pf = es.pf != 0;
            sec.s1_af = es.af != 0;
            const bool fsm_not_super = ptw_fsm.io_resp_bits_resp_not_super != 0;
            const bool fsm_not_merge = ptw_fsm.io_resp_bits_s2xlate != 0;
            for (size_t k = 0; k < 8; ++k) {
                const auto& ek = ptw_fsm.io_resp_bits_resp_entry[k];
                sec.s1_ppn_low[k] = ek.ppn_low;
                bool eq = (ek.ppn == es.ppn) && (ek.pbmt == es.pbmt) &&
                          (ek.perm_d == es.perm_d && ek.perm_a == es.perm_a &&
                           ek.perm_g == es.perm_g && ek.perm_u == es.perm_u &&
                           ek.perm_x == es.perm_x && ek.perm_w == es.perm_w &&
                           ek.perm_r == es.perm_r) &&
                          (ek.v == es.v) && (ek.af == es.af) && (ek.pf == es.pf);
                bool valid_k = (k == sel) || (((eq || !fsm_not_super) && !fsm_not_merge));
                sec.s1_valididx[k] = valid_k ? 1 : 0;
            }
            (void)e0;
            return sec;
        };

        auto convertLLPtwToSector = [&]() -> PtwSectorRespBundle {
            PtwSectorRespBundle sec{};
            const uint64_t vpn = ll_out_ent.req_info.vpn;
            const uint8_t s2x = ll_out_ent.req_info.s2xlate;
            const size_t sel = static_cast<size_t>(vpn & 0x7u);
            const auto& ptes = ll_resp_sector_reg[ll_mem_ptr];
            const auto sp = PTW::PteDecoded::fromUInt64(ptes[sel]);
            const bool eff_pbmte = (s2x != 0) ? csr.hPBMTE : csr.mPBMTE;
            auto isPf0 = [&](const PTW::PteDecoded& p) -> bool {
                if (!p.perm_v || (!p.perm_r && p.perm_w)) return true;
                if (!(p.perm_r || p.perm_x)) return true;
                if (p.reserved != 0 || p.ppn_high != 0) return true;
                if (p.n && (p.ppn & 0xFULL) != 0x8ULL) return true;
                if ((p.pbmt != 0 && !eff_pbmte) || p.pbmt == 3) return true;
                return false;
            };
            sec.s2xlate = s2x;
            sec.s1_entry_tag = vpn >> 3;
            sec.s1_entry_asid = (s2x != 0) ? csr.vsatp_asid : csr.satp_asid;
            sec.s1_entry_vmid = csr.hgatp_vmid & 0x3FFFu;
            sec.s1_entry_n = (sp.n && ((sp.ppn & 0xFULL) == 0x8ULL)) ? 1 : 0;
            sec.s1_entry_pbmt = sp.pbmt;
            sec.s1_entry_perm_d = sp.perm_d;
            sec.s1_entry_perm_a = sp.perm_a;
            sec.s1_entry_perm_g = sp.perm_g;
            sec.s1_entry_perm_u = sp.perm_u;
            sec.s1_entry_perm_x = sp.perm_x;
            sec.s1_entry_perm_w = sp.perm_w;
            sec.s1_entry_perm_r = sp.perm_r;
            sec.s1_entry_level = 0;
            uint64_t full_ppn = ((static_cast<uint64_t>(sp.ppn_high) << 36) | sp.ppn) & 0xFFFFFFFFFFFULL;
            sec.s1_entry_ppn = (full_ppn >> 3) & 0x1FFFFFFFFFFULL;
            sec.s1_addr_low = static_cast<uint8_t>(sel);
            const bool sp_pf = !ll_out_ent.af && isPf0(sp);
            const bool sp_pte_af = sp.perm_v && (sp.ppn_high != 0) && (s2x == 0 || s2x == 1) && !isPf0(sp);
            sec.s1_pf = sp_pf;
            sec.s1_af = ll_out_ent.af || sp_pte_af;
            sec.s1_entry_v = sp_pf ? 0 : 1;
            const bool not_super = (sec.s1_entry_n == 0);
            const bool not_merge = (s2x != 0);
            for (size_t k = 0; k < 8; ++k) {
                sec.s1_pteidx[k] = (k == sel) ? 1 : 0;
                const auto kp = PTW::PteDecoded::fromUInt64(ptes[k]);
                sec.s1_ppn_low[k] = static_cast<uint8_t>(kp.ppn & 0x7u);
                const bool k_pf = !ll_out_ent.af && isPf0(kp);
                const bool k_pte_af = kp.perm_v && (kp.ppn_high != 0) && (s2x == 0 || s2x == 1) && !isPf0(kp);
                const bool k_af = ll_out_ent.af || k_pte_af;
                const uint8_t k_v = k_pf ? 0 : 1;
                const uint64_t k_full_ppn = ((static_cast<uint64_t>(kp.ppn_high) << 36) | kp.ppn) & 0xFFFFFFFFFFFULL;
                const uint64_t k_ppn_hi = (k_full_ppn >> 3) & 0x1FFFFFFFFFFULL;
                bool eq = (k_ppn_hi == sec.s1_entry_ppn) && (kp.pbmt == sp.pbmt) &&
                          (kp.perm_d == sp.perm_d && kp.perm_a == sp.perm_a &&
                           kp.perm_g == sp.perm_g && kp.perm_u == sp.perm_u &&
                           kp.perm_x == sp.perm_x && kp.perm_w == sp.perm_w &&
                           kp.perm_r == sp.perm_r) &&
                          (k_v == sec.s1_entry_v) && (k_af == sec.s1_af) && (k_pf == sec.s1_pf);
                sec.s1_valididx[k] = (k == sel || ((eq || !not_super) && !not_merge)) ? 1 : 0;
            }
            return sec;
        };

        // mergeArb(0..1): 0 = Cache Hit, 1 = PTW FSM, 2 = LLPTW
        std::array<bool, 2> cache_out_ready{true, true};
        std::array<bool, 2> fsm_out_ready{true, true};
        std::array<bool, 2> ll_out_ready{true, true};

        for (size_t i = 0; i < 2; ++i) {
            const bool v0 = c3_valid && c3.hit && (c3.req.req_info.source == i) && !c3.req.isHptwReq;
            const bool v1 = ptw_fsm.io_resp_valid && (ptw_fsm.io_resp_bits_source == i);
            const bool v2 = ll_out_valid && (ll_out_ent.req_info.source == i);

            cache_out_ready[i] = tlb_resp_ready[i];
            fsm_out_ready[i]   = !v0 && tlb_resp_ready[i];
            ll_out_ready[i]    = !v0 && !v1 && tlb_resp_ready[i];

            io_tlb_resp_valid[i] = v0 || v1 || v2;
            if (v0) io_tlb_resp_bits[i] = c3.sector_resp;
            else if (v1) io_tlb_resp_bits[i] = convertPtwFsmToSector();
            else if (v2) io_tlb_resp_bits[i] = convertLLPtwToSector();
            else io_tlb_resp_bits[i] = PtwSectorRespBundle{};
        }

        // Prefetch responses (source == 2) are consumed immediately (outReady := true.B in L2TLB.scala)
        const auto getOutReady = [&](uint8_t src, int port) -> bool {
            if (src >= 2) return true;
            if (port == 0) return cache_out_ready[src];
            if (port == 1) return fsm_out_ready[src];
            return ll_out_ready[src];
        };

        // ---------------- Downstream Consumers of PtwCache Resp (c3) ----------------
        bool ll_has_empty = false;
        size_t ll_enq_ptr = 0;
        for (size_t i = 0; i < LLPTWSize; ++i) {
            if (ll_state[i] == LLState::Idle) { ll_has_empty = true; ll_enq_ptr = i; break; }
        }
        bool ll_has_cache = false;
        size_t ll_cache_ptr = 0;
        for (size_t i = 0; i < LLPTWSize; ++i) {
            if (ll_state[i] == LLState::Cache) { ll_has_cache = true; ll_cache_ptr = i; break; }
        }
        const bool ll_in_ready = ll_has_empty;

        auto mapBypassH = [](uint8_t s2x) noexcept -> uint8_t {
            return (s2x == 2) ? 2 : ((s2x == 1 || s2x == 3) ? 1 : 0);
        };
        auto refillBypass = [&](uint64_t vpn, uint8_t s2x, uint8_t level) noexcept -> bool {
            if (!cache_refill_v.read()) return false;
            if (cache_refill_level.read() != level) return false;
            const auto& rinfo = cache_refill_info.read();
            if (mapBypassH(s2x) != mapBypassH(rinfo.s2xlate)) return false;
            const uint64_t shift = static_cast<uint64_t>(level) * 9ULL + 3ULL;
            return ((vpn >> shift) == (rinfo.vpn >> shift));
        };

        bool c3_bypassed = false;
        if (c3.req.req_info.s2xlate != 3) {
            const bool b0 = (c3.bypassed[0] || refillBypass(c3.req.req_info.vpn, c3.req.req_info.s2xlate, 0)) && !c3.l0Hit;
            const bool b1 = (c3.bypassed[1] || refillBypass(c3.req.req_info.vpn, c3.req.req_info.s2xlate, 1)) && !c3.l1Hit;
            const bool b2 = (c3.bypassed[2] || refillBypass(c3.req.req_info.vpn, c3.req.req_info.s2xlate, 2)) && !c3.l2Hit;
            const bool b3 = (c3.bypassed[3] || refillBypass(c3.req.req_info.vpn, c3.req.req_info.s2xlate, 3)) && !c3.l3Hit;
            c3_bypassed = b0 || b1 || b2 || b3;
        }

        const bool mq_can_enq = miss_queue.canEnq(false);
        const bool mq_in0_valid = c3_valid && !c3.hit && (c3.req.req_info.source < 2) && !c3.req.isHptwReq &&
            (c3_bypassed ||
             (!c3.l1Hit && (c3.req.isFirst || !ptw_fsm.io_req_ready)) ||
             (c3.l1Hit && !ll_in_ready));
        const bool mq_in0_ready = mq_can_enq;
        const bool mq_in1_valid = ll_has_cache;
        const bool mq_in1_ready = !mq_in0_valid && mq_can_enq;

        const bool ll_in_valid = c3_valid && !c3.hit && c3.l1Hit && !c3_bypassed && !c3.req.isHptwReq;
        const bool ptw_req_v   = c3_valid && !c3.hit && !c3.l1Hit && !c3_bypassed && !c3.req.isFirst && !c3.req.isHptwReq;

        bool c3_ready = mq_in0_ready || ptw_fsm.io_req_ready;
        if (c3.hit) {
            c3_ready = getOutReady(c3.req.req_info.source, 0);
        } else if (c3.l1Hit && !c3_bypassed && ll_in_ready) {
            c3_ready = ll_in_ready;
        } else if (c3_bypassed || c3.req.isFirst) {
            c3_ready = mq_in0_ready;
        }

        // Re-evaluate PTW with exact io_req_valid / io_resp_ready / io_llptw_ready
        ptw_fsm.io_req_valid = ptw_req_v;
        ptw_fsm.io_req_bits_req_info_vpn = c3.req.req_info.vpn;
        ptw_fsm.io_req_bits_req_info_s2xlate = c3.req.req_info.s2xlate;
        ptw_fsm.io_req_bits_req_info_source = c3.req.req_info.source;
        ptw_fsm.io_req_bits_l3Hit = c3.l3Hit;
        ptw_fsm.io_req_bits_l2Hit = c3.l2Hit;
        ptw_fsm.io_req_bits_ppn = c3.ppn;
        ptw_fsm.io_req_bits_stage1Hit = false;
        ptw_fsm.io_resp_ready = getOutReady(ptw_fsm.io_resp_bits_source, 1);

        // ---------------- Arbiter 2 (into PtwCache stageReq) ----------------
        const bool cache_rw_hazard = cache_refill_v.read();
        const bool s2_ready = !c_s2_v.read() || (!c_s3_v.read() || c3_ready);
        const bool s1_ready = !c_s1_v.read() || s2_ready;
        const bool cache_req_ready = s1_ready && !cache_rw_hazard;

        const MqEntry mq_head = miss_queue.deqBits();
        const bool mq_deq_raw_v = miss_queue.deqValid();
        const bool mq_blocked = mq_head.isLLptw ? (!ll_in_ready) : (!ptw_fsm.io_req_ready);
        const bool arb2_in1_v = ptw_fsm.io_llptw_valid; // InArbPTWPort = 1
        const bool arb2_in2_v = mq_deq_raw_v && !mq_blocked; // InArbMissQueuePort = 2

        const bool arb1_v = tlb_req_valid[0] || tlb_req_valid[1];
        const size_t arb1_chosen = tlb_req_valid[0] ? 0 : 1;
        const bool arb2_in1_r = cache_req_ready;
        const bool arb2_in2_r = !arb2_in1_v && cache_req_ready;
        const bool arb2_in3_r = !arb2_in1_v && !arb2_in2_v && cache_req_ready;
        const bool arb1_out_r = (tlb_counter.read() < MissQueueSize) && arb2_in3_r;

        io_tlb_req_ready[0] = arb1_out_r;
        io_tlb_req_ready[1] = !tlb_req_valid[0] && arb1_out_r;
        const bool arb2_in3_v = arb1_v && arb1_out_r;

        const bool arb2_in4_v = pf_v_sw.valid(); // InArbPrefetchPort = 4
        const bool arb2_in4_r = !arb2_in1_v && !arb2_in2_v && !arb2_in3_v && cache_req_ready;

        ptw_fsm.io_llptw_ready = arb2_in1_r;

        bool arb2_out_v = false;
        CacheReq arb2_req{};
        if (arb2_in1_v) {
            arb2_out_v = true;
            arb2_req.req_info.vpn = ptw_fsm.io_llptw_bits_req_info_vpn;
            arb2_req.req_info.s2xlate = ptw_fsm.io_llptw_bits_req_info_s2xlate;
            arb2_req.req_info.source = ptw_fsm.io_llptw_bits_req_info_source;
            arb2_req.isFirst = true;
        } else if (arb2_in2_v) {
            arb2_out_v = true;
            arb2_req.req_info = mq_head.req_info;
            arb2_req.isFirst = false;
        } else if (arb2_in3_v) {
            arb2_out_v = true;
            arb2_req.req_info.vpn = tlb_req_bits[arb1_chosen].vpn;
            arb2_req.req_info.s2xlate = tlb_req_bits[arb1_chosen].s2xlate;
            arb2_req.req_info.source = static_cast<uint8_t>(arb1_chosen);
            arb2_req.isFirst = true;
        } else if (arb2_in4_v) {
            arb2_out_v = true;
            arb2_req.req_info.vpn = pf_next_req.read();
            arb2_req.req_info.s2xlate = (csr.priv_virt && csr.vsatp_mode != 0 && csr.hgatp_mode != 0) ? 3
                                      : ((csr.priv_virt && csr.vsatp_mode != 0) ? 1
                                      : ((csr.priv_virt && csr.hgatp_mode != 0) ? 2 : 0));
            arb2_req.req_info.source = 2; // prefetchID
            arb2_req.isFirst = true;
        }

        // ---------------- Memory Arbiter (PTW port 0, LLPTW port 1) -> TLBuffer_6 ----------------
        std::array<bool, LLPTWSize> ll_mem_in_v{};
        for (size_t i = 0; i < LLPTWSize; ++i) {
            ll_mem_in_v[i] = (ll_state[i] == LLState::MemReq) && !waiting_resp[i];
        }
        const bool tl_a_can_enq = tl_buf_a.canEnq(false);
        const bool mem_arb_out_ready = tl_a_can_enq && !flush && !wfi_req_d1;

        // PTW has priority 0 on mem_arb, LLPTW has priority 1
        ptw_fsm.io_mem_req_ready = mem_arb_out_ready;
        ptw_fsm.evalComb();
        {
            auto presp = l2_pmp.checkComb(ptw_fsm.io_pmp_req_bits_addr, 0, 1, csr.priv_debug);
            ptw_fsm.io_pmp_resp_ld = presp.ld;
            ptw_fsm.io_pmp_resp_mmio = presp.mmio;
            ptw_fsm.evalComb();
        }

        std::array<bool, LLPTWSize> ll_mem_in_r{};
        bool ll_mem_out_v = false;
        size_t ll_mem_chosen = 0;
        const bool ll_mem_arb_ready = !ptw_fsm.io_mem_req_valid && mem_arb_out_ready;
        ll_mem_arb.evalComb(ll_mem_in_v, ll_mem_arb_ready, ll_mem_in_r, ll_mem_out_v, ll_mem_chosen);

        bool mem_a_valid = false;
        PtwTlBundleA mem_a_bits{};
        uint64_t raw_mem_req_paddr = 0;
        if (ptw_fsm.io_mem_req_valid && !flush) {
            mem_a_valid = true;
            raw_mem_req_paddr = ptw_fsm.io_mem_req_bits_addr;
            mem_a_bits.opcode = TLOpcodes::Get;
            mem_a_bits.size = 6;
            mem_a_bits.source = static_cast<uint8_t>(LLPTWSize);
            mem_a_bits.address = raw_mem_req_paddr & ~63ULL;
            mem_a_bits.user_reqSource = MemReqSrc::PTW;
            mem_a_bits.mask = 0xFFFFFFFFu;
        } else if (ll_mem_out_v && !flush) {
            mem_a_valid = true;
            const auto& le = ll_entries[ll_mem_chosen];
            raw_mem_req_paddr = ((le.ppn << 12) | ((le.req_info.vpn & 0x1FFULL) << 3)) & 0xFFFFFFFFFFFFULL;
            mem_a_bits.opcode = TLOpcodes::Get;
            mem_a_bits.size = 6;
            mem_a_bits.source = static_cast<uint8_t>(ll_mem_chosen);
            mem_a_bits.address = raw_mem_req_paddr & ~63ULL;
            mem_a_bits.user_reqSource = MemReqSrc::PTW;
            mem_a_bits.mask = 0xFFFFFFFFu;
        }

        bool dummy_a_in_ready = false;
        tl_buf_a.evalComb(mem_a_valid, mem_a_bits, auto_out_a_ready,
                          dummy_a_in_ready, out_a_valid, out_a_bits, false);

        const bool ptw_mem_fire = ptw_fsm.io_mem_req_valid && ptw_fsm.io_mem_req_ready;
        const bool ll_mem_fire  = ll_mem_out_v && ll_mem_arb_ready;
        const bool mem_arb_fire = ptw_mem_fire || ll_mem_fire;
        ptw_refill_level_reg.update(ptw_fsm.io_refill_level, ptw_mem_fire);

        // ---------------- Update waiting_resp, flush_latch, req_addr_low ----------------
        next_waiting_resp = waiting_resp;
        next_flush_latch  = flush_latch;
        next_req_addr_low = req_addr_low;

        if (ll_in_valid && ll_in_ready) {
            next_req_addr_low[ll_enq_ptr] = static_cast<uint8_t>(c3.req.req_info.vpn & 0x7u);
        }
        if (mem_arb_fire) {
            const uint8_t mid = mem_a_bits.source & 0xFu;
            next_req_addr_low[mid] = static_cast<uint8_t>((raw_mem_req_paddr >> 3) & 0x7u);
            next_waiting_resp[mid] = true;
        }
        if (mem_resp_done && d_src < MemReqWidth) {
            next_waiting_resp[d_src] = false;
            next_flush_latch[d_src]  = false;
        }
        if (flush) {
            for (size_t i = 0; i < MemReqWidth; ++i) {
                if (next_waiting_resp[i]) next_flush_latch[i] = true;
            }
        }

        // ---------------- Update LLPTW 6-slot State Machine ----------------
        next_ll_state = ll_state;
        next_ll_entries = ll_entries;
        next_ll_resp_sector_reg = ll_resp_sector_reg;

        auto sameSector = [](uint64_t v1, uint64_t v2) noexcept { return (v1 >> 3) == (v2 >> 3); };

        const bool ll_out_fire = ll_out_valid && getOutReady(ll_out_ent.req_info.source, 2);
        if (ll_out_fire) {
            next_ll_state[ll_mem_ptr] = LLState::Idle;
        }
        if (mq_in1_valid && mq_in1_ready) {
            next_ll_state[ll_cache_ptr] = LLState::Idle;
        }

        // Addr check (1 cycle after normal LLPTW enqueue)
        if (ll_need_addr_check.read()) {
            const uint8_t ptr = ll_enq_ptr_reg.read();
            auto presp = l2_pmp.checkComb(ll_addr_reg.read(), 0, 1, csr.priv_debug);
            const bool af = presp.ld || presp.mmio;
            next_ll_entries[ptr].af = af;
            next_ll_state[ptr] = af ? LLState::MemOut : LLState::MemReq;
        }

        // Mem req fire -> coalesce matching entries into MemWaiting
        if (ll_mem_fire) {
            const auto& fired_e = ll_entries[ll_mem_chosen];
            for (size_t i = 0; i < LLPTWSize; ++i) {
                if (ll_state[i] != LLState::Idle && ll_state[i] != LLState::MemOut &&
                    ll_entries[i].req_info.s2xlate == fired_e.req_info.s2xlate &&
                    sameSector(ll_entries[i].req_info.vpn, fired_e.req_info.vpn)) {
                    next_ll_state[i] = LLState::MemWaiting;
                    next_ll_entries[i].wait_id = static_cast<uint8_t>(ll_mem_chosen);
                }
            }
        }

        // Mem resp -> wake waiting entries into MemOut and latch 8-PTE sector
        if (mem_resp_done && mem_resp_from_llptw) {
            for (size_t i = 0; i < LLPTWSize; ++i) {
                if (ll_state[i] == LLState::MemWaiting && ll_entries[i].wait_id == d_src) {
                    next_ll_state[i] = LLState::MemOut;
                    next_ll_resp_sector_reg[i] = refill_data_tmp;
                }
            }
        }

        // Enqueue into LLPTW
        const bool ll_enq_fire = ll_in_valid && ll_in_ready && c3_ready;
        bool enq_to_addr_check = false;
        if (ll_enq_fire) {
            const auto& rinfo = c3.req.req_info;
            bool dup_wait = false;
            uint8_t wid = static_cast<uint8_t>(ll_enq_ptr);
            bool dup_having = false;
            bool dup_wait_resp_now = false;
            for (size_t i = 0; i < LLPTWSize; ++i) {
                if (ll_state[i] != LLState::Idle &&
                    ll_entries[i].req_info.s2xlate == rinfo.s2xlate &&
                    sameSector(ll_entries[i].req_info.vpn, rinfo.vpn)) {
                    if (ll_state[i] == LLState::MemWaiting) {
                        if (mem_resp_done && mem_resp_from_llptw && ll_entries[i].wait_id == d_src) {
                            dup_wait_resp_now = true;
                        } else {
                            dup_wait = true;
                            wid = ll_entries[i].wait_id;
                        }
                    } else if (ll_state[i] == LLState::MemOut) {
                        dup_having = true;
                    }
                }
            }
            if (ll_mem_fire && ll_entries[ll_mem_chosen].req_info.s2xlate == rinfo.s2xlate &&
                sameSector(ll_entries[ll_mem_chosen].req_info.vpn, rinfo.vpn)) {
                dup_wait = true;
                wid = static_cast<uint8_t>(ll_mem_chosen);
            }

            LLState st_norm = LLState::AddrCheck;
            if (dup_wait_resp_now) {
                st_norm = LLState::MemOut;
                next_ll_resp_sector_reg[ll_enq_ptr] = refill_data_tmp;
            } else if (dup_wait) {
                st_norm = LLState::MemWaiting;
            } else if (dup_having) {
                st_norm = LLState::Cache;
            } else {
                enq_to_addr_check = true;
            }
            LLState st_final = (rinfo.source == 2 && st_norm != LLState::AddrCheck) ? LLState::Idle : st_norm;
            next_ll_state[ll_enq_ptr] = st_final;
            next_ll_entries[ll_enq_ptr] = LLEntry{rinfo, c3.ppn, wid, false};
        }

        if (flush) {
            next_ll_state.fill(LLState::Idle);
        }

        ll_enq_ptr_reg.write(static_cast<uint8_t>(ll_enq_ptr));
        ll_need_addr_check.write(enq_to_addr_check && !flush);
        uint64_t new_ll_addr = ((c3.ppn << 12) | ((c3.req.req_info.vpn & 0x1FFULL) << 3)) & 0xFFFFFFFFFFFFULL;
        ll_addr_reg.update(new_ll_addr, ll_enq_fire);

        // ---------------- Update MissQueue & BlockHelper ----------------
        MqEntry mq_enq_bits{};
        bool mq_enq_v = false;
        if (mq_in0_valid) {
            mq_enq_v = true;
            mq_enq_bits.req_info = c3.req.req_info;
            mq_enq_bits.isLLptw = c3.l1Hit;
        } else if (mq_in1_valid) {
            mq_enq_v = true;
            mq_enq_bits.req_info = ll_entries[ll_cache_ptr].req_info;
            mq_enq_bits.isLLptw = false;
        }
        const bool mq_deq_r = !mq_blocked && arb2_in2_r;
        bool dummy_mq_enq_r = false, dummy_mq_deq_v = false;
        MqEntry dummy_mq_deq_b{};
        miss_queue.evalComb(mq_enq_v, mq_enq_bits, mq_deq_r,
                            dummy_mq_enq_r, dummy_mq_deq_v, dummy_mq_deq_b, flush);

        const bool mq_out_fire = arb2_in2_v && arb2_in2_r;
        const bool ptw_req_fire = ptw_req_v && ptw_fsm.io_req_ready;
        uint8_t bcnt = blockmq_cnt.read();
        bool bval = blockmq_valid.read();
        bool bwrk = blockmq_work.read();
        if (mq_out_fire && bwrk) bval = true;
        if (bval) bcnt = static_cast<uint8_t>(bcnt + 1);
        if (bcnt == 3 || ptw_req_fire) {
            bval = false;
            bwrk = ptw_req_fire;
            bcnt = 0;
        }
        blockmq_cnt.write(bcnt);
        blockmq_valid.write(bval);
        blockmq_work.write(bwrk);

        // ---------------- Update L2TlbPrefetch ----------------
        next_pf_old_reqs = pf_old_reqs;
        next_pf_old_v    = pf_old_v;
        next_pf_old_idx  = pf_old_idx;
        const bool c3_fire = c3_valid && c3_ready;
        const bool pf_in_v = c3_fire && (c3.req.req_info.source < 2) && (!c3.hit || c3.prefetch) && c3.req.isFirst;
        const uint64_t next_line_vpn = (((c3.req.req_info.vpn >> 3) + 1ULL) << 3) & 0x3FFFFFFFFFULL;
        bool pf_already = false;
        for (size_t k = 0; k < 4; ++k) {
            if (pf_old_v[k] && sameSector(pf_old_reqs[k], next_line_vpn)) pf_already = true;
        }
        pf_next_req.update(next_line_vpn, pf_in_v);
        const bool pf_out_fire = arb2_in4_v && arb2_in4_r;
        (void)pf_v_sw.evalComb(pf_in_v && !flush && !pf_already, pf_out_fire, flush);
        if (pf_out_fire) {
            next_pf_old_v[pf_old_idx] = true;
            next_pf_old_reqs[pf_old_idx] = pf_next_req.read();
            next_pf_old_idx = (pf_old_idx == 3) ? 0 : static_cast<uint8_t>(pf_old_idx + 1);
        }
        if (flush) {
            next_pf_old_v.fill(false);
        }

        // ---------------- Update PtwCache 3-Stage Pipeline & Refill ----------------
        next_do_refill_commit = cache_refill_v.read() && !flush;
        next_refill_commit_info = cache_refill_info.read();
        next_refill_commit_level = cache_refill_level.read();
        next_refill_commit_ptes = cache_refill_ptes.read();

        const bool refill_v_now = mem_resp_done && (mem_resp_from_llptw || mem_resp_from_ptw) &&
                                  !flush && !flush_latch[d_src];
        cache_refill_v.write(refill_v_now);
        L2TlbInnerReq r_info{};
        uint8_t r_lvl = 0;
        if (mem_resp_from_llptw && d_src < LLPTWSize) {
            r_info = ll_entries[d_src].req_info;
            r_lvl = 0;
        } else {
            r_info.vpn = ptw_fsm.io_refill_req_info_vpn;
            r_info.s2xlate = ptw_fsm.io_refill_req_info_s2xlate;
            r_info.source = ptw_fsm.io_refill_req_info_source;
            r_lvl = ptw_refill_level_reg.read();
        }
        cache_refill_info.update(r_info, refill_v_now);
        cache_refill_level.update(r_lvl, refill_v_now);
        cache_refill_ptes.update(refill_data_tmp, refill_v_now);

        const CacheStageResult& c1_cur = c_s1_res.read();
        const CacheStageResult& c2_cur = c_s2_res.read();

        next_l3_hit_touch = c_s1_v1cycle.read() && c1_cur.l3Hit;
        next_l3_hit_way   = c1_cur.l3HitWay;
        next_l2_hit_touch = c_s1_v1cycle.read() && c1_cur.l2Hit;
        next_l2_hit_way   = c1_cur.l2HitWay;
        next_sp_hit_touch = c_s1_v1cycle.read() && c1_cur.spHit;
        next_sp_hit_way   = c1_cur.spHitWay;

        next_l1_hit_touch = c_s2_v1cycle.read() && c2_cur.l1Hit;
        next_l1_hit_set   = static_cast<uint8_t>((c2_cur.req.req_info.vpn >> 12) & 0x3u);
        next_l1_hit_way   = c2_cur.l1HitWay;
        next_l0_hit_touch = c_s2_v1cycle.read() && c2_cur.l0Hit;
        next_l0_hit_set   = static_cast<uint8_t>((c2_cur.req.req_info.vpn >> 3) & 0x3Fu);
        next_l0_hit_way   = c2_cur.l0HitWay;
        CacheStageResult c1_to_s2 = c1_cur;
        CacheStageResult c2_to_s3 = c2_cur;
        for (uint8_t k = 0; k < 4; ++k) {
            const bool bw1 = refillBypass(c1_cur.req.req_info.vpn, c1_cur.req.req_info.s2xlate, k);
            c1_to_s2.bypassed[k] = bw1 || (c_s1_byp_reg[k].read() && !c_s1_v1cycle.read());
            c_s1_byp_reg[k].write(c_s1_v1cycle.read() ? bw1 : ((cache_refill_v.read() && bw1) || c_s1_byp_reg[k].read()));

            const bool bw2 = refillBypass(c2_cur.req.req_info.vpn, c2_cur.req.req_info.s2xlate, k);
            c2_to_s3.bypassed[k] = c2_cur.bypassed[k] || bw2 || (c_s2_byp_reg[k].read() && !c_s2_v1cycle.read());
            c_s2_byp_reg[k].write(c_s2_v1cycle.read() ? bw2 : ((cache_refill_v.read() && bw2) || c_s2_byp_reg[k].read()));
        }

        // Stage 3 <- Stage 2
        const bool s2_fire = c_s2_v.read() && (!c_s3_v.read() || c3_ready);
        if (flush) {
            c_s3_v.write(false);
            c_s3_res.update(c3, false);
        } else if (s2_fire) {
            c_s3_v.write(true);
            c_s3_res.update(c2_to_s3, true);
        } else if (c3_fire) {
            c_s3_v.write(false);
            c_s3_res.update(c3, false);
        } else {
            c_s3_v.write(c_s3_v.read());
            c_s3_res.update(c3, false);
        }

        // Stage 2 <- Stage 1
        const bool s1_fire = c_s1_v.read() && s2_ready;
        c_s2_v1cycle.write(s1_fire && !flush);
        if (flush) {
            c_s2_v.write(false);
            c_s2_res.update(c2_cur, false);
        } else if (s1_fire) {
            c_s2_v.write(true);
            c_s2_res.update(c1_to_s2, true);
        } else if (s2_fire) {
            c_s2_v.write(false);
            c_s2_res.update(c2_cur, false);
        } else {
            c_s2_v.write(c_s2_v.read());
            c_s2_res.update(c2_cur, false);
        }

        // Stage 1 <- arb2 (stageReq: SRAM & register array read happens on stageReq.fire!)
        const bool s0_fire = arb2_out_v && cache_req_ready;
        c_s1_v1cycle.write(s0_fire && !flush);
        if (flush) {
            c_s1_v.write(false);
            c_s1_res.update(c_s1_res.read(), false);
        } else if (s0_fire) {
            c_s1_v.write(true);
            c_s1_res.update(lookupCache(arb2_req, csr), true);
        } else if (s1_fire) {
            c_s1_v.write(false);
            c_s1_res.update(c_s1_res.read(), false);
        } else {
            c_s1_v.write(c_s1_v.read());
            c_s1_res.update(c_s1_res.read(), false);
        }

        // ---------------- Update tlbCounter ----------------
        uint8_t req_cnt = 0, resp_cnt = 0;
        for (size_t i = 0; i < 2; ++i) {
            if (tlb_req_valid[i] && io_tlb_req_ready[i]) ++req_cnt;
            if (io_tlb_resp_valid[i] && tlb_resp_ready[i]) ++resp_cnt;
        }
        if (flush) {
            tlb_counter.write(0);
        } else {
            tlb_counter.write(static_cast<uint8_t>(tlb_counter.read() + req_cnt - resp_cnt));
        }
    }

    void posedge(bool in_reset = false) {
        const MemSfenceBundle sf_cur = sfence_dup.read();
        const MemTlbCsrBundle csr_cur = csr_dup.read();

        ptw_fsm.posedge();
        sfence_dup.posedge();
        csr_dup.posedge();
        l2_pmp.posedge(in_reset);

        c_s1_res.posedge();
        c_s2_res.posedge();
        c_s3_res.posedge();
        cache_refill_info.posedge();
        cache_refill_level.posedge();
        cache_refill_ptes.posedge();

        miss_queue.posedge(in_reset);
        pf_next_req.posedge();
        ll_mem_arb.posedge(in_reset);
        ll_addr_reg.posedge();

        ptw_resp_pte_reg.posedge();
        ptw_refill_level_reg.posedge();

        tl_buf_a.posedge(in_reset);
        tl_buf_d.posedge(in_reset);

        req_addr_low = next_req_addr_low;
        refill_data_64b = next_refill_data_64b;
        ll_resp_sector_reg = next_ll_resp_sector_reg;
        pf_old_reqs = next_pf_old_reqs;

        if (in_reset) {
            tlb_counter.reset();
            c_s1_v.reset();
            c_s2_v.reset();
            c_s3_v.reset();
            c_s1_v1cycle.reset();
            c_s2_v1cycle.reset();
            for (auto& r : c_s1_byp_reg) r.reset();
            for (auto& r : c_s2_byp_reg) r.reset();
            cache_refill_v.reset();
            blockmq_cnt.reset();
            blockmq_valid.reset();
            blockmq_work = Reg<bool>{true};
            pf_old_v.fill(false);
            pf_old_idx = 0;
            pf_v_sw.reset();
            ll_state.fill(LLState::Idle);
            ll_enq_ptr_reg.reset();
            ll_need_addr_check.reset();
            waiting_resp.fill(false);
            flush_latch.fill(false);
            d_beat_cnt.reset();
            for (auto& e : l3_cache) e.valid = false;
            for (auto& e : l2_cache) e.valid = false;
            for (auto& s : l1_sec_cache) for (auto& e : s) e.valid = false;
            for (auto& s : l0_cache) for (auto& e : s) e.valid = false;
            for (auto& e : sp_cache) e.valid = false;
            l3_plru.reset();
            l2_plru.reset();
            for (auto& r : l1_plru) r.reset();
            for (auto& r : l0_plru) r.reset();
            sp_plru.reset();
        } else {
            tlb_counter.posedge();
            c_s1_v.posedge();
            c_s2_v.posedge();
            c_s3_v.posedge();
            c_s1_v1cycle.posedge();
            c_s2_v1cycle.posedge();
            for (auto& r : c_s1_byp_reg) r.posedge();
            for (auto& r : c_s2_byp_reg) r.posedge();
            cache_refill_v.posedge();
            blockmq_cnt.posedge();
            blockmq_valid.posedge();
            blockmq_work.posedge();
            pf_old_v = next_pf_old_v;
            pf_old_idx = next_pf_old_idx;
            pf_v_sw.posedge();
            ll_state = next_ll_state;
            ll_entries = next_ll_entries;
            ll_enq_ptr_reg.posedge();
            ll_need_addr_check.posedge();
            waiting_resp = next_waiting_resp;
            flush_latch = next_flush_latch;
            d_beat_cnt.posedge();

            RefillPlruEvent rev{};
            if (next_do_refill_commit) {
                rev = commitRefill(next_refill_commit_info, next_refill_commit_level, next_refill_commit_ptes, csr_cur);
            }
            // Exact 1:1 PtwCache.sv PLRU updates (lines 26074-26512)
            if (next_l3_hit_touch) {
                l3_plru.access(next_l3_hit_way);
            }
            if (rev.l2) {
                l2_plru.access(rev.l2_idx);
            } else if (rev.l3) {
                l2_plru.access(rev.l3_idx); // PageTableCache.scala:905 / PtwCache.sv:26125
            } else if (next_l2_hit_touch) {
                l2_plru.access(next_l2_hit_way);
            }
            if (rev.sp) {
                sp_plru.access(rev.sp_idx);
            } else if (next_sp_hit_touch) {
                sp_plru.access(next_sp_hit_way);
            }
            for (size_t s = 0; s < 4; ++s) {
                if (rev.l1 && rev.l1_set == s) {
                    l1_plru[s].access(rev.l1_way);
                } else if (next_l1_hit_touch && next_l1_hit_set == s) {
                    l1_plru[s].access(next_l1_hit_way);
                }
            }
            for (size_t s = 0; s < 64; ++s) {
                if (rev.l0 && rev.l0_set == s) {
                    l0_plru[s].access(rev.l0_way);
                } else if (next_l0_hit_touch && next_l0_hit_set == s) {
                    l0_plru[s].access(next_l0_hit_way);
                }
            }
            if (sf_cur.valid) {
                auto xorFoldAsid3 = [](uint16_t id) -> uint8_t {
                    return static_cast<uint8_t>(((id >> 0) & 7U) ^ ((id >> 3) & 7U) ^ ((id >> 6) & 7U) ^
                                                ((id >> 9) & 7U) ^ ((id >> 12) & 7U) ^ ((id >> 15) & 7U));
                };
                auto xorFoldVpn6 = [](uint64_t vpn) -> uint8_t {
                    uint64_t top = vpn >> 9;
                    return static_cast<uint8_t>(((top >> 0) & 0x3FU) ^ ((top >> 6) & 0x3FU) ^
                                                ((top >> 12) & 0x3FU) ^ ((top >> 18) & 0x3FU) ^
                                                ((top >> 24) & 0x1FU));
                };
                auto allSectorG = [](const std::array<uint64_t, 8>& ptes) -> bool {
                    for (uint64_t pte : ptes) if ((pte & 0x20ULL) == 0) return false;
                    return true;
                };
                auto spVpnHit = [](const LeafSectorCacheEntry& e, uint64_t vpn) -> bool {
                    if (e.level == 0) {
                        bool is_napot = ((e.raw_ptes[0] >> 63) & 1ULL) != 0;
                        return is_napot ? ((e.tag_sector >> 4) == (vpn >> 4)) : (e.tag_sector == vpn);
                    }
                    if (e.level == 1) return (e.tag_sector >> 9) == (vpn >> 9);
                    if (e.level == 2) return (e.tag_sector >> 18) == (vpn >> 18);
                    if (e.level == 3) return (e.tag_sector >> 27) == (vpn >> 27);
                    return false;
                };

                const uint8_t sf_hash_asid = xorFoldAsid3(sf_cur.id);
                const uint8_t target_s2x = sf_cur.hg ? 2 : ((sf_cur.hv || csr_cur.priv_virt) ? 1 : 0);
                const uint64_t sf_vpn = sf_cur.hg
                    ? (((sf_cur.addr << 2) >> 12) & 0x3FFFFFFFFFULL)
                    : ((sf_cur.addr >> 12) & 0x3FFFFFFFFFULL);
                const size_t l0_set = static_cast<size_t>((sf_vpn >> 3) & 0x3FU);
                const uint8_t sf_hash_vpn = xorFoldVpn6(sf_vpn);

                if (sf_cur.rs1) {
                    for (auto& e : l3_cache) {
                        if (!e.valid || e.s2xlate != target_s2x) continue;
                        if (sf_cur.rs2 || sf_cur.hg || (!e.perm_g && e.asid == sf_cur.id)) e.valid = false;
                    }
                    for (auto& e : l2_cache) {
                        if (!e.valid || e.s2xlate != target_s2x) continue;
                        if (sf_cur.rs2 || sf_cur.hg || (!e.perm_g && e.asid == sf_cur.id)) e.valid = false;
                    }
                    for (auto& s : l1_sec_cache) {
                        for (auto& e : s) {
                            if (!e.valid || e.s2xlate != target_s2x) continue;
                            bool g = (e.s2xlate != 2) && allSectorG(e.raw_ptes);
                            if (sf_cur.rs2 || sf_cur.hg || (!g && xorFoldAsid3(e.asid) == sf_hash_asid)) e.valid = false;
                        }
                    }
                    for (auto& s : l0_cache) {
                        for (auto& e : s) {
                            if (!e.valid || e.s2xlate != target_s2x) continue;
                            bool g = (e.s2xlate != 2) && allSectorG(e.raw_ptes);
                            if (sf_cur.rs2 || sf_cur.hg || (!g && xorFoldAsid3(e.asid) == sf_hash_asid)) e.valid = false;
                        }
                    }
                    for (auto& e : sp_cache) {
                        if (!e.valid || e.s2xlate != target_s2x) continue;
                        bool g = (e.s2xlate != 2) && ((e.raw_ptes[0] & 0x20ULL) != 0);
                        if (sf_cur.rs2 || sf_cur.hg || (!g && e.asid == sf_cur.id)) e.valid = false;
                    }
                } else {
                    for (auto& e : l0_cache[l0_set]) {
                        if (!e.valid || e.s2xlate != target_s2x) continue;
                        if (xorFoldVpn6(e.tag_sector << 3) != sf_hash_vpn) continue;
                        bool g = (e.s2xlate != 2) && allSectorG(e.raw_ptes);
                        if (sf_cur.rs2 || sf_cur.hg || (!g && xorFoldAsid3(e.asid) == sf_hash_asid)) e.valid = false;
                    }
                    for (auto& e : sp_cache) {
                        if (!e.valid || e.s2xlate != target_s2x) continue;
                        if (!spVpnHit(e, sf_vpn)) continue;
                        bool g = (e.s2xlate != 2) && ((e.raw_ptes[0] & 0x20ULL) != 0);
                        if (sf_cur.rs2 || sf_cur.hg || (!g && e.asid == sf_cur.id)) e.valid = false;
                    }
                }
            }
        }
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_L2TLB_HH__
