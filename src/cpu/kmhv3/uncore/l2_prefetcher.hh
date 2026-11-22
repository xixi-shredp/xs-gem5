// 1:1 Chisel-to-C++ CoupledL2 Prefetcher Subsystem (PrefetchReceiver, PBOP, VBOP, CDP, PrefetcherMonitor)
// Mirrors rtl/XSCache/src/main/scala/coupledL2/prefetch/{PrefetchParameters,PrefetchReceiver,
// BestOffsetPrefetch,CDP,PrefetcherMonitor,Prefetcher}.scala and rtl/build/rtl/Prefetcher.sv
#ifndef __CPU_KMHV3_UNCORE_L2_PREFETCHER_HH__
#define __CPU_KMHV3_UNCORE_L2_PREFETCHER_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"

namespace gem5::kmhv3::l2 {

namespace MemReqSrc {
    static constexpr uint8_t NoWhere            = 0;
    static constexpr uint8_t CPUInst            = 1;
    static constexpr uint8_t CPULoadData        = 2;
    static constexpr uint8_t CPUStoreData       = 3;
    static constexpr uint8_t CPUAtomicData      = 4;
    static constexpr uint8_t L1InstPrefetch     = 5;
    static constexpr uint8_t L1DataPrefetch     = 6;
    static constexpr uint8_t PTW                = 7;
    static constexpr uint8_t Prefetch2L2BOP     = 8;
    static constexpr uint8_t Prefetch2L2PBOP    = 9;
    static constexpr uint8_t Prefetch2L2SMS     = 10;
    static constexpr uint8_t Prefetch2L2Stream  = 11;
    static constexpr uint8_t Prefetch2L2Stride  = 12;
    static constexpr uint8_t Prefetch2L2TP      = 13;
    static constexpr uint8_t Prefetch2L2Berti   = 14;
    static constexpr uint8_t Prefetch2L2NL      = 15;
    static constexpr uint8_t Prefetch2L2CDP     = 16;
    static constexpr uint8_t Prefetch2L2Unknown = 17;

    inline constexpr bool isCPUReq(uint8_t s) noexcept {
        return s == CPULoadData || s == CPUStoreData || s == CPUAtomicData;
    }
}

namespace PfSrc {
    static constexpr uint8_t NoWhere = 0;
    static constexpr uint8_t SMS     = 1;
    static constexpr uint8_t BOP     = 2;
    static constexpr uint8_t PBOP    = 3;
    static constexpr uint8_t Stream  = 4;
    static constexpr uint8_t Stride  = 5;
    static constexpr uint8_t TP      = 6;
    static constexpr uint8_t Berti   = 7;
    static constexpr uint8_t NL      = 8;
    static constexpr uint8_t CDP     = 9;
    static constexpr size_t  Count   = 10;

    inline constexpr uint8_t fromMemReqSource(uint8_t s) noexcept {
        switch (s) {
            case MemReqSrc::Prefetch2L2BOP:    return BOP;
            case MemReqSrc::Prefetch2L2PBOP:   return PBOP;
            case MemReqSrc::Prefetch2L2SMS:    return SMS;
            case MemReqSrc::Prefetch2L2TP:     return TP;
            case MemReqSrc::Prefetch2L2Stream: return Stream;
            case MemReqSrc::Prefetch2L2Stride: return Stride;
            case MemReqSrc::Prefetch2L2Berti:  return Berti;
            case MemReqSrc::Prefetch2L2NL:     return NL;
            case MemReqSrc::Prefetch2L2CDP:    return CDP;
            default:                           return NoWhere;
        }
    }
}

// Top-level CoupledL2 Prefetch / TLB IO bundles (matching VCoupledL2.h 1:1)
struct PfRecvInBundle {
    uint64_t addr = 0;
    uint8_t pf_source = 0;
    bool addr_valid = false;
};

struct PfCtrlFromCoreBundle {
    bool l2_pf_master_en = false;
    bool l2_pf_recv_en = false;
    bool l2_pbop_en = false;
    bool l2_vbop_en = false;
    bool l2_tp_en = false;
    bool l2_cdp_en = false;
    uint16_t l2_pf_delay_latency = 0;
};

struct L2TlbReqPortBundle {
    // Outputs from CoupledL2
    bool req_valid = false;
    uint64_t req_vaddr = 0;     // [49:0]
    bool req_isPrefetch = false;

    // Inputs to CoupledL2
    bool resp_valid = false;
    uint64_t resp_paddr_0 = 0;  // [47:0]
    uint8_t resp_pbmt = 0;      // [1:0]
    bool resp_miss = false;
    bool resp_excp_gpf_ld = false;
    bool resp_excp_pf_ld = false;
    bool resp_excp_af_ld = false;
    bool pmp_resp_ld = false;
    bool pmp_resp_mmio = false;
};

// Full-address <-> (fullTag[31:0], fullSet[9:0]) helpers (48b paddr: [47:16] tag, [15:6] set, [5:0] off)
inline constexpr void parseFullAddr48(uint64_t paddr, uint32_t& tag, uint16_t& set) noexcept {
    tag = static_cast<uint32_t>((paddr >> 16) & 0xFFFFFFFFULL);
    set = static_cast<uint16_t>((paddr >> 6) & 0x3FFULL);
}

inline constexpr uint64_t makeFullAddr48(uint32_t tag, uint16_t set) noexcept {
    return ((static_cast<uint64_t>(tag) << 16) | (static_cast<uint64_t>(set & 0x3FFu) << 6)) & 0xFFFFFFFFFFFFULL;
}

struct L2PrefetchReq {
    uint32_t tag = 0;        // [31:0] fullTagBits
    uint16_t set = 0;        // [9:0]  setBits (low 2 bits = bank)
    uint64_t vaddr = 0;      // [43:0] vaddr without 6 offset bits
    bool needT = false;
    uint8_t source = 0;      // [7:0]
    uint8_t pfSource = 0;    // [4:0] MemReqSrc
    uint8_t cdpPfDepth = 0;  // [1:0]

    [[nodiscard]] constexpr uint64_t addr() const noexcept { return makeFullAddr48(tag, set); }
    [[nodiscard]] constexpr uint64_t setaddr() const noexcept {
        return (static_cast<uint64_t>(tag) << 10) | (set & 0x3FFu);
    }
    [[nodiscard]] constexpr bool needAck() const noexcept {
        return pfSource == MemReqSrc::Prefetch2L2BOP || pfSource == MemReqSrc::Prefetch2L2PBOP;
    }
};

struct L2PrefetchResp {
    uint32_t tag = 0;
    uint16_t set = 0;
    uint64_t vaddr = 0;
    uint8_t pfSource = 0;

    [[nodiscard]] constexpr bool isBOP() const noexcept { return pfSource == MemReqSrc::Prefetch2L2BOP; }
    [[nodiscard]] constexpr bool isPBOP() const noexcept { return pfSource == MemReqSrc::Prefetch2L2PBOP; }
};

struct L2PrefetchTrain {
    uint32_t tag = 0;
    uint16_t set = 0;
    bool needT = false;
    uint8_t source = 0;
    uint64_t vaddr = 0; // [43:0]
    bool hit = false;
    bool prefetched = false;
    uint8_t pfsource = 0;  // [3:0] PfSrc
    uint8_t reqsource = 0; // [4:0] MemReqSrc
    uint32_t evict_tag = 0;
    uint16_t evict_set = 0;
    bool cdp_vpn_train_valid = false;
    bool cdp_filter_train_hit = false;
    bool cdp_filter_train_evict = false;
    bool is_cdp_train = false;
    bool is_other_train = false;

    [[nodiscard]] constexpr uint64_t addr() const noexcept { return makeFullAddr48(tag, set); }
    [[nodiscard]] constexpr uint64_t evict_addr() const noexcept { return makeFullAddr48(evict_tag, evict_set); }
};

struct L2CDPDetectTask512 {
    std::array<uint64_t, 8> data{};
    uint8_t pfDepth = 0;
    uint8_t pfSource = 0;
    bool isHit = false;
};

struct L2CDPDetectTask256 {
    std::array<uint64_t, 4> data{};
    uint8_t pfDepth = 0;
    uint8_t pfSource = 0;
    bool isHit = false;
};

struct L2CDPDetectTask64 {
    uint64_t data = 0;
    uint8_t pfDepth = 0;
    uint8_t pfSource = 0;
    bool isHit = false;
};

struct PrefetchStatDelta {
    std::array<uint8_t, PfSrc::Count> pfSentVec{};
    std::array<uint8_t, PfSrc::Count> pfHitVec{};
};

struct PrefetchStat {
    std::array<uint64_t, PfSrc::Count> pfSentVec{};
    std::array<uint64_t, PfSrc::Count> pfHitVec{};
};

struct PfStatInMSHRBundle {
    bool hitPf = false;
    uint8_t hitPfReqSrc = 0;
    bool pfLate = false;
    uint8_t pfLateReqSrc = 0;
    uint8_t pfLateHitReqSrc = 0;
};

// =============================================================================
// 1:1 OverwriteQueue (OverwriteQueue.scala)
// =============================================================================
template <typename T, size_t Entries, bool HasFlow = true>
class OverwriteQueue {
    static_assert(Entries > 1 && (Entries & (Entries - 1)) == 0);
private:
    std::array<Reg<T>, Entries> queue{};
    Reg<bool> maybe_full{false};
    Reg<uint8_t> headPtr{0};
    Reg<uint8_t> tailPtr{0};

    static constexpr uint8_t wrapInc(uint8_t p) noexcept {
        return static_cast<uint8_t>((p + 1u == Entries) ? 0u : (p + 1u));
    }

public:
    void reset() {
        for (auto& e : queue) e.reset();
        maybe_full.reset();
        headPtr.reset();
        tailPtr.reset();
    }

    void evalComb(bool enq_valid, const T& enq_bits, bool deq_ready,
                  bool& enq_ready, bool& deq_valid, T& deq_bits) {
        enq_ready = true;
        bool full = (headPtr.q == tailPtr.q) && maybe_full.q;
        bool empty = (headPtr.q == tailPtr.q) && !maybe_full.q;
        deq_valid = HasFlow ? (!empty || enq_valid) : !empty;

        bool do_deq = deq_valid && deq_ready;
        bool do_enq = enq_valid;
        bool flowHappens = HasFlow && empty && do_enq && deq_ready;
        bool overwriteHappens = full && do_enq && !do_deq;

        deq_bits = flowHappens ? enq_bits : queue[headPtr.q].q;

        for (size_t i = 0; i < Entries; ++i) queue[i].d = queue[i].q;
        if (do_enq && !flowHappens) {
            queue[tailPtr.q].d = enq_bits;
        }
        tailPtr.d = do_enq ? wrapInc(tailPtr.q) : tailPtr.q;
        headPtr.d = (do_deq || overwriteHappens) ? wrapInc(headPtr.q) : headPtr.q;

        if (overwriteHappens) {
            maybe_full.d = true;
        } else if (do_enq != do_deq) {
            maybe_full.d = do_enq;
        } else {
            maybe_full.d = maybe_full.q;
        }
    }

    void posedge() {
        for (auto& e : queue) e.posedge();
        maybe_full.posedge();
        headPtr.posedge();
        tailPtr.posedge();
    }
};

// =============================================================================
// 1:1 MIMOQueue (MIMOQueue.scala: Entries=8, OutCnt=1)
// =============================================================================
template <typename T, size_t Entries, size_t InCnt>
class MIMOQueue1Out {
    static_assert((Entries & (Entries - 1)) == 0);
    static constexpr uint8_t IdxMask = static_cast<uint8_t>(Entries - 1);
    static constexpr uint8_t PtrMask = static_cast<uint8_t>((Entries << 1) - 1);
    static constexpr uint8_t MsbBit  = static_cast<uint8_t>(Entries);

private:
    std::array<Reg<T>, Entries> ram{};
    Reg<uint8_t> enq_ptr{0};
    Reg<uint8_t> deq_ptr{0};

    static constexpr bool isFull(uint8_t p1, uint8_t p2) noexcept {
        return ((p1 ^ p2) & MsbBit) != 0u && ((p1 ^ p2) & IdxMask) == 0u;
    }

public:
    void reset() {
        enq_ptr.reset();
        deq_ptr.reset();
    }

    void evalComb(const std::array<bool, InCnt>& enq_valid,
                  const std::array<T, InCnt>& enq_bits,
                  bool deq_ready,
                  std::array<bool, InCnt>& enq_ready,
                  bool& deq_valid, T& deq_bits) {
        deq_valid = (deq_ptr.q != enq_ptr.q);
        deq_bits = ram[deq_ptr.q & IdxMask].q;
        bool deq_fire = deq_valid && deq_ready;
        deq_ptr.d = deq_fire ? static_cast<uint8_t>((deq_ptr.q + 1u) & PtrMask) : deq_ptr.q;

        for (size_t i = 0; i < Entries; ++i) ram[i].d = ram[i].q;

        uint8_t cur_ptr = enq_ptr.q;
        bool last_fire = false;
        uint8_t last_ptr = cur_ptr;
        for (size_t j = 0; j < InCnt; ++j) {
            bool rdy = !isFull(cur_ptr, deq_ptr.q);
            enq_ready[j] = rdy;
            bool fire = enq_valid[j] && rdy;
            if (fire) {
                ram[cur_ptr & IdxMask].d = enq_bits[j];
            }
            last_ptr = cur_ptr;
            last_fire = fire;
            cur_ptr = static_cast<uint8_t>((cur_ptr + (fire ? 1u : 0u)) & PtrMask);
        }
        enq_ptr.d = last_fire ? static_cast<uint8_t>((last_ptr + 1u) & PtrMask) : enq_ptr.q;
    }

    void posedge() {
        for (auto& e : ram) e.posedge();
        enq_ptr.posedge();
        deq_ptr.posedge();
    }
};

// =============================================================================
// 1:1 Chisel RRArbiter / RRArbiterInit
// =============================================================================
template <size_t N>
class RRArbiterInitN {
private:
    Reg<uint8_t> lastGrant{0};

public:
    void reset() { lastGrant.reset(); }

    void evalComb(const std::array<bool, N>& in_valid, bool out_ready,
                  std::array<bool, N>& in_ready, bool& out_valid, size_t& chosen) {
        std::array<bool, N> validMask{};
        bool anyValidMask = false;
        for (size_t i = 0; i < N; ++i) {
            validMask[i] = in_valid[i] && (i > lastGrant.q);
            if (validMask[i]) anyValidMask = true;
        }
        chosen = N - 1;
        if (anyValidMask) {
            for (size_t i = 0; i < N; ++i) {
                if (validMask[i]) { chosen = i; break; }
            }
        } else {
            for (size_t i = 0; i + 1 < N; ++i) {
                if (in_valid[i]) { chosen = i; break; }
            }
        }
        out_valid = in_valid[chosen];

        for (size_t i = 0; i < N; ++i) {
            bool rdy_hi = true;
            for (size_t j = 0; j < i; ++j) {
                if (validMask[j]) rdy_hi = false;
            }
            bool rdy_lo = !anyValidMask;
            for (size_t j = 0; j < i; ++j) {
                if (in_valid[j]) rdy_lo = false;
            }
            bool g = (i > lastGrant.q) ? (rdy_hi || rdy_lo) : rdy_lo;
            in_ready[i] = out_ready && g;
        }

        lastGrant.d = (out_valid && out_ready) ? static_cast<uint8_t>(chosen) : lastGrant.q;
    }

    void posedge() { lastGrant.posedge(); }
};

// =============================================================================
// 1:1 4-Way Set-Associative PLRU (Replacer.scala SetAssocReplacer plru)
// =============================================================================
template <size_t Sets>
class SetAssocPLRU4 {
private:
    std::array<Reg<uint8_t>, Sets> state_vec{};

public:
    void reset() {
        for (auto& r : state_vec) r.reset();
    }

    [[nodiscard]] uint8_t way(size_t set) const noexcept {
        uint8_t s = state_vec[set % Sets].q & 0x7u;
        if ((s & 0x4u) != 0u) {
            return ((s & 0x2u) != 0u) ? 3u : 2u;
        } else {
            return ((s & 0x1u) != 0u) ? 1u : 0u;
        }
    }

    void prepareIdle() {
        for (size_t i = 0; i < Sets; ++i) state_vec[i].d = state_vec[i].q;
    }

    void access(size_t set, uint8_t touch_way) {
        size_t idx = set % Sets;
        uint8_t s = state_vec[idx].q & 0x7u;
        uint8_t w = touch_way & 0x3u;
        bool set_left_older = ((w & 0x2u) == 0u);
        uint8_t left_bit = (s >> 1) & 1u;
        uint8_t right_bit = s & 1u;
        uint8_t next_left = set_left_older ? left_bit : static_cast<uint8_t>((w & 1u) ^ 1u);
        uint8_t next_right = set_left_older ? static_cast<uint8_t>((w & 1u) ^ 1u) : right_bit;
        state_vec[idx].d = static_cast<uint8_t>(((set_left_older ? 1u : 0u) << 2) | (next_left << 1) | next_right);
    }

    void posedge() {
        for (auto& r : state_vec) r.posedge();
    }
};

// =============================================================================
// 1:1 PrefetchReceiver (PrefetchReceiver.scala)
// =============================================================================
inline void evalPrefetchReceiver(bool enable, bool recv_valid, uint64_t recv_addr, uint8_t recv_pfSource,
                                 bool& req_valid, L2PrefetchReq& req_bits) noexcept {
    req_valid = enable && recv_valid;
    req_bits = L2PrefetchReq{};
    parseFullAddr48(recv_addr, req_bits.tag, req_bits.set);
    req_bits.vaddr = 0;
    req_bits.needT = false;
    req_bits.source = 0;
    req_bits.pfSource = recv_pfSource & 0x1Fu;
    req_bits.cdpPfDepth = 0;
}

// =============================================================================
// 1:1 Best-Offset Prefetchers: PBOP & VBOP (BestOffsetPrefetch.scala)
// =============================================================================
template <size_t FullAddrBits>
class BopDelayQueue {
    static constexpr size_t Entries = 16;
    static constexpr uint64_t NoOffMask = (1ULL << (FullAddrBits - 6)) - 1ULL;

    struct Entry {
        uint64_t addrNoOffset = 0;
        uint16_t cnt = 0;
    };

    std::array<Reg<Entry>, Entries> queue{};
    std::array<Reg<bool>, Entries> valids{};
    Reg<uint8_t> head{0};
    Reg<uint8_t> tail{0};

public:
    void reset() {
        for (auto& e : queue) e.reset();
        for (auto& v : valids) v.reset();
        head.reset();
        tail.reset();
    }

    void evalComb(uint16_t pfCtrlDelay, bool in_valid, uint64_t in_addrNoOff, bool out_ready,
                  bool& in_ready, bool& out_valid, uint64_t& out_addr) {
        bool empty = (head.q == tail.q) && !valids[Entries - 1].q;
        bool full  = (head.q == tail.q) && valids[Entries - 1].q;
        out_valid = !empty && (queue[head.q].q.cnt == 0u) && valids[head.q].q;
        out_addr = (queue[head.q].q.addrNoOffset << 6) & ((1ULL << FullAddrBits) - 1ULL);
        in_ready = true;

        uint16_t setLatency = (pfCtrlDelay != 0u) ? (pfCtrlDelay & 0x3FFu) : 300u;

        for (size_t i = 0; i < Entries; ++i) {
            queue[i].d = queue[i].q;
            if (queue[i].q.cnt != 0u) {
                queue[i].d.cnt = static_cast<uint16_t>(queue[i].q.cnt - 1u);
            }
            valids[i].d = valids[i].q;
        }
        head.d = head.q;
        tail.d = tail.q;

        if (in_valid && !full) {
            queue[tail.q].d.addrNoOffset = in_addrNoOff & NoOffMask;
            queue[tail.q].d.cnt = setLatency;
            valids[tail.q].d = true;
            tail.d = static_cast<uint8_t>((tail.q + 1u) & 0xFu);
        }
        if (out_valid && out_ready) {
            valids[head.q].d = false;
            head.d = static_cast<uint8_t>((head.q + 1u) & 0xFu);
        }
    }

    void posedge() {
        for (auto& e : queue) e.posedge();
        for (auto& v : valids) v.posedge();
        head.posedge();
        tail.posedge();
    }
};

template <size_t FullAddrBits>
class BopRecentRequestTable {
    static constexpr size_t Entries = 256;
    static constexpr uint64_t AddrMask = (1ULL << FullAddrBits) - 1ULL;

    struct RREntry {
        bool valid = false;
        uint16_t tag = 0; // 12 bits
    };

    // Single-port SRAM with 256-cycle shouldReset scan (SRAMTemplate_308.sv)
    std::array<RREntry, Entries> sram{};
    Reg<bool> resetState{true};
    Reg<uint8_t> resetSet{0};
    Reg<RREntry> rdata_reg{};

    Reg<bool> s1_valid{false};
    Reg<uint8_t> s1_ptr{0};
    Reg<uint16_t> s1_req_tag{0};
    Reg<bool> s2_valid{false};
    Reg<uint8_t> s2_ptr{0};
    Reg<bool> s2_hit{false};

    static constexpr uint8_t idxHash(uint64_t addr) noexcept {
        uint64_t line = (addr & AddrMask) >> 6;
        return static_cast<uint8_t>((line & 0xFFULL) ^ ((line >> 8) & 0xFFULL));
    }
    static constexpr uint16_t tagPart(uint64_t addr) noexcept {
        uint64_t line = (addr & AddrMask) >> 6;
        return static_cast<uint16_t>((line >> 8) & 0xFFFULL);
    }

    bool pending_wen = false;
    uint8_t pending_waddr = 0;
    RREntry pending_wdata{};

public:
    void reset() {
        resetState.reset();
        resetSet.reset();
        rdata_reg.reset();
        s1_valid.reset();
        s1_ptr.reset();
        s1_req_tag.reset();
        s2_valid.reset();
        s2_ptr.reset();
        s2_hit.reset();
        pending_wen = false;
    }

    [[nodiscard]] bool wReady(bool r_req_valid) const noexcept {
        return !resetState.q && !r_req_valid;
    }
    [[nodiscard]] bool respValid() const noexcept { return s2_valid.q; }
    [[nodiscard]] uint8_t respPtr() const noexcept { return s2_ptr.q; }
    [[nodiscard]] bool respHit() const noexcept { return s2_hit.q; }

    void evalComb(bool w_valid, uint64_t w_addr,
                  bool r_req_valid, uint64_t r_addr_base, int64_t r_signed_offset, uint8_t r_ptr,
                  bool& w_ready_out) {
        bool sram_w_valid = w_valid && !r_req_valid;
        bool sram_r_ready = !resetState.q && !sram_w_valid;
        w_ready_out = !resetState.q && !r_req_valid;

        uint64_t signed_byte_off = static_cast<uint64_t>(r_signed_offset * 64);
        uint64_t rAddr = (r_addr_base - signed_byte_off) & AddrMask;

        bool r_fire = r_req_valid && sram_r_ready;
        rdata_reg.d = r_fire ? sram[idxHash(rAddr)] : rdata_reg.q;

        bool cur_s1_hit = rdata_reg.q.valid && (rdata_reg.q.tag == s1_req_tag.q);

        s1_valid.d = r_fire;
        s1_ptr.d = r_ptr;
        s1_req_tag.d = tagPart(rAddr);

        s2_valid.d = s1_valid.q;
        s2_ptr.d = s1_valid.q ? s1_ptr.q : s2_ptr.q;
        s2_hit.d = s1_valid.q ? cur_s1_hit : s2_hit.q;

        pending_wen = false;
        if (resetState.q) {
            pending_wen = true;
            pending_waddr = resetSet.q;
            pending_wdata = RREntry{false, 0};
            resetSet.d = static_cast<uint8_t>(resetSet.q + 1u);
            resetState.d = (resetSet.q == 255u) ? false : true;
        } else {
            resetSet.d = resetSet.q;
            resetState.d = false;
            if (sram_w_valid) {
                pending_wen = true;
                pending_waddr = idxHash(w_addr);
                pending_wdata = RREntry{true, tagPart(w_addr)};
            }
        }
    }

    void posedge() {
        if (pending_wen) {
            sram[pending_waddr] = pending_wdata;
        }
        resetState.posedge();
        resetSet.posedge();
        rdata_reg.posedge();
        s1_valid.posedge();
        s1_ptr.posedge();
        s1_req_tag.posedge();
        s2_valid.posedge();
        s2_ptr.posedge();
        s2_hit.posedge();
    }
};

template <size_t NumScores, uint8_t BadScore>
class BopOffsetScoreTable {
    static constexpr uint8_t ScoreMax = 31;
    static constexpr uint8_t RoundMax = 50;

    Reg<int16_t> prefetchOffset{2};
    Reg<bool> prefetchDisable{false};
    std::array<Reg<uint8_t>, NumScores> st{};
    Reg<uint8_t> ptr{0};
    Reg<uint8_t> round{0};
    Reg<int16_t> bestOffset{2};
    Reg<uint8_t> bestScore{0};
    Reg<bool> state_learn{false}; // false = s_idle, true = s_learn

public:
    void reset() {
        prefetchOffset.reset();
        prefetchDisable.reset();
        for (auto& s : st) s.reset();
        ptr.reset();
        round.reset();
        bestOffset.reset();
        bestScore.reset();
        state_learn.reset();
    }

    [[nodiscard]] bool reqReady() const noexcept { return state_learn.q; }
    [[nodiscard]] int16_t getPrefetchOffset() const noexcept { return prefetchOffset.q; }
    [[nodiscard]] bool getPrefetchDisable() const noexcept { return prefetchDisable.q; }

    void evalComb(const std::array<int16_t, NumScores>& offList,
                  bool req_valid, uint64_t req_addr,
                  bool test_resp_valid, uint8_t test_resp_ptr, bool test_resp_hit,
                  bool& test_req_valid, uint64_t& test_req_addr, int64_t& test_req_offset, uint8_t& test_req_ptr) {
        test_req_valid = state_learn.q && req_valid;
        test_req_addr = req_addr;
        uint8_t cur_ptr = (ptr.q < NumScores) ? ptr.q : 0u;
        test_req_offset = offList[cur_ptr];
        test_req_ptr = ptr.q;

        prefetchOffset.d = prefetchOffset.q;
        prefetchDisable.d = prefetchDisable.q;
        for (size_t i = 0; i < NumScores; ++i) st[i].d = st[i].q;
        ptr.d = ptr.q;
        round.d = round.q;
        bestOffset.d = bestOffset.q;
        bestScore.d = bestScore.q;
        state_learn.d = state_learn.q;

        if (!state_learn.q) {
            for (size_t i = 0; i < NumScores; ++i) st[i].d = 0;
            ptr.d = 0;
            round.d = 0;
            bestScore.d = 0;
            prefetchOffset.d = bestOffset.q;
            prefetchDisable.d = (bestScore.q < BadScore);
            state_learn.d = true;
        } else {
            if (test_req_valid) {
                bool roundFinish = (ptr.q == NumScores - 1u);
                ptr.d = roundFinish ? 0u : static_cast<uint8_t>(ptr.q + 1u);
                round.d = roundFinish ? static_cast<uint8_t>((round.q + 1u) & 0x3Fu) : round.q;
            }
            if (round.q >= RoundMax) {
                state_learn.d = false;
            }
            if (test_resp_valid && test_resp_hit && test_resp_ptr < NumScores) {
                uint8_t oldScore = st[test_resp_ptr].q;
                uint8_t newScore = static_cast<uint8_t>((oldScore + 1u) & 0x1Fu);
                int16_t offset = offList[test_resp_ptr];
                st[test_resp_ptr].d = newScore;
                if (newScore > bestScore.q) {
                    bestOffset.d = offset;
                    bestScore.d = newScore;
                }
                if (newScore >= ScoreMax) {
                    state_learn.d = false;
                }
            }
        }
    }

    void posedge() {
        prefetchOffset.posedge();
        prefetchDisable.posedge();
        for (auto& s : st) s.posedge();
        ptr.posedge();
        round.posedge();
        bestOffset.posedge();
        bestScore.posedge();
        state_learn.posedge();
    }
};

class PBestOffsetPrefetch {
    static constexpr size_t NumScores = 37;
    static constexpr std::array<int16_t, NumScores> kOffsets = {
        -32, -30, -27, -25, -24, -20, -18, -16, -15,
        -12, -10,  -9,  -8,  -6,  -5,  -4,  -3,  -2, -1,
          1,   2,   3,   4,   5,   6,   8,   9,  10,
         12,  15,  16,  18,  20,  24,  25,  27,  30
    };

    BopDelayQueue<48> delayQueue{};
    BopRecentRequestTable<48> rrTable{};
    BopOffsetScoreTable<NumScores, 1> scoreTable{};

    Reg<L2PrefetchReq> req_reg{};
    Reg<bool> req_valid{false};

public:
    void reset() {
        delayQueue.reset();
        rrTable.reset();
        scoreTable.reset();
        req_reg.reset();
        req_valid.reset();
    }

    [[nodiscard]] bool peekRespReady(bool train_valid) const noexcept {
        return rrTable.wReady(scoreTable.reqReady() && train_valid);
    }

    void evalComb(bool enable, uint16_t delayLatency,
                  bool train_valid, const L2PrefetchTrain& train_bits,
                  bool req_ready, bool& train_ready,
                  bool& out_req_valid, L2PrefetchReq& out_req_bits,
                  bool& resp_ready) {
        int16_t pfOff = scoreTable.getPrefetchOffset();
        bool pfDisable = scoreTable.getPrefetchDisable();
        uint64_t oldAddr = train_bits.addr();
        uint64_t oldAddrNoOff = oldAddr >> 6;
        uint64_t newAddr = (oldAddr + static_cast<uint64_t>(static_cast<int64_t>(pfOff) * 64)) & 0xFFFFFFFFFFFFULL;
        bool crossPage = ((newAddr >> 12) != (oldAddr >> 12));

        bool test_req_v = false;
        uint64_t test_req_addr = 0;
        int64_t test_req_off = 0;
        uint8_t test_req_ptr = 0;
        scoreTable.evalComb(kOffsets, train_valid, oldAddr,
                            rrTable.respValid(), rrTable.respPtr(), rrTable.respHit(),
                            test_req_v, test_req_addr, test_req_off, test_req_ptr);

        bool rr_w_ready_peek = rrTable.wReady(test_req_v);
        bool dq_in_rdy = false, dq_out_v = false;
        uint64_t dq_out_addr = 0;
        delayQueue.evalComb(delayLatency, train_valid, oldAddrNoOff, rr_w_ready_peek,
                            dq_in_rdy, dq_out_v, dq_out_addr);

        bool rr_w_ready = false;
        rrTable.evalComb(dq_out_v, dq_out_addr,
                         test_req_v, test_req_addr, test_req_off, test_req_ptr,
                         rr_w_ready);

        out_req_valid = req_valid.q;
        out_req_bits = req_reg.q;
        out_req_bits.pfSource = MemReqSrc::Prefetch2L2PBOP;

        bool req_fire = req_valid.q && req_ready;
        bool st_fire = train_valid && scoreTable.reqReady();

        req_reg.d = req_reg.q;
        req_valid.d = req_fire ? false : req_valid.q;
        if (st_fire) {
            parseFullAddr48(newAddr, req_reg.d.tag, req_reg.d.set);
            req_reg.d.vaddr = 0;
            req_reg.d.needT = train_bits.needT;
            req_reg.d.source = train_bits.source;
            req_reg.d.pfSource = MemReqSrc::Prefetch2L2PBOP;
            req_reg.d.cdpPfDepth = 0;
            req_valid.d = enable && !crossPage && !pfDisable;
        }

        train_ready = dq_in_rdy && scoreTable.reqReady() && (!req_valid.q || req_ready);
        resp_ready = rr_w_ready;
    }

    void posedge() {
        delayQueue.posedge();
        rrTable.posedge();
        scoreTable.posedge();
        req_reg.posedge();
        req_valid.posedge();
    }
};

class VbopReqBuffer {
    static constexpr size_t FilterSize = 16;

    struct ReqBundle {
        uint64_t full_vaddr = 0; // [49:0]
        bool needT = false;
        uint8_t source = 0;
    };

    struct Entry {
        bool paddrValid = false;
        uint64_t vaddrNoOffset = 0; // [43:0]
        uint64_t paddrNoOffset = 0; // [41:0]
        bool replayEn = false;
        uint8_t replayCnt = 0;      // [3:0]
        bool needT = false;
        uint8_t source = 0;
    };

    std::array<Reg<bool>, FilterSize> valids{};
    std::array<Reg<Entry>, FilterSize> entries{};
    TwoLevelRRArbiterN<FilterSize> tlb_req_arb{};
    TwoLevelRRArbiterN<FilterSize> pf_req_arb{};

    Reg<bool> tlb_out_valid{false};
    Reg<uint64_t> tlb_out_vaddr{0};

    Reg<bool> prev_in_valid{false};
    Reg<ReqBundle> prev_in_req{};

    Reg<bool> s1_valid{false};
    Reg<ReqBundle> s1_in_req{};
    Reg<uint16_t> s1_invalid_oh{0};
    Reg<uint16_t> s1_pf_fire_oh{0};
    Reg<uint16_t> s1_tlb_fire_oh{0};
    Reg<uint16_t> s2_tlb_fire_oh{0};
    Reg<uint16_t> s3_tlb_fire_oh{0};

    Reg<bool> s3_tlb_resp_valid{false};
    Reg<uint64_t> s3_tlb_resp_paddr{0};
    Reg<uint8_t> s3_tlb_resp_pbmt{0};
    Reg<bool> s3_tlb_resp_miss{false};
    Reg<bool> s3_tlb_resp_gpf{false};
    Reg<bool> s3_tlb_resp_pf{false};
    Reg<bool> s3_tlb_resp_af{false};

public:
    void reset() {
        for (auto& v : valids) v.reset();
        for (auto& e : entries) e.reset();
        tlb_req_arb.reset();
        pf_req_arb.reset();
        tlb_out_valid.reset();
        tlb_out_vaddr.reset();
        prev_in_valid.reset();
        prev_in_req.reset();
        s1_valid.reset();
        s1_in_req.reset();
        s1_invalid_oh.reset();
        s1_pf_fire_oh.reset();
        s1_tlb_fire_oh.reset();
        s2_tlb_fire_oh.reset();
        s3_tlb_fire_oh.reset();
        s3_tlb_resp_valid.reset();
        s3_tlb_resp_paddr.reset();
        s3_tlb_resp_pbmt.reset();
        s3_tlb_resp_miss.reset();
        s3_tlb_resp_gpf.reset();
        s3_tlb_resp_pf.reset();
        s3_tlb_resp_af.reset();
    }

    void evalComb(bool in_valid, uint64_t in_full_vaddr, bool in_needT, uint8_t in_source,
                  const L2TlbReqPortBundle& tlb_in,
                  bool out_req_ready,
                  bool& tlb_req_valid, uint64_t& tlb_req_vaddr,
                  bool& out_req_valid, L2PrefetchReq& out_req_bits) {
        tlb_req_valid = tlb_out_valid.q;
        tlb_req_vaddr = tlb_out_vaddr.q;

        std::array<bool, FilterSize> tlb_cand_v{};
        std::array<bool, FilterSize> pf_cand_v{};
        std::array<L2PrefetchReq, FilterSize> pf_cand_b{};

        for (size_t i = 0; i < FilterSize; ++i) {
            const auto& e = entries[i].q;
            bool in_pipe = (((s1_tlb_fire_oh.q >> i) & 1u) != 0u) ||
                           (((s2_tlb_fire_oh.q >> i) & 1u) != 0u) ||
                           (((s3_tlb_fire_oh.q >> i) & 1u) != 0u);
            tlb_cand_v[i] = valids[i].q && !e.paddrValid && !in_pipe && (e.replayCnt == 0u);
            pf_cand_v[i] = valids[i].q && e.paddrValid;

            uint64_t pf_paddr = (e.paddrNoOffset << 6) & 0xFFFFFFFFFFFFULL;
            parseFullAddr48(pf_paddr, pf_cand_b[i].tag, pf_cand_b[i].set);
            pf_cand_b[i].vaddr = e.vaddrNoOffset;
            pf_cand_b[i].needT = e.needT;
            pf_cand_b[i].source = e.source;
            pf_cand_b[i].pfSource = MemReqSrc::Prefetch2L2BOP;
            pf_cand_b[i].cdpPfDepth = 0;
        }

        bool tlb_arb_v = false;
        size_t tlb_arb_ch = 0;
        std::array<bool, FilterSize> tlb_arb_oh{};
        tlb_req_arb.evalComb(tlb_cand_v, /*out_ready=*/true, tlb_arb_v, tlb_arb_ch, tlb_arb_oh);

        bool pf_arb_v = false;
        size_t pf_arb_ch = 0;
        std::array<bool, FilterSize> pf_arb_oh{};
        pf_req_arb.evalComb(pf_cand_v, out_req_ready, pf_arb_v, pf_arb_ch, pf_arb_oh);

        out_req_valid = pf_arb_v;
        out_req_bits = pf_arb_v ? pf_cand_b[pf_arb_ch] : L2PrefetchReq{};
        out_req_bits.pfSource = MemReqSrc::Prefetch2L2BOP;

        tlb_out_valid.d = tlb_arb_v;
        tlb_out_vaddr.d = tlb_arb_v ? ((entries[tlb_arb_ch].q.vaddrNoOffset << 6) & 0x3FFFFFFFFFFFFULL) : tlb_out_vaddr.q;

        uint16_t s0_tlb_fire_mask = 0;
        uint16_t s0_pf_fire_mask = 0;
        for (size_t i = 0; i < FilterSize; ++i) {
            if (tlb_arb_v && tlb_arb_oh[i]) s0_tlb_fire_mask |= static_cast<uint16_t>(1u << i);
            if (pf_arb_v && out_req_ready && pf_arb_oh[i]) s0_pf_fire_mask |= static_cast<uint16_t>(1u << i);
        }

        uint16_t alloc_mask = s1_valid.q ? s1_invalid_oh.q : 0u;
        uint64_t s0_in_flag = (in_full_vaddr >> 6) & 0xFFFFFFFFFFFULL;
        uint64_t prev_flag = (prev_in_req.q.full_vaddr >> 6) & 0xFFFFFFFFFFFULL;
        bool s0_conflict_prev = prev_in_valid.q && (s0_in_flag == prev_flag);

        bool s0_match = false;
        uint16_t s0_invalid_oh = 0;
        for (size_t i = 0; i < FilterSize; ++i) {
            if (valids[i].q && entries[i].q.vaddrNoOffset == s0_in_flag &&
                entries[i].q.needT == in_needT && entries[i].q.source == in_source) {
                s0_match = true;
            }
            bool inv = !valids[i].q && (((alloc_mask >> i) & 1u) == 0u);
            if (inv && s0_invalid_oh == 0u) {
                s0_invalid_oh = static_cast<uint16_t>(1u << i);
            }
        }
        bool s0_req_valid = in_valid && !s0_conflict_prev && !s0_match && (s0_invalid_oh != 0u);

        prev_in_valid.d = in_valid;
        prev_in_req.d = ReqBundle{in_full_vaddr, in_needT, in_source};

        s1_valid.d = s0_req_valid;
        s1_in_req.d = ReqBundle{in_full_vaddr, in_needT, in_source};
        s1_invalid_oh.d = s0_invalid_oh;
        s1_pf_fire_oh.d = s0_pf_fire_mask;
        s1_tlb_fire_oh.d = s0_tlb_fire_mask;
        s2_tlb_fire_oh.d = s1_tlb_fire_oh.q;
        s3_tlb_fire_oh.d = s2_tlb_fire_oh.q;

        s3_tlb_resp_valid.d = tlb_in.resp_valid;
        s3_tlb_resp_paddr.d = tlb_in.resp_valid ? tlb_in.resp_paddr_0 : s3_tlb_resp_paddr.q;
        s3_tlb_resp_pbmt.d  = tlb_in.resp_valid ? tlb_in.resp_pbmt : s3_tlb_resp_pbmt.q;
        s3_tlb_resp_miss.d  = tlb_in.resp_valid ? tlb_in.resp_miss : s3_tlb_resp_miss.q;
        s3_tlb_resp_gpf.d   = tlb_in.resp_valid ? tlb_in.resp_excp_gpf_ld : s3_tlb_resp_gpf.q;
        s3_tlb_resp_pf.d    = tlb_in.resp_valid ? tlb_in.resp_excp_pf_ld : s3_tlb_resp_pf.q;
        s3_tlb_resp_af.d    = tlb_in.resp_valid ? tlb_in.resp_excp_af_ld : s3_tlb_resp_af.q;

        bool pbmt_uncache = (s3_tlb_resp_pbmt.q == 1u) || (s3_tlb_resp_pbmt.q == 2u);
        bool any_excp = s3_tlb_resp_pf.q || s3_tlb_resp_gpf.q || s3_tlb_resp_af.q ||
                        tlb_in.pmp_resp_ld || tlb_in.pmp_resp_mmio || pbmt_uncache;

        Entry alloc_e{};
        alloc_e.paddrValid = false;
        alloc_e.vaddrNoOffset = (s1_in_req.q.full_vaddr >> 6) & 0xFFFFFFFFFFFULL;
        alloc_e.paddrNoOffset = 0;
        alloc_e.replayEn = false;
        alloc_e.replayCnt = 0;
        alloc_e.needT = s1_in_req.q.needT;
        alloc_e.source = s1_in_req.q.source;

        for (size_t i = 0; i < FilterSize; ++i) {
            valids[i].d = valids[i].q;
            entries[i].d = entries[i].q;

            if (valids[i].q && entries[i].q.replayCnt != 0u) {
                entries[i].d.replayCnt = static_cast<uint8_t>(entries[i].q.replayCnt - 1u);
            }

            bool s3_sel = ((s3_tlb_fire_oh.q >> i) & 1u) != 0u;
            bool exp_drop = s3_sel && s3_tlb_resp_valid.q && !s3_tlb_resp_miss.q && any_excp;
            bool miss = s3_sel && s3_tlb_resp_valid.q && s3_tlb_resp_miss.q;
            bool tlb_fired = s3_sel && s3_tlb_resp_valid.q && !s3_tlb_resp_miss.q && !exp_drop;

            if (tlb_fired) {
                entries[i].d.paddrValid = true;
                entries[i].d.paddrNoOffset = (s3_tlb_resp_paddr.q >> 6) & 0x3FFFFFFFFFFULL;
                entries[i].d.replayEn = false;
                entries[i].d.replayCnt = 0;
            } else if (miss && entries[i].q.replayEn) {
                valids[i].d = false;
            } else if (miss && !entries[i].q.replayEn) {
                entries[i].d.replayCnt = 10u;
                entries[i].d.replayEn = true;
            } else if (exp_drop) {
                valids[i].d = false;
            }

            if (((s0_pf_fire_mask >> i) & 1u) != 0u) {
                valids[i].d = false;
            }
            if (((alloc_mask >> i) & 1u) != 0u) {
                valids[i].d = true;
                entries[i].d = alloc_e;
            }
        }
    }

    void posedge() {
        for (auto& v : valids) v.posedge();
        for (auto& e : entries) e.posedge();
        tlb_req_arb.posedge();
        pf_req_arb.posedge();
        tlb_out_valid.posedge();
        tlb_out_vaddr.posedge();
        prev_in_valid.posedge();
        prev_in_req.posedge();
        s1_valid.posedge();
        s1_in_req.posedge();
        s1_invalid_oh.posedge();
        s1_pf_fire_oh.posedge();
        s1_tlb_fire_oh.posedge();
        s2_tlb_fire_oh.posedge();
        s3_tlb_fire_oh.posedge();
        s3_tlb_resp_valid.posedge();
        s3_tlb_resp_paddr.posedge();
        s3_tlb_resp_pbmt.posedge();
        s3_tlb_resp_miss.posedge();
        s3_tlb_resp_gpf.posedge();
        s3_tlb_resp_pf.posedge();
        s3_tlb_resp_af.posedge();
    }
};

class VBestOffsetPrefetch {
    static constexpr size_t NumScores = 109;
    static constexpr std::array<int16_t, NumScores> kOffsets = {
        -117, -147,  -91,  117,  147,   91,
        -256, -250, -243, -240, -225, -216, -200,
        -192, -180, -162, -160, -150, -144, -135, -128,
        -125, -120, -108, -100,  -96,  -90,  -81,  -80,
         -75,  -72,  -64,  -60,  -54,  -50,  -48,  -45,
         -40,  -36,  -32,  -30,  -27,  -25,  -24,  -20,
         -18,  -16,  -15,  -12,  -10,   -9,   -8,   -6,
          -5,   -4,   -3,   -2,   -1,
           1,    2,    3,    4,    5,    6,    8,
           9,   10,   12,   15,   16,   18,   20,   24,
          25,   27,   30,   32,   36,   40,   45,   48,
          50,   54,   60,   64,   72,   75,   80,   81,
          90,   96,  100,  108,  120,  125,  128,  135,
         144,  150,  160,  162,  180,  192,  200,  216,
         225,  240,  243,  250
    };

    BopDelayQueue<50> delayQueue{};
    BopRecentRequestTable<50> rrTable{};
    BopOffsetScoreTable<NumScores, 2> scoreTable{};
    VbopReqBuffer reqFilter{};

    Reg<bool> s1_req_valid{false};
    Reg<bool> s1_needT{false};
    Reg<uint8_t> s1_source{0};
    Reg<uint64_t> s1_newFullAddr{0};

public:
    void reset() {
        delayQueue.reset();
        rrTable.reset();
        scoreTable.reset();
        reqFilter.reset();
        s1_req_valid.reset();
        s1_needT.reset();
        s1_source.reset();
        s1_newFullAddr.reset();
    }

    void evalComb(bool enable, uint16_t delayLatency,
                  bool train_valid, const L2PrefetchTrain& train_bits,
                  const L2TlbReqPortBundle& tlb_in,
                  bool req_ready,
                  bool& train_ready,
                  bool& tlb_req_valid, uint64_t& tlb_req_vaddr,
                  bool& out_req_valid, L2PrefetchReq& out_req_bits,
                  bool& resp_ready) {
        int16_t pfOff = scoreTable.getPrefetchOffset();
        bool pfDisable = scoreTable.getPrefetchDisable();
        uint64_t s0_oldFullAddr = (train_bits.vaddr << 6) & 0x3FFFFFFFFFFFFULL;
        uint64_t s0_oldFullAddrNoOff = train_bits.vaddr & 0xFFFFFFFFFFFULL;
        uint64_t s0_newFullAddr = (s0_oldFullAddr + static_cast<uint64_t>(static_cast<int64_t>(pfOff) * 64)) & 0x3FFFFFFFFFFFFULL;

        bool test_req_v = false;
        uint64_t test_req_addr = 0;
        int64_t test_req_off = 0;
        uint8_t test_req_ptr = 0;
        scoreTable.evalComb(kOffsets, train_valid, s0_oldFullAddr,
                            rrTable.respValid(), rrTable.respPtr(), rrTable.respHit(),
                            test_req_v, test_req_addr, test_req_off, test_req_ptr);

        bool rr_w_ready_peek = rrTable.wReady(test_req_v);
        bool dq_in_rdy = false, dq_out_v = false;
        uint64_t dq_out_addr = 0;
        delayQueue.evalComb(delayLatency, train_valid, s0_oldFullAddrNoOff, rr_w_ready_peek,
                            dq_in_rdy, dq_out_v, dq_out_addr);

        bool rr_w_ready = false;
        rrTable.evalComb(dq_out_v, dq_out_addr,
                         test_req_v, test_req_addr, test_req_off, test_req_ptr,
                         rr_w_ready);

        reqFilter.evalComb(s1_req_valid.q, s1_newFullAddr.q, s1_needT.q, s1_source.q,
                           tlb_in, req_ready,
                           tlb_req_valid, tlb_req_vaddr,
                           out_req_valid, out_req_bits);

        bool s1_ready = true;
        bool s0_ready = dq_in_rdy && scoreTable.reqReady() && s1_ready;
        bool s0_fire = s0_ready && train_valid;
        bool s1_fire = s1_ready && s1_req_valid.q;

        s1_needT.d = s0_fire ? train_bits.needT : s1_needT.q;
        s1_source.d = s0_fire ? train_bits.source : s1_source.q;
        s1_newFullAddr.d = s0_fire ? s0_newFullAddr : s1_newFullAddr.q;
        if (s0_fire) {
            s1_req_valid.d = enable && !pfDisable;
        } else if (s1_fire) {
            s1_req_valid.d = false;
        } else {
            s1_req_valid.d = s1_req_valid.q;
        }

        train_ready = s0_ready;
        resp_ready = rr_w_ready;
    }

    void posedge() {
        delayQueue.posedge();
        rrTable.posedge();
        scoreTable.posedge();
        reqFilter.posedge();
        s1_req_valid.posedge();
        s1_needT.posedge();
        s1_source.posedge();
        s1_newFullAddr.posedge();
    }
};

// =============================================================================
// 1:1 Content-Directed Prefetcher: CDPPrefetcher (CDP.scala)
// =============================================================================
namespace cdp_detail {

inline constexpr uint64_t foldedHash(uint64_t val, size_t totalBits, size_t resWidth) noexcept {
    if (totalBits == 0) return 0;
    uint64_t mask = (1ULL << resWidth) - 1ULL;
    size_t groups = (totalBits + resWidth - 1) / resWidth;
    uint64_t acc = 0;
    for (size_t i = 0; i < groups; ++i) {
        acc ^= (val >> (i * resWidth)) & mask;
    }
    return acc & mask;
}

inline constexpr uint8_t getMainIdx(uint64_t vaddr50) noexcept {
    uint64_t vpnAddr = (vaddr50 >> 21) & ((1ULL << 29) - 1ULL);
    uint64_t originTag = vpnAddr >> 4;
    uint64_t originMain = (vpnAddr >> 2) & 0x3ULL;
    return static_cast<uint8_t>((originMain ^ foldedHash(originTag, 25, 2)) & 0x3ULL);
}

inline constexpr uint8_t getSubIdx(uint64_t vaddr50) noexcept {
    uint64_t vpnAddr = (vaddr50 >> 21) & ((1ULL << 29) - 1ULL);
    uint64_t originTagAndMain = vpnAddr >> 2;
    uint64_t originSub = vpnAddr & 0x3ULL;
    return static_cast<uint8_t>((originSub ^ foldedHash(originTagAndMain, 27, 2)) & 0x3ULL);
}

inline constexpr uint16_t getVpnTableTag(uint64_t vaddr50) noexcept {
    uint64_t vpnAddr = (vaddr50 >> 21) & ((1ULL << 29) - 1ULL);
    uint64_t originTag = vpnAddr >> 4;
    return static_cast<uint16_t>(foldedHash(originTag, 25, 10) & 0x3FFULL);
}

inline constexpr uint8_t getFilterOffset(uint64_t paddr48) noexcept {
    return static_cast<uint8_t>((paddr48 >> 12) & 0x3FULL);
}
inline constexpr uint8_t getFilterSet(uint64_t paddr48) noexcept {
    return static_cast<uint8_t>((paddr48 >> 18) & 0x3FULL);
}
inline constexpr uint32_t getFilterTag(uint64_t paddr48) noexcept {
    return static_cast<uint32_t>((paddr48 >> 24) & 0xFFFFFFULL);
}

struct VpnMeta {
    bool hot = false;
    uint16_t prevRefCnt = 0;
    uint16_t refCnt = 0;
};

struct VtQueryRsp {
    std::array<uint16_t, 4> tagVec{};
    std::array<VpnMeta, 4> metaVec{};
    std::array<bool, 4> subValidVec{};
    std::array<bool, 4> mainValidVec{};
};

struct VtTrainReq {
    bool allocMain = false;
    bool allocSub = false;
    uint8_t targetWay = 0;
    uint8_t mainIdx = 0;
    uint8_t subIdx = 0;
    uint16_t tag = 0;
    bool isHitCdp = false;
};

class CDPVpnTable {
    Reg<uint32_t> refreshCnt{0};
    std::array<std::array<std::array<Reg<bool>, 4>, 4>, 4> validArray{};
    std::array<std::array<Reg<uint16_t>, 4>, 4> tagArray{};
    std::array<std::array<std::array<Reg<VpnMeta>, 4>, 4>, 4> metaArray{};

public:
    void reset() {
        refreshCnt.reset();
        for (auto& s : validArray) for (auto& w : s) for (auto& e : w) e.reset();
        for (auto& s : tagArray) for (auto& w : s) w.reset();
        for (auto& s : metaArray) for (auto& w : s) for (auto& e : w) e.reset();
    }

    [[nodiscard]] VtQueryRsp query(uint8_t mainIdx, uint8_t subIdx) const noexcept {
        VtQueryRsp r{};
        uint8_t m = mainIdx & 3u;
        uint8_t s = subIdx & 3u;
        for (size_t j = 0; j < 4; ++j) {
            r.tagVec[j] = tagArray[m][j].q;
            r.metaVec[j] = metaArray[m][j][s].q;
            r.subValidVec[j] = validArray[m][j][s].q;
            r.mainValidVec[j] = validArray[m][j][0].q || validArray[m][j][1].q ||
                                validArray[m][j][2].q || validArray[m][j][3].q;
        }
        return r;
    }

    void evalComb(bool train_valid, const VtTrainReq& tr) {
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 4; ++j) {
                tagArray[i][j].d = tagArray[i][j].q;
                for (size_t k = 0; k < 4; ++k) {
                    validArray[i][j][k].d = validArray[i][j][k].q;
                    metaArray[i][j][k].d = metaArray[i][j][k].q;
                }
            }
        }
        refreshCnt.d = refreshCnt.q;

        bool isRefresh = (refreshCnt.q >= 128u);
        if (train_valid && !isRefresh) {
            uint8_t m = tr.mainIdx & 3u;
            uint8_t s = tr.subIdx & 3u;
            uint8_t w = tr.targetWay & 3u;
            uint16_t incr = tr.isHitCdp ? 4u : 1u;
            if (tr.allocMain) {
                tagArray[m][w].d = tr.tag & 0x3FFu;
                for (size_t k = 0; k < 4; ++k) {
                    if (k == s) {
                        validArray[m][w][k].d = true;
                        metaArray[m][w][k].d = VpnMeta{false, 0, incr};
                    } else {
                        validArray[m][w][k].d = false;
                    }
                }
            } else if (tr.allocSub) {
                validArray[m][w][s].d = true;
                metaArray[m][w][s].d = VpnMeta{false, 0, incr};
            } else {
                metaArray[m][w][s].d.refCnt = static_cast<uint16_t>((metaArray[m][w][s].q.refCnt + incr) & 0x3FFu);
            }
        }

        if (refreshCnt.q < 128u && train_valid) {
            refreshCnt.d = refreshCnt.q + 1u;
        }
        if (isRefresh) {
            refreshCnt.d = 0;
            for (size_t i = 0; i < 4; ++i) {
                for (size_t j = 0; j < 4; ++j) {
                    for (size_t k = 0; k < 4; ++k) {
                        const auto& cur = metaArray[i][j][k].q;
                        uint32_t nextPrev = ((static_cast<uint32_t>(cur.refCnt) * 13u) +
                                             (static_cast<uint32_t>(cur.prevRefCnt) * 3u)) >> 4;
                        metaArray[i][j][k].d.refCnt = 0;
                        metaArray[i][j][k].d.prevRefCnt = static_cast<uint16_t>(nextPrev & 0x3FFu);
                        metaArray[i][j][k].d.hot = ((nextPrev & 0x3FFu) > 2u);
                    }
                }
            }
        }
    }

    void posedge() {
        refreshCnt.posedge();
        for (auto& s : validArray) for (auto& w : s) for (auto& e : w) e.posedge();
        for (auto& s : tagArray) for (auto& w : s) w.posedge();
        for (auto& s : metaArray) for (auto& w : s) for (auto& e : w) e.posedge();
    }
};

struct FtQueryRsp {
    std::array<bool, 4> validVec{};
    std::array<uint32_t, 4> tagVec{};
    std::array<std::array<uint8_t, 64>, 4> satVec{};
};

struct FtTrainReq {
    uint8_t set = 0;
    uint8_t way = 0;
    uint32_t tag = 0;
    std::array<uint8_t, 64> sat{};
};

class CDPFilterTable {
    struct Entry {
        bool valid = false;
        uint32_t tag = 0;
        std::array<uint8_t, 64> sat{};
    };
    std::array<std::array<Entry, 4>, 64> sram{};
    Reg<bool> resetState{true};
    Reg<uint8_t> resetSet{0};
    Reg<bool> queryRspValid{false};
    Reg<FtQueryRsp> queryRspBits{};

    bool pending_reset_wen = false;
    uint8_t pending_reset_set = 0;
    bool pending_train_wen = false;
    FtTrainReq pending_train{};

public:
    void reset() {
        resetState.reset();
        resetSet.reset();
        queryRspValid.reset();
        queryRspBits.reset();
        pending_reset_wen = false;
        pending_train_wen = false;
    }

    [[nodiscard]] bool trainReady() const noexcept { return !resetState.q; }
    [[nodiscard]] bool queryReady(bool train_valid) const noexcept { return !resetState.q && !train_valid; }
    [[nodiscard]] bool respValid() const noexcept { return queryRspValid.q; }
    [[nodiscard]] const FtQueryRsp& respBits() const noexcept { return queryRspBits.q; }

    void evalComb(bool query_valid, uint8_t query_set,
                  bool train_valid, const FtTrainReq& train_bits,
                  bool& query_ready_out, bool& train_ready_out) {
        train_ready_out = !resetState.q;
        query_ready_out = !resetState.q && !train_valid;

        bool query_fire = query_valid && query_ready_out;
        bool train_fire = train_valid && train_ready_out;

        queryRspValid.d = query_fire;
        queryRspBits.d = queryRspBits.q;
        if (query_fire) {
            uint8_t s = query_set & 0x3Fu;
            for (size_t w = 0; w < 4; ++w) {
                queryRspBits.d.validVec[w] = sram[s][w].valid;
                queryRspBits.d.tagVec[w] = sram[s][w].tag;
                queryRspBits.d.satVec[w] = sram[s][w].sat;
            }
        }

        pending_reset_wen = false;
        pending_train_wen = false;
        if (resetState.q) {
            pending_reset_wen = true;
            pending_reset_set = resetSet.q;
            resetSet.d = static_cast<uint8_t>((resetSet.q + 1u) & 0x3Fu);
            resetState.d = (resetSet.q == 63u) ? false : true;
        } else {
            resetSet.d = resetSet.q;
            resetState.d = false;
            if (train_fire) {
                pending_train_wen = true;
                pending_train = train_bits;
            }
        }
    }

    void posedge() {
        if (pending_reset_wen) {
            for (size_t w = 0; w < 4; ++w) {
                sram[pending_reset_set & 0x3Fu][w].valid = false;
                sram[pending_reset_set & 0x3Fu][w].tag = 0;
            }
        } else if (pending_train_wen) {
            uint8_t s = pending_train.set & 0x3Fu;
            uint8_t w = pending_train.way & 0x3u;
            sram[s][w].valid = true;
            sram[s][w].tag = pending_train.tag & 0xFFFFFFu;
            sram[s][w].sat = pending_train.sat;
        }
        resetState.posedge();
        resetSet.posedge();
        queryRspValid.posedge();
        queryRspBits.posedge();
    }
};

class CDPVtTrainPipeline {
    SetAssocPLRU4<4> replacer{};
    Reg<uint8_t> addrState{0}; // 0=sv39, 1=sv48, 2=sv57

    Reg<bool> s1_valid{false}, s2_valid{false}, s3_valid{false}, s4_valid{false};
    Reg<uint8_t> s1_main{0}, s2_main{0}, s3_main{0};
    Reg<uint8_t> s1_sub{0}, s2_sub{0}, s3_sub{0};
    Reg<uint16_t> s1_tag{0}, s2_tag{0}, s3_tag{0};
    Reg<bool> s1_hit_cdp{false}, s2_hit_cdp{false}, s3_hit_cdp{false};
    Reg<VtQueryRsp> s2_tab_rsp{};
    Reg<bool> s3_hit_main{false}, s3_hit_sub{false};
    Reg<uint8_t> s3_hit_main_idx{0};
    Reg<VtTrainReq> s4_update{};

public:
    void reset() {
        replacer.reset();
        addrState.reset();
        s1_valid.reset(); s2_valid.reset(); s3_valid.reset(); s4_valid.reset();
        s1_main.reset(); s2_main.reset(); s3_main.reset();
        s1_sub.reset(); s2_sub.reset(); s3_sub.reset();
        s1_tag.reset(); s2_tag.reset(); s3_tag.reset();
        s1_hit_cdp.reset(); s2_hit_cdp.reset(); s3_hit_cdp.reset();
        s2_tab_rsp.reset();
        s3_hit_main.reset(); s3_hit_sub.reset(); s3_hit_main_idx.reset();
        s4_update.reset();
    }

    [[nodiscard]] bool isSv39() const noexcept { return addrState.q == 0u; }
    [[nodiscard]] bool isSv48() const noexcept { return addrState.q == 1u; }
    [[nodiscard]] bool isSv57() const noexcept { return addrState.q == 2u; }
    [[nodiscard]] bool queryValid() const noexcept { return s1_valid.q; }
    [[nodiscard]] uint8_t queryMain() const noexcept { return s1_main.q; }
    [[nodiscard]] uint8_t querySub() const noexcept { return s1_sub.q; }
    [[nodiscard]] bool trainValid() const noexcept { return s4_valid.q; }
    [[nodiscard]] const VtTrainReq& trainBits() const noexcept { return s4_update.q; }

    void evalComb(bool trig_valid, const L2PrefetchTrain& trig_bits,
                  const VtQueryRsp& query_rsp,
                  bool& trig_ready) {
        uint64_t trainVaddr = (trig_bits.vaddr << 6) & 0x3FFFFFFFFFFFFULL;
        uint8_t s0_main = getMainIdx(trainVaddr);
        uint8_t s0_sub  = getSubIdx(trainVaddr);
        uint16_t s0_tag = getVpnTableTag(trainVaddr);
        bool s0_hit_cdp = trig_bits.hit && (trig_bits.pfsource == PfSrc::CDP);

        bool sameAddr = (s1_valid.q && s1_main.q == s0_main && s1_tag.q == s0_tag) ||
                        (s2_valid.q && s2_main.q == s0_main && s2_tag.q == s0_tag) ||
                        (s3_valid.q && s3_main.q == s0_main && s3_tag.q == s0_tag) ||
                        (s4_valid.q && s4_update.q.mainIdx == s0_main && s4_update.q.tag == s0_tag);

        trig_ready = !sameAddr;
        bool s0_valid = trig_valid && !sameAddr;
        bool trig_fire = trig_valid && trig_ready;

        addrState.d = addrState.q;
        if (trig_fire) {
            if (addrState.q == 0u) {
                if ((trainVaddr >> 48) != 0ULL) addrState.d = 2u;
                else if ((trainVaddr >> 39) != 0ULL) addrState.d = 1u;
            } else if (addrState.q == 1u) {
                if ((trainVaddr >> 48) != 0ULL) addrState.d = 2u;
            }
        }

        bool hit_main = false, hit_sub = false;
        uint8_t hit_main_idx = 3u;
        for (int w = 3; w >= 0; --w) {
            if (s2_tab_rsp.q.tagVec[w] == s2_tag.q && s2_tab_rsp.q.mainValidVec[w]) {
                hit_main = true;
                hit_main_idx = static_cast<uint8_t>(w);
            }
            if (s2_tab_rsp.q.tagVec[w] == s2_tag.q && s2_tab_rsp.q.subValidVec[w]) {
                hit_sub = true;
            }
        }

        uint8_t plruWay = replacer.way(s3_main.q);
        VtTrainReq s3_upd{};
        s3_upd.tag = s3_tag.q;
        s3_upd.mainIdx = s3_main.q;
        s3_upd.subIdx = s3_sub.q;
        s3_upd.allocMain = !s3_hit_main.q;
        s3_upd.allocSub = s3_hit_main.q && !s3_hit_sub.q;
        s3_upd.targetWay = s3_hit_main.q ? s3_hit_main_idx.q : plruWay;
        s3_upd.isHitCdp = s3_hit_cdp.q;

        replacer.prepareIdle();
        if (s4_valid.q) {
            replacer.access(s4_update.q.mainIdx, s4_update.q.targetWay);
        }

        s1_valid.d = s0_valid;
        s1_main.d = s0_main;
        s1_sub.d = s0_sub;
        s1_tag.d = s0_tag;
        s1_hit_cdp.d = s0_hit_cdp;

        s2_valid.d = s1_valid.q;
        s2_main.d = s1_main.q;
        s2_sub.d = s1_sub.q;
        s2_tag.d = s1_tag.q;
        s2_hit_cdp.d = s1_hit_cdp.q;
        s2_tab_rsp.d = query_rsp;

        s3_valid.d = s2_valid.q;
        s3_main.d = s2_main.q;
        s3_sub.d = s2_sub.q;
        s3_tag.d = s2_tag.q;
        s3_hit_cdp.d = s2_hit_cdp.q;
        s3_hit_main.d = hit_main;
        s3_hit_sub.d = hit_sub;
        s3_hit_main_idx.d = hit_main_idx;

        s4_valid.d = s3_valid.q;
        s4_update.d = s3_upd;
    }

    void posedge() {
        replacer.posedge();
        addrState.posedge();
        s1_valid.posedge(); s2_valid.posedge(); s3_valid.posedge(); s4_valid.posedge();
        s1_main.posedge(); s2_main.posedge(); s3_main.posedge();
        s1_sub.posedge(); s2_sub.posedge(); s3_sub.posedge();
        s1_tag.posedge(); s2_tag.posedge(); s3_tag.posedge();
        s1_hit_cdp.posedge(); s2_hit_cdp.posedge(); s3_hit_cdp.posedge();
        s2_tab_rsp.posedge();
        s3_hit_main.posedge(); s3_hit_sub.posedge(); s3_hit_main_idx.posedge();
        s4_update.posedge();
    }
};

class CDPFtTrainPipeline {
    struct Task {
        uint8_t setIdx = 0;
        uint8_t offset = 0;
        uint32_t tag = 0;
        bool isUsed = false;
        bool isEvict = false;
    };

    SetAssocPLRU4<64> replacer{};
    Reg<bool> s1_valid{false};
    Reg<Task> s1_task{};
    Reg<bool> s2_valid{false};
    Reg<Task> s2_task{};
    Reg<bool> s3_valid{false};
    Reg<Task> s3_task{};
    Reg<FtQueryRsp> ft_s3_rsp{};

public:
    void reset() {
        replacer.reset();
        s1_valid.reset(); s1_task.reset();
        s2_valid.reset(); s2_task.reset();
        s3_valid.reset(); s3_task.reset();
        ft_s3_rsp.reset();
    }

    [[nodiscard]] bool queryValid() const noexcept { return s1_valid.q; }
    [[nodiscard]] uint8_t querySet() const noexcept { return s1_task.q.setIdx; }

    void computeTrainReq(bool& out_train_valid, FtTrainReq& out_train_bits) const noexcept {
        bool s3_hit = false;
        uint8_t s3_hit_way = 3u;
        for (int w = 3; w >= 0; --w) {
            if (ft_s3_rsp.q.validVec[w] && ft_s3_rsp.q.tagVec[w] == s3_task.q.tag) {
                s3_hit = true;
                s3_hit_way = static_cast<uint8_t>(w);
            }
        }
        uint8_t repl_way = replacer.way(s3_task.q.setIdx);
        uint8_t target_way = s3_hit ? s3_hit_way : repl_way;
        bool need_update = s3_hit || s3_task.q.isEvict;

        out_train_valid = s3_valid.q && need_update;
        out_train_bits.set = s3_task.q.setIdx;
        out_train_bits.way = target_way;
        out_train_bits.tag = s3_task.q.tag;
        for (size_t i = 0; i < 64; ++i) {
            uint8_t oldSat = ft_s3_rsp.q.satVec[target_way][i] & 0x3u;
            if (!s3_hit) {
                out_train_bits.sat[i] = (i == s3_task.q.offset) ? (s3_task.q.isUsed ? 1u : 3u) : 2u;
            } else if (i == s3_task.q.offset) {
                out_train_bits.sat[i] = s3_task.q.isUsed
                                            ? ((oldSat == 0u) ? 0u : static_cast<uint8_t>(oldSat - 1u))
                                            : ((oldSat == 3u) ? 3u : static_cast<uint8_t>(oldSat + 1u));
            } else {
                out_train_bits.sat[i] = oldSat;
            }
        }
    }

    void evalComb(bool trig_valid, const L2PrefetchTrain& trig_bits,
                  bool query_ready, const FtQueryRsp& query_rsp,
                  bool train_ready, const FtTrainReq& s3_upd, bool s3_train_valid,
                  bool& trig_ready) {
        uint64_t paddr = trig_bits.cdp_filter_train_evict ? trig_bits.evict_addr() : trig_bits.addr();
        Task s0{};
        s0.setIdx = getFilterSet(paddr);
        s0.offset = getFilterOffset(paddr);
        s0.tag    = getFilterTag(paddr);
        s0.isUsed = trig_bits.cdp_filter_train_hit;
        s0.isEvict = trig_bits.cdp_filter_train_evict;

        bool sameAddr = (s1_valid.q && s1_task.q.setIdx == s0.setIdx && s1_task.q.tag == s0.tag) ||
                        (s2_valid.q && s2_task.q.setIdx == s0.setIdx && s2_task.q.tag == s0.tag) ||
                        (s3_valid.q && s3_task.q.setIdx == s0.setIdx && s3_task.q.tag == s0.tag);
        bool s1_ready = !s1_valid.q || (query_ready && train_ready);
        trig_ready = s1_ready && !sameAddr;
        bool s0_valid = trig_valid && !sameAddr;

        s1_valid.d = s1_ready ? s0_valid : s1_valid.q;
        s1_task.d  = s1_ready ? s0 : s1_task.q;

        bool query_fire = s1_valid.q && query_ready;
        s2_valid.d = query_fire ? s1_valid.q : false;
        s2_task.d  = query_fire ? s1_task.q : s2_task.q;

        s3_valid.d = s2_valid.q;
        s3_task.d  = s2_valid.q ? s2_task.q : s3_task.q;
        ft_s3_rsp.d = query_rsp;

        replacer.prepareIdle();
        if (s3_train_valid && train_ready) {
            replacer.access(s3_upd.set, s3_upd.way);
        }
    }

    void posedge() {
        replacer.posedge();
        s1_valid.posedge(); s1_task.posedge();
        s2_valid.posedge(); s2_task.posedge();
        s3_valid.posedge(); s3_task.posedge();
        ft_s3_rsp.posedge();
    }
};

struct CDPInternalReq {
    uint64_t pfVAddr = 0; // [49:0]
    uint8_t pfDepth = 0;
    uint8_t pfSource = 0;
    bool isHit = false;
};

class CDPDetectPipeline {
    Reg<bool> s1_valid{false}, s2_valid{false}, s3_valid{false};
    Reg<L2CDPDetectTask64> s1_req{}, s2_req{}, s3_req{};
    Reg<VtQueryRsp> s2_vt_rsp{};
    Reg<uint8_t> s3_depth{0};

public:
    void reset() {
        s1_valid.reset(); s2_valid.reset(); s3_valid.reset();
        s1_req.reset(); s2_req.reset(); s3_req.reset();
        s2_vt_rsp.reset();
        s3_depth.reset();
    }

    [[nodiscard]] bool vtQueryValid() const noexcept { return s1_valid.q; }
    [[nodiscard]] uint8_t vtQueryMain() const noexcept { return getMainIdx(s1_req.q.data & 0x3FFFFFFFFFFFFULL); }
    [[nodiscard]] uint8_t vtQuerySub() const noexcept { return getSubIdx(s1_req.q.data & 0x3FFFFFFFFFFFFULL); }

    [[nodiscard]] bool pftValid() const noexcept { return s3_valid.q; }
    [[nodiscard]] CDPInternalReq pftBits() const noexcept {
        CDPInternalReq r{};
        r.pfVAddr = s3_req.q.data & 0x3FFFFFFFFFFFFULL;
        r.pfDepth = s3_depth.q;
        r.pfSource = s3_req.q.pfSource;
        r.isHit = s3_req.q.isHit;
        return r;
    }

    void evalComb(bool det_valid, const L2CDPDetectTask64& det_bits,
                  const VtQueryRsp& vt_rsp,
                  bool isSv39, bool isSv48, bool isSv57) {
        s1_valid.d = det_valid;
        s1_req.d = det_valid ? det_bits : s1_req.q;

        s2_valid.d = s1_valid.q;
        s2_req.d = s1_valid.q ? s1_req.q : s2_req.q;
        s2_vt_rsp.d = vt_rsp;

        uint64_t s2_data = s2_req.q.data;
        uint64_t s2_addr = s2_data & 0x3FFFFFFFFFFFFULL;
        uint16_t s2_tag = getVpnTableTag(s2_addr);

        bool vt_hit = false;
        uint8_t vt_hit_idx = 3u;
        for (int w = 3; w >= 0; --w) {
            if (s2_vt_rsp.q.tagVec[w] == s2_tag && s2_vt_rsp.q.subValidVec[w]) {
                vt_hit = true;
                vt_hit_idx = static_cast<uint8_t>(w);
            }
        }
        bool vt_hot = s2_vt_rsp.q.metaVec[vt_hit_idx].hot;
        bool vpn0_nz = ((s2_addr >> 12) & 0x1FFULL) != 0ULL;
        bool low_zero = (s2_data & 0x3ULL) == 0ULL;
        uint64_t high_bits = isSv39 ? (s2_data >> 39)
                           : (isSv48 ? (s2_data >> 48)
                                     : (isSv57 ? (s2_data >> 57) : 0ULL));
        bool high_zero = (high_bits == 0ULL);
        bool can_pft = high_zero && low_zero && vpn0_nz && vt_hit && vt_hot;

        bool s3_en = s2_valid.q && can_pft;
        s3_valid.d = s3_en;
        s3_req.d = s3_en ? s2_req.q : s3_req.q;
        s3_depth.d = s2_req.q.isHit
                         ? 1u
                         : ((s2_req.q.pfDepth == 0u) ? 3u : static_cast<uint8_t>((s2_req.q.pfDepth + 1u) & 0x3u));
    }

    void posedge() {
        s1_valid.posedge(); s2_valid.posedge(); s3_valid.posedge();
        s1_req.posedge(); s2_req.posedge(); s3_req.posedge();
        s2_vt_rsp.posedge();
        s3_depth.posedge();
    }
};

class CDPSentUnit {
    static constexpr size_t FilterNum = 16;

    struct Entry {
        bool paddrValid = false;
        uint64_t pTag = 0; // [41:0]
        uint64_t vTag = 0; // [43:0]
        uint8_t pfDepth = 0;
        bool retryEn = false;
        uint8_t retryTimer = 0;
        uint8_t pfSource = 0;
        bool isHit = false;
    };

    std::array<Reg<bool>, FilterNum> valids{};
    std::array<Reg<Entry>, FilterNum> entries{};
    std::array<Reg<bool>, FilterNum> reqInflight{};

    TwoLevelRRArbiterN<FilterNum> tlbArb{};
    TwoLevelRRArbiterN<FilterNum> pftArb{};

    Reg<bool> tlb_s1_valid{false};
    Reg<uint64_t> tlb_s1_vaddr{0};
    Reg<bool> tlb_s2_valid{false};
    Reg<uint64_t> tlb_s2_addr{0};
    Reg<bool> tlb_s3_valid{false};
    Reg<uint64_t> tlb_s3_addr{0};

    Reg<bool> tlb_s3_rsp_valid{false};
    Reg<uint64_t> tlb_s3_rsp_paddr{0};
    Reg<uint8_t> tlb_s3_rsp_pbmt{0};
    Reg<bool> tlb_s3_rsp_miss{false};
    Reg<bool> tlb_s3_rsp_gpf{false};
    Reg<bool> tlb_s3_rsp_pf{false};
    Reg<bool> tlb_s3_rsp_af{false};

    Reg<bool> pft_s1_valid{false};
    Reg<bool> pft_s2_valid{false};
    Reg<uint8_t> pft_s1_chosen{0};
    Reg<uint8_t> pft_s2_chosen{0};
    Reg<L2PrefetchReq> pft_s1_req{};
    Reg<L2PrefetchReq> pft_s2_req{};
    Reg<FtQueryRsp> ft_s2_rsp{};

    static constexpr bool samePage(uint64_t a, uint64_t b) noexcept {
        return ((a >> 12) & 0x3FFFFFFFFFULL) == ((b >> 12) & 0x3FFFFFFFFFULL);
    }

public:
    void reset() {
        for (auto& v : valids) v.reset();
        for (auto& e : entries) e.reset();
        for (auto& r : reqInflight) r.reset();
        tlbArb.reset();
        pftArb.reset();
        tlb_s1_valid.reset(); tlb_s1_vaddr.reset();
        tlb_s2_valid.reset(); tlb_s2_addr.reset();
        tlb_s3_valid.reset(); tlb_s3_addr.reset();
        tlb_s3_rsp_valid.reset();
        tlb_s3_rsp_paddr.reset(); tlb_s3_rsp_pbmt.reset(); tlb_s3_rsp_miss.reset();
        tlb_s3_rsp_gpf.reset(); tlb_s3_rsp_pf.reset(); tlb_s3_rsp_af.reset();
        pft_s1_valid.reset(); pft_s2_valid.reset();
        pft_s1_chosen.reset(); pft_s2_chosen.reset();
        pft_s1_req.reset(); pft_s2_req.reset();
        ft_s2_rsp.reset();
    }

    [[nodiscard]] bool tlbReqValid() const noexcept { return tlb_s1_valid.q; }
    [[nodiscard]] uint64_t tlbReqVaddr() const noexcept { return tlb_s1_vaddr.q; }

    void peekFtQuery(bool& ft_q_valid, uint8_t& ft_q_set) {
        std::array<bool, FilterNum> pft_cand_v{};
        std::array<L2PrefetchReq, FilterNum> pft_cand_b{};
        for (size_t i = 0; i < FilterNum; ++i) {
            pft_cand_v[i] = valids[i].q && entries[i].q.paddrValid && !reqInflight[i].q;
            uint64_t pa = (entries[i].q.pTag << 6) & 0xFFFFFFFFFFFFULL;
            parseFullAddr48(pa, pft_cand_b[i].tag, pft_cand_b[i].set);
            pft_cand_b[i].pfSource = MemReqSrc::Prefetch2L2CDP;
            pft_cand_b[i].cdpPfDepth = entries[i].q.pfDepth;
        }
        size_t ch = 0;
        std::array<bool, FilterNum> oh{};
        pftArb.evalComb(pft_cand_v, /*out_ready=*/false, ft_q_valid, ch, oh);
        ft_q_set = ft_q_valid ? getFilterSet(pft_cand_b[ch].addr()) : 0u;
    }

    void evalComb(bool in_valid, const CDPInternalReq& in_bits,
                  bool tlb_req_ready, const L2TlbReqPortBundle& tlb_in,
                  bool ft_query_ready, const FtQueryRsp& ft_rsp_in,
                  bool out_ready,
                  bool& out_valid, L2PrefetchReq& out_bits) {
        for (size_t i = 0; i < FilterNum; ++i) {
            valids[i].d = valids[i].q;
            entries[i].d = entries[i].q;
            reqInflight[i].d = reqInflight[i].q;
            if (entries[i].q.retryEn && entries[i].q.retryTimer < 10u) {
                entries[i].d.retryTimer = static_cast<uint8_t>(entries[i].q.retryTimer + 1u);
            }
        }

        uint64_t in_vtag = (in_bits.pfVAddr >> 6) & 0xFFFFFFFFFFFULL;
        bool entryHit = false;
        bool hasFree = false;
        size_t freeIdx = 0;
        for (size_t i = 0; i < FilterNum; ++i) {
            if (valids[i].q && entries[i].q.vTag == in_vtag) entryHit = true;
            if (!valids[i].q && !hasFree) { hasFree = true; freeIdx = i; }
        }
        if (in_valid && !entryHit && hasFree) {
            Entry ne{};
            ne.vTag = in_vtag;
            ne.pfDepth = in_bits.pfDepth;
            ne.pfSource = in_bits.pfSource;
            ne.isHit = in_bits.isHit;
            entries[freeIdx].d = ne;
            valids[freeIdx].d = true;
        }

        std::array<bool, FilterNum> tlb_cand_v{};
        for (size_t i = 0; i < FilterNum; ++i) {
            const auto& e = entries[i].q;
            bool timerOk = !e.retryEn || (e.retryTimer >= 10u);
            uint64_t reqVaddr = (e.vTag << 6) & 0x3FFFFFFFFFFFFULL;
            bool conflict = (tlb_s1_valid.q && samePage(reqVaddr, tlb_s1_vaddr.q)) ||
                            (tlb_s2_valid.q && samePage(reqVaddr, tlb_s2_addr.q)) ||
                            (tlb_s3_valid.q && samePage(reqVaddr, tlb_s3_addr.q));
            tlb_cand_v[i] = valids[i].q && !e.paddrValid && timerOk && !conflict;
        }
        bool tlb_s1_ready = !tlb_s1_valid.q || tlb_req_ready;
        bool tlb_arb_v = false;
        size_t tlb_arb_ch = 0;
        std::array<bool, FilterNum> tlb_arb_oh{};
        tlbArb.evalComb(tlb_cand_v, tlb_s1_ready, tlb_arb_v, tlb_arb_ch, tlb_arb_oh);

        bool tlb_arb_fire = tlb_arb_v && tlb_s1_ready;
        bool tlb_req_fire = tlb_s1_valid.q && tlb_req_ready;

        tlb_s1_valid.d = tlb_s1_ready ? tlb_arb_v : tlb_s1_valid.q;
        tlb_s1_vaddr.d = tlb_arb_fire ? ((entries[tlb_arb_ch].q.vTag << 6) & 0x3FFFFFFFFFFFFULL) : tlb_s1_vaddr.q;
        tlb_s2_valid.d = tlb_req_fire;
        tlb_s2_addr.d  = tlb_req_fire ? tlb_s1_vaddr.q : tlb_s2_addr.q;
        tlb_s3_valid.d = tlb_s2_valid.q;
        tlb_s3_addr.d  = tlb_s2_valid.q ? tlb_s2_addr.q : tlb_s3_addr.q;

        tlb_s3_rsp_valid.d = tlb_in.resp_valid;
        tlb_s3_rsp_paddr.d = tlb_in.resp_paddr_0;
        tlb_s3_rsp_pbmt.d  = tlb_in.resp_pbmt;
        tlb_s3_rsp_miss.d  = tlb_in.resp_miss;
        tlb_s3_rsp_gpf.d   = tlb_in.resp_excp_gpf_ld;
        tlb_s3_rsp_pf.d    = tlb_in.resp_excp_pf_ld;
        tlb_s3_rsp_af.d    = tlb_in.resp_excp_af_ld;

        bool pbmt_uncache = (tlb_s3_rsp_pbmt.q == 1u) || (tlb_s3_rsp_pbmt.q == 2u);
        bool s3_drop = tlb_s3_rsp_pf.q || tlb_s3_rsp_gpf.q || tlb_s3_rsp_af.q ||
                       tlb_in.pmp_resp_mmio || pbmt_uncache || tlb_in.pmp_resp_ld;

        for (size_t i = 0; i < FilterNum; ++i) {
            uint64_t entryAddr = (entries[i].q.vTag << 6) & 0x3FFFFFFFFFFFFULL;
            if (tlb_s2_valid.q && samePage(entryAddr, tlb_s2_addr.q) &&
                tlb_in.resp_valid && tlb_in.resp_miss && valids[i].q) {
                if (entries[i].q.retryEn) {
                    valids[i].d = false;
                } else {
                    entries[i].d.retryEn = true;
                    entries[i].d.retryTimer = 0;
                }
            }
            if (tlb_s3_valid.q && samePage(entryAddr, tlb_s3_addr.q) &&
                tlb_s3_rsp_valid.q && !tlb_s3_rsp_miss.q && valids[i].q) {
                if (s3_drop) {
                    valids[i].d = false;
                } else {
                    entries[i].d.paddrValid = true;
                    uint64_t ppn = (tlb_s3_rsp_paddr.q >> 12) & 0xFFFFFFFFFULL;
                    uint64_t poff = entryAddr & 0xFFFULL;
                    entries[i].d.pTag = ((ppn << 12) | poff) >> 6;
                }
            }
        }

        std::array<bool, FilterNum> pft_cand_v{};
        std::array<L2PrefetchReq, FilterNum> pft_cand_b{};
        for (size_t i = 0; i < FilterNum; ++i) {
            pft_cand_v[i] = valids[i].q && entries[i].q.paddrValid && !reqInflight[i].q;
            uint64_t pa = (entries[i].q.pTag << 6) & 0xFFFFFFFFFFFFULL;
            parseFullAddr48(pa, pft_cand_b[i].tag, pft_cand_b[i].set);
            pft_cand_b[i].pfSource = MemReqSrc::Prefetch2L2CDP;
            pft_cand_b[i].cdpPfDepth = entries[i].q.pfDepth;
        }
        bool pft_s0_v = false;
        size_t pft_s0_ch = 0;
        std::array<bool, FilterNum> pft_s0_oh{};
        pftArb.evalComb(pft_cand_v, ft_query_ready, pft_s0_v, pft_s0_ch, pft_s0_oh);

        bool ft_q_fire = pft_s0_v && ft_query_ready;
        if (ft_q_fire) {
            reqInflight[pft_s0_ch].d = true;
        }

        pft_s1_valid.d = ft_q_fire;
        pft_s1_chosen.d = ft_q_fire ? static_cast<uint8_t>(pft_s0_ch) : pft_s1_chosen.q;
        pft_s1_req.d = ft_q_fire ? pft_cand_b[pft_s0_ch] : pft_s1_req.q;

        pft_s2_valid.d = pft_s1_valid.q;
        pft_s2_chosen.d = pft_s1_valid.q ? pft_s1_chosen.q : pft_s2_chosen.q;
        pft_s2_req.d = pft_s1_valid.q ? pft_s1_req.q : pft_s2_req.q;
        ft_s2_rsp.d = pft_s1_valid.q ? ft_rsp_in : ft_s2_rsp.q;

        uint32_t ftag = getFilterTag(pft_s2_req.q.addr());
        uint8_t foff  = getFilterOffset(pft_s2_req.q.addr());
        bool fhit = false;
        uint8_t fhit_idx = 3u;
        for (int w = 3; w >= 0; --w) {
            if (ft_s2_rsp.q.validVec[w] && ft_s2_rsp.q.tagVec[w] == ftag) {
                fhit = true;
                fhit_idx = static_cast<uint8_t>(w);
            }
        }
        bool canPft = !fhit || (ft_s2_rsp.q.satVec[fhit_idx][foff] != 3u);

        out_valid = pft_s2_valid.q && canPft;
        out_bits = pft_s2_req.q;

        if ((out_valid && out_ready) || (pft_s2_valid.q && !canPft)) {
            valids[pft_s2_chosen.q & 0xFu].d = false;
        }
        if (pft_s2_valid.q) {
            reqInflight[pft_s2_chosen.q & 0xFu].d = false;
        }
    }

    void posedge() {
        for (auto& v : valids) v.posedge();
        for (auto& e : entries) e.posedge();
        for (auto& r : reqInflight) r.posedge();
        tlbArb.posedge();
        pftArb.posedge();
        tlb_s1_valid.posedge(); tlb_s1_vaddr.posedge();
        tlb_s2_valid.posedge(); tlb_s2_addr.posedge();
        tlb_s3_valid.posedge(); tlb_s3_addr.posedge();
        tlb_s3_rsp_valid.posedge();
        tlb_s3_rsp_paddr.posedge(); tlb_s3_rsp_pbmt.posedge(); tlb_s3_rsp_miss.posedge();
        tlb_s3_rsp_gpf.posedge(); tlb_s3_rsp_pf.posedge(); tlb_s3_rsp_af.posedge();
        pft_s1_valid.posedge(); pft_s2_valid.posedge();
        pft_s1_chosen.posedge(); pft_s2_chosen.posedge();
        pft_s1_req.posedge(); pft_s2_req.posedge();
        ft_s2_rsp.posedge();
    }
};

} // namespace cdp_detail

class CDPPrefetcher {
    cdp_detail::CDPFilterTable filterTable{};
    cdp_detail::CDPVpnTable vpnTable{};
    cdp_detail::CDPVtTrainPipeline vtTrainPipe{};
    cdp_detail::CDPFtTrainPipeline ftTrainPipe{};
    std::array<cdp_detail::CDPDetectPipeline, 4> detectPipeSeq{};

    std::array<MIMOQueue1Out<L2CDPDetectTask256, 8, 2>, 4> detectTrigQueueSeq{};
    RRArbiterInitN<4> detectTrigArb{};

    UncoreQueue<L2PrefetchTrain, 8, false, false> vpnTrainReqBuf{};
    UncoreQueue<L2PrefetchTrain, 8, false, false> filterTrainReqBuf{};

    std::array<MIMOQueue1Out<cdp_detail::CDPInternalReq, 8, 3>, 4> degreeBufSeq{};
    RRArbiterInitN<4> degreeBufArb{};

    cdp_detail::CDPSentUnit sendUnit{};
    RRArbiterInitN<2> ftQueryArb{};
    Reg<uint8_t> ftQueryChosen{0};

public:
    void reset() {
        filterTable.reset();
        vpnTable.reset();
        vtTrainPipe.reset();
        ftTrainPipe.reset();
        for (auto& p : detectPipeSeq) p.reset();
        for (auto& q : detectTrigQueueSeq) q.reset();
        detectTrigArb.reset();
        vpnTrainReqBuf.reset();
        filterTrainReqBuf.reset();
        for (auto& q : degreeBufSeq) q.reset();
        degreeBufArb.reset();
        sendUnit.reset();
        ftQueryArb.reset();
        ftQueryChosen.reset();
    }

    [[nodiscard]] bool tlbReqValid() const noexcept { return sendUnit.tlbReqValid(); }
    [[nodiscard]] uint64_t tlbReqVaddr() const noexcept { return sendUnit.tlbReqVaddr(); }

    void evalComb(bool enable,
                  const std::array<bool, 4>& trig_valid,
                  const std::array<L2CDPDetectTask512, 4>& trig_bits,
                  bool vpn_train_valid, const L2PrefetchTrain& vpn_train_bits,
                  bool flt_train_valid, const L2PrefetchTrain& flt_train_bits,
                  bool tlb_req_ready, const L2TlbReqPortBundle& tlb_in,
                  bool pft_req_ready, bool& pft_req_valid, L2PrefetchReq& pft_req_bits) {
        std::array<bool, 4> dtq_deq_v{};
        std::array<L2CDPDetectTask256, 4> dtq_deq_b{};
        std::array<std::array<bool, 2>, 4> dtq_enq_v{};
        std::array<std::array<L2CDPDetectTask256, 2>, 4> dtq_enq_b{};

        for (size_t i = 0; i < 4; ++i) {
            const auto& t = trig_bits[i];
            bool hitTrigger = t.isHit && (t.pfSource == PfSrc::CDP) && (t.pfDepth == 1u || t.pfDepth == 3u);
            bool refillTrigger = !t.isHit && (t.pfDepth < 1u);
            bool accept = trig_valid[i] && (hitTrigger || refillTrigger) && enable;

            dtq_enq_v[i] = {accept, accept};
            for (size_t h = 0; h < 2; ++h) {
                for (size_t w = 0; w < 4; ++w) dtq_enq_b[i][h].data[w] = t.data[h * 4 + w];
                dtq_enq_b[i][h].pfDepth = t.pfDepth;
                dtq_enq_b[i][h].pfSource = t.pfSource;
                dtq_enq_b[i][h].isHit = t.isHit;
            }
            std::array<bool, 2> dummy_rdy{};
            detectTrigQueueSeq[i].evalComb(dtq_enq_v[i], dtq_enq_b[i], false, dummy_rdy, dtq_deq_v[i], dtq_deq_b[i]);
        }

        std::array<bool, 4> dt_arb_rdy{};
        bool dt_arb_v = false;
        size_t dt_arb_ch = 0;
        detectTrigArb.evalComb(dtq_deq_v, /*out_ready=*/true, dt_arb_rdy, dt_arb_v, dt_arb_ch);
        for (size_t i = 0; i < 4; ++i) {
            std::array<bool, 2> dummy_rdy{};
            detectTrigQueueSeq[i].evalComb(dtq_enq_v[i], dtq_enq_b[i], dt_arb_rdy[i], dummy_rdy, dtq_deq_v[i], dtq_deq_b[i]);
        }

        std::array<cdp_detail::VtQueryRsp, 4> dp_vt_rsp{};
        for (size_t i = 0; i < 4; ++i) {
            dp_vt_rsp[i] = vpnTable.query(detectPipeSeq[i].vtQueryMain(), detectPipeSeq[i].vtQuerySub());
        }
        cdp_detail::VtQueryRsp vt_pipe_rsp = vpnTable.query(vtTrainPipe.queryMain(), vtTrainPipe.querySub());

        bool isSv39 = vtTrainPipe.isSv39();
        bool isSv48 = vtTrainPipe.isSv48();
        bool isSv57 = vtTrainPipe.isSv57();

        std::array<bool, 4> dp_pft_v{};
        std::array<cdp_detail::CDPInternalReq, 4> dp_pft_b{};
        for (size_t i = 0; i < 4; ++i) {
            dp_pft_v[i] = detectPipeSeq[i].pftValid();
            dp_pft_b[i] = detectPipeSeq[i].pftBits();

            L2CDPDetectTask64 d64{};
            d64.data = dtq_deq_b[dt_arb_ch].data[i];
            d64.pfDepth = dtq_deq_b[dt_arb_ch].pfDepth;
            d64.pfSource = dtq_deq_b[dt_arb_ch].pfSource;
            d64.isHit = dtq_deq_b[dt_arb_ch].isHit;
            detectPipeSeq[i].evalComb(dt_arb_v, d64, dp_vt_rsp[i], isSv39, isSv48, isSv57);
        }

        bool vpn_buf_enq_rdy = false, vpn_buf_deq_v = false;
        L2PrefetchTrain vpn_buf_deq_b{};
        vpnTrainReqBuf.evalComb(vpn_train_valid && enable, vpn_train_bits, false,
                                vpn_buf_enq_rdy, vpn_buf_deq_v, vpn_buf_deq_b);
        bool vt_trig_rdy = false;
        bool vt_train_v = vtTrainPipe.trainValid();
        cdp_detail::VtTrainReq vt_train_b = vtTrainPipe.trainBits();
        vtTrainPipe.evalComb(vpn_buf_deq_v, vpn_buf_deq_b, vt_pipe_rsp, vt_trig_rdy);
        vpnTrainReqBuf.evalComb(vpn_train_valid && enable, vpn_train_bits, vt_trig_rdy,
                                vpn_buf_enq_rdy, vpn_buf_deq_v, vpn_buf_deq_b);
        vpnTable.evalComb(vt_train_v, vt_train_b);

        std::array<bool, 4> deg_deq_v{};
        std::array<cdp_detail::CDPInternalReq, 4> deg_deq_b{};
        std::array<std::array<bool, 3>, 4> deg_enq_v{};
        std::array<std::array<cdp_detail::CDPInternalReq, 3>, 4> deg_enq_b{};
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                deg_enq_v[i][j] = dp_pft_v[i];
                deg_enq_b[i][j] = dp_pft_b[i];
                deg_enq_b[i][j].pfVAddr = (dp_pft_b[i].pfVAddr + j * 64ULL) & 0x3FFFFFFFFFFFFULL;
            }
            std::array<bool, 3> dummy_rdy{};
            degreeBufSeq[i].evalComb(deg_enq_v[i], deg_enq_b[i], false, dummy_rdy, deg_deq_v[i], deg_deq_b[i]);
        }
        std::array<bool, 4> deg_arb_rdy{};
        bool deg_arb_v = false;
        size_t deg_arb_ch = 0;
        degreeBufArb.evalComb(deg_deq_v, /*out_ready=*/true, deg_arb_rdy, deg_arb_v, deg_arb_ch);
        for (size_t i = 0; i < 4; ++i) {
            std::array<bool, 3> dummy_rdy{};
            degreeBufSeq[i].evalComb(deg_enq_v[i], deg_enq_b[i], deg_arb_rdy[i], dummy_rdy, deg_deq_v[i], deg_deq_b[i]);
        }

        bool ft_train_v = false;
        cdp_detail::FtTrainReq ft_train_b{};
        ftTrainPipe.computeTrainReq(ft_train_v, ft_train_b);

        bool ft_q0_v = ftTrainPipe.queryValid();
        uint8_t ft_q0_set = ftTrainPipe.querySet();
        bool ft_q1_v = false;
        uint8_t ft_q1_set = 0;
        sendUnit.peekFtQuery(ft_q1_v, ft_q1_set);

        bool ft_table_q_rdy = filterTable.queryReady(ft_train_v);
        bool ft_table_t_rdy = filterTable.trainReady();

        std::array<bool, 2> ft_arb_in_v{ft_q0_v, ft_q1_v};
        std::array<bool, 2> ft_arb_in_rdy{};
        bool ft_arb_out_v = false;
        size_t ft_arb_ch = 0;
        ftQueryArb.evalComb(ft_arb_in_v, ft_table_q_rdy, ft_arb_in_rdy, ft_arb_out_v, ft_arb_ch);
        uint8_t ft_arb_set = (ft_arb_ch == 1u) ? ft_q1_set : ft_q0_set;

        bool ft_rsp_v = filterTable.respValid();
        const auto& ft_rsp_b = filterTable.respBits();
        cdp_detail::FtQueryRsp rsp_to_ft = (ft_rsp_v && ftQueryChosen.q == 0u) ? ft_rsp_b : cdp_detail::FtQueryRsp{};
        cdp_detail::FtQueryRsp rsp_to_su = (ft_rsp_v && ftQueryChosen.q == 1u) ? ft_rsp_b : cdp_detail::FtQueryRsp{};

        ftQueryChosen.d = (ft_arb_out_v && ft_table_q_rdy) ? static_cast<uint8_t>(ft_arb_ch) : ftQueryChosen.q;

        bool dummy_qr = false, dummy_tr = false;
        filterTable.evalComb(ft_arb_out_v, ft_arb_set, ft_train_v, ft_train_b, dummy_qr, dummy_tr);

        bool flt_buf_enq_rdy = false, flt_buf_deq_v = false;
        L2PrefetchTrain flt_buf_deq_b{};
        filterTrainReqBuf.evalComb(flt_train_valid && enable, flt_train_bits, false,
                                   flt_buf_enq_rdy, flt_buf_deq_v, flt_buf_deq_b);
        bool ft_trig_rdy = false;
        ftTrainPipe.evalComb(flt_buf_deq_v, flt_buf_deq_b,
                             ft_arb_in_rdy[0], rsp_to_ft,
                             ft_table_t_rdy, ft_train_b, ft_train_v,
                             ft_trig_rdy);
        filterTrainReqBuf.evalComb(flt_train_valid && enable, flt_train_bits, ft_trig_rdy,
                                   flt_buf_enq_rdy, flt_buf_deq_v, flt_buf_deq_b);

        sendUnit.evalComb(deg_arb_v, deg_deq_b[deg_arb_ch < 4 ? deg_arb_ch : 0],
                          tlb_req_ready, tlb_in,
                          ft_arb_in_rdy[1], rsp_to_su,
                          pft_req_ready, pft_req_valid, pft_req_bits);
    }

    void posedge() {
        filterTable.posedge();
        vpnTable.posedge();
        vtTrainPipe.posedge();
        ftTrainPipe.posedge();
        for (auto& p : detectPipeSeq) p.posedge();
        for (auto& q : detectTrigQueueSeq) q.posedge();
        detectTrigArb.posedge();
        vpnTrainReqBuf.posedge();
        filterTrainReqBuf.posedge();
        for (auto& q : degreeBufSeq) q.posedge();
        degreeBufArb.posedge();
        sendUnit.posedge();
        ftQueryArb.posedge();
        ftQueryChosen.posedge();
    }
};

// =============================================================================
// 1:1 PrefetcherMonitor (PrefetcherMonitor.scala)
// =============================================================================
class L2PrefetcherMonitor {
    std::array<Reg<uint64_t>, PfSrc::Count> sentAcc{};
    std::array<Reg<uint64_t>, PfSrc::Count> hitAcc{};

public:
    void reset() {
        for (auto& r : sentAcc) r.reset();
        for (auto& r : hitAcc) r.reset();
    }

    void evalComb(const std::array<PrefetchStatDelta, 4>& sliceStat, PrefetchStat& stat_out) {
        for (size_t i = 0; i < PfSrc::Count; ++i) {
            stat_out.pfSentVec[i] = sentAcc[i].q;
            stat_out.pfHitVec[i]  = hitAcc[i].q;
            uint64_t sInc = 0, hInc = 0;
            for (size_t b = 0; b < 4; ++b) {
                sInc += sliceStat[b].pfSentVec[i];
                hInc += sliceStat[b].pfHitVec[i];
            }
            sentAcc[i].d = sentAcc[i].q + sInc;
            hitAcc[i].d  = hitAcc[i].q + hInc;
        }
    }

    void posedge() {
        for (auto& r : sentAcc) r.posedge();
        for (auto& r : hitAcc) r.posedge();
    }
};

// =============================================================================
// 1:1 Top-Level L2 Prefetcher (Prefetcher.scala / Prefetcher.sv)
// =============================================================================
class L2Prefetcher {
    Reg<bool> pfRcv_en_d1{true};
    Reg<bool> pfRcv_en_d2{true};

    Reg<bool> recv_v_d1{false};
    Reg<bool> recv_v_d2{false};
    Reg<uint64_t> recv_addr_d1{0};
    Reg<uint64_t> recv_addr_d2{0};
    Reg<uint8_t> recv_src_d1{0};
    Reg<uint8_t> recv_src_d2{0};

    PBestOffsetPrefetch pbop{};
    VBestOffsetPrefetch vbop{};
    CDPPrefetcher cdp{};

    FastArbiterN<4> trainArb{};
    FastArbiterN<4> respArb{};

    UncoreQueue<L2PrefetchTrain, 4, false, false> vbop_train_buf{};
    UncoreQueue<L2PrefetchTrain, 4, false, false> pbop_train_buf{};

    std::array<OverwriteQueue<L2PrefetchReq, 32, true>, 4> pftQueue{};
    std::array<UncoreQueue<L2PrefetchReq, 1, true, false>, 4> pipe{};

public:
    void reset() {
        pfRcv_en_d1.reset();
        pfRcv_en_d2.reset();
        recv_v_d1.reset();
        recv_v_d2.reset();
        recv_addr_d1.reset();
        recv_addr_d2.reset();
        recv_src_d1.reset();
        recv_src_d2.reset();
        pbop.reset();
        vbop.reset();
        cdp.reset();
        trainArb.reset();
        respArb.reset();
        vbop_train_buf.reset();
        pbop_train_buf.reset();
        for (auto& q : pftQueue) q.reset();
        for (auto& p : pipe) p.reset();
    }

    void peekSliceInputs(std::array<bool, 4>& req_out_valid,
                         std::array<L2PrefetchReq, 4>& req_out_bits,
                         const std::array<bool, 4>& resp_in_valid,
                         std::array<bool, 4>& resp_in_ready) {
        for (size_t b = 0; b < 4; ++b) {
            req_out_valid[b] = !pipe[b].empty();
            req_out_bits[b] = pipe[b].peekFront();
        }
        bool pbop_resp_rdy = pbop.peekRespReady(!pbop_train_buf.empty());
        uint64_t resp_mask = 0;
        for (size_t i = 0; i < 4; ++i) if (resp_in_valid[i]) resp_mask |= (1ULL << i);
        bool resp_v = false;
        size_t resp_ch = 0;
        uint64_t resp_oh = 0;
        respArb.evalComb(resp_mask, pbop_resp_rdy, resp_v, resp_ch, resp_oh);
        for (size_t i = 0; i < 4; ++i) {
            resp_in_ready[i] = pbop_resp_rdy && (((resp_oh >> i) & 1ULL) != 0ULL);
        }
    }

    void evalComb(const PfCtrlFromCoreBundle& pfCtrl,
                  const PfRecvInBundle& recv_in,
                  const std::array<bool, 4>& train_in_valid,
                  const std::array<L2PrefetchTrain, 4>& train_in_bits,
                  std::array<bool, 4>& train_in_ready,
                  const std::array<bool, 4>& resp_in_valid,
                  const std::array<L2PrefetchResp, 4>& resp_in_bits,
                  std::array<bool, 4>& resp_in_ready,
                  const std::array<bool, 4>& cdp_trig_valid,
                  const std::array<L2CDPDetectTask512, 4>& cdp_trig_bits,
                  L2TlbReqPortBundle& tlb_io,
                  const std::array<bool, 4>& req_out_ready,
                  std::array<bool, 4>& req_out_valid,
                  std::array<L2PrefetchReq, 4>& req_out_bits) {
        (void)resp_in_bits;
        bool pfRcv_en = pfRcv_en_d2.q;
        bool pbop_en  = pfCtrl.l2_pf_master_en && pfCtrl.l2_pbop_en;
        bool vbop_en  = pfCtrl.l2_pf_master_en && pfCtrl.l2_vbop_en;
        bool cdp_en   = pfCtrl.l2_pf_master_en && pfCtrl.l2_cdp_en;
        uint16_t delay_lat = pfCtrl.l2_pf_delay_latency & 0x3FFu;

        pfRcv_en_d1.d = pfCtrl.l2_pf_master_en && pfCtrl.l2_pf_recv_en;
        pfRcv_en_d2.d = pfRcv_en_d1.q;

        recv_v_d1.d = recv_in.addr_valid;
        recv_v_d2.d = recv_v_d1.q;
        recv_addr_d1.d = recv_in.addr_valid ? recv_in.addr : recv_addr_d1.q;
        recv_src_d1.d  = recv_in.addr_valid ? recv_in.pf_source : recv_src_d1.q;
        recv_addr_d2.d = recv_v_d1.q ? recv_addr_d1.q : recv_addr_d2.q;
        recv_src_d2.d  = recv_v_d1.q ? recv_src_d1.q : recv_src_d2.q;

        uint64_t train_mask = 0;
        for (size_t i = 0; i < 4; ++i) if (train_in_valid[i]) train_mask |= (1ULL << i);
        bool train_v = false;
        size_t train_ch = 0;
        uint64_t train_oh = 0;
        trainArb.evalComb(train_mask, /*out_ready=*/true, train_v, train_ch, train_oh);
        for (size_t i = 0; i < 4; ++i) {
            train_in_ready[i] = ((train_oh >> i) & 1ULL) != 0ULL;
        }
        const L2PrefetchTrain& train_b = train_v ? train_in_bits[train_ch] : L2PrefetchTrain{};

        std::array<bool, 4> pipe_in_rdy_peek{};
        for (size_t i = 0; i < 4; ++i) {
            bool er = false, dv = false;
            L2PrefetchReq db{};
            pipe[i].evalComb(false, L2PrefetchReq{}, req_out_ready[i], er, dv, db);
            pipe_in_rdy_peek[i] = er;
        }

        bool rcv_req_v = false;
        L2PrefetchReq rcv_req_b{};
        evalPrefetchReceiver(pfRcv_en, recv_v_d2.q, recv_addr_d2.q, recv_src_d2.q, rcv_req_v, rcv_req_b);

        bool vbop_tb_er = false, vbop_tb_dv = false;
        L2PrefetchTrain vbop_tb_db{};
        vbop_train_buf.evalComb(train_v && train_b.is_other_train, train_b, false,
                                vbop_tb_er, vbop_tb_dv, vbop_tb_db);

        bool pbop_tb_er = false, pbop_tb_dv = false;
        L2PrefetchTrain pbop_tb_db{};
        pbop_train_buf.evalComb(train_v && train_b.is_other_train, train_b, false,
                                pbop_tb_er, pbop_tb_dv, pbop_tb_db);

        bool vbop_tr_rdy = false, vbop_tlb_v = false, vbop_req_v = false, vbop_resp_rdy = false;
        uint64_t vbop_tlb_vaddr = 0;
        L2PrefetchReq vbop_req_b{};
        vbop.evalComb(vbop_en, delay_lat, vbop_tb_dv, vbop_tb_db, tlb_io,
                      /*req_ready=*/false, vbop_tr_rdy, vbop_tlb_v, vbop_tlb_vaddr,
                      vbop_req_v, vbop_req_b, vbop_resp_rdy);

        bool pbop_tr_rdy = false, pbop_req_v = false, pbop_resp_rdy = false;
        L2PrefetchReq pbop_req_b{};
        pbop.evalComb(pbop_en, delay_lat, pbop_tb_dv, pbop_tb_db,
                      /*req_ready=*/false, pbop_tr_rdy, pbop_req_v, pbop_req_b, pbop_resp_rdy);

        bool vpn_tr_v = train_v && train_b.cdp_vpn_train_valid && (train_b.reqsource != MemReqSrc::L1DataPrefetch);
        bool flt_tr_v = train_v && (train_b.cdp_filter_train_hit || train_b.cdp_filter_train_evict) &&
                        (train_b.reqsource != MemReqSrc::L1DataPrefetch);

        bool cdp_tlb_rdy = !vbop_tlb_v;
        bool cdp_req_v = false;
        L2PrefetchReq cdp_req_b{};
        cdp.evalComb(cdp_en, cdp_trig_valid, cdp_trig_bits,
                     vpn_tr_v, train_b, flt_tr_v, train_b,
                     cdp_tlb_rdy, tlb_io, /*pft_req_ready=*/false, cdp_req_v, cdp_req_b);

        std::array<bool, 6> src_v{rcv_req_v, false, vbop_req_v, pbop_req_v, false, cdp_req_v};
        std::array<L2PrefetchReq, 6> src_b{rcv_req_b, L2PrefetchReq{}, vbop_req_b, pbop_req_b, L2PrefetchReq{}, cdp_req_b};
        std::array<bool, 6> src_rdy{};

        for (size_t bank = 0; bank < 4; ++bank) {
            bool any_sel = false;
            size_t win_j = 0;
            for (size_t j = 0; j < 6; ++j) {
                if (src_v[j] && ((src_b[j].set & 0x3u) == bank)) {
                    any_sel = true;
                    win_j = j;
                    src_rdy[j] = true;
                    break;
                }
            }
            bool pq_er = false, pq_dv = false;
            L2PrefetchReq pq_db{};
            pftQueue[bank].evalComb(any_sel, any_sel ? src_b[win_j] : L2PrefetchReq{},
                                    pipe_in_rdy_peek[bank], pq_er, pq_dv, pq_db);
            bool p_er = false;
            pipe[bank].evalComb(pq_dv, pq_db, req_out_ready[bank],
                                p_er, req_out_valid[bank], req_out_bits[bank]);
        }

        uint64_t resp_mask = 0;
        for (size_t i = 0; i < 4; ++i) if (resp_in_valid[i]) resp_mask |= (1ULL << i);
        bool resp_v = false;
        size_t resp_ch = 0;
        uint64_t resp_oh = 0;
        respArb.evalComb(resp_mask, pbop_resp_rdy, resp_v, resp_ch, resp_oh);
        for (size_t i = 0; i < 4; ++i) {
            resp_in_ready[i] = pbop_resp_rdy && (((resp_oh >> i) & 1ULL) != 0ULL);
        }

        vbop.evalComb(vbop_en, delay_lat, vbop_tb_dv, vbop_tb_db, tlb_io,
                      src_rdy[2], vbop_tr_rdy, vbop_tlb_v, vbop_tlb_vaddr,
                      vbop_req_v, vbop_req_b, vbop_resp_rdy);
        pbop.evalComb(pbop_en, delay_lat, pbop_tb_dv, pbop_tb_db,
                      src_rdy[3], pbop_tr_rdy, pbop_req_v, pbop_req_b, pbop_resp_rdy);
        cdp.evalComb(cdp_en, cdp_trig_valid, cdp_trig_bits,
                     vpn_tr_v, train_b, flt_tr_v, train_b,
                     !vbop_tlb_v, tlb_io, src_rdy[5], cdp_req_v, cdp_req_b);

        vbop_train_buf.evalComb(train_v && train_b.is_other_train, train_b, vbop_tr_rdy,
                                vbop_tb_er, vbop_tb_dv, vbop_tb_db);
        pbop_train_buf.evalComb(train_v && train_b.is_other_train, train_b, pbop_tr_rdy,
                                pbop_tb_er, pbop_tb_dv, pbop_tb_db);

        bool cdp_tlb_v = cdp.tlbReqValid();
        if (vbop_tlb_v) {
            tlb_io.req_valid = true;
            tlb_io.req_vaddr = vbop_tlb_vaddr & 0x3FFFFFFFFFFFFULL;
            tlb_io.req_isPrefetch = true;
        } else if (cdp_tlb_v) {
            tlb_io.req_valid = true;
            tlb_io.req_vaddr = cdp.tlbReqVaddr() & 0x3FFFFFFFFFFFFULL;
            tlb_io.req_isPrefetch = true;
        } else {
            tlb_io.req_valid = false;
            tlb_io.req_vaddr = 0;
            tlb_io.req_isPrefetch = false;
        }
    }

    void posedge() {
        pfRcv_en_d1.posedge();
        pfRcv_en_d2.posedge();
        recv_v_d1.posedge();
        recv_v_d2.posedge();
        recv_addr_d1.posedge();
        recv_addr_d2.posedge();
        recv_src_d1.posedge();
        recv_src_d2.posedge();
        pbop.posedge();
        vbop.posedge();
        cdp.posedge();
        trainArb.posedge();
        respArb.posedge();
        vbop_train_buf.posedge();
        pbop_train_buf.posedge();
        for (auto& q : pftQueue) q.posedge();
        for (auto& p : pipe) p.posedge();
    }
};

} // namespace gem5::kmhv3::l2

#endif // __CPU_KMHV3_UNCORE_L2_PREFETCHER_HH__
