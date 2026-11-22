#ifndef __CPU_KMHV3_MEM_PREFETCHER_HH__
#define __CPU_KMHV3_MEM_PREFETCHER_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"

namespace gem5::kmhv3 {

namespace pf_detail {

constexpr uint8_t L1_HW_PREFETCH_NULL   = 0;
constexpr uint8_t L1_HW_PREFETCH_CLEAR  = 1;
constexpr uint8_t L1_HW_PREFETCH_STRIDE = 2;
constexpr uint8_t L1_HW_PREFETCH_STREAM = 3;
constexpr uint8_t L1_HW_PREFETCH_STORE  = 4;
constexpr uint8_t L1_HW_PREFETCH_BERTI  = 5;

constexpr uint8_t SINK_L1 = 0;
constexpr uint8_t SINK_L2 = 1;
constexpr uint8_t SINK_L3 = 2;

constexpr uint8_t MEM_REQ_SRC_PF_L2_SMS     = 10;
constexpr uint8_t MEM_REQ_SRC_PF_L2_STREAM  = 11;
constexpr uint8_t MEM_REQ_SRC_PF_L2_STRIDE  = 12;
constexpr uint8_t MEM_REQ_SRC_PF_L2_UNKNOWN = 17;

constexpr inline bool isFromL1Prefetch(uint8_t v) noexcept { return v > L1_HW_PREFETCH_CLEAR; }
constexpr inline bool isFromStride(uint8_t v) noexcept { return v == L1_HW_PREFETCH_STRIDE; }
constexpr inline bool isFromStream(uint8_t v) noexcept { return v == L1_HW_PREFETCH_STREAM; }

constexpr inline bool inPmemRange(uint64_t paddr) noexcept {
    return (paddr >= 0x80000000ULL) && (paddr < 0x80000000000ULL);
}

constexpr inline uint8_t vaddrHash5(uint64_t x15) noexcept {
    return static_cast<uint8_t>(((x15 >> 0) ^ (x15 >> 5) ^ (x15 >> 10)) & 0x1FULL);
}

constexpr inline uint16_t pcHashTag15(uint64_t pc) noexcept {
    uint16_t low  = static_cast<uint16_t>(pc & 0x3FFULL);
    uint64_t high = (pc >> 10) & 0x7FFFULL;
    return static_cast<uint16_t>((uint16_t(vaddrHash5(high)) << 10) | low);
}

constexpr inline uint16_t blockHashTag15(uint64_t vaddr) noexcept {
    uint64_t blk  = (vaddr >> 6);
    uint16_t low  = static_cast<uint16_t>(blk & 0x3FFULL);
    uint64_t high = (blk >> 10) & 0x7FFFULL;
    return static_cast<uint16_t>((uint16_t(vaddrHash5(high)) << 10) | low);
}

constexpr inline uint16_t l1RegionHashTag15(uint64_t region_tag) noexcept {
    uint16_t low  = static_cast<uint16_t>(region_tag & 0x3FFULL);
    uint64_t high = (region_tag >> 10) & 0x7FFFULL;
    return static_cast<uint16_t>((uint16_t(vaddrHash5(high)) << 10) | low);
}

constexpr inline uint16_t smsRegionHashTag11(uint64_t rg_addr) noexcept {
    uint16_t low  = static_cast<uint16_t>(rg_addr & 0x3FULL);
    uint64_t high = (rg_addr >> 6) & 0x7FFFULL;
    return static_cast<uint16_t>((uint16_t(vaddrHash5(high)) << 6) | low);
}

constexpr inline uint8_t smsPhtIndex5(uint64_t pc) noexcept {
    uint8_t low = static_cast<uint8_t>((pc >> 2) & 0xFULL);
    uint8_t hi  = static_cast<uint8_t>(((pc >> 1) ^ (pc >> 6)) & 0x1ULL);
    return static_cast<uint8_t>((hi << 4) | low);
}

constexpr inline uint16_t smsPhtTag13(uint64_t pc) noexcept {
    return static_cast<uint16_t>((pc >> 7) & 0x1FFFULL);
}

constexpr inline uint8_t smsAliasBits(uint64_t region_vaddr) noexcept {
    return static_cast<uint8_t>((region_vaddr >> 2) & 0x3ULL);
}

// FastArbiter(8) + TwoLevelRRArbiter(16) matching utility/FastArbiter.scala
class FastArbiter8 {
    uint8_t pending_ = 0, pending_next_ = 0;
    uint8_t rr_grant_ = 0, rr_grant_next_ = 0;

public:
    void reset() { pending_ = pending_next_ = 0; rr_grant_ = rr_grant_next_ = 0; }

    void evalComb(uint8_t valids, bool out_ready,
                  bool &out_valid, uint8_t &chosen, uint8_t &chosen_oh) {
        pending_next_  = pending_;
        rr_grant_next_ = rr_grant_;

        uint8_t first_oh  = static_cast<uint8_t>(valids & static_cast<uint8_t>(~valids + 1U));
        uint8_t rr_cand   = static_cast<uint8_t>(rr_grant_ & pending_);
        uint8_t rr_sel_oh = static_cast<uint8_t>(rr_cand & static_cast<uint8_t>(~rr_cand + 1U));
        bool    rr_valid  = ((rr_sel_oh & valids) != 0);

        chosen_oh = rr_valid ? rr_sel_oh : first_oh;
        out_valid = (valids != 0);
        chosen    = (chosen_oh != 0) ? static_cast<uint8_t>(std::countr_zero(chosen_oh)) : 0;

        if (out_valid && out_ready) {
            pending_next_ = static_cast<uint8_t>(valids & static_cast<uint8_t>(~chosen_oh));
            uint8_t gm = 0;
            for (unsigned i = 1; i < 8; ++i) {
                if ((chosen_oh & ((1U << i) - 1U)) != 0) gm |= static_cast<uint8_t>(1U << i);
            }
            rr_grant_next_ = gm;
        }
    }

    void posedge() { pending_ = pending_next_; rr_grant_ = rr_grant_next_; }
};

class TwoLevelRRArbiter16 {
    FastArbiter8 low_{}, high_{};
    bool sel_low_ = false, sel_low_next_ = false;

public:
    void reset() { low_.reset(); high_.reset(); sel_low_ = sel_low_next_ = false; }

    void evalComb(uint16_t valids, bool out_ready,
                  bool &out_valid, uint8_t &chosen, uint16_t &chosen_oh) {
        sel_low_next_ = sel_low_;
        const uint8_t lv = static_cast<uint8_t>(valids & 0xFFU);
        const uint8_t hv = static_cast<uint8_t>((valids >> 8) & 0xFFU);
        const bool low_has  = (lv != 0);
        const bool high_has = (hv != 0);

        bool final_sel_low = false;
        if (low_has && high_has) final_sel_low = sel_low_;
        else if (low_has && !high_has) final_sel_low = true;

        bool lv_out = false, hv_out = false;
        uint8_t l_ch = 0, h_ch = 0, l_oh = 0, h_oh = 0;
        low_.evalComb(lv, out_ready && final_sel_low, lv_out, l_ch, l_oh);
        high_.evalComb(hv, out_ready && !final_sel_low, hv_out, h_ch, h_oh);

        out_valid = lv_out || hv_out;
        if (out_valid && out_ready) {
            sel_low_next_ = final_sel_low ? (!hv_out) : lv_out;
        }
        chosen_oh = final_sel_low ? static_cast<uint16_t>(l_oh)
                                  : static_cast<uint16_t>(static_cast<uint16_t>(h_oh) << 8);
        chosen    = (chosen_oh != 0) ? static_cast<uint8_t>(std::countr_zero(chosen_oh)) : 0;
    }

    void posedge() { low_.posedge(); high_.posedge(); sel_low_ = sel_low_next_; }
};

template <typename T, size_t N>
class OverrideableQueueHw {
    std::array<T, N>    entries_{}, entries_next_{};
    std::array<bool, N> valids_{}, valids_next_{};
    uint8_t rd_ptr_ = 0, rd_ptr_next_ = 0;
    uint8_t wr_ptr_ = 0, wr_ptr_next_ = 0;

public:
    void reset() {
        entries_ = {}; entries_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        rd_ptr_ = rd_ptr_next_ = 0;
        wr_ptr_ = wr_ptr_next_ = 0;
    }

    void peekOut(bool &out_valid, T &out_bits) const noexcept {
        out_valid = valids_[rd_ptr_ % N];
        out_bits  = entries_[rd_ptr_ % N];
    }

    void evalComb(bool in_valid, const T &in_bits, bool out_ready) {
        entries_next_ = entries_;
        valids_next_  = valids_;
        rd_ptr_next_  = rd_ptr_;
        wr_ptr_next_  = wr_ptr_;

        const uint8_t r = static_cast<uint8_t>(rd_ptr_ % N);
        const uint8_t w = static_cast<uint8_t>(wr_ptr_ % N);
        const bool out_fire = valids_[r] && out_ready;

        if (out_fire) {
            valids_next_[r] = false;
            rd_ptr_next_    = static_cast<uint8_t>((rd_ptr_ + 1U) % N);
        }
        if (in_valid) {
            valids_next_[w]  = true;
            entries_next_[w] = in_bits;
            wr_ptr_next_     = static_cast<uint8_t>((wr_ptr_ + 1U) % N);
        }
    }

    void posedge() {
        entries_ = entries_next_;
        valids_  = valids_next_;
        rd_ptr_  = rd_ptr_next_;
        wr_ptr_  = wr_ptr_next_;
    }
};

} // namespace pf_detail

struct PfTrainReqBundle {
    bool      valid        = false;
    RobPtr352 robIdx       = {};
    uint64_t  vaddr        = 0; // 50b
    uint64_t  paddr        = 0; // 48b
    uint64_t  pc           = 0; // 50b
    bool      miss         = false;
    uint8_t   metaSource   = 0; // 3b
    bool      isFirstIssue = false;
    bool      isHwPrefetch = false;
};

namespace pf_detail {

// TrainFilter(size) matching L1PrefetchComponent.scala:108-215 + utility/Sort.scala HwSort
template <size_t Size>
class TrainFilterHw {
    using Ptr = CircularQueuePtr<Size>;
    std::array<PfTrainReqBundle, Size> entries_{}, entries_next_{};
    std::array<bool, Size>             valids_{}, valids_next_{};
    Ptr enq_ptr_{false, 0}, enq_ptr_next_{false, 0};
    Ptr deq_ptr_{false, 0}, deq_ptr_next_{false, 0};
    std::array<PfTrainReqBundle, 3> ld_buf_{}, ld_buf_next_{};
    bool flush_d1_ = false, flush_d1_next_ = false;

    static bool shouldSwap(const PfTrainReqBundle &a, const PfTrainReqBundle &b) noexcept {
        return (!a.valid && b.valid) || (a.valid && b.valid && (b.robIdx < a.robIdx));
    }

    static std::array<PfTrainReqBundle, 3> hwSort3(const std::array<PfTrainReqBundle, 3> &x) noexcept {
        bool older[3][3]{};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                if (i == j) older[i][j] = false;
                else if (j < i) older[i][j] = !shouldSwap(x[j], x[i]);
                else older[i][j] = shouldSwap(x[i], x[j]);
            }
        }
        std::array<PfTrainReqBundle, 3> res{};
        for (int i = 0; i < 3; ++i) {
            int rank = (older[i][0] ? 1 : 0) + (older[i][1] ? 1 : 0) + (older[i][2] ? 1 : 0);
            res[rank] = x[i];
        }
        return res;
    }

public:
    void reset() {
        entries_ = {}; entries_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        enq_ptr_ = Ptr(false, 0); enq_ptr_next_ = Ptr(false, 0);
        deq_ptr_ = Ptr(false, 0); deq_ptr_next_ = Ptr(false, 0);
        ld_buf_ = {}; ld_buf_next_ = {};
        flush_d1_ = flush_d1_next_ = false;
    }

    void peekDeq(bool enable, bool &out_valid, PfTrainReqBundle &out_bits) const noexcept {
        const uint8_t dp = static_cast<uint8_t>(deq_ptr_.value % Size);
        out_valid = valids_[dp] && enable;
        out_bits  = entries_[dp];
    }

    void evalComb(bool enable, bool flush,
                  const std::array<PfTrainReqBundle, 3> &ld_in,
                  bool out_ready,
                  bool &out_valid, PfTrainReqBundle &out_bits) {
        entries_next_  = entries_;
        valids_next_   = valids_;
        enq_ptr_next_  = enq_ptr_;
        deq_ptr_next_  = deq_ptr_;
        ld_buf_next_   = hwSort3(ld_in);
        flush_d1_next_ = flush;

        peekDeq(enable, out_valid, out_bits);

        uint8_t need_cnt = 0;
        uint8_t alloc_num = 0;
        for (int i = 0; i < 3; ++i) {
            const auto &req = ld_buf_[i];
            const uint16_t rtag = blockHashTag15(req.vaddr);
            bool entry_match = false;
            for (size_t j = 0; j < Size; ++j) {
                if (valids_[j] && blockHashTag15(entries_[j].vaddr) == rtag) {
                    entry_match = true;
                    break;
                }
            }
            bool prev_match = false;
            for (int p = 0; p < i; ++p) {
                if (ld_buf_[p].valid && blockHashTag15(ld_buf_[p].vaddr) == rtag) {
                    prev_match = true;
                    break;
                }
            }
            const bool need_alloc = req.valid && !entry_match && !prev_match;
            const Ptr alloc_ptr   = enq_ptr_ + need_cnt;
            if (need_alloc) ++need_cnt;
            const bool can_alloc  = need_alloc && (alloc_ptr >= deq_ptr_) && enable;
            if (can_alloc) {
                valids_next_[alloc_ptr.value]  = true;
                entries_next_[alloc_ptr.value] = req;
                ++alloc_num;
            }
        }
        if (alloc_num > 0) {
            enq_ptr_next_ = enq_ptr_ + alloc_num;
        }
        if (out_valid && out_ready) {
            valids_next_[deq_ptr_.value] = false;
            deq_ptr_next_                = deq_ptr_ + 1;
        }
        if (flush_d1_) {
            valids_next_.fill(false);
            enq_ptr_next_ = Ptr(false, 0);
            deq_ptr_next_ = Ptr(false, 0);
        }
    }

    void posedge() {
        entries_  = entries_next_;
        valids_   = valids_next_;
        enq_ptr_  = enq_ptr_next_;
        deq_ptr_  = deq_ptr_next_;
        ld_buf_   = ld_buf_next_;
        flush_d1_ = flush_d1_next_;
    }
};

struct StreamPfReqBundle {
    bool     valid      = false;
    uint64_t region     = 0; // 40b
    uint16_t bit_vec    = 0; // 16b
    uint8_t  sink       = SINK_L1;
    uint8_t  source     = L1_HW_PREFETCH_NULL;
    uint8_t  confidence = 1;

    static StreamPfReqBundle make(uint64_t vaddr, unsigned width, bool decr_mode,
                                  uint8_t sink, uint8_t source, uint8_t conf) noexcept {
        StreamPfReqBundle r{};
        const uint64_t va50 = vaddr & ((1ULL << 50) - 1ULL);
        r.region     = (va50 >> 10) & ((1ULL << 40) - 1ULL);
        r.sink       = sink;
        r.source     = source;
        r.confidence = conf & 1U;
        const uint8_t rbits = static_cast<uint8_t>((va50 >> 6) & 0xFULL);
        const uint16_t oh   = static_cast<uint16_t>(1U << rbits);
        uint16_t bv = 0;
        for (unsigned i = 0; i < width; ++i) {
            bv |= decr_mode ? static_cast<uint16_t>(oh >> i)
                            : static_cast<uint16_t>((oh << i) & 0xFFFFU);
        }
        r.bit_vec = bv;
        return r;
    }
};

// StreamBitVectorArray (L1StreamPrefetcher.scala:168-395)
class StreamBitVectorArrayHw {
    static constexpr size_t NumEntries      = 16;
    static constexpr uint8_t ActiveThresh   = 12; // 16 - 4
    static constexpr uint64_t L1DepthBlocks = 64;
    static constexpr uint64_t L2DepthBlocks = 640;

    struct Entry {
        uint64_t tag       = 0; // 40b
        uint16_t bit_vec   = 0; // 16b
        bool     active    = false;
        uint8_t  cnt       = 0; // 5b
        bool     decr_mode = false;
    };

    std::array<Entry, NumEntries> array_{}, array_next_{};
    std::array<bool, NumEntries>  valids_{}, valids_next_{};
    MemPseudoLRU<NumEntries>      repl_{};

    // S1 registers
    bool     s1_valid_ = false, s1_valid_next_ = false;
    uint8_t  s1_index_ = 0,     s1_index_next_ = 0;
    uint64_t s1_vaddr_ = 0,     s1_vaddr_next_ = 0;
    uint8_t  s1_p1_idx_ = 0,    s1_p1_idx_next_ = 0;
    uint8_t  s1_m1_idx_ = 0,    s1_m1_idx_next_ = 0;
    bool     s1_hit_ = false,   s1_hit_next_ = false;
    bool     s1_p1_hit_raw_ = false, s1_p1_hit_raw_next_ = false;
    bool     s1_m1_hit_raw_ = false, s1_m1_hit_raw_next_ = false;
    uint64_t s1_rtag_ = 0,      s1_rtag_next_ = 0;
    uint8_t  s1_rbits_ = 0,     s1_rbits_next_ = 0;

    // S2 registers
    bool     s2_valid_ = false,       s2_valid_next_ = false;
    uint8_t  s2_index_ = 0,           s2_index_next_ = 0;
    uint64_t s2_l1_incr_va_ = 0,      s2_l1_incr_va_next_ = 0;
    uint64_t s2_l1_decr_va_ = 0,      s2_l1_decr_va_next_ = 0;
    uint64_t s2_l2_incr_va_ = 0,      s2_l2_incr_va_next_ = 0;
    uint64_t s2_l2_decr_va_ = 0,      s2_l2_decr_va_next_ = 0;
    bool     s2_can_send_pf_ = false, s2_can_send_pf_next_ = false;

    // S3 & S4 output registers
    bool              s3_l1_v_ = false, s3_l1_v_next_ = false;
    StreamPfReqBundle s3_l1_b_{},       s3_l1_b_next_{};
    bool              s3_l2_v_ = false, s3_l2_v_next_ = false;
    StreamPfReqBundle s3_l2_b_{},       s3_l2_b_next_{};
    bool              s4_l2_v_ = false, s4_l2_v_next_ = false;
    StreamPfReqBundle s4_l2_b_{},       s4_l2_b_next_{};
    bool              flush_d1_ = false, flush_d1_next_ = false;

public:
    void reset() {
        array_ = {}; array_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        repl_.reset();
        s1_valid_ = s1_valid_next_ = false;
        s1_index_ = s1_index_next_ = 0;
        s1_vaddr_ = s1_vaddr_next_ = 0;
        s1_p1_idx_ = s1_p1_idx_next_ = 0;
        s1_m1_idx_ = s1_m1_idx_next_ = 0;
        s1_hit_ = s1_hit_next_ = false;
        s1_p1_hit_raw_ = s1_p1_hit_raw_next_ = false;
        s1_m1_hit_raw_ = s1_m1_hit_raw_next_ = false;
        s1_rtag_ = s1_rtag_next_ = 0;
        s1_rbits_ = s1_rbits_next_ = 0;
        s2_valid_ = s2_valid_next_ = false;
        s2_index_ = s2_index_next_ = 0;
        s2_l1_incr_va_ = s2_l1_incr_va_next_ = 0;
        s2_l1_decr_va_ = s2_l1_decr_va_next_ = 0;
        s2_l2_incr_va_ = s2_l2_incr_va_next_ = 0;
        s2_l2_decr_va_ = s2_l2_decr_va_next_ = 0;
        s2_can_send_pf_ = s2_can_send_pf_next_ = false;
        s3_l1_v_ = s3_l1_v_next_ = false; s3_l1_b_ = s3_l1_b_next_ = {};
        s3_l2_v_ = s3_l2_v_next_ = false; s3_l2_b_ = s3_l2_b_next_ = {};
        s4_l2_v_ = s4_l2_v_next_ = false; s4_l2_b_ = s4_l2_b_next_ = {};
        flush_d1_ = flush_d1_next_ = false;
    }

    void evalComb(bool enable, bool flush, uint8_t confidence,
                  bool train_valid, const PfTrainReqBundle &train_bits,
                  bool &train_ready,
                  StreamPfReqBundle &l1_out,
                  StreamPfReqBundle &l2_out) {
        array_next_  = array_;
        valids_next_ = valids_;
        s1_index_next_ = s1_index_; s1_vaddr_next_ = s1_vaddr_;
        s1_p1_idx_next_ = s1_p1_idx_; s1_m1_idx_next_ = s1_m1_idx_;
        s1_hit_next_ = s1_hit_; s1_p1_hit_raw_next_ = s1_p1_hit_raw_; s1_m1_hit_raw_next_ = s1_m1_hit_raw_;
        s1_rtag_next_ = s1_rtag_; s1_rbits_next_ = s1_rbits_;
        s2_index_next_ = s2_index_;
        s2_l1_incr_va_next_ = s2_l1_incr_va_; s2_l1_decr_va_next_ = s2_l1_decr_va_;
        s2_l2_incr_va_next_ = s2_l2_incr_va_; s2_l2_decr_va_next_ = s2_l2_decr_va_;
        s2_can_send_pf_next_ = s2_can_send_pf_;
        s3_l1_b_next_ = s3_l1_b_; s3_l2_b_next_ = s3_l2_b_; s4_l2_b_next_ = s4_l2_b_;
        flush_d1_next_ = flush;

        // Outputs from S3 & S4
        l1_out       = s3_l1_b_;
        l1_out.valid = s3_l1_v_;
        l2_out       = s4_l2_b_;
        l2_out.valid = s4_l2_v_;

        // S3 -> S4
        s4_l2_v_next_ = s3_l2_v_;
        if (s3_l2_v_) s4_l2_b_next_ = s3_l2_b_;

        // S2 -> S3 (reads current array_[s2_index_])
        const bool s2_active = array_[s2_index_].active;
        const bool s2_decr   = array_[s2_index_].decr_mode;
        const bool s2_pf_v   = s2_valid_ && s2_active && s2_can_send_pf_ && enable;
        s3_l1_v_next_ = s2_pf_v;
        s3_l2_v_next_ = s2_pf_v;
        if (s2_pf_v) {
            const uint64_t l1_va = s2_decr ? s2_l1_decr_va_ : s2_l1_incr_va_;
            const uint64_t l2_va = s2_decr ? s2_l2_decr_va_ : s2_l2_incr_va_;
            s3_l1_b_next_ = StreamPfReqBundle::make(l1_va, 2, s2_decr, SINK_L1, L1_HW_PREFETCH_STREAM, confidence);
            s3_l2_b_next_ = StreamPfReqBundle::make(l2_va, 4, s2_decr, SINK_L2, L1_HW_PREFETCH_STREAM, confidence);
        }

        // S1 -> S2 + array update
        const bool s1_alloc  = s1_valid_ && !s1_hit_;
        const bool s1_update = s1_valid_ && s1_hit_;
        const bool s1_p1_hit = s1_p1_hit_raw_ && array_[s1_p1_idx_].active && (array_[s1_p1_idx_].cnt >= ActiveThresh);
        const bool s1_m1_hit = s1_m1_hit_raw_ && array_[s1_m1_idx_].active && (array_[s1_m1_idx_].cnt >= ActiveThresh);
        const uint16_t s1_oh = static_cast<uint16_t>(1U << s1_rbits_);
        const bool s1_can_send = s1_update ? ((array_[s1_index_].bit_vec & s1_oh) == 0) : true;

        if (s1_alloc) {
            valids_next_[s1_index_] = true;
            auto &e     = array_next_[s1_index_];
            e.tag       = s1_rtag_;
            e.bit_vec   = s1_oh;
            e.active    = s1_p1_hit || s1_m1_hit;
            e.cnt       = 1;
            e.decr_mode = s1_p1_hit_raw_;
        } else if (s1_update) {
            auto &e    = array_next_[s1_index_];
            bool cnt_e = ((e.bit_vec & s1_oh) == 0);
            uint8_t cn = cnt_e ? static_cast<uint8_t>(e.cnt + 1U) : e.cnt;
            e.bit_vec  = static_cast<uint16_t>(e.bit_vec | s1_oh);
            e.cnt      = cn;
            if (cn >= ActiveThresh || s1_p1_hit || s1_m1_hit) e.active = true;
            e.decr_mode = e.decr_mode || s1_p1_hit_raw_;
        }

        s2_valid_next_ = s1_valid_;
        if (s1_valid_) {
            const uint64_t blk = (s1_rtag_ << 4) | s1_rbits_;
            s2_index_next_       = s1_index_;
            s2_l1_incr_va_next_  = ((blk + L1DepthBlocks) << 6) & ((1ULL << 50) - 1ULL);
            s2_l1_decr_va_next_  = ((blk - L1DepthBlocks) << 6) & ((1ULL << 50) - 1ULL);
            s2_l2_incr_va_next_  = ((blk + L2DepthBlocks) << 6) & ((1ULL << 50) - 1ULL);
            s2_l2_decr_va_next_  = ((blk - L2DepthBlocks) << 6) & ((1ULL << 50) - 1ULL);
            s2_can_send_pf_next_ = s1_can_send;
        }

        // S0
        const uint64_t s0_va   = train_bits.vaddr & ((1ULL << 50) - 1ULL);
        const uint64_t s0_rtag = (s0_va >> 10) & ((1ULL << 40) - 1ULL);
        const uint8_t  s0_rbit = static_cast<uint8_t>((s0_va >> 6) & 0xFULL);
        const uint16_t s0_htag = l1RegionHashTag15(s0_rtag);
        const uint16_t p1_htag = l1RegionHashTag15((s0_rtag + 1ULL) & ((1ULL << 40) - 1ULL));
        const uint16_t m1_htag = l1RegionHashTag15((s0_rtag - 1ULL) & ((1ULL << 40) - 1ULL));

        uint16_t haz_oh = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (valids_[i] && l1RegionHashTag15(array_[i].tag) == s0_htag) {
                haz_oh |= static_cast<uint16_t>(1U << i);
            }
        }
        const uint8_t haz_idx  = (haz_oh != 0) ? static_cast<uint8_t>(std::countr_zero(haz_oh)) : 0;
        const bool same_region = (l1RegionHashTag15(s1_rtag_) == s0_htag);
        train_ready            = !(s1_valid_ && s1_alloc && (same_region || (s1_index_ == haz_idx)));

        const bool s0_fire  = train_valid && train_ready;
        const bool s0_valid = s0_fire && (train_bits.miss || isFromStream(train_bits.metaSource));

        uint16_t m_oh = 0, p1_oh = 0, m1_oh = 0;
        if (s0_valid) {
            for (size_t i = 0; i < NumEntries; ++i) {
                if (!valids_[i]) continue;
                uint16_t eh = l1RegionHashTag15(array_[i].tag);
                if (eh == s0_htag) m_oh  |= static_cast<uint16_t>(1U << i);
                if (eh == p1_htag) p1_oh |= static_cast<uint16_t>(1U << i);
                if (eh == m1_htag) m1_oh |= static_cast<uint16_t>(1U << i);
            }
        }
        const bool s0_hit    = (m_oh != 0);
        const uint8_t s0_idx = s0_hit ? static_cast<uint8_t>(std::countr_zero(m_oh))
                                      : static_cast<uint8_t>(repl_.way());
        repl_.evalCombSingle(s0_valid, s0_idx);

        s1_valid_next_ = s0_valid;
        if (s0_valid) {
            s1_index_next_      = s0_idx;
            s1_vaddr_next_      = s0_va;
            s1_p1_idx_next_     = (p1_oh != 0) ? static_cast<uint8_t>(std::countr_zero(p1_oh)) : 0;
            s1_m1_idx_next_     = (m1_oh != 0) ? static_cast<uint8_t>(std::countr_zero(m1_oh)) : 0;
            s1_hit_next_        = s0_hit;
            s1_p1_hit_raw_next_ = (p1_oh != 0);
            s1_m1_hit_raw_next_ = (m1_oh != 0);
            s1_rtag_next_       = s0_rtag;
            s1_rbits_next_      = s0_rbit;
        }

        if (flush_d1_) {
            valids_next_.fill(false);
        }
    }

    void posedge() {
        array_  = array_next_;
        valids_ = valids_next_;
        repl_.posedge();
        s1_valid_ = s1_valid_next_; s1_index_ = s1_index_next_; s1_vaddr_ = s1_vaddr_next_;
        s1_p1_idx_ = s1_p1_idx_next_; s1_m1_idx_ = s1_m1_idx_next_;
        s1_hit_ = s1_hit_next_; s1_p1_hit_raw_ = s1_p1_hit_raw_next_; s1_m1_hit_raw_ = s1_m1_hit_raw_next_;
        s1_rtag_ = s1_rtag_next_; s1_rbits_ = s1_rbits_next_;
        s2_valid_ = s2_valid_next_; s2_index_ = s2_index_next_;
        s2_l1_incr_va_ = s2_l1_incr_va_next_; s2_l1_decr_va_ = s2_l1_decr_va_next_;
        s2_l2_incr_va_ = s2_l2_incr_va_next_; s2_l2_decr_va_ = s2_l2_decr_va_next_;
        s2_can_send_pf_ = s2_can_send_pf_next_;
        s3_l1_v_ = s3_l1_v_next_; s3_l1_b_ = s3_l1_b_next_;
        s3_l2_v_ = s3_l2_v_next_; s3_l2_b_ = s3_l2_b_next_;
        s4_l2_v_ = s4_l2_v_next_; s4_l2_b_ = s4_l2_b_next_;
        flush_d1_ = flush_d1_next_;
    }
};

// StrideMetaArray (L1StridePrefetcher.scala:138-315)
class StrideMetaArrayHw {
    static constexpr size_t  NumEntries = 16;
    static constexpr uint8_t MaxConf    = 7;
    static constexpr uint8_t ConfThresh = 3;

    struct Entry {
        uint32_t pre_vaddr  = 0; // 25b
        uint32_t stride     = 0; // 25b
        bool     decr_mode  = false;
        uint8_t  confidence = 0; // 3b
        uint16_t hash_pc    = 0; // 15b
    };

    std::array<Entry, NumEntries> array_{}, array_next_{};
    std::array<bool, NumEntries>  valids_{}, valids_next_{};
    MemPseudoLRU<NumEntries>      repl_{};

    bool     s1_valid_ = false, s1_valid_next_ = false;
    uint8_t  s1_index_ = 0,     s1_index_next_ = 0;
    uint16_t s1_pc_hash_ = 0,   s1_pc_hash_next_ = 0;
    uint64_t s1_vaddr_ = 0,     s1_vaddr_next_ = 0;
    bool     s1_hit_ = false,   s1_hit_next_ = false;

    bool     s2_valid_ = false,     s2_valid_next_ = false;
    uint64_t s2_vaddr_ = 0,         s2_vaddr_next_ = 0;
    uint32_t s2_stride_ = 0,        s2_stride_next_ = 0;
    bool     s2_decr_ = false,      s2_decr_next_ = false;

    bool              s3_v_ = false, s3_v_next_ = false;
    StreamPfReqBundle s3_l1_b_{},    s3_l1_b_next_{};
    StreamPfReqBundle s3_l2_b_{},    s3_l2_b_next_{};
    bool              s4_v_ = false, s4_v_next_ = false;
    StreamPfReqBundle s4_l2_b_{},    s4_l2_b_next_{};
    bool              flush_d1_ = false, flush_d1_next_ = false;

public:
    void reset() {
        array_ = {}; array_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        repl_.reset();
        s1_valid_ = s1_valid_next_ = false; s1_index_ = s1_index_next_ = 0;
        s1_pc_hash_ = s1_pc_hash_next_ = 0; s1_vaddr_ = s1_vaddr_next_ = 0; s1_hit_ = s1_hit_next_ = false;
        s2_valid_ = s2_valid_next_ = false; s2_vaddr_ = s2_vaddr_next_ = 0;
        s2_stride_ = s2_stride_next_ = 0; s2_decr_ = s2_decr_next_ = false;
        s3_v_ = s3_v_next_ = false; s3_l1_b_ = s3_l1_b_next_ = {}; s3_l2_b_ = s3_l2_b_next_ = {};
        s4_v_ = s4_v_next_ = false; s4_l2_b_ = s4_l2_b_next_ = {};
        flush_d1_ = flush_d1_next_ = false;
    }

    void evalComb(bool enable, bool flush, uint8_t confidence,
                  bool train_valid, const PfTrainReqBundle &train_bits,
                  bool &train_ready,
                  StreamPfReqBundle &l1_out,
                  StreamPfReqBundle &l2_out) {
        array_next_  = array_;
        valids_next_ = valids_;
        s1_index_next_ = s1_index_; s1_pc_hash_next_ = s1_pc_hash_;
        s1_vaddr_next_ = s1_vaddr_; s1_hit_next_ = s1_hit_;
        s2_vaddr_next_ = s2_vaddr_; s2_stride_next_ = s2_stride_; s2_decr_next_ = s2_decr_;
        s3_l1_b_next_ = s3_l1_b_; s3_l2_b_next_ = s3_l2_b_; s4_l2_b_next_ = s4_l2_b_;
        flush_d1_next_ = flush;

        l1_out       = s3_l1_b_;
        l1_out.valid = s3_v_ && enable;
        l2_out       = s4_l2_b_;
        l2_out.valid = s4_v_ && enable;

        // S3 -> S4
        s4_v_next_ = s3_v_;
        if (s3_v_) s4_l2_b_next_ = s3_l2_b_;

        // S2 -> S3
        s3_v_next_ = s2_valid_;
        if (s2_valid_) {
            const uint64_t d1    = static_cast<uint64_t>(s2_stride_) << 2;
            const uint64_t d2    = static_cast<uint64_t>(s2_stride_) << 5;
            const uint64_t l1_va = (s2_decr_ ? (s2_vaddr_ - d1) : (s2_vaddr_ + d1)) & ((1ULL << 50) - 1ULL);
            const uint64_t l2_va = (s2_decr_ ? (s2_vaddr_ - d2) : (s2_vaddr_ + d2)) & ((1ULL << 50) - 1ULL);
            s3_l1_b_next_ = StreamPfReqBundle::make(l1_va, 1, s2_decr_, SINK_L1, L1_HW_PREFETCH_STRIDE, confidence);
            s3_l2_b_next_ = StreamPfReqBundle::make(l2_va, 1, s2_decr_, SINK_L2, L1_HW_PREFETCH_STRIDE, confidence);
        }

        // S1 -> S2 + array update
        const uint32_t cur_stride = array_[s1_index_].stride;
        const bool     cur_decr   = array_[s1_index_].decr_mode;
        bool can_send_pf = false;
        if (s1_valid_ && !s1_hit_) {
            valids_next_[s1_index_] = true;
            auto &e      = array_next_[s1_index_];
            e.pre_vaddr  = static_cast<uint32_t>(s1_vaddr_ & 0x1FFFFFFULL);
            e.stride     = 0;
            e.decr_mode  = false;
            e.confidence = 0;
            e.hash_pc    = s1_pc_hash_;
        } else if (s1_valid_ && s1_hit_) {
            auto &e       = array_next_[s1_index_];
            uint32_t nv   = static_cast<uint32_t>(s1_vaddr_ & 0x1FFFFFFULL);
            bool is_decr  = (nv < e.pre_vaddr);
            uint32_t nstr = (is_decr ? (e.pre_vaddr - nv) : (nv - e.pre_vaddr)) & 0x1FFFFFFU;
            uint32_t nblk = nstr >> 6;
            bool s_valid  = (nblk != 0 && nblk != 1);
            bool s_match  = (nstr == e.stride) && (is_decr == e.decr_mode);
            bool low_conf = (e.confidence <= 1);
            can_send_pf   = s_valid && s_match && (e.confidence >= ConfThresh);
            if (s_valid) {
                if (s_match) {
                    if (e.confidence < MaxConf) ++e.confidence;
                } else {
                    if (e.confidence > 0) --e.confidence;
                    if (low_conf) {
                        e.stride    = nstr;
                        e.decr_mode = is_decr;
                    }
                }
            }
            e.pre_vaddr = nv;
        }
        s2_valid_next_ = s1_valid_ && can_send_pf;
        if (s1_valid_ && can_send_pf) {
            s2_vaddr_next_  = s1_vaddr_;
            s2_stride_next_ = cur_stride;
            s2_decr_next_   = cur_decr;
        }

        // S0
        const uint16_t s0_pch = pcHashTag15(train_bits.pc);
        train_ready           = !(s1_valid_ && (s1_pc_hash_ == s0_pch));
        const bool s0_valid   = train_valid && train_ready;

        uint16_t m_oh = 0;
        if (s0_valid) {
            for (size_t i = 0; i < NumEntries; ++i) {
                if (valids_[i] && array_[i].hash_pc == s0_pch) {
                    m_oh |= static_cast<uint16_t>(1U << i);
                }
            }
        }
        const bool s0_hit    = (m_oh != 0);
        const uint8_t s0_idx = s0_hit ? static_cast<uint8_t>(std::countr_zero(m_oh))
                                      : static_cast<uint8_t>(repl_.way());
        repl_.evalCombSingle(s0_valid, s0_idx);

        s1_valid_next_ = s0_valid;
        if (s0_valid) {
            s1_index_next_   = s0_idx;
            s1_pc_hash_next_ = s0_pch;
            s1_vaddr_next_   = train_bits.vaddr & ((1ULL << 50) - 1ULL);
            s1_hit_next_     = s0_hit;
        }
        if (flush_d1_) {
            valids_next_.fill(false);
        }
    }

    void posedge() {
        array_  = array_next_;
        valids_ = valids_next_;
        repl_.posedge();
        s1_valid_ = s1_valid_next_; s1_index_ = s1_index_next_;
        s1_pc_hash_ = s1_pc_hash_next_; s1_vaddr_ = s1_vaddr_next_; s1_hit_ = s1_hit_next_;
        s2_valid_ = s2_valid_next_; s2_vaddr_ = s2_vaddr_next_;
        s2_stride_ = s2_stride_next_; s2_decr_ = s2_decr_next_;
        s3_v_ = s3_v_next_; s3_l1_b_ = s3_l1_b_next_; s3_l2_b_ = s3_l2_b_next_;
        s4_v_ = s4_v_next_; s4_l2_b_ = s4_l2_b_next_;
        flush_d1_ = flush_d1_next_;
    }
};

struct L1PfReqBits {
    uint64_t paddr      = 0;
    uint64_t vaddr      = 0;
    uint8_t  confidence = 1;
    uint8_t  pf_source  = L1_HW_PREFETCH_NULL;
};

struct L2PfReqBits {
    uint64_t addr   = 0;
    uint8_t  source = MEM_REQ_SRC_PF_L2_UNKNOWN;
};

// MutiLevelPrefetchFilter (L1PrefetchComponent.scala:316-847)
class MutiLevelPrefetchFilterHw {
    static constexpr size_t N = 16;

    struct Entry {
        uint16_t tag             = 0; // 15b
        uint64_t region          = 0; // 40b (va region before TLB, pa region after TLB)
        uint16_t bit_vec         = 0; // 16b
        uint16_t sent_vec        = 0; // 16b
        uint8_t  sink            = SINK_L1;
        bool     is_vaddr        = true;
        uint8_t  source          = L1_HW_PREFETCH_NULL;
        uint64_t debug_va_region = 0; // 40b
        uint8_t  confidence      = 1;

        [[nodiscard]] bool canSendPf(bool valid, uint16_t fwd_sent) const noexcept {
            return valid && !is_vaddr && ((bit_vec & static_cast<uint16_t>(~fwd_sent)) != 0);
        }
        [[nodiscard]] uint64_t getPfPaddr(uint16_t fwd_sent) const noexcept {
            uint16_t pend = static_cast<uint16_t>(bit_vec & static_cast<uint16_t>(~fwd_sent));
            uint8_t  cand = (pend != 0) ? static_cast<uint8_t>(std::countr_zero(pend)) : 0;
            return ((region << 10) | (static_cast<uint64_t>(cand) << 6)) & 0xFFFFFFFFFFFFULL;
        }
        [[nodiscard]] uint64_t getPfVaddr(uint16_t fwd_sent) const noexcept {
            uint16_t pend = static_cast<uint16_t>(bit_vec & static_cast<uint16_t>(~fwd_sent));
            uint8_t  cand = (pend != 0) ? static_cast<uint8_t>(std::countr_zero(pend)) : 0;
            return ((debug_va_region << 10) | (static_cast<uint64_t>(cand) << 6)) & ((1ULL << 50) - 1ULL);
        }
        [[nodiscard]] uint64_t getTlbVa() const noexcept {
            return (region << 10) & ((1ULL << 50) - 1ULL);
        }
    };

    std::array<Entry, N> l1_arr_{}, l1_arr_next_{};
    std::array<Entry, N> l2_arr_{}, l2_arr_next_{};
    std::array<bool, N>  l1_val_{}, l1_val_next_{};
    std::array<bool, N>  l2_val_{}, l2_val_next_{};
    std::array<bool, N>  l1_sent_all_prev_{}, l1_sent_all_prev_next_{};
    std::array<bool, N>  l2_sent_all_prev_{}, l2_sent_all_prev_next_{};

    MemPseudoLRU<N>       l1_repl_{}, l2_repl_{};
    RRArbiterInit<N>      l1_tlb_arb_{}, l2_tlb_arb_{};
    RRArbiterInit<2>      tlb_arb_{};
    TwoLevelRRArbiter16   l1_pf_arb_{}, l2_pf_arb_{};

    // Enq S1 registers
    bool     s1_l1_v_ = false, s1_l1_v_next_ = false;
    uint16_t s1_l1_rhash_ = 0, s1_l1_rhash_next_ = 0;
    bool     s1_l1_hit_ = false, s1_l1_hit_next_ = false;
    uint8_t  s1_l1_idx_ = 0,   s1_l1_idx_next_ = 0;
    Entry    s1_l1_req_{},     s1_l1_req_next_{};

    bool     s1_l2_v_ = false, s1_l2_v_next_ = false;
    uint16_t s1_l2_rhash_ = 0, s1_l2_rhash_next_ = 0;
    bool     s1_l2_hit_ = false, s1_l2_hit_next_ = false;
    uint8_t  s1_l2_idx_ = 0,   s1_l2_idx_next_ = 0;
    Entry    s1_l2_req_{},     s1_l2_req_next_{};

    // TLB S1..S3 registers
    uint32_t s1_tlb_fire_vec_ = 0, s1_tlb_fire_vec_next_ = 0;
    uint32_t s2_tlb_fire_vec_ = 0, s2_tlb_fire_vec_next_ = 0;
    uint32_t s3_tlb_fire_vec_ = 0, s3_tlb_fire_vec_next_ = 0;
    bool     s1_tlb_req_v_ = false, s1_tlb_req_v_next_ = false;
    uint64_t s1_tlb_req_va_ = 0,    s1_tlb_req_va_next_ = 0;
    uint8_t  s1_tlb_req_idx_ = 0,   s1_tlb_req_idx_next_ = 0;
    uint8_t  s2_tlb_upd_idx_ = 0,   s2_tlb_upd_idx_next_ = 0;
    bool     s3_tlb_resp_v_ = false, s3_tlb_resp_v_next_ = false;
    L1TlbResp s3_tlb_resp_{},        s3_tlb_resp_next_{};
    uint8_t  s3_tlb_upd_idx_ = 0,    s3_tlb_upd_idx_next_ = 0;
    bool     s3_tlb_evict_d1_ = false, s3_tlb_evict_d1_next_ = false;

    // L1 & L2 PF S1 registers
    bool        s1_pf_v_ = false,   s1_pf_v_next_ = false;
    L1PfReqBits s1_pf_b_{},         s1_pf_b_next_{};
    uint16_t    s1_l1_chosen_oh_ = 0, s1_l1_chosen_oh_next_ = 0;
    uint16_t    s1_l1_cand_oh_ = 0,   s1_l1_cand_oh_next_ = 0;

    bool        s1_l2_pf_v_ = false, s1_l2_pf_v_next_ = false;
    L2PfReqBits s1_l2_pf_b_{},       s1_l2_pf_b_next_{};
    uint16_t    s1_l2_chosen_oh_ = 0, s1_l2_chosen_oh_next_ = 0;
    uint16_t    s1_l2_cand_oh_ = 0,   s1_l2_cand_oh_next_ = 0;
    bool        flush_d1_ = false,    flush_d1_next_ = false;

    static Entry fromStreamReq(const StreamPfReqBundle &x) noexcept {
        Entry e{};
        e.tag             = l1RegionHashTag15(x.region);
        e.region          = x.region;
        e.bit_vec         = x.bit_vec;
        e.sent_vec        = 0;
        e.sink            = x.sink;
        e.is_vaddr        = true;
        e.source          = x.source;
        e.debug_va_region = x.region;
        e.confidence      = x.confidence;
        return e;
    }

public:
    void reset() {
        l1_arr_ = {}; l1_arr_next_ = {}; l2_arr_ = {}; l2_arr_next_ = {};
        l1_val_.fill(false); l1_val_next_.fill(false);
        l2_val_.fill(false); l2_val_next_.fill(false);
        l1_sent_all_prev_.fill(false); l1_sent_all_prev_next_.fill(false);
        l2_sent_all_prev_.fill(false); l2_sent_all_prev_next_.fill(false);
        l1_repl_.reset(); l2_repl_.reset();
        l1_tlb_arb_.reset(); l2_tlb_arb_.reset(); tlb_arb_.reset();
        l1_pf_arb_.reset(); l2_pf_arb_.reset();
        s1_l1_v_ = s1_l1_v_next_ = false; s1_l1_rhash_ = s1_l1_rhash_next_ = 0;
        s1_l1_hit_ = s1_l1_hit_next_ = false; s1_l1_idx_ = s1_l1_idx_next_ = 0; s1_l1_req_ = s1_l1_req_next_ = {};
        s1_l2_v_ = s1_l2_v_next_ = false; s1_l2_rhash_ = s1_l2_rhash_next_ = 0;
        s1_l2_hit_ = s1_l2_hit_next_ = false; s1_l2_idx_ = s1_l2_idx_next_ = 0; s1_l2_req_ = s1_l2_req_next_ = {};
        s1_tlb_fire_vec_ = s1_tlb_fire_vec_next_ = 0;
        s2_tlb_fire_vec_ = s2_tlb_fire_vec_next_ = 0;
        s3_tlb_fire_vec_ = s3_tlb_fire_vec_next_ = 0;
        s1_tlb_req_v_ = s1_tlb_req_v_next_ = false; s1_tlb_req_va_ = s1_tlb_req_va_next_ = 0;
        s1_tlb_req_idx_ = s1_tlb_req_idx_next_ = 0; s2_tlb_upd_idx_ = s2_tlb_upd_idx_next_ = 0;
        s3_tlb_resp_v_ = s3_tlb_resp_v_next_ = false; s3_tlb_resp_ = s3_tlb_resp_next_ = {};
        s3_tlb_upd_idx_ = s3_tlb_upd_idx_next_ = 0; s3_tlb_evict_d1_ = s3_tlb_evict_d1_next_ = false;
        s1_pf_v_ = s1_pf_v_next_ = false; s1_pf_b_ = s1_pf_b_next_ = {};
        s1_l1_chosen_oh_ = s1_l1_chosen_oh_next_ = 0; s1_l1_cand_oh_ = s1_l1_cand_oh_next_ = 0;
        s1_l2_pf_v_ = s1_l2_pf_v_next_ = false; s1_l2_pf_b_ = s1_l2_pf_b_next_ = {};
        s1_l2_chosen_oh_ = s1_l2_chosen_oh_next_ = 0; s1_l2_cand_oh_ = s1_l2_cand_oh_next_ = 0;
        flush_d1_ = flush_d1_next_ = false;
    }

    void evalComb(bool enable, bool flush,
                  const StreamPfReqBundle &l1_in,
                  const StreamPfReqBundle &l2_in,
                  const L1TlbResp &tlb_resp, const PMPRespBundle &pmp_resp,
                  bool l1_req_ready, bool l2_req_ready,
                  L1TlbReq &tlb_req_out,
                  bool &l1_req_valid, L1PfReqBits &l1_req_bits,
                  bool &l2_req_valid, L2PfReqBits &l2_req_bits) {
        l1_arr_next_ = l1_arr_; l2_arr_next_ = l2_arr_;
        l1_val_next_ = l1_val_; l2_val_next_ = l2_val_;
        for (size_t i = 0; i < N; ++i) {
            l1_sent_all_prev_next_[i] = (l1_arr_[i].sent_vec == 0xFFFFU);
            l2_sent_all_prev_next_[i] = (l2_arr_[i].sent_vec == 0xFFFFU);
        }
        s1_l1_rhash_next_ = s1_l1_rhash_; s1_l1_hit_next_ = s1_l1_hit_;
        s1_l1_idx_next_ = s1_l1_idx_; s1_l1_req_next_ = s1_l1_req_;
        s1_l2_rhash_next_ = s1_l2_rhash_; s1_l2_hit_next_ = s1_l2_hit_;
        s1_l2_idx_next_ = s1_l2_idx_; s1_l2_req_next_ = s1_l2_req_;
        s1_tlb_req_va_next_ = s1_tlb_req_va_; s1_tlb_req_idx_next_ = s1_tlb_req_idx_;
        s2_tlb_upd_idx_next_ = s2_tlb_upd_idx_;
        s3_tlb_resp_next_ = s3_tlb_resp_; s3_tlb_upd_idx_next_ = s3_tlb_upd_idx_;
        s1_pf_b_next_ = s1_pf_b_; s1_l1_chosen_oh_next_ = s1_l1_chosen_oh_; s1_l1_cand_oh_next_ = s1_l1_cand_oh_;
        s1_l2_pf_b_next_ = s1_l2_pf_b_; s1_l2_chosen_oh_next_ = s1_l2_chosen_oh_; s1_l2_cand_oh_next_ = s1_l2_cand_oh_;
        flush_d1_next_ = flush;

        const bool s1_l1_alloc  = s1_l1_v_ && !s1_l1_hit_;
        const bool s1_l1_update = s1_l1_v_ && s1_l1_hit_;
        const bool s1_l2_alloc  = s1_l2_v_ && !s1_l2_hit_;
        const bool s1_l2_update = s1_l2_v_ && s1_l2_hit_;

        // 1. Apply S1 alloc/update first (later stages override sent_vec/is_vaddr on non-evicted slots)
        if (s1_l1_alloc) {
            l1_val_next_[s1_l1_idx_] = true;
            l1_arr_next_[s1_l1_idx_] = s1_l1_req_;
        } else if (s1_l1_update) {
            auto &e = l1_arr_next_[s1_l1_idx_];
            uint16_t bv = static_cast<uint16_t>(e.bit_vec | s1_l1_req_.bit_vec);
            if (s1_l1_req_.sink < e.sink) {
                bv     = static_cast<uint16_t>((e.bit_vec & static_cast<uint16_t>(~e.sent_vec)) | s1_l1_req_.bit_vec);
                e.sink = s1_l1_req_.sink;
            }
            e.bit_vec = bv;
        }
        if (s1_l2_alloc) {
            l2_val_next_[s1_l2_idx_] = true;
            l2_arr_next_[s1_l2_idx_] = s1_l2_req_;
        } else if (s1_l2_update) {
            auto &e = l2_arr_next_[s1_l2_idx_];
            uint16_t bv = static_cast<uint16_t>(e.bit_vec | s1_l2_req_.bit_vec);
            if (s1_l2_req_.sink < e.sink) {
                bv     = static_cast<uint16_t>((e.bit_vec & static_cast<uint16_t>(~e.sent_vec)) | s1_l2_req_.bit_vec);
                e.sink = s1_l2_req_.sink;
            }
            e.bit_vec = bv;
        }

        // 2. S0 Enqueue L1 & L2
        std::array<bool, N> l1_opt_rep{}, l2_opt_rep{};
        bool any_l1_rep = false, any_l2_rep = false;
        for (size_t i = 0; i < N; ++i) {
            l1_opt_rep[i] = !l1_val_[i] || l1_sent_all_prev_[i];
            l2_opt_rep[i] = !l2_val_[i] || l2_sent_all_prev_[i];
            if (l1_opt_rep[i]) any_l1_rep = true;
            if (l2_opt_rep[i]) any_l2_rep = true;
        }
        if (!any_l1_rep) l1_opt_rep.fill(true);
        if (!any_l2_rep) l2_opt_rep.fill(true);

        const uint16_t s0_l1_rhash = l1RegionHashTag15(l1_in.region);
        const bool s0_l1_can_acc   = !(s1_l1_alloc && (s0_l1_rhash == s1_l1_rhash_));
        const bool s0_l1_v         = l1_in.valid && s0_l1_can_acc;
        uint16_t s0_l1_m_oh = 0;
        if (s0_l1_v) {
            for (size_t i = 0; i < N; ++i) {
                if (l1_val_[i] && l1_arr_[i].tag == s0_l1_rhash) s0_l1_m_oh |= static_cast<uint16_t>(1U << i);
            }
        }
        const bool s0_l1_hit    = (s0_l1_m_oh != 0);
        const uint8_t s0_l1_idx = s0_l1_hit ? static_cast<uint8_t>(std::countr_zero(s0_l1_m_oh))
                                            : static_cast<uint8_t>(l1_repl_.validWay(l1_opt_rep).second);
        l1_repl_.evalCombSingle(s0_l1_v, s0_l1_idx);
        s1_l1_v_next_ = s0_l1_v;
        if (s0_l1_v) {
            s1_l1_rhash_next_ = s0_l1_rhash;
            s1_l1_hit_next_   = s0_l1_hit;
            s1_l1_idx_next_   = s0_l1_idx;
            s1_l1_req_next_   = fromStreamReq(l1_in);
        }

        const uint16_t s0_l2_rhash = l1RegionHashTag15(l2_in.region);
        const bool s0_l2_can_acc   = !(s1_l2_alloc && (s0_l2_rhash == s1_l2_rhash_));
        const bool s0_l2_v         = l2_in.valid && s0_l2_can_acc;
        uint16_t s0_l2_m_oh = 0;
        if (s0_l2_v) {
            for (size_t i = 0; i < N; ++i) {
                if (l2_val_[i] && l2_arr_[i].tag == s0_l2_rhash) s0_l2_m_oh |= static_cast<uint16_t>(1U << i);
            }
        }
        const bool s0_l2_hit    = (s0_l2_m_oh != 0);
        const uint8_t s0_l2_idx = s0_l2_hit ? static_cast<uint8_t>(std::countr_zero(s0_l2_m_oh))
                                            : static_cast<uint8_t>(l2_repl_.validWay(l2_opt_rep).second);
        l2_repl_.evalCombSingle(s0_l2_v, s0_l2_idx);
        s1_l2_v_next_ = s0_l2_v;
        if (s0_l2_v) {
            s1_l2_rhash_next_ = s0_l2_rhash;
            s1_l2_hit_next_   = s0_l2_hit;
            s1_l2_idx_next_   = s0_l2_idx;
            s1_l2_req_next_   = fromStreamReq(l2_in);
        }

        // 3. TLB Req / Resp Pipeline (S0 -> S1 -> S2 -> S3)
        const uint32_t busy_tlb = s1_tlb_fire_vec_ | s2_tlb_fire_vec_ | s3_tlb_fire_vec_;
        std::array<bool, N> l1_tlb_v{}, l2_tlb_v{};
        for (size_t i = 0; i < N; ++i) {
            bool l1_ev = s1_l1_alloc && (s1_l1_idx_ == i);
            bool l2_ev = s1_l2_alloc && (s1_l2_idx_ == i);
            l1_tlb_v[i] = l1_val_[i] && l1_arr_[i].is_vaddr && (((busy_tlb >> i) & 1U) == 0) && !l1_ev;
            l2_tlb_v[i] = l2_val_[i] && l2_arr_[i].is_vaddr && (((busy_tlb >> (i + N)) & 1U) == 0) && !l2_ev;
        }
        std::array<bool, N> d_g1{}, d_g2{};
        bool l1_tlb_out_v = false, l2_tlb_out_v = false;
        size_t l1_tlb_ch = 0, l2_tlb_ch = 0;
        l1_tlb_arb_.evalComb(l1_tlb_v, false, d_g1, l1_tlb_out_v, l1_tlb_ch);
        l2_tlb_arb_.evalComb(l2_tlb_v, false, d_g2, l2_tlb_out_v, l2_tlb_ch);

        std::array<bool, 2> top_tlb_v{l1_tlb_out_v, l2_tlb_out_v};
        std::array<bool, 2> top_tlb_g{};
        bool top_out_v = false;
        size_t top_ch = 0;
        tlb_arb_.evalComb(top_tlb_v, true, top_tlb_g, top_out_v, top_ch);
        l1_tlb_arb_.evalComb(l1_tlb_v, top_tlb_g[0], d_g1, l1_tlb_out_v, l1_tlb_ch);
        l2_tlb_arb_.evalComb(l2_tlb_v, top_tlb_g[1], d_g2, l2_tlb_out_v, l2_tlb_ch);

        uint32_t s0_tlb_fire = 0;
        if (top_out_v) {
            size_t glob_idx = (top_ch == 0) ? l1_tlb_ch : (N + l2_tlb_ch);
            s0_tlb_fire = (1U << glob_idx);
            s1_tlb_req_va_next_  = (top_ch == 0) ? l1_arr_[l1_tlb_ch].getTlbVa() : l2_arr_[l2_tlb_ch].getTlbVa();
            s1_tlb_req_idx_next_ = static_cast<uint8_t>(glob_idx);
        }
        s1_tlb_req_v_next_    = top_out_v;
        s1_tlb_fire_vec_next_ = s0_tlb_fire;
        s2_tlb_fire_vec_next_ = s1_tlb_fire_vec_;
        s3_tlb_fire_vec_next_ = s2_tlb_fire_vec_;

        const bool s1_tlb_evict = (s1_l1_alloc && s1_l1_idx_ == s1_tlb_req_idx_) ||
                                  (s1_l2_alloc && (s1_l2_idx_ + N) == s1_tlb_req_idx_);
        tlb_req_out = {};
        if (s1_tlb_req_v_ && !s1_tlb_evict) {
            tlb_req_out.valid      = true;
            tlb_req_out.vaddr      = s1_tlb_req_va_;
            tlb_req_out.cmd        = MemOpCmd::M_XRD;
            tlb_req_out.isPrefetch = true;
            tlb_req_out.size       = 3;
        }
        if (s1_tlb_req_v_) s2_tlb_upd_idx_next_ = s1_tlb_req_idx_;

        const bool s2_tlb_evict = (s1_l1_alloc && s1_l1_idx_ == s2_tlb_upd_idx_) ||
                                  (s1_l2_alloc && (s1_l2_idx_ + N) == s2_tlb_upd_idx_);
        s3_tlb_evict_d1_next_ = s2_tlb_evict;
        s3_tlb_resp_v_next_   = tlb_resp.valid;
        if (tlb_resp.valid) {
            s3_tlb_resp_next_    = tlb_resp;
            s3_tlb_upd_idx_next_ = s2_tlb_upd_idx_;
        }

        const bool s3_tlb_evict = s3_tlb_evict_d1_ ||
                                  (s1_l1_alloc && s1_l1_idx_ == s3_tlb_upd_idx_) ||
                                  (s1_l2_alloc && (s1_l2_idx_ + N) == s3_tlb_upd_idx_);
        const bool s3_upd_v = s3_tlb_resp_v_ && !s3_tlb_evict && !s3_tlb_resp_.miss;
        const bool s3_drop  = s3_upd_v && (s3_tlb_resp_.pf_ld || s3_tlb_resp_.gpf_ld || s3_tlb_resp_.af_ld ||
                                           pmp_resp.mmio || (s3_tlb_resp_.pbmt == 1 || s3_tlb_resp_.pbmt == 2) ||
                                           pmp_resp.ld);
        if (s3_tlb_resp_v_ && !s3_tlb_evict) {
            if (s3_tlb_upd_idx_ < N) {
                auto &e    = l1_arr_next_[s3_tlb_upd_idx_];
                e.is_vaddr = s3_tlb_resp_.miss;
                if (!s3_tlb_resp_.miss) {
                    e.region = (s3_tlb_resp_.paddr & 0xFFFFFFFFFFFFULL) >> 10;
                    if (s3_drop) {
                        l1_val_next_[s3_tlb_upd_idx_] = false;
                        e.sent_vec = 0xFFFFU;
                        e.is_vaddr = false;
                    }
                }
            } else {
                const uint8_t idx2 = static_cast<uint8_t>(s3_tlb_upd_idx_ - N);
                auto &e    = l2_arr_next_[idx2];
                e.is_vaddr = s3_tlb_resp_.miss;
                if (!s3_tlb_resp_.miss) {
                    e.region = (s3_tlb_resp_.paddr & 0xFFFFFFFFFFFFULL) >> 10;
                    if (s3_drop) {
                        l2_val_next_[idx2] = false;
                        e.sent_vec = 0xFFFFU;
                        e.is_vaddr = false;
                    }
                }
            }
        }

        // 4. L1 Prefetch Issue (S0 -> S1)
        l1_req_valid = s1_pf_v_ && inPmemRange(s1_pf_b_.paddr) && enable;
        l1_req_bits  = s1_pf_b_;
        const bool s1_pf_can_go = l1_req_ready;
        const bool s1_pf_fire   = s1_pf_v_ && s1_pf_can_go;
        const bool l1_arb_rdy   = s1_pf_can_go || !s1_pf_v_;

        uint16_t l1_arb_valids = 0;
        std::array<L1PfReqBits, N> l1_cand_reqs{};
        for (size_t i = 0; i < N; ++i) {
            bool ev = s1_l1_alloc && (s1_l1_idx_ == i);
            uint16_t fwd_sent = l1_arr_[i].sent_vec;
            if (s1_pf_v_ && ((s1_l1_chosen_oh_ >> i) & 1U)) fwd_sent |= s1_l1_cand_oh_;
            if (l1_arr_[i].canSendPf(l1_val_[i], fwd_sent) && l1_arr_[i].sink == SINK_L1 && !ev) {
                l1_arb_valids |= static_cast<uint16_t>(1U << i);
                l1_cand_reqs[i].paddr      = l1_arr_[i].getPfPaddr(fwd_sent);
                l1_cand_reqs[i].vaddr      = l1_arr_[i].getPfVaddr(fwd_sent);
                l1_cand_reqs[i].confidence = l1_arr_[i].confidence;
                l1_cand_reqs[i].pf_source  = l1_arr_[i].source;
            }
        }
        bool l1_arb_v = false;
        uint8_t l1_arb_ch = 0;
        uint16_t l1_arb_oh = 0;
        l1_pf_arb_.evalComb(l1_arb_valids, l1_arb_rdy, l1_arb_v, l1_arb_ch, l1_arb_oh);
        const bool s0_pf_fire = l1_arb_v && l1_arb_rdy;

        s1_pf_v_next_ = s1_pf_v_;
        if (s1_pf_can_go) s1_pf_v_next_ = false;
        if (s0_pf_fire) {
            s1_pf_v_next_         = true;
            s1_pf_b_next_         = l1_cand_reqs[l1_arb_ch];
            s1_l1_chosen_oh_next_ = l1_arb_oh;
            s1_l1_cand_oh_next_   = static_cast<uint16_t>(1U << ((l1_cand_reqs[l1_arb_ch].paddr >> 6) & 0xFULL));
        }
        for (size_t i = 0; i < N; ++i) {
            bool ev = s1_l1_alloc && (s1_l1_idx_ == i);
            if (s1_pf_fire && ((s1_l1_chosen_oh_ >> i) & 1U) && !ev) {
                l1_arr_next_[i].sent_vec |= s1_l1_cand_oh_;
            }
        }

        // 5. L2 Prefetch Issue (S0 -> S1)
        l2_req_valid = s1_l2_pf_v_ && inPmemRange(s1_l2_pf_b_.addr) && enable;
        l2_req_bits  = s1_l2_pf_b_;
        const bool s1_l2_pf_fire = s1_l2_pf_v_ && l2_req_ready;

        uint16_t l2_arb_valids = 0;
        std::array<L2PfReqBits, N> l2_cand_reqs{};
        for (size_t i = 0; i < N; ++i) {
            bool ev = s1_l2_alloc && (s1_l2_idx_ == i);
            uint16_t fwd_sent = l2_arr_[i].sent_vec;
            if (s1_l2_pf_v_ && ((s1_l2_chosen_oh_ >> i) & 1U)) fwd_sent |= s1_l2_cand_oh_;
            if (l2_arr_[i].canSendPf(l2_val_[i], fwd_sent) && l2_arr_[i].sink == SINK_L2 && !ev) {
                l2_arb_valids |= static_cast<uint16_t>(1U << i);
                l2_cand_reqs[i].addr   = l2_arr_[i].getPfPaddr(fwd_sent);
                l2_cand_reqs[i].source = (l2_arr_[i].source == L1_HW_PREFETCH_STRIDE) ? MEM_REQ_SRC_PF_L2_STRIDE :
                                         (l2_arr_[i].source == L1_HW_PREFETCH_STREAM) ? MEM_REQ_SRC_PF_L2_STREAM :
                                                                                        MEM_REQ_SRC_PF_L2_UNKNOWN;
            }
        }
        bool l2_arb_v = false;
        uint8_t l2_arb_ch = 0;
        uint16_t l2_arb_oh = 0;
        l2_pf_arb_.evalComb(l2_arb_valids, l2_req_ready, l2_arb_v, l2_arb_ch, l2_arb_oh);

        s1_l2_pf_v_next_ = l2_arb_v;
        if (l2_arb_v) {
            s1_l2_pf_b_next_      = l2_cand_reqs[l2_arb_ch];
            s1_l2_chosen_oh_next_ = l2_arb_oh;
            s1_l2_cand_oh_next_   = static_cast<uint16_t>(1U << ((l2_cand_reqs[l2_arb_ch].addr >> 6) & 0xFULL));
        }
        for (size_t i = 0; i < N; ++i) {
            bool ev = s1_l2_alloc && (s1_l2_idx_ == i);
            if (s1_l2_pf_fire && ((s1_l2_chosen_oh_ >> i) & 1U) && !ev) {
                l2_arr_next_[i].sent_vec |= s1_l2_cand_oh_;
            }
        }

        if (flush_d1_) {
            l1_val_next_.fill(false);
            l2_val_next_.fill(false);
        }
    }

    void posedge() {
        l1_arr_ = l1_arr_next_; l2_arr_ = l2_arr_next_;
        l1_val_ = l1_val_next_; l2_val_ = l2_val_next_;
        l1_sent_all_prev_ = l1_sent_all_prev_next_;
        l2_sent_all_prev_ = l2_sent_all_prev_next_;
        l1_repl_.posedge(); l2_repl_.posedge();
        l1_tlb_arb_.posedge(); l2_tlb_arb_.posedge(); tlb_arb_.posedge();
        l1_pf_arb_.posedge(); l2_pf_arb_.posedge();
        s1_l1_v_ = s1_l1_v_next_; s1_l1_rhash_ = s1_l1_rhash_next_;
        s1_l1_hit_ = s1_l1_hit_next_; s1_l1_idx_ = s1_l1_idx_next_; s1_l1_req_ = s1_l1_req_next_;
        s1_l2_v_ = s1_l2_v_next_; s1_l2_rhash_ = s1_l2_rhash_next_;
        s1_l2_hit_ = s1_l2_hit_next_; s1_l2_idx_ = s1_l2_idx_next_; s1_l2_req_ = s1_l2_req_next_;
        s1_tlb_fire_vec_ = s1_tlb_fire_vec_next_;
        s2_tlb_fire_vec_ = s2_tlb_fire_vec_next_;
        s3_tlb_fire_vec_ = s3_tlb_fire_vec_next_;
        s1_tlb_req_v_ = s1_tlb_req_v_next_; s1_tlb_req_va_ = s1_tlb_req_va_next_;
        s1_tlb_req_idx_ = s1_tlb_req_idx_next_; s2_tlb_upd_idx_ = s2_tlb_upd_idx_next_;
        s3_tlb_resp_v_ = s3_tlb_resp_v_next_; s3_tlb_resp_ = s3_tlb_resp_next_;
        s3_tlb_upd_idx_ = s3_tlb_upd_idx_next_; s3_tlb_evict_d1_ = s3_tlb_evict_d1_next_;
        s1_pf_v_ = s1_pf_v_next_; s1_pf_b_ = s1_pf_b_next_;
        s1_l1_chosen_oh_ = s1_l1_chosen_oh_next_; s1_l1_cand_oh_ = s1_l1_cand_oh_next_;
        s1_l2_pf_v_ = s1_l2_pf_v_next_; s1_l2_pf_b_ = s1_l2_pf_b_next_;
        s1_l2_chosen_oh_ = s1_l2_chosen_oh_next_; s1_l2_cand_oh_ = s1_l2_cand_oh_next_;
        flush_d1_ = flush_d1_next_;
    }
};

} // namespace pf_detail

// ============================================================================
// SMSPrefetcher (SMSPrefetcher.scala:265-1267)
// ============================================================================
struct SMSAgtEntry {
    uint8_t  pht_index               = 0; // 5b
    uint16_t pht_tag                 = 0; // 13b
    uint16_t region_bits             = 0; // 16b
    uint16_t region_bit_single       = 0; // 16b
    uint16_t region_tag              = 0; // 11b
    uint8_t  region_offset           = 0; // 4b
    uint8_t  access_cnt              = 0; // 4b (saturates at 15)
    bool     decr_mode               = false;
    bool     single_update           = false;
    bool     has_been_signal_updated = false;
};

struct SMSPhtLookup {
    uint8_t  pht_index         = 0;
    uint16_t pht_tag           = 0;
    uint64_t region_paddr      = 0; // 40b (paddr >> 10)
    uint64_t region_vaddr      = 0; // 40b (vaddr >> 10)
    uint8_t  region_offset     = 0; // 4b
    uint16_t region_bit_single = 0; // 16b
};

struct SMSPfGenReq {
    bool     valid       = false;
    uint16_t region_tag  = 0; // 11b
    uint64_t region_addr = 0; // 40b
    uint16_t region_bits = 0; // 16b
    bool     paddr_valid = false;
    bool     decr_mode   = false;
    uint8_t  alias_bits  = 0; // 2b
};

class SMSActiveGenTableHw {
    static constexpr size_t N = 16;

public:
    struct LookupIn {
        bool     valid                 = false;
        uint16_t region_tag            = 0;
        uint16_t region_p1_tag         = 0;
        uint16_t region_m1_tag         = 0;
        uint8_t  region_offset         = 0;
        uint8_t  pht_index             = 0;
        uint16_t pht_tag               = 0;
        bool     allow_cross_region_p1 = false;
        bool     allow_cross_region_m1 = false;
        uint64_t region_paddr          = 0;
        uint64_t region_vaddr          = 0;
    };

private:
    std::array<SMSAgtEntry, N> entries_{}, entries_next_{};
    std::array<bool, N>        valids_{}, valids_next_{};
    MemPseudoLRU<N>            repl_{};

    bool     prev_lookup_v_ = false, prev_lookup_v_next_ = false;
    LookupIn prev_lookup_{},         prev_lookup_next_{};

    // S1 registers
    bool        s1_update_ = false, s1_update_next_ = false;
    uint16_t    s1_update_mask_ = 0, s1_update_mask_next_ = 0;
    SMSAgtEntry s1_agt_entry_{},     s1_agt_entry_next_{};
    bool        s1_cross_match_ = false, s1_cross_match_next_ = false;
    bool        s1_alloc_ = false,  s1_alloc_next_ = false;
    bool        s1_do_dcache_evict_ = false, s1_do_dcache_evict_next_ = false;
    uint16_t    s1_replace_mask_ = 0, s1_replace_mask_next_ = 0;
    uint16_t    s1_dcache_ev_mask_ = 0, s1_dcache_ev_mask_next_ = 0;
    uint16_t    s1_pf_match_vec_ = 0, s1_pf_match_vec_next_ = 0;
    uint64_t    s1_region_pa_ = 0,    s1_region_pa_next_ = 0;
    uint64_t    s1_region_va_ = 0,    s1_region_va_next_ = 0;
    uint8_t     s1_region_off_ = 0,   s1_region_off_next_ = 0;
    uint16_t    s1_bit_single_ = 0,   s1_bit_single_next_ = 0;

    // S2 registers
    SMSAgtEntry  s2_evict_entry_{}, s2_evict_entry_next_{};
    bool         s2_evict_v_ = false, s2_evict_v_next_ = false;
    bool         s2_update_ = false,  s2_update_next_ = false;
    bool         s2_real_upd_ = false, s2_real_upd_next_ = false;
    bool         s2_pht_lkp_v_ = false, s2_pht_lkp_v_next_ = false;
    SMSPhtLookup s2_pht_lkp_{},         s2_pht_lkp_next_{};

public:
    void reset() {
        entries_ = {}; entries_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        repl_.reset();
        prev_lookup_v_ = prev_lookup_v_next_ = false; prev_lookup_ = prev_lookup_next_ = {};
        s1_update_ = s1_update_next_ = false; s1_update_mask_ = s1_update_mask_next_ = 0;
        s1_agt_entry_ = s1_agt_entry_next_ = {}; s1_cross_match_ = s1_cross_match_next_ = false;
        s1_alloc_ = s1_alloc_next_ = false; s1_do_dcache_evict_ = s1_do_dcache_evict_next_ = false;
        s1_replace_mask_ = s1_replace_mask_next_ = 0; s1_dcache_ev_mask_ = s1_dcache_ev_mask_next_ = 0;
        s1_pf_match_vec_ = s1_pf_match_vec_next_ = 0;
        s1_region_pa_ = s1_region_pa_next_ = 0; s1_region_va_ = s1_region_va_next_ = 0;
        s1_region_off_ = s1_region_off_next_ = 0; s1_bit_single_ = s1_bit_single_next_ = 0;
        s2_evict_entry_ = s2_evict_entry_next_ = {}; s2_evict_v_ = s2_evict_v_next_ = false;
        s2_update_ = s2_update_next_ = false; s2_real_upd_ = s2_real_upd_next_ = false;
        s2_pht_lkp_v_ = s2_pht_lkp_v_next_ = false; s2_pht_lkp_ = s2_pht_lkp_next_ = {};
    }

    void evalComb(bool agt_en, uint8_t act_threshold, uint8_t act_stride,
                  const LookupIn &s0_in,
                  bool dcache_evict_valid, uint64_t dcache_evict_vaddr,
                  bool &s2_pht_lookup_valid, SMSPhtLookup &s2_pht_lookup_bits,
                  bool &s2_evict_valid, SMSAgtEntry &s2_evict_bits) {
        entries_next_ = entries_;
        valids_next_  = valids_;
        prev_lookup_next_ = prev_lookup_;
        s1_update_mask_next_ = s1_update_mask_; s1_agt_entry_next_ = s1_agt_entry_;
        s1_cross_match_next_ = s1_cross_match_; s1_replace_mask_next_ = s1_replace_mask_;
        s1_dcache_ev_mask_next_ = s1_dcache_ev_mask_;
        s1_pf_match_vec_next_ = s1_pf_match_vec_;
        s1_region_pa_next_ = s1_region_pa_; s1_region_va_next_ = s1_region_va_;
        s1_region_off_next_ = s1_region_off_; s1_bit_single_next_ = s1_bit_single_;
        s2_evict_entry_next_ = s2_evict_entry_; s2_pht_lkp_next_ = s2_pht_lkp_;

        // Drive S2 outputs from registered S2
        s2_evict_valid = s2_real_upd_ ? (s2_evict_v_ && (s2_evict_entry_.access_cnt > 1)) : s2_evict_v_;
        s2_evict_bits  = s2_evict_entry_;
        s2_evict_bits.single_update = s2_update_ && (!s2_real_upd_);
        s2_pht_lookup_valid = s2_pht_lkp_v_;
        s2_pht_lookup_bits  = s2_pht_lkp_;

        // S1 evaluation & table update
        const uint16_t s1_eff_repl_mask = s1_do_dcache_evict_ ? s1_dcache_ev_mask_ : s1_replace_mask_;
        const bool     s1_alloc_or_dcev = s1_alloc_ || s1_do_dcache_evict_;
        const uint16_t s1_repl_mask_w   = s1_alloc_or_dcev ? s1_eff_repl_mask : 0;
        SMSAgtEntry s1_evict_ent{};
        bool        s1_evict_val = false;
        SMSAgtEntry s1_upd_ent{};
        for (size_t i = 0; i < N; ++i) {
            if ((s1_eff_repl_mask >> i) & 1U) {
                s1_evict_ent = entries_[i];
                s1_evict_val = valids_[i];
            }
            if ((s1_update_mask_ >> i) & 1U) {
                s1_upd_ent = entries_[i];
            }
        }
        for (size_t i = 0; i < N; ++i) {
            const bool alloc  = s1_alloc_ && ((s1_eff_repl_mask >> i) & 1U);
            const bool update = s1_update_ && ((s1_update_mask_ >> i) & 1U);
            if (alloc) {
                valids_next_[i]  = true;
                entries_next_[i] = s1_agt_entry_;
            } else if (update) {
                auto &e = entries_next_[i];
                bool new_bit = ((s1_agt_entry_.region_bits & static_cast<uint16_t>(~entries_[i].region_bits)) != 0);
                e.region_bits = static_cast<uint16_t>(entries_[i].region_bits | s1_agt_entry_.region_bits);
                if (entries_[i].access_cnt < 15 && new_bit) {
                    e.access_cnt = static_cast<uint8_t>(entries_[i].access_cnt + 1U);
                }
                e.region_bit_single       = s1_agt_entry_.region_bit_single;
                e.has_been_signal_updated = entries_[i].has_been_signal_updated ||
                                            (!(s1_alloc_or_dcev && s1_evict_val) && s1_update_);
            }
        }

        bool s1_hited_decr = false;
        uint8_t s1_pf_acc_cnt = 0;
        for (size_t i = 0; i < N; ++i) {
            if ((s1_update_mask_ >> i) & 1U) s1_hited_decr |= entries_[i].decr_mode;
            if ((s1_pf_match_vec_ >> i) & 1U) s1_pf_acc_cnt |= entries_[i].access_cnt;
        }
        const bool s1_pf_decr = s1_update_ ? s1_hited_decr : s1_agt_entry_.decr_mode;
        // Cat(0.U(1.W), s1_region_vaddr(10, 0), s1_region_offset(3, 0)) -> 16-bit value
        const uint32_t base15 = static_cast<uint32_t>(((s1_region_va_ & 0x7FFULL) << 4) | (s1_region_off_ & 0xFU));
        const uint32_t v_inc  = (base15 + act_stride) & 0xFFFFU;
        const uint32_t v_dec  = (base15 - act_stride) & 0xFFFFU;
        const bool inc_lim    = ((v_inc >> 15) & 1U) != 0;
        const bool dec_lim    = ((v_dec >> 15) & 1U) != 0;
        const bool in_act_pg  = (s1_pf_acc_cnt > act_threshold);
        const bool s1_pf_gen_valid = prev_lookup_v_ && ((s1_alloc_ && s1_cross_match_) || s1_update_) &&
                                     (s1_pf_decr ? (!dec_lim) : (!inc_lim)) && in_act_pg && agt_en;

        const bool s1_pht_lkp_v = (!s1_pf_gen_valid) && prev_lookup_v_;
        s2_pht_lkp_v_next_ = s1_pht_lkp_v;
        if (s1_pht_lkp_v) {
            s2_pht_lkp_next_.pht_index         = s1_agt_entry_.pht_index;
            s2_pht_lkp_next_.pht_tag           = s1_agt_entry_.pht_tag;
            s2_pht_lkp_next_.region_vaddr      = s1_region_va_;
            s2_pht_lkp_next_.region_paddr      = s1_region_pa_;
            s2_pht_lkp_next_.region_offset     = s1_region_off_;
            s2_pht_lkp_next_.region_bit_single = s1_bit_single_;
        }

        const bool s1_real_ev = s1_alloc_or_dcev && s1_evict_val;
        s2_evict_v_next_   = s1_real_ev || s1_update_;
        s2_update_next_    = s1_update_;
        s2_real_upd_next_  = s1_real_ev;
        if (s1_alloc_or_dcev || s1_update_) {
            s2_evict_entry_next_ = s1_real_ev ? s1_evict_ent : s1_upd_ent;
        }

        // S0 lookup
        uint16_t m_oh = 0, p1_oh = 0, m1_oh = 0;
        for (size_t i = 0; i < N; ++i) {
            if (!valids_[i]) continue;
            if (entries_[i].region_tag == s0_in.region_tag)    m_oh  |= static_cast<uint16_t>(1U << i);
            if (entries_[i].region_tag == s0_in.region_p1_tag) p1_oh |= static_cast<uint16_t>(1U << i);
            if (entries_[i].region_tag == s0_in.region_m1_tag) m1_oh |= static_cast<uint16_t>(1U << i);
        }
        const bool any_m  = (m_oh != 0);
        const bool any_p1 = (p1_oh != 0) && s0_in.allow_cross_region_p1;
        const bool any_m1 = (m1_oh != 0) && s0_in.allow_cross_region_m1;
        const bool s0_match_prev = prev_lookup_v_ && (s0_in.region_tag == prev_lookup_.region_tag);

        const uint8_t  s0_repl_way  = static_cast<uint8_t>(repl_.way());
        const uint16_t s0_repl_mask = static_cast<uint16_t>(1U << s0_repl_way);
        const bool s0_upd_conflict  = ((m_oh & s1_repl_mask_w) != 0);
        const bool s0_alloc         = s0_in.valid && !any_m && !s0_match_prev;
        const bool s0_update        = s0_in.valid && any_m && !s0_upd_conflict;

        if (s0_update || s0_alloc) {
            uint8_t acc_way = s0_update ? static_cast<uint8_t>(std::countr_zero(m_oh)) : s0_repl_way;
            repl_.evalCombSingle(true, acc_way);
        } else {
            repl_.evalCombSingle(false, 0);
        }

        prev_lookup_v_next_ = s0_in.valid;
        if (s0_in.valid) prev_lookup_next_ = s0_in;

        const uint16_t ev_tag = pf_detail::smsRegionHashTag11((dcache_evict_vaddr & ((1ULL << 50) - 1ULL)) >> 10);
        uint16_t dc_ev_oh = 0;
        for (size_t i = 0; i < N; ++i) {
            if (valids_[i] && entries_[i].region_tag == ev_tag) dc_ev_oh |= static_cast<uint16_t>(1U << i);
        }
        const bool dc_ev_conflict = (dc_ev_oh & s1_repl_mask_w) != 0;
        const bool s0_do_dcache_evict = !s0_in.valid && !dc_ev_conflict && dcache_evict_valid && (dc_ev_oh != 0);
        s1_do_dcache_evict_next_ = s0_do_dcache_evict;
        if (s0_do_dcache_evict) s1_dcache_ev_mask_next_ = dc_ev_oh;

        s1_update_next_ = s0_update;
        s1_alloc_next_  = s0_alloc;
        if (s0_in.valid) {
            s1_update_mask_next_  = m_oh;
            s1_replace_mask_next_ = s0_repl_mask;
            s1_cross_match_next_  = any_m1 || any_p1;
            s1_pf_match_vec_next_ = any_m ? m_oh : (any_m1 ? m1_oh : p1_oh);
            s1_region_pa_next_    = s0_in.region_paddr;
            s1_region_va_next_    = s0_in.region_vaddr;
            s1_region_off_next_   = s0_in.region_offset;
            s1_bit_single_next_   = static_cast<uint16_t>(1U << s0_in.region_offset);

            SMSAgtEntry ae{};
            ae.pht_index               = s0_in.pht_index;
            ae.pht_tag                 = s0_in.pht_tag;
            ae.region_bits             = static_cast<uint16_t>(1U << s0_in.region_offset);
            ae.region_bit_single       = static_cast<uint16_t>(1U << s0_in.region_offset);
            ae.region_tag              = s0_in.region_tag;
            ae.region_offset           = s0_in.region_offset;
            ae.access_cnt              = 1;
            ae.decr_mode               = !any_m && !any_m1 && any_p1;
            ae.single_update           = s0_update;
            ae.has_been_signal_updated = false;
            s1_agt_entry_next_         = ae;
        }
    }

    void posedge() {
        entries_ = entries_next_; valids_ = valids_next_; repl_.posedge();
        prev_lookup_v_ = prev_lookup_v_next_; prev_lookup_ = prev_lookup_next_;
        s1_update_ = s1_update_next_; s1_update_mask_ = s1_update_mask_next_;
        s1_agt_entry_ = s1_agt_entry_next_; s1_cross_match_ = s1_cross_match_next_;
        s1_alloc_ = s1_alloc_next_; s1_do_dcache_evict_ = s1_do_dcache_evict_next_;
        s1_replace_mask_ = s1_replace_mask_next_; s1_dcache_ev_mask_ = s1_dcache_ev_mask_next_;
        s1_pf_match_vec_ = s1_pf_match_vec_next_;
        s1_region_pa_ = s1_region_pa_next_; s1_region_va_ = s1_region_va_next_;
        s1_region_off_ = s1_region_off_next_; s1_bit_single_ = s1_bit_single_next_;
        s2_evict_entry_ = s2_evict_entry_next_; s2_evict_v_ = s2_evict_v_next_;
        s2_update_ = s2_update_next_; s2_real_upd_ = s2_real_upd_next_;
        s2_pht_lkp_v_ = s2_pht_lkp_v_next_; s2_pht_lkp_ = s2_pht_lkp_next_;
    }
};

class SMSPatternHistoryTableHw {
    static constexpr size_t Sets     = 32;
    static constexpr size_t Ways     = 2;
    static constexpr size_t HistBins = 30; // 2 * (16 - 1)

    struct PhtEntry {
        std::array<uint8_t, HistBins> hist{}; // 2b each
        uint16_t tag       = 0;               // 13b
        bool     decr_mode = false;
    };

    std::array<std::array<PhtEntry, Sets>, Ways> ram_{}, ram_next_{};
    std::array<std::array<bool, Sets>, Ways>     valids_{}, valids_next_{};
    std::array<MemPseudoLRU<Ways>, Sets>         repl_{};
    pf_detail::OverrideableQueueHw<SMSPhtLookup, 4> lkp_q_{};
    pf_detail::OverrideableQueueHw<SMSAgtEntry, 4>  ev_q_{};

    // 1-cycle SRAM read data register (s1 -> s2)
    std::array<PhtEntry, Ways> s2_rdata_{}, s2_rdata_next_{};

    // S1 registers
    bool     s1_v_ = false, s1_v_next_ = false;
    uint8_t  s1_raddr_ = 0, s1_raddr_next_ = 0;
    uint16_t s1_tag_ = 0,   s1_tag_next_ = 0;
    uint8_t  s1_acc_cnt_ = 0, s1_acc_cnt_next_ = 0;
    uint16_t s1_rbits_ = 0, s1_rbits_next_ = 0;
    bool     s1_decr_ = false, s1_decr_next_ = false;
    uint64_t s1_rpa_ = 0,   s1_rpa_next_ = 0;
    uint64_t s1_rva_ = 0,   s1_rva_next_ = 0;
    uint8_t  s1_roff_ = 0,  s1_roff_next_ = 0;
    bool     s1_single_upd_ = false, s1_single_upd_next_ = false;
    bool     s1_has_been_su_ = false, s1_has_been_su_next_ = false;
    uint16_t s1_rbit_single_ = 0, s1_rbit_single_next_ = 0;
    bool     s1_evict_ = false, s1_evict_next_ = false;

    // S2 registers
    bool     s2_v_ = false, s2_v_next_ = false;
    uint32_t s2_upd_mask_ = 0, s2_upd_mask_next_ = 0;
    bool     s2_single_upd_ = false, s2_single_upd_next_ = false;
    bool     s2_has_been_su_ = false, s2_has_been_su_next_ = false;
    uint32_t s2_hbits_ = 0, s2_hbits_next_ = 0;
    uint32_t s2_hsingle_ = 0, s2_hsingle_next_ = 0;
    uint16_t s2_tag_ = 0,   s2_tag_next_ = 0;
    bool     s2_decr_ = false, s2_decr_next_ = false;
    uint64_t s2_rpa_ = 0,   s2_rpa_next_ = 0;
    uint64_t s2_rva_ = 0,   s2_rva_next_ = 0;
    uint8_t  s2_roff_ = 0,  s2_roff_next_ = 0;
    bool     s2_evict_ = false, s2_evict_next_ = false;
    std::array<bool, Ways> s2_pht_valids_{}, s2_pht_valids_next_{};
    uint8_t  s2_repl_way_ = 0, s2_repl_way_next_ = 0;
    uint8_t  s2_waddr_ = 0, s2_waddr_next_ = 0;
    uint8_t  s2_acc_cnt_ = 0, s2_acc_cnt_next_ = 0;

    // S3 registers
    bool     s3_v_ = false, s3_v_next_ = false;
    bool     s3_evict_ = false, s3_evict_next_ = false;
    std::array<uint8_t, HistBins> s3_hist_{}, s3_hist_next_{};
    uint32_t s3_hist_pf_gen_ = 0, s3_hist_pf_gen_next_ = 0;
    uint32_t s3_upd_mask_ = 0, s3_upd_mask_next_ = 0;
    uint8_t  s3_roff_ = 0, s3_roff_next_ = 0;
    bool     s3_decr_ = false, s3_decr_next_ = false;
    uint64_t s3_rpa_ = 0, s3_rpa_next_ = 0;
    uint64_t s3_rva_ = 0, s3_rva_next_ = 0;
    uint16_t s3_tag_ = 0, s3_tag_next_ = 0;
    std::array<bool, Ways> s3_hit_vec_{}, s3_hit_vec_next_{};
    uint8_t  s3_repl_way_ = 0, s3_repl_way_next_ = 0;
    uint8_t  s3_waddr_ = 0, s3_waddr_next_ = 0;

    // S4 registers
    bool        s4_cur_v_ = false,  s4_cur_v_next_ = false;
    SMSPfGenReq s4_cur_{},          s4_cur_next_{};
    bool        s4_incr_v_ = false, s4_incr_v_next_ = false;
    SMSPfGenReq s4_incr_{},         s4_incr_next_{};
    bool        s4_decr_v_ = false, s4_decr_v_next_ = false;
    SMSPfGenReq s4_decr_{},         s4_decr_next_{};

    static uint32_t packHistBits(uint16_t rbits, uint8_t off) noexcept {
        uint32_t hi15 = ((static_cast<uint32_t>(rbits >> 1) & 0x7FFFU) >> off) & 0x7FFFU;
        uint32_t lo15 = (((static_cast<uint32_t>(rbits & 0x7FFFU) << 15)) >> off) & 0x7FFFU;
        return (hi15 << 15) | lo15;
    }

public:
    void reset() {
        ram_ = {}; ram_next_ = {};
        for (size_t w = 0; w < Ways; ++w) { valids_[w].fill(false); valids_next_[w].fill(false); }
        for (auto &r : repl_) r.reset();
        lkp_q_.reset(); ev_q_.reset();
        s2_rdata_ = {}; s2_rdata_next_ = {};
        s1_v_ = s1_v_next_ = false; s1_raddr_ = s1_raddr_next_ = 0; s1_tag_ = s1_tag_next_ = 0;
        s1_acc_cnt_ = s1_acc_cnt_next_ = 0; s1_rbits_ = s1_rbits_next_ = 0; s1_decr_ = s1_decr_next_ = false;
        s1_rpa_ = s1_rpa_next_ = 0; s1_rva_ = s1_rva_next_ = 0; s1_roff_ = s1_roff_next_ = 0;
        s1_single_upd_ = s1_single_upd_next_ = false; s1_has_been_su_ = s1_has_been_su_next_ = false;
        s1_rbit_single_ = s1_rbit_single_next_ = 0; s1_evict_ = s1_evict_next_ = false;
        s2_v_ = s2_v_next_ = false; s2_upd_mask_ = s2_upd_mask_next_ = 0;
        s2_single_upd_ = s2_single_upd_next_ = false; s2_has_been_su_ = s2_has_been_su_next_ = false;
        s2_hbits_ = s2_hbits_next_ = 0; s2_hsingle_ = s2_hsingle_next_ = 0;
        s2_tag_ = s2_tag_next_ = 0; s2_decr_ = s2_decr_next_ = false;
        s2_rpa_ = s2_rpa_next_ = 0; s2_rva_ = s2_rva_next_ = 0; s2_roff_ = s2_roff_next_ = 0;
        s2_evict_ = s2_evict_next_ = false; s2_pht_valids_ = s2_pht_valids_next_ = {};
        s2_repl_way_ = s2_repl_way_next_ = 0; s2_waddr_ = s2_waddr_next_ = 0; s2_acc_cnt_ = s2_acc_cnt_next_ = 0;
        s3_v_ = s3_v_next_ = false; s3_evict_ = s3_evict_next_ = false;
        s3_hist_ = s3_hist_next_ = {}; s3_hist_pf_gen_ = s3_hist_pf_gen_next_ = 0;
        s3_upd_mask_ = s3_upd_mask_next_ = 0; s3_roff_ = s3_roff_next_ = 0; s3_decr_ = s3_decr_next_ = false;
        s3_rpa_ = s3_rpa_next_ = 0; s3_rva_ = s3_rva_next_ = 0; s3_tag_ = s3_tag_next_ = 0;
        s3_hit_vec_ = s3_hit_vec_next_ = {}; s3_repl_way_ = s3_repl_way_next_ = 0; s3_waddr_ = s3_waddr_next_ = 0;
        s4_cur_v_ = s4_cur_v_next_ = false; s4_cur_ = s4_cur_next_ = {};
        s4_incr_v_ = s4_incr_v_next_ = false; s4_incr_ = s4_incr_next_ = {};
        s4_decr_v_ = s4_decr_v_next_ = false; s4_decr_ = s4_decr_next_ = {};
    }

    void evalComb(bool lkp_in_v, const SMSPhtLookup &lkp_in_b,
                  bool ev_in_v, const SMSAgtEntry &ev_in_b,
                  SMSPfGenReq &pf_gen_out) {
        ram_next_      = ram_;
        valids_next_   = valids_;
        s2_rdata_next_ = s2_rdata_;
        s1_raddr_next_ = s1_raddr_; s1_tag_next_ = s1_tag_; s1_acc_cnt_next_ = s1_acc_cnt_;
        s1_rbits_next_ = s1_rbits_; s1_decr_next_ = s1_decr_; s1_rpa_next_ = s1_rpa_; s1_rva_next_ = s1_rva_;
        s1_roff_next_ = s1_roff_; s1_single_upd_next_ = s1_single_upd_; s1_has_been_su_next_ = s1_has_been_su_;
        s1_rbit_single_next_ = s1_rbit_single_; s1_evict_next_ = s1_evict_;
        s2_upd_mask_next_ = s2_upd_mask_; s2_single_upd_next_ = s2_single_upd_; s2_has_been_su_next_ = s2_has_been_su_;
        s2_hbits_next_ = s2_hbits_; s2_hsingle_next_ = s2_hsingle_; s2_tag_next_ = s2_tag_; s2_decr_next_ = s2_decr_;
        s2_rpa_next_ = s2_rpa_; s2_rva_next_ = s2_rva_; s2_roff_next_ = s2_roff_;
        s2_evict_next_ = s2_evict_; s2_pht_valids_next_ = s2_pht_valids_;
        s2_repl_way_next_ = s2_repl_way_; s2_waddr_next_ = s2_waddr_; s2_acc_cnt_next_ = s2_acc_cnt_;
        s3_evict_next_ = s3_evict_; s3_hist_next_ = s3_hist_; s3_hist_pf_gen_next_ = s3_hist_pf_gen_;
        s3_upd_mask_next_ = s3_upd_mask_; s3_roff_next_ = s3_roff_; s3_decr_next_ = s3_decr_;
        s3_rpa_next_ = s3_rpa_; s3_rva_next_ = s3_rva_; s3_tag_next_ = s3_tag_;
        s3_hit_vec_next_ = s3_hit_vec_; s3_repl_way_next_ = s3_repl_way_; s3_waddr_next_ = s3_waddr_;
        s4_cur_next_ = s4_cur_; s4_incr_next_ = s4_incr_; s4_decr_next_ = s4_decr_;

        // S4 Arbiter(3) output: cur(0) > incr(1) > decr(2), out.ready = true
        pf_gen_out = {};
        const bool in1_rdy = !s4_cur_v_;
        const bool in2_rdy = !s4_cur_v_ && !s4_incr_v_;
        if (s4_cur_v_)       { pf_gen_out = s4_cur_;  pf_gen_out.valid = true; }
        else if (s4_incr_v_) { pf_gen_out = s4_incr_; pf_gen_out.valid = true; }
        else if (s4_decr_v_) { pf_gen_out = s4_decr_; pf_gen_out.valid = true; }

        // S3: RAM write & pf_gen -> S4
        const bool s3_ram_en = s3_v_ && s3_evict_;
        const bool s3_hit    = s3_hit_vec_[0] || s3_hit_vec_[1];
        const uint8_t s3_hit_way = s3_hit_vec_[1] ? 1 : 0;
        for (size_t s = 0; s < Sets; ++s) {
            if (s3_v_ && s3_waddr_ == s) {
                if (s3_hit)      repl_[s].evalCombSingle(true, s3_hit_way);
                else if (s3_evict_) repl_[s].evalCombSingle(true, s3_repl_way_);
                else             repl_[s].evalCombSingle(false, 0);
            } else {
                repl_[s].evalCombSingle(false, 0);
            }
        }
        if (s3_ram_en) {
            PhtEntry wd{s3_hist_, s3_tag_, s3_decr_};
            uint8_t wmask = s3_hit ? static_cast<uint8_t>((s3_hit_vec_[0] ? 1U : 0U) | (s3_hit_vec_[1] ? 2U : 0U))
                                   : static_cast<uint8_t>(1U << (s3_repl_way_ & 1U));
            for (size_t w = 0; w < Ways; ++w) {
                if ((wmask >> w) & 1U) ram_next_[w][s3_waddr_] = wd;
            }
            if (!s3_hit) {
                valids_next_[s3_repl_way_ & 1U][s3_waddr_] = true;
            }
        }

        const uint32_t s3_hi = (s3_hist_pf_gen_ >> 15) & 0x7FFFU;
        const uint32_t s3_lo = s3_hist_pf_gen_ & 0x7FFFU;
        const uint32_t s3_hi_sh = (s3_hi << s3_roff_) & 0x3FFFFFFFU;
        const uint32_t s3_lo_sh = (s3_lo << s3_roff_) & 0x3FFFFFFFU;
        const uint16_t s3_cur_bits  = static_cast<uint16_t>((((s3_hi_sh & 0x7FFFU) << 1) | ((s3_lo_sh >> 15) & 0x7FFFU)) & 0xFFFFU);
        const uint16_t s3_incr_bits = static_cast<uint16_t>((s3_hi_sh >> 15) & 0x7FFFU);
        const uint16_t s3_decr_bits = static_cast<uint16_t>(((s3_lo_sh & 0x7FFFU) << 1) & 0xFFFFU);
        const bool s3_pf_v   = s3_v_ && s3_hit && !s3_evict_;
        const bool s3_cur_v  = s3_pf_v && ((s3_hist_pf_gen_ & s3_upd_mask_) != 0);
        const bool s3_incr_v = s3_pf_v && ((s3_hi & (~(s3_upd_mask_ >> 15) & 0x7FFFU)) != 0);
        const bool s3_decr_v = s3_pf_v && ((s3_lo & (~(s3_upd_mask_ & 0x7FFFU) & 0x7FFFU)) != 0);

        const uint64_t incr_va = (s3_rva_ + 1ULL) & ((1ULL << 40) - 1ULL);
        const uint64_t decr_va = (s3_rva_ - 1ULL) & ((1ULL << 40) - 1ULL);
        const bool incr_xpage  = (((incr_va >> 2) & 1ULL) != ((s3_rva_ >> 2) & 1ULL));
        const bool decr_xpage  = (((decr_va >> 2) & 1ULL) != ((s3_rva_ >> 2) & 1ULL));
        const uint64_t incr_pa = (s3_rpa_ & ~0x3ULL) | (incr_va & 0x3ULL);
        const uint64_t decr_pa = (s3_rpa_ & ~0x3ULL) | (decr_va & 0x3ULL);

        s4_cur_v_next_ = s3_cur_v;
        if (s3_cur_v) {
            s4_cur_next_ = SMSPfGenReq{true, pf_detail::smsRegionHashTag11(s3_rva_), s3_rpa_,
                                       s3_cur_bits, true, false, pf_detail::smsAliasBits(s3_rva_)};
        }
        s4_incr_v_next_ = s3_incr_v || (!in1_rdy && s4_incr_v_);
        if (s3_incr_v) {
            s4_incr_next_ = SMSPfGenReq{true, pf_detail::smsRegionHashTag11(incr_va),
                                        incr_xpage ? incr_va : incr_pa,
                                        s3_incr_bits, !incr_xpage, false, pf_detail::smsAliasBits(incr_va)};
        }
        s4_decr_v_next_ = s3_decr_v || (!in2_rdy && s4_decr_v_);
        if (s3_decr_v) {
            s4_decr_next_ = SMSPfGenReq{true, pf_detail::smsRegionHashTag11(decr_va),
                                        decr_xpage ? decr_va : decr_pa,
                                        s3_decr_bits, !decr_xpage, true, pf_detail::smsAliasBits(decr_va)};
        }

        // S2 -> S3
        std::array<bool, Ways> s2_hit_vec{};
        for (size_t w = 0; w < Ways; ++w) {
            s2_hit_vec[w] = s2_pht_valids_[w] && (s2_rdata_[w].tag == s2_tag_);
        }
        const bool s2_hit = s2_hit_vec[0] || s2_hit_vec[1];
        const bool sig_upd_write = (!s2_single_upd_) ? true : (s2_hit || (s2_single_upd_ && (s2_acc_cnt_ > 4)));

        uint32_t pf_gen_mask = 0;
        std::array<uint8_t, HistBins> merged_hist{};
        for (size_t w = 0; w < Ways; ++w) {
            if (!s2_hit_vec[w]) continue;
            for (size_t b = 0; b < HistBins; ++b) {
                if ((s2_rdata_[w].hist[b] >> 1) & 1U) pf_gen_mask |= (1U << b);
            }
        }
        if (s2_hit) {
            for (size_t w = 0; w < Ways; ++w) {
                if (!s2_hit_vec[w]) continue;
                for (size_t b = 0; b < HistBins; ++b) {
                    uint8_t h = s2_rdata_[w].hist[b];
                    bool do_u = ((s2_upd_mask_ >> b) & 1U) != 0;
                    uint8_t hu = h;
                    if (!s2_single_upd_) {
                        bool hb = ((s2_hbits_ >> b) & 1U) != 0;
                        if (s2_has_been_su_) {
                            hu = hb ? h : ((h == 0) ? 0 : static_cast<uint8_t>(h - 1U));
                        } else {
                            hu = hb ? ((h == 3) ? 3 : static_cast<uint8_t>(h + 1U))
                                    : ((h == 0) ? 0 : static_cast<uint8_t>(h - 1U));
                        }
                    } else {
                        bool sb = ((s2_hsingle_ >> b) & 1U) != 0;
                        if (sb) {
                            hu = (h == 3) ? 3 : ((h == 0) ? 2 : static_cast<uint8_t>(h + 1U));
                        }
                    }
                    merged_hist[b] |= (do_u ? hu : h);
                }
            }
        } else {
            uint32_t src_bits = s2_single_upd_ ? s2_hsingle_ : s2_hbits_;
            for (size_t b = 0; b < HistBins; ++b) {
                merged_hist[b] = static_cast<uint8_t>((src_bits >> b) & 1U);
            }
        }

        s3_v_next_ = s2_v_ && sig_upd_write;
        if (s2_v_) {
            s3_evict_next_       = s2_evict_;
            s3_hist_next_        = merged_hist;
            s3_hist_pf_gen_next_ = pf_gen_mask;
            s3_upd_mask_next_    = s2_upd_mask_;
            s3_roff_next_        = s2_roff_;
            s3_decr_next_        = s2_decr_;
            s3_rpa_next_         = s2_rpa_;
            s3_rva_next_         = s2_rva_;
            s3_tag_next_         = s2_tag_;
            s3_hit_vec_next_     = s2_hit_vec;
            s3_repl_way_next_    = s2_repl_way_;
            s3_waddr_next_       = s2_waddr_;
        }

        // S1 -> S2 (s1_wait blocks S1 if S2 evict same set or S3 RAM write active)
        const bool s1_wait = (s2_v_ && s2_evict_ && (s2_waddr_ == s1_raddr_)) || s3_ram_en;
        if (s1_v_ && !s3_ram_en) {
            s2_rdata_next_[0] = ram_[0][s1_raddr_];
            s2_rdata_next_[1] = ram_[1][s1_raddr_];
        }
        s2_v_next_ = s1_v_ && !s1_wait;
        if (s1_v_ && !s1_wait) {
            s2_upd_mask_next_    = static_cast<uint32_t>((0x7FFFULL << 15) >> s1_roff_) & 0x3FFFFFFFU;
            s2_single_upd_next_  = s1_single_upd_;
            s2_has_been_su_next_ = s1_has_been_su_;
            s2_hbits_next_       = packHistBits(s1_rbits_, s1_roff_);
            s2_hsingle_next_     = packHistBits(s1_rbit_single_, s1_roff_);
            s2_tag_next_         = s1_tag_;
            s2_decr_next_        = s1_decr_;
            s2_rpa_next_         = s1_rpa_;
            s2_rva_next_         = s1_rva_;
            s2_roff_next_        = s1_roff_;
            s2_evict_next_       = s1_evict_;
            s2_pht_valids_next_  = {valids_[0][s1_raddr_], valids_[1][s1_raddr_]};
            s2_repl_way_next_    = static_cast<uint8_t>(repl_[s1_raddr_].way());
            s2_waddr_next_       = s1_raddr_;
            s2_acc_cnt_next_     = s1_acc_cnt_;
        }

        // S0: dequeue ev_q_ (higher prio) or lkp_q_
        bool lkp_v = false, ev_v = false;
        SMSPhtLookup lkp_b{};
        SMSAgtEntry  ev_b{};
        lkp_q_.peekOut(lkp_v, lkp_b);
        ev_q_.peekOut(ev_v, ev_b);

        const bool ev_rdy  = !s1_v_ || !s1_wait;
        const bool lkp_rdy = ev_rdy && !ev_v;
        ev_q_.evalComb(ev_in_v, ev_in_b, ev_rdy);
        lkp_q_.evalComb(lkp_in_v, lkp_in_b, lkp_rdy);

        const bool s0_v      = lkp_v || ev_v;
        const bool s1_reg_en = s0_v && (!s1_wait || !s1_v_);
        s1_v_next_ = (s1_v_ && s1_wait) ? true : s0_v;
        if (s1_reg_en) {
            s1_raddr_next_       = (ev_v ? ev_b.pht_index : lkp_b.pht_index) & 0x1FU;
            s1_tag_next_         = ev_v ? ev_b.pht_tag : lkp_b.pht_tag;
            s1_roff_next_        = ev_v ? ev_b.region_offset : lkp_b.region_offset;
            s1_rpa_next_         = lkp_b.region_paddr;
            s1_rva_next_         = lkp_b.region_vaddr;
            s1_rbits_next_       = ev_b.region_bits;
            s1_decr_next_        = ev_b.decr_mode;
            s1_evict_next_       = ev_v;
            s1_acc_cnt_next_     = ev_b.access_cnt;
            s1_single_upd_next_  = ev_b.single_update;
            s1_has_been_su_next_ = ev_b.has_been_signal_updated;
            s1_rbit_single_next_ = ev_b.region_bit_single;
        }
    }

    void posedge() {
        ram_ = ram_next_; valids_ = valids_next_;
        for (auto &r : repl_) r.posedge();
        lkp_q_.posedge(); ev_q_.posedge();
        s2_rdata_ = s2_rdata_next_;
        s1_v_ = s1_v_next_; s1_raddr_ = s1_raddr_next_; s1_tag_ = s1_tag_next_;
        s1_acc_cnt_ = s1_acc_cnt_next_; s1_rbits_ = s1_rbits_next_; s1_decr_ = s1_decr_next_;
        s1_rpa_ = s1_rpa_next_; s1_rva_ = s1_rva_next_; s1_roff_ = s1_roff_next_;
        s1_single_upd_ = s1_single_upd_next_; s1_has_been_su_ = s1_has_been_su_next_;
        s1_rbit_single_ = s1_rbit_single_next_; s1_evict_ = s1_evict_next_;
        s2_v_ = s2_v_next_; s2_upd_mask_ = s2_upd_mask_next_;
        s2_single_upd_ = s2_single_upd_next_; s2_has_been_su_ = s2_has_been_su_next_;
        s2_hbits_ = s2_hbits_next_; s2_hsingle_ = s2_hsingle_next_;
        s2_tag_ = s2_tag_next_; s2_decr_ = s2_decr_next_;
        s2_rpa_ = s2_rpa_next_; s2_rva_ = s2_rva_next_; s2_roff_ = s2_roff_next_;
        s2_evict_ = s2_evict_next_; s2_pht_valids_ = s2_pht_valids_next_;
        s2_repl_way_ = s2_repl_way_next_; s2_waddr_ = s2_waddr_next_; s2_acc_cnt_ = s2_acc_cnt_next_;
        s3_v_ = s3_v_next_; s3_evict_ = s3_evict_next_;
        s3_hist_ = s3_hist_next_; s3_hist_pf_gen_ = s3_hist_pf_gen_next_;
        s3_upd_mask_ = s3_upd_mask_next_; s3_roff_ = s3_roff_next_; s3_decr_ = s3_decr_next_;
        s3_rpa_ = s3_rpa_next_; s3_rva_ = s3_rva_next_; s3_tag_ = s3_tag_next_;
        s3_hit_vec_ = s3_hit_vec_next_; s3_repl_way_ = s3_repl_way_next_; s3_waddr_ = s3_waddr_next_;
        s4_cur_v_ = s4_cur_v_next_; s4_cur_ = s4_cur_next_;
        s4_incr_v_ = s4_incr_v_next_; s4_incr_ = s4_incr_next_;
        s4_decr_v_ = s4_decr_v_next_; s4_decr_ = s4_decr_next_;
    }
};

class SMSPrefetchFilterHw {
    static constexpr size_t N = 16;

    struct Entry {
        uint16_t region_tag  = 0;
        uint64_t region_addr = 0;
        uint16_t region_bits = 0;
        uint16_t filter_bits = 0;
        uint8_t  alias_bits  = 0;
        bool     paddr_valid = false;
        bool     decr_mode   = false;
    };

    std::array<Entry, N> entries_{}, entries_next_{};
    std::array<bool, N>  valids_{}, valids_next_{};
    MemPseudoLRU<N>      repl_{};
    pf_detail::TwoLevelRRArbiter16 tlb_arb_{}, pf_arb_{};

    bool        prev_v_ = false, prev_v_next_ = false;
    SMSPfGenReq prev_req_{},     prev_req_next_{};

    bool        s1_v_ = false,   s1_v_next_ = false;
    bool        s1_hit_ = false, s1_hit_next_ = false;
    SMSPfGenReq s1_req_{},       s1_req_next_{};
    uint16_t    s1_repl_vec_ = 0, s1_repl_vec_next_ = 0;
    uint16_t    s1_upd_vec_ = 0,  s1_upd_vec_next_ = 0;
    uint16_t    s1_tlb_fire_ = 0, s1_tlb_fire_next_ = 0;
    uint16_t    s2_tlb_fire_ = 0, s2_tlb_fire_next_ = 0;
    uint16_t    s3_tlb_fire_ = 0, s3_tlb_fire_next_ = 0;
    bool        s1_tlb_req_v_ = false, s1_tlb_req_v_next_ = false;
    uint64_t    s1_tlb_req_va_ = 0,    s1_tlb_req_va_next_ = 0;
    bool        s3_tlb_resp_v_ = false, s3_tlb_resp_v_next_ = false;
    L1TlbResp   s3_tlb_resp_{},        s3_tlb_resp_next_{};

public:
    void reset() {
        entries_ = {}; entries_next_ = {};
        valids_.fill(false); valids_next_.fill(false);
        repl_.reset(); tlb_arb_.reset(); pf_arb_.reset();
        prev_v_ = prev_v_next_ = false; prev_req_ = prev_req_next_ = {};
        s1_v_ = s1_v_next_ = false; s1_hit_ = s1_hit_next_ = false; s1_req_ = s1_req_next_ = {};
        s1_repl_vec_ = s1_repl_vec_next_ = 0; s1_upd_vec_ = s1_upd_vec_next_ = 0;
        s1_tlb_fire_ = s1_tlb_fire_next_ = 0; s2_tlb_fire_ = s2_tlb_fire_next_ = 0; s3_tlb_fire_ = s3_tlb_fire_next_ = 0;
        s1_tlb_req_v_ = s1_tlb_req_v_next_ = false; s1_tlb_req_va_ = s1_tlb_req_va_next_ = 0;
        s3_tlb_resp_v_ = s3_tlb_resp_v_next_ = false; s3_tlb_resp_ = s3_tlb_resp_next_ = {};
    }

    void evalComb(const SMSPfGenReq &gen_req,
                  const L1TlbResp &tlb_resp, const PMPRespBundle &pmp_resp,
                  bool l2_pf_ready,
                  L1TlbReq &tlb_req_out,
                  bool &l2_pf_valid, uint64_t &l2_pf_addr) {
        entries_next_ = entries_;
        valids_next_  = valids_;
        prev_req_next_ = prev_req_;
        s1_req_next_ = s1_req_; s1_repl_vec_next_ = s1_repl_vec_; s1_upd_vec_next_ = s1_upd_vec_;
        s1_tlb_req_va_next_ = s1_tlb_req_va_; s3_tlb_resp_next_ = s3_tlb_resp_;

        const uint16_t busy_tlb = s1_tlb_fire_ | s2_tlb_fire_ | s3_tlb_fire_;
        const bool s0_match_prev = prev_v_ && (gen_req.region_tag == prev_req_.region_tag);
        const bool s0_v          = gen_req.valid && !s0_match_prev;

        uint16_t s0_m_oh = 0;
        for (size_t i = 0; i < N; ++i) {
            bool being_alloc = s1_v_ && !s1_hit_ && ((s1_repl_vec_ >> i) & 1U);
            if (valids_[i] && entries_[i].region_tag == gen_req.region_tag && !being_alloc) {
                s0_m_oh |= static_cast<uint16_t>(1U << i);
            }
        }
        const bool s0_any_m       = (s0_m_oh != 0);
        const uint8_t s0_repl_way = static_cast<uint8_t>(repl_.way());
        const uint16_t s0_repl_oh = static_cast<uint16_t>(1U << s0_repl_way);
        const bool s0_hit         = s0_v && s0_any_m;

        uint16_t tlb_valids = 0, pf_valids = 0;
        std::array<uint64_t, N> pf_addrs{};
        for (size_t i = 0; i < N; ++i) {
            bool is_evicted = s1_v_ && ((s1_repl_vec_ >> i) & 1U);
            if (valids_[i] && (((busy_tlb >> i) & 1U) == 0) && !entries_[i].paddr_valid && !is_evicted) {
                tlb_valids |= static_cast<uint16_t>(1U << i);
            }
            uint16_t pend = static_cast<uint16_t>(entries_[i].region_bits & static_cast<uint16_t>(~entries_[i].filter_bits));
            if (pend != 0) {
                uint8_t first_off = static_cast<uint8_t>(std::countr_zero(pend));
                uint8_t last_off  = static_cast<uint8_t>(15 - std::countl_zero(pend));
                uint8_t off       = entries_[i].decr_mode ? last_off : first_off;
                pf_addrs[i]       = ((entries_[i].region_addr << 10) | (static_cast<uint64_t>(off) << 6)) & 0xFFFFFFFFFFFFULL;
                if (valids_[i] && entries_[i].paddr_valid && !is_evicted) {
                    pf_valids |= static_cast<uint16_t>(1U << i);
                }
            }
        }

        bool tlb_arb_v = false, pf_arb_v = false;
        uint8_t tlb_ch = 0, pf_ch = 0;
        uint16_t tlb_oh = 0, pf_oh = 0;
        tlb_arb_.evalComb(tlb_valids, true, tlb_arb_v, tlb_ch, tlb_oh);
        pf_arb_.evalComb(pf_valids, l2_pf_ready, pf_arb_v, pf_ch, pf_oh);

        l2_pf_valid = pf_arb_v;
        l2_pf_addr  = pf_arb_v ? pf_addrs[pf_ch] : 0;
        const uint16_t s0_pf_fire_oh = (pf_arb_v && l2_pf_ready) ? pf_oh : 0;

        if (s0_v) {
            uint8_t acc_way = s0_any_m ? static_cast<uint8_t>(std::countr_zero(s0_m_oh)) : s0_repl_way;
            repl_.evalCombSingle(true, acc_way);
        } else {
            repl_.evalCombSingle(false, 0);
        }

        prev_v_next_ = gen_req.valid;
        if (gen_req.valid) prev_req_next_ = gen_req;

        // S1 TLB output
        const bool s1_tlb_killed = ((s1_tlb_fire_ & s1_repl_vec_) != 0) && s1_v_ && !s1_hit_;
        tlb_req_out = {};
        if (s1_tlb_req_v_ && !s1_tlb_killed) {
            tlb_req_out.valid      = true;
            tlb_req_out.vaddr      = s1_tlb_req_va_;
            tlb_req_out.cmd        = MemOpCmd::M_XRD;
            tlb_req_out.isPrefetch = true;
            tlb_req_out.size       = 3;
        }

        // S3 TLB/PMP response
        const bool s3_upd_v = s3_tlb_resp_v_ && !s3_tlb_resp_.miss;
        const bool s3_drop  = s3_upd_v && (!pf_detail::inPmemRange(s3_tlb_resp_.paddr) ||
                                           s3_tlb_resp_.pf_ld || s3_tlb_resp_.gpf_ld || s3_tlb_resp_.af_ld ||
                                           pmp_resp.mmio || (s3_tlb_resp_.pbmt == 1 || s3_tlb_resp_.pbmt == 2) ||
                                           pmp_resp.ld);

        for (size_t i = 0; i < N; ++i) {
            const bool alloc    = s1_v_ && !s1_hit_ && ((s1_repl_vec_ >> i) & 1U);
            const bool update   = s1_v_ && s1_hit_ && ((s1_upd_vec_ >> i) & 1U);
            const bool pf_fired = ((s0_pf_fire_oh >> i) & 1U) != 0;
            const bool tlb_f    = ((s3_tlb_fire_ >> i) & 1U) != 0;

            if (s3_upd_v && tlb_f) {
                if (s3_drop) {
                    valids_next_[i] = false;
                } else {
                    entries_next_[i].paddr_valid = true;
                    entries_next_[i].region_addr = (s3_tlb_resp_.paddr & 0xFFFFFFFFFFFFULL) >> 10;
                }
            }
            if (update) {
                entries_next_[i].region_bits |= s1_req_.region_bits;
            }
            if (pf_fired) {
                uint8_t boff = static_cast<uint8_t>((pf_addrs[i] >> 6) & 0xFULL);
                entries_next_[i].filter_bits |= static_cast<uint16_t>(1U << boff);
            }
            if (alloc) {
                valids_next_[i] = true;
                entries_next_[i] = Entry{s1_req_.region_tag, s1_req_.region_addr, s1_req_.region_bits,
                                         0, s1_req_.alias_bits, s1_req_.paddr_valid, s1_req_.decr_mode};
            }
        }

        s1_v_next_   = s0_v;
        if (s0_v) {
            s1_hit_next_ = s0_hit;
            s1_req_next_ = gen_req;
            if (!s0_hit) s1_repl_vec_next_ = s0_repl_oh;
            if (s0_hit)  s1_upd_vec_next_  = s0_m_oh;
        }
        s1_tlb_fire_next_  = tlb_arb_v ? tlb_oh : 0;
        s2_tlb_fire_next_  = s1_tlb_fire_;
        s3_tlb_fire_next_  = s2_tlb_fire_;
        s1_tlb_req_v_next_ = tlb_arb_v;
        if (tlb_arb_v) {
            s1_tlb_req_va_next_ = (entries_[tlb_ch].region_addr << 10) & ((1ULL << 50) - 1ULL);
        }
        s3_tlb_resp_v_next_ = tlb_resp.valid;
        if (tlb_resp.valid) s3_tlb_resp_next_ = tlb_resp;
    }

    void posedge() {
        entries_ = entries_next_; valids_ = valids_next_;
        repl_.posedge(); tlb_arb_.posedge(); pf_arb_.posedge();
        prev_v_ = prev_v_next_; prev_req_ = prev_req_next_;
        s1_v_ = s1_v_next_; s1_hit_ = s1_hit_next_; s1_req_ = s1_req_next_;
        s1_repl_vec_ = s1_repl_vec_next_; s1_upd_vec_ = s1_upd_vec_next_;
        s1_tlb_fire_ = s1_tlb_fire_next_; s2_tlb_fire_ = s2_tlb_fire_next_; s3_tlb_fire_ = s3_tlb_fire_next_;
        s1_tlb_req_v_ = s1_tlb_req_v_next_; s1_tlb_req_va_ = s1_tlb_req_va_next_;
        s3_tlb_resp_v_ = s3_tlb_resp_v_next_; s3_tlb_resp_ = s3_tlb_resp_next_;
    }
};

class SMSPrefetcherHw {
    pf_detail::TrainFilterHw<8> train_filter_{};
    SMSActiveGenTableHw         agt_{};
    SMSPatternHistoryTableHw    pht_{};
    SMSPrefetchFilterHw         pf_filter_{};

    SMSActiveGenTableHw::LookupIn s0_reg_{}, s0_reg_next_{};

public:
    void reset() {
        train_filter_.reset();
        agt_.reset();
        pht_.reset();
        pf_filter_.reset();
        s0_reg_ = s0_reg_next_ = {};
    }

    void evalComb(bool enable, bool agt_en, bool pht_en,
                  uint8_t act_threshold, uint8_t act_stride,
                  bool dcache_evict_valid, uint64_t dcache_evict_vaddr,
                  const std::array<PfTrainReqBundle, 3> &ld_in,
                  const L1TlbResp &tlb_resp, const PMPRespBundle &pmp_resp,
                  bool l2_req_ready,
                  L1TlbReq &tlb_req_out,
                  bool &l2_req_valid, pf_detail::L2PfReqBits &l2_req_bits) {
        s0_reg_next_ = s0_reg_;

        bool tf_v = false;
        PfTrainReqBundle tf_b{};
        train_filter_.evalComb(true, false, ld_in, true, tf_v, tf_b);

        s0_reg_next_.valid = tf_v;
        if (tf_v) {
            const uint64_t va50      = tf_b.vaddr & ((1ULL << 50) - 1ULL);
            const uint64_t pa48      = tf_b.paddr & 0xFFFFFFFFFFFFULL;
            const uint16_t btag      = pf_detail::blockHashTag15(va50);
            const uint64_t raddr_raw = (va50 >> 10) & ((1ULL << 21) - 1ULL); // 21b (11 + 2*5)
            const uint64_t raddr_p1  = (raddr_raw + 1ULL) & ((1ULL << 22) - 1ULL);
            const uint64_t raddr_m1  = (raddr_raw - 1ULL) & ((1ULL << 22) - 1ULL);

            s0_reg_next_.region_tag            = static_cast<uint16_t>((btag >> 4) & 0x7FFU);
            s0_reg_next_.region_p1_tag         = pf_detail::smsRegionHashTag11(raddr_p1 & ((1ULL << 21) - 1ULL));
            s0_reg_next_.region_m1_tag         = pf_detail::smsRegionHashTag11(raddr_m1 & ((1ULL << 21) - 1ULL));
            s0_reg_next_.region_offset         = static_cast<uint8_t>(btag & 0xFU);
            s0_reg_next_.pht_index             = pf_detail::smsPhtIndex5(tf_b.pc);
            s0_reg_next_.pht_tag               = pf_detail::smsPhtTag13(tf_b.pc);
            s0_reg_next_.allow_cross_region_p1 = (((raddr_p1 >> 21) & 1ULL) == 0);
            s0_reg_next_.allow_cross_region_m1 = (((raddr_m1 >> 21) & 1ULL) == 0);
            s0_reg_next_.region_paddr          = pa48 >> 10;
            s0_reg_next_.region_vaddr          = va50 >> 10;
        }

        bool pht_lkp_v = false, ev_v = false;
        SMSPhtLookup pht_lkp_b{};
        SMSAgtEntry  ev_b{};
        agt_.evalComb(agt_en, act_threshold & 0xFU, act_stride & 0x3FU,
                      s0_reg_, dcache_evict_valid, dcache_evict_vaddr,
                      pht_lkp_v, pht_lkp_b, ev_v, ev_b);

        SMSPfGenReq pht_gen{};
        pht_.evalComb(pht_lkp_v, pht_lkp_b, ev_v, ev_b, pht_gen);
        pht_gen.valid = pht_gen.valid && pht_en;

        bool raw_l2_v = false;
        uint64_t raw_l2_addr = 0;
        pf_filter_.evalComb(pht_gen, tlb_resp, pmp_resp,
                            l2_req_ready && enable,
                            tlb_req_out, raw_l2_v, raw_l2_addr);

        l2_req_valid       = raw_l2_v && enable;
        l2_req_bits.addr   = raw_l2_addr;
        l2_req_bits.source = pf_detail::MEM_REQ_SRC_PF_L2_SMS;
    }

    void posedge() {
        train_filter_.posedge();
        agt_.posedge();
        pht_.posedge();
        pf_filter_.posedge();
        s0_reg_ = s0_reg_next_;
    }
};

// ============================================================================
// PrefetcherWrapperHw: Complete 1:1 PrefetcherWrapper (Stream + Stride + SMS)
// ============================================================================
class PrefetcherWrapperHw {
public:
    struct L2PfOut {
        bool     addr_valid = false;
        uint64_t addr       = 0;
        uint8_t  pf_source  = 0;
        bool     l2_pf_en   = true;
    };

private:
    // 2-cycle CSR delay registers (exact PrefetcherWrapper.scala init values)
    DelayN<bool, 2>    l1d_en_d_{true};
    DelayN<bool, 2>    train_on_hit_d_{true};
    DelayN<bool, 2>    stream_en_d_{false};
    DelayN<bool, 2>    stride_en_d_{false};
    DelayN<bool, 2>    agt_en_d_{false};
    DelayN<bool, 2>    pht_en_d_{false};
    DelayN<uint8_t, 2> act_thresh_d_{12};
    DelayN<uint8_t, 2> act_stride_d_{30};
    DelayN<bool, 2>    l2_pf_en_d_{true};

    // Load PC tracking (MemBlock.scala:749 + PrefetcherWrapper.scala:107-112)
    std::array<Reg<uint64_t>, 3>       s1_load_pc_{};
    std::array<RegEnable<uint64_t>, 3> s2_load_pc_{};
    std::array<RegEnable<uint64_t>, 3> s3_load_pc_{};

    // Stream + Stride (IdxStreamStride = 0)
    pf_detail::TrainFilterHw<4>     stream_tf_{};
    pf_detail::TrainFilterHw<6>     stride_tf_{};
    pf_detail::StreamBitVectorArrayHw stream_arr_{};
    pf_detail::StrideMetaArrayHw      stride_arr_{};
    pf_detail::MutiLevelPrefetchFilterHw mlp_filter_{};

    // SMS (IdxSMS = 2)
    SMSPrefetcherHw sms_{};

    // Output Queue1 stages: L1_PF_REG_CNT = 1, L2_PF_REG_CNT = 2 (Queue1_L1PrefetchReq / Pipeline_5)
    bool                    l1_q_full_ = false, l1_q_full_next_ = false;
    pf_detail::L1PfReqBits  l1_q_bits_{},       l1_q_bits_next_{};

    bool                    l2_q0_full_ = false, l2_q0_full_next_ = false;
    pf_detail::L2PfReqBits  l2_q0_bits_{},       l2_q0_bits_next_{};
    bool                    l2_q1_full_ = false, l2_q1_full_next_ = false;
    pf_detail::L2PfReqBits  l2_q1_bits_{},       l2_q1_bits_next_{};

public:
    void reset() {
        l1d_en_d_.reset(true);
        train_on_hit_d_.reset(true);
        stream_en_d_.reset(false);
        stride_en_d_.reset(false);
        agt_en_d_.reset(false);
        pht_en_d_.reset(false);
        act_thresh_d_.reset(12);
        act_stride_d_.reset(30);
        l2_pf_en_d_.reset(true);
        for (size_t i = 0; i < 3; ++i) {
            s1_load_pc_[i].reset();
            s2_load_pc_[i] = RegEnable<uint64_t>{0};
            s3_load_pc_[i] = RegEnable<uint64_t>{0};
        }
        stream_tf_.reset();
        stride_tf_.reset();
        stream_arr_.reset();
        stride_arr_.reset();
        mlp_filter_.reset();
        sms_.reset();
        l1_q_full_ = l1_q_full_next_ = false; l1_q_bits_ = l1_q_bits_next_ = {};
        l2_q0_full_ = l2_q0_full_next_ = false; l2_q0_bits_ = l2_q0_bits_next_ = {};
        l2_q1_full_ = l2_q1_full_next_ = false; l2_q1_bits_ = l2_q1_bits_next_ = {};
    }

    void evalComb(const CustomCsrCtrlBundle &raw_csr,
                  const std::array<uint64_t, 3> &s0_issue_lda_pc,
                  const std::array<bool, 3> &s1_load_fire_hint,
                  const std::array<bool, 3> &s2_load_fire_hint,
                  const std::array<PfTrainReqBundle, 3> &s3_load_raw,
                  const L1TlbResp &stream_tlb_resp, const PMPRespBundle &stream_pmp_resp,
                  const L1TlbResp &sms_tlb_resp, const PMPRespBundle &sms_pmp_resp,
                  bool dcache_pf_ready,
                  bool dcache_evict_valid, uint64_t dcache_evict_vaddr,
                  L1TlbReq &stream_tlb_req_out,
                  L1TlbReq &sms_tlb_req_out,
                  bool &dcache_pf_valid_out, uint64_t &dcache_pf_paddr_out,
                  uint64_t &dcache_pf_vaddr_out, uint8_t &dcache_pf_src_out,
                  L2PfOut &l2_pf_out) {
        l1_q_bits_next_  = l1_q_bits_;
        l2_q0_bits_next_ = l2_q0_bits_;
        l2_q1_bits_next_ = l2_q1_bits_;

        const bool    l1d_en       = l1d_en_d_.evalComb(raw_csr.l1D_pf_enable);
        const bool    train_on_hit = train_on_hit_d_.evalComb(raw_csr.l1D_pf_train_on_hit);
        const bool    stream_en    = l1d_en && stream_en_d_.evalComb(raw_csr.l1D_pf_stream_enable);
        const bool    stride_en    = l1d_en && stride_en_d_.evalComb(raw_csr.l1D_pf_stride_enable);
        const bool    agt_en       = agt_en_d_.evalComb(raw_csr.l1D_pf_enable_agt);
        const bool    pht_en       = pht_en_d_.evalComb(raw_csr.l1D_pf_enable_pht);
        const uint8_t act_thresh   = act_thresh_d_.evalComb(raw_csr.l1D_pf_active_threshold);
        const uint8_t act_stride   = act_stride_d_.evalComb(raw_csr.l1D_pf_active_stride);
        const bool    l2_pf_en     = l2_pf_en_d_.evalComb(raw_csr.l2_pf_enable);

        // PC pipeline (s0 -> s1 -> s2 -> s3)
        std::array<uint64_t, 3> s3_pc{};
        for (size_t i = 0; i < 3; ++i) {
            s3_pc[i] = s3_load_pc_[i].read();
            s3_load_pc_[i].update(s2_load_pc_[i].read(), s2_load_fire_hint[i]);
            s2_load_pc_[i].update(s1_load_pc_[i].read(), s1_load_fire_hint[i]);
            s1_load_pc_[i].write(s0_issue_lda_pc[i]);
        }

        // Build per-prefetcher load train inputs
        std::array<PfTrainReqBundle, 3> stream_ld_in{};
        std::array<PfTrainReqBundle, 3> stride_ld_in{};
        std::array<PfTrainReqBundle, 3> sms_ld_in{};
        for (size_t i = 0; i < 3; ++i) {
            PfTrainReqBundle b = s3_load_raw[i];
            b.pc = s3_pc[i];

            stream_ld_in[i]       = b;
            stream_ld_in[i].valid = b.valid && b.isFirstIssue && !b.isHwPrefetch && stream_en;

            stride_ld_in[i]       = b;
            stride_ld_in[i].valid = b.valid && b.isFirstIssue && !b.isHwPrefetch &&
                                    (b.miss || pf_detail::isFromStride(b.metaSource)) && stride_en;

            const bool prim_v  = b.valid && !b.isHwPrefetch;
            sms_ld_in[i]       = b;
            sms_ld_in[i].valid = train_on_hit
                ? prim_v
                : (prim_v && b.isFirstIssue && (b.miss || pf_detail::isFromL1Prefetch(b.metaSource)));
        }

        // Queue1 outputs (Moore .q)
        dcache_pf_valid_out = l1_q_full_;
        dcache_pf_paddr_out = l1_q_bits_.paddr;
        dcache_pf_vaddr_out = l1_q_bits_.vaddr;
        dcache_pf_src_out   = l1_q_bits_.pf_source;
        const bool l1_arb_out_ready = dcache_pf_ready || !l1_q_full_;

        l2_pf_out.addr_valid = l2_q1_full_;
        l2_pf_out.addr       = l2_q1_bits_.addr;
        l2_pf_out.pf_source  = l2_q1_bits_.source;
        l2_pf_out.l2_pf_en   = l2_pf_en;

        // Evaluate Stream + Stride -> MLP filter
        bool stream_tf_v = false, stride_tf_v = false;
        PfTrainReqBundle stream_tf_b{}, stride_tf_b{};
        stream_tf_.peekDeq(stream_en, stream_tf_v, stream_tf_b);
        stride_tf_.peekDeq(stride_en, stride_tf_v, stride_tf_b);

        bool stream_arr_rdy = true, stride_arr_rdy = true;
        pf_detail::StreamPfReqBundle strm_l1{}, strm_l2{}, strd_l1{}, strd_l2{};
        stream_arr_.evalComb(stream_en, false, 1, stream_tf_v, stream_tf_b, stream_arr_rdy, strm_l1, strm_l2);
        stride_arr_.evalComb(stride_en, false, 1, stride_tf_v, stride_tf_b, stride_arr_rdy, strd_l1, strd_l2);

        stream_tf_.evalComb(stream_en, false, stream_ld_in, stream_arr_rdy, stream_tf_v, stream_tf_b);
        stride_tf_.evalComb(stride_en, false, stride_ld_in, stride_arr_rdy, stride_tf_v, stride_tf_b);

        const bool strm_v1 = strm_l1.valid && stream_en;
        const bool strd_v1 = strd_l1.valid && stride_en;
        pf_detail::StreamPfReqBundle mlp_l1_in = strm_v1 ? strm_l1 : strd_l1;
        mlp_l1_in.valid = strm_v1 || strd_v1;

        const bool strm_v2 = strm_l2.valid && stream_en;
        const bool strd_v2 = strd_l2.valid && stride_en;
        pf_detail::StreamPfReqBundle mlp_l2_in = strm_v2 ? strm_l2 : strd_l2;
        mlp_l2_in.valid = strm_v2 || strd_v2;

        bool mlp_l1_v = false, mlp_l2_v = false;
        pf_detail::L1PfReqBits mlp_l1_b{};
        pf_detail::L2PfReqBits mlp_l2_b{};
        mlp_filter_.evalComb(l1d_en, false, mlp_l1_in, mlp_l2_in,
                             stream_tlb_resp, stream_pmp_resp,
                             l1_arb_out_ready, true /* l2_pf_arb in(0) always ready */,
                             stream_tlb_req_out,
                             mlp_l1_v, mlp_l1_b,
                             mlp_l2_v, mlp_l2_b);

        // Evaluate SMS (l2_pf_arb in(2).ready = !mlp_l2_v)
        bool sms_l2_v = false;
        pf_detail::L2PfReqBits sms_l2_b{};
        sms_.evalComb(l1d_en, agt_en, pht_en, act_thresh, act_stride,
                      dcache_evict_valid, dcache_evict_vaddr,
                      sms_ld_in, sms_tlb_resp, sms_pmp_resp,
                      !mlp_l2_v,
                      sms_tlb_req_out, sms_l2_v, sms_l2_b);

        // Update L1 Queue1 (Pipeline depth=1)
        const bool l1_do_enq = mlp_l1_v && l1_arb_out_ready;
        const bool l1_do_deq = dcache_pf_ready && l1_q_full_;
        l1_q_full_next_ = (l1_do_enq != l1_do_deq) ? l1_do_enq : l1_q_full_;
        if (l1_do_enq) l1_q_bits_next_ = mlp_l1_b;

        // Update L2 Queue1 x2 (Pipeline depth=2, out.ready = true)
        const bool l2_arb_v = mlp_l2_v || sms_l2_v;
        const pf_detail::L2PfReqBits l2_arb_b = mlp_l2_v ? mlp_l2_b : sms_l2_b;
        l2_q1_full_next_ = l2_q0_full_;
        if (l2_q0_full_) l2_q1_bits_next_ = l2_q0_bits_;
        l2_q0_full_next_ = l2_arb_v;
        if (l2_arb_v) l2_q0_bits_next_ = l2_arb_b;
    }

    void posedge() {
        l1d_en_d_.posedge();
        train_on_hit_d_.posedge();
        stream_en_d_.posedge();
        stride_en_d_.posedge();
        agt_en_d_.posedge();
        pht_en_d_.posedge();
        act_thresh_d_.posedge();
        act_stride_d_.posedge();
        l2_pf_en_d_.posedge();
        for (size_t i = 0; i < 3; ++i) {
            s1_load_pc_[i].posedge();
            s2_load_pc_[i].posedge();
            s3_load_pc_[i].posedge();
        }
        stream_tf_.posedge();
        stride_tf_.posedge();
        stream_arr_.posedge();
        stride_arr_.posedge();
        mlp_filter_.posedge();
        sms_.posedge();
        l1_q_full_  = l1_q_full_next_;  l1_q_bits_  = l1_q_bits_next_;
        l2_q0_full_ = l2_q0_full_next_; l2_q0_bits_ = l2_q0_bits_next_;
        l2_q1_full_ = l2_q1_full_next_; l2_q1_bits_ = l2_q1_bits_next_;
    }
};

using L1StridePrefetcherHw = PrefetcherWrapperHw;

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_PREFETCHER_HH__
