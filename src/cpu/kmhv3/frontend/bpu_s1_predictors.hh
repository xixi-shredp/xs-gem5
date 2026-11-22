#ifndef __CPU_KMHV3_FRONTEND_BPU_S1_PREDICTORS_HH__
#define __CPU_KMHV3_FRONTEND_BPU_S1_PREDICTORS_HH__

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"

namespace gem5::kmhv3 {

struct BpuStageCtrl {
    bool s0_fire = false;
    bool s1_fire = false;
    bool s2_fire = false;
    bool s3_fire = false;
    bool t0_fire = false;
};

struct BpuPred {
    bool taken = false;
    uint8_t cfiPosition = 0;
    uint64_t target = 0;
    BranchAttribute attribute{};
};

struct AheadBtbEntryData {
    bool valid = false;
    uint32_t tag = 0;
    uint8_t position = 0;
    BranchAttribute attribute{};
    uint32_t targetLowerBits = 0;

    constexpr bool operator==(const AheadBtbEntryData& o) const noexcept {
        return valid == o.valid && tag == o.tag && position == o.position &&
               attribute == o.attribute && targetLowerBits == o.targetLowerBits;
    }
};

struct AheadBtbMetaEntry {
    bool hit = false;
    BranchAttribute attribute{};
    uint8_t position = 0;
    uint32_t targetLowerBits = 0;
};

struct AheadBtbMetaBundle {
    bool valid = false;
    uint8_t setIdx = 0;
    uint8_t bankMask = 0;
    std::array<AheadBtbMetaEntry, 4> entries{};
};

struct AheadBtbResultItem {
    bool valid = false;
    bool taken = false;
    uint8_t cfiPosition = 0;
    BranchAttribute attribute{};
    bool isStrongBias = false;
};

struct BpuFastTrain {
    bool valid = false;
    uint64_t startPc = 0;
    BranchInfoBundle branch{};
    AheadBtbMetaBundle abtbMeta{};
    MicroTageMetaBundle utageMeta{};
};

namespace BpuCtr {
    inline constexpr bool isPos(uint32_t v, size_t w) noexcept {
        return ((v >> (w - 1)) & 1u) != 0u;
    }
    inline constexpr bool isSatPos(uint32_t v, size_t w) noexcept {
        return (v & maskBits(w)) == maskBits(w);
    }
    inline constexpr bool isSatNeg(uint32_t v, size_t w) noexcept {
        return (v & maskBits(w)) == 0u;
    }
    inline constexpr bool isSat(uint32_t v, size_t w) noexcept {
        return isSatPos(v, w) || isSatNeg(v, w);
    }
    inline constexpr bool isWeakPos(uint32_t v, size_t w) noexcept {
        return (v & maskBits(w)) == (1u << (w - 1));
    }
    inline constexpr bool isWeakNeg(uint32_t v, size_t w) noexcept {
        return (v & maskBits(w)) == ((1u << (w - 1)) - 1u);
    }
    inline constexpr bool isWeak(uint32_t v, size_t w) noexcept {
        return isWeakPos(v, w) || isWeakNeg(v, w);
    }
    inline constexpr bool isMid(uint32_t v, size_t w) noexcept {
        return !isSat(v, w) && !isWeak(v, w);
    }
    inline constexpr bool shouldHold(uint32_t v, size_t w, bool inc) noexcept {
        return (inc && isSatPos(v, w)) || (!inc && isSatNeg(v, w));
    }
    inline constexpr uint32_t update(uint32_t v, size_t w, bool inc, bool en = true) noexcept {
        v &= static_cast<uint32_t>(maskBits(w));
        if (!en || shouldHold(v, w, inc)) return v;
        return inc ? (v + 1u) : (v - 1u);
    }
    inline constexpr uint32_t incStep(uint32_t v, size_t w, uint32_t step = 1u, bool en = true) noexcept {
        uint32_t maxv = static_cast<uint32_t>(maskBits(w));
        v &= maxv;
        if (!en) return v;
        return (v + step >= maxv) ? maxv : (v + step);
    }
    inline constexpr uint32_t decStep(uint32_t v, size_t w, uint32_t step = 1u, bool en = true) noexcept {
        uint32_t maxv = static_cast<uint32_t>(maskBits(w));
        v &= maxv;
        if (!en) return v;
        return (v <= step) ? 0u : (v - step);
    }
    inline constexpr int8_t signedIncStep(int8_t v, size_t w, int32_t step) noexcept {
        int32_t maxv = (1 << (w - 1)) - 1;
        int32_t res  = static_cast<int32_t>(v) + step;
        return static_cast<int8_t>(res > maxv ? maxv : res);
    }
    inline constexpr int8_t signedDecStep(int8_t v, size_t w, int32_t step) noexcept {
        int32_t minv = -(1 << (w - 1));
        int32_t res  = static_cast<int32_t>(v) - step;
        return static_cast<int8_t>(res < minv ? minv : res);
    }
}

struct MaxPeriodLfsr15 {
    uint16_t q = 1u, d = 1u;
    void reset() noexcept { q = 1u; d = 1u; }
    void eval() noexcept {
        uint16_t b0 = static_cast<uint16_t>(((q >> 13) ^ (q >> 14)) & 1u);
        d = static_cast<uint16_t>(((q << 1) | b0) & 0x7fffu);
    }
    void posedge() noexcept { q = d; }
    [[nodiscard]] uint16_t out() const noexcept { return q; }
};

struct TargetCarryHelper {
    static inline uint8_t getCarry(uint64_t start_pc, uint64_t full_target, size_t target_w) noexcept {
        uint64_t s_up = (start_pc & maskBits(FrontendParams::VAddrBits)) >> (target_w + 1);
        uint64_t t_up = (full_target & maskBits(FrontendParams::VAddrBits)) >> (target_w + 1);
        if (t_up > s_up) return 1u;
        if (t_up < s_up) return 2u;
        return 0u;
    }
    static inline uint64_t getFullTarget(uint64_t start_pc, uint64_t target_lower,
                                         size_t target_w, bool has_carry, uint8_t carry) noexcept {
        size_t up_w = FrontendParams::GuardedVAddrBits - (target_w + 1);
        uint64_t s_up = (maskGuardedPc(start_pc) >> (target_w + 1)) & maskBits(up_w);
        if (has_carry) {
            if (carry == 1u) s_up = (s_up + 1ULL) & maskBits(up_w);
            else if (carry == 2u) s_up = (s_up - 1ULL) & maskBits(up_w);
        }
        return maskGuardedPc((s_up << (target_w + 1)) | ((target_lower & maskBits(target_w)) << 1));
    }
};

class FallThroughPredictor {
    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
    BpuPred cur_pred{};

public:
    void reset() noexcept { s1_startPc_q = s1_startPc_d = 0; cur_pred = BpuPred{}; }

    void eval(uint64_t s0_startPc, const BpuStageCtrl& sc) noexcept {
        s1_startPc_d = sc.s0_fire ? maskGuardedPc(s0_startPc) : s1_startPc_q;
        uint64_t nextBlockAligned = getAlignedPc(maskGuardedPc(s1_startPc_q + FrontendParams::FetchBlockSize));
        bool crossPage = (((s1_startPc_q >> FrontendParams::PageOffsetWidth) ^
                           (nextBlockAligned >> FrontendParams::PageOffsetWidth)) & 1ULL) != 0ULL;
        uint64_t nextPageAligned = nextBlockAligned & ~0xfffULL;
        uint8_t cfiPos = crossPage
            ? static_cast<uint8_t>((~((nextBlockAligned - nextPageAligned) >> 1)) & 0x1fu)
            : 31u;
        cur_pred.taken       = false;
        cur_pred.cfiPosition = cfiPos;
        cur_pred.target      = maskGuardedPc(crossPage ? nextPageAligned : nextBlockAligned);
        cur_pred.attribute   = BranchAttribute{};
    }

    void posedge() noexcept { s1_startPc_q = s1_startPc_d; }
    [[nodiscard]] const BpuPred& prediction() const noexcept { return cur_pred; }
};

class PhrPredictor {
public:
    static constexpr size_t PhrHistoryLength  = 532;
    static constexpr size_t Shamt             = 2;
    static constexpr size_t PathHashWidth     = 15;
    static constexpr size_t PathHashHighWidth = 13;
    using PhrPtr = CircularQueuePtr<PhrHistoryLength>;

private:
    std::array<bool, PhrHistoryLength> phr_q{}, phr_d{};
    PhrPtr phrPtr_q{}, phrPtr_d{};
    bool pendingValid_q = false, pendingValid_d = false;
    bool pendingTaken_q = false, pendingTaken_d = false;
    uint16_t pendingLowBits_q = 0, pendingLowBits_d = 0;
    uint8_t pendingShiftBits_q = 0, pendingShiftBits_d = 0;
    PhrBits s0_phrReg_q{}, s0_phrReg_d{};
    PhrBits s1_phrReg_q{}, s1_phrReg_d{};
    PhrBits s2_phrReg_q{}, s2_phrReg_d{};
    PhrBits s3_phrReg_q{}, s3_phrReg_d{};
    PhrPtr s1_phrPtr_q{}, s1_phrPtr_d{};
    PhrMeta s2_phrMeta_q{}, s2_phrMeta_d{};
    PhrMeta s3_phrMeta_q{}, s3_phrMeta_d{};
    PhrBits cur_s0_phr{}, cur_old_phr{}, cur_train_phr{};
    PhrMeta cur_s1_meta{};

    static inline uint16_t pathHash(uint64_t cfi_pc, uint64_t target) noexcept {
        uint16_t p = static_cast<uint16_t>(((cfi_pc >> 1) & 0x1ffULL) << 4);
        uint16_t t = static_cast<uint16_t>((target >> 2) & 0x7fffULL);
        return static_cast<uint16_t>((p ^ t) & 0x7fffu);
    }

    [[nodiscard]] PhrBits getPhr(const PhrPtr& ptr) const noexcept {
        PhrBits out{};
        size_t base = static_cast<size_t>(ptr.value + 1u);
        for (size_t i = 0; i < PhrHistoryLength; ++i) {
            if (phr_q[(base + i) % PhrHistoryLength]) out.setBit(i, true);
        }
        return out;
    }

    [[nodiscard]] PhrBits getRedirectPhr(const PhrMeta& m) const noexcept {
        PhrBits out = getPhr(PhrPtr{m.phrPtrFlag, m.phrPtrValue});
        out.w[0] = (out.w[0] & ~0x1fffULL) | static_cast<uint64_t>(m.phrLowBits & 0x1fffu);
        return out;
    }

public:
    void reset() noexcept {
        phr_q.fill(false); phr_d.fill(false);
        phrPtr_q = PhrPtr{false, 0u}; phrPtr_d = phrPtr_q;
        pendingValid_q = pendingValid_d = false;
        pendingTaken_q = pendingTaken_d = false;
        pendingLowBits_q = pendingLowBits_d = 0;
        pendingShiftBits_q = pendingShiftBits_d = 0;
        s0_phrReg_q = s0_phrReg_d = {};
        s1_phrReg_q = s1_phrReg_d = {};
        s2_phrReg_q = s2_phrReg_d = {};
        s3_phrReg_q = s3_phrReg_d = {};
        s1_phrPtr_q = s1_phrPtr_d = PhrPtr{false, 0u};
        s2_phrMeta_q = s2_phrMeta_d = {};
        s3_phrMeta_q = s3_phrMeta_d = {};
        cur_s0_phr = cur_old_phr = cur_train_phr = {};
        cur_s1_meta = {};
    }

    [[nodiscard]] const PhrBits& s1FoldedPhr() const noexcept { return s1_phrReg_q; }
    [[nodiscard]] const PhrBits& s2FoldedPhr() const noexcept { return s2_phrReg_q; }
    [[nodiscard]] const PhrBits& s3FoldedPhr() const noexcept { return s3_phrReg_q; }
    [[nodiscard]] PhrMeta s1PhrMeta() const noexcept {
        PhrBits oldV = getPhr(phrPtr_q);
        uint16_t low13 = static_cast<uint16_t>(oldV.w[0] & 0x1fffULL);
        if (pendingValid_q) {
            if (pendingTaken_q) {
                uint16_t pend15 = static_cast<uint16_t>(((pendingLowBits_q & 0x1fffu) << 2) | (pendingShiftBits_q & 0x3u));
                low13 = static_cast<uint16_t>(pend15 & 0x1fffu);
            } else {
                low13 = static_cast<uint16_t>(pendingLowBits_q & 0x1fffu);
            }
        }
        return PhrMeta{static_cast<uint16_t>(s1_phrPtr_q.value), s1_phrPtr_q.flag, low13};
    }

    void evalTrainPhr(const PhrMeta& train_meta) noexcept { cur_train_phr = getRedirectPhr(train_meta); }

    void eval(bool s0_stall, const BpuStageCtrl& sc,
              bool redirect_valid, const BpuRedirectBundle& redirect_bits,
              bool s3_override, const PhrMeta& s3_meta_in, const BpuPred& s3_pred, uint64_t s3_startPc,
              bool s1_valid, uint64_t s1_startPc, const BpuPred& s1_pred) noexcept {
        phr_d = phr_q; phrPtr_d = phrPtr_q;
        pendingValid_d = pendingValid_q; pendingTaken_d = pendingTaken_q;
        pendingLowBits_d = pendingLowBits_q; pendingShiftBits_d = pendingShiftBits_q;
        s0_phrReg_d = s0_phrReg_q; s1_phrReg_d = s1_phrReg_q;
        s2_phrReg_d = s2_phrReg_q; s3_phrReg_d = s3_phrReg_q;
        s1_phrPtr_d = s1_phrPtr_q; s2_phrMeta_d = s2_phrMeta_q; s3_phrMeta_d = s3_phrMeta_q;

        cur_s1_meta = s1PhrMeta();
        auto subShamt = [](const PhrPtr& p) -> PhrPtr {
            if (p.value >= Shamt) return PhrPtr{p.flag, static_cast<uint32_t>(p.value - Shamt)};
            return PhrPtr{!p.flag, static_cast<uint32_t>(PhrHistoryLength + p.value - Shamt)};
        };

        uint16_t rHash  = pathHash(redirect_bits.cfiPc, maskPc(redirect_bits.target));
        uint8_t rShift  = static_cast<uint8_t>(rHash & 0x3u);
        uint16_t rHigh  = static_cast<uint16_t>((rHash >> 2) & 0x1fffu);
        PhrPtr rMetaPtr{redirect_bits.meta.phr.phrPtrFlag, redirect_bits.meta.phr.phrPtrValue};
        PhrPtr rS0Ptr   = redirect_valid ? (redirect_bits.taken ? subShamt(rMetaPtr) : rMetaPtr) : PhrPtr{false, 0u};
        uint16_t rS0Low = redirect_valid
            ? static_cast<uint16_t>(redirect_bits.taken ? (rHigh ^ redirect_bits.meta.phr.phrLowBits) : redirect_bits.meta.phr.phrLowBits)
            : 0u;
        PhrBits redirBase = getRedirectPhr(redirect_bits.meta.phr);
        PhrBits redirNext = (redirect_valid && redirect_bits.taken) ? redirBase.shiftLeft2Xor15(rHash) : redirBase;

        uint64_t s3CfiPc = maskPc(getCfiPcFromPosition(s3_startPc, s3_pred.cfiPosition));
        uint16_t s3Hash  = pathHash(s3CfiPc, maskPc(s3_pred.target));
        uint8_t s3Shift  = static_cast<uint8_t>(s3Hash & 0x3u);
        uint16_t s3High  = static_cast<uint16_t>((s3Hash >> 2) & 0x1fffu);
        PhrPtr s3MetaPtr{s3_meta_in.phrPtrFlag, s3_meta_in.phrPtrValue};
        PhrPtr s3S0Ptr   = s3_override ? (s3_pred.taken ? subShamt(s3MetaPtr) : s3MetaPtr) : PhrPtr{false, 0u};
        uint16_t s3S0Low = s3_override
            ? static_cast<uint16_t>(s3_pred.taken ? (s3High ^ s3_meta_in.phrLowBits) : s3_meta_in.phrLowBits)
            : 0u;
        PhrBits s3Next   = (s3_override && s3_pred.taken) ? s3_phrReg_q.shiftLeft2Xor15(s3Hash) : s3_phrReg_q;

        uint64_t s1CfiPc  = maskPc(getCfiPcFromPosition(s1_startPc, s1_pred.cfiPosition));
        uint16_t s1Hash   = pathHash(s1CfiPc, maskPc(s1_pred.target));
        uint8_t s1Shift   = static_cast<uint8_t>(s1Hash & 0x3u);
        uint16_t s1High   = static_cast<uint16_t>((s1Hash >> 2) & 0x1fffu);
        PhrPtr s1UpdPtr   = s1_valid ? (s1_pred.taken ? subShamt(s1_phrPtr_q) : s1_phrPtr_q) : PhrPtr{false, 0u};
        uint16_t s1UpdLow = s1_valid
            ? static_cast<uint16_t>(s1_pred.taken ? (s1High ^ cur_s1_meta.phrLowBits) : cur_s1_meta.phrLowBits)
            : 0u;
        PhrPtr s1S0Ptr    = s1_pred.taken ? s1UpdPtr : s1_phrPtr_q;
        uint16_t s1S0Low  = s1_pred.taken ? s1UpdLow : cur_s1_meta.phrLowBits;
        PhrBits s1Next    = (s1_valid && s1_pred.taken) ? s1_phrReg_q.shiftLeft2Xor15(s1Hash) : s1_phrReg_q;

        PhrPtr s0_phrPtr = phrPtr_q;
        if (redirect_valid) s0_phrPtr = rS0Ptr;
        else if (s3_override) s0_phrPtr = s3S0Ptr;
        else if (s1_valid) s0_phrPtr = s1S0Ptr;
        phrPtr_d = s0_phrPtr;

        if (redirect_valid) cur_s0_phr = redirNext;
        else if (s3_override) cur_s0_phr = s3Next;
        else if (s1_valid && s1_pred.taken) cur_s0_phr = s1Next;
        else cur_s0_phr = s0_phrReg_q;

        if (redirect_valid) cur_old_phr = redirBase;
        else if (s3_override) cur_old_phr = s3_phrReg_q;
        else cur_old_phr = s1_phrReg_q;

        bool s1UpdateWins = s1_valid && s1_pred.taken && !redirect_valid && !s3_override;
        bool s3UpdateWins = s3_override && !redirect_valid;
        pendingValid_d = s3UpdateWins || s1UpdateWins;
        if (s3UpdateWins) {
            pendingTaken_d = s3_pred.taken; pendingLowBits_d = s3S0Low; pendingShiftBits_d = s3Shift;
        } else if (s1UpdateWins) {
            pendingTaken_d = true; pendingLowBits_d = s1S0Low; pendingShiftBits_d = s1Shift;
        }

        bool phrWriteValid = redirect_valid || pendingValid_q;
        bool phrWriteTaken = redirect_valid ? redirect_bits.taken : pendingTaken_q;
        PhrPtr phrWritePtr = redirect_valid ? s0_phrPtr : phrPtr_q;
        uint16_t redirBits = static_cast<uint16_t>(((rS0Low & 0x1fffu) << 2) | (rShift & 0x3u));
        uint16_t pendBits  = static_cast<uint16_t>(((pendingLowBits_q & 0x1fffu) << 2) | (pendingShiftBits_q & 0x3u));
        uint16_t wBits     = redirect_valid ? redirBits : pendBits;
        uint16_t wLow      = redirect_valid ? rS0Low : pendingLowBits_q;
        if (phrWriteValid) {
            if (phrWriteTaken) {
                for (size_t i = 0; i < PathHashWidth; ++i) {
                    phr_d[(phrWritePtr.value + i + 1u) % PhrHistoryLength] = ((wBits >> i) & 1u) != 0u;
                }
            } else {
                for (size_t i = 1; i <= PathHashHighWidth; ++i) {
                    phr_d[(phrWritePtr.value + i) % PhrHistoryLength] = ((wLow >> (i - 1u)) & 1u) != 0u;
                }
            }
        }

        if (!s0_stall) s0_phrReg_d = cur_s0_phr;
        if (sc.s0_fire) { s1_phrReg_d = cur_s0_phr; s1_phrPtr_d = s0_phrPtr; }
        if (sc.s1_fire) { s2_phrReg_d = s1_phrReg_q; s2_phrMeta_d = cur_s1_meta; }
        if (sc.s2_fire) { s3_phrReg_d = s2_phrReg_q; s3_phrMeta_d = s2_phrMeta_q; }
    }

    void posedge() noexcept {
        phr_q = phr_d; phrPtr_q = phrPtr_d;
        pendingValid_q = pendingValid_d; pendingTaken_q = pendingTaken_d;
        pendingLowBits_q = pendingLowBits_d; pendingShiftBits_q = pendingShiftBits_d;
        s0_phrReg_q = s0_phrReg_d; s1_phrReg_q = s1_phrReg_d;
        s2_phrReg_q = s2_phrReg_d; s3_phrReg_q = s3_phrReg_d;
        s1_phrPtr_q = s1_phrPtr_d; s2_phrMeta_q = s2_phrMeta_d; s3_phrMeta_q = s3_phrMeta_d;
    }

    [[nodiscard]] const PhrBits& s0FoldedPhr() const noexcept { return cur_s0_phr; }
    [[nodiscard]] const PhrBits& oldFoldedPhr() const noexcept { return cur_old_phr; }
    [[nodiscard]] const PhrBits& trainFoldedPhr() const noexcept { return cur_train_phr; }
};

class CommonHRPredictor {
public:
    static constexpr size_t GhrLen        = 16;
    static constexpr size_t BWLen         = 8;
    static constexpr size_t HistQueueSize = 8;
    using HistPtr = CircularQueuePtr<HistQueueSize>;

    struct Entry {
        bool valid = false;
        uint32_t ghr = 0;
        uint16_t bw = 0;
    };

private:
    Entry commonHR_q{}, commonHR_d{}, s1_commonHR_q{}, s1_commonHR_d{};
    Entry s2_commonHR_q{}, s2_commonHR_d{}, s3_commonHR_q{}, s3_commonHR_d{};
    uint16_t imli_q = 0, imli_d = 0, s1_imli_q = 0, s1_imli_d = 0;
    uint16_t s2_imli_q = 0, s2_imli_d = 0, s3_imli_q = 0, s3_imli_d = 0;
    HistPtr enqPtr_q{}, enqPtr_d{}, predPtr_q{}, predPtr_d{};
    HistPtr writePtr_q{}, writePtr_d{}, recoverPtr_q{}, recoverPtr_d{};
    std::array<Entry, HistQueueSize> histQueue_q{}, histQueue_d{};
    uint8_t s3_hitMask_q = 0, s3_hitMask_d = 0;
    std::array<uint8_t, 8> s3_numLess_q{}, s3_numLess_d{};
    uint8_t s3_numHit_q = 0, s3_numHit_d = 0;
    std::array<bool, 8> s3_bwCand_q{}, s3_bwCand_d{};
    bool r1_valid_q = false, r1_valid_d = false;
    BpuRedirectBundle r1_redirect_q{}, r1_redirect_d{};
    Entry cur_s0_commonHR{};
    uint16_t cur_s0_imli = 0;

    static inline bool isBackward(uint64_t cfi_pc, uint64_t target) noexcept {
        return ((cfi_pc >> 1) & 0xfffffULL) > ((target >> 1) & 0xfffffULL);
    }

    static inline uint32_t getNewHR(uint32_t old_hr, uint32_t num_less, uint32_t num_hit,
                                    bool taken, bool is_cond, bool hist_bit, size_t len) noexcept {
        uint32_t sh = taken ? num_less : num_hit;
        uint64_t shifted = (sh >= 64) ? 0ULL : (static_cast<uint64_t>(old_hr) << sh);
        if (is_cond && taken) shifted = (shifted << 1) | (hist_bit ? 1ULL : 0ULL);
        return static_cast<uint32_t>(shifted & maskBits(len));
    }

public:
    void reset() noexcept {
        commonHR_q = commonHR_d = {}; s1_commonHR_q = s1_commonHR_d = {};
        s2_commonHR_q = s2_commonHR_d = {}; s3_commonHR_q = s3_commonHR_d = {};
        imli_q = imli_d = s1_imli_q = s1_imli_d = s2_imli_q = s2_imli_d = s3_imli_q = s3_imli_d = 0;
        enqPtr_q = enqPtr_d = predPtr_q = predPtr_d = writePtr_q = writePtr_d = recoverPtr_q = recoverPtr_d = {};
        histQueue_q = histQueue_d = {};
        s3_hitMask_q = s3_hitMask_d = 0; s3_numLess_q = s3_numLess_d = {};
        s3_numHit_q = s3_numHit_d = 0; s3_bwCand_q = s3_bwCand_d = {};
        r1_valid_q = r1_valid_d = false; r1_redirect_q = r1_redirect_d = {};
        cur_s0_commonHR = {}; cur_s0_imli = 0;
    }

    [[nodiscard]] CommonHRResolveMeta s3ResolveMeta() const noexcept {
        return CommonHRResolveMeta{s3_commonHR_q.valid, s3_commonHR_q.ghr, s3_commonHR_q.bw, s3_imli_q};
    }
    [[nodiscard]] uint8_t s3DedupHitMask() const noexcept { return s3_hitMask_q; }

    void eval(const BpuStageCtrl& sc,
              uint64_t s1_startPc, const BpuPred& s1_pred,
              uint64_t s2_startPc, uint8_t s2_condHitMask,
              const std::array<uint8_t, 8>& s2_positions, const std::array<uint64_t, 8>& s2_targets,
              uint64_t s3_startPc, const BpuPred& s3_pred, bool s3_taken, bool s3_override,
              uint8_t s3_firstTakenOH, const BpuPred& s3_firstTakenBr,
              const std::array<BranchAttribute, 8>& s3_attrs,
              bool redirect_valid, const BpuRedirectBundle& redirect_bits) noexcept {
        commonHR_d = commonHR_q; s1_commonHR_d = s1_commonHR_q;
        s2_commonHR_d = s2_commonHR_q; s3_commonHR_d = s3_commonHR_q;
        imli_d = imli_q; s1_imli_d = s1_imli_q; s2_imli_d = s2_imli_q; s3_imli_d = s3_imli_q;
        enqPtr_d = enqPtr_q; predPtr_d = predPtr_q; writePtr_d = writePtr_q; recoverPtr_d = recoverPtr_q;
        histQueue_d = histQueue_q; s3_hitMask_d = s3_hitMask_q;
        s3_numLess_d = s3_numLess_q; s3_numHit_d = s3_numHit_q; s3_bwCand_d = s3_bwCand_q;
        r1_valid_d = redirect_valid;
        r1_redirect_d = redirect_valid ? redirect_bits : r1_redirect_q;

        uint8_t s2_dedup = 0;
        for (size_t i = 0; i < 8; ++i) {
            bool hit_i = ((s2_condHitMask >> i) & 1u) != 0u;
            bool dup   = false;
            for (size_t j = 0; j < i; ++j) {
                if (((s2_condHitMask >> j) & 1u) && (s2_positions[j] == s2_positions[i])) dup = true;
            }
            if (hit_i && !dup) s2_dedup |= static_cast<uint8_t>(1u << i);
        }
        uint8_t s2_numHit = static_cast<uint8_t>(std::popcount(s2_dedup));
        std::array<uint8_t, 8> s2_numLess{};
        std::array<bool, 8> s2_bwCand{};
        for (size_t i = 0; i < 8; ++i) {
            uint8_t less = 0;
            for (size_t j = 0; j < 8; ++j) {
                if (((s2_dedup >> j) & 1u) && (s2_positions[j] < s2_positions[i])) ++less;
            }
            s2_numLess[i] = less;
            s2_bwCand[i] = isBackward(maskPc(getCfiPcFromPosition(s2_startPc, s2_positions[i])), s2_targets[i]);
        }
        if (sc.s2_fire) {
            s3_hitMask_d = s2_dedup; s3_numLess_d = s2_numLess;
            s3_numHit_d  = s2_numHit; s3_bwCand_d = s2_bwCand;
        }

        Entry s3_default{sc.s3_fire,
            static_cast<uint32_t>((static_cast<uint64_t>(commonHR_q.ghr) << s3_numHit_q) & maskBits(GhrLen)),
            static_cast<uint16_t>((static_cast<uint32_t>(commonHR_q.bw) << s3_numHit_q) & maskBits(BWLen))};
        Entry s3_sel{};
        for (size_t i = 0; i < 8; ++i) {
            if ((s3_firstTakenOH >> i) & 1u) {
                bool isCond = s3_attrs[i].isConditional();
                s3_sel.valid = sc.s3_fire;
                s3_sel.ghr   = getNewHR(commonHR_q.ghr, s3_numLess_q[i], s3_numHit_q, s3_taken, isCond, s3_taken, GhrLen);
                s3_sel.bw    = static_cast<uint16_t>(getNewHR(
                    commonHR_q.bw, s3_numLess_q[i], s3_numHit_q, s3_taken, isCond,
                    s3_taken && isCond && s3_bwCand_q[i], BWLen));
            }
        }
        Entry s3_newCommonHR = s3_taken ? s3_sel : s3_default;

        Entry r0_commonHR{false, redirect_bits.meta.commonHRMeta.ghr, redirect_bits.meta.commonHRMeta.bw};
        uint8_t r1_takenPos = getAlignedInstOffset(r1_redirect_q.cfiPc);
        uint32_t r1_numLess = 0;
        uint32_t r1_numHit  = static_cast<uint32_t>(std::popcount(r1_redirect_q.meta.commonHRMeta.hitMask));
        for (size_t i = 0; i < 8; ++i) {
            if (((r1_redirect_q.meta.commonHRMeta.hitMask >> i) & 1u) &&
                (r1_redirect_q.meta.commonHRMeta.position[i] < r1_takenPos)) ++r1_numLess;
        }
        bool r1_taken  = r1_redirect_q.taken;
        bool r1_isCond = r1_redirect_q.attribute.isConditional();
        bool r1_bw     = isBackward(r1_redirect_q.cfiPc, maskPc(r1_redirect_q.target));
        Entry r1_commonHR{false,
            getNewHR(r1_redirect_q.meta.commonHRMeta.ghr, r1_numLess, r1_numHit, r1_taken, r1_isCond, r1_taken, GhrLen),
            static_cast<uint16_t>(getNewHR(r1_redirect_q.meta.commonHRMeta.bw, r1_numLess, r1_numHit, r1_taken, r1_isCond, r1_bw && r1_taken, BWLen))};

        if (r1_valid_q) commonHR_d = r1_commonHR;
        else if (sc.s3_fire) commonHR_d = s3_newCommonHR;

        bool r0_bw     = isBackward(redirect_bits.cfiPc, maskPc(redirect_bits.target));
        bool s3_bw     = isBackward(maskPc(getCfiPcFromPosition(s3_startPc, s3_firstTakenBr.cfiPosition)), maskPc(s3_pred.target));
        bool s1_bw     = isBackward(maskPc(getCfiPcFromPosition(s1_startPc, s1_pred.cfiPosition)), maskPc(s1_pred.target));
        bool s1_imliTk = s1_pred.taken && s1_bw && s1_pred.attribute.isConditional();

        if (redirect_valid) {
            uint16_t m_imli = redirect_bits.meta.commonHRMeta.imli & 0xffu;
            uint16_t next_i = (redirect_bits.taken && r0_bw && redirect_bits.attribute.isConditional())
                ? ((m_imli == 0xffu) ? 0xffu : static_cast<uint16_t>(m_imli + 1u)) : 0u;
            imli_d = cur_s0_imli = next_i;
        } else if (s3_override) {
            uint16_t next_i = (s3_taken && s3_bw && s3_firstTakenBr.attribute.isConditional())
                ? ((s3_imli_q == 0xffu) ? 0xffu : static_cast<uint16_t>(s3_imli_q + 1u)) : 0u;
            imli_d = cur_s0_imli = next_i;
        } else if (sc.s1_fire) {
            uint16_t next_i = s1_imliTk
                ? ((s1_imli_q == 0xffu) ? 0xffu : static_cast<uint16_t>(s1_imli_q + 1u)) : 0u;
            imli_d = cur_s0_imli = next_i;
        } else {
            cur_s0_imli = imli_q;
        }

        bool predEnable      = sc.s0_fire && ((predPtr_q + 3u) == enqPtr_q);
        bool hasOverrideHist = ((recoverPtr_q + 2u) == writePtr_q);
        bool recoverInc      = sc.s3_fire && hasOverrideHist;
        bool sync            = (predPtr_q == writePtr_q);
        Entry initHR{};
        auto ptrSub1 = [](const HistPtr& p) -> HistPtr {
            if (p.value >= 1u) return HistPtr{p.flag, p.value - 1u};
            return HistPtr{!p.flag, static_cast<uint32_t>(HistQueueSize - 1u)};
        };

        if (redirect_valid) {
            enqPtr_d = writePtr_q + 1u;
            recoverPtr_d = predPtr_d = ptrSub1(writePtr_q);
            histQueue_d[writePtr_q.value]          = initHR;
            histQueue_d[ptrSub1(writePtr_q).value] = r0_commonHR;
        } else if (s3_override) {
            HistPtr realRec = hasOverrideHist ? (recoverPtr_q + 1u) : recoverPtr_q;
            histQueue_d[writePtr_q.value]        = s3_newCommonHR;
            histQueue_d[(writePtr_q + 1u).value] = initHR;
            enqPtr_d = writePtr_q + 2u; predPtr_d = recoverPtr_d = realRec; writePtr_d = writePtr_q + 1u;
        } else {
            if (sc.s0_fire) {
                histQueue_d[enqPtr_q.value] = initHR;
                enqPtr_d  = enqPtr_q + 1u;
                predPtr_d = predEnable ? (predPtr_q + 1u) : predPtr_q;
            }
            if (sc.s3_fire) {
                histQueue_d[writePtr_q.value] = s3_newCommonHR;
                writePtr_d   = writePtr_q + 1u;
                recoverPtr_d = recoverInc ? (recoverPtr_q + 1u) : recoverPtr_q;
            }
        }
        if (r1_valid_q) histQueue_d[recoverPtr_q.value] = r1_commonHR;

        if (redirect_valid) cur_s0_commonHR = r0_commonHR;
        else if (r1_valid_q) cur_s0_commonHR = r1_commonHR;
        else if (s3_override) cur_s0_commonHR = histQueue_q[recoverPtr_q.value];
        else if (sc.s0_fire && sc.s3_fire && sync) cur_s0_commonHR = s3_newCommonHR;
        else if (sc.s0_fire) cur_s0_commonHR = histQueue_q[predPtr_q.value];
        else cur_s0_commonHR = Entry{};

        if (sc.s0_fire) { s1_commonHR_d = cur_s0_commonHR; s1_imli_d = cur_s0_imli; }
        if (sc.s1_fire) { s2_commonHR_d = s1_commonHR_q;   s2_imli_d = s1_imli_q; }
        if (sc.s2_fire) { s3_commonHR_d = s2_commonHR_q;   s3_imli_d = s2_imli_q; }
        if (r1_valid_q) { s1_commonHR_d = r1_commonHR;     s2_commonHR_d = r1_commonHR; }
    }

    void posedge() noexcept {
        commonHR_q = commonHR_d; s1_commonHR_q = s1_commonHR_d;
        s2_commonHR_q = s2_commonHR_d; s3_commonHR_q = s3_commonHR_d;
        imli_q = imli_d; s1_imli_q = s1_imli_d; s2_imli_q = s2_imli_d; s3_imli_q = s3_imli_d;
        enqPtr_q = enqPtr_d; predPtr_q = predPtr_d; writePtr_q = writePtr_d; recoverPtr_q = recoverPtr_d;
        histQueue_q = histQueue_d; s3_hitMask_q = s3_hitMask_d;
        s3_numLess_q = s3_numLess_d; s3_numHit_q = s3_numHit_d; s3_bwCand_q = s3_bwCand_d;
        r1_valid_q = r1_valid_d; r1_redirect_q = r1_redirect_d;
    }

    [[nodiscard]] const Entry& s0CommonHR() const noexcept { return cur_s0_commonHR; }
    [[nodiscard]] uint16_t s0Imli() const noexcept { return cur_s0_imli; }
};

class RasPredictor {
public:
    static constexpr size_t CommitStackSize = 16;
    static constexpr size_t SpecQueueSize   = 32;
    static constexpr uint8_t StackCtrMax    = 7;

    struct RasEntry {
        uint64_t retAddr = 0;
        uint8_t ctr = 0;
    };

private:
    std::array<RasEntry, CommitStackSize> commitStack_q{}, commitStack_d{};
    std::array<RasEntry, SpecQueueSize> specQueue_q{}, specQueue_d{};
    std::array<RasPtr, SpecQueueSize> specNos_q{}, specNos_d{};

    uint8_t nsp_q = 0, nsp_d = 0, ssp_q = 0, ssp_d = 0, sctr_q = 0, sctr_d = 0;
    RasPtr tosr_q{true, 31u}, tosr_d{true, 31u};
    RasPtr tosw_q{false, 0u}, tosw_d{false, 0u};
    RasPtr bos_q{false, 0u}, bos_d{false, 0u};
    bool specNearOverflowed_q = false, specNearOverflowed_d = false;

    RasEntry writeBypassEntry_q{}, writeBypassEntry_d{};
    RasPtr writeBypassNos_q{}, writeBypassNos_d{};
    bool writeBypassValid_q = false, writeBypassValid_d = false;

    RasEntry timingTop_q{}, timingTop_d{};
    RasPtr timingNos_q{}, timingNos_d{};

    RasEntry realWriteEntry_q{}, realWriteEntry_d{};
    RasPtr realWriteAddr_q{}, realWriteAddr_d{};
    RasPtr realNos_q{}, realNos_d{};
    bool realPush1_q = false, realPush1_d = false;
    bool realPush2_q = false, realPush2_d = false;

    bool redirValid_q = false, redirValid_d = false;
    BpuRedirectBundle redirBits_q{}, redirBits_d{};
    bool commitValid_q = false, commitValid_d = false;
    BpuCommitBundle commitBits_q{}, commitBits_d{};

    [[nodiscard]] bool tosrInRange(const RasPtr& currTosr, const RasPtr& currTosw) const noexcept {
        return !(currTosr < bos_q) && (currTosr < currTosw);
    }

    [[nodiscard]] RasEntry getTop(uint8_t cSsp, uint8_t cSctr, const RasPtr& cTosr,
                                  const RasPtr& cTosw, bool allowBypass) const noexcept {
        (void)cSctr;
        if (allowBypass && writeBypassValid_q) return writeBypassEntry_q;
        if (tosrInRange(cTosr, cTosw)) return specQueue_q[cTosr.value];
        return commitStack_q[cSsp & 0xfu];
    }

    [[nodiscard]] RasPtr getTopNos(const RasPtr& cTosr, bool allowBypass) const noexcept {
        if (allowBypass && writeBypassValid_q) return writeBypassNos_q;
        return specNos_q[cTosr.value];
    }

    static inline uint8_t ptrInc(uint8_t p) noexcept { return static_cast<uint8_t>((p + 1u) & 0xfu); }
    static inline uint8_t ptrDec(uint8_t p) noexcept { return static_cast<uint8_t>((p - 1u) & 0xfu); }
    static inline RasPtr specPtrDec(const RasPtr& p) noexcept {
        if (p.value >= 1u) return RasPtr{p.flag, p.value - 1u};
        return RasPtr{!p.flag, static_cast<uint32_t>(SpecQueueSize - 1u)};
    }

public:
    void reset() noexcept {
        commitStack_q = commitStack_d = {};
        specQueue_q = specQueue_d = {};
        specNos_q = specNos_d = {};
        nsp_q = nsp_d = ssp_q = ssp_d = sctr_q = sctr_d = 0;
        tosr_q = tosr_d = RasPtr{true, 31u};
        tosw_q = tosw_d = RasPtr{false, 0u};
        bos_q = bos_d = RasPtr{false, 0u};
        specNearOverflowed_q = specNearOverflowed_d = false;
        writeBypassEntry_q = writeBypassEntry_d = {};
        writeBypassNos_q = writeBypassNos_d = {};
        writeBypassValid_q = writeBypassValid_d = false;
        timingTop_q = timingTop_d = {};
        timingNos_q = timingNos_d = {};
        realWriteEntry_q = realWriteEntry_d = {};
        realWriteAddr_q = realWriteAddr_d = {};
        realNos_q = realNos_d = {};
        realPush1_q = realPush1_d = realPush2_q = realPush2_d = false;
        redirValid_q = redirValid_d = commitValid_q = commitValid_d = false;
        redirBits_q = redirBits_d = {};
        commitBits_q = commitBits_d = {};
    }

    [[nodiscard]] uint64_t topRetAddr() const noexcept { return timingTop_q.retAddr; }
    [[nodiscard]] RasRedirectMeta redirectMeta() const noexcept {
        return RasRedirectMeta{ssp_q, sctr_q, tosw_q, tosr_q, getTopNos(tosr_q, true), timingTop_q.retAddr};
    }
    [[nodiscard]] RasCommitMeta commitMeta() const noexcept { return RasCommitMeta{ssp_q, tosw_q}; }

    void eval(bool s3_fire, uint64_t s3_startPc, const BranchAttribute& s3_attr, uint8_t s3_cfiPosition,
              bool redirect_valid, const BpuRedirectBundle& redirect_bits,
              bool commit_valid, const BpuCommitBundle& commit_bits) noexcept {
        commitStack_d = commitStack_q; specQueue_d = specQueue_q; specNos_d = specNos_q;
        nsp_d = nsp_q; ssp_d = ssp_q; sctr_d = sctr_q;
        tosr_d = tosr_q; tosw_d = tosw_q; bos_d = bos_q;
        writeBypassEntry_d = writeBypassEntry_q; writeBypassNos_d = writeBypassNos_q;
        timingTop_d = timingTop_q; timingNos_d = timingNos_q;
        realWriteEntry_d = realWriteEntry_q; realWriteAddr_d = realWriteAddr_q; realNos_d = realNos_q;

        redirValid_d  = redirect_valid;
        redirBits_d   = redirect_valid ? redirect_bits : redirBits_q;
        commitValid_d = commit_valid;
        commitBits_d  = commit_valid ? commit_bits : commitBits_q;

        const bool stackNearOverflow = specNearOverflowed_q;
        const bool specPushValid = s3_fire && s3_attr.isCall() && !stackNearOverflow;
        const bool specPopValid  = s3_fire && s3_attr.isReturn() && !stackNearOverflow;
        const uint64_t specPushAddr = maskGuardedPc(getAlignedPc(s3_startPc) + (static_cast<uint64_t>(s3_cfiPosition) << 1) + 2ULL);

        const RasRedirectMeta& rMeta = redirBits_q.meta.ras;
        const bool stRedirValid  = redirValid_q && ((rMeta.tosw < tosw_q) || !stackNearOverflow);
        const bool stRedirIsCall = redirBits_q.attribute.isCall();
        const bool stRedirIsRet  = redirBits_q.attribute.isReturn();
        const uint64_t signGuardedCfi = maskGuardedPc(signExt64(redirBits_q.cfiPc, FrontendParams::VAddrBits) + 2ULL);

        const bool stCommitValid = commitValid_q;
        const bool stCommitPush  = commitValid_q && commitBits_q.attribute.isCall();
        const bool stCommitPop   = commitValid_q && commitBits_q.attribute.isReturn();
        const RasPtr stCommitTosw = commitBits_q.meta.ras.tosw;
        const uint8_t stCommitSsp = commitBits_q.meta.ras.ssp & 0xfu;

        bool wbValidWire = false;
        if (stRedirValid && stRedirIsCall) { wbValidWire = true; writeBypassValid_d = true; }
        else if (stRedirValid)             { wbValidWire = false; writeBypassValid_d = false; }
        else if (s3_fire)                  { wbValidWire = specPushValid; writeBypassValid_d = specPushValid; }
        else                               { wbValidWire = writeBypassValid_q; writeBypassValid_d = false; }

        RasEntry topEntry = getTop(ssp_q, sctr_q, tosr_q, tosw_q, true);
        RasPtr topNos     = getTopNos(tosr_q, true);
        RasEntry redirTop = getTop(rMeta.ssp, rMeta.sctr, rMeta.tosr, rMeta.tosw, false);

        RasEntry writeEntry{};
        writeEntry.retAddr = (stRedirValid && stRedirIsCall) ? signGuardedCfi : specPushAddr;
        if (stRedirValid && stRedirIsCall) {
            writeEntry.ctr = (redirTop.retAddr == signGuardedCfi && redirTop.ctr < StackCtrMax)
                ? static_cast<uint8_t>(rMeta.sctr + 1u) : 0u;
        } else {
            writeEntry.ctr = (topEntry.retAddr == specPushAddr && topEntry.ctr < StackCtrMax)
                ? static_cast<uint8_t>(sctr_q + 1u) : 0u;
        }
        RasPtr writeNos = (stRedirValid && stRedirIsCall) ? rMeta.tosr : tosr_q;

        if (specPushValid || (stRedirValid && stRedirIsCall)) {
            writeBypassEntry_d = writeEntry;
            writeBypassNos_d   = writeNos;
        }

        const bool realPush = realPush1_q || realPush2_q;
        if (wbValidWire) {
            if ((stRedirValid && stRedirIsCall) || specPushValid) {
                timingTop_d = writeEntry; timingNos_d = writeNos;
            } else {
                timingTop_d = writeBypassEntry_q; timingNos_d = writeBypassNos_q;
            }
        } else if (stRedirValid && stRedirIsRet) {
            uint8_t popSsp = rMeta.ssp, popSctr = rMeta.sctr;
            if (rMeta.sctr > 0u) { popSctr = static_cast<uint8_t>(rMeta.sctr - 1u); popSsp = rMeta.ssp; }
            else if (tosrInRange(rMeta.nos, tosw_q)) { popSsp = ptrDec(rMeta.ssp); popSctr = specQueue_q[rMeta.nos.value].ctr; }
            else { popSsp = ptrDec(rMeta.ssp); popSctr = commitStack_q[popSsp].ctr; }
            timingTop_d = getTop(popSsp, popSctr, rMeta.nos, rMeta.tosw, false);
        } else if (stRedirValid) {
            timingTop_d = getTop(rMeta.ssp, rMeta.sctr, rMeta.tosr, rMeta.tosw, false);
        } else if (specPopValid) {
            uint8_t popSsp = ssp_q, popSctr = sctr_q;
            if (sctr_q > 0u) { popSctr = static_cast<uint8_t>(sctr_q - 1u); popSsp = ssp_q; }
            else if (tosrInRange(topNos, tosw_q)) { popSsp = ptrDec(ssp_q); popSctr = specQueue_q[topNos.value].ctr; }
            else { popSsp = ptrDec(ssp_q); popSctr = commitStack_q[popSsp].ctr; }
            timingTop_d = getTop(popSsp, popSctr, topNos, tosw_q, false);
        } else if (realPush) {
            timingTop_d = realWriteEntry_q;
        } else {
            timingTop_d = getTop(ssp_q, sctr_q, tosr_q, tosw_q, false);
        }

        if (s3_fire || stRedirIsCall) realWriteEntry_d = writeEntry;
        if (s3_fire || (stRedirValid && stRedirIsCall)) {
            realWriteAddr_d = (stRedirValid && stRedirIsCall) ? rMeta.tosw : tosw_q;
            realNos_d       = (stRedirValid && stRedirIsCall) ? rMeta.tosr : tosr_q;
        }
        realPush1_d = specPushValid;
        realPush2_d = stRedirValid && stRedirIsCall;

        if (realPush) {
            specQueue_d[realWriteAddr_q.value] = realWriteEntry_q;
            specNos_d[realWriteAddr_q.value]   = realNos_q;
        }

        auto doSpecPush = [&](uint64_t rAddr, uint8_t cSsp, uint8_t cSctr, const RasPtr& cTosw, const RasEntry& tEntry) {
            tosr_d = cTosw; tosw_d = cTosw + 1u;
            if (tEntry.retAddr == rAddr && cSctr < StackCtrMax) sctr_d = static_cast<uint8_t>(cSctr + 1u);
            else { ssp_d = ptrInc(cSsp); sctr_d = 0u; }
        };
        auto doSpecPop = [&](uint8_t cSsp, uint8_t cSctr, const RasPtr& cTosr, const RasPtr& cTosw, const RasPtr& cTopNos) {
            if (tosrInRange(cTosr, cTosw)) tosr_d = cTopNos;
            if (cSctr > 0u) sctr_d = static_cast<uint8_t>(cSctr - 1u);
            else if (tosrInRange(cTopNos, cTosw)) { ssp_d = ptrDec(cSsp); sctr_d = specQueue_q[cTopNos.value].ctr; }
            else { ssp_d = ptrDec(cSsp); sctr_d = commitStack_q[ptrDec(cSsp)].ctr; }
        };

        if (specPushValid) doSpecPush(specPushAddr, ssp_q, sctr_q, tosw_q, topEntry);
        if (specPopValid)  doSpecPop(ssp_q, sctr_q, tosr_q, tosw_q, topNos);

        const RasEntry& commitTop = commitStack_q[nsp_q];
        if (stCommitPop) {
            uint8_t nspUpd = (stCommitSsp != nsp_q) ? stCommitSsp : nsp_q;
            if (commitTop.ctr > 0u) { commitStack_d[nspUpd].ctr = static_cast<uint8_t>(commitTop.ctr - 1u); nsp_d = nspUpd; }
            else nsp_d = ptrDec(nspUpd);
        }
        uint64_t commitPushAddr = specQueue_q[stCommitTosw.value].retAddr;
        if (stCommitPush) {
            uint8_t nspUpd = (stCommitSsp != nsp_q) ? stCommitSsp : nsp_q;
            if (commitTop.ctr < StackCtrMax && commitTop.retAddr == commitPushAddr) {
                commitStack_d[nspUpd].ctr = static_cast<uint8_t>(commitTop.ctr + 1u);
                nsp_d = nspUpd;
            } else {
                uint8_t nextNsp = ptrInc(nspUpd);
                nsp_d = nextNsp;
                commitStack_d[nextNsp].retAddr = commitPushAddr;
                commitStack_d[nextNsp].ctr     = 0u;
            }
        }
        if (stCommitPush) bos_d = stCommitTosw;
        else if (stCommitValid && (RasPtr::distanceBetween(stCommitTosw, bos_q) > 2u)) bos_d = specPtrDec(stCommitTosw);

        if (stRedirValid) {
            tosr_d = rMeta.tosr; tosw_d = rMeta.tosw;
            ssp_d = rMeta.ssp & 0xfu; sctr_d = rMeta.sctr & 0x7u;
            if (stRedirIsCall) doSpecPush(signGuardedCfi, rMeta.ssp, rMeta.sctr, rMeta.tosw, redirTop);
            if (stRedirIsRet)  doSpecPop(rMeta.ssp, rMeta.sctr, rMeta.tosr, rMeta.tosw, rMeta.nos);
        }

        specNearOverflowed_d = (RasPtr::distanceBetween(tosw_q, bos_q) > (SpecQueueSize - 2u));
    }

    void posedge() noexcept {
        commitStack_q = commitStack_d; specQueue_q = specQueue_d; specNos_q = specNos_d;
        nsp_q = nsp_d; ssp_q = ssp_d; sctr_q = sctr_d;
        tosr_q = tosr_d; tosw_q = tosw_d; bos_q = bos_d;
        specNearOverflowed_q = specNearOverflowed_d;
        writeBypassEntry_q = writeBypassEntry_d; writeBypassNos_q = writeBypassNos_d;
        writeBypassValid_q = writeBypassValid_d;
        timingTop_q = timingTop_d; timingNos_q = timingNos_d;
        realWriteEntry_q = realWriteEntry_d; realWriteAddr_q = realWriteAddr_d; realNos_q = realNos_d;
        realPush1_q = realPush1_d; realPush2_q = realPush2_d;
        redirValid_q = redirValid_d; redirBits_q = redirBits_d;
        commitValid_q = commitValid_d; commitBits_q = commitBits_d;
    }
};

class MicroRasPredictor {
    bool s2_hasPush_q = false, s2_hasPush_d = false;
    bool s2_hasPop_q = false, s2_hasPop_d = false;
    bool s3_hasPush_q = false, s3_hasPush_d = false;
    bool s3_hasPop_q = false, s3_hasPop_d = false;
    uint64_t s2_retAddr_q = 0, s2_retAddr_d = 0, s3_retAddr_q = 0, s3_retAddr_d = 0;
    bool isCanUse_q = false, isCanUse_d = false;
    uint64_t topRetAddr_q = 0, topRetAddr_d = 0;
    bool redirectDelay1_q = false, redirectDelay1_d = false;

public:
    void reset() noexcept {
        s2_hasPush_q = s2_hasPush_d = s2_hasPop_q = s2_hasPop_d = false;
        s3_hasPush_q = s3_hasPush_d = s3_hasPop_q = s3_hasPop_d = false;
        s2_retAddr_q = s2_retAddr_d = s3_retAddr_q = s3_retAddr_d = 0;
        isCanUse_q = isCanUse_d = false;
        topRetAddr_q = topRetAddr_d = 0;
        redirectDelay1_q = redirectDelay1_d = false;
    }

    [[nodiscard]] bool isCanUse() const noexcept { return isCanUse_q; }
    [[nodiscard]] uint64_t retTarget() const noexcept { return topRetAddr_q; }

    void eval(const BpuStageCtrl& sc, uint64_t s1_startPc, uint8_t s1_cfiPos, const BranchAttribute& s1_attr,
              bool hasRedirect, bool hasOverride, uint64_t s3_startPc, uint8_t s3_cfiPos,
              const BranchAttribute& s3_attr, uint64_t fullRetAddr) noexcept {
        s2_hasPush_d = s2_hasPush_q; s2_hasPop_d = s2_hasPop_q;
        s3_hasPush_d = s3_hasPush_q; s3_hasPop_d = s3_hasPop_q;
        s2_retAddr_d = s2_retAddr_q; s3_retAddr_d = s3_retAddr_q;
        isCanUse_d = isCanUse_q; topRetAddr_d = topRetAddr_q;
        redirectDelay1_d = hasRedirect;

        bool specPush = s1_attr.isCall(), specPop = s1_attr.isReturn();
        uint64_t specPushAddr = maskGuardedPc(getCfiPcFromPosition(s1_startPc, s1_cfiPos) + 2ULL);
        bool s3_realPush = s3_attr.isCall(), s3_realPop = s3_attr.isReturn();
        uint64_t s3_realPushAddr = maskGuardedPc(getCfiPcFromPosition(s3_startPc, s3_cfiPos) + 2ULL);

        if (hasOverride || hasRedirect) { s2_hasPush_d = false; s2_hasPop_d = false; }
        else if (sc.s1_fire)            { s2_hasPush_d = specPush; s2_hasPop_d = specPop; }
        else if (sc.s2_fire)            { s2_hasPush_d = false; s2_hasPop_d = false; }

        if (hasOverride || hasRedirect) { s3_hasPush_d = false; s3_hasPop_d = false; }
        else if (sc.s2_fire)            { s3_hasPush_d = s2_hasPush_q; s3_hasPop_d = s2_hasPop_q; }
        else if (sc.s3_fire)            { s3_hasPush_d = false; s3_hasPop_d = false; }

        if (sc.s1_fire && specPush) s2_retAddr_d = specPushAddr;
        if (sc.s2_fire)             s3_retAddr_d = s2_retAddr_q;

        if (hasRedirect) {
            isCanUse_d = false;
        } else if (hasOverride) {
            isCanUse_d   = !s3_realPop;
            topRetAddr_d = s3_realPop ? 0ULL : (s3_realPush ? s3_realPushAddr : fullRetAddr);
        } else if (sc.s1_fire && specPush) {
            isCanUse_d = true; topRetAddr_d = specPushAddr;
        } else if (sc.s1_fire && specPop) {
            if (s2_hasPush_q) {
                isCanUse_d   = s3_hasPush_q ? true : (s3_hasPop_q ? false : true);
                topRetAddr_d = s3_hasPush_q ? s3_retAddr_q : (s3_hasPop_q ? 0ULL : fullRetAddr);
            } else if (s2_hasPop_q) {
                isCanUse_d = false;
            } else if (s3_hasPush_q) {
                isCanUse_d = true; topRetAddr_d = fullRetAddr;
            } else {
                isCanUse_d = false;
            }
        } else if (sc.s1_fire) {
            if (s2_hasPush_q)      { isCanUse_d = true; topRetAddr_d = s2_retAddr_q; }
            else if (s2_hasPop_q)  { isCanUse_d = s3_hasPush_q; topRetAddr_d = s3_hasPush_q ? fullRetAddr : 0ULL; }
            else if (s3_hasPop_q)  { isCanUse_d = false; }
            else if (s3_hasPush_q) { isCanUse_d = true; topRetAddr_d = s3_retAddr_q; }
            else                   { isCanUse_d = !redirectDelay1_q; topRetAddr_d = redirectDelay1_q ? 0ULL : fullRetAddr; }
        }
    }

    void posedge() noexcept {
        s2_hasPush_q = s2_hasPush_d; s2_hasPop_q = s2_hasPop_d;
        s3_hasPush_q = s3_hasPush_d; s3_hasPop_q = s3_hasPop_d;
        s2_retAddr_q = s2_retAddr_d; s3_retAddr_q = s3_retAddr_d;
        isCanUse_q = isCanUse_d; topRetAddr_q = topRetAddr_d;
        redirectDelay1_q = redirectDelay1_d;
    }
};

class MicroBtbPredictor {
public:
    static constexpr size_t NumEntries = 32;
    static constexpr size_t TagWidth   = 22;
    static constexpr size_t TargetW    = 22;

    struct Entry {
        uint32_t tag = 0;
        uint8_t usefulCnt = 0;
        uint8_t position = 0;
        BranchAttribute attribute{};
        uint32_t target = 0;
        bool isStaticTarget = false;
        [[nodiscard]] bool valid() const noexcept { return usefulCnt != 0u; }
    };

private:
    std::array<Entry, NumEntries> entries_q{}, entries_d{};
    uint64_t plru_q = 0, plru_d = 0;
    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
    uint32_t s1_hitOH_q = 0, s1_hitOH_d = 0;
    bool s1_hitT1Victim_q = false, s1_hitT1Victim_d = false;
    bool t1_fire_q = false, t1_fire_d = false;
    uint32_t t1_tag_q = 0, t1_tag_d = 0;
    bool t1_actualTaken_q = false, t1_actualTaken_d = false;
    uint8_t t1_position_q = 0, t1_position_d = 0;
    uint32_t t1_target_q = 0, t1_target_d = 0;
    BranchAttribute t1_attr_q{}, t1_attr_d{};
    bool t1_hit_q = false, t1_hit_d = false;
    uint8_t t1_hitIdx_q = 0, t1_hitIdx_d = 0;
    Entry t1_hitEntry_q{}, t1_hitEntry_d{};
    bool t1_hitNotUseful_q = false, t1_hitNotUseful_d = false;
    bool t1_hitPosSame_q = false, t1_hitPosSame_d = false;
    bool t1_hitAttrSame_q = false, t1_hitAttrSame_d = false;
    bool t1_hitTargetSame_q = false, t1_hitTargetSame_d = false;
    Valid<BpuPred> cur_pred{};

public:
    void reset() noexcept {
        entries_q = entries_d = {}; plru_q = plru_d = 0;
        s1_startPc_q = s1_startPc_d = 0; s1_hitOH_q = s1_hitOH_d = 0;
        s1_hitT1Victim_q = s1_hitT1Victim_d = false;
        t1_fire_q = t1_fire_d = false; t1_tag_q = t1_tag_d = 0;
        t1_actualTaken_q = t1_actualTaken_d = false;
        t1_position_q = t1_position_d = 0; t1_target_q = t1_target_d = 0;
        t1_attr_q = t1_attr_d = {}; t1_hit_q = t1_hit_d = false;
        t1_hitIdx_q = t1_hitIdx_d = 0; t1_hitEntry_q = t1_hitEntry_d = {};
        t1_hitNotUseful_q = t1_hitNotUseful_d = t1_hitPosSame_q = t1_hitPosSame_d = false;
        t1_hitAttrSame_q = t1_hitAttrSame_d = t1_hitTargetSame_q = t1_hitTargetSame_d = false;
        cur_pred = {};
    }

    void evalS1Pred(bool enable) noexcept {
        (void)enable;
        bool s1_hit = (s1_hitOH_q != 0u) && !s1_hitT1Victim_q;
        Entry hitE{};
        for (size_t i = 0; i < NumEntries; ++i) {
            if ((s1_hitOH_q >> i) & 1u) {
                hitE.tag |= entries_q[i].tag;
                hitE.usefulCnt |= entries_q[i].usefulCnt;
                hitE.position |= entries_q[i].position;
                hitE.attribute.branchType |= entries_q[i].attribute.branchType;
                hitE.attribute.rasAction |= entries_q[i].attribute.rasAction;
                hitE.target |= entries_q[i].target;
            }
        }
        cur_pred.valid = s1_hit;
        cur_pred.bits.taken = s1_hit;
        cur_pred.bits.cfiPosition = hitE.position & 0x1fu;
        cur_pred.bits.target = TargetCarryHelper::getFullTarget(s1_startPc_q, hitE.target, TargetW, false, 0);
        cur_pred.bits.attribute = hitE.attribute;
    }

    void evalS0AndTrain(bool enable, uint64_t s0_startPc, const BpuStageCtrl& sc,
                        const BpuFastTrain& fastTrain, const BpuTrainBundle& resolveTrain,
                        const Valid<BranchInfoBundle>& resolveMispred) noexcept {
        entries_d = entries_q; plru_d = plru_q;
        s1_startPc_d = s1_startPc_q; s1_hitOH_d = s1_hitOH_q; s1_hitT1Victim_d = s1_hitT1Victim_q;
        t1_tag_d = t1_tag_q; t1_actualTaken_d = t1_actualTaken_q;
        t1_position_d = t1_position_q; t1_target_d = t1_target_q; t1_attr_d = t1_attr_q;
        t1_hit_d = t1_hit_q; t1_hitIdx_d = t1_hitIdx_q; t1_hitEntry_d = t1_hitEntry_q;
        t1_hitNotUseful_d = t1_hitNotUseful_q; t1_hitPosSame_d = t1_hitPosSame_q;
        t1_hitAttrSame_d = t1_hitAttrSame_q; t1_hitTargetSame_d = t1_hitTargetSame_q;

        bool anyNotUseful = false; uint8_t notUsefulIdx = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (entries_q[i].usefulCnt == 0u) { anyNotUseful = true; notUsefulIdx = static_cast<uint8_t>(i); break; }
        }
        uint8_t victim = anyNotUseful ? notUsefulIdx : static_cast<uint8_t>(PseudoLRU::getReplaceWay(plru_q, NumEntries));

        bool t1_allocate = !t1_hit_q && t1_actualTaken_q;
        uint8_t t1_updateIdx = t1_hit_q ? t1_hitIdx_q : victim;
        Entry t1_updatedEntry = t1_hitEntry_q;
        auto initIfNotUseful = [&](bool notUseful) {
            if (notUseful) {
                t1_updatedEntry = Entry{t1_tag_q, 3u, t1_position_q, t1_attr_q, t1_target_q, true};
            } else {
                t1_updatedEntry.usefulCnt = static_cast<uint8_t>(BpuCtr::decStep(t1_hitEntry_q.usefulCnt, 2, 1u));
            }
        };
        if (t1_fire_q) {
            if (!t1_hit_q) {
                initIfNotUseful(true);
            } else if (!t1_hitAttrSame_q || !t1_hitPosSame_q || !t1_hitTargetSame_q || !t1_actualTaken_q) {
                initIfNotUseful(t1_hitNotUseful_q);
                if (!t1_hitTargetSame_q) t1_updatedEntry.isStaticTarget = false;
            } else {
                t1_updatedEntry.usefulCnt = static_cast<uint8_t>(BpuCtr::incStep(t1_hitEntry_q.usefulCnt, 2, 1u));
            }
        }
        if (t1_fire_q && (t1_hit_q || t1_allocate)) entries_d[t1_updateIdx] = t1_updatedEntry;

        bool s0_fire = sc.s0_fire && enable, s1_fire = sc.s1_fire && enable;
        uint32_t s0_tag = static_cast<uint32_t>((s0_startPc >> 1) & maskBits(TagWidth));
        uint32_t s0_hitOH = 0; uint8_t s0_hitIdx = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (entries_q[i].valid() && entries_q[i].tag == s0_tag) {
                s0_hitOH |= (1u << i); s0_hitIdx |= static_cast<uint8_t>(i);
            }
        }
        if (s0_fire) {
            s1_startPc_d     = maskGuardedPc(s0_startPc);
            s1_hitOH_d       = s0_hitOH;
            s1_hitT1Victim_d = t1_fire_q && t1_allocate && (victim == s0_hitIdx);
        }

        uint8_t s1_hitIdx = 0;
        for (size_t i = 0; i < NumEntries; ++i) if ((s1_hitOH_q >> i) & 1u) s1_hitIdx |= static_cast<uint8_t>(i);
        uint64_t nextPlru = plru_q;
        if (cur_pred.valid && s1_fire) nextPlru = PseudoLRU::getNextState(nextPlru, s1_hitIdx, NumEntries);
        if (t1_fire_q)                 nextPlru = PseudoLRU::getNextState(nextPlru, t1_updateIdx, NumEntries);
        plru_d = nextPlru;

        bool t0_useFast    = fastTrain.valid;
        bool t0_useResolve = sc.t0_fire && resolveMispred.valid;
        bool t0_fire       = (t0_useFast || t0_useResolve) && enable;
        uint64_t t0_startPc = t0_useResolve ? resolveTrain.startPc : fastTrain.startPc;
        const BranchInfoBundle& t0_br = t0_useResolve ? resolveMispred.bits : fastTrain.branch;

        uint32_t t0_tag    = static_cast<uint32_t>((t0_startPc >> 1) & maskBits(TagWidth));
        uint32_t t0_target = static_cast<uint32_t>((t0_br.target >> 1) & maskBits(TargetW));
        uint32_t t0_hitOH  = 0; uint8_t t0_realHitIdx = 0; Entry t0_realEntry{};
        for (size_t i = 0; i < NumEntries; ++i) {
            if (entries_q[i].valid() && entries_q[i].tag == t0_tag) {
                t0_hitOH |= (1u << i); t0_realHitIdx |= static_cast<uint8_t>(i);
                t0_realEntry.tag |= entries_q[i].tag;
                t0_realEntry.usefulCnt |= entries_q[i].usefulCnt;
                t0_realEntry.position |= entries_q[i].position;
                t0_realEntry.attribute.branchType |= entries_q[i].attribute.branchType;
                t0_realEntry.attribute.rasAction |= entries_q[i].attribute.rasAction;
                t0_realEntry.target |= entries_q[i].target;
                t0_realEntry.isStaticTarget |= entries_q[i].isStaticTarget;
            }
        }
        bool t0_hitT1Update = t1_fire_q && (t0_tag == t1_tag_q) && (t1_hit_q || t1_allocate);
        bool t0_hitT1Victim = t1_fire_q && (t0_realHitIdx == victim) && t1_allocate;
        bool t0_hit         = ((t0_hitOH != 0u) && !t0_hitT1Victim) || t0_hitT1Update;
        uint8_t t0_hitIdx   = t0_hitT1Update ? t1_updateIdx : t0_realHitIdx;
        Entry t0_hitEntry   = t0_hitT1Update ? t1_updatedEntry : t0_realEntry;

        t1_fire_d = t0_fire;
        if (t0_fire) {
            t1_tag_d = t0_tag; t1_actualTaken_d = t0_br.taken;
            t1_position_d = t0_br.cfiPosition & 0x1fu; t1_target_d = t0_target; t1_attr_d = t0_br.attribute;
            t1_hit_d = t0_hit; t1_hitIdx_d = t0_hitIdx; t1_hitEntry_d = t0_hitEntry;
            t1_hitNotUseful_d = (t0_hitEntry.usefulCnt == 0u);
            t1_hitPosSame_d = (t0_hitEntry.position == (t0_br.cfiPosition & 0x1fu));
            t1_hitAttrSame_d = (t0_hitEntry.attribute == t0_br.attribute);
            t1_hitTargetSame_d = (t0_hitEntry.target == t0_target);
        }
    }

    void posedge() noexcept {
        entries_q = entries_d; plru_q = plru_d;
        s1_startPc_q = s1_startPc_d; s1_hitOH_q = s1_hitOH_d; s1_hitT1Victim_q = s1_hitT1Victim_d;
        t1_fire_q = t1_fire_d; t1_tag_q = t1_tag_d; t1_actualTaken_q = t1_actualTaken_d;
        t1_position_q = t1_position_d; t1_target_q = t1_target_d; t1_attr_q = t1_attr_d;
        t1_hit_q = t1_hit_d; t1_hitIdx_q = t1_hitIdx_d; t1_hitEntry_q = t1_hitEntry_d;
        t1_hitNotUseful_q = t1_hitNotUseful_d; t1_hitPosSame_q = t1_hitPosSame_d;
        t1_hitAttrSame_q = t1_hitAttrSame_d; t1_hitTargetSame_q = t1_hitTargetSame_d;
    }

    [[nodiscard]] const Valid<BpuPred>& prediction() const noexcept { return cur_pred; }
};

template <typename T, size_t NumEntries, size_t NumPorts>
class BpuSimpleWriteBuffer {
public:
    std::array<std::array<T, NumEntries>, NumPorts> entries_q{}, entries_d{};
    std::array<std::array<bool, NumEntries>, NumPorts> shadowValid_q{}, shadowValid_d{};
    std::array<std::array<bool, NumEntries>, NumPorts> dirty_q{}, dirty_d{};
    std::array<uint64_t, NumPorts> plru_q{}, plru_d{};

    void reset() noexcept {
        entries_q = entries_d = {}; shadowValid_q = shadowValid_d = {};
        dirty_q = dirty_d = {}; plru_q = plru_d = {};
    }

    [[nodiscard]] Valid<T> peekRead(size_t row) const noexcept {
        Valid<T> out{};
        for (size_t i = 0; i < NumEntries; ++i) {
            if (dirty_q[row][i]) { out.valid = true; out.bits = entries_q[row][i]; break; }
        }
        return out;
    }

    template <typename SameKeyFn, typename MergeHitFn>
    void eval(const std::array<Valid<T>, NumPorts>& writes,
              const std::array<bool, NumPorts>& readReady,
              bool flush, SameKeyFn sameKey, MergeHitFn mergeHit, bool alwaysDirtyOnHit = false) noexcept {
        entries_d = entries_q; shadowValid_d = shadowValid_q; dirty_d = dirty_q; plru_d = plru_q;
        std::array<Valid<uint32_t>, NumPorts> writeTouch{};

        for (size_t r = 0; r < NumPorts; ++r) {
            if (readReady[r]) {
                for (size_t i = 0; i < NumEntries; ++i) {
                    if (dirty_q[r][i]) { dirty_d[r][i] = false; break; }
                }
            }
        }
        std::array<uint32_t, NumPorts> replWay{};
        for (size_t r = 0; r < NumPorts; ++r) replWay[r] = PseudoLRU::getReplaceWay(plru_q[r], NumEntries);

        for (size_t p = 0; p < NumPorts; ++p) {
            if (!writes[p].valid) continue;
            bool hit = false; size_t hitRow = 0, hitIdx = 0;
            for (size_t r = 0; r < NumPorts && !hit; ++r) {
                for (size_t i = 0; i < NumEntries; ++i) {
                    if (shadowValid_q[r][i] && sameKey(entries_q[r][i], writes[p].bits)) {
                        hit = true; hitRow = r; hitIdx = i; break;
                    }
                }
            }
            bool sameSetClean = false; size_t sameSetIdx = 0;
            for (size_t i = 0; i < NumEntries; ++i) {
                if (shadowValid_q[p][i] && entries_q[p][i].setIdx == writes[p].bits.setIdx) {
                    sameSetClean = true; sameSetIdx = i; break;
                }
            }
            bool anyClean = false; size_t cleanIdx = 0;
            for (size_t i = 0; i < NumEntries; ++i) {
                if (!dirty_q[p][i]) { anyClean = true; cleanIdx = i; break; }
            }
            size_t victim = sameSetClean ? sameSetIdx : (anyClean ? cleanIdx : static_cast<size_t>(replWay[p]));

            if (!hit) {
                entries_d[p][victim] = writes[p].bits;
                shadowValid_d[p][victim] = true; dirty_d[p][victim] = true;
                writeTouch[p] = {true, static_cast<uint32_t>(victim)};
            } else {
                T merged = mergeHit(entries_q[hitRow][hitIdx], writes[p].bits, p);
                if (alwaysDirtyOnHit || dirty_q[hitRow][hitIdx] || !(entries_q[hitRow][hitIdx] == merged)) {
                    entries_d[hitRow][hitIdx] = merged;
                    shadowValid_d[hitRow][hitIdx] = true; dirty_d[hitRow][hitIdx] = true;
                }
            }
        }

        // Match WriteBuffer.scala:292 elaborated RTL (WriteBuffer*.sv):
        // hitTouchVec(nRows).filter(_.valid == true.B) evaluates to Seq.empty in Chisel,
        // so PLRU state_reg is updated ONLY on writeTouchVec (io_write_valid && !hit).
        for (size_t r = 0; r < NumPorts; ++r) {
            uint64_t st = plru_q[r];
            if (writeTouch[r].valid) st = PseudoLRU::getNextState(st, writeTouch[r].bits, NumEntries);
            plru_d[r] = st;
            if (flush) for (size_t i = 0; i < NumEntries; ++i) dirty_d[r][i] = false;
        }
    }

    void posedge() noexcept {
        entries_q = entries_d; shadowValid_q = shadowValid_d; dirty_q = dirty_d; plru_q = plru_d;
    }
};

class AheadBtbPredictor {
public:
    static constexpr size_t NumBanks = 4;
    static constexpr size_t NumSets  = 64;
    static constexpr size_t NumWays  = 4;
    static constexpr size_t TagW     = 24;
    static constexpr size_t TargetW  = 22;

    struct BankWriteReq {
        bool needResetCtr = false;
        uint8_t setIdx = 0;
        uint8_t wayIdx = 0;
        AheadBtbEntryData entry{};
        constexpr bool operator==(const BankWriteReq& o) const noexcept {
            return needResetCtr == o.needResetCtr && setIdx == o.setIdx &&
                   wayIdx == o.wayIdx && entry == o.entry;
        }
    };

private:
    std::array<std::array<std::array<AheadBtbEntryData, NumWays>, NumSets>, NumBanks> sram{};
    std::array<std::array<AheadBtbEntryData, NumWays>, NumBanks> sramHold_q{}, sramHold_d{};
    std::array<BpuSimpleWriteBuffer<BankWriteReq, 4, 1>, NumBanks> wbuf{};
    std::array<std::array<uint8_t, NumSets>, NumBanks> replState_q{}, replState_d{};
    std::array<std::array<std::array<uint8_t, NumWays>, NumSets>, NumBanks> takenCtr_q{}, takenCtr_d{};

    bool s1_valid_q = false, s1_valid_d = false, s2_valid_q = false, s2_valid_d = false;
    uint8_t s1_setIdx_q = 0, s1_setIdx_d = 0, s1_bankIdx_q = 0, s1_bankIdx_d = 0, s1_bankMask_q = 0, s1_bankMask_d = 0;
    uint8_t s2_setIdx_q = 0, s2_setIdx_d = 0, s2_bankIdx_q = 0, s2_bankIdx_d = 0, s2_bankMask_q = 0, s2_bankMask_d = 0;
    std::array<bool, NumWays> s2_ctrRes_q{}, s2_ctrRes_d{}, s2_strongBias_q{}, s2_strongBias_d{};
    std::array<AheadBtbEntryData, NumWays> s2_entries_q{}, s2_entries_d{};
    uint64_t s2_startPc_q = 0, s2_startPc_d = 0;
    std::array<bool, NumWays> s2_hitMask_q{}, s2_hitMask_d{}, s2_jumpValid_q{}, s2_jumpValid_d{}, s2_condValid_q{}, s2_condValid_d{};
    std::array<uint8_t, NumWays> s2_resultPos_q{}, s2_resultPos_d{};

    uint8_t s3_setIdx_q = 0, s3_setIdx_d = 0, s3_bankIdx_q = 0, s3_bankIdx_d = 0, s3_bankMask_q = 0, s3_bankMask_d = 0;
    std::array<AheadBtbEntryData, NumWays> s3_entries_q{}, s3_entries_d{};
    uint64_t s3_startPc_q = 0, s3_startPc_d = 0;
    std::array<bool, NumWays> s3_ctrRes_q{}, s3_ctrRes_d{}, s3_strongBias_q{}, s3_strongBias_d{};

    bool t1_fire_q = false, t1_fire_d = false;
    BpuFastTrain t1_train_q{}, t1_train_d{};
    bool t2_fire_q = false, t2_fire_d = false;
    std::array<uint8_t, NumBanks> t2_victimWay_q{}, t2_victimWay_d{};
    uint8_t t2_setIdx_q = 0, t2_setIdx_d = 0, t2_bankMask_q = 0, t2_bankMask_d = 0, t2_hitMaskOH_q = 0, t2_hitMaskOH_d = 0;
    bool t2_needWriteNew_q = false, t2_needWriteNew_d = false, t2_needCorrectTarget_q = false, t2_needCorrectTarget_d = false;
    AheadBtbEntryData t2_writeEntry_q{}, t2_writeEntry_d{};
    bool t2_hit_q = false, t2_hit_d = false, t2_trainTaken_q = false, t2_trainTaken_d = false;
    std::array<bool, NumWays> t2_hitMask_q{}, t2_hitMask_d{};

    std::array<bool, NumBanks> sramWen{};
    std::array<uint8_t, NumBanks> sramWSet{}, sramWWay{};
    std::array<AheadBtbEntryData, NumBanks> sramWData{};

    std::array<Valid<BpuPred>, NumWays> cur_pred{};
    std::array<AheadBtbResultItem, NumWays> cur_abtbRes{};

public:
    void reset() noexcept {
        sram = {}; sramHold_q = sramHold_d = {};
        for (auto& b : wbuf) b.reset();
        replState_q = replState_d = {}; takenCtr_q = takenCtr_d = {};
        s1_valid_q = s1_valid_d = s2_valid_q = s2_valid_d = false;
        s1_setIdx_q = s1_setIdx_d = s1_bankIdx_q = s1_bankIdx_d = s1_bankMask_q = s1_bankMask_d = 0;
        s2_setIdx_q = s2_setIdx_d = s2_bankIdx_q = s2_bankIdx_d = s2_bankMask_q = s2_bankMask_d = 0;
        s2_ctrRes_q = s2_ctrRes_d = s2_strongBias_q = s2_strongBias_d = {};
        s2_entries_q = s2_entries_d = {}; s2_startPc_q = s2_startPc_d = 0;
        s2_hitMask_q = s2_hitMask_d = s2_jumpValid_q = s2_jumpValid_d = s2_condValid_q = s2_condValid_d = {};
        s2_resultPos_q = s2_resultPos_d = {};
        s3_setIdx_q = s3_setIdx_d = s3_bankIdx_q = s3_bankIdx_d = s3_bankMask_q = s3_bankMask_d = 0;
        s3_entries_q = s3_entries_d = {}; s3_startPc_q = s3_startPc_d = 0;
        s3_ctrRes_q = s3_ctrRes_d = s3_strongBias_q = s3_strongBias_d = {};
        t1_fire_q = t1_fire_d = t2_fire_q = t2_fire_d = false;
        t1_train_q = t1_train_d = {}; t2_victimWay_q = t2_victimWay_d = {};
        t2_setIdx_q = t2_setIdx_d = t2_bankMask_q = t2_bankMask_d = t2_hitMaskOH_q = t2_hitMaskOH_d = 0;
        t2_needWriteNew_q = t2_needWriteNew_d = t2_needCorrectTarget_q = t2_needCorrectTarget_d = false;
        t2_writeEntry_q = t2_writeEntry_d = {};
        t2_hit_q = t2_hit_d = t2_trainTaken_q = t2_trainTaken_d = false;
        t2_hitMask_q = t2_hitMask_d = {};
        sramWen = {}; cur_pred = {}; cur_abtbRes = {};
    }

    void evalOutputs() noexcept {
        for (size_t i = 0; i < NumWays; ++i) {
            bool v = s2_valid_q && s2_hitMask_q[i];
            cur_pred[i].valid = v;
            cur_pred[i].bits.taken = s2_ctrRes_q[i];
            cur_pred[i].bits.cfiPosition = s2_entries_q[i].position & 0x1fu;
            cur_pred[i].bits.attribute = s2_entries_q[i].attribute;
            cur_pred[i].bits.target = TargetCarryHelper::getFullTarget(
                s2_startPc_q, s2_entries_q[i].targetLowerBits, TargetW, false, 0);
            cur_abtbRes[i] = AheadBtbResultItem{
                v, s2_ctrRes_q[i], static_cast<uint8_t>(s2_entries_q[i].position & 0x1fu),
                s2_entries_q[i].attribute, s2_strongBias_q[i]
            };
        }
    }

    [[nodiscard]] const std::array<Valid<BpuPred>, NumWays>& prediction() const noexcept { return cur_pred; }
    [[nodiscard]] const std::array<AheadBtbResultItem, NumWays>& abtbResult() const noexcept { return cur_abtbRes; }
    [[nodiscard]] const std::array<uint8_t, NumWays>& abtbResultPos() const noexcept { return s2_resultPos_q; }
    [[nodiscard]] const std::array<bool, NumWays>& jumpValidVec() const noexcept { return s2_jumpValid_q; }
    [[nodiscard]] const std::array<bool, NumWays>& condValidVec() const noexcept { return s2_condValid_q; }

    [[nodiscard]] std::array<uint8_t, NumWays> getAbtbPos(bool overrideValid) const noexcept {
        std::array<AheadBtbEntryData, NumWays> s1_ent{};
        for (size_t b = 0; b < NumBanks; ++b) {
            if ((s1_bankMask_q >> b) & 1u) s1_ent = sramHold_q[b];
        }
        const auto& realEnt = overrideValid ? s3_entries_q : s1_ent;
        std::array<uint8_t, NumWays> pos{};
        for (size_t w = 0; w < NumWays; ++w) pos[w] = realEnt[w].position & 0x1fu;
        return pos;
    }

    [[nodiscard]] AheadBtbMetaBundle meta() const noexcept {
        AheadBtbMetaBundle m{};
        m.valid = s2_valid_q; m.setIdx = s2_setIdx_q; m.bankMask = s2_bankMask_q;
        for (size_t i = 0; i < NumWays; ++i) {
            m.entries[i] = AheadBtbMetaEntry{
                s2_hitMask_q[i], s2_entries_q[i].attribute,
                s2_entries_q[i].position, s2_entries_q[i].targetLowerBits
            };
        }
        return m;
    }

    void evalFull(bool enable, bool sramResetDone, uint64_t s0_startPc, const BpuStageCtrl& sc,
                  bool redirectValid, bool overrideValid, const PhrBits& normalPathHist,
                  const BpuFastTrain& fastTrain) noexcept {
        sramHold_d = sramHold_q; replState_d = replState_q; takenCtr_d = takenCtr_q;
        s1_valid_d = s1_valid_q; s2_valid_d = s2_valid_q;
        s1_setIdx_d = s1_setIdx_q; s1_bankIdx_d = s1_bankIdx_q; s1_bankMask_d = s1_bankMask_q;
        s2_setIdx_d = s2_setIdx_q; s2_bankIdx_d = s2_bankIdx_q; s2_bankMask_d = s2_bankMask_q;
        s2_ctrRes_d = s2_ctrRes_q; s2_strongBias_d = s2_strongBias_q;
        s2_entries_d = s2_entries_q; s2_startPc_d = s2_startPc_q;
        s2_hitMask_d = s2_hitMask_q; s2_resultPos_d = s2_resultPos_q;
        s2_jumpValid_d = s2_jumpValid_q; s2_condValid_d = s2_condValid_q;
        s3_setIdx_d = s3_setIdx_q; s3_bankIdx_d = s3_bankIdx_q; s3_bankMask_d = s3_bankMask_q;
        s3_entries_d = s3_entries_q; s3_startPc_d = s3_startPc_q;
        s3_ctrRes_d = s3_ctrRes_q; s3_strongBias_d = s3_strongBias_q;
        sramWen.fill(false);

        const bool predReqValid = sc.s0_fire, predSent = sc.s1_fire;
        const bool s2_ready     = (enable && s2_valid_q && predSent) || !s2_valid_q || overrideValid || redirectValid;
        const bool abtb_s0_fire = enable && predReqValid;
        const bool abtb_s1_fire = enable && s1_valid_q && s2_ready && predReqValid;
        const bool abtb_s2_fire = enable && s2_valid_q && predSent;
        const bool s2_flush     = redirectValid, s1_flush = s2_flush;

        if (abtb_s0_fire) s1_valid_d = true;
        else if (s1_flush || abtb_s1_fire) s1_valid_d = false;

        if (abtb_s1_fire) s2_valid_d = true;
        else if (s2_flush || abtb_s2_fire) s2_valid_d = false;

        uint8_t simpleHash  = static_cast<uint8_t>(normalPathHist.foldHist(5, 5) & 0xfu);
        uint8_t hashIndex   = static_cast<uint8_t>((s0_startPc & 0xffULL) ^ simpleHash);
        uint8_t s0_setIdx   = static_cast<uint8_t>((hashIndex >> 2) & 0x3fu);
        uint8_t s0_bankIdx  = static_cast<uint8_t>(hashIndex & 0x3u);
        uint8_t s0_bankMask = static_cast<uint8_t>(1u << s0_bankIdx);

        if (abtb_s0_fire) {
            s1_setIdx_d = s0_setIdx; s1_bankIdx_d = s0_bankIdx; s1_bankMask_d = s0_bankMask;
        }

        std::array<AheadBtbEntryData, NumWays> s1_entries{};
        for (size_t b = 0; b < NumBanks; ++b) if ((s1_bankMask_q >> b) & 1u) s1_entries = sramHold_q[b];
        std::array<bool, NumWays> s1_ctrRes{}, s1_strongBias{};
        for (size_t w = 0; w < NumWays; ++w) {
            uint8_t c = takenCtr_q[s1_bankIdx_q & 3u][s1_setIdx_q & 0x3fu][w];
            s1_ctrRes[w] = BpuCtr::isPos(c, 2); s1_strongBias[w] = BpuCtr::isSat(c, 2);
        }

        const auto& s1_realEntries = overrideValid ? s3_entries_q : s1_entries;
        uint32_t s1_tag = static_cast<uint32_t>((s0_startPc >> 1) & maskBits(TagW));
        std::array<bool, NumWays> s1_realHitMask{};
        for (size_t w = 0; w < NumWays; ++w) {
            s1_realHitMask[w] = s1_realEntries[w].valid && (s1_realEntries[w].tag == s1_tag);
        }

        if (abtb_s1_fire) {
            s2_setIdx_d = overrideValid ? s3_setIdx_q : s1_setIdx_q;
            s2_bankIdx_d = overrideValid ? s3_bankIdx_q : s1_bankIdx_q;
            s2_bankMask_d = overrideValid ? s3_bankMask_q : s1_bankMask_q;
            s2_ctrRes_d = overrideValid ? s3_ctrRes_q : s1_ctrRes;
            s2_strongBias_d = overrideValid ? s3_strongBias_q : s1_strongBias;
            s2_entries_d = s1_realEntries;
            s2_startPc_d = maskGuardedPc(s0_startPc);
            s2_hitMask_d = s1_realHitMask;
            for (size_t w = 0; w < NumWays; ++w) s2_resultPos_d[w] = s1_realEntries[w].position & 0x1fu;
        }

        if (abtb_s1_fire) {
            for (size_t w = 0; w < NumWays; ++w) {
                bool j = s1_realEntries[w].attribute.isDirect() || s1_realEntries[w].attribute.isIndirect();
                s2_jumpValid_d[w] = j && s1_realHitMask[w];
                s2_condValid_d[w] = s1_realEntries[w].attribute.isConditional() && s1_realHitMask[w];
            }
        } else if (s2_flush || abtb_s2_fire) {
            s2_jumpValid_d.fill(false); s2_condValid_d.fill(false);
        }

        if (abtb_s2_fire) {
            s3_setIdx_d = s2_setIdx_q; s3_bankIdx_d = s2_bankIdx_q; s3_bankMask_d = s2_bankMask_q;
            s3_entries_d = s2_entries_q; s3_startPc_d = s2_startPc_q;
            s3_ctrRes_d = s2_ctrRes_q; s3_strongBias_d = s2_strongBias_q;
        }

        bool s2_multiHit = false;
        uint8_t s2_multiHitWay = 0u;
        for (size_t i = 0; i < NumWays; ++i) {
            for (size_t j = i + 1; j < NumWays; ++j) {
                if (s2_hitMask_q[i] && s2_hitMask_q[j] && (s2_entries_q[i].position == s2_entries_q[j].position)) {
                    s2_multiHit    = true;
                    s2_multiHitWay = static_cast<uint8_t>(i);
                }
            }
        }

        bool t0_fire = enable && fastTrain.valid && fastTrain.abtbMeta.valid;
        t1_fire_d = t0_fire; t1_train_d = t0_fire ? fastTrain : t1_train_q;

        const auto& t1_meta = t1_train_q.abtbMeta;
        uint8_t t1_setIdx   = t1_meta.setIdx & 0x3fu, t1_bankMask = t1_meta.bankMask & 0xfu;
        bool t1_taken       = t1_train_q.branch.taken;
        uint8_t t1_pos      = t1_train_q.branch.cfiPosition & 0x1fu;
        BranchAttribute t1_attr = t1_train_q.branch.attribute;
        uint32_t t1_tgtLow  = static_cast<uint32_t>((t1_train_q.branch.target >> 1) & maskBits(TargetW));

        std::array<bool, NumWays> t1_hitMask{};
        uint8_t t1_hitMaskOH = 0; AheadBtbMetaEntry t1_predInfo{}; bool t1_hit = false;
        for (size_t w = 0; w < NumWays; ++w) {
            t1_hitMask[w] = t1_meta.entries[w].hit && (t1_meta.entries[w].position == t1_pos) &&
                            (t1_meta.entries[w].attribute == t1_attr);
            if (t1_hitMask[w] && !t1_hit) {
                t1_hit = true; t1_hitMaskOH = static_cast<uint8_t>(1u << w); t1_predInfo = t1_meta.entries[w];
            }
        }
        bool t1_needWriteNew      = !t1_hit && t1_taken;
        bool t1_needCorrectTarget = t1_hit && t1_attr.isIndirect() && (t1_predInfo.targetLowerBits != t1_tgtLow);
        AheadBtbEntryData t1_writeEntry{
            true, static_cast<uint32_t>((t1_train_q.startPc >> 1) & maskBits(TagW)),
            t1_pos, t1_attr, t1_tgtLow
        };

        std::array<uint8_t, NumBanks> victimWays{};
        for (size_t b = 0; b < NumBanks; ++b) {
            victimWays[b] = static_cast<uint8_t>(PseudoLRU::getReplaceWay(replState_q[b][t1_setIdx], NumWays));
        }

        t2_fire_d = t1_fire_q; t2_victimWay_d = victimWays;
        t2_setIdx_d = t1_setIdx; t2_bankMask_d = t1_bankMask; t2_hitMaskOH_d = t1_hitMaskOH;
        t2_needWriteNew_d = t1_needWriteNew; t2_needCorrectTarget_d = t1_needCorrectTarget;
        t2_writeEntry_d = t1_writeEntry; t2_hit_d = t1_hit; t2_hitMask_d = t1_hitMask; t2_trainTaken_d = t1_taken;

        for (size_t b = 0; b < NumBanks; ++b) {
            bool rReqValid = predReqValid && (((s0_bankMask >> b) & 1u) != 0u);
            if (sramResetDone && rReqValid) sramHold_d[b] = sram[b][s0_setIdx];

            Valid<BankWriteReq> wReq{};
            if (t2_fire_q && t2_needWriteNew_q && ((t2_bankMask_q >> b) & 1u)) {
                wReq = {true, BankWriteReq{true, t2_setIdx_q, t2_victimWay_q[b], t2_writeEntry_q}};
            } else if (t2_fire_q && t2_needCorrectTarget_q && ((t2_bankMask_q >> b) & 1u)) {
                uint8_t hw = (t2_hitMaskOH_q != 0u) ? static_cast<uint8_t>(std::countr_zero(t2_hitMaskOH_q)) : 0u;
                wReq = {true, BankWriteReq{false, t2_setIdx_q, hw, t2_writeEntry_q}};
            } else if (s2_valid_q && s2_multiHit && ((s2_bankMask_q >> b) & 1u)) {
                wReq = {true, BankWriteReq{true, s2_setIdx_q, s2_multiHitWay, AheadBtbEntryData{}}};
            }

            Valid<BankWriteReq> wbHead = wbuf[b].peekRead(0);
            bool wbReady = sramResetDone && !rReqValid;
            bool wbFire  = wbHead.valid && wbReady;
            if (wbFire) {
                sramWen[b] = true; sramWSet[b] = wbHead.bits.setIdx & 0x3fu;
                sramWWay[b] = wbHead.bits.wayIdx & 0x3u; sramWData[b] = wbHead.bits.entry;
            }

            wbuf[b].eval({wReq}, {wbReady}, false,
                [](const BankWriteReq& a, const BankWriteReq& req) { return a.setIdx == req.setIdx && a.entry.tag == req.entry.tag; },
                [](const BankWriteReq&, const BankWriteReq& req, size_t) { return req; });

            if (t1_fire_q && ((t1_bankMask >> b) & 1u)) {
                for (size_t w = 0; w < NumWays; ++w) {
                    bool isCond = t1_meta.entries[w].hit && t1_meta.entries[w].attribute.isConditional();
                    bool posBefore = t1_meta.entries[w].position < t1_pos;
                    bool posEqual  = t1_meta.entries[w].position == t1_pos;
                    uint8_t c = takenCtr_q[b][t1_setIdx][w];
                    if (isCond && (!t1_taken || (t1_taken && posBefore))) c = static_cast<uint8_t>(BpuCtr::decStep(c, 2, 1u));
                    else if (isCond && t1_taken && posEqual) c = static_cast<uint8_t>(BpuCtr::incStep(c, 2, 1u));
                    takenCtr_d[b][t1_setIdx][w] = c;
                }
            }
            if (wbFire && wbHead.bits.needResetCtr) {
                takenCtr_d[b][wbHead.bits.setIdx & 0x3fu][wbHead.bits.wayIdx & 0x3u] = 2u;
            }

            bool rValid = t2_fire_q && t2_trainTaken_q && (((t2_bankMask_q >> b) & 1u) != 0u) && t2_hit_q;
            bool anyMask = false;
            for (size_t w = 0; w < NumWays; ++w) anyMask |= t2_hitMask_q[w];
            if (rValid && anyMask) {
                uint8_t st = replState_q[b][t2_setIdx_q];
                for (size_t w = 0; w < NumWays; ++w) {
                    if (t2_hitMask_q[w]) st = static_cast<uint8_t>(PseudoLRU::getNextState(st, static_cast<uint32_t>(w), NumWays));
                }
                replState_d[b][t2_setIdx_q] = st;
            }
            if (wbFire) {
                uint8_t sIdx = wbHead.bits.setIdx & 0x3fu;
                replState_d[b][sIdx] = static_cast<uint8_t>(
                    PseudoLRU::getNextState(replState_q[b][sIdx], wbHead.bits.wayIdx & 0x3u, NumWays));
            }
        }
    }

    void posedge() noexcept {
        for (size_t b = 0; b < NumBanks; ++b) {
            if (sramWen[b]) sram[b][sramWSet[b]][sramWWay[b]] = sramWData[b];
            wbuf[b].posedge();
        }
        sramHold_q = sramHold_d; replState_q = replState_d; takenCtr_q = takenCtr_d;
        s1_valid_q = s1_valid_d; s2_valid_q = s2_valid_d;
        s1_setIdx_q = s1_setIdx_d; s1_bankIdx_q = s1_bankIdx_d; s1_bankMask_q = s1_bankMask_d;
        s2_setIdx_q = s2_setIdx_d; s2_bankIdx_q = s2_bankIdx_d; s2_bankMask_q = s2_bankMask_d;
        s2_ctrRes_q = s2_ctrRes_d; s2_strongBias_q = s2_strongBias_d;
        s2_entries_q = s2_entries_d; s2_startPc_q = s2_startPc_d;
        s2_hitMask_q = s2_hitMask_d; s2_resultPos_q = s2_resultPos_d;
        s2_jumpValid_q = s2_jumpValid_d; s2_condValid_q = s2_condValid_d;
        s3_setIdx_q = s3_setIdx_d; s3_bankIdx_q = s3_bankIdx_d; s3_bankMask_q = s3_bankMask_d;
        s3_entries_q = s3_entries_d; s3_startPc_q = s3_startPc_d;
        s3_ctrRes_q = s3_ctrRes_d; s3_strongBias_q = s3_strongBias_d;
        t1_fire_q = t1_fire_d; t1_train_q = t1_train_d;
        t2_fire_q = t2_fire_d; t2_victimWay_q = t2_victimWay_d;
        t2_setIdx_q = t2_setIdx_d; t2_bankMask_q = t2_bankMask_d; t2_hitMaskOH_q = t2_hitMaskOH_d;
        t2_needWriteNew_q = t2_needWriteNew_d; t2_needCorrectTarget_q = t2_needCorrectTarget_d;
        t2_writeEntry_q = t2_writeEntry_d;
        t2_hit_q = t2_hit_d; t2_hitMask_q = t2_hitMask_d; t2_trainTaken_q = t2_trainTaken_d;
    }
};

class MicroTagePredictor {
public:
    static constexpr size_t NumTables  = 2;
    static constexpr size_t NumSets    = 512;
    static constexpr size_t NumBanks   = 4;
    static constexpr size_t BufEntries = 8;

    struct Entry {
        bool valid = false;
        uint8_t tag = 0;
        uint8_t cfiPosition = 0;
        uint8_t takenCtr = 0;
    };

    struct TablePred {
        bool taken = false;
        uint8_t tag = 0;
        uint8_t cfiPosition = 0;
        bool tagHit = false;
        bool valid = false;
        uint8_t takenCtr = 0;
    };

    struct BufEntry {
        bool valid = false;
        bool entryValid = false;
        Entry entryBits{};
        uint16_t index = 0;
    };

    struct TableState {
        std::array<std::array<Entry, NumSets / NumBanks>, NumBanks> sram{};
        std::array<Entry, NumBanks> sramResp_q{}, sramResp_d{};
        uint8_t a1_bankOH_q = 0, a1_bankOH_d = 0;
        bool needCheckConflict_q = false, needCheckConflict_d = false;
        uint8_t writeOHNext_q = 0, writeOHNext_d = 0;
        std::array<BufEntry, BufEntries> buf_q{}, buf_d{};
        std::array<bool, BufEntries> stValid_q{}, stValid_d{}, stDirty_q{}, stDirty_d{};
        CircularQueuePtr<BufEntries> enqPtr_q{}, enqPtr_d{}, deqPtr_q{}, deqPtr_d{};
        uint8_t priorityMask_q = 0, priorityMask_d = 0;
        std::array<std::array<uint8_t, NumSets / NumBanks>, NumBanks> useful_q{}, useful_d{};
        uint8_t a1_firstHit_q = 0, a1_firstHit_d = 0, a1_entryHit_q = 0, a1_entryHit_d = 0;
        bool forceWrite_q = false, forceWrite_d = false;
        bool t1_fire_q = false, t1_fire_d = false;
        uint16_t t1_trainIdx_q = 0, t1_trainIdx_d = 0;
        bool t1_hasHit_q = false, t1_hasHit_d = false, t1_utageHit_q = false, t1_utageHit_d = false;
        Entry t1_readEntry_q{}, t1_readEntry_d{};
        uint8_t t1_cleanId_q = 0, t1_cleanId_d = 0;
        bool sramWen = false; uint8_t sramWBank = 0, sramWInner = 0; Entry sramWData{};
    };

private:
    std::array<TableState, NumTables> tbl{};
    uint16_t lowTick_q = 0, lowTick_d = 0, highTick_q = 0, highTick_d = 0;
    std::array<uint16_t, NumTables> a1_readIdx_q{}, a1_readIdx_d{}, a2_readIdx_q{}, a2_readIdx_d{}, a3_readIdx_q{}, a3_readIdx_d{};
    std::array<TablePred, NumTables> a2_predRead_q{}, a2_predRead_d{}, a3_predRead_q{}, a3_predRead_d{};
    std::array<std::array<bool, NumTables>, 4> a2_posHit_q{}, a2_posHit_d{}, a3_posHit_q{}, a3_posHit_d{};
    PhrBits a2_foldedHist_q{}, a2_foldedHist_d{};
    std::array<uint8_t, 4> a2_fromAbtbPos_q{}, a2_fromAbtbPos_d{}, a2_useTableId_q{}, a2_useTableId_d{};
    std::array<bool, 4> a2_takenVec_q{}, a2_takenVec_d{}, a2_hitVec_q{}, a2_hitVec_d{};
    bool prevNotRedir_q = false, prevNotRedir_d = false;

    bool t0_fire_q = false, t0_fire_d = false;
    BpuFastTrain t0_train_q{}, t0_train_d{};
    struct TrainRes {
        bool valid = false, hit = false, baseTaken = false, actualTaken = false, predTaken = false, baseIsStrongBias = false;
        uint8_t cfiPosition = 0, tableId = 0, takenCtr = 0;
    };
    struct T0Read { bool canGetPos = false; uint8_t cfiPos = 0, useful = 0; };
    bool t1_fire_q = false, t1_fire_d = false;
    PhrBits t1_foldedHist_q{}, t1_foldedHist_d{};
    std::array<T0Read, NumTables> t1_trainRead_q{}, t1_trainRead_d{};
    std::array<TrainRes, 4> t1_trainRes_q{}, t1_trainRes_d{};
    uint8_t t1_misPredProvOH_q = 0, t1_misPredProvOH_d = 0, t1_allocPos_q = 0, t1_allocPos_d = 0;
    bool t1_needAlloc_q = false, t1_needAlloc_d = false, t1_allocTaken_q = false, t1_allocTaken_d = false;
    uint64_t t1_trainStartPc_q = 0, t1_trainStartPc_d = 0;

    static inline uint16_t computeHashIdx(uint64_t pc, const PhrBits& fh, size_t tId) noexcept {
        size_t histLen = (tId == 0) ? 5 : 9;
        uint64_t unh   = (pc >> 1) & 0x1ffULL;
        return static_cast<uint16_t>((unh ^ fh.foldHist(std::min<size_t>(9, histLen), histLen)) & 0x1ffu);
    }

    static inline uint8_t computeHashTag(uint64_t pc, const PhrBits& fh, size_t tId) noexcept {
        size_t histLen = (tId == 0) ? 5 : 9, histInTag = (tId == 0) ? 5 : 8;
        uint64_t tagPC = (pc >> 1) & maskBits(FrontendParams::VAddrBits - 1);
        auto concatBits = [&](const int* idx, size_t n) -> uint32_t {
            uint32_t r = 0;
            for (size_t k = 0; k < n; ++k) r = (r << 1) | static_cast<uint32_t>((tagPC >> idx[k]) & 1ULL);
            return r;
        };
        static constexpr int xor0[6]  = {12, 10, 8, 6, 4, 2};
        static constexpr int xor1[8]  = {14, 12, 10, 8, 6, 4, 2, 0};
        static constexpr int con0[11] = {15, 13, 11, 9, 8, 7, 5, 4, 3, 2, 1};
        static constexpr int con1[10] = {17, 15, 13, 11, 10, 9, 8, 5, 3, 1};
        uint32_t unhTag = (tId == 0) ? concatBits(xor0, 6) : concatBits(xor1, 8);
        uint32_t highT  = (tId == 0) ? concatBits(con0, 11) : concatBits(con1, 10);
        uint32_t tagFh  = fh.foldHist(std::min<size_t>(histLen, histInTag), histLen);
        uint32_t altFh  = fh.foldHist(std::min<size_t>(histLen, histInTag - 1), histLen);
        uint32_t lowT   = (unhTag ^ tagFh ^ (altFh << 1)) & static_cast<uint32_t>(maskBits(histInTag));
        return static_cast<uint8_t>(((highT << histInTag) | lowT) & 0xffu);
    }

    static inline Entry readTableEntry(const TableState& ts) noexcept {
        auto prioEntry = [&](uint8_t mask) -> std::pair<bool, Entry> {
            for (int k = static_cast<int>(BufEntries) - 1; k >= 0; --k) {
                if ((mask >> k) & 1u) return {ts.buf_q[k].entryValid, ts.buf_q[k].entryBits};
            }
            return {false, Entry{}};
        };
        auto sel = (ts.a1_firstHit_q != 0u) ? prioEntry(ts.a1_firstHit_q) : prioEntry(ts.a1_entryHit_q);
        if (sel.first && (ts.a1_entryHit_q != 0u)) return sel.second;
        Entry sramE{};
        for (size_t b = 0; b < NumBanks; ++b) if ((ts.a1_bankOH_q >> b) & 1u) sramE = ts.sramResp_q[b];
        if ((ts.writeOHNext_q == ts.a1_bankOH_q) && ts.needCheckConflict_q) sramE.valid = false;
        return sramE;
    }

public:
    void reset() noexcept {
        for (auto& ts : tbl) ts = TableState{};
        lowTick_q = lowTick_d = highTick_q = highTick_d = 0;
        a1_readIdx_q = a1_readIdx_d = a2_readIdx_q = a2_readIdx_d = a3_readIdx_q = a3_readIdx_d = {};
        a2_predRead_q = a2_predRead_d = a3_predRead_q = a3_predRead_d = {};
        a2_posHit_q = a2_posHit_d = a3_posHit_q = a3_posHit_d = {};
        a2_foldedHist_q = a2_foldedHist_d = {};
        a2_fromAbtbPos_q = a2_fromAbtbPos_d = a2_useTableId_q = a2_useTableId_d = {};
        a2_takenVec_q = a2_takenVec_d = a2_hitVec_q = a2_hitVec_d = {};
        prevNotRedir_q = prevNotRedir_d = false;
        t0_fire_q = t0_fire_d = t1_fire_q = t1_fire_d = false;
        t0_train_q = t0_train_d = {}; t1_foldedHist_q = t1_foldedHist_d = {};
        t1_trainRead_q = t1_trainRead_d = {}; t1_trainRes_q = t1_trainRes_d = {};
        t1_misPredProvOH_q = t1_misPredProvOH_d = t1_allocPos_q = t1_allocPos_d = 0;
        t1_needAlloc_q = t1_needAlloc_d = t1_allocTaken_q = t1_allocTaken_d = false;
        t1_trainStartPc_q = t1_trainStartPc_d = 0;
    }

    [[nodiscard]] const std::array<bool, 4>& hitVec() const noexcept { return a2_hitVec_q; }
    [[nodiscard]] const std::array<bool, 4>& takenVec() const noexcept { return a2_takenVec_q; }

    [[nodiscard]] MicroTageMetaBundle s1Meta(const std::array<AheadBtbResultItem, 4>& abtbPred) const noexcept {
        MicroTageMetaBundle m{};
        m.readIndex = a2_readIdx_q;
        m.foldedPathHistForTrain = a2_foldedHist_q;
        for (size_t i = 0; i < 4; ++i) {
            m.abtbResult[i].valid = abtbPred[i].valid && abtbPred[i].attribute.isConditional() && prevNotRedir_q;
            m.abtbResult[i].baseTaken = abtbPred[i].taken;
            m.abtbResult[i].hit = a2_hitVec_q[i] && abtbPred[i].valid;
            m.abtbResult[i].predTaken = a2_takenVec_q[i];
            m.abtbResult[i].tableId = a2_useTableId_q[i] & 1u;
            m.abtbResult[i].cfiPosition = a2_fromAbtbPos_q[i];
            m.abtbResult[i].baseIsStrongBias = abtbPred[i].isStrongBias;
            m.abtbResult[i].takenCtr = a2_predRead_q[a2_useTableId_q[i] & 1u].takenCtr;
        }
        return m;
    }

    void evalFull(bool sramResetDone, uint64_t s0_startPc, const BpuStageCtrl& sc,
                  const std::array<uint8_t, 4>& abtbPosVec, bool overrideValid, bool redirectValid,
                  const PhrBits& normalPathHist, const PhrBits& s1PathHist, const PhrBits& overridePathHist,
                  uint64_t s1StartPc, uint64_t overrideStartPc, const BpuFastTrain& fastTrain) noexcept {
        lowTick_d = lowTick_q; highTick_d = highTick_q;
        a1_readIdx_d = a1_readIdx_q; a2_readIdx_d = a2_readIdx_q; a3_readIdx_d = a3_readIdx_q;
        a2_predRead_d = a2_predRead_q; a3_predRead_d = a3_predRead_q;
        a2_posHit_d = a2_posHit_q; a3_posHit_d = a3_posHit_q;
        a2_foldedHist_d = a2_foldedHist_q; a2_fromAbtbPos_d = a2_fromAbtbPos_q;
        a2_useTableId_d = a2_useTableId_q; a2_takenVec_d = a2_takenVec_q; a2_hitVec_d = a2_hitVec_q;
        prevNotRedir_d = !redirectValid;

        const bool a0_fire = sc.s0_fire, a1_fire = a0_fire, a2_fire = sc.s1_fire;
        std::array<uint16_t, NumTables> a0_readIdx{};
        for (size_t t = 0; t < NumTables; ++t) a0_readIdx[t] = computeHashIdx(maskPc(s0_startPc), normalPathHist, t);
        if (a0_fire) a1_readIdx_d = a0_readIdx;

        std::array<Entry, NumTables> a1_predEntries{};
        std::array<TablePred, NumTables> a1_predRead{};
        for (size_t t = 0; t < NumTables; ++t) {
            a1_predEntries[t] = readTableEntry(tbl[t]);
            uint8_t pTag = computeHashTag(s1StartPc, s1PathHist, t);
            a1_predRead[t] = TablePred{
                BpuCtr::isPos(a1_predEntries[t].takenCtr, 3), a1_predEntries[t].tag,
                a1_predEntries[t].cfiPosition, (a1_predEntries[t].tag == pTag),
                a1_predEntries[t].valid, a1_predEntries[t].takenCtr
            };
        }

        std::array<std::array<bool, NumTables>, 4> a1_posHit{};
        std::array<uint8_t, 4> a1_tableId{};
        std::array<bool, 4> a1_takenVec{}, a1_hitVec{};
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < NumTables; ++j) {
                a1_posHit[i][j] = a1_predEntries[j].valid && (a1_predEntries[j].cfiPosition == abtbPosVec[i]);
            }
            bool h0 = a1_predRead[0].tagHit && a1_posHit[i][0], h1 = a1_predRead[1].tagHit && a1_posHit[i][1];
            a1_hitVec[i] = h0 || h1;
            a1_takenVec[i] = h1 ? a1_predRead[1].taken : a1_predRead[0].taken;
            a1_tableId[i] = h1 ? 1u : 0u;
        }

        std::array<TablePred, NumTables> ovPredRead{};
        for (size_t t = 0; t < NumTables; ++t) {
            ovPredRead[t] = a3_predRead_q[t];
            ovPredRead[t].tagHit = (a3_predRead_q[t].tag == computeHashTag(overrideStartPc, overridePathHist, t));
        }
        std::array<uint8_t, 4> a3_tableId{};
        std::array<bool, 4> a3_takenVec{}, a3_hitVec{};
        for (size_t i = 0; i < 4; ++i) {
            bool h0 = ovPredRead[0].tagHit && a3_posHit_q[i][0], h1 = ovPredRead[1].tagHit && a3_posHit_q[i][1];
            a3_hitVec[i] = h0 || h1;
            a3_takenVec[i] = h1 ? ovPredRead[1].taken : ovPredRead[0].taken;
            a3_tableId[i] = h1 ? 1u : 0u;
        }

        if (a1_fire) {
            a2_readIdx_d = overrideValid ? a3_readIdx_q : a1_readIdx_q;
            a2_predRead_d = overrideValid ? ovPredRead : a1_predRead;
            a2_posHit_d = overrideValid ? a3_posHit_q : a1_posHit;
            a2_foldedHist_d = overrideValid ? overridePathHist : s1PathHist;
            a2_fromAbtbPos_d = abtbPosVec;
            a2_useTableId_d = overrideValid ? a3_tableId : a1_tableId;
            a2_takenVec_d = overrideValid ? a3_takenVec : a1_takenVec;
        }
        if (redirectValid) a2_hitVec_d.fill(false);
        else if (overrideValid) a2_hitVec_d = a3_hitVec;
        else if (a1_fire) a2_hitVec_d = a1_hitVec;

        if (a2_fire) {
            a3_predRead_d = a2_predRead_q; a3_readIdx_d = a2_readIdx_q; a3_posHit_d = a2_posHit_q;
        }

        t0_fire_d = fastTrain.valid; t0_train_d = fastTrain;
        const auto& t0_abtb = t0_train_q.utageMeta.abtbResult;
        const auto& finalBr = t0_train_q.branch;
        std::array<bool, 4> t0_misVec{};
        std::array<TrainRes, 4> t0_res{};
        for (size_t i = 0; i < 4; ++i) {
            bool hasHitMis = t0_abtb[i].valid && t0_abtb[i].hit && (
                (finalBr.attribute.isConditional() && (finalBr.cfiPosition == t0_abtb[i].cfiPosition) &&
                 (t0_abtb[i].predTaken != finalBr.taken)) ||
                ((finalBr.cfiPosition > t0_abtb[i].cfiPosition) && t0_abtb[i].predTaken));
            bool missHitMis = t0_abtb[i].valid && !t0_abtb[i].hit && (
                (finalBr.attribute.isConditional() && (finalBr.cfiPosition == t0_abtb[i].cfiPosition) &&
                 (t0_abtb[i].baseTaken != finalBr.taken)) ||
                ((finalBr.cfiPosition > t0_abtb[i].cfiPosition) && t0_abtb[i].baseTaken));
            t0_misVec[i] = hasHitMis || missHitMis;
            t0_res[i] = TrainRes{
                t0_abtb[i].valid && (finalBr.cfiPosition >= t0_abtb[i].cfiPosition),
                t0_abtb[i].hit, t0_abtb[i].baseTaken,
                (finalBr.cfiPosition == t0_abtb[i].cfiPosition) && finalBr.taken,
                t0_abtb[i].predTaken, t0_abtb[i].baseIsStrongBias,
                t0_abtb[i].cfiPosition, t0_abtb[i].tableId, t0_abtb[i].takenCtr
            };
        }

        bool t0_hasMis = false; MicroTageAbtbResult misEntry{};
        for (size_t i = 0; i < 4; ++i) {
            if (!t0_misVec[i]) continue;
            bool isLeast = true;
            for (size_t j = 0; j < 4; ++j) {
                if (i == j || !t0_misVec[j]) continue;
                bool mij = (i < j) ? (t0_abtb[i].cfiPosition < t0_abtb[j].cfiPosition)
                                   : !(t0_abtb[j].cfiPosition < t0_abtb[i].cfiPosition);
                if (!mij) { isLeast = false; break; }
            }
            if (isLeast) {
                t0_hasMis = true;
                misEntry.valid |= t0_abtb[i].valid; misEntry.hit |= t0_abtb[i].hit;
                misEntry.predTaken |= t0_abtb[i].predTaken; misEntry.baseTaken |= t0_abtb[i].baseTaken;
                misEntry.tableId |= t0_abtb[i].tableId; misEntry.cfiPosition |= t0_abtb[i].cfiPosition;
            }
        }
        bool t0_allocTaken = (misEntry.valid && misEntry.hit) ? !misEntry.predTaken : !misEntry.baseTaken;
        uint8_t t0_provOH  = (misEntry.valid && misEntry.hit) ? static_cast<uint8_t>(1u << (misEntry.tableId & 1u)) : 0u;

        uint8_t keepUseMask = 0;
        for (size_t t = 0; t < NumTables; ++t) if (t1_trainRead_q[t].useful != 0u) keepUseMask |= static_cast<uint8_t>(1u << t);
        uint8_t lowerFill = (t1_misPredProvOH_q == 0u) ? 0u : static_cast<uint8_t>(t1_misPredProvOH_q | (t1_misPredProvOH_q - 1u));
        uint8_t candMask  = static_cast<uint8_t>((~(lowerFill | keepUseMask)) & 0x3u);
        uint8_t allocMask = (candMask != 0u) ? static_cast<uint8_t>(1u << std::countr_zero(candMask)) : 0u;

        bool lowUsefulReset = ((lowTick_q >> 7) & 1u) != 0u;
        if (lowUsefulReset) lowTick_d = 0;
        else if (allocMask == 0u && t1_needAlloc_q && t1_fire_q) lowTick_d = static_cast<uint16_t>(lowTick_q + 1u);

        if ((highTick_q >> 8) & 1u) highTick_d = 0;
        else if (allocMask == 0u && t1_needAlloc_q && t1_fire_q) highTick_d = static_cast<uint16_t>(highTick_q + 1u);

        std::array<T0Read, NumTables> t0_reads{};
        for (size_t t = 0; t < NumTables; ++t) {
            auto& ts = tbl[t];
            ts.sramResp_d = ts.sramResp_q; ts.buf_d = ts.buf_q;
            ts.stValid_d = ts.stValid_q; ts.stDirty_d = ts.stDirty_q;
            ts.enqPtr_d = ts.enqPtr_q; ts.deqPtr_d = ts.deqPtr_q;
            ts.priorityMask_d = ts.priorityMask_q; ts.useful_d = ts.useful_q;
            ts.sramWen = false;

            uint16_t rIdx = a0_readIdx[t];
            uint8_t rBank = static_cast<uint8_t>(rIdx & 0x3u), rInner = static_cast<uint8_t>((rIdx >> 2) & 0x7fu);
            ts.a1_bankOH_d = static_cast<uint8_t>(1u << rBank);

            uint8_t a0_hit = 0;
            for (size_t k = 0; k < BufEntries; ++k) if (ts.buf_q[k].valid && ts.buf_q[k].index == rIdx) a0_hit |= static_cast<uint8_t>(1u << k);
            ts.a1_firstHit_d = static_cast<uint8_t>(a0_hit & ts.priorityMask_q);
            ts.a1_entryHit_d = a0_hit;

            uint16_t t0Idx = t0_train_q.utageMeta.readIndex[t] & 0x1ffu;
            uint8_t t0_hit = 0;
            for (size_t k = 0; k < BufEntries; ++k) if (ts.buf_q[k].valid && ts.buf_q[k].index == t0Idx) t0_hit |= static_cast<uint8_t>(1u << k);
            uint8_t t0_first = static_cast<uint8_t>(t0_hit & ts.priorityMask_q);
            uint8_t useM     = (t0_first != 0u) ? t0_first : t0_hit;
            BufEntry t0_bEnt{}; uint8_t t0_cleanId = 0;
            for (int k = static_cast<int>(BufEntries) - 1; k >= 0; --k) {
                if ((useM >> k) & 1u) { t0_bEnt = ts.buf_q[k]; t0_cleanId = static_cast<uint8_t>(k); break; }
            }
            bool t0_utHit = t0_bEnt.entryValid && (t0_hit != 0u);
            t0_reads[t] = T0Read{t0_utHit, t0_bEnt.entryBits.cfiPosition, ts.useful_q[t0Idx & 3u][(t0Idx >> 2) & 0x7fu]};

            uint8_t t1Tag = computeHashTag(t1_trainStartPc_q, t1_foldedHist_q, t);
            bool sel = false; TrainRes uRes{};
            for (size_t i = 0; i < 4; ++i) {
                bool notHitPos = t1_trainRead_q[t].canGetPos && (t1_trainRead_q[t].cfiPos != t1_trainRes_q[i].cfiPosition);
                if (t1_trainRes_q[i].valid && t1_trainRes_q[i].hit && (t1_trainRes_q[i].tableId == t) && !notHitPos && !sel) {
                    sel = true; uRes = t1_trainRes_q[i];
                }
            }
            bool doUpdate = sel && t1_fire_q;
            bool doAlloc  = t1_needAlloc_q && t1_fire_q && (((allocMask >> t) & 1u) != 0u);
            bool wbValid  = doAlloc || doUpdate;

            Entry newEnt{true, t1Tag, doAlloc ? t1_allocPos_q : uRes.cfiPosition, 0u};
            if (doAlloc) newEnt.takenCtr = t1_allocTaken_q ? 4u : 3u;
            else if (ts.t1_utageHit_q && (ts.t1_readEntry_q.tag == t1Tag)) {
                newEnt.takenCtr = static_cast<uint8_t>(BpuCtr::update(ts.t1_readEntry_q.takenCtr, 3, uRes.actualTaken));
            } else {
                newEnt.takenCtr = static_cast<uint8_t>(BpuCtr::update(uRes.takenCtr, 3, uRes.actualTaken));
            }

            bool usefulValid = (uRes.predTaken != uRes.actualTaken) ||
                               ((uRes.baseTaken != uRes.predTaken) && (uRes.predTaken == uRes.actualTaken));
            bool needUseful  = (uRes.predTaken == uRes.actualTaken) && (uRes.baseTaken != uRes.predTaken);

            if (doAlloc || (doUpdate && usefulValid)) {
                uint8_t b = static_cast<uint8_t>(ts.t1_trainIdx_q & 3u), s = static_cast<uint8_t>((ts.t1_trainIdx_q >> 2) & 0x7fu);
                ts.useful_d[b][s] = doAlloc ? ((t < 1) ? 1u : 2u) : static_cast<uint8_t>(BpuCtr::update(ts.useful_q[b][s], 2, needUseful));
            }
            if (lowUsefulReset) {
                for (size_t b = 0; b < NumBanks; ++b) {
                    for (size_t s = 0; s < NumSets / NumBanks; ++s) {
                        uint8_t u = ts.useful_q[b][s];
                        ts.useful_d[b][s] = (t < 1) ? ((u == 0u) ? 0u : static_cast<uint8_t>(u - 1u)) : static_cast<uint8_t>(u >> 1);
                    }
                }
            }

            size_t deqVal = ts.deqPtr_q.value;
            bool tryWValid = ts.stValid_q[deqVal] && ts.stDirty_q[deqVal];
            uint16_t wIdx = ts.buf_q[deqVal].index;
            uint8_t wBank = static_cast<uint8_t>(wIdx & 3u), wInner = static_cast<uint8_t>((wIdx >> 2) & 0x7fu);
            bool fWrite = ts.forceWrite_q && tryWValid;
            bool wSuccess = tryWValid && ((rBank != wBank) || fWrite) && sramResetDone;

            if (sramResetDone) {
                for (size_t b = 0; b < NumBanks; ++b) {
                    if (wSuccess && wBank == b) {
                        ts.sramWen = true; ts.sramWBank = static_cast<uint8_t>(b);
                        ts.sramWInner = wInner; ts.sramWData = ts.buf_q[deqVal].entryBits;
                    } else if (rBank == b) {
                        ts.sramResp_d[b] = ts.sram[b][rInner];
                    }
                }
            }
            ts.needCheckConflict_d = fWrite && tryWValid;
            ts.writeOHNext_d = static_cast<uint8_t>(1u << wBank);

            if (wSuccess || (!ts.stDirty_q[deqVal] && !(ts.deqPtr_q == ts.enqPtr_q))) ts.deqPtr_d = ts.deqPtr_q + 1u;
            if (wSuccess) ts.stDirty_d[deqVal] = false;

            if (wbValid) {
                size_t enqVal = ts.enqPtr_q.value;
                ts.buf_d[enqVal] = BufEntry{true, true, newEnt, ts.t1_trainIdx_q};
                ts.enqPtr_d = ts.enqPtr_q + 1u;
                ts.priorityMask_d = static_cast<uint8_t>(0xffu >> ((~enqVal) & 0x7u));
                ts.stValid_d[enqVal] = true; ts.stDirty_d[enqVal] = true;
                if (ts.t1_hasHit_q) ts.stDirty_d[ts.t1_cleanId_q & 7u] = false;
            }

            bool needBypass = (ts.t1_trainIdx_q == t0Idx) && wbValid;
            ts.t1_fire_d = t0_fire_q; ts.t1_trainIdx_d = t0Idx;
            ts.t1_hasHit_d = needBypass ? true : (t0_hit != 0u);
            ts.t1_utageHit_d = needBypass ? wbValid : t0_utHit;
            ts.t1_readEntry_d = needBypass ? newEnt : t0_bEnt.entryBits;
            ts.t1_cleanId_d = needBypass ? static_cast<uint8_t>(ts.enqPtr_q.value) : t0_cleanId;
            ts.forceWrite_d = CircularQueuePtr<BufEntries>::distanceBetween(ts.enqPtr_q, ts.deqPtr_q) > (BufEntries - 2u);
        }

        t1_fire_d = t0_fire_q;
        if (t0_fire_q) {
            t1_foldedHist_d = t0_train_q.utageMeta.foldedPathHistForTrain;
            t1_trainRead_d = t0_reads; t1_trainRes_d = t0_res;
            t1_misPredProvOH_d = t0_provOH; t1_needAlloc_d = t0_hasMis;
            t1_allocTaken_d = t0_allocTaken; t1_allocPos_d = misEntry.cfiPosition;
            t1_trainStartPc_d = t0_train_q.startPc;
        } else {
            t1_foldedHist_d = t1_foldedHist_q; t1_trainRead_d = t1_trainRead_q; t1_trainRes_d = t1_trainRes_q;
            t1_misPredProvOH_d = t1_misPredProvOH_q; t1_needAlloc_d = t1_needAlloc_q;
            t1_allocTaken_d = t1_allocTaken_q; t1_allocPos_d = t1_allocPos_q;
            t1_trainStartPc_d = t1_trainStartPc_q;
        }
    }

    void posedge() noexcept {
        for (auto& ts : tbl) {
            if (ts.sramWen) ts.sram[ts.sramWBank][ts.sramWInner] = ts.sramWData;
            ts.sramResp_q = ts.sramResp_d; ts.a1_bankOH_q = ts.a1_bankOH_d;
            ts.needCheckConflict_q = ts.needCheckConflict_d; ts.writeOHNext_q = ts.writeOHNext_d;
            ts.buf_q = ts.buf_d; ts.stValid_q = ts.stValid_d; ts.stDirty_q = ts.stDirty_d;
            ts.enqPtr_q = ts.enqPtr_d; ts.deqPtr_q = ts.deqPtr_d;
            ts.priorityMask_q = ts.priorityMask_d; ts.useful_q = ts.useful_d;
            ts.a1_firstHit_q = ts.a1_firstHit_d; ts.a1_entryHit_q = ts.a1_entryHit_d;
            ts.forceWrite_q = ts.forceWrite_d;
            ts.t1_fire_q = ts.t1_fire_d; ts.t1_trainIdx_q = ts.t1_trainIdx_d;
            ts.t1_hasHit_q = ts.t1_hasHit_d; ts.t1_utageHit_q = ts.t1_utageHit_d;
            ts.t1_readEntry_q = ts.t1_readEntry_d; ts.t1_cleanId_q = ts.t1_cleanId_d;
        }
        lowTick_q = lowTick_d; highTick_q = highTick_d;
        a1_readIdx_q = a1_readIdx_d; a2_readIdx_q = a2_readIdx_d; a3_readIdx_q = a3_readIdx_d;
        a2_predRead_q = a2_predRead_d; a3_predRead_q = a3_predRead_d;
        a2_posHit_q = a2_posHit_d; a3_posHit_q = a3_posHit_d;
        a2_foldedHist_q = a2_foldedHist_d; a2_fromAbtbPos_q = a2_fromAbtbPos_d;
        a2_useTableId_q = a2_useTableId_d; a2_takenVec_q = a2_takenVec_d; a2_hitVec_q = a2_hitVec_d;
        prevNotRedir_q = prevNotRedir_d;
        t0_fire_q = t0_fire_d; t0_train_q = t0_train_d;
        t1_fire_q = t1_fire_d; t1_foldedHist_q = t1_foldedHist_d;
        t1_trainRead_q = t1_trainRead_d; t1_trainRes_q = t1_trainRes_d;
        t1_misPredProvOH_q = t1_misPredProvOH_d; t1_needAlloc_q = t1_needAlloc_d;
        t1_allocTaken_q = t1_allocTaken_d; t1_allocPos_q = t1_allocPos_d;
        t1_trainStartPc_q = t1_trainStartPc_d;
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_FRONTEND_BPU_S1_PREDICTORS_HH__
