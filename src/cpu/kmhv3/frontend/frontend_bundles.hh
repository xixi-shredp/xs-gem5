#ifndef __CPU_KMHV3_FRONTEND_FRONTEND_BUNDLES_HH__
#define __CPU_KMHV3_FRONTEND_FRONTEND_BUNDLES_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct FrontendParams {
    static constexpr size_t XLEN = 64;
    static constexpr size_t VAddrBits = 50; // GPAddrBitsSv48x4 with HasHExtension=true, EnableSv48=true
    static constexpr size_t GuardedVAddrBits = 51;
    static constexpr size_t PAddrBits = 48;
    static constexpr size_t PAddrBitsMax = 56;
    static constexpr size_t PageOffsetWidth = 12;

    static constexpr size_t InstOffsetBits = 1;
    static constexpr size_t FetchBlockSize = 64;
    static constexpr size_t FetchBlockAlignSize = 32;
    static constexpr size_t FetchBlockAlignWidth = 5;
    static constexpr size_t FetchBlockInstNum = 32;
    static constexpr size_t FetchBlockInstOffsetWidth = 5;
    static constexpr size_t CfiPositionWidth = 5;
    static constexpr size_t FetchPorts = 2;

    static constexpr size_t FtqSize = 64;
    static constexpr size_t ResolveQueueSize = 16;
    static constexpr size_t ResolveEntryBranchNumber = 8;
    static constexpr size_t BpRunAheadDistance = 8;
    static constexpr size_t BpTrainStallLimit = 8;
    static constexpr size_t CommitQueueSize = 64;
    static constexpr size_t CommitWidth = 8;

    static constexpr size_t IBufferSize = 48;
    static constexpr size_t IBufferNumWriteBank = 4;
    static constexpr size_t IBufferNumReadBank = 8;
    static constexpr size_t IBufferEnqueueWidth = 36;
    static constexpr size_t DecodeWidth = 8;
    static constexpr size_t MemPredPCWidth = 10;

    static constexpr size_t ICacheSets = 256;
    static constexpr size_t ICacheWays = 4;
    static constexpr size_t ICacheBlockBytes = 64;
    static constexpr size_t ICacheBlockOffBits = 6;
    static constexpr size_t ICacheRowOffBits = 3;
    static constexpr size_t ICacheDataBanks = 8;
    static constexpr size_t ICacheIdxBits = 8;
    static constexpr size_t ICacheTagBits = 36;
    static constexpr size_t WayLookupSize = 32;
    static constexpr size_t NumFetchMshr = 4;
    static constexpr size_t NumPrefetchMshr = 10;
    static constexpr size_t NumAllMshr = 14;

    static constexpr size_t TlbCsrPortDelay = 1;
    static constexpr size_t CsrCtrlPortDelay = 2;
    static constexpr size_t SfencePortDelay = 2;
    static constexpr size_t WfiReqPortDelay = 1;
    static constexpr size_t WfiSafePortDelay = 1;
};

using FtqPtr = CircularQueuePtr<FrontendParams::FtqSize>;
using IBufPtr = CircularQueuePtr<FrontendParams::IBufferSize>;
using RasPtr = CircularQueuePtr<32>;

inline constexpr uint64_t maskBits(size_t w) noexcept {
    return (w >= 64) ? ~0ULL : ((1ULL << w) - 1ULL);
}

inline constexpr uint64_t signExt64(uint64_t val, size_t from_width) noexcept {
    uint64_t m = maskBits(from_width);
    val &= m;
    uint64_t sign_bit = 1ULL << (from_width - 1);
    return (val ^ sign_bit) - sign_bit;
}

inline constexpr uint64_t maskGuardedPc(uint64_t byte_addr) noexcept {
    return byte_addr & (maskBits(FrontendParams::GuardedVAddrBits) & ~1ULL);
}

inline constexpr uint64_t maskPc(uint64_t byte_addr) noexcept {
    return byte_addr & (maskBits(FrontendParams::VAddrBits) & ~1ULL);
}

inline constexpr uint64_t maskPAddr(uint64_t byte_addr) noexcept {
    return byte_addr & maskBits(FrontendParams::PAddrBits);
}

inline constexpr uint16_t xorFoldPc(uint64_t byte_pc) noexcept {
    uint64_t v = (byte_pc >> 1) & maskBits(49);
    uint16_t res = 0;
    for (int k = 0; k < 5; ++k) {
        res ^= static_cast<uint16_t>((v >> (k * 10)) & 0x3ffULL);
    }
    return res & 0x3ffu;
}

struct BranchAttribute {
    static constexpr uint8_t BT_None        = 0;
    static constexpr uint8_t BT_Conditional = 1;
    static constexpr uint8_t BT_Direct      = 2;
    static constexpr uint8_t BT_Indirect    = 3;

    static constexpr uint8_t RA_None       = 0;
    static constexpr uint8_t RA_Pop        = 1;
    static constexpr uint8_t RA_Push       = 2;
    static constexpr uint8_t RA_PopAndPush = 3;

    uint8_t branchType = BT_None;
    uint8_t rasAction  = RA_None;

    [[nodiscard]] constexpr bool isNone() const noexcept { return branchType == BT_None; }
    [[nodiscard]] constexpr bool isConditional() const noexcept { return branchType == BT_Conditional; }
    [[nodiscard]] constexpr bool isDirect() const noexcept { return branchType == BT_Direct; }
    [[nodiscard]] constexpr bool isIndirect() const noexcept { return branchType == BT_Indirect; }
    [[nodiscard]] constexpr bool isCall() const noexcept { return rasAction == RA_Push; }
    [[nodiscard]] constexpr bool isReturn() const noexcept { return rasAction == RA_Pop; }
    [[nodiscard]] constexpr bool isReturnAndCall() const noexcept { return rasAction == RA_PopAndPush; }
    [[nodiscard]] constexpr bool hasPop() const noexcept { return (rasAction & 1u) != 0; }
    [[nodiscard]] constexpr bool hasPush() const noexcept { return (rasAction & 2u) != 0; }
    [[nodiscard]] constexpr bool needIttage() const noexcept { return isIndirect() && !hasPop(); }

    constexpr bool operator==(const BranchAttribute& o) const noexcept {
        return branchType == o.branchType && rasAction == o.rasAction;
    }
    constexpr bool operator!=(const BranchAttribute& o) const noexcept {
        return !(*this == o);
    }

    static inline BranchAttribute decode(uint32_t inst) noexcept {
        bool is_rvc = (inst & 0x3u) != 0x3u;
        uint8_t bt = BT_None;
        if (is_rvc) {
            uint16_t x = static_cast<uint16_t>(inst & 0xffffu);
            uint16_t op = x & 0x3u;
            uint16_t f3 = (x >> 13) & 0x7u;
            if (x == 0x9002u) {
                bt = BT_None;
            } else if (op == 1u && f3 == 5u) {
                bt = BT_Direct;
            } else if (op == 2u && f3 == 4u && ((x >> 2) & 0x1fu) == 0u) {
                bt = BT_Indirect;
            } else if (op == 1u && (f3 == 6u || f3 == 7u)) {
                bt = BT_Conditional;
            }
        } else {
            uint32_t opc = inst & 0x7fu;
            uint32_t f3  = (inst >> 12) & 0x7u;
            if (opc == 0x6fu) bt = BT_Direct;
            else if (opc == 0x67u && f3 == 0u) bt = BT_Indirect;
            else if (opc == 0x63u) bt = BT_Conditional;
        }

        uint32_t rd = is_rvc ? ((inst >> 12) & 0x1u) : ((inst >> 7) & 0x1fu);
        uint32_t rs = is_rvc ? ((bt == BT_Direct) ? 0u : ((inst >> 7) & 0x1fu)) : ((inst >> 15) & 0x1fu);
        auto is_link = [](uint32_t r) { return r == 1u || r == 5u; };

        bool has_push = (bt == BT_Direct && is_link(rd) && !is_rvc) ||
                        (bt == BT_Indirect && is_link(rd));
        bool has_pop  = (bt == BT_Indirect && is_link(rs) && rd != rs);
        uint8_t ra = static_cast<uint8_t>((has_push ? 2u : 0u) | (has_pop ? 1u : 0u));
        return BranchAttribute{bt, ra};
    }
};

struct ExceptionType {
    static constexpr uint8_t None = 0;
    static constexpr uint8_t Pf   = 1;
    static constexpr uint8_t Gpf  = 2;
    static constexpr uint8_t Af   = 3;
    static constexpr uint8_t Ill  = 4;
    static constexpr uint8_t Hwe  = 5;

    uint8_t value = None;

    [[nodiscard]] constexpr bool isNone() const noexcept { return value == None; }
    [[nodiscard]] constexpr bool hasException() const noexcept { return value != None; }
    [[nodiscard]] constexpr bool isPf() const noexcept { return value == Pf; }
    [[nodiscard]] constexpr bool isGpf() const noexcept { return value == Gpf; }
    [[nodiscard]] constexpr bool isAf() const noexcept { return value == Af; }
    [[nodiscard]] constexpr bool isIll() const noexcept { return value == Ill; }
    [[nodiscard]] constexpr bool isHwe() const noexcept { return value == Hwe; }

    constexpr ExceptionType operator||(const ExceptionType& that) const noexcept {
        return hasException() ? *this : that;
    }

    static constexpr ExceptionType fromTileLink(bool corrupt, bool denied) noexcept {
        if (denied) return ExceptionType{Af};
        if (corrupt) return ExceptionType{Hwe};
        return ExceptionType{None};
    }

    static constexpr ExceptionType fromEcc(bool corrupt, bool en = true) noexcept {
        return (en && corrupt) ? ExceptionType{Hwe} : ExceptionType{None};
    }

    static constexpr ExceptionType fromRvcExpander(bool ill, bool en = true) noexcept {
        return (en && ill) ? ExceptionType{Ill} : ExceptionType{None};
    }
};

struct PseudoLRU {
    static inline size_t log2Ceil(size_t x) noexcept {
        if (x <= 1) return 0;
        return 64 - std::countl_zero(x - 1);
    }

    static inline uint64_t getNextState(uint64_t state, uint32_t touch_way, size_t tree_nways) noexcept {
        if (tree_nways <= 1) return 0ULL;
        if (tree_nways == 2) return (touch_way & 1u) ? 0ULL : 1ULL;

        size_t lg = log2Ceil(tree_nways);
        size_t right_nways = size_t{1} << (lg - 1);
        size_t left_nways  = tree_nways - right_nways;
        bool set_left_older = ((touch_way >> (lg - 1)) & 1u) == 0u;
        uint64_t right_state = (right_nways > 1) ? (state & maskBits(right_nways - 1)) : 0ULL;
        uint64_t left_state  = (left_nways > 1)
            ? ((state >> (right_nways - 1)) & maskBits(left_nways - 1))
            : 0ULL;

        if (left_nways > 1) {
            uint64_t next_left = set_left_older
                ? left_state
                : getNextState(left_state, touch_way & static_cast<uint32_t>(maskBits(log2Ceil(left_nways))), left_nways);
            uint64_t next_right = set_left_older
                ? getNextState(right_state, touch_way & static_cast<uint32_t>(maskBits(log2Ceil(right_nways))), right_nways)
                : right_state;
            return ((set_left_older ? 1ULL : 0ULL) << (tree_nways - 2)) |
                   (next_left << (right_nways - 1)) |
                   next_right;
        } else {
            uint64_t next_right = set_left_older
                ? getNextState(right_state, touch_way & static_cast<uint32_t>(maskBits(log2Ceil(right_nways))), right_nways)
                : right_state;
            return ((set_left_older ? 1ULL : 0ULL) << (tree_nways - 2)) | next_right;
        }
    }

    static inline uint32_t getReplaceWay(uint64_t state, size_t tree_nways) noexcept {
        if (tree_nways <= 1) return 0u;
        if (tree_nways == 2) return static_cast<uint32_t>(state & 1ULL);

        size_t lg = log2Ceil(tree_nways);
        size_t right_nways = size_t{1} << (lg - 1);
        size_t left_nways  = tree_nways - right_nways;
        bool left_older = ((state >> (tree_nways - 2)) & 1ULL) != 0ULL;
        uint64_t right_state = (right_nways > 1) ? (state & maskBits(right_nways - 1)) : 0ULL;
        uint64_t left_state  = (left_nways > 1)
            ? ((state >> (right_nways - 1)) & maskBits(left_nways - 1))
            : 0ULL;

        if (left_nways > 1) {
            uint32_t sub = left_older ? getReplaceWay(left_state, left_nways)
                                      : getReplaceWay(right_state, right_nways);
            return ((left_older ? 1u : 0u) << (lg - 1)) | sub;
        } else {
            uint32_t sub = left_older ? 0u : getReplaceWay(right_state, right_nways);
            return ((left_older ? 1u : 0u) << (lg - 1)) | sub;
        }
    }
};

struct TrueLRU4 {
    static inline uint8_t getNextState(uint8_t state, uint8_t touch_way) noexcept {
        uint8_t mr0 = static_cast<uint8_t>((state & 0x7u) << 1);
        uint8_t mr1 = static_cast<uint8_t>(((state >> 3) & 0x3u) << 2);
        uint8_t mr2 = static_cast<uint8_t>(((state >> 5) & 0x1u) << 3);
        uint8_t dec = static_cast<uint8_t>(1u << (touch_way & 3u));
        uint8_t n0 = (touch_way == 0u) ? 0u : static_cast<uint8_t>(mr0 | dec);
        uint8_t n1 = (touch_way == 1u) ? 0u : static_cast<uint8_t>(mr1 | dec);
        uint8_t n2 = (touch_way == 2u) ? 0u : static_cast<uint8_t>(mr2 | dec);
        return static_cast<uint8_t>(((n0 >> 1) & 0x7u) | (((n1 >> 2) & 0x3u) << 3) | (((n2 >> 3) & 0x1u) << 5));
    }

    static inline uint8_t getVictim(uint8_t state) noexcept {
        uint8_t mr0 = static_cast<uint8_t>((state & 0x7u) << 1);
        uint8_t mr1 = static_cast<uint8_t>(((state >> 3) & 0x3u) << 2);
        uint8_t mr2 = static_cast<uint8_t>(((state >> 5) & 0x1u) << 3);
        bool v1 = (((mr1 >> 2) & 0x3u) == 0x3u) && (((mr0 >> 1) & 1u) == 0u);
        bool v2 = (((mr2 >> 3) & 0x1u) == 0x1u) && (((mr0 >> 2) & 1u) == 0u) && (((mr1 >> 2) & 1u) == 0u);
        bool v3 = (((mr0 >> 3) & 1u) == 0u) && (((mr1 >> 3) & 1u) == 0u) && (((mr2 >> 3) & 1u) == 0u);
        if (v3) return 3u;
        if (v2) return 2u;
        if (v1) return 1u;
        return 0u;
    }
};

inline constexpr uint8_t getAlignBankIndex(uint64_t byte_pc) noexcept {
    return static_cast<uint8_t>((byte_pc >> 5) & 1u);
}

inline constexpr uint64_t getAlignedPc(uint64_t byte_pc) noexcept {
    return byte_pc & ~0x1fULL;
}

inline constexpr uint8_t getAlignedInstOffset(uint64_t byte_pc) noexcept {
    return static_cast<uint8_t>((byte_pc >> 1) & 0xfu);
}

inline constexpr uint8_t getAlignedPosition(uint64_t start_pc, uint8_t ftq_offset) noexcept {
    return static_cast<uint8_t>((ftq_offset + getAlignedInstOffset(start_pc)) & 0x1fu);
}

inline constexpr uint8_t getFtqOffset(uint64_t start_pc, uint8_t position) noexcept {
    return static_cast<uint8_t>((position - getAlignedInstOffset(start_pc)) & 0x1fu);
}

inline constexpr uint64_t getCfiPcFromOffset(uint64_t start_pc, uint8_t ftq_offset) noexcept {
    return maskPc(start_pc + (static_cast<uint64_t>(ftq_offset) << 1));
}

inline constexpr uint64_t getCfiPcFromPosition(uint64_t start_pc, uint8_t position) noexcept {
    return maskGuardedPc(getAlignedPc(start_pc) + (static_cast<uint64_t>(position & 0x1fu) << 1));
}

inline constexpr bool isCrossLineFast(uint64_t start_pc, uint8_t end_position) noexcept {
    return (((start_pc >> 5) & 1ULL) != 0ULL) && (((end_position >> 4) & 1u) != 0u);
}

inline constexpr std::array<uint8_t, 2> getICacheBankSel(uint64_t start_pc, uint8_t end_position) noexcept {
    uint8_t bank_low = static_cast<uint8_t>((start_pc >> 3) & 0x7u);
    bool cross = isCrossLineFast(start_pc, end_position);
    uint8_t bit2 = static_cast<uint8_t>(((start_pc >> 5) & 1u) ^ ((end_position >> 4) & 1u));
    uint8_t bank_high = static_cast<uint8_t>((bit2 << 2) | ((end_position >> 2) & 0x3u));
    uint8_t sel0 = 0, sel1 = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (i >= bank_low && (cross || i <= bank_high)) sel0 |= static_cast<uint8_t>(1u << i);
        if (cross && i <= bank_high) sel1 |= static_cast<uint8_t>(1u << i);
    }
    return {sel0, sel1};
}

struct RasRedirectMeta {
    uint8_t ssp = 0;
    uint8_t sctr = 0;
    RasPtr tosw{};
    RasPtr tosr{};
    RasPtr nos{};
    uint64_t topRetAddr = 0;
};

struct RasCommitMeta {
    uint8_t ssp = 0;
    RasPtr tosw{};
};

struct PhrMeta {
    uint16_t phrPtrValue = 0;
    bool phrPtrFlag = false;
    uint16_t phrLowBits = 0;
};

struct CommonHRRedirectMeta {
    uint32_t ghr = 0;
    uint16_t bw = 0;
    uint16_t imli = 0;
    uint8_t hitMask = 0;
    std::array<BranchAttribute, 8> attribute{};
    std::array<uint8_t, 8> position{};
};

struct CommonHRResolveMeta {
    bool valid = false;
    uint32_t ghr = 0;
    uint16_t bw = 0;
    uint16_t imli = 0;
};

struct MainBtbMetaEntry {
    bool rawHit = false;
    BranchAttribute attribute{};
    uint8_t position = 0;
    uint8_t counter = 0;

    [[nodiscard]] bool hit(uint8_t cfi_pos) const noexcept {
        return rawHit && position == cfi_pos;
    }
};

struct TageMetaEntry {
    bool useProvider = false;
    bool hasProvider = false;
    bool hasAlt = false;
    uint8_t providerTableIdx = 0;
    uint8_t providerWayIdx = 0;
    uint8_t providerTakenCtr = 0;
    uint8_t providerUsefulCtr = 0;
    bool altOrBasePred = false;
    bool altConf = false;
};

struct ScMetaBundle {
    std::array<uint8_t, 8> scBiasLowerBits{};
    uint8_t scPred = 0;
    uint8_t tagePred = 0;
    std::array<uint8_t, 8> tageCtr{};
    uint8_t tagePredValid = 0;
    uint8_t useScPred = 0;
    uint8_t sumAboveThres = 0;
};

struct IttageMetaBundle {
    bool valid = false;
    bool providerValid = false;
    uint8_t providerBits = 0;
    bool altProviderValid = false;
    uint8_t altProviderBits = 0;
    bool altDiffers = false;
    uint8_t providerUsefulCnt = 0;
    uint8_t providerCnt = 0;
    uint8_t altProviderCnt = 0;
    bool allocateValid = false;
    uint8_t allocateBits = 0;
    uint64_t providerTarget = 0;
    uint64_t altProviderTarget = 0;
};

struct BpuRedirectMeta {
    PhrMeta phr{};
    RasRedirectMeta ras{};
    CommonHRRedirectMeta commonHRMeta{};
};

struct PhrBits {
    static constexpr size_t NumBits  = 532;
    static constexpr size_t NumWords = 9; // 9 * 64 = 576 >= 532
    std::array<uint64_t, NumWords> w{};

    constexpr bool getBit(size_t i) const noexcept {
        if (i >= NumBits) return false;
        return ((w[i >> 6] >> (i & 63u)) & 1ULL) != 0ULL;
    }

    constexpr void setBit(size_t i, bool v) noexcept {
        if (i >= NumBits) return;
        if (v) w[i >> 6] |= (1ULL << (i & 63u));
        else   w[i >> 6] &= ~(1ULL << (i & 63u));
    }

    constexpr void maskTop() noexcept {
        w[8] &= ((1ULL << (NumBits - 512)) - 1ULL);
    }

    constexpr PhrBits shiftLeft2Xor15(uint16_t hash15) const noexcept {
        PhrBits out{};
        uint64_t carry = 0;
        for (size_t k = 0; k < NumWords; ++k) {
            uint64_t cur = w[k];
            out.w[k] = (cur << 2) | carry;
            carry = (cur >> 62) & 0x3ULL;
        }
        out.w[0] ^= static_cast<uint64_t>(hash15 & 0x7fffu);
        out.maskTop();
        return out;
    }

    constexpr uint32_t foldHist(size_t folded_len, size_t hist_len) const noexcept {
        if (hist_len == 0 || folded_len == 0) return 0u;
        uint32_t res = 0;
        for (size_t pos = 0; pos < hist_len; pos += folded_len) {
            size_t chunk_w = (pos + folded_len <= hist_len) ? folded_len : (hist_len - pos);
            uint32_t chunk = 0;
            for (size_t b = 0; b < chunk_w; ++b) {
                if (getBit(pos + b)) chunk |= (1u << b);
            }
            res ^= chunk;
        }
        return res & static_cast<uint32_t>(maskBits(folded_len));
    }
};

struct MicroTageAbtbResult {
    bool valid = false;
    bool baseTaken = false;
    bool baseIsStrongBias = false;
    bool hit = false;
    bool predTaken = false;
    uint8_t tableId = 0;
    uint8_t cfiPosition = 0;
    uint8_t takenCtr = 0;
};

struct MicroTageMetaBundle {
    std::array<uint16_t, 2> readIndex{0, 0};
    std::array<MicroTageAbtbResult, 4> abtbResult{};
    PhrBits foldedPathHistForTrain{};
};

struct BpuResolveMeta {
    MicroTageMetaBundle utage{};
    std::array<std::array<MainBtbMetaEntry, 4>, 2> mbtb{};
    std::array<TageMetaEntry, 8> tage{};
    ScMetaBundle sc{};
    IttageMetaBundle ittage{};
    PhrMeta phr{};
    CommonHRResolveMeta commonHR{};
};

struct BpuCommitMeta {
    RasCommitMeta ras{};
};

struct BpuPredictionBundle {
    uint64_t startPc = 0;
    uint64_t target = 0;
    bool taken = false;
    uint8_t endPosition = 0;
    bool s3Override = false;
};

struct BpuRedirectBundle {
    uint64_t cfiPc = 0;
    uint64_t target = 0;
    bool taken = false;
    BranchAttribute attribute{};
    BpuRedirectMeta meta{};
};

struct BranchInfoBundle {
    uint8_t cfiPosition = 0;
    bool taken = false;
    bool mispredict = false;
    uint64_t target = 0;
    BranchAttribute attribute{};
};

struct BpuTrainBundle {
    uint64_t startPc = 0;
    BpuResolveMeta meta{};
    std::array<Valid<BranchInfoBundle>, FrontendParams::ResolveEntryBranchNumber> branches{};
};

struct BpuCommitBundle {
    BpuCommitMeta meta{};
    BranchAttribute attribute{};
};

namespace TopDownReason {
    static constexpr uint32_t NoStall                = 0;
    static constexpr uint32_t OverrideBubble         = 1;
    static constexpr uint32_t FtqUpdateBubble        = 2;
    static constexpr uint32_t TAGEMissBubble         = 3;
    static constexpr uint32_t SCMissBubble           = 4;
    static constexpr uint32_t ITTAGEMissBubble       = 5;
    static constexpr uint32_t RASMissBubble          = 6;
    static constexpr uint32_t MemVioRedirectBubble   = 7;
    static constexpr uint32_t OtherRedirectBubble    = 8;
    static constexpr uint32_t FtqFullStall           = 9;
    static constexpr uint32_t ICacheMissBubble       = 10;
    static constexpr uint32_t ITLBMissBubble         = 11;
    static constexpr uint32_t BTBMissBubble          = 12;
    static constexpr uint32_t FetchFragBubble        = 13;
    static constexpr uint32_t FrontendOtherCoreStall = 14;
    static constexpr uint32_t NumStallReasons        = 76;
}

struct BackendRedirectTopdown {
    bool backendRedirect = false;
    bool controlFlowRedirect = false;
    bool memoryViolationRedirect = false;
    bool btbMissBubble = false;
    bool tageMissBubble = false;
    bool scMissBubble = false;
    bool ittageMissBubble = false;
    bool rasMissBubble = false;
};

struct FrontendTopDownBundle {
    uint32_t reasons = 0;
    uint8_t stallWidth = 0;

    inline void backendRedirectOverride(const BackendRedirectTopdown& br) noexcept {
        if (br.backendRedirect) {
            if (br.controlFlowRedirect) {
                auto setBit = [&](uint32_t bit, bool v) {
                    if (v) reasons |= (1u << bit);
                    else   reasons &= ~(1u << bit);
                };
                setBit(TopDownReason::BTBMissBubble,    br.btbMissBubble);
                setBit(TopDownReason::TAGEMissBubble,   br.tageMissBubble);
                setBit(TopDownReason::SCMissBubble,     br.scMissBubble);
                setBit(TopDownReason::ITTAGEMissBubble, br.ittageMissBubble);
                setBit(TopDownReason::RASMissBubble,    br.rasMissBubble);
            } else if (br.memoryViolationRedirect) {
                reasons |= (1u << TopDownReason::MemVioRedirectBubble);
            } else {
                reasons |= (1u << TopDownReason::OtherRedirectBubble);
            }
        }
    }
};

struct PrefetchReqBundle {
    uint64_t startVAddr = 0;
    uint64_t nextLineVAddr = 0;
    std::array<uint8_t, 2> vSetIdx{0, 0};
    bool isCrossLine = false;
    FtqPtr ftqIdx{};
    ExceptionType backendException{};
    bool isSoftPrefetch = false;
};

struct FtqToPrefetchBundle {
    std::array<PrefetchReqBundle, 2> req{};
    uint8_t twoPrefetchCase = 0;
};

struct FtqFetchRequest {
    bool valid = false;
    std::array<uint64_t, 2> vAddr{0, 0};
    bool taken = false;
    uint8_t endPosition = 0;
    std::array<uint8_t, 2> bankSel{0, 0};
    FtqPtr ftqIdx{};
    std::array<uint8_t, 2> vSetIdx{0, 0};
    bool hasBackendException = false;
    bool hasSatpFlush = false;
};

struct FtqToMainPipeBundle {
    std::array<FtqFetchRequest, 2> req{};
};

struct BpuFlushInfo {
    bool s3Valid = false;
    FtqPtr s3Bits{};

    [[nodiscard]] bool shouldFlushByStage3(const FtqPtr& idx, bool valid) const noexcept {
        return valid && s3Valid && !(s3Bits > idx);
    }
};

struct MainPipeToIfuReq {
    bool valid = false;
    uint64_t startVAddr = 0;
    FtqPtr ftqIdx{};
    bool takenCfiOffsetValid = false;
    uint8_t takenCfiOffsetBits = 0;
    uint32_t range = 0;
    uint8_t size = 0;
    std::array<uint64_t, 8> data{};
    uint32_t maybeRvcMap = 0;
    bool perfIsCrossLine = false;

    ExceptionType exception{};
    bool pmpMmio = false;
    bool isBackendException = false;
    bool hasSatpFlush = false;
    bool isForVSnonLeafPTE = false;
    uint8_t itlbPbmt = 0;
    uint64_t pAddr = 0;
    uint64_t gpAddr = 0;

    [[nodiscard]] bool isUncache() const noexcept {
        return pmpMmio || (itlbPbmt == 1u || itlbPbmt == 2u);
    }
};

struct FrontendRedirect {
    FtqPtr ftqIdx{};
    uint64_t pc = 0;
    bool taken = false;
    uint8_t ftqOffset = 0;
    bool isRVC = false;
    BranchAttribute attribute{};
    uint64_t target = 0;
    bool canTrain = false;
};

struct FetchToIBufferBundle {
    std::array<uint32_t, FrontendParams::IBufferEnqueueWidth> instrs{};
    uint64_t valid = 0;
    uint64_t enqEnable = 0;
    uint64_t isRvc = 0;
    std::array<uint16_t, FrontendParams::IBufferEnqueueWidth> foldpc{};
    std::array<uint8_t, FrontendParams::IBufferEnqueueWidth> endOffset{};
    uint64_t predTakenMask = 0;
    uint64_t fixedTakenMask = 0;

    ExceptionType exceptionType{};
    bool isBackendException = false;
    bool hasSatpFlush = false;
    bool exceptionCrossPage = false;
    uint64_t exceptionMask = 0;

    std::array<uint8_t, FrontendParams::IBufferEnqueueWidth> triggered{};
    uint64_t isLastInFtqEntry = 0;
    std::array<uint64_t, FrontendParams::IBufferEnqueueWidth> pc{};
    IBufPtr prevIBufEnqPtr{};
    uint8_t prevInstrCount = 0;
    std::array<FtqPtr, FrontendParams::IBufferEnqueueWidth> ftqPtr{};
    FrontendTopDownBundle topdownInfo{};
};

struct VTypeVal {
    bool illegal = true;
    bool vma = false;
    bool vta = false;
    uint8_t vsew = 0;
    uint8_t vlmul = 0;
};

struct FrontendPortIO {
    bool icache_ctrl_a_ready = false;
    bool icache_ctrl_a_valid = false;
    uint8_t icache_ctrl_a_opcode = 0;
    uint8_t icache_ctrl_a_size = 0;
    uint8_t icache_ctrl_a_source = 0;
    uint32_t icache_ctrl_a_address = 0;
    uint8_t icache_ctrl_a_mask = 0;
    uint64_t icache_ctrl_a_data = 0;
    bool icache_ctrl_d_ready = false;
    bool icache_ctrl_d_valid = false;
    uint8_t icache_ctrl_d_opcode = 0;
    uint8_t icache_ctrl_d_size = 0;
    uint8_t icache_ctrl_d_source = 0;
    uint64_t icache_ctrl_d_data = 0;

    bool icache_a_ready = false;
    bool icache_a_valid = false;
    uint8_t icache_a_source = 0;
    uint64_t icache_a_address = 0;
    uint8_t icache_a_user_alias = 0;
    bool icache_d_valid = false;
    uint8_t icache_d_opcode = 0;
    uint8_t icache_d_size = 0;
    uint8_t icache_d_source = 0;
    bool icache_d_denied = false;
    std::array<uint64_t, 4> icache_d_data{0, 0, 0, 0};
    bool icache_d_corrupt = false;

    bool uncache_a_ready = false;
    bool uncache_a_valid = false;
    uint64_t uncache_a_address = 0;
    bool uncache_a_user_memPageType_NC = false;
    bool uncache_a_user_memBackType_MM = false;
    bool uncache_d_valid = false;
    bool uncache_d_source = false;
    bool uncache_d_denied = false;
    uint64_t uncache_d_data = 0;
    bool uncache_d_corrupt = false;

    uint8_t hartId = 0;
    uint64_t reset_vector_addr = 0x10000000ULL >> 1;

    bool sfence_valid = false;
    bool sfence_rs1 = false;
    bool sfence_rs2 = false;
    uint64_t sfence_addr = 0;
    uint16_t sfence_id = 0;
    bool sfence_hv = false;
    bool sfence_hg = false;
    bool fencei = false;

    bool ptw_req_0_ready = false;
    bool ptw_req_0_valid = false;
    uint64_t ptw_req_0_vpn = 0;
    uint8_t ptw_req_0_s2xlate = 0;
    bool ptw_resp_ready = false;
    bool ptw_resp_valid = false;
    uint8_t ptw_resp_s2xlate = 0;
    uint64_t ptw_resp_s1_entry_tag = 0;
    uint16_t ptw_resp_s1_entry_asid = 0;
    uint16_t ptw_resp_s1_entry_vmid = 0;
    bool ptw_resp_s1_entry_n = false;
    uint8_t ptw_resp_s1_entry_pbmt = 0;
    bool ptw_resp_s1_entry_perm_d = false;
    bool ptw_resp_s1_entry_perm_a = false;
    bool ptw_resp_s1_entry_perm_g = false;
    bool ptw_resp_s1_entry_perm_u = false;
    bool ptw_resp_s1_entry_perm_x = false;
    bool ptw_resp_s1_entry_perm_w = false;
    bool ptw_resp_s1_entry_perm_r = false;
    uint8_t ptw_resp_s1_entry_level = 0;
    bool ptw_resp_s1_entry_v = false;
    uint64_t ptw_resp_s1_entry_ppn = 0;
    uint8_t ptw_resp_s1_addr_low = 0;
    std::array<uint8_t, 8> ptw_resp_s1_ppn_low{};
    std::array<bool, 8> ptw_resp_s1_valididx{};
    std::array<bool, 8> ptw_resp_s1_pteidx{};
    bool ptw_resp_s1_pf = false;
    bool ptw_resp_s1_af = false;
    uint64_t ptw_resp_s2_entry_tag = 0;
    uint16_t ptw_resp_s2_entry_vmid = 0;
    bool ptw_resp_s2_entry_n = false;
    uint8_t ptw_resp_s2_entry_pbmt = 0;
    bool ptw_resp_s2_entry_perm_d = false;
    bool ptw_resp_s2_entry_perm_a = false;
    bool ptw_resp_s2_entry_perm_g = false;
    bool ptw_resp_s2_entry_perm_u = false;
    bool ptw_resp_s2_entry_perm_x = false;
    bool ptw_resp_s2_entry_perm_w = false;
    bool ptw_resp_s2_entry_perm_r = false;
    uint8_t ptw_resp_s2_entry_level = 0;
    uint64_t ptw_resp_s2_entry_ppn = 0;
    bool ptw_resp_s2_gpf = false;
    bool ptw_resp_s2_gaf = false;

    struct CfOut {
        bool valid = false;
        uint32_t instr = 0;
        uint64_t pc = 0;
        uint16_t foldpc = 0;
        bool exceptionVec_20 = false;
        bool exceptionVec_19 = false;
        bool exceptionVec_12 = false;
        bool exceptionVec_2  = false;
        bool exceptionVec_1  = false;
        bool satpFlushFirstFetchFault = false;
        bool backendException = false;
        uint8_t trigger = 0xfu;
        bool isRvc = false;
        bool fixedTaken = false;
        bool predTaken = false;
        bool crossPageIPFFix = false;
        bool ftqPtr_flag = false;
        uint8_t ftqPtr_value = 0;
        uint8_t ftqOffset = 0;
        bool isLastInFtqEntry = false;
        VTypeVal vtype{};
        VTypeVal specvtype{};
    };
    std::array<CfOut, FrontendParams::DecodeWidth> cfVec{};
    std::array<uint8_t, FrontendParams::DecodeWidth> stallReason{};

    bool fromFtq_wen = false;
    uint8_t fromFtq_ftqIdx = 0;
    uint64_t fromFtq_startPc_addr = 0;
    bool fromIfu_gpAddrMem_wen = false;
    uint8_t fromIfu_gpAddrMem_waddr = 0;
    uint64_t fromIfu_gpAddrMem_wdata_gpaddr = 0;
    bool fromIfu_gpAddrMem_wdata_isForVSnonLeafPTE = false;

    bool toFtq_redirect_valid = false;
    bool toFtq_redirect_ftqIdx_flag = false;
    uint8_t toFtq_redirect_ftqIdx_value = 0;
    uint64_t toFtq_redirect_pc = 0;
    bool toFtq_redirect_taken = false;
    uint8_t toFtq_redirect_ftqOffset = 0;
    bool toFtq_redirect_isRVC = false;
    uint8_t toFtq_redirect_branchType = 0;
    uint8_t toFtq_redirect_rasAction = 0;
    uint64_t toFtq_redirect_target = 0;
    bool toFtq_redirect_level = false;
    bool toFtq_redirect_backendIGPF = false;
    bool toFtq_redirect_backendIPF = false;
    bool toFtq_redirect_backendIAF = false;
    bool toFtq_redirect_interrupt = false;
    bool toFtq_redirect_isMisPred = false;
    bool toFtq_redirect_satpFlush = false;
    bool toFtq_redirect_debugIsCtrl = false;
    bool toFtq_redirect_debugIsMemVio = false;

    bool toFtq_ftqIdxAhead_valid = false;
    bool toFtq_ftqIdxAhead_flag = false;
    uint8_t toFtq_ftqIdxAhead_value = 0;

    struct ResolveIn {
        bool valid = false;
        bool ftqIdx_flag = false;
        uint8_t ftqIdx_value = 0;
        uint8_t ftqOffset = 0;
        uint64_t pc_addr = 0;
        uint64_t target_addr = 0;
        bool taken = false;
        bool mispredict = false;
        uint8_t branchType = 0;
        uint8_t rasAction = 0;
    };
    std::array<ResolveIn, 3> toFtq_resolve{};

    bool toFtq_commit_valid = false;
    bool toFtq_commit_flag = false;
    uint8_t toFtq_commit_value = 0;

    struct CallRetCommitIn {
        bool valid = false;
        uint8_t rasAction = 0;
        uint8_t ftqPtr_value = 0;
    };
    std::array<CallRetCommitIn, 8> toFtq_callRetCommit{};

    bool toIBuf_decodeCanAccept = false;
    bool toIBuf_resumingVType = false;
    bool toIBuf_walkToArchVType = false;
    bool toIBuf_walkVType_valid = false;
    VTypeVal toIBuf_walkVType_bits{false, false, false, 0, 0};
    VTypeVal toIBuf_vsetvlVType{false, false, false, 0, 0};
    bool toIBuf_commitVType_valid = false;
    VTypeVal toIBuf_commitVType_bits{false, false, false, 0, 0};
    bool toIBuf_commitVType_hasVsetvl = false;

    bool backendEmpty = false;
    bool wfi_wfiReq = false;
    bool wfi_wfiSafe = false;

    std::array<bool, 3> softPrefetch_valid{false, false, false};
    std::array<uint64_t, 3> softPrefetch_vaddr{0, 0, 0};

    bool error_ecc_valid = false;
    uint64_t error_ecc_bits = 0;

    uint8_t tlbCsr_satp_mode = 0;
    uint16_t tlbCsr_satp_asid = 0;
    uint64_t tlbCsr_satp_ppn = 0;
    bool tlbCsr_satp_changed = false;
    uint8_t tlbCsr_vsatp_mode = 0;
    uint16_t tlbCsr_vsatp_asid = 0;
    uint64_t tlbCsr_vsatp_ppn = 0;
    bool tlbCsr_vsatp_changed = false;
    uint8_t tlbCsr_hgatp_mode = 0;
    uint16_t tlbCsr_hgatp_vmid = 0;
    uint64_t tlbCsr_hgatp_ppn = 0;
    bool tlbCsr_hgatp_changed = false;
    bool tlbCsr_mbmc_BME = false;
    bool tlbCsr_mbmc_CMODE = false;
    bool tlbCsr_mbmc_BCLEAR = false;
    uint64_t tlbCsr_mbmc_BMA = 0;
    bool tlbCsr_priv_mxr = false;
    bool tlbCsr_priv_sum = false;
    bool tlbCsr_priv_vmxr = false;
    bool tlbCsr_priv_vsum = false;
    bool tlbCsr_priv_virt = false;
    bool tlbCsr_priv_virt_changed = false;
    bool tlbCsr_priv_spvp = false;
    uint8_t tlbCsr_priv_imode = 3;
    uint8_t tlbCsr_priv_dmode = 3;
    bool tlbCsr_priv_debug = false;
    bool tlbCsr_mPBMTE = false;
    bool tlbCsr_hPBMTE = false;
    uint8_t tlbCsr_pmm_mseccfg = 0;
    uint8_t tlbCsr_pmm_menvcfg = 0;
    uint8_t tlbCsr_pmm_henvcfg = 0;
    uint8_t tlbCsr_pmm_hstatus = 0;
    uint8_t tlbCsr_pmm_senvcfg = 0;

    bool csrCtrl_l1I_pf_enable = false;
    bool csrCtrl_ubtbEnable = false;
    bool csrCtrl_abtbEnable = false;
    bool csrCtrl_mbtbEnable = false;
    bool csrCtrl_tageEnable = false;
    bool csrCtrl_scEnable = false;
    bool csrCtrl_ittageEnable = false;
    bool csrCtrl_distribute_csr_w_valid = false;
    uint16_t csrCtrl_distribute_csr_w_addr = 0;
    uint64_t csrCtrl_distribute_csr_w_data = 0;
    bool csrCtrl_fsIsOff = false;

    bool csrCtrl_trigger_tUpdate_valid = false;
    uint8_t csrCtrl_trigger_tUpdate_addr = 0;
    uint8_t csrCtrl_trigger_tUpdate_matchType = 0;
    bool csrCtrl_trigger_tUpdate_select = false;
    uint8_t csrCtrl_trigger_tUpdate_action = 0;
    bool csrCtrl_trigger_tUpdate_chain = false;
    uint64_t csrCtrl_trigger_tUpdate_tdata2 = 0;
    std::array<bool, 4> csrCtrl_trigger_tEnableVec{false, false, false, false};
    bool csrCtrl_trigger_debugMode = false;
    bool csrCtrl_trigger_triggerCanRaiseBpExp = false;

    bool resetInFrontend = true;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_FRONTEND_FRONTEND_BUNDLES_HH__
