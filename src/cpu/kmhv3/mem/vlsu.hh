#ifndef __CPU_KMHV3_MEM_VLSU_HH__
#define __CPU_KMHV3_MEM_VLSU_HH__

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/lsq.hh"

namespace gem5::kmhv3 {

// ============================================================================
// VLSU Decode & Data Manipulation Helpers (1:1 with VecCommon.scala & package.scala)
// ============================================================================
namespace VlsuOp {
    static constexpr uint16_t VLE   = 0b010000000U; // 0x080
    static constexpr uint16_t VLR   = 0b010001000U; // 0x088 (whole reg load)
    static constexpr uint16_t VLM   = 0b010001011U; // 0x08B (mask load)
    static constexpr uint16_t VLEFF = 0b010010000U; // 0x090 (fault-only-first)
    static constexpr uint16_t VLUXE = 0b010100000U; // 0x0A0
    static constexpr uint16_t VLSE  = 0b011000000U; // 0x0C0
    static constexpr uint16_t VLOXE = 0b011100000U; // 0x0E0

    static constexpr uint16_t VSE   = 0b100000000U; // 0x100
    static constexpr uint16_t VSR   = 0b100001000U; // 0x108 (whole reg store)
    static constexpr uint16_t VSM   = 0b100001011U; // 0x10B (mask store)
    static constexpr uint16_t VSUXE = 0b100100000U; // 0x120
    static constexpr uint16_t VSSE  = 0b101000000U; // 0x140
    static constexpr uint16_t VSOXE = 0b101100000U; // 0x160

    static constexpr uint32_t VlduExcpMask =
        (1U << ExcpIdx::breakPoint) |
        (1U << ExcpIdx::loadAddrMisaligned) |
        (1U << ExcpIdx::loadAccessFault) |
        (1U << ExcpIdx::loadPageFault) |
        (1U << ExcpIdx::hardwareError) |
        (1U << ExcpIdx::loadGuestPageFault);

    static constexpr uint32_t VstuExcpMask =
        (1U << ExcpIdx::breakPoint) |
        (1U << ExcpIdx::storeAddrMisaligned) |
        (1U << ExcpIdx::storeAccessFault) |
        (1U << ExcpIdx::storePageFault) |
        (1U << ExcpIdx::hardwareError) |
        (1U << ExcpIdx::storeGuestPageFault);

    inline constexpr bool isVecLd(uint16_t op) noexcept { return ((op >> 7) & 0x3U) == 0b01U; }
    inline constexpr bool isVecSt(uint16_t op) noexcept { return ((op >> 7) & 0x3U) == 0b10U; }
    inline constexpr bool hasVecXor(uint16_t op) noexcept { return (((op >> 8) & 1U) ^ ((op >> 7) & 1U)) != 0U; }
    inline constexpr bool isUnitStride(uint16_t op) noexcept { return ((op >> 5) & 0x3U) == 0b00U; }
    inline constexpr bool isAllUS(uint16_t op) noexcept { return isUnitStride(op) && hasVecXor(op); }
    inline constexpr bool isWhole(uint16_t op) noexcept {
        return isUnitStride(op) && ((op & 0x1FU) == 0b01000U) && hasVecXor(op);
    }
    inline constexpr bool isMasked(uint16_t op) noexcept {
        return isUnitStride(op) && ((op & 0x1FU) == 0b01011U) && hasVecXor(op);
    }
    inline constexpr bool isStrided(uint16_t op) noexcept {
        return (((op >> 5) & 0x3U) == 0b10U) && hasVecXor(op);
    }
    inline constexpr bool isIndexed(uint16_t op) noexcept {
        return (((op >> 5) & 0x1U) != 0U) && hasVecXor(op);
    }
    inline constexpr bool isFof(uint16_t op) noexcept {
        return isVecLd(op) && (((op >> 4) & 0x1U) != 0U);
    }
    inline constexpr bool isVsegls(uint64_t fuType) noexcept {
        return (fuType & (MemFuTypeOH::VSEGLDU | MemFuTypeOH::VSEGSTU)) != 0ULL;
    }

    inline constexpr int8_t asSInt3(uint8_t v) noexcept {
        uint8_t m = v & 0x7U;
        return static_cast<int8_t>((m & 0x4U) ? (m | 0xF8U) : m);
    }

    inline constexpr __uint128_t pack128(uint64_t lo, uint64_t hi) noexcept {
        return (static_cast<__uint128_t>(hi) << 64) | static_cast<__uint128_t>(lo);
    }
    inline constexpr uint64_t lo64(__uint128_t v) noexcept { return static_cast<uint64_t>(v); }
    inline constexpr uint64_t hi64(__uint128_t v) noexcept { return static_cast<uint64_t>(v >> 64); }

    // Exact 128-bit mask for [0..n) matching VLSplitPipelineImp.sv:575-586
    inline constexpr __uint128_t uintToMask128(uint32_t n) noexcept {
        if (n == 0U) return 0;
        if (n >= 128U) return ~static_cast<__uint128_t>(0);
        return (static_cast<__uint128_t>(1) << n) - static_cast<__uint128_t>(1);
    }

    inline constexpr uint8_t genUSWholeEmul(uint8_t nf) noexcept {
        switch (nf & 0x7U) {
            case 0: return 0;
            case 1: return 1;
            case 3: return 2;
            case 7: return 3;
            default: return 0;
        }
    }

    inline constexpr uint16_t genUopByteMask(uint16_t flowMask, uint8_t alignedType) noexcept {
        switch (alignedType & 0x7U) {
            case 0: return flowMask;
            case 1: {
                uint16_t r = 0;
                for (int i = 0; i < 8; ++i) if ((flowMask >> i) & 1U) r |= static_cast<uint16_t>(0x3U << (2 * i));
                return r;
            }
            case 2: {
                uint16_t r = 0;
                for (int i = 0; i < 4; ++i) if ((flowMask >> i) & 1U) r |= static_cast<uint16_t>(0xFU << (4 * i));
                return r;
            }
            case 3: {
                uint16_t r = 0;
                for (int i = 0; i < 2; ++i) if ((flowMask >> i) & 1U) r |= static_cast<uint16_t>(0xFFU << (8 * i));
                return r;
            }
            default:
                return (flowMask & 1U) ? 0xFFFFU : 0U;
        }
    }

    inline constexpr uint16_t genVWmask128(uint64_t addr, uint8_t sizeEncode) noexcept {
        uint32_t base = 0;
        switch (sizeEncode & 0x7U) {
            case 0: base = 0x1U; break;
            case 1: base = 0x3U; break;
            case 2: base = 0xFU; break;
            case 3: base = 0xFFU; break;
            default: base = 0U; break;
        }
        return static_cast<uint16_t>((base << (addr & 0xFULL)) & 0xFFFFU);
    }

    inline constexpr uint8_t genFirstUnmask16(uint16_t mask) noexcept {
        if (mask == 0U) return 0U;
        return static_cast<uint8_t>(std::countr_zero(mask));
    }

    inline RobPtr352 toRobPtr352(const RobPtr &p) noexcept {
        return RobPtr352(p.flag, p.value);
    }
    inline RobPtr fromRobPtr352(const RobPtr352 &p) noexcept {
        return RobPtr{p.flag, static_cast<uint16_t>(p.value)};
    }
    inline FtqPtr64 toFtqPtr64(const FtqPtr &p) noexcept {
        return FtqPtr64(p.flag, p.value);
    }
    inline LqPtr120 toLqPtr120(const LqPtr &p) noexcept {
        return LqPtr120(p.flag, p.value);
    }
    inline LqPtr fromLqPtr120(const LqPtr120 &p) noexcept {
        return LqPtr{p.flag, static_cast<uint8_t>(p.value)};
    }
} // namespace VlsuOp

// ============================================================================
// VlsuUopMeta: Exact VPU / DynInst metadata carried through VSplit & VMergeBuffer
// ============================================================================
struct VlsuUopMeta {
    uint64_t       fuType            = 0;
    uint16_t       fuOpType          = 0;
    RobPtr352      robIdx            = {};
    uint8_t        uopIdx            = 0;
    bool           lastUop           = false;
    uint16_t       numUops           = 1;
    uint8_t        pdest             = 0;
    uint8_t        pdestVl           = 0;
    bool           vecWen            = false;
    bool           v0Wen             = false;
    bool           vlWen             = false;
    uint8_t        trigger           = 0; // 4b: 0 on EnqConnect
    uint32_t       exceptionVec      = 0;
    FtqPtr64       ftqPtr            = {};
    uint8_t        ftqOffset         = 0;
    uint8_t        numLsElem         = 0;
    LqPtr120       lqIdx             = {};
    MultiFlagSqPtr sqIdx             = {};

    bool           vpu_vill          = false;
    bool           vpu_vma           = false;
    bool           vpu_vta           = false;
    uint8_t        vpu_vsew          = 0;
    uint8_t        vpu_vlmul         = 0;
    bool           vpu_vm            = false;
    uint8_t        vpu_vstart        = 0;
    uint8_t        vpu_vuopIdx       = 0;
    bool           vpu_lastUop       = false;
    __uint128_t    vpu_vmask         = 0;
    uint8_t        vpu_vl            = 0;
    uint8_t        vpu_nf            = 0;
    uint8_t        vpu_veew          = 0;
    bool           vpu_isMove        = false;
    bool           vpu_isDependOldVd = false;
    bool           vpu_isWritePartVd = false;
    bool           vpu_isVleff       = false;
    uint16_t       vpu_maskVecGen    = 0;
};

inline VlsuUopMeta issueToVlsuUop(const VecMemIssueBundle &in) noexcept {
    VlsuUopMeta u{};
    u.fuType            = in.fuType;
    u.fuOpType          = in.fuOpType;
    u.robIdx            = VlsuOp::toRobPtr352(in.robIdx);
    u.uopIdx            = in.vpu_vuopIdx;
    u.lastUop           = in.vpu_lastUop;
    u.pdest             = in.pdest;
    u.pdestVl           = in.pdestVl;
    u.vecWen            = in.vecWen;
    u.v0Wen             = in.v0Wen;
    u.vlWen             = in.vlWen;
    u.trigger           = 0;
    u.exceptionVec      = 0;
    u.ftqPtr            = VlsuOp::toFtqPtr64(in.ftqIdx);
    u.ftqOffset         = in.ftqOffset;
    u.numLsElem         = in.numLsElem;
    u.lqIdx             = VlsuOp::toLqPtr120(in.lqIdx);
    u.sqIdx             = MultiFlagSqPtr(in.sqIdx_first_flag, in.sqIdx_second_flag ? 1U : 0U, in.sqIdx_value);

    u.vpu_vill          = in.vpu_vill;
    u.vpu_vma           = in.vpu_vma;
    u.vpu_vta           = in.vpu_vta;
    u.vpu_vsew          = in.vpu_vsew & 0x7U;
    u.vpu_vlmul         = in.vpu_vlmul & 0x7U;
    u.vpu_vm            = in.vpu_vm;
    u.vpu_vstart        = in.vpu_vstart;
    u.vpu_vuopIdx       = in.vpu_vuopIdx;
    u.vpu_lastUop       = in.vpu_lastUop;
    u.vpu_vmask         = VlsuOp::pack128(in.vpu_vmask_lo, in.vpu_vmask_hi);
    u.vpu_vl            = in.vl;
    u.vpu_nf            = in.vpu_nf & 0x7U;
    u.vpu_veew          = in.vpu_veew & 0x3U;
    u.vpu_isMove        = in.vpu_isMove;
    u.vpu_isDependOldVd = in.vpu_isDependOldVd;
    u.vpu_isWritePartVd = in.vpu_isWritePartVd;
    u.vpu_isVleff       = in.vpu_isVleff;
    u.vpu_maskVecGen    = in.vpu_maskVecGen;
    return u;
}

// ============================================================================
// VlsuSkidBuffer<T>: Exact 1:1 skidBuffer.connect (VecCommon.scala:806-834)
// ============================================================================
template <typename T>
class VlsuSkidBuffer {
public:
    void reset() {
        skid_ = skid_next_ = false;
        buf_  = buf_next_  = T{};
    }

    [[nodiscard]] bool inReady() const noexcept { return !skid_; }
    [[nodiscard]] bool outValid(bool in_valid) const noexcept { return in_valid || skid_; }
    [[nodiscard]] const T& outBits(const T &in_bits) const noexcept { return skid_ ? buf_ : in_bits; }

    void evalComb(bool in_valid, const T &in_bits, bool out_ready, bool flush) {
        buf_next_  = buf_;
        skid_next_ = skid_;
        const bool in_fire = in_valid && !skid_;
        if (!out_ready && in_fire) {
            buf_next_ = in_bits;
        }
        if (!skid_) {
            skid_next_ = (!out_ready && in_fire && !flush);
        } else {
            skid_next_ = !(out_ready || flush);
        }
    }

    void posedge() {
        skid_ = skid_next_;
        buf_  = buf_next_;
    }

private:
    bool skid_ = false, skid_next_ = false;
    T    buf_{},        buf_next_{};
};

// ============================================================================
// VlsuNewPipeConnect<T>: Exact 1:1 NewPipelineConnect (NewPipelineConnect.scala:35-56)
// ============================================================================
template <typename T>
class VlsuNewPipeConnect {
public:
    void reset() {
        valid_ = valid_next_ = false;
        data_  = data_next_  = T{};
    }

    [[nodiscard]] bool leftReady(bool right_ready) const noexcept { return right_ready || !valid_; }
    [[nodiscard]] bool rightValid() const noexcept { return valid_; }
    [[nodiscard]] const T& rightBits() const noexcept { return data_; }

    void evalComb(bool left_valid, const T &left_bits, bool right_ready, bool right_out_fire, bool is_flush) {
        const bool left_rdy  = right_ready || !valid_;
        const bool left_fire = left_valid && left_rdy;

        data_next_  = left_fire ? left_bits : data_;
        valid_next_ = valid_;
        if (right_out_fire) valid_next_ = false;
        if (left_fire)      valid_next_ = true;
        if (is_flush)       valid_next_ = false;
    }

    void posedge() {
        valid_ = valid_next_;
        data_  = data_next_;
    }

private:
    bool valid_ = false, valid_next_ = false;
    T    data_{},        data_next_{};
};

// ============================================================================
// MergeBuffer Allocation Handshake Bundle (VSplitPipeline <-> VMergeBuffer)
// ============================================================================
struct VlsuMergeBufferReq {
    bool        valid   = false;
    bool        ready   = true;
    uint16_t    mask    = 0;
    uint64_t    vaddr   = 0;
    uint8_t     flowNum = 0;
    VlsuUopMeta uop     = {};
    __uint128_t data    = 0;
    uint8_t     vdIdx   = 0;
    bool        fof     = false;
    uint8_t     vlmax   = 0;
};

struct VlsuMergeBufferResp {
    bool    valid   = true;
    uint8_t mBIndex = 0;
    bool    fail    = false;
};

// ============================================================================
// VSplitImpHw<IsVStore>: 1:1 VLSplitImp / VSSplitImp (VSplit.scala)
//   S0 (decode) -> S1 (uopOffset / MergeBuffer alloc) -> SkidBuffer -> SplitBuffer
// ============================================================================
template <bool IsVStore>
class VSplitImpHw {
public:
    using OutFlowT = std::conditional_t<IsVStore, VecStoreInBundle, VecLoadInBundle>;

    struct VlsBundle {
        VlsuUopMeta uop                = {};
        uint8_t     rawNf              = 0;
        uint16_t    flowMask           = 0;
        uint16_t    indexedSrcMask     = 0;
        uint8_t     indexedSplitOffset = 0;
        uint16_t    byteMask           = 0;
        bool        fof                = false;
        uint64_t    baseAddr           = 0;
        uint64_t    uopAddr            = 0;
        uint64_t    uopOffset          = 0;
        __uint128_t stride             = 0;
        __uint128_t data               = 0;
        uint8_t     flowNum            = 0;
        uint8_t     nfields            = 1;
        bool        vm                 = false;
        bool        usWholeReg         = false;
        bool        usMaskReg          = false;
        uint8_t     eew                = 0;
        uint8_t     sew                = 0;
        uint8_t     emul               = 0;
        uint8_t     lmul               = 0;
        uint8_t     vlmax              = 1;
        uint8_t     instType           = 0;
        uint8_t     vdIdxInField       = 0;
        bool        preIsSplit         = false;
        uint8_t     alignedType        = 0;
        uint8_t     indexVlMaxInVd     = 0;
        uint8_t     mBIndex            = 0;
        uint8_t     usLowBitsAddr      = 0;
        bool        usAligned128       = false;
        uint32_t    usMask             = 0;
    };

    void reset() {
        s1_valid_        = s1_valid_next_        = false;
        s1_in_           = s1_in_next_           = VlsBundle{};
        skid_.reset();
        uopq_            = uopq_next_            = VlsBundle{};
        allocated_       = allocated_next_       = false;
        splitIdx_        = splitIdx_next_        = 0;
        strideOffsetReg_ = strideOffsetReg_next_ = 0;
        dataIssued_      = dataIssued_next_      = false;
    }

    static bool usWholeRegOp(uint16_t op) noexcept {
        return IsVStore ? (op == VlsuOp::VSR) : (op == VlsuOp::VLR);
    }
    static bool usMaskOp(uint16_t op) noexcept {
        return IsVStore ? (op == VlsuOp::VSM) : (op == VlsuOp::VLM);
    }
    static bool usFofOp(uint16_t op) noexcept {
        return IsVStore ? false : (op == VlsuOp::VLEFF);
    }

    static __uint128_t indexAddr(__uint128_t index128, uint8_t flowInnerIdx, uint8_t eew) noexcept {
        uint8_t bytes[16];
        uint64_t lo = VlsuOp::lo64(index128);
        uint64_t hi = VlsuOp::hi64(index128);
        std::memcpy(&bytes[0], &lo, 8);
        std::memcpy(&bytes[8], &hi, 8);
        switch (eew & 0x3U) {
            case 0: return bytes[flowInnerIdx & 0xFU];
            case 1: {
                uint16_t v = 0;
                std::memcpy(&v, &bytes[(flowInnerIdx & 0x7U) * 2U], 2);
                return v;
            }
            case 2: {
                uint32_t v = 0;
                std::memcpy(&v, &bytes[(flowInnerIdx & 0x3U) * 4U], 4);
                return v;
            }
            default: {
                uint64_t v = 0;
                std::memcpy(&v, &bytes[(flowInnerIdx & 0x1U) * 8U], 8);
                return v;
            }
        }
    }

    static uint64_t genVStride(uint8_t uopInsideField, uint64_t stride64) noexcept {
        switch (uopInsideField & 0x7U) {
            case 0: return 0ULL;
            case 1: return stride64;
            case 2: return stride64 << 1;
            case 3: return (stride64 << 1) + stride64;
            case 4: return stride64 << 2;
            case 5: return (stride64 << 2) + stride64;
            case 6: return (stride64 << 2) + (stride64 << 1);
            case 7: return (stride64 << 2) + (stride64 << 1) + stride64;
            default: return 0ULL;
        }
    }

    static uint64_t genVUopOffset(uint8_t instType, uint8_t uopIdx, uint8_t nf,
                                  uint8_t eew, uint64_t stride64, uint8_t alignedType) noexcept {
        uint8_t uopInsideField = static_cast<uint8_t>(uopIdx >> (nf & 0x7U));
        switch (instType & 0x7U) {
            case 0b000:
            case 0b100:
                return static_cast<uint64_t>(uopInsideField) << (alignedType & 0x7U);
            case 0b010:
            case 0b110:
                return genVStride(uopInsideField, stride64) << (4U - (eew & 0x3U));
            default:
                return 0ULL;
        }
    }

    static __uint128_t genUSSplitData(__uint128_t data128, uint8_t splitIdx, uint8_t addrOff) noexcept {
        uint8_t src[16];
        uint64_t lo = VlsuOp::lo64(data128);
        uint64_t hi = VlsuOp::hi64(data128);
        std::memcpy(&src[0], &lo, 8);
        std::memcpy(&src[8], &hi, 8);
        uint8_t tmp[32] = {};
        uint8_t off = addrOff & 0xFU;
        for (uint8_t k = 0; k < 16U; ++k) {
            tmp[off + k] = src[k];
        }
        const uint8_t *slice = ((splitIdx & 1U) == 0U) ? &tmp[0] : &tmp[16];
        uint64_t o_lo = 0, o_hi = 0;
        std::memcpy(&o_lo, &slice[0], 8);
        std::memcpy(&o_hi, &slice[8], 8);
        return VlsuOp::pack128(o_lo, o_hi);
    }

    static __uint128_t genElementStoreData(__uint128_t data128, uint8_t elemIdx, uint8_t alignedType) noexcept {
        uint8_t src[16];
        uint64_t lo = VlsuOp::lo64(data128);
        uint64_t hi = VlsuOp::hi64(data128);
        std::memcpy(&src[0], &lo, 8);
        std::memcpy(&src[8], &hi, 8);
        uint8_t out[16] = {};
        switch (alignedType & 0x7U) {
            case 0: {
                uint8_t b = src[elemIdx & 0xFU];
                for (int i = 0; i < 16; ++i) out[i] = b;
                break;
            }
            case 1: {
                uint8_t idx = (elemIdx & 0x7U) * 2U;
                for (int i = 0; i < 8; ++i) { out[2 * i] = src[idx]; out[2 * i + 1] = src[idx + 1]; }
                break;
            }
            case 2: {
                uint8_t idx = (elemIdx & 0x3U) * 4U;
                for (int i = 0; i < 4; ++i) std::memcpy(&out[4 * i], &src[idx], 4);
                break;
            }
            case 3: {
                uint8_t idx = (elemIdx & 0x1U) * 8U;
                std::memcpy(&out[0], &src[idx], 8);
                std::memcpy(&out[8], &src[idx], 8);
                break;
            }
            default:
                return data128;
        }
        uint64_t o_lo = 0, o_hi = 0;
        std::memcpy(&o_lo, &out[0], 8);
        std::memcpy(&o_hi, &out[8], 8);
        return VlsuOp::pack128(o_lo, o_hi);
    }

    struct EvalContext {
        bool      split_buf_can_accept = false;
        bool      skid_in_ready        = false;
        bool      s1_kill              = false;
        VlsBundle s1_enriched          = {};
        bool      illegal_issue        = false;
        bool      mb_nack              = false;
    };

    void evalPass1(const RedirectMemBundle &redirect,
                   const VecMemIssueBundle &in_uop,
                   bool out_ready,
                   bool threshold_valid,
                   LqPtr120 threshold_lqDeqPtr,
                   MultiFlagSqPtr sqDeqPtr,
                   VlsuMergeBufferReq &mb_req_out,
                   OutFlowT &out_flow,
                   StoreDataInBundle &vstd_out,
                   EvalContext &ctx) const {
        mb_req_out = {};
        out_flow   = {};
        out_flow.ready = out_ready;
        vstd_out   = {};
        ctx        = {};

        const bool need_cancel = allocated_ && robNeedFlush(uopq_.uop.robIdx, redirect);
        const bool issue_valid = allocated_ && !need_cancel;

        const bool is_idx = ((uopq_.instType & 0x1U) != 0U);
        const uint8_t emul_log2_gt0 = (VlsuOp::asSInt3(uopq_.emul) > 0) ? 0U : (uopq_.emul & 0x7U);
        const uint8_t lmul_log2_gt0 = (VlsuOp::asSInt3(uopq_.lmul) > 0) ? 0U : (uopq_.lmul & 0x7U);
        const uint8_t eew_uop_flog2 = static_cast<uint8_t>((emul_log2_gt0 + 4U - uopq_.eew) & 0x7U);
        const uint8_t sew_uop_flog2 = static_cast<uint8_t>((lmul_log2_gt0 + 4U - (uopq_.sew & 0x3U)) & 0x7U);
        const uint8_t uop_flog2 = is_idx
            ? ((VlsuOp::asSInt3(uopq_.emul) > VlsuOp::asSInt3(uopq_.lmul)) ? eew_uop_flog2 : sew_uop_flog2)
            : eew_uop_flog2;

        uint8_t elem_idx = 0;
        switch (uop_flog2) {
            case 0:
            case 1: elem_idx = static_cast<uint8_t>((uopq_.uop.vpu_vuopIdx << 1) | (splitIdx_ & 0x1U)); break;
            case 2: elem_idx = static_cast<uint8_t>((uopq_.uop.vpu_vuopIdx << 2) | (splitIdx_ & 0x3U)); break;
            case 3: elem_idx = static_cast<uint8_t>((uopq_.uop.vpu_vuopIdx << 3) | (splitIdx_ & 0x7U)); break;
            case 4: elem_idx = static_cast<uint8_t>((uopq_.uop.vpu_vuopIdx << 4) | (splitIdx_ & 0xFU)); break;
            default: elem_idx = static_cast<uint8_t>((uopq_.uop.vpu_vuopIdx << 1) | (splitIdx_ & 0x1U)); break;
        }

        const uint8_t split_idx_off = static_cast<uint8_t>((uopq_.indexedSplitOffset + splitIdx_) & 0x1FU);
        const uint8_t idx_flow_inner = elem_idx & uopq_.indexVlMaxInVd;
        const __uint128_t idx_stride = indexAddr(uopq_.stride, idx_flow_inner, uopq_.eew);
        const __uint128_t issue_stride = is_idx ? idx_stride : strideOffsetReg_;
        const uint64_t vaddr64 = uopq_.uopAddr + VlsuOp::lo64(issue_stride);
        const uint16_t elem_mask = VlsuOp::genVWmask128(vaddr64, uopq_.alignedType);

        const uint16_t us_split_mask = (splitIdx_ == 0U)
            ? static_cast<uint16_t>(uopq_.usMask & 0xFFFFU)
            : ((splitIdx_ == 1U) ? static_cast<uint16_t>((uopq_.usMask >> 16) & 0xFFFFU) : 0U);
        const bool us_mask_single = (((uopq_.usMask >> 16) & 0xFFFFU) == 0U);
        const bool us_no_split = (uopq_.usAligned128 || us_mask_single) && !uopq_.preIsSplit && (splitIdx_ == 0U);
        const uint64_t us_split_vaddr = (splitIdx_ == 0U)
            ? (uopq_.uopAddr & ~0xFULL)
            : ((splitIdx_ == 1U) ? ((uopq_.uopAddr & ~0xFULL) + 16ULL) : 0ULL);
        const uint8_t reg_off = uopq_.usLowBitsAddr & 0xFU;

        const bool vec_active = (!uopq_.preIsSplit)
            ? (us_split_mask != 0U)
            : (((uopq_.flowMask >> (splitIdx_ & 0xFU)) & 1U) != 0U);

        const uint8_t align_ew = is_idx ? (uopq_.sew & 0x3U) : (uopq_.eew & 0x3U);
        bool ew_aligned = true;
        switch (align_ew) {
            case 0: ew_aligned = true; break;
            case 1: ew_aligned = ((vaddr64 & 0x1ULL) == 0ULL); break;
            case 2: ew_aligned = ((vaddr64 & 0x3ULL) == 0ULL); break;
            default: ew_aligned = ((vaddr64 & 0x7ULL) == 0ULL); break;
        }
        const bool addr_aligned = ew_aligned || !uopq_.preIsSplit;

        const uint64_t final_va   = (!uopq_.preIsSplit) ? us_split_vaddr : vaddr64;
        const uint16_t final_mask = (!uopq_.preIsSplit) ? us_split_mask : elem_mask;
        const bool misalign_excp  = !addr_aligned && !uopq_.preIsSplit && (final_mask != 0U);

        if constexpr (!IsVStore) {
            out_flow.valid           = issue_valid && vec_active;
            out_flow.robIdx          = uopq_.uop.robIdx;
            out_flow.uopIdx          = uopq_.uop.uopIdx;
            out_flow.lqIdx           = uopq_.uop.lqIdx + splitIdx_;
            out_flow.sqIdx           = uopq_.uop.sqIdx;
            out_flow.ftqPtr          = uopq_.uop.ftqPtr;
            out_flow.ftqOffset       = uopq_.uop.ftqOffset;
            out_flow.fuType          = MemFuTypeOH::VLDU;
            out_flow.fuOpType        = uopq_.uop.fuOpType;
            out_flow.pdest           = uopq_.uop.pdest;
            out_flow.vecWen          = uopq_.uop.vecWen;
            out_flow.v0Wen           = uopq_.uop.v0Wen;
            out_flow.vlWen           = uopq_.uop.vlWen;
            out_flow.vpu_vstart      = uopq_.uop.vpu_vstart;
            out_flow.vpu_veew        = uopq_.uop.vpu_veew;
            out_flow.exceptionVec    = misalign_excp ? (1U << ExcpIdx::loadAddrMisaligned) : 0U;
            out_flow.vaddr           = final_va & ((1ULL << 50) - 1ULL);
            out_flow.fullva          = final_va;
            out_flow.size            = uopq_.alignedType;
            out_flow.mask            = final_mask;
            out_flow.elemIdx         = elem_idx;
            out_flow.mbIndex         = uopq_.mBIndex;
            out_flow.regOffset       = reg_off;
            out_flow.elemIdxInsideVd = split_idx_off;
            out_flow.usSecondInv     = us_no_split;
            out_flow.vecActive       = vec_active;
        } else {
            const MultiFlagSqPtr flow_sq = uopq_.uop.sqIdx + splitIdx_;
            out_flow.valid        = issue_valid && vec_active;
            out_flow.robIdx       = uopq_.uop.robIdx;
            out_flow.uopIdx       = uopq_.uop.uopIdx;
            out_flow.lqIdx        = uopq_.uop.lqIdx;
            out_flow.sqIdx        = flow_sq;
            out_flow.ftqPtr       = uopq_.uop.ftqPtr;
            out_flow.ftqOffset    = uopq_.uop.ftqOffset;
            out_flow.fuType       = MemFuTypeOH::VSTU;
            out_flow.fuOpType     = uopq_.uop.fuOpType;
            out_flow.vpu_vstart   = uopq_.uop.vpu_vstart;
            out_flow.vpu_veew     = uopq_.uop.vpu_veew;
            out_flow.exceptionVec = misalign_excp ? (1U << ExcpIdx::storeAddrMisaligned) : 0U;
            out_flow.vaddr        = final_va & ((1ULL << 50) - 1ULL);
            out_flow.fullva       = final_va;
            out_flow.vecBaseVaddr = uopq_.baseAddr & ((1ULL << 50) - 1ULL);
            out_flow.size         = uopq_.alignedType;
            out_flow.mask         = final_mask;
            out_flow.usSecondInv  = us_no_split;
            out_flow.elemIdx      = elem_idx;
            out_flow.mbIndex      = uopq_.mBIndex;

            const __uint128_t st_data128 = (!uopq_.preIsSplit)
                ? genUSSplitData(uopq_.data, splitIdx_, static_cast<uint8_t>(vaddr64 & 0xFULL))
                : genElementStoreData(uopq_.data, split_idx_off, uopq_.alignedType);

            vstd_out.valid    = issue_valid && vec_active && !dataIssued_;
            vstd_out.sqIdx    = flow_sq;
            vstd_out.fuOpType = uopq_.uop.fuOpType;
            vstd_out.data     = VlsuOp::lo64(st_data128);
            vstd_out.data_hi  = VlsuOp::hi64(st_data128);
        }

        const bool active_issue   = issue_valid && out_ready && vec_active;
        const bool inactive_issue = issue_valid && !vec_active;
        const uint8_t issue_cnt   = us_no_split ? 2U : static_cast<uint8_t>((inactive_issue ? 1U : 0U) + (active_issue ? 1U : 0U));
        const bool split_finish   = (splitIdx_ >= static_cast<uint8_t>((uopq_.flowNum - issue_cnt) & 0x1FU));

        ctx.split_buf_can_accept = !allocated_ || (allocated_ && split_finish && (active_issue || inactive_issue));
        ctx.skid_in_ready        = skid_.inReady();

        // VSplitPipeline S1 -> MergeBuffer Req
        ctx.s1_kill     = robNeedFlush(s1_in_.uop.robIdx, redirect);
        ctx.s1_enriched = s1_in_;

        const bool s1_is_strided = ((s1_in_.instType & 0x3U) == 0b10U);
        const bool s1_is_indexed = ((s1_in_.instType & 0x1U) != 0U);
        const bool s1_spec_idx   = s1_is_indexed && (VlsuOp::asSInt3(s1_in_.emul) > VlsuOp::asSInt3(s1_in_.lmul));
        const uint64_t not_idx_stride = s1_is_strided
            ? VlsuOp::lo64(s1_in_.stride)
            : (static_cast<uint64_t>(s1_in_.nfields) << s1_in_.eew);
        const __uint128_t eff_stride = s1_is_indexed ? s1_in_.stride : static_cast<__uint128_t>(not_idx_stride);
        const uint64_t uop_off = genVUopOffset(s1_in_.instType, s1_in_.uop.vpu_vuopIdx,
                                               s1_in_.uop.vpu_nf, s1_in_.eew,
                                               VlsuOp::lo64(eff_stride), s1_in_.alignedType);
        const uint8_t us_low_bits = static_cast<uint8_t>(((s1_in_.baseAddr & 0xFULL) + (uop_off & 0xFULL)) & 0xFULL);
        const uint32_t us_mask32  = static_cast<uint32_t>(s1_in_.byteMask) << us_low_bits;
        const bool us_aligned128  = (us_low_bits == 0U);
        const bool us_high_act    = ((us_mask32 & 0xFFFFU) != 0U);
        const bool us_low_act     = (((us_mask32 >> 16) & 0xFFFFU) != 0U);
        const uint8_t us_act_num  = (us_low_act && us_high_act) ? 2U : ((us_low_act || us_high_act) ? 1U : 0U);
        const uint8_t act_num     = s1_in_.preIsSplit
            ? static_cast<uint8_t>(std::popcount(s1_in_.flowMask))
            : us_act_num;

        ctx.s1_enriched.uopOffset     = uop_off;
        ctx.s1_enriched.uopAddr       = s1_in_.baseAddr + uop_off;
        ctx.s1_enriched.stride        = eff_stride;
        ctx.s1_enriched.usLowBitsAddr = us_low_bits;
        ctx.s1_enriched.usAligned128  = us_aligned128;
        ctx.s1_enriched.usMask        = us_mask32;
        ctx.s1_enriched.uop.vpu_nf    = s1_in_.rawNf;

        mb_req_out.valid   = ctx.skid_in_ready && s1_valid_;
        mb_req_out.flowNum = act_num;
        mb_req_out.data    = s1_in_.data;
        mb_req_out.uop     = ctx.s1_enriched.uop;
        mb_req_out.mask    = s1_spec_idx ? s1_in_.indexedSrcMask : s1_in_.flowMask;
        mb_req_out.vaddr   = s1_in_.baseAddr & ((1ULL << 50) - 1ULL);
        mb_req_out.vdIdx   = s1_in_.vdIdxInField;
        mb_req_out.fof     = s1_in_.fof;
        mb_req_out.vlmax   = s1_in_.vlmax;

        if constexpr (IsVStore) {
            const MultiFlagSqPtr in_sq(in_uop.sqIdx_first_flag, in_uop.sqIdx_second_flag ? 1U : 0U, in_uop.sqIdx_value);
            ctx.illegal_issue = !((in_sq + in_uop.numLsElem).withInPhysicalQueue(sqDeqPtr));
            ctx.mb_nack       = false;
        } else {
            ctx.illegal_issue = false;
            ctx.mb_nack       = threshold_valid && (threshold_lqDeqPtr != VlsuOp::toLqPtr120(in_uop.lqIdx));
        }
    }

    [[nodiscard]] bool canAcceptIn(const VlsuMergeBufferResp &mb_resp, const EvalContext &ctx) const noexcept {
        const bool s1_can_go = ctx.skid_in_ready && mb_resp.valid;
        const bool s1_ready  = ctx.s1_kill || !s1_valid_ || s1_can_go;
        return s1_ready && !ctx.illegal_issue && !ctx.mb_nack;
    }

    bool evalPass2(const RedirectMemBundle &redirect,
                   bool in_valid_gated,
                   const VecMemIssueBundle &in_uop,
                   bool out_ready,
                   const VlsuMergeBufferResp &mb_resp,
                   const StoreDataInBundle &vstd_out,
                   EvalContext &ctx) {
        const bool mb_req_ready = mb_resp.valid;
        const bool s1_can_go    = ctx.skid_in_ready && mb_req_ready;
        const bool s1_fire      = s1_valid_ && !ctx.s1_kill && s1_can_go;
        const bool s1_ready     = ctx.s1_kill || !s1_valid_ || s1_can_go;

        ctx.s1_enriched.mBIndex = mb_resp.mBIndex;
        const bool s1_out_valid = s1_valid_ && mb_resp.valid;

        const bool skid_out_valid = skid_.outValid(s1_out_valid);
        const VlsBundle &skid_out_bits = skid_.outBits(ctx.s1_enriched);
        const bool s1_out_fire    = s1_out_valid && ctx.skid_in_ready;
        const bool skid_flush     = s1_out_fire
            ? robNeedFlush(ctx.s1_enriched.uop.robIdx, redirect)
            : robNeedFlush(skid_out_bits.uop.robIdx, redirect);
        skid_.evalComb(s1_out_valid, ctx.s1_enriched, ctx.split_buf_can_accept, skid_flush);

        uopq_next_            = uopq_;
        allocated_next_       = allocated_;
        splitIdx_next_        = splitIdx_;
        strideOffsetReg_next_ = strideOffsetReg_;
        dataIssued_next_      = dataIssued_;

        const bool cancel_enq   = robNeedFlush(skid_out_bits.uop.robIdx, redirect);
        const bool need_enqueue = skid_out_valid && !cancel_enq;
        const bool do_enqueue   = ctx.split_buf_can_accept && need_enqueue;
        if (do_enqueue) {
            uopq_next_ = skid_out_bits;
        }

        const bool uopq_flush   = robNeedFlush(uopq_.uop.robIdx, redirect);
        const bool need_cancel  = allocated_ && uopq_flush;
        const bool issue_valid  = allocated_ && !need_cancel;

        const uint16_t us_split_mask = (splitIdx_ == 0U)
            ? static_cast<uint16_t>(uopq_.usMask & 0xFFFFU)
            : ((splitIdx_ == 1U) ? static_cast<uint16_t>((uopq_.usMask >> 16) & 0xFFFFU) : 0U);
        const bool us_mask_single = (((uopq_.usMask >> 16) & 0xFFFFU) == 0U);
        const bool us_no_split = (uopq_.usAligned128 || us_mask_single) && !uopq_.preIsSplit && (splitIdx_ == 0U);
        const bool vec_active = (!uopq_.preIsSplit)
            ? (us_split_mask != 0U)
            : (((uopq_.flowMask >> (splitIdx_ & 0xFU)) & 1U) != 0U);

        const bool active_issue   = issue_valid && out_ready && vec_active;
        const bool inactive_issue = issue_valid && !vec_active;
        const uint8_t issue_cnt   = us_no_split ? 2U : static_cast<uint8_t>((inactive_issue ? 1U : 0U) + (active_issue ? 1U : 0U));
        const bool split_finish   = (splitIdx_ >= static_cast<uint8_t>((uopq_.flowNum - issue_cnt) & 0x1FU));

        if constexpr (IsVStore) {
            if (vstd_out.valid) dataIssued_next_ = true;
        }

        if (!uopq_flush) {
            if (active_issue || inactive_issue) {
                if (!split_finish) {
                    splitIdx_next_        = static_cast<uint8_t>((splitIdx_ + issue_cnt) & 0x1FU);
                    if constexpr (IsVStore) dataIssued_next_ = false;
                    strideOffsetReg_next_ = (!uopq_.preIsSplit) ? 0 : (strideOffsetReg_ + uopq_.stride);
                } else {
                    splitIdx_next_        = 0;
                    if constexpr (IsVStore) dataIssued_next_ = false;
                    strideOffsetReg_next_ = 0;
                }
            }
        } else {
            splitIdx_next_        = 0;
            if constexpr (IsVStore) dataIssued_next_ = false;
            strideOffsetReg_next_ = 0;
        }

        if (do_enqueue) {
            allocated_next_ = true;
        } else if (need_cancel) {
            allocated_next_ = false;
        } else if (split_finish && (active_issue || inactive_issue)) {
            allocated_next_ = false;
        }

        const bool pipe_in_ready = s1_ready && !ctx.illegal_issue;
        const bool top_in_ready  = pipe_in_ready && !ctx.mb_nack;

        const RobPtr352 s0_rob = VlsuOp::toRobPtr352(in_uop.robIdx);
        const bool s0_kill     = robNeedFlush(s0_rob, redirect) || ctx.illegal_issue;
        const bool s0_valid    = in_valid_gated && !s0_kill;
        const bool s0_fire     = s0_valid && s1_ready;

        s1_valid_next_ = s1_valid_;
        s1_in_next_    = s1_in_;
        if (s0_fire) {
            s1_valid_next_ = true;
            s1_in_next_    = decodeS0(in_uop);
        } else if (s1_fire || ctx.s1_kill) {
            s1_valid_next_ = false;
        }

        return top_in_ready;
    }

    static VlsBundle decodeS0(const VecMemIssueBundle &in) noexcept {
        VlsBundle o{};
        o.uop         = issueToVlsuUop(in);
        const uint16_t op   = in.fuOpType;
        const uint8_t  mop  = static_cast<uint8_t>((op >> 5) & 0x3U);
        const uint8_t  sew  = in.vpu_vsew & 0x7U;
        const uint8_t  eew  = in.vpu_veew & 0x3U;
        const uint8_t  lmul = in.vpu_vlmul & 0x7U;
        const bool     whole_op = usWholeRegOp(op);
        const bool     mask_op  = usMaskOp(op);
        const uint8_t  s0_nf = whole_op ? 0U : (in.vpu_nf & 0x7U);
        const uint8_t  s0_emul = whole_op
            ? VlsuOp::genUSWholeEmul(in.vpu_nf)
            : (mask_op ? 0U : static_cast<uint8_t>((eew - sew + lmul) & 0x7U));
        const bool     pre_split = (mop != 0U);
        const uint8_t  nfield    = static_cast<uint8_t>(s0_nf + 1U);
        const bool     is_whole  = (mop == 0U) && whole_op;
        const bool     is_mask   = (mop == 0U) && mask_op;
        const bool     is_seg    = (s0_nf != 0U) && !whole_op;
        const uint8_t  inst_type = static_cast<uint8_t>((is_seg ? 0x4U : 0U) | mop);
        const bool     is_idx    = ((inst_type & 0x1U) != 0U);

        const uint8_t mul_in_field = (is_idx && (VlsuOp::asSInt3(lmul) > VlsuOp::asSInt3(s0_emul))) ? lmul : s0_emul;
        uint8_t uop_in_field = 0U;
        if (mul_in_field == 1U)      uop_in_field = in.vpu_vuopIdx & 0x1U;
        else if (mul_in_field == 2U) uop_in_field = in.vpu_vuopIdx & 0x3U;
        else if (mul_in_field == 3U) uop_in_field = in.vpu_vuopIdx & 0x7U;

        uint8_t vd_in_field = uop_in_field;
        if (!(mop == 0U || mop == 2U || (VlsuOp::asSInt3(lmul) > VlsuOp::asSInt3(s0_emul)))) {
            uint8_t mult = static_cast<uint8_t>((s0_emul - lmul) & 0x7U);
            if (mult == 0U)      vd_in_field = uop_in_field;
            else if (mult == 1U) vd_in_field = static_cast<uint8_t>(uop_in_field >> 1);
            else if (mult == 2U) vd_in_field = static_cast<uint8_t>(uop_in_field >> 2);
            else                 vd_in_field = 0U;
        }

        const uint8_t lmul_pos = (VlsuOp::asSInt3(lmul) < 0) ? 0U : lmul;
        const uint8_t emul_pos = (VlsuOp::asSInt3(s0_emul) < 0) ? 0U : s0_emul;
        const uint16_t num_uops = (is_idx && (VlsuOp::asSInt3(lmul) > VlsuOp::asSInt3(s0_emul)))
            ? static_cast<uint16_t>(nfield << lmul_pos)
            : static_cast<uint16_t>(nfield << emul_pos);

        const uint8_t whole_vl = static_cast<uint8_t>(static_cast<uint32_t>((in.vpu_nf & 0x7U) + 1U) << (4U - eew));
        const uint8_t mask_vl  = ((in.vl & 0x7U) == 0U)
            ? static_cast<uint8_t>(in.vl >> 3)
            : static_cast<uint8_t>((in.vl >> 3) + 1U);
        const uint8_t evl      = is_whole ? whole_vl : (is_mask ? mask_vl : in.vl);

        const uint8_t aligned_type  = is_idx ? (sew & 0x3U) : eew;
        const uint8_t broaden_align = pre_split ? aligned_type : 0b100U;

        const uint8_t emul_neg = (VlsuOp::asSInt3(s0_emul) >= 0) ? 0U : s0_emul;
        const uint8_t lmul_neg = (VlsuOp::asSInt3(lmul) >= 0) ? 0U : lmul;
        const uint8_t eew_flog2 = static_cast<uint8_t>((emul_neg + 4U - eew) & 0x7U);
        const uint8_t sew_flog2 = static_cast<uint8_t>((lmul_neg + 4U - (sew & 0x3U)) & 0x7U);
        const uint8_t flows_log2 = is_idx
            ? ((VlsuOp::asSInt3(s0_emul) > VlsuOp::asSInt3(lmul)) ? eew_flog2 : sew_flog2)
            : eew_flog2;

        const uint8_t same_vd_log2 = is_idx
            ? static_cast<uint8_t>((4U - (sew & 0x3U)) & 0x7U)
            : static_cast<uint8_t>((4U - eew) & 0x7U);

        const uint32_t flows_prev_uop = static_cast<uint32_t>(uop_in_field) << flows_log2;
        const uint32_t flows_prev_vd  = static_cast<uint32_t>(vd_in_field) << same_vd_log2;
        const uint32_t flows_incl_uop = static_cast<uint32_t>(uop_in_field + 1U) << flows_log2;

        const uint8_t max_idx_emul = (VlsuOp::asSInt3(s0_emul) > 0) ? 0U : s0_emul;
        const uint8_t max_idx_vd   = static_cast<uint8_t>(1U << ((max_idx_emul + 4U - eew) & 0x7U));
        const uint8_t idx_vlmax_mask = static_cast<uint8_t>(max_idx_vd - 1U);

        const bool spec_idx = is_idx && (VlsuOp::asSInt3(s0_emul) > VlsuOp::asSInt3(lmul));
        const __uint128_t src3_128 = VlsuOp::pack128(in.src_lo[3], in.src_hi[3]);
        const __uint128_t elem_m   = in.vpu_vm ? ~static_cast<__uint128_t>(0) : src3_128;
        const __uint128_t src_mask = elem_m & VlsuOp::uintToMask128(evl) & ~VlsuOp::uintToMask128(in.vpu_vstart);

        const uint32_t shift_bits = spec_idx ? flows_prev_uop : flows_prev_vd;
        const __uint128_t incl_mask = VlsuOp::uintToMask128(flows_incl_uop);
        const __uint128_t prev_mask = VlsuOp::uintToMask128(flows_prev_uop);
        const __uint128_t masked_flows = src_mask & incl_mask & ~prev_mask;
        const uint16_t flow_mask = (shift_bits >= 128U)
            ? 0U
            : static_cast<uint16_t>((masked_flows >> shift_bits) & 0xFFFFU);
        const uint16_t idx_src_mask = (flows_prev_vd >= 128U)
            ? 0U
            : static_cast<uint16_t>((src_mask >> flows_prev_vd) & 0xFFFFU);

        const uint8_t vlmax_norm = static_cast<uint8_t>(1U << ((lmul + 4U - sew) & 0x7U));

        o.uop.vpu_vl         = evl;
        o.uop.uopIdx         = in.vpu_vuopIdx;
        o.uop.numUops        = num_uops;
        o.uop.lastUop        = (static_cast<uint16_t>(in.vpu_vuopIdx + 1U) == num_uops);
        o.uop.vpu_nf         = s0_nf;
        o.rawNf              = in.vpu_nf & 0x7U;
        o.flowMask           = flow_mask;
        o.indexedSrcMask     = idx_src_mask;
        o.indexedSplitOffset = spec_idx ? static_cast<uint8_t>((flows_prev_uop - flows_prev_vd) & 0x1FU) : 0U;
        o.byteMask           = VlsuOp::genUopByteMask(flow_mask, aligned_type);
        o.fof                = (mop == 0U) && usFofOp(op);
        o.baseAddr           = in.src_lo[0];
        o.stride             = VlsuOp::pack128(in.src_lo[1], in.src_hi[1]);
        o.data               = VlsuOp::pack128(in.src_lo[2], in.src_hi[2]);
        o.flowNum            = in.numLsElem;
        o.nfields            = nfield;
        o.vm                 = in.vpu_vm;
        o.usWholeReg         = is_whole;
        o.usMaskReg          = is_mask;
        o.eew                = eew;
        o.sew                = sew;
        o.emul               = s0_emul;
        o.lmul               = lmul;
        o.vlmax              = is_whole ? evl : vlmax_norm;
        o.instType           = inst_type;
        o.vdIdxInField       = vd_in_field;
        o.preIsSplit         = pre_split;
        o.alignedType        = broaden_align;
        o.indexVlMaxInVd     = idx_vlmax_mask;
        return o;
    }

    void posedge() {
        s1_valid_        = s1_valid_next_;
        s1_in_           = s1_in_next_;
        skid_.posedge();
        uopq_            = uopq_next_;
        allocated_       = allocated_next_;
        splitIdx_        = splitIdx_next_;
        strideOffsetReg_ = strideOffsetReg_next_;
        dataIssued_      = dataIssued_next_;
    }

private:
    bool                      s1_valid_ = false, s1_valid_next_ = false;
    VlsBundle                 s1_in_{},          s1_in_next_{};
    VlsuSkidBuffer<VlsBundle> skid_{};
    VlsBundle                 uopq_{},           uopq_next_{};
    bool                      allocated_ = false, allocated_next_ = false;
    uint8_t                   splitIdx_  = 0,     splitIdx_next_  = 0;
    __uint128_t               strideOffsetReg_ = 0, strideOffsetReg_next_ = 0;
    bool                      dataIssued_ = false, dataIssued_next_ = false;
};

// ============================================================================
// BaseVMergeBufferHw<IsVStore, EnqW, PipeW, DeqW>:
//   1:1 VLMergeBufferImp (16, 2, 3, 2) & VSMergeBufferImp (16, 1, 1, 1)
// ============================================================================
template <bool IsVStore, size_t EnqW, size_t PipeW, size_t DeqW>
class BaseVMergeBufferHw {
public:
    static constexpr size_t UopSize = 16;

    struct Entry {
        __uint128_t data              = 0;
        uint16_t    mask              = 0;
        uint8_t     flowNum           = 0;
        uint32_t    exceptionVec      = 0;
        VlsuUopMeta uop               = {};
        uint8_t     sourceType        = 0;
        bool        flushState        = false;
        uint8_t     vdIdx             = 0;
        uint8_t     elemIdx           = 0xFFU;
        uint8_t     vstart            = 0;
        uint8_t     vl                = 0;
        uint8_t     originVl          = 0;
        bool        vaNeedExt         = false;
        uint64_t    vaddr             = 0;
        uint64_t    gpaddr            = 0;
        bool        isForVSnonLeafPTE = false;
        bool        fof               = false;
        uint8_t     vlmax             = 1;
    };

    void reset() {
        entries_ = {};      entries_next_ = {};
        allocated_.fill(false);   allocated_next_.fill(false);
        uopFinish_.fill(false);   uopFinish_next_.fill(false);
        needRSReplay_.fill(false); needRSReplay_next_.fill(false);
        freelist_.reset();

        pipe_valid_reg_.fill(false); pipe_valid_next_.fill(false);
        pipe_bits_reg_ = {};         pipe_bits_next_ = {};
        merge_mat_reg_ = {};         merge_mat_next_ = {};
        merge_excp_reg_ = {};        merge_excp_next_ = {};
        merged_prev_reg_.fill(false); merged_prev_next_.fill(false);

        vl_merge_data_reg_.fill(0);  vl_merge_data_next_.fill(0);
        vl_broden_lo_reg_.fill(0);   vl_broden_lo_next_.fill(0);
        vl_broden_hi_reg_.fill(0);   vl_broden_hi_next_.fill(0);
        vl_broden_mask_reg_.fill(0); vl_broden_mask_next_.fill(0);

        for (auto &p : wb_pipe_) p.reset();
        fb_reg_ = {}; fb_next_ = {};
    }

    [[nodiscard]] bool thresholdReached() const noexcept {
        return freelist_.freeSlotCnt <= 6U;
    }

    void getSplitRespWithReqs(const RedirectMemBundle &redirect,
                              const std::array<VlsuMergeBufferReq, EnqW> &reqs,
                              std::array<VlsuMergeBufferResp, EnqW> &resps) const noexcept {
        const uint32_t free_cnt = freelist_.freeSlotCnt;
        size_t offset = 0;
        for (size_t i = 0; i < EnqW; ++i) {
            const bool need_enq = reqs[i].valid && !robNeedFlush(reqs[i].uop.robIdx, redirect);
            resps[i].valid   = (free_cnt >= (i + 1U));
            resps[i].mBIndex = freelist_.allocateSlot(offset);
            resps[i].fail    = false;
            if (need_enq) ++offset;
        }
    }

    static __uint128_t mergeDataByByte(__uint128_t oldData, __uint128_t newData, uint16_t mask) noexcept {
        uint8_t o[16], n[16];
        uint64_t o_lo = VlsuOp::lo64(oldData), o_hi = VlsuOp::hi64(oldData);
        uint64_t n_lo = VlsuOp::lo64(newData), n_hi = VlsuOp::hi64(newData);
        std::memcpy(&o[0], &o_lo, 8); std::memcpy(&o[8], &o_hi, 8);
        std::memcpy(&n[0], &n_lo, 8); std::memcpy(&n[8], &n_hi, 8);
        for (int b = 0; b < 16; ++b) {
            if ((mask >> b) & 1U) o[b] = n[b];
        }
        std::memcpy(&o_lo, &o[0], 8); std::memcpy(&o_hi, &o[8], 8);
        return VlsuOp::pack128(o_lo, o_hi);
    }

    static __uint128_t mergeDataWithElemIdx(__uint128_t oldData,
                                            const std::array<VecPipeFeedbackBundle, PipeW> &pipes,
                                            const std::array<bool, PipeW> &valids,
                                            uint8_t alignedType2b) noexcept {
        uint8_t res[16];
        uint64_t lo = VlsuOp::lo64(oldData), hi = VlsuOp::hi64(oldData);
        std::memcpy(&res[0], &lo, 8); std::memcpy(&res[8], &hi, 8);
        for (size_t p = 0; p < PipeW; ++p) {
            if (!valids[p]) continue;
            uint8_t nb[16];
            uint64_t nlo = VlsuOp::lo64(pipes[p].vecdata);
            std::memcpy(&nb[0], &nlo, 8);
            uint8_t eidx = pipes[p].elemIdxInsideVd;
            switch (alignedType2b & 0x3U) {
                case 0: res[eidx & 0xFU] = nb[0]; break;
                case 1: std::memcpy(&res[(eidx & 0x7U) * 2U], &nb[0], 2); break;
                case 2: std::memcpy(&res[(eidx & 0x3U) * 4U], &nb[0], 4); break;
                default: std::memcpy(&res[(eidx & 0x1U) * 8U], &nb[0], 8); break;
            }
        }
        std::memcpy(&lo, &res[0], 8); std::memcpy(&hi, &res[8], 8);
        return VlsuOp::pack128(lo, hi);
    }

    static VecMemWritebackBundle buildDeqWb(const Entry &e) noexcept {
        VecMemWritebackBundle wb{};
        wb.valid = true;
        if constexpr (!IsVStore) {
            wb.data_lo = VlsuOp::lo64(e.data);
            wb.data_hi = VlsuOp::hi64(e.data);
        }
        wb.pdest             = e.uop.pdest;
        wb.pdestVl           = 0;
        wb.robIdx            = VlsuOp::fromRobPtr352(e.uop.robIdx);
        wb.vecWen            = e.uop.vecWen;
        wb.v0Wen             = e.uop.v0Wen;
        wb.vlWen             = e.uop.vlWen;
        wb.exceptionVec      = e.exceptionVec & (IsVStore ? VlsuOp::VstuExcpMask : VlsuOp::VlduExcpMask);
        wb.trigger           = e.uop.trigger & 0xFU;

        wb.vls_vpu_vill          = e.uop.vpu_vill;
        wb.vls_vpu_vma           = e.uop.vpu_vma;
        wb.vls_vpu_vta           = e.uop.vpu_vta;
        wb.vls_vpu_vsew          = e.uop.vpu_vsew;
        wb.vls_vpu_vlmul         = e.uop.vpu_vlmul;
        wb.vls_vpu_vm            = e.uop.vpu_vm;
        wb.vls_vpu_vuopIdx       = e.uop.vpu_vuopIdx;
        wb.vls_vpu_lastUop       = e.uop.vpu_lastUop;
        wb.vls_vpu_nf            = e.uop.vpu_nf;
        wb.vls_vpu_veew          = e.uop.vpu_veew;
        wb.vls_vpu_isMove        = e.uop.vpu_isMove;
        wb.vls_vpu_isDependOldVd = e.uop.vpu_isDependOldVd;
        wb.vls_vpu_isWritePartVd = e.uop.vpu_isWritePartVd;
        wb.vls_vpu_isVleff       = e.uop.vpu_isVleff;
        wb.vls_vpu_maskVecGen    = e.uop.vpu_maskVecGen;
        wb.vls_oldVdPsrc         = 0;

        if constexpr (!IsVStore) {
            wb.vls_vpu_vmask_lo  = e.mask;
            wb.vls_vpu_vmask_hi  = 0;
            wb.vls_vpu_vstart    = e.vstart;
            wb.vls_vpu_vl        = e.originVl;
            wb.vls_vdIdx         = e.vdIdx & 0x7U;
            wb.vls_vdIdxInField  = e.vdIdx & 0x7U;
        } else {
            wb.vls_vpu_vmask_lo  = VlsuOp::lo64(e.uop.vpu_vmask);
            wb.vls_vpu_vmask_hi  = VlsuOp::hi64(e.uop.vpu_vmask);
            wb.vls_vpu_vstart    = e.uop.vpu_vstart;
            wb.vls_vpu_vl        = e.uop.vpu_vl;
            wb.vls_vdIdx         = 0;
            wb.vls_vdIdxInField  = 0;
        }

        const uint16_t op = e.uop.fuOpType;
        wb.vls_isIndexed = VlsuOp::isIndexed(op);
        wb.vls_isMasked  = VlsuOp::isMasked(op);
        wb.vls_isStrided = VlsuOp::isStrided(op);
        wb.vls_isWhole   = VlsuOp::isWhole(op);
        wb.vls_isVecLoad = VlsuOp::isVecLd(op);
        wb.vls_isVlm     = VlsuOp::isMasked(op) && VlsuOp::isVecLd(op);
        return wb;
    }

    void getRegisteredOutputs(std::array<VecMemWritebackBundle, DeqW> &wb_out,
                              std::array<VecMemIqFeedbackBundle, DeqW> &fb_out) const noexcept {
        for (size_t d = 0; d < DeqW; ++d) {
            wb_out[d]       = wb_pipe_[d].rightBits();
            wb_out[d].valid = wb_pipe_[d].rightValid();
            fb_out[d]       = fb_reg_[d];
        }
    }

    void evalComb(const RedirectMemBundle &redirect,
                  const std::array<VlsuMergeBufferReq, EnqW> &split_reqs,
                  const std::array<VecPipeFeedbackBundle, PipeW> &from_pipe,
                  const std::array<bool, DeqW> &wb_ready,
                  std::array<FeedbackToLsqBundle, DeqW> &to_lsq,
                  std::array<MemExceptionInfoBundle, DeqW> &excp_info) {
        entries_next_      = entries_;
        allocated_next_    = allocated_;
        uopFinish_next_    = uopFinish_;
        needRSReplay_next_ = needRSReplay_;
        to_lsq             = {};
        excp_info          = {};

        std::array<bool, UopSize> free_mask_vec{};
        std::array<bool, UopSize> need_cancel{};

        // 1. Enqueue from VSplitPipeline
        const uint32_t free_cnt = freelist_.freeSlotCnt;
        uint8_t num_alloc = 0;
        size_t req_offset = 0;
        for (size_t i = 0; i < EnqW; ++i) {
            const bool need_enq  = split_reqs[i].valid && !robNeedFlush(split_reqs[i].uop.robIdx, redirect);
            const bool req_ready = (free_cnt >= (i + 1U));
            const uint8_t enq_idx = freelist_.allocateSlot(req_offset) & 0xFU;
            if (need_enq) ++req_offset;
            if (need_enq && req_ready) {
                ++num_alloc;
                allocated_next_[enq_idx]    = true;
                uopFinish_next_[enq_idx]    = false;
                needRSReplay_next_[enq_idx] = false;

                Entry ne{};
                ne.data      = split_reqs[i].data;
                ne.mask      = split_reqs[i].mask;
                ne.flowNum   = split_reqs[i].flowNum;
                ne.uop       = split_reqs[i].uop;
                ne.vdIdx     = split_reqs[i].vdIdx;
                ne.elemIdx   = 0xFFU;
                ne.fof       = split_reqs[i].fof;
                ne.vlmax     = split_reqs[i].vlmax;
                ne.vl        = split_reqs[i].uop.vpu_vl;
                ne.originVl  = split_reqs[i].uop.vpu_vl;
                ne.vaddr     = split_reqs[i].vaddr;
                ne.vstart    = 0;
                entries_next_[enq_idx] = ne;
            }
        }

        // 2. Redirect cancellation
        for (size_t i = 0; i < UopSize; ++i) {
            need_cancel[i] = allocated_[i] && robNeedFlush(entries_[i].uop.robIdx, redirect);
            if (need_cancel[i]) {
                allocated_next_[i]    = false;
                free_mask_vec[i]      = true;
                uopFinish_next_[i]    = false;
                needRSReplay_next_[i] = false;
            }
        }

        // 3. Pipeline writeback matrix & merge
        std::array<std::array<bool, PipeW>, PipeW> merge_mat{};
        std::array<std::array<bool, PipeW>, PipeW> merge_excp{};
        std::array<bool, PipeW> merged_prev{};
        for (size_t i = 0; i < PipeW; ++i) {
            for (size_t j = 0; j < PipeW; ++j) {
                const bool mv = (j == i) ||
                                ((j > i) && from_pipe[j].valid && (from_pipe[j].mBIndex == from_pipe[i].mBIndex));
                merge_mat[i][j]  = mv;
                merge_excp[i][j] = mv && (from_pipe[j].hasException || (from_pipe[j].trigger == 0x1U));
            }
            bool mp = false;
            for (size_t j = 0; j < i; ++j) {
                if (from_pipe[j].valid && (from_pipe[j].mBIndex == from_pipe[i].mBIndex)) mp = true;
            }
            merged_prev[i] = mp;
        }

        merge_mat_next_   = merge_mat;
        merge_excp_next_  = merge_excp;
        merged_prev_next_ = merged_prev;
        for (size_t i = 0; i < PipeW; ++i) {
            pipe_valid_next_[i] = from_pipe[i].valid;
            pipe_bits_next_[i]  = from_pipe[i].valid ? from_pipe[i] : pipe_bits_reg_[i];
        }

        if constexpr (!IsVStore) {
            std::array<uint16_t, PipeW> mask_with_excp{};
            for (size_t p = 0; p < PipeW; ++p) {
                const uint8_t tr = from_pipe[p].trigger & 0xFU;
                const bool is_trig_act = (tr == 0x0U || tr == 0x1U);
                const bool non_bp_excp = ((from_pipe[p].exceptionVec & ~(1U << ExcpIdx::breakPoint)) != 0U);
                const uint16_t exc_m   = is_trig_act
                    ? static_cast<uint16_t>(~from_pipe[p].vecTriggerMask)
                    : (non_bp_excp ? 0x0000U : 0xFFFFU);
                mask_with_excp[p] = exc_m & from_pipe[p].mask;
            }

            vl_merge_data_next_  = vl_merge_data_reg_;
            vl_broden_lo_next_   = vl_broden_lo_reg_;
            vl_broden_hi_next_   = vl_broden_hi_reg_;
            vl_broden_mask_next_ = vl_broden_mask_reg_;

            // Step 1 (from pipe_valid_reg_) -> write entries_next_[wbIdx].data
            for (size_t i = 0; i < PipeW; ++i) {
                if (pipe_valid_reg_[i] && !merged_prev_reg_[i]) {
                    const uint8_t wb_idx  = pipe_bits_reg_[i].mBIndex & 0xFU;
                    const uint8_t reg_off = pipe_bits_reg_[i].reg_offset & 0xFU;
                    const bool is_us_merge = ((pipe_bits_reg_[i].alignedType & 0x4U) != 0U);

                    uint8_t b256[32];
                    uint64_t blo = VlsuOp::lo64(vl_broden_lo_reg_[i]), bhi = VlsuOp::hi64(vl_broden_lo_reg_[i]);
                    uint64_t hlo = VlsuOp::lo64(vl_broden_hi_reg_[i]), hhi = VlsuOp::hi64(vl_broden_hi_reg_[i]);
                    std::memcpy(&b256[0],  &blo, 8); std::memcpy(&b256[8],  &bhi, 8);
                    std::memcpy(&b256[16], &hlo, 8); std::memcpy(&b256[24], &hhi, 8);

                    uint64_t sel_lo = 0, sel_hi = 0;
                    std::memcpy(&sel_lo, &b256[reg_off], 8);
                    std::memcpy(&sel_hi, &b256[reg_off + 8U], 8);
                    const __uint128_t us_sel_data = VlsuOp::pack128(sel_lo, sel_hi);
                    const uint16_t us_sel_mask = static_cast<uint16_t>((vl_broden_mask_reg_[i] >> reg_off) & 0xFFFFU);
                    const __uint128_t us_merged = mergeDataByByte(entries_[wb_idx].data, us_sel_data, us_sel_mask);

                    entries_next_[wb_idx].data = is_us_merge ? us_merged : vl_merge_data_reg_[i];
                }
            }

            // Step 0 -> latch into vl_*_next_
            for (size_t i = 0; i < PipeW; ++i) {
                if (!from_pipe[i].valid) continue;
                const uint8_t wb_idx = from_pipe[i].mBIndex & 0xFU;
                __uint128_t old_data = entries_[wb_idx].data;
                for (size_t p = 0; p < PipeW; ++p) {
                    if (pipe_valid_reg_[p] && ((pipe_bits_reg_[p].mBIndex & 0xFU) == wb_idx)) {
                        old_data = vl_merge_data_reg_[p];
                        break;
                    }
                }
                vl_merge_data_next_[i] = mergeDataWithElemIdx(old_data, from_pipe, merge_mat[i],
                                                              from_pipe[i].alignedType & 0x3U);

                size_t sel_j = i;
                for (size_t j = PipeW; j-- > i;) {
                    if (merge_mat[i][j]) { sel_j = j; break; }
                }
                const bool idx_zero = (from_pipe[i].elemIdxInsideVd == 0U);
                if (sel_j == i) {
                    if (idx_zero) {
                        vl_broden_lo_next_[i]   = from_pipe[i].vecdata;
                        vl_broden_hi_next_[i]   = 0;
                        vl_broden_mask_next_[i] = static_cast<uint32_t>(mask_with_excp[i]);
                    } else {
                        vl_broden_lo_next_[i]   = 0;
                        vl_broden_hi_next_[i]   = from_pipe[i].vecdata;
                        vl_broden_mask_next_[i] = static_cast<uint32_t>(mask_with_excp[i]) << 16;
                    }
                } else {
                    if (idx_zero) {
                        vl_broden_lo_next_[i]   = from_pipe[i].vecdata;
                        vl_broden_hi_next_[i]   = from_pipe[sel_j].vecdata;
                        vl_broden_mask_next_[i] = static_cast<uint32_t>(mask_with_excp[i]) |
                                                  (static_cast<uint32_t>(mask_with_excp[sel_j]) << 16);
                    } else {
                        vl_broden_lo_next_[i]   = from_pipe[sel_j].vecdata;
                        vl_broden_hi_next_[i]   = from_pipe[i].vecdata;
                        vl_broden_mask_next_[i] = static_cast<uint32_t>(mask_with_excp[sel_j]) |
                                                  (static_cast<uint32_t>(mask_with_excp[i]) << 16);
                    }
                }
            }
        }

        // Exception merge & flowNum decrement
        const auto &wrap_excp = IsVStore ? merge_excp : merge_excp_reg_;
        const auto &wrap_prev = IsVStore ? merged_prev : merged_prev_reg_;
        const auto &sel_pipes = IsVStore ? from_pipe : pipe_bits_reg_;

        for (size_t i = 0; i < PipeW; ++i) {
            const bool p_valid = IsVStore ? from_pipe[i].valid : pipe_valid_reg_[i];
            const auto &p_bits = sel_pipes[i];
            const uint8_t wb_idx = p_bits.mBIndex & 0xFU;

            bool port_has_excp = false;
            VecPipeFeedbackBundle oldest_excp{};
            for (size_t j = 0; j < PipeW; ++j) {
                if (wrap_excp[i][j]) {
                    if (!port_has_excp || (sel_pipes[j].elemIdx < oldest_excp.elemIdx)) {
                        port_has_excp = true;
                        oldest_excp   = sel_pipes[j];
                    }
                }
            }

            if (p_valid && !wrap_prev[i] && port_has_excp) {
                const Entry &cur_e = entries_next_[wb_idx];
                const bool entry_has_excp = (cur_e.exceptionVec != 0U) || (cur_e.uop.trigger == 0x1U);
                const bool entry_excp     = entry_has_excp && (cur_e.mask != 0U);
                if (((cur_e.elemIdx >= oldest_excp.elemIdx) && entry_excp) || !entry_excp) {
                    const bool is_us = VlsuOp::isAllUS(cur_e.uop.fuOpType);
                    const uint8_t addr_off = is_us ? VlsuOp::genFirstUnmask16(oldest_excp.mask) : 0U;
                    const uint8_t vs = is_us
                        ? oldest_excp.vstart
                        : static_cast<uint8_t>(oldest_excp.elemIdx & (cur_e.vlmax - 1U));
                    entries_next_[wb_idx].elemIdx = oldest_excp.elemIdx;
                    if (!cur_e.fof || vs == 0U) {
                        entries_next_[wb_idx].vstart            = vs;
                        entries_next_[wb_idx].exceptionVec      = oldest_excp.exceptionVec;
                        entries_next_[wb_idx].uop.trigger       = oldest_excp.trigger;
                        entries_next_[wb_idx].vaddr             = oldest_excp.vaddr + addr_off;
                        entries_next_[wb_idx].vaNeedExt         = oldest_excp.vaNeedExt;
                        entries_next_[wb_idx].gpaddr            = (oldest_excp.gpaddr + addr_off) & ((1ULL << 50) - 1ULL);
                        entries_next_[wb_idx].isForVSnonLeafPTE = oldest_excp.isForVSnonLeafPTE;
                    } else {
                        entries_next_[wb_idx].vl = std::min(cur_e.vl, vs);
                    }
                }
            }

            uint8_t flow_off_now = 0;
            for (size_t j = 0; j < PipeW; ++j) if (merge_mat[i][j]) ++flow_off_now;
            uint8_t flow_off_reg = 0;
            for (size_t j = 0; j < PipeW; ++j) if (merge_mat_reg_[i][j]) ++flow_off_reg;

            const uint8_t latch_flow_num = IsVStore ? flow_off_now : flow_off_reg;
            if (p_valid && !wrap_prev[i]) {
                entries_next_[wb_idx].flowNum = static_cast<uint8_t>((entries_next_[wb_idx].flowNum - latch_flow_num) & 0x1FU);
            }

            if (from_pipe[i].valid) {
                const uint8_t cur_idx = from_pipe[i].mBIndex & 0xFU;
                entries_next_[cur_idx].sourceType |= from_pipe[i].sourceType;
                entries_next_[cur_idx].flushState  = from_pipe[i].flushState;
                if (!from_pipe[i].hit) {
                    needRSReplay_next_[cur_idx] = true;
                }
            }
        }

        // 4. Mark uopFinish when allocated && flowNum == 0 && !needCancel
        for (size_t i = 0; i < UopSize; ++i) {
            if (allocated_[i] && (entries_[i].flowNum == 0U) && !need_cancel[i]) {
                uopFinish_next_[i] = true;
            }
        }

        // 5. CircSelectOne(uopFinish_, DeqW) -> NewPipelineConnect + toLsq + exceptionInfo + feedback
        uint16_t fin_mask = 0;
        for (size_t i = 0; i < UopSize; ++i) if (uopFinish_[i]) fin_mask |= static_cast<uint16_t>(1U << i);
        const int fin_cnt = std::popcount(fin_mask);

        fb_next_ = {};
        for (size_t d = 0; d < DeqW; ++d) {
            bool sel_valid = (fin_cnt >= static_cast<int>(d + 1U));
            uint8_t entry_idx = 0;
            if (fin_mask != 0U) {
                if ((d % 2U) == 0U) {
                    entry_idx = static_cast<uint8_t>(std::countr_zero(fin_mask));
                } else {
                    entry_idx = static_cast<uint8_t>(15 - std::countl_zero(fin_mask));
                }
            }

            const bool pipe_left_rdy = wb_pipe_[d].leftReady(wb_ready[d]);
            const bool sel_alloc     = allocated_[entry_idx];
            const bool sel_fire      = sel_valid && pipe_left_rdy;
            const Entry &sel_e       = entries_[entry_idx];

            if (sel_fire) {
                if (sel_alloc) free_mask_vec[entry_idx] = true;
                allocated_next_[entry_idx]    = false;
                uopFinish_next_[entry_idx]    = false;
                needRSReplay_next_[entry_idx] = false;
            }

            const bool no_replay  = !needRSReplay_[entry_idx];
            const bool no_flush   = !robNeedFlush(sel_e.uop.robIdx, redirect);
            const bool port_valid = sel_fire && sel_alloc && no_replay && no_flush;
            const VecMemWritebackBundle port_bits = buildDeqWb(sel_e);

            if (sel_fire && sel_alloc && no_replay) {
                const uint32_t masked_excp = sel_e.exceptionVec & (IsVStore ? VlsuOp::VstuExcpMask : VlsuOp::VlduExcpMask);
                const bool has_exp = (masked_excp != 0U);
                to_lsq[d].valid    = true;
                to_lsq[d].robIdx   = sel_e.uop.robIdx;
                to_lsq[d].uopIdx   = sel_e.uop.uopIdx;
                to_lsq[d].isFlush  = has_exp;
                to_lsq[d].isCommit = !has_exp;
                to_lsq[d].isLast   = true;

                excp_info[d].valid             = true;
                excp_info[d].robIdx            = sel_e.uop.robIdx;
                excp_info[d].uopIdx            = sel_e.uop.uopIdx;
                excp_info[d].vstart            = sel_e.vstart;
                excp_info[d].vl                = sel_e.vl;
                excp_info[d].vaddr             = sel_e.vaddr;
                excp_info[d].vaNeedExt         = sel_e.vaNeedExt;
                excp_info[d].gpaddr            = sel_e.gpaddr;
                excp_info[d].isForVSnonLeafPTE = sel_e.isForVSnonLeafPTE;
                excp_info[d].exceptionVec      = masked_excp;
                excp_info[d].isHyper           = false;
            }

            const bool fb_valid = sel_fire && sel_alloc;
            if (fb_valid) {
                fb_next_[d].valid             = true;
                fb_next_[d].hit               = no_replay;
                fb_next_[d].robIdx            = VlsuOp::fromRobPtr352(sel_e.uop.robIdx);
                fb_next_[d].lqIdx             = VlsuOp::fromLqPtr120(sel_e.uop.lqIdx);
                fb_next_[d].sqIdx_first_flag  = sel_e.uop.sqIdx.first_flag;
                fb_next_[d].sqIdx_second_flag = (sel_e.uop.sqIdx.second_flag != 0U);
                fb_next_[d].sqIdx_value       = sel_e.uop.sqIdx.value;
                fb_next_[d].sourceType        = sel_e.sourceType;
            } else {
                fb_next_[d] = fb_reg_[d];
                fb_next_[d].valid = false;
            }

            const bool right_fire = wb_pipe_[d].rightValid() && wb_ready[d];
            const bool port_fire  = port_valid && pipe_left_rdy;
            const bool pipe_flush = port_fire
                ? robNeedFlush(sel_e.uop.robIdx, redirect)
                : robNeedFlush(VlsuOp::toRobPtr352(wb_pipe_[d].rightBits().robIdx), redirect);
            wb_pipe_[d].evalComb(port_valid, port_bits, wb_ready[d], right_fire, pipe_flush);
        }

        freelist_.evalComb(num_alloc, free_mask_vec);
    }

    void posedge() {
        entries_         = entries_next_;
        allocated_       = allocated_next_;
        uopFinish_       = uopFinish_next_;
        needRSReplay_    = needRSReplay_next_;
        freelist_.posedge();

        pipe_valid_reg_  = pipe_valid_next_;
        pipe_bits_reg_   = pipe_bits_next_;
        merge_mat_reg_   = merge_mat_next_;
        merge_excp_reg_  = merge_excp_next_;
        merged_prev_reg_ = merged_prev_next_;

        vl_merge_data_reg_  = vl_merge_data_next_;
        vl_broden_lo_reg_   = vl_broden_lo_next_;
        vl_broden_hi_reg_   = vl_broden_hi_next_;
        vl_broden_mask_reg_ = vl_broden_mask_next_;

        for (auto &p : wb_pipe_) p.posedge();
        fb_reg_ = fb_next_;
    }

private:
    std::array<Entry, UopSize> entries_{}, entries_next_{};
    std::array<bool, UopSize>  allocated_{}, allocated_next_{};
    std::array<bool, UopSize>  uopFinish_{}, uopFinish_next_{};
    std::array<bool, UopSize>  needRSReplay_{}, needRSReplay_next_{};
    MemFreeList<UopSize, EnqW, DeqW, false> freelist_{};

    std::array<bool, PipeW>                  pipe_valid_reg_{}, pipe_valid_next_{};
    std::array<VecPipeFeedbackBundle, PipeW> pipe_bits_reg_{},  pipe_bits_next_{};
    std::array<std::array<bool, PipeW>, PipeW> merge_mat_reg_{},  merge_mat_next_{};
    std::array<std::array<bool, PipeW>, PipeW> merge_excp_reg_{}, merge_excp_next_{};
    std::array<bool, PipeW>                  merged_prev_reg_{}, merged_prev_next_{};

    std::array<__uint128_t, PipeW> vl_merge_data_reg_{},  vl_merge_data_next_{};
    std::array<__uint128_t, PipeW> vl_broden_lo_reg_{},   vl_broden_lo_next_{};
    std::array<__uint128_t, PipeW> vl_broden_hi_reg_{},   vl_broden_hi_next_{};
    std::array<uint32_t, PipeW>    vl_broden_mask_reg_{}, vl_broden_mask_next_{};

    std::array<VlsuNewPipeConnect<VecMemWritebackBundle>, DeqW> wb_pipe_{};
    std::array<VecMemIqFeedbackBundle, DeqW> fb_reg_{}, fb_next_{};
};

using VLMergeBufferHw = BaseVMergeBufferHw<false, 2, 3, 2>;
using VSMergeBufferHw = BaseVMergeBufferHw<true,  1, 1, 1>;

// ============================================================================
// VfofBufferHw: 1:1 VfofBuffer (VfofBuffer.scala)
// ============================================================================
class VfofBufferHw {
public:
    void reset() {
        valid_    = valid_next_    = false;
        uop_      = uop_next_      = VlsuUopMeta{};
        vl_       = vl_next_       = 0;
        has_excp_ = has_excp_next_ = false;
    }

    [[nodiscard]] VecMemWritebackBundle getWriteback(const RedirectMemBundle &redirect) const noexcept {
        VecMemWritebackBundle wb{};
        const bool need_redir = robNeedFlush(uop_.robIdx, redirect);
        wb.valid = valid_ && uop_.vpu_lastUop && uop_.vpu_isVleff && !need_redir;
        if (!wb.valid) return wb;
        wb.data_lo               = vl_;
        wb.data_hi               = 0;
        wb.pdest                 = 0;
        wb.pdestVl               = uop_.pdestVl;
        wb.robIdx                = VlsuOp::fromRobPtr352(uop_.robIdx);
        wb.vecWen                = uop_.vecWen;
        wb.v0Wen                 = uop_.v0Wen;
        wb.vlWen                 = uop_.vlWen;
        wb.exceptionVec          = 0;
        wb.trigger               = 0;
        wb.vls_vpu_vill          = uop_.vpu_vill;
        wb.vls_vpu_vma           = uop_.vpu_vma;
        wb.vls_vpu_vta           = uop_.vpu_vta;
        wb.vls_vpu_vsew          = uop_.vpu_vsew;
        wb.vls_vpu_vlmul         = uop_.vpu_vlmul;
        wb.vls_vpu_vm            = uop_.vpu_vm;
        wb.vls_vpu_vstart        = uop_.vpu_vstart;
        wb.vls_vpu_vuopIdx       = uop_.vpu_vuopIdx;
        wb.vls_vpu_lastUop       = uop_.vpu_lastUop;
        wb.vls_vpu_vmask_lo      = ~0ULL;
        wb.vls_vpu_vmask_hi      = ~0ULL;
        wb.vls_vpu_vl            = vl_;
        wb.vls_vpu_nf            = uop_.vpu_nf;
        wb.vls_vpu_veew          = uop_.vpu_veew;
        wb.vls_vpu_isMove        = uop_.vpu_isMove;
        wb.vls_vpu_isDependOldVd = uop_.vpu_isDependOldVd;
        wb.vls_vpu_isWritePartVd = uop_.vpu_isWritePartVd;
        wb.vls_vpu_isVleff       = uop_.vpu_isVleff;
        wb.vls_vpu_maskVecGen    = uop_.vpu_maskVecGen;
        return wb;
    }

    void evalComb(const RedirectMemBundle &redirect,
                  const std::array<VecMemIssueBundle, 2> &in_uops,
                  const std::array<MemExceptionInfoBundle, 2> &merge_wb,
                  bool wb_ready) {
        valid_next_    = valid_;
        uop_next_      = uop_;
        vl_next_       = vl_;
        has_excp_next_ = has_excp_;

        const bool enq0 = in_uops[0].valid && in_uops[0].vpu_isVleff;
        const bool enq1 = in_uops[1].valid && in_uops[1].vpu_isVleff;
        const bool enq_valid = enq0 || enq1;
        const VecMemIssueBundle &enq_bits = enq0 ? in_uops[0] : in_uops[1];
        const VlsuUopMeta enq_uop = issueToVlsuUop(enq_bits);
        const bool enq_cancel = robNeedFlush(enq_uop.robIdx, redirect);
        const bool enq_fix_vl = enq_bits.vpu_isVleff && enq_bits.vpu_lastUop;

        if (enq_valid && !enq_cancel) {
            if (!valid_) {
                uop_next_      = enq_uop;
                vl_next_       = enq_bits.vl;
                has_excp_next_ = false;
            } else if (enq_fix_vl) {
                uop_next_      = enq_uop;
            }
        }

        const bool need_redir = robNeedFlush(uop_.robIdx, redirect);
        const bool wb_valid   = valid_ && uop_.vpu_lastUop && uop_.vpu_isVleff && !need_redir;
        if (wb_valid && wb_ready) {
            valid_next_ = false;
        } else if (need_redir) {
            valid_next_ = false;
        } else if (enq_valid && !enq_cancel) {
            valid_next_ = true;
        }

        const bool m0 = merge_wb[0].valid && (merge_wb[0].robIdx == uop_.robIdx);
        const bool m1 = merge_wb[1].valid && (merge_wb[1].robIdx == uop_.robIdx);
        if (m0 || m1) {
            auto isOlderFof = [](const MemExceptionInfoBundle &l, const MemExceptionInfoBundle &r) {
                return ((r.vl > l.vl) || (l.exceptionVec != 0U)) && (r.exceptionVec == 0U);
            };
            const bool pick0 = (m0 && m1) ? isOlderFof(merge_wb[0], merge_wb[1]) : m0;
            const auto &sel = pick0 ? merge_wb[0] : merge_wb[1];
            const bool sel_excp = (sel.exceptionVec != 0U);
            if (((sel.vl < vl_) || sel_excp) && valid_ && !need_redir && !has_excp_) {
                vl_next_       = sel.vl;
                has_excp_next_ = sel_excp;
            }
        }
    }

    void posedge() {
        valid_    = valid_next_;
        uop_      = uop_next_;
        vl_       = vl_next_;
        has_excp_ = has_excp_next_;
    }

private:
    bool        valid_    = false, valid_next_    = false;
    VlsuUopMeta uop_{},            uop_next_{};
    uint8_t     vl_       = 0,     vl_next_       = 0;
    bool        has_excp_ = false, has_excp_next_ = false;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_VLSU_HH__
