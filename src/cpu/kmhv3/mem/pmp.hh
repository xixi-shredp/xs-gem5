#ifndef __CPU_KMHV3_MEM_PMP_HH__
#define __CPU_KMHV3_MEM_PMP_HH__

#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <utility>
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"

namespace gem5::kmhv3 {

// ============================================================================
// Exact RTL Constants (package.scala, FuType.scala, CacheConstants.scala)
// ============================================================================

namespace MemFuTypeOH {
    static constexpr uint64_t JMP     = (1ULL << 0);
    static constexpr uint64_t BRH     = (1ULL << 1);
    static constexpr uint64_t CSR     = (1ULL << 5);
    static constexpr uint64_t ALU     = (1ULL << 6);
    static constexpr uint64_t FENCE   = (1ULL << 9);
    static constexpr uint64_t LDU     = (1ULL << 16);
    static constexpr uint64_t STU     = (1ULL << 17);
    static constexpr uint64_t MOU     = (1ULL << 18);
    static constexpr uint64_t VLDU    = (1ULL << 32);
    static constexpr uint64_t VSTU    = (1ULL << 33);
    static constexpr uint64_t VSEGLDU = (1ULL << 34);
    static constexpr uint64_t VSEGSTU = (1ULL << 35);

    inline constexpr bool isLoad(uint64_t ft) noexcept { return (ft & LDU) != 0; }
    inline constexpr bool isStore(uint64_t ft) noexcept { return (ft & STU) != 0; }
    inline constexpr bool storeIsAMO(uint64_t ft) noexcept { return (ft & MOU) != 0; }
    inline constexpr bool isVLoad(uint64_t ft) noexcept { return (ft & (VLDU | VSEGLDU)) != 0; }
    inline constexpr bool isVStore(uint64_t ft) noexcept { return (ft & (VSTU | VSEGSTU)) != 0; }
} // namespace MemFuTypeOH

namespace LSUOp {
    // Normal Loads
    static constexpr uint16_t LB         = 0b0000;
    static constexpr uint16_t LH         = 0b0001;
    static constexpr uint16_t LW         = 0b0010;
    static constexpr uint16_t LD         = 0b0011;
    static constexpr uint16_t LBU        = 0b0100;
    static constexpr uint16_t LHU        = 0b0101;
    static constexpr uint16_t LWU        = 0b0110;
    // Software Prefetch
    static constexpr uint16_t PREFETCH_I = 0b1000;
    static constexpr uint16_t PREFETCH_R = 0b1001;
    static constexpr uint16_t PREFETCH_W = 0b1010;
    // Normal Stores
    static constexpr uint16_t SB         = 0b0000;
    static constexpr uint16_t SH         = 0b0001;
    static constexpr uint16_t SW         = 0b0010;
    static constexpr uint16_t SD         = 0b0011;
    static constexpr uint16_t CBO_ZERO   = 0b0111;
    static constexpr uint16_t CBO_CLEAN  = 0b1100;
    static constexpr uint16_t CBO_FLUSH  = 0b1101;
    static constexpr uint16_t CBO_INVAL  = 0b1110;
    // Hypervisor Loads / Stores
    static constexpr uint16_t HLVB       = 0b10000;
    static constexpr uint16_t HLVH       = 0b10001;
    static constexpr uint16_t HLVW       = 0b10010;
    static constexpr uint16_t HLVD       = 0b10011;
    static constexpr uint16_t HLVBU      = 0b10100;
    static constexpr uint16_t HLVHU      = 0b10101;
    static constexpr uint16_t HLVWU      = 0b10110;
    static constexpr uint16_t HLVXHU     = 0b11101;
    static constexpr uint16_t HLVXWU     = 0b11110;
    static constexpr uint16_t HSVB       = 0b10000;
    static constexpr uint16_t HSVH       = 0b10001;
    static constexpr uint16_t HSVW       = 0b10010;
    static constexpr uint16_t HSVD       = 0b10011;
    // Atomics (7-bit: [6:3] = op, [2:0] = size; [8:7] = AMOCAS uopIdx)
    static constexpr uint16_t AMOSWAP_B  = 0b0010000;
    static constexpr uint16_t AMOADD_B   = 0b0011000;
    static constexpr uint16_t AMOXOR_B   = 0b0100000;
    static constexpr uint16_t AMOAND_B   = 0b0101000;
    static constexpr uint16_t AMOOR_B    = 0b0110000;
    static constexpr uint16_t AMOMIN_B   = 0b0111000;
    static constexpr uint16_t AMOMAX_B   = 0b1000000;
    static constexpr uint16_t AMOMINU_B  = 0b1001000;
    static constexpr uint16_t AMOMAXU_B  = 0b1010000;
    static constexpr uint16_t AMOCAS_B   = 0b1011000;

    static constexpr uint16_t AMOSWAP_H  = 0b0010001;
    static constexpr uint16_t AMOADD_H   = 0b0011001;
    static constexpr uint16_t AMOXOR_H   = 0b0100001;
    static constexpr uint16_t AMOAND_H   = 0b0101001;
    static constexpr uint16_t AMOOR_H    = 0b0110001;
    static constexpr uint16_t AMOMIN_H   = 0b0111001;
    static constexpr uint16_t AMOMAX_H   = 0b1000001;
    static constexpr uint16_t AMOMINU_H  = 0b1001001;
    static constexpr uint16_t AMOMAXU_H  = 0b1010001;
    static constexpr uint16_t AMOCAS_H   = 0b1011001;

    static constexpr uint16_t LR_W       = 0b0000010;
    static constexpr uint16_t SC_W       = 0b0001010;
    static constexpr uint16_t AMOSWAP_W  = 0b0010010;
    static constexpr uint16_t AMOADD_W   = 0b0011010;
    static constexpr uint16_t AMOXOR_W   = 0b0100010;
    static constexpr uint16_t AMOAND_W   = 0b0101010;
    static constexpr uint16_t AMOOR_W    = 0b0110010;
    static constexpr uint16_t AMOMIN_W   = 0b0111010;
    static constexpr uint16_t AMOMAX_W   = 0b1000010;
    static constexpr uint16_t AMOMINU_W  = 0b1001010;
    static constexpr uint16_t AMOMAXU_W  = 0b1010010;
    static constexpr uint16_t AMOCAS_W   = 0b1011010;

    static constexpr uint16_t LR_D       = 0b0000011;
    static constexpr uint16_t SC_D       = 0b0001011;
    static constexpr uint16_t AMOSWAP_D  = 0b0010011;
    static constexpr uint16_t AMOADD_D   = 0b0011011;
    static constexpr uint16_t AMOXOR_D   = 0b0100011;
    static constexpr uint16_t AMOAND_D   = 0b0101011;
    static constexpr uint16_t AMOOR_D    = 0b0110011;
    static constexpr uint16_t AMOMIN_D   = 0b0111011;
    static constexpr uint16_t AMOMAX_D   = 0b1000011;
    static constexpr uint16_t AMOMINU_D  = 0b1001011;
    static constexpr uint16_t AMOMAXU_D  = 0b1010011;
    static constexpr uint16_t AMOCAS_D   = 0b1011011;

    static constexpr uint16_t AMOCAS_Q   = 0b1011100;

    inline constexpr uint8_t size(uint16_t op) noexcept { return static_cast<uint8_t>(op & 0x3u); }
    inline constexpr bool isPrefetch(uint16_t op) noexcept {
        return ((op >> 3) & 1u) != 0 && ((op >> 4) & 0x3u) == 0 && ((op >> 7) & 0x3u) == 0;
    }
    inline constexpr bool isHlv(uint16_t op) noexcept {
        return ((op >> 4) & 1u) != 0 && ((op >> 5) & 1u) == 0 && ((op >> 7) & 0x3u) == 0;
    }
    inline constexpr bool isHlvx(uint16_t op) noexcept {
        return isHlv(op) && ((op >> 3) & 1u) != 0;
    }
    inline constexpr bool isHsv(uint16_t op) noexcept {
        return ((op >> 4) & 1u) != 0 && ((op >> 5) & 1u) == 0 && ((op >> 7) & 0x3u) == 0;
    }
    inline constexpr bool isCbo(uint16_t op) noexcept {
        return ((op >> 2) & 0x3u) == 0x3u && ((op >> 4) & 0x7u) == 0;
    }
    inline constexpr bool isCboZero(uint16_t op) noexcept {
        return (op & 0x7Fu) == CBO_ZERO;
    }
    inline constexpr bool isCboAll(uint16_t op) noexcept {
        return isCbo(op) || ((op & 0xFu) == CBO_ZERO && ((op >> 4) & 0x7u) == 0);
    }
    inline constexpr bool isPrefetchI(uint16_t op) noexcept {
        return op == PREFETCH_I;
    }
} // namespace LSUOp

namespace MemOpCmd {
    static constexpr uint8_t M_XRD   = 0b00000;
    static constexpr uint8_t M_XWR   = 0b00001;
    static constexpr uint8_t M_PFR   = 0b00010;
    static constexpr uint8_t M_PFW   = 0b00011;
    static constexpr uint8_t M_XA_SWAP = 0b00100;
    static constexpr uint8_t M_XLR     = 0b00110;
    static constexpr uint8_t M_XSC     = 0b00111;
    static constexpr uint8_t M_XA_ADD  = 0b01000;
    static constexpr uint8_t M_XA_XOR  = 0b01001;
    static constexpr uint8_t M_XA_OR   = 0b01010;
    static constexpr uint8_t M_XA_AND  = 0b01011;
    static constexpr uint8_t M_XA_MIN  = 0b01100;
    static constexpr uint8_t M_XA_MAX  = 0b01101;
    static constexpr uint8_t M_XA_MINU = 0b01110;
    static constexpr uint8_t M_XA_MAXU = 0b01111;
    static constexpr uint8_t M_PWR     = 0b10001;
    static constexpr uint8_t M_XA_CASQ = 0b11000;
    static constexpr uint8_t M_XA_CASW = 0b11010;
    static constexpr uint8_t M_XA_CASD = 0b11011;
    static constexpr uint8_t M_XA_CASH = 0b11100;
    static constexpr uint8_t M_XA_CASB = 0b11101;
} // namespace MemOpCmd

namespace TLOpcodes {
    static constexpr uint8_t PutFullData    = 0;
    static constexpr uint8_t PutPartialData = 1;
    static constexpr uint8_t Get            = 4;
    static constexpr uint8_t AcquireBlock   = 6;
    static constexpr uint8_t AcquirePerm    = 7;

    static constexpr uint8_t Probe          = 6;

    static constexpr uint8_t ProbeAck       = 4;
    static constexpr uint8_t ProbeAckData   = 5;
    static constexpr uint8_t Release        = 6;
    static constexpr uint8_t ReleaseData    = 7;

    static constexpr uint8_t AccessAck      = 0;
    static constexpr uint8_t AccessAckData  = 1;
    static constexpr uint8_t Grant          = 4;
    static constexpr uint8_t GrantData      = 5;
    static constexpr uint8_t ReleaseAck     = 6;
    static constexpr uint8_t CBOAck         = 8;
} // namespace TLOpcodes

namespace MemReqSrc {
    static constexpr uint8_t NoWhere        = 0;
    static constexpr uint8_t CPUInst        = 1;
    static constexpr uint8_t CPULoadData    = 2;
    static constexpr uint8_t CPUStoreData   = 3;
    static constexpr uint8_t CPUAtomicData  = 4;
    static constexpr uint8_t L1InstPrefetch = 5;
    static constexpr uint8_t L1DataPrefetch = 6;
    static constexpr uint8_t PTW            = 7;
} // namespace MemReqSrc

namespace ExcpIdx {
    static constexpr size_t breakPoint          = 3;
    static constexpr size_t loadAddrMisaligned  = 4;
    static constexpr size_t loadAccessFault     = 5;
    static constexpr size_t storeAddrMisaligned = 6;
    static constexpr size_t storeAccessFault    = 7;
    static constexpr size_t loadPageFault       = 13;
    static constexpr size_t storePageFault      = 15;
    static constexpr size_t hardwareError       = 19;
    static constexpr size_t loadGuestPageFault  = 21;
    static constexpr size_t storeGuestPageFault = 23;
} // namespace ExcpIdx

namespace LoadReplayCause {
    static constexpr size_t C_UNCACHE = 0;
    static constexpr size_t C_SMF     = 1;
    static constexpr size_t C_MA      = 2;
    static constexpr size_t C_TM      = 3;
    static constexpr size_t C_FF      = 4;
    static constexpr size_t C_DR      = 5;
    static constexpr size_t C_DM      = 6;
    static constexpr size_t C_WF      = 7;
    static constexpr size_t C_BC      = 8;
    static constexpr size_t C_RAR     = 9;
    static constexpr size_t C_RAW     = 10;
    static constexpr size_t C_NK      = 11;
    static constexpr size_t C_MF      = 12;
    static constexpr size_t AllCauses = 13;
} // namespace LoadReplayCause

// ============================================================================
// Exact Queue Pointers (RobPtr, LqPtr, VsqPtr, MultiFlagSqPtr)
// ============================================================================

using RobPtr352 = CircularQueuePtr<DefaultConfigParams::RobSize>;
using LqPtr120  = CircularQueuePtr<DefaultConfigParams::VirtualLoadQueueSize>;
using VsqPtr128 = CircularQueuePtr<DefaultConfigParams::StoreQueueSize>;
using FtqPtr64  = CircularQueuePtr<DefaultConfigParams::FtqSize>;

struct RedirectMemBundle {
    bool valid = false;
    RobPtr352 robIdx{};
    FtqPtr64 ftqIdx{};
    uint8_t ftqOffset = 0;
    bool level = false; // 0: flushAfter (>), 1: flush itself (>=)
    bool isRVC = false;
    bool satpFlush = false;
    FtqPtr64 stFtqIdx{};
    uint8_t stFtqOffset = 0;
    bool stIsRVC = false;
    uint64_t target = 0;
    uint64_t debug_runahead_checkpoint_id = 0;
};

inline bool robNeedFlush(const RobPtr352& ptr, const RedirectMemBundle& red) noexcept {
    if (!red.valid) return false;
    return red.level ? (ptr >= red.robIdx) : (ptr > red.robIdx);
}

// ============================================================================
// Phase 2 XSCore / XSTile Integration Port Bundles (VMemBlock.h 1:1)
// ============================================================================
struct L2ToL1HintBundle {
    bool    valid     = false;
    uint8_t sourceId  = 0; // 4b MSHR id [0..15]
    bool    isKeyword = false;
};

struct L2TlbReqPortBundle {
    // Request from CoupledL2 prefetcher (0-cycle into dtlb_pf port 0)
    bool     req_valid      = false;
    uint64_t req_vaddr      = 0; // 50b
    bool     req_isPrefetch = false;
    // 1-cycle S1 response from dtlb_pf port 0
    bool     resp_valid     = false;
    uint64_t resp_paddr_0   = 0; // 48b
    uint8_t  resp_pbmt_0    = 0; // 2b
    bool     resp_miss      = false;
    bool     resp_gpf_ld    = false;
    bool     resp_pf_ld     = false;
    bool     resp_af_ld     = false;
};

struct UpdateLFSTBundle {
    bool      valid       = false;
    RobPtr352 robIdx      = {};
    uint8_t   ssid        = 0; // 6b
    bool      storeSetHit = false;
};

struct MdpTrainBundle {
    bool     valid       = false;
    FtqPtr64 ftqIdx      = {};
    uint8_t  ftqOffset   = 0;
    bool     isRVC       = false;
    FtqPtr64 stFtqIdx    = {};
    uint8_t  stFtqOffset = 0;
    bool     stIsRVC     = false;
};

struct SoftIfetchPrefetchBundle {
    bool     valid        = false;
    uint64_t vaddr        = 0; // 50b
    bool     softPrefetch = true;
};

struct MemExceptionInfoBundle {
    bool      valid               = false;
    RobPtr352 robIdx              = {};
    uint8_t   uopIdx              = 0;
    uint32_t  exceptionVec        = 0;
    uint64_t  vaddr               = 0;
    uint64_t  gpaddr              = 0;
    uint8_t   vl                  = 0;
    uint8_t   vstart              = 0;
    bool      isForVSnonLeafPTE   = false;
    bool      vaNeedExt           = true;
    bool      isHyper             = false;
};

/**
 * MultiFlagSqPtr: Mirrors MultiFlagCircularQueuePtr(PhysicalSize=64, Multiple=2).
 * Exact 8-bit hardware encoding: [first_flag (1b) | second_flag (1b) | value (6b)].
 */
struct MultiFlagSqPtr {
    static constexpr uint32_t PhysicalSize = 64;
    static constexpr uint32_t Multiple     = 2;
    static constexpr uint32_t MultiEntries = PhysicalSize * Multiple; // 128

    bool first_flag = false;
    uint8_t second_flag = 0; // 1 bit
    uint8_t value = 0;       // 6 bits [0..63]

    constexpr MultiFlagSqPtr() = default;
    constexpr MultiFlagSqPtr(bool f1, uint8_t f2, uint8_t v) noexcept
        : first_flag(f1), second_flag(static_cast<uint8_t>(f2 & 1u)), value(static_cast<uint8_t>(v & 0x3Fu)) {}

    static constexpr MultiFlagSqPtr fromRaw(uint8_t raw) noexcept {
        return MultiFlagSqPtr(((raw >> 7) & 1u) != 0, (raw >> 6) & 1u, raw & 0x3Fu);
    }

    [[nodiscard]] constexpr uint8_t toRaw() const noexcept {
        return static_cast<uint8_t>((static_cast<uint8_t>(first_flag) << 7) |
                                    ((second_flag & 1u) << 6) |
                                    (value & 0x3Fu));
    }

    [[nodiscard]] constexpr uint8_t operationValue() const noexcept {
        return static_cast<uint8_t>(((second_flag & 1u) << 6) | (value & 0x3Fu));
    }

    [[nodiscard]] constexpr uint8_t operationFlag() const noexcept {
        return static_cast<uint8_t>((static_cast<uint8_t>(first_flag) << 1) | (second_flag & 1u));
    }

    constexpr MultiFlagSqPtr operator+(uint32_t v) const noexcept {
        uint8_t sum = static_cast<uint8_t>((toRaw() + (v & 0xFFu)) & 0xFFu);
        return fromRaw(sum);
    }

    constexpr MultiFlagSqPtr operator-(uint32_t v) const noexcept {
        uint8_t diff = static_cast<uint8_t>((toRaw() - (v & 0xFFu)) & 0xFFu);
        return fromRaw(diff);
    }

    constexpr bool operator==(const MultiFlagSqPtr& o) const noexcept {
        return first_flag == o.first_flag && second_flag == o.second_flag && value == o.value;
    }
    constexpr bool operator!=(const MultiFlagSqPtr& o) const noexcept { return !(*this == o); }

    constexpr bool operator>(const MultiFlagSqPtr& o) const noexcept {
        bool diff_flag = first_flag ^ o.first_flag;
        bool cmp = operationValue() > o.operationValue();
        return diff_flag ^ cmp;
    }
    constexpr bool operator<(const MultiFlagSqPtr& o) const noexcept {
        bool diff_flag = first_flag ^ o.first_flag;
        bool cmp = operationValue() < o.operationValue();
        return diff_flag ^ cmp;
    }
    constexpr bool operator>=(const MultiFlagSqPtr& o) const noexcept {
        bool diff_flag = first_flag ^ o.first_flag;
        bool cmp = operationValue() >= o.operationValue();
        return diff_flag ^ cmp;
    }
    constexpr bool operator<=(const MultiFlagSqPtr& o) const noexcept {
        bool diff_flag = first_flag ^ o.first_flag;
        bool cmp = operationValue() <= o.operationValue();
        return diff_flag ^ cmp;
    }

    [[nodiscard]] constexpr bool isRotateBy(const MultiFlagSqPtr& o) const noexcept {
        return (first_flag ^ o.first_flag) && (operationValue() == o.operationValue());
    }

    [[nodiscard]] constexpr uint32_t distanceBetween(const MultiFlagSqPtr& deq) const noexcept {
        if (first_flag == deq.first_flag) {
            return static_cast<uint32_t>((operationValue() - deq.operationValue()) & 0x7Fu);
        } else {
            return static_cast<uint32_t>((MultiEntries + operationValue() - deq.operationValue()) & 0xFFu);
        }
    }

    [[nodiscard]] constexpr bool withInPhysicalQueue(const MultiFlagSqPtr& startPtr) const noexcept {
        MultiFlagSqPtr endPtr = startPtr + PhysicalSize;
        return (*this >= startPtr) && (*this < endPtr);
    }

    [[nodiscard]] constexpr bool needFlush(bool red_valid, const MultiFlagSqPtr& red_ptr) const noexcept {
        return red_valid && (*this >= red_ptr);
    }
};

// ============================================================================
// Vector LSU Shared Flow & Feedback Bundles (VSplit <-> LoadUnit/StoreUnit/LSQ/VMergeBuffer)
// ============================================================================
struct FeedbackToLsqBundle {
    bool      valid    = false;
    RobPtr352 robIdx   = {};
    uint8_t   uopIdx   = 0;
    bool      isFlush  = false;
    bool      isCommit = false;
    bool      isLast   = true;
};

struct VecLoadInBundle {
    bool           valid           = false;
    bool           ready           = true;
    RobPtr352      robIdx          = {};
    uint8_t        uopIdx          = 0;
    LqPtr120       lqIdx           = {};
    MultiFlagSqPtr sqIdx           = {};
    FtqPtr64       ftqPtr          = {};
    uint8_t        ftqOffset       = 0;
    uint64_t       fuType          = 0;
    uint16_t       fuOpType        = 0;
    uint8_t        pdest           = 0;
    bool           rfWen           = false;
    bool           fpWen           = false;
    bool           vecWen          = false;
    bool           v0Wen           = false;
    bool           vlWen           = false;
    uint8_t        vpu_vstart      = 0;
    uint8_t        vpu_veew        = 0;
    bool           loadWaitBit     = false;
    bool           loadWaitStrict  = false;
    RobPtr352      waitForRobIdx   = {};
    uint8_t        ssid            = 0;
    bool           storeSetHit     = false;
    bool           isRVC           = false;
    uint32_t       exceptionVec    = 0;
    uint64_t       vaddr           = 0;
    uint64_t       fullva          = 0;
    uint8_t        size            = 0; // alignedType (0..3 or 4=128b)
    uint16_t       mask            = 0;
    uint8_t        elemIdx         = 0;
    uint8_t        mbIndex         = 0;
    uint8_t        regOffset       = 0;
    uint8_t        elemIdxInsideVd = 0;
    bool           usSecondInv     = false;
    bool           vecActive       = true;
};

struct VecStoreInBundle {
    bool           valid        = false;
    bool           ready        = true;
    RobPtr352      robIdx       = {};
    uint8_t        uopIdx       = 0;
    LqPtr120       lqIdx        = {};
    MultiFlagSqPtr sqIdx        = {};
    FtqPtr64       ftqPtr       = {};
    uint8_t        ftqOffset    = 0;
    uint64_t       fuType       = 0;
    uint16_t       fuOpType     = 0;
    uint8_t        vpu_vstart   = 0;
    uint8_t        vpu_veew     = 0;
    bool           isRVC        = false;
    uint32_t       exceptionVec = 0;
    uint64_t       vaddr        = 0;
    uint64_t       fullva       = 0;
    uint64_t       vecBaseVaddr = 0;
    uint8_t        size         = 0;
    uint16_t       mask         = 0;
    bool           usSecondInv  = false;
    uint8_t        elemIdx      = 0;
    uint8_t        mbIndex      = 0;
};

struct VecPipeFeedbackBundle {
    bool        valid             = false;
    bool        ready             = true;
    uint8_t     mBIndex           = 0;
    bool        hit               = true;
    bool        isvec             = true;
    bool        flushState        = false;
    uint8_t     sourceType        = 0;
    uint8_t     trigger           = 0;
    bool        nc                = false;
    bool        mmio              = false;
    uint32_t    exceptionVec      = 0;
    bool        hasException      = false;
    uint64_t    vaddr             = 0;
    bool        vaNeedExt         = true;
    uint64_t    gpaddr            = 0;
    bool        isForVSnonLeafPTE = false;
    uint8_t     vstart            = 0;
    uint16_t    vecTriggerMask    = 0;
    uint8_t     elemIdx           = 0;
    uint16_t    mask              = 0;
    uint8_t     alignedType       = 0;
    uint8_t     reg_offset        = 0;
    uint8_t     elemIdxInsideVd   = 0;
    __uint128_t vecdata           = 0;
};

// ============================================================================
// Chisel Queue<T, N, Pipe, Flow>, PipelineReg<T>, NewPipelineConnect<T>
// ============================================================================

template <typename T, size_t Entries, bool Pipe = false, bool Flow = false>
class ChiselQueue {
    static_assert(Entries > 0, "ChiselQueue Entries must be > 0");
private:
    std::array<T, Entries> ram{};
    std::array<T, Entries> next_ram{};
    size_t enq_ptr = 0;
    size_t deq_ptr = 0;
    bool maybe_full = false;

    size_t next_enq_ptr = 0;
    size_t next_deq_ptr = 0;
    bool next_maybe_full = false;

public:
    void reset() {
        enq_ptr = 0;
        deq_ptr = 0;
        maybe_full = false;
        next_enq_ptr = 0;
        next_deq_ptr = 0;
        next_maybe_full = false;
    }

    [[nodiscard]] bool empty() const noexcept { return (enq_ptr == deq_ptr) && !maybe_full; }
    [[nodiscard]] bool full() const noexcept { return (enq_ptr == deq_ptr) && maybe_full; }

    [[nodiscard]] size_t count() const noexcept {
        size_t diff = (enq_ptr >= deq_ptr) ? (enq_ptr - deq_ptr) : (Entries + enq_ptr - deq_ptr);
        if (maybe_full && enq_ptr == deq_ptr) return Entries;
        return diff;
    }

    [[nodiscard]] bool canEnq(bool deq_ready = false) const noexcept {
        if constexpr (Pipe) {
            return !full() || deq_ready;
        } else {
            return !full();
        }
    }

    [[nodiscard]] bool deqValid(bool enq_valid = false) const noexcept {
        if constexpr (Flow) {
            return !empty() || enq_valid;
        } else {
            return !empty();
        }
    }

    [[nodiscard]] T deqBits(const T& enq_bits = T{}) const noexcept {
        if constexpr (Flow) {
            if (empty()) return enq_bits;
        }
        return ram[deq_ptr];
    }

    void evalComb(bool enq_valid, const T& enq_bits, bool deq_ready,
                  bool& enq_ready_out, bool& deq_valid_out, T& deq_bits_out,
                  bool flush = false) {
        enq_ready_out = canEnq(deq_ready);
        deq_valid_out = deqValid(enq_valid);
        deq_bits_out  = deqBits(enq_bits);

        bool do_enq = enq_valid && enq_ready_out;
        bool do_deq = deq_valid_out && deq_ready;
        if constexpr (Flow) {
            if (empty() && deq_ready) {
                do_enq = false;
                do_deq = false;
            }
        }

        next_ram = ram;
        next_enq_ptr = enq_ptr;
        next_deq_ptr = deq_ptr;
        next_maybe_full = maybe_full;

        if (do_enq) {
            next_ram[enq_ptr] = enq_bits;
            next_enq_ptr = (enq_ptr + 1 == Entries) ? 0 : (enq_ptr + 1);
        }
        if (do_deq) {
            next_deq_ptr = (deq_ptr + 1 == Entries) ? 0 : (deq_ptr + 1);
        }
        if (do_enq != do_deq) {
            next_maybe_full = do_enq;
        }
        if (flush) {
            next_enq_ptr = 0;
            next_deq_ptr = 0;
            next_maybe_full = false;
        }
    }

    void posedge(bool in_reset = false) {
        ram = next_ram; // Un-reset SRAM/Reg payload in Chisel Queue
        if (in_reset) {
            enq_ptr = 0;
            deq_ptr = 0;
            maybe_full = false;
        } else {
            enq_ptr = next_enq_ptr;
            deq_ptr = next_deq_ptr;
            maybe_full = next_maybe_full;
        }
    }
};

/**
 * PipelineReg<T>: Mirrors AddPipelineReg / NewPipelineConnect single-stage latch.
 */
template <typename T>
class PipelineReg {
public:
    Reg<bool> valid{false};
    RegEnable<T> bits{};

    void reset() { valid.reset(); }

    void evalComb(bool in_valid, const T& in_bits, bool out_ready,
                  bool& in_ready_out, bool& out_valid_out, T& out_bits_out,
                  bool flush = false) {
        out_valid_out = valid.read();
        out_bits_out = bits.read();
        in_ready_out = !valid.read() || out_ready;

        bool in_fire = in_valid && in_ready_out;
        bool out_fire = valid.read() && out_ready;

        bits.update(in_bits, in_fire);
        if (flush) {
            valid.write(false);
        } else if (in_fire) {
            valid.write(true);
        } else if (out_fire) {
            valid.write(false);
        } else {
            valid.write(valid.read());
        }
    }

    void posedge(bool in_reset = false) {
        bits.posedge();
        if (in_reset) {
            valid.reset();
        } else {
            valid.posedge();
        }
    }
};

// ============================================================================
// RRArbiterInit<N>: Exact 1:1 match with utility/RRArbiterInit
// ============================================================================

template <size_t N>
class RRArbiterInit {
    static_assert(N > 0, "RRArbiterInit requires N > 0");
private:
    Reg<uint8_t> last_grant{0};

public:
    void reset() { last_grant.reset(); }

    void evalComb(const std::array<bool, N>& in_valid, bool out_ready,
                  std::array<bool, N>& in_ready, bool& out_valid, size_t& chosen) {
        const uint8_t lg = last_grant.read();
        out_valid = false;
        chosen = N - 1;

        // Priority 1: indices > last_grant
        bool found_gt = false;
        for (size_t i = 0; i < N; ++i) {
            if (i > lg && in_valid[i]) {
                chosen = i;
                out_valid = true;
                found_gt = true;
                break;
            }
        }
        // Priority 2: indices 0 .. N-1
        if (!found_gt) {
            for (size_t i = 0; i < N; ++i) {
                if (in_valid[i]) {
                    chosen = i;
                    out_valid = true;
                    break;
                }
            }
        }

        // Ready generation matching Chisel RRArbiter:
        // Grant goes to first valid > lg, or if none > lg, first valid >= 0.
        bool any_gt_valid = false;
        for (size_t i = 0; i < N; ++i) {
            if (i > lg && in_valid[i]) { any_gt_valid = true; break; }
        }
        bool seen_gt = false;
        bool seen_all = false;
        for (size_t i = 0; i < N; ++i) {
            bool grant_i = false;
            if (i > lg) {
                grant_i = !seen_gt;
                if (in_valid[i]) seen_gt = true;
            } else {
                grant_i = !any_gt_valid && !seen_all;
            }
            if (in_valid[i]) seen_all = true;
            in_ready[i] = grant_i && out_ready;
        }

        if (out_valid && out_ready) {
            last_grant.write(static_cast<uint8_t>(chosen));
        } else {
            last_grant.write(lg);
        }
    }

    void posedge(bool in_reset = false) {
        if (in_reset) last_grant.reset();
        else last_grant.posedge();
    }
};

// ============================================================================
// MemPseudoLRU & ValidMemPseudoLRU: Exact 1:1 match with RocketChip Replacement.scala
// ============================================================================

namespace plru_detail {
    inline constexpr size_t ceilLog2(size_t x) noexcept {
        if (x <= 1) return 0;
        size_t r = 0;
        size_t v = x - 1;
        while (v > 0) { v >>= 1; ++r; }
        return r;
    }

    inline uint64_t extractBits(uint64_t val, int hi, int lo) noexcept {
        if (hi < lo || hi < 0) return 0;
        int w = hi - lo + 1;
        uint64_t mask = (w >= 64) ? ~0ULL : ((1ULL << w) - 1ULL);
        return (val >> lo) & mask;
    }

    inline uint64_t getNextState(uint64_t state, size_t touch_way, size_t tree_nways) noexcept {
        if (tree_nways > 2) {
            const size_t lg = ceilLog2(tree_nways);
            const size_t right_nways = size_t{1} << (lg - 1);
            const size_t left_nways = tree_nways - right_nways;
            const bool set_left_older = ((touch_way >> (lg - 1)) & 1u) == 0;
            const uint64_t left_state = extractBits(state, static_cast<int>(tree_nways) - 3, static_cast<int>(right_nways) - 1);
            const uint64_t right_state = extractBits(state, static_cast<int>(right_nways) - 2, 0);

            if (left_nways > 1) {
                const size_t left_lg = ceilLog2(left_nways);
                const size_t right_lg = ceilLog2(right_nways);
                const uint64_t next_left = set_left_older
                    ? left_state
                    : getNextState(left_state, touch_way & ((size_t{1} << left_lg) - 1), left_nways);
                const uint64_t next_right = set_left_older
                    ? getNextState(right_state, touch_way & ((size_t{1} << right_lg) - 1), right_nways)
                    : right_state;
                return (uint64_t{set_left_older} << (tree_nways - 2)) |
                       (next_left << (right_nways - 1)) |
                       next_right;
            } else {
                const size_t right_lg = ceilLog2(right_nways);
                const uint64_t next_right = set_left_older
                    ? getNextState(right_state, touch_way & ((size_t{1} << right_lg) - 1), right_nways)
                    : right_state;
                return (uint64_t{set_left_older} << (tree_nways - 2)) | next_right;
            }
        } else if (tree_nways == 2) {
            return (touch_way & 1u) ? 0ULL : 1ULL;
        } else {
            return 0ULL;
        }
    }

    inline size_t getReplaceWay(uint64_t state, size_t tree_nways) noexcept {
        if (tree_nways > 2) {
            const size_t lg = ceilLog2(tree_nways);
            const size_t right_nways = size_t{1} << (lg - 1);
            const size_t left_nways = tree_nways - right_nways;
            const bool left_older = ((state >> (tree_nways - 2)) & 1ULL) != 0;
            const uint64_t left_state = extractBits(state, static_cast<int>(tree_nways) - 3, static_cast<int>(right_nways) - 1);
            const uint64_t right_state = extractBits(state, static_cast<int>(right_nways) - 2, 0);
            const size_t sub = left_older
                ? ((left_nways > 1) ? getReplaceWay(left_state, left_nways) : 0)
                : getReplaceWay(right_state, right_nways);
            return (size_t{left_older} << (lg - 1)) | sub;
        } else if (tree_nways == 2) {
            return static_cast<size_t>(state & 1ULL);
        } else {
            return 0;
        }
    }

    // valids_msb_first[0] corresponds to way (tree_nways - 1), valids_msb_first[tree_nways - 1] to way 0
    inline std::pair<bool, size_t> getValidReplaceWay(uint64_t state, size_t tree_nways, const bool* valids_msb_first) noexcept {
        if (tree_nways > 2) {
            const size_t lg = ceilLog2(tree_nways);
            const size_t right_nways = size_t{1} << (lg - 1);
            const size_t left_nways = tree_nways - right_nways;
            const bool left_older = ((state >> (tree_nways - 2)) & 1ULL) != 0;
            const uint64_t left_state = extractBits(state, static_cast<int>(tree_nways) - 3, static_cast<int>(right_nways) - 1);
            const uint64_t right_state = extractBits(state, static_cast<int>(right_nways) - 2, 0);

            auto [lv, lway] = getValidReplaceWay(left_state, left_nways, valids_msb_first);
            auto [rv, rway] = getValidReplaceWay(right_state, right_nways, valids_msb_first + left_nways);
            size_t res = lway;
            if (lv && rv) {
                res = (size_t{left_older} << (lg - 1)) | (left_older ? lway : rway);
            } else if (lv || rv) {
                res = (size_t{lv} << (lg - 1)) | (lv ? lway : rway);
            }
            return {lv || rv, res};
        } else if (tree_nways == 2) {
            const bool v0 = valids_msb_first[0]; // way 1
            const bool v1 = valids_msb_first[1]; // way 0
            size_t res = 0;
            if (v0 && v1) {
                res = static_cast<size_t>(state & 1ULL);
            } else if (v0 || v1) {
                res = v0 ? 1 : 0;
            }
            return {v0 || v1, res};
        } else {
            return {valids_msb_first[0], 0};
        }
    }
} // namespace plru_detail

template <size_t NWays>
class MemPseudoLRU {
    static_assert(NWays >= 2 && NWays <= 64, "MemPseudoLRU supports 2..64 ways");
private:
    Reg<uint64_t> state_reg{0};

public:
    void reset() { state_reg.reset(); }
    [[nodiscard]] uint64_t readState() const noexcept { return state_reg.read(); }
    [[nodiscard]] size_t way() const noexcept { return plru_detail::getReplaceWay(state_reg.read(), NWays); }

    [[nodiscard]] std::pair<bool, size_t> validWay(const std::array<bool, NWays>& candidates_lsb_first) const noexcept {
        std::array<bool, NWays> rev{};
        for (size_t i = 0; i < NWays; ++i) {
            rev[i] = candidates_lsb_first[NWays - 1 - i];
        }
        return plru_detail::getValidReplaceWay(state_reg.read(), NWays, rev.data());
    }

    static constexpr size_t WayBitsMask = (size_t{1} << plru_detail::ceilLog2(NWays)) - 1;

    template <size_t NumPorts>
    void evalCombAccess(const std::array<Valid<size_t>, NumPorts>& touches) {
        uint64_t s = state_reg.read();
        for (size_t i = 0; i < NumPorts; ++i) {
            if (touches[i].valid) {
                s = plru_detail::getNextState(s, touches[i].bits & WayBitsMask, NWays);
            }
        }
        state_reg.write(s);
    }

    void access(size_t touch_way) {
        uint64_t nxt = plru_detail::getNextState(state_reg.read(), touch_way & WayBitsMask, NWays);
        state_reg.write(nxt);
        state_reg.posedge();
    }

    void evalCombSingle(bool valid, size_t touch_way) {
        uint64_t s = state_reg.read();
        if (valid) {
            s = plru_detail::getNextState(s, touch_way & WayBitsMask, NWays);
        }
        state_reg.write(s);
    }

    void posedge(bool in_reset = false) {
        if (in_reset) state_reg.reset();
        else state_reg.posedge();
    }
};

// ============================================================================
// CSR, Sfence, Trigger & PMP / PMA Bundles and Hardware Checkers
// ============================================================================

struct MemSfenceBundle {
    bool valid = false;
    bool rs1 = false;
    bool rs2 = false;
    uint64_t addr = 0; // 50b
    uint16_t id = 0;   // 16b asid/vmid
    bool flushPipe = false;
    bool hv = false;
    bool hg = false;
};

struct MemTlbCsrBundle {
    uint8_t satp_mode = 0;
    uint16_t satp_asid = 0;
    uint64_t satp_ppn = 0;
    bool satp_changed = false;

    uint8_t vsatp_mode = 0;
    uint16_t vsatp_asid = 0;
    uint64_t vsatp_ppn = 0;
    bool vsatp_changed = false;

    uint8_t hgatp_mode = 0;
    uint16_t hgatp_vmid = 0;
    uint64_t hgatp_ppn = 0;
    bool hgatp_changed = false;

    bool mbmc_BME = false;
    bool mbmc_CMODE = false;
    bool mbmc_BCLEAR = false;
    uint64_t mbmc_BMA = 0;

    bool priv_mxr = false;
    bool priv_sum = false;
    bool priv_vmxr = false;
    bool priv_vsum = false;
    bool priv_virt = false;
    bool priv_virt_changed = false;
    bool priv_spvp = false;
    uint8_t priv_imode = 3; // ModeM on reset/default
    uint8_t priv_dmode = 3;
    bool priv_debug = false;

    bool mPBMTE = false;
    bool hPBMTE = false;

    uint8_t pmm_mseccfg = 0;
    uint8_t pmm_menvcfg = 0;
    uint8_t pmm_henvcfg = 0;
    uint8_t pmm_hstatus = 0;
    uint8_t pmm_senvcfg = 0;
};

struct CustomCsrCtrlBundle {
    bool l1I_pf_enable = false;
    bool l2_pf_enable = false;
    bool l1D_pf_enable = false;
    bool l1D_pf_train_on_hit = false;
    bool l1D_pf_enable_agt = false;
    bool l1D_pf_enable_pht = false;
    uint8_t l1D_pf_active_threshold = 0;
    uint8_t l1D_pf_active_stride = 0;
    bool l1D_pf_stride_enable = false;
    bool l2_pf_store_only = false;
    bool l2_pf_recv_enable = false;
    bool l2_pf_pbop_enable = false;
    bool l2_pf_vbop_enable = false;
    bool l2_pf_cdp_enable = false;
    uint16_t l2_pf_delay_latency = 0;
    bool l1D_pf_stream_enable = false;

    uint32_t sbuffer_timeout = (1u << 20);
    bool ldld_vio_check_enable = true;
    bool cache_error_enable = false;
    bool uncache_write_outstanding_enable = false;
    bool power_down_enable = false;
    bool flush_l2_enable = false;

    bool distribute_csr_w_valid = false;
    uint16_t distribute_csr_w_addr = 0;
    uint64_t distribute_csr_w_data = 0;
};

struct PMPRespBundle {
    bool ld = false;
    bool st = false;
    bool instr = false;
    bool mmio = false;
    bool atomic = false;
};

struct PMPCfgEntry {
    bool l = false;
    bool c = false;
    bool atomic = false;
    uint8_t a = 0; // 0: OFF, 1: TOR, 2: NA4, 3: NAPOT
    bool x = false;
    bool w = false;
    bool r = false;
};

struct PMPEntry {
    PMPCfgEntry cfg{};
    uint64_t addr = 0; // paddr >> 2 (46-bit for 48-bit PAddr)
    uint64_t mask = 0xFFFULL;

    static constexpr uint64_t computeMatchMask(uint8_t a_field, uint64_t paddr_shr2) noexcept {
        // PlatformGrain = 12 (4KB), PMPOffBits = 2
        uint64_t c_addr = ((paddr_shr2 << 1) | (a_field & 1u)) | (((1ULL << 12) - 1ULL) >> 2);
        uint64_t low_ones = c_addr & (~(c_addr + 1ULL));
        return (low_ones << 2) | 0x3ULL;
    }

    [[nodiscard]] bool isMatch(uint64_t req_paddr, const PMPEntry& prev_entry) const noexcept {
        if (cfg.a == 0) return false;
        if (cfg.a == 1) {
            // TOR: [prev_addr << 2 (clear grain), addr << 2 (clear grain))
            uint64_t lo = (prev_entry.addr << 2) & ~0xFFFULL;
            uint64_t hi = (addr << 2) & ~0xFFFULL;
            return req_paddr >= lo && req_paddr < hi;
        }
        // NAPOT (PlatformGrain = 12 => CoarserGrain = true, a[1] == 1 is NAPOT)
        uint64_t base = (addr << 2) & ~mask;
        return ((req_paddr ^ base) & ~mask) == 0;
    }
};

/**
 * PMP & PMA Hardware Module (Mirrors backend/fu/PMP.scala & SoC.scala PMAConfigs).
 * NumPMPReal = 32, NumPMAReal = 32, PlatformGrain = 12 (4KB).
 */
class PMPModule {
public:
    static constexpr size_t NumPMPReal = 32;
    static constexpr size_t NumPMAReal = 32;

    std::array<PMPEntry, NumPMPReal> pmp{};
    std::array<PMPEntry, NumPMAReal> pma{};

private:
    std::array<PMPEntry, NumPMPReal> next_pmp{};
    std::array<PMPEntry, NumPMAReal> next_pma{};
    // 1:1 utility/RegMap.scala:50-56 MaskedRegMap 1-cycle staging (wen_reg + waddr_reg + wdata_reg)
    bool wen_reg = false;
    bool next_wen_reg = false;
    uint16_t waddr_reg = 0;
    uint16_t next_waddr_reg = 0;
    uint64_t wdata_reg = 0;
    uint64_t next_wdata_reg = 0;

    static void applyEntryWrite(std::array<PMPEntry, 32>& cur,
                                std::array<PMPEntry, 32>& nxt,
                                uint16_t cfg_base, uint16_t addr_base,
                                bool allow_c_atomic,
                                uint16_t waddr, uint64_t wdata) noexcept {
        if (waddr >= cfg_base && waddr <= cfg_base + 6 && ((waddr - cfg_base) & 1u) == 0) {
            size_t base = ((waddr - cfg_base) / 2) * 8;
            for (size_t i = 0; i < 8 && (base + i) < 32; ++i) {
                if (!cur[base + i].cfg.l) {
                    uint8_t b = static_cast<uint8_t>((wdata >> (i * 8)) & 0xFFu);
                    PMPCfgEntry c{};
                    c.l = ((b >> 7) & 1u) != 0;
                    c.c = allow_c_atomic ? (((b >> 6) & 1u) != 0) : false;
                    c.atomic = allow_c_atomic ? (((b >> 5) & 1u) != 0) : false;
                    uint8_t raw_a = (b >> 3) & 0x3u;
                    c.a = static_cast<uint8_t>(((raw_a & 2u) | ((raw_a != 0) ? 1u : 0u)));
                    c.x = ((b >> 2) & 1u) != 0;
                    c.r = (b & 1u) != 0;
                    c.w = (((b >> 1) & 1u) != 0) && c.r;
                    nxt[base + i].cfg = c;
                    if (c.a >= 2) {
                        nxt[base + i].mask = PMPEntry::computeMatchMask(c.a, cur[base + i].addr);
                    }
                }
            }
        } else if (waddr >= addr_base && waddr < addr_base + 32) {
            size_t idx = waddr - addr_base;
            bool next_tor_locked = (idx + 1 < 32) && cur[idx + 1].cfg.l && (cur[idx + 1].cfg.a == 1);
            if (!cur[idx].cfg.l && !next_tor_locked) {
                uint64_t pa = wdata & 0x3FFFFFFFFFFFULL;
                nxt[idx].addr = pa;
                nxt[idx].mask = PMPEntry::computeMatchMask(cur[idx].cfg.a, pa);
            }
        }
    }

    void initDefaultPMA() noexcept {
        for (auto& e : pmp) e = PMPEntry{};
        for (auto& e : pma) e = PMPEntry{};

        // Exact PMP.sv:1388-1423 & PMAEntryHandleModule.sv:381-415 reset initialization:
        // Free software-overridable PMA slots at 0..17, hardware default PMAConfigs at 18..31!
        auto setTor = [&](size_t idx, uint64_t bound_addr, bool c, bool atomic, bool x, bool w, bool r) {
            pma[idx].cfg = PMPCfgEntry{false, c, atomic, 1, x, w, r};
            pma[idx].addr = bound_addr >> 2;
            pma[idx].mask = 0xFFFULL;
        };
        pma[18] = PMPEntry{};
        setTor(19, 0x10000000ULL,    false, false, false, true,  true);
        setTor(20, 0x20000000ULL,    false, false, true,  true,  true);
        setTor(21, 0x30010000ULL,    false, false, false, true,  true);
        setTor(22, 0x30050000ULL,    false, false, false, true,  true);
        setTor(23, 0x38020000ULL,    false, false, false, true,  true);
        setTor(24, 0x38021000ULL,    false, false, true,  true,  true);
        setTor(25, 0x38022000ULL,    false, false, false, true,  true);
        setTor(26, 0x39000000ULL,    false, false, false, true,  true);
        setTor(27, 0x39002000ULL,    false, false, false, true,  true);
        setTor(28, 0x3A000000ULL,    false, false, false, false, false);
        setTor(29, 0x80000000ULL,    false, false, false, true,  true);
        setTor(30, 0x80000000000ULL, true,  true,  true,  true,  true);
        pma[31].cfg = PMPCfgEntry{false, false, false, 3, false, false, false};
        pma[31].addr = ((0x1000000000000ULL >> 1) - 1ULL) >> 2;
        pma[31].mask = 0xFFFFFFFFFFFFULL;
    }

public:
    PMPModule() { reset(); }

    void reset() {
        initDefaultPMA();
        next_pmp = pmp;
        next_pma = pma;
        wen_reg = next_wen_reg = false;
        waddr_reg = next_waddr_reg = 0;
        wdata_reg = next_wdata_reg = 0;
    }

    void evalComb(bool csr_w_valid, uint16_t csr_w_addr, uint64_t csr_w_data) {
        next_pmp = pmp;
        next_pma = pma;
        if (wen_reg) {
            applyEntryWrite(pmp, next_pmp, 0x3A0u, 0x3B0u, false, waddr_reg, wdata_reg);
            applyEntryWrite(pma, next_pma, 0x7C0u, 0x7C8u, true,  waddr_reg, wdata_reg);
        }
        next_wen_reg   = csr_w_valid;
        next_waddr_reg = csr_w_valid ? csr_w_addr : waddr_reg;
        next_wdata_reg = csr_w_valid ? csr_w_data : wdata_reg;
    }

    void posedge(bool in_reset = false) {
        if (in_reset) reset();
        else {
            pmp = next_pmp;
            pma = next_pma;
            wen_reg   = next_wen_reg;
            waddr_reg = next_waddr_reg;
            wdata_reg = next_wdata_reg;
        }
    }

    // Same-cycle combinational check (used by L2TLB PMPChecker(sameCycle=true))
    [[nodiscard]] PMPRespBundle checkComb(uint64_t paddr, uint8_t cmd, uint8_t priv_mode, bool debug_mode) const noexcept {
        const bool passThrough = (priv_mode > 1);
        PMPCfgEntry pmp_res{};
        pmp_res.r = passThrough;
        pmp_res.w = passThrough;
        pmp_res.x = passThrough;

        PMPEntry prev_pmp{};
        for (size_t i = 0; i < NumPMPReal; ++i) {
            const auto& e = pmp[i];
            bool dbg_ok = (paddr >= 0x38020000ULL && paddr <= 0x38020FFFULL) ? debug_mode : true;
            if (e.isMatch(paddr, prev_pmp) && dbg_ok) {
                bool ignore = passThrough && !e.cfg.l;
                pmp_res.r = e.cfg.r || ignore;
                pmp_res.w = e.cfg.w || ignore;
                pmp_res.x = e.cfg.x || ignore;
                break;
            }
            prev_pmp = e;
        }

        PMPCfgEntry pma_res{};
        PMPEntry prev_pma{};
        for (size_t i = 0; i < NumPMAReal; ++i) {
            const auto& e = pma[i];
            if (e.isMatch(paddr, prev_pma)) {
                pma_res = e.cfg;
                break;
            }
            prev_pma = e;
        }

        // TlbCmd (MMUBundle.scala:437-450, PMP.scala:405-408, PMA.scala:213-216):
        // read=0, write=1, exec=2, atom_read(lr)=4, atom_write(sc/amo)=5
        const bool is_amo  = (cmd == 0x5u);
        const bool is_read = ((cmd & 0x3u) == 0u);
        const bool is_wr   = ((cmd & 0x3u) == 1u);
        const bool is_exec = ((cmd & 0x3u) == 2u);

        PMPRespBundle out{};
        bool pmp_ld_fault = is_read && !is_amo && !pmp_res.r;
        bool pmp_st_fault = (is_wr || is_amo) && !pmp_res.w;
        bool pmp_in_fault = is_exec && !pmp_res.x;

        bool pma_ld_fault = is_read && !pma_res.r;
        bool pma_st_fault = is_amo ? !(pma_res.atomic && pma_res.w) : (is_wr && !pma_res.w);
        bool pma_in_fault = is_exec && !pma_res.x;

        out.ld     = pmp_ld_fault || pma_ld_fault;
        out.st     = pmp_st_fault || pma_st_fault;
        out.instr  = pmp_in_fault || pma_in_fault;
        out.mmio   = !pma_res.c;
        out.atomic = pma_res.atomic;
        return out;
    }
};

/**
 * PMPChecker: 1-cycle registered checker (leaveHitMux=true in MemBlock.scala)
 * Request arrives in S1 (from DTLB pmp port when req_out_v is valid), response valid in S2!
 */
class RegisteredPMPChecker {
private:
    RegEnable<uint64_t> s1_paddr{0};
    RegEnable<uint8_t> s1_cmd{0};

public:
    PMPRespBundle resp{};

    void reset() { resp = PMPRespBundle{}; }

    void evalComb(const PMPModule& pmp_mod, bool req_valid, uint64_t req_addr, uint8_t req_cmd,
                  uint8_t priv_dmode, bool priv_debug) {
        // Output in S2 uses latched S1 paddr/cmd against current PMP/PMA tables
        resp = pmp_mod.checkComb(s1_paddr.read(), s1_cmd.read(), priv_dmode, priv_debug);
        s1_paddr.update(req_addr, req_valid);
        s1_cmd.update(req_cmd, req_valid);
    }

    void posedge() {
        s1_paddr.posedge();
        s1_cmd.posedge();
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_PMP_HH__
