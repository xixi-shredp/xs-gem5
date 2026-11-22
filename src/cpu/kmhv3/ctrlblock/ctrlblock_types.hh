#ifndef __CPU_KMHV3_CTRLBLOCK_TYPES_HH__
#define __CPU_KMHV3_CTRLBLOCK_TYPES_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"

namespace gem5::kmhv3 {

using RabPtr = CircularQueuePtr<DefaultConfigParams::RabSize>;
using VTypeBufPtr = CircularQueuePtr<DefaultConfigParams::VTypeBufferSize>;
using SnptPtr = CircularQueuePtr<DefaultConfigParams::RenameSnapshotNum>;

// Exact 36-bit One-Hot FuType definitions matching rtl/src/main/scala/xiangshan/backend/fu/FuType.scala
namespace FuTypeOH {
    static constexpr uint8_t JMP      = 0;
    static constexpr uint8_t BRH      = 1;
    static constexpr uint8_t I2F      = 2;
    static constexpr uint8_t I2V      = 3;
    static constexpr uint8_t F2V      = 4;
    static constexpr uint8_t CSR      = 5;
    static constexpr uint8_t ALU      = 6;
    static constexpr uint8_t MUL      = 7;
    static constexpr uint8_t DIV      = 8;
    static constexpr uint8_t FENCE    = 9;
    static constexpr uint8_t BKU      = 10;

    static constexpr uint8_t FALU     = 11;
    static constexpr uint8_t FMAC     = 12;
    static constexpr uint8_t FCVT     = 13;
    static constexpr uint8_t FDIVSQRT = 14;
    static constexpr uint8_t FCMP     = 15;

    static constexpr uint8_t LDU      = 16;
    static constexpr uint8_t STU      = 17;
    static constexpr uint8_t MOU      = 18;

    static constexpr uint8_t VIPU     = 19;
    static constexpr uint8_t VIALUF   = 20;
    static constexpr uint8_t VPPU     = 21;
    static constexpr uint8_t VIMAC    = 22;
    static constexpr uint8_t VIDIV    = 23;
    static constexpr uint8_t VFALU    = 24;
    static constexpr uint8_t VMOVE    = 25;
    static constexpr uint8_t VFMA     = 26;
    static constexpr uint8_t VFDIV    = 27;
    static constexpr uint8_t VFCVT    = 28;
    static constexpr uint8_t VSETIWI  = 29;
    static constexpr uint8_t VSETIWF  = 30;
    static constexpr uint8_t VSETFWF  = 31;

    static constexpr uint8_t VLDU     = 32;
    static constexpr uint8_t VSTU     = 33;
    static constexpr uint8_t VSEGLDU  = 34;
    static constexpr uint8_t VSEGSTU  = 35;

    static constexpr size_t NUM       = 36;

    constexpr uint64_t mask(uint8_t id) noexcept { return 1ULL << id; }
    constexpr bool has(uint64_t ft, uint8_t id) noexcept { return ((ft >> id) & 1ULL) != 0; }

    constexpr uint64_t MASK_JMP      = mask(JMP);
    constexpr uint64_t MASK_BRH      = mask(BRH);
    constexpr uint64_t MASK_CSR      = mask(CSR);
    constexpr uint64_t MASK_ALU      = mask(ALU);
    constexpr uint64_t MASK_FENCE    = mask(FENCE);
    constexpr uint64_t MASK_LDU      = mask(LDU);
    constexpr uint64_t MASK_STU      = mask(STU);
    constexpr uint64_t MASK_MOU      = mask(MOU);
    constexpr uint64_t MASK_SCALA_MEM = MASK_LDU | MASK_STU | MASK_MOU;
    constexpr uint64_t MASK_FP_ARITH = mask(FALU) | mask(FCVT) | mask(FMAC) | mask(FDIVSQRT) | mask(F2V) | mask(FCMP);
    constexpr uint64_t MASK_VEC_OPI  = mask(VIPU) | mask(VIALUF) | mask(VPPU) | mask(VIMAC) | mask(VIDIV);
    constexpr uint64_t MASK_VEC_OPF  = mask(VFALU) | mask(VFMA) | mask(VFDIV) | mask(VFCVT);
    constexpr uint64_t MASK_VEC_VSET = mask(VSETIWI) | mask(VSETIWF) | mask(VSETFWF);
    constexpr uint64_t MASK_VEC_ARITH = MASK_VEC_OPI | MASK_VEC_OPF;
    constexpr uint64_t MASK_VEC_MEM  = mask(VLDU) | mask(VSTU) | mask(VSEGLDU) | mask(VSEGSTU);
    constexpr uint64_t MASK_VEC_ALL  = MASK_VEC_VSET | MASK_VEC_ARITH | MASK_VEC_MEM | mask(VMOVE);

    constexpr bool isJump(uint64_t ft) noexcept { return (ft & MASK_JMP) != 0; }
    constexpr bool isBrh(uint64_t ft) noexcept { return (ft & MASK_BRH) != 0; }
    constexpr bool isBJU(uint64_t ft) noexcept { return (ft & (MASK_BRH | MASK_JMP)) != 0; }
    constexpr bool isAlu(uint64_t ft) noexcept { return (ft & MASK_ALU) != 0; }
    constexpr bool isCsr(uint64_t ft) noexcept { return (ft & MASK_CSR) != 0; }
    constexpr bool isFence(uint64_t ft) noexcept { return (ft & MASK_FENCE) != 0; }
    constexpr bool isLoad(uint64_t ft) noexcept { return (ft & MASK_LDU) != 0; }
    constexpr bool isStore(uint64_t ft) noexcept { return (ft & MASK_STU) != 0; }
    constexpr bool isLoadStore(uint64_t ft) noexcept { return (ft & (MASK_LDU | MASK_STU)) != 0; }
    constexpr bool isAMO(uint64_t ft) noexcept { return (ft & MASK_MOU) != 0; }
    constexpr bool isMem(uint64_t ft) noexcept { return (ft & MASK_SCALA_MEM) != 0; }
    constexpr bool isFArith(uint64_t ft) noexcept { return (ft & MASK_FP_ARITH) != 0; }
    constexpr bool isVArith(uint64_t ft) noexcept { return (ft & MASK_VEC_ARITH) != 0; }
    constexpr bool isVset(uint64_t ft) noexcept { return (ft & MASK_VEC_VSET) != 0; }
    constexpr bool isVsetRvfWvf(uint64_t ft) noexcept { return (ft & mask(VSETFWF)) != 0; }
    constexpr bool isVls(uint64_t ft) noexcept { return (ft & MASK_VEC_MEM) != 0; }
    constexpr bool isVLoad(uint64_t ft) noexcept { return (ft & (mask(VLDU) | mask(VSEGLDU))) != 0; }
    constexpr bool isVStore(uint64_t ft) noexcept { return (ft & (mask(VSTU) | mask(VSEGSTU))) != 0; }
    constexpr bool isVNonsegLoad(uint64_t ft) noexcept { return (ft & mask(VLDU)) != 0; }
    constexpr bool isVNonsegStore(uint64_t ft) noexcept { return (ft & mask(VSTU)) != 0; }
    constexpr bool isVsegls(uint64_t ft) noexcept { return (ft & (mask(VSEGLDU) | mask(VSEGSTU))) != 0; }
    constexpr bool isVall(uint64_t ft) noexcept { return (ft & MASK_VEC_ALL) != 0; }
    constexpr bool isBlockBackCompress(uint64_t ft) noexcept { return (ft & (MASK_BRH | MASK_JMP)) != 0; }
} // namespace FuTypeOH

// 4-bit SrcType matching package.scala
namespace RtlSrcType {
    static constexpr uint8_t IMM = 0;
    static constexpr uint8_t PC  = 0;
    static constexpr uint8_t XP  = 1;
    static constexpr uint8_t FP  = 2;
    static constexpr uint8_t VP  = 4;
    static constexpr uint8_t V0  = 8;
    static constexpr uint8_t NO  = 0;

    constexpr bool isImm(uint8_t s) noexcept { return s == IMM; }
    constexpr bool isXp(uint8_t s) noexcept { return (s & 0x1u) != 0; }
    constexpr bool isFp(uint8_t s) noexcept { return (s & 0x2u) != 0; }
    constexpr bool isVp(uint8_t s) noexcept { return (s & 0x4u) != 0; }
    constexpr bool isV0(uint8_t s) noexcept { return (s & 0x8u) != 0; }
} // namespace RtlSrcType

// 4-bit SelImm matching package.scala:954
namespace RtlSelImm {
    static constexpr uint8_t X             = 0b0000;
    static constexpr uint8_t IMM_SB        = 0b0001;
    static constexpr uint8_t IMM_U         = 0b0010;
    static constexpr uint8_t IMM_UJ        = 0b0011;
    static constexpr uint8_t IMM_I         = 0b0100;
    static constexpr uint8_t IMM_Z         = 0b0101;
    static constexpr uint8_t INVALID_INSTR = 0b0110;
    static constexpr uint8_t IMM_X         = 0b0111;
    static constexpr uint8_t IMM_B6        = 0b1000;
    static constexpr uint8_t IMM_OPIVIS    = 0b1001;
    static constexpr uint8_t IMM_OPIVIU    = 0b1010;
    static constexpr uint8_t IMM_LUI32     = 0b1011;
    static constexpr uint8_t IMM_VSETVLI   = 0b1100;
    static constexpr uint8_t IMM_VSETIVLI  = 0b1101;
    static constexpr uint8_t IMM_S         = 0b1110;
    static constexpr uint8_t IMM_VRORVI    = 0b1111;
} // namespace RtlSelImm

// 2-bit CommitType matching package.scala:145
namespace RtlCommitType {
    static constexpr uint8_t NORMAL = 0;
    static constexpr uint8_t BRANCH = 1;
    static constexpr uint8_t LOAD   = 2;
    static constexpr uint8_t STORE  = 3;

    constexpr bool isLoadStore(uint8_t c) noexcept { return (c & 2u) != 0; }
} // namespace RtlCommitType

// 4-bit Trace Itype matching trace/Interface.scala:64
namespace RtlItype {
    static constexpr uint8_t NONE                   = 0;
    static constexpr uint8_t EXCEPTION              = 1;
    static constexpr uint8_t INTERRUPT              = 2;
    static constexpr uint8_t EXP_INT_RETURN         = 3;
    static constexpr uint8_t NON_TAKEN              = 4;
    static constexpr uint8_t TAKEN                  = 5;
    static constexpr uint8_t UNINFERABLE_JUMP       = 6;
    static constexpr uint8_t RESERVED               = 7;
    static constexpr uint8_t UNINFERABLE_CALL       = 8;
    static constexpr uint8_t INFERABLE_CALL         = 9;
    static constexpr uint8_t UNINFERABLE_TAIL_CALL  = 10;
    static constexpr uint8_t INFERABLE_TAIL_CALL    = 11;
    static constexpr uint8_t COROUTINE_SWAP         = 12;
    static constexpr uint8_t FUNCTION_RETURN        = 13;
    static constexpr uint8_t OTHER_UNINFERABLE_JUMP = 14;
    static constexpr uint8_t OTHER_INFERABLE_JUMP   = 15;

    constexpr bool isTrapOrXret(uint8_t t) noexcept {
        return t == EXCEPTION || t == INTERRUPT || t == EXP_INT_RETURN;
    }
    constexpr bool isNonTaken(uint8_t t) noexcept { return t == NON_TAKEN; }
    constexpr bool isPush(uint8_t t) noexcept {
        return t == UNINFERABLE_CALL || t == INFERABLE_CALL || t == COROUTINE_SWAP;
    }
    constexpr bool isPop(uint8_t t) noexcept {
        return t == COROUTINE_SWAP || t == FUNCTION_RETURN;
    }
    constexpr uint8_t rasAction(uint8_t t) noexcept {
        return static_cast<uint8_t>(((isPush(t) ? 1u : 0u) << 1) | (isPop(t) ? 1u : 0u));
    }
} // namespace RtlItype

namespace RtlTriggerAction {
    static constexpr uint8_t BREAKPOINT_EXP = 0;
    static constexpr uint8_t DEBUG_MODE     = 1;
    static constexpr uint8_t NONE           = 15;
    constexpr bool isExp(uint8_t a) noexcept { return a == BREAKPOINT_EXP; }

    constexpr bool isDmode(uint8_t a) noexcept { return (a & 0xFu) == DEBUG_MODE; }
    constexpr bool isNone(uint8_t a) noexcept { return (a & 0xFu) == NONE; }
} // namespace RtlTriggerAction

// VType bundle matching vector/Bundles.scala
struct RtlVType {
    bool illegal = false;
    bool vma = false;
    bool vta = false;
    uint8_t vsew = 0;  // 3b
    uint8_t vlmul = 0; // 3b

    bool operator==(const RtlVType&) const noexcept = default;
};

struct RtlFPUCtrl {
    uint8_t typeTagOut = 0; // 2b
    bool wflags = false;
    uint8_t typ = 0;        // 2b
    uint8_t fmt = 0;        // 2b
    uint8_t rm = 0;         // 3b
};

struct RtlVPUCtrl {
    bool vill = false;
    bool vma = false;
    bool vta = false;
    uint8_t vsew = 0;  // 3b
    uint8_t vlmul = 0; // 3b
    bool specVill = false;
    bool specVma = false;
    bool specVta = false;
    uint8_t specVsew = 0;  // 3b
    uint8_t specVlmul = 0; // 3b
    bool vm = false;
    uint8_t vstart = 0;
    uint8_t frm = 0;
    bool fpu_isFpToVecInst = false;
    bool fpu_isFP32Instr = false;
    bool fpu_isFP64Instr = false;
    bool fpu_isReduction = false;
    bool fpu_isFoldTo1_2 = false;
    bool fpu_isFoldTo1_4 = false;
    bool fpu_isFoldTo1_8 = false;
    uint8_t vxrm = 0;
    uint8_t vuopIdx = 0;
    bool lastUop = false;
    uint16_t vmask = 0;
    uint8_t vl = 0;
    uint8_t nf = 0;   // 3b
    uint8_t veew = 0; // 2b/3b
    bool isReverse = false;
    bool isExt = false;
    bool isNarrow = false;
    bool isDstMask = false;
    bool isOpMask = false;
    bool isMove = false;
    bool isDependOldVd = false;
    bool isWritePartVd = false;
    bool isVleff = false;

    [[nodiscard]] RtlVType vtype() const noexcept {
        return RtlVType{vill, vma, vta, vsew, vlmul};
    }
    [[nodiscard]] RtlVType specVType() const noexcept {
        return RtlVType{specVill, specVma, specVta, specVsew, specVlmul};
    }
};

struct RtlTracePipe {
    uint8_t itype = 0;      // 4b
    uint8_t iretire = 0;    // 6b
    bool ilastsize = false; // 1b (0: HalfWord/RVC, 1: Word/32b)
};

// Full RTL Redirect bundle matching xiangshan/Bundle.scala: Redirect
struct RtlRedirect {
    bool isRVC = false;
    RobPtr robIdx{};
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;     // 5b
    uint8_t level = 0;         // 0: flushAfter, 1: flush
    bool interrupt = false;
    bool isMisPred = false;
    bool taken = false;
    bool canTrain = false;
    uint8_t branchType = 0;    // 2b
    uint8_t rasAction = 0;     // 2b
    uint64_t pc = 0;           // 50b
    uint64_t target = 0;       // 51b (GuardedVAddrBits)
    uint64_t fullTarget = 0;   // 64b
    bool backendIAF = false;
    bool backendIPF = false;
    bool backendIGPF = false;
    bool satpFlush = false;
    FtqPtr stFtqIdx{};
    uint8_t stFtqOffset = 0;   // 5b
    bool stIsRVC = false;
    bool debugIsCtrl = false;
    bool debugIsMemVio = false;

    [[nodiscard]] constexpr bool flushItself() const noexcept {
        return (level & 1u) != 0;
    }

    [[nodiscard]] bool needFlush(const RobPtr& ptr) const noexcept {
        bool fi = flushItself() && (ptr == robIdx);
        return fi || RobPtr::isAfter(ptr, robIdx);
    }

    // Matches Redirect.getPcOffset() = (ftqOffset << 1) - Mux(isRVC, 0, 2) (signed!)
    [[nodiscard]] int64_t getPcOffset() const noexcept {
        int64_t base = static_cast<int64_t>(ftqOffset & 0x1Fu) << 1;
        return isRVC ? base : (base - 2);
    }

    // Matches Redirect.getNextPcOffset() = (ftqOffset << 1) + 2
    [[nodiscard]] uint64_t getNextPcOffset() const noexcept {
        return (static_cast<uint64_t>(ftqOffset & 0x1Fu) << 1) + 2ULL;
    }

    // Matches Redirect.getStPcOffset() = (stFtqOffset << 1) - Mux(stIsRVC, 0, 2)
    [[nodiscard]] int64_t getStPcOffset() const noexcept {
        int64_t base = static_cast<int64_t>(stFtqOffset & 0x1Fu) << 1;
        return stIsRVC ? base : (base - 2);
    }
};

struct SnapshotPort {
    bool snptEnq = false;
    bool snptDeq = false;
    bool useSnpt = false;
    uint8_t snptSelect = 0; // 2b
    std::array<bool, DefaultConfigParams::RenameSnapshotNum> flushVec{};
};

/**
 * 1:1 Chisel SnapshotGenerator<T> matching rtl/src/main/scala/xiangshan/backend/rename/Snapshot.scala
 * & synthesized rtl/build/rtl/SnapshotGenerator.sv.
 */
template <typename T>
class SnapshotGenerator {
public:
    static constexpr size_t Num = DefaultConfigParams::RenameSnapshotNum;

    Reg<std::array<T, Num>> snapshots_reg{};
    Reg<SnptPtr> snptEnqPtr_reg{SnptPtr(false, 0)};
    Reg<SnptPtr> snptDeqPtr_reg{SnptPtr(false, 0)};
    Reg<std::array<bool, Num>> snptValids_reg{};

    void reset() {
        snapshots_reg.reset();
        snptEnqPtr_reg.reset();
        snptDeqPtr_reg.reset();
        snptValids_reg.reset();
    }

    void evalComb(bool enq, const T& enqData, bool deq, bool redirect,
                  const std::array<bool, Num>& flushVec) {
        auto next_snaps = snapshots_reg.read();
        SnptPtr enqPtr = snptEnqPtr_reg.read();
        SnptPtr deqPtr = snptDeqPtr_reg.read();
        auto valids = snptValids_reg.read();

        SnptPtr next_enqPtr = enqPtr;
        SnptPtr next_deqPtr = deqPtr;
        auto next_valids = valids;

        bool do_enq = !redirect && !SnptPtr::isFull(enqPtr, deqPtr) && enq;
        if (do_enq) {
            next_snaps[enqPtr.value] = enqData;
            next_valids[enqPtr.value] = true;
            next_enqPtr = enqPtr + 1;
        }
        if (!redirect && deq) {
            next_valids[deqPtr.value] = false;
            next_deqPtr = deqPtr + 1;
        }
        bool any_flush_valid = false;
        for (size_t i = 0; i < Num; ++i) {
            if (flushVec[i]) {
                next_valids[i] = false;
            }
            if (flushVec[i] && valids[i]) {
                any_flush_valid = true;
            }
        }
        if (any_flush_valid) {
            std::array<SnptPtr, Num> cand{};
            for (size_t i = 0; i < Num; ++i) {
                cand[i] = deqPtr + static_cast<uint32_t>(i);
            }
            std::array<bool, Num> qual{};
            qual[0] = !valids[cand[0].value] || flushVec[cand[0].value];
            for (size_t i = 1; i < Num; ++i) {
                uint32_t idx = cand[i].value;
                qual[i] = valids[idx] && (!valids[idx] || flushVec[idx]);
            }
            next_enqPtr = cand[Num - 1];
            for (size_t i = 0; i < Num - 1; ++i) {
                if (qual[i]) {
                    next_enqPtr = cand[i];
                    break;
                }
            }
        }

        snapshots_reg.write(next_snaps);
        snptEnqPtr_reg.write(next_enqPtr);
        snptDeqPtr_reg.write(next_deqPtr);
        snptValids_reg.write(next_valids);
    }

    void posedge() {
        snapshots_reg.posedge();
        snptEnqPtr_reg.posedge();
        snptDeqPtr_reg.posedge();
        snptValids_reg.posedge();
    }

    [[nodiscard]] const std::array<T, Num>& snapshots() const noexcept { return snapshots_reg.read(); }
    [[nodiscard]] const SnptPtr& enqPtr() const noexcept { return snptEnqPtr_reg.read(); }
    [[nodiscard]] const SnptPtr& deqPtr() const noexcept { return snptDeqPtr_reg.read(); }
    [[nodiscard]] const std::array<bool, Num>& valids() const noexcept { return snptValids_reg.read(); }
};

// Multi-flag StoreQueue pointer conversion helpers (PhysicalSize=64, Multiple=2 => SqPtr<128>)
struct SqMultiBits {
    bool first_flag = false;
    uint8_t second_flag = 0;
    uint8_t value = 0;
};

inline SqMultiBits toSqMulti(const SqPtr& p) noexcept {
    return SqMultiBits{
        p.flag,
        static_cast<uint8_t>((p.value >> 6) & 1u),
        static_cast<uint8_t>(p.value & 0x3Fu)
    };
}

inline SqPtr fromSqMulti(bool first_flag, uint8_t second_flag, uint8_t val6) noexcept {
    return SqPtr(first_flag, ((static_cast<uint32_t>(second_flag & 1u) << 6) | (val6 & 0x3Fu)));
}

// Micro-op bundles flowing through Decode -> Rename -> Dispatch -> ROB/IQ/LSQ
struct DecodeInUop {
    uint32_t instr = 0;
    uint64_t pc = 0;
    uint16_t foldpc = 0; // MemPredPCWidth = 10b
    uint32_t exceptionVec = 0; // bitmask of ExceptionNO (0..23)
    bool satpFlushFirstFetchFault = false;
    bool isFetchMalAddr = false;
    uint8_t trigger = RtlTriggerAction::NONE; // 4b
    PreDecodeInfo pd{};
    bool isRVC = false;
    bool pred_taken = false;
    bool predTaken = false;
    bool fixedTaken = false;
    bool crossPageIPFFix = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0; // 5b
    bool isLastInFtqEntry = false;
    RtlVType vtype{true, false, false, 0, 0};
    RtlVType specvtype{true, false, false, 0, 0};
    uint64_t debug_seqNum = 0;
};

struct DecodeOutUop {
    uint32_t instr = 0;
    uint64_t pc = 0;
    uint16_t foldpc = 0;
    uint32_t exceptionVec = 0;
    bool satpFlushFirstFetchFault = false;
    bool isFetchMalAddr = false;
    uint8_t trigger = RtlTriggerAction::NONE;
    bool isRVC = false;
    bool fixedTaken = false;
    bool predTaken = false;
    bool crossPageIPFFix = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;
    bool isLastInFtqEntry = false;

    uint8_t commitType = RtlCommitType::NORMAL;
    std::array<uint8_t, 5> srcType{0, 0, 0, 0, 0};
    bool vlRen = false;
    std::array<uint8_t, 5> lsrc{0, 0, 0, 0, 0};
    uint8_t ldest = 0;
    uint64_t fuType = 0; // 36b OH
    uint16_t fuOpType = 0; // 9b
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    bool waitForward = false;
    bool blockBackward = false;
    bool flushPipe = false;
    bool canRobCompress = false;
    uint8_t selImm = 0; // 4b
    uint32_t imm = 0;   // 32b
    RtlFPUCtrl fpu{};
    RtlVPUCtrl vpu{};
    bool vlsInstr = false;
    bool wfflags = false;
    bool isMove = false;
    uint8_t uopIdx = 0;
    uint8_t uopSplitType = 0;
    bool isVset = false;
    bool firstUop = true;
    bool lastUop = true;
    uint8_t numUops = 1;
    uint8_t numWB = 1;
    bool scalaNeedFrm = false;
    bool vectorNeedFrm = false;
    bool snapshot = false;
};

struct LSIdxPair {
    LqPtr lqIdx{};
    SqPtr sqIdx{};
};
using LSIdx = LSIdxPair;

struct RenameOutUop {
    uint32_t instr = 0;
    uint64_t pc = 0;
    uint32_t exceptionVec = 0;
    bool satpFlushFirstFetchFault = false;
    bool isFetchMalAddr = false;
    uint8_t trigger = RtlTriggerAction::NONE;
    bool isRVC = false;
    bool fixedTaken = false;
    bool predTaken = false;
    bool crossPageIPFFix = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;
    uint8_t commitType = RtlCommitType::NORMAL;

    std::array<uint8_t, 5> srcType{0, 0, 0, 0, 0};
    std::array<uint8_t, 5> lsrc{0, 0, 0, 0, 0};
    uint8_t ldest = 0;
    uint64_t fuType = 0;
    uint16_t fuOpType = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    bool vlRen = false;
    bool waitForward = false;
    bool blockBackward = false;
    bool flushPipe = false;
    uint8_t selImm = 0;
    uint32_t imm = 0;
    RtlFPUCtrl fpu{};
    RtlVPUCtrl vpu{};
    bool vlsInstr = false;
    bool wfflags = false;
    bool isMove = false;
    uint8_t uopIdx = 0;
    bool isVset = false;
    bool firstUop = true;
    bool lastUop = true;
    uint8_t numUops = 1;
    uint8_t numWB = 1;

    std::array<uint8_t, 5> psrc{0, 0, 0, 0, 0};
    uint8_t psrcIntForMove = 0;
    uint8_t psrcVl = 0;
    uint8_t pdest = 0;
    uint8_t pdestVl = 0;
    RobPtr robIdx{};
    bool dirtyFs = false;
    bool dirtyVs = false;
    RtlTracePipe traceBlockInPipe{};
    bool snapshot = false;

    bool storeSetHit = false;
    bool loadWaitBit = false;
    bool loadWaitStrict = false;
    uint8_t ssid = 0; // 5b
    bool singleStep = false;
    uint8_t numLsElem = 1;
    LSIdxPair lsqIdxStart{};
    LSIdxPair lsqIdxEnd{};
    bool hasException = false;
    uint8_t ftqLastOffset = 0;
    bool lastIsRVC = false;
    uint8_t crossFtqCommit = 0; // 2b
    bool crossFtq = false;
    uint8_t fusionNum = 0;

    [[nodiscard]] bool isLUI() const noexcept {
        return (fuType == FuTypeOH::MASK_ALU) &&
               (selImm == RtlSelImm::IMM_U || selImm == RtlSelImm::IMM_LUI32);
    }
    [[nodiscard]] bool isAMOCAS() const noexcept {
        return FuTypeOH::isAMO(fuType) && ((fuOpType & 0x78u) == 0x58u);
    }
};

struct EnqRobUop : public RenameOutUop {
    bool stdwriteNeed = false;
    bool isXSTrap = false;
    bool replayInst = false;

    [[nodiscard]] bool isWFI() const noexcept {
        return (fuType == FuTypeOH::MASK_CSR) && (fuOpType == 0b100000u);
    }
    [[nodiscard]] bool needEnqRab() const noexcept {
        return rfWen || fpWen || vecWen || v0Wen;
    }
    [[nodiscard]] bool isHls() const noexcept {
        bool hlv = (fuType == FuTypeOH::MASK_LDU) && ((fuOpType & 0x10u) != 0) && ((fuOpType & 0x1A0u) == 0);
        bool hsv = (fuType == FuTypeOH::MASK_STU) && ((fuOpType & 0x10u) != 0) && ((fuOpType & 0x1A0u) == 0);
        return hlv || hsv;
    }

    static EnqRobUop fromRenameOut(const RenameOutUop& src) noexcept {
        EnqRobUop out{};
        static_cast<RenameOutUop&>(out) = src;
        out.hasException = src.hasException || src.singleStep;
        out.numWB = src.singleStep ? 0 : src.numWB;
        out.stdwriteNeed = FuTypeOH::isStore(src.fuType);
        out.isXSTrap = FuTypeOH::isAlu(src.fuType) && (src.fuOpType == 0b1111111u);
        out.replayInst = false;
        return out;
    }
};

struct DispatchOutUop {
    bool isRVC = false;
    bool fixedTaken = false;
    bool predTaken = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;

    std::array<uint8_t, 5> srcType{0, 0, 0, 0, 0};
    uint64_t fuType = 0;
    uint16_t fuOpType = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t selImm = 0;
    uint32_t imm = 0;
    RtlFPUCtrl fpu{};
    RtlVPUCtrl vpu{};
    bool wfflags = false;
    uint8_t uopIdx = 0;
    bool lastUop = true;

    std::array<uint8_t, 5> psrc{0, 0, 0, 0, 0};
    uint8_t psrcVl = 0;
    uint8_t pdest = 0;
    uint8_t pdestVl = 0;
    RobPtr robIdx{};
    uint8_t numLsElem = 1;
    uint8_t rasAction = 0;

    bool storeSetHit = false;
    RobPtr waitForRobIdx{};
    bool loadWaitBit = false;
    bool loadWaitStrict = false;
    uint8_t ssid = 0;

    std::array<bool, 5> srcState{false, false, false, false, false};
    bool srcStateVl = false;
    std::array<std::array<uint8_t, 3>, 5> srcLoadDependency{};
    std::array<bool, 2> useRegCache{false, false};
    std::array<uint8_t, 2> regCacheIdx{0, 0};
    LqPtr lqIdx{};
    SqPtr sqIdx{};
    bool singleStep = false;
    bool isDropAmocasSta = false;
    uint64_t debug_pc = 0;
    uint32_t debug_instr = 0;
};

// Writeback bundle into CtrlBlock / ROB matching WriteBackRobBundle (24 Exu ports)
struct WriteBackRobPort {
    bool valid = false;
    RobPtr robIdx{};
    uint64_t data = 0;
    uint64_t dataHi = 0;
    uint8_t pdest = 0;
    bool vecWen = false;
    bool v0Wen = false;
    uint8_t fflags = 0;
    bool wflags = false;
    bool vxsat = false;
    bool flushPipe = false;
    bool replay = false;
    bool satpFlush = false;
    uint8_t trigger = RtlTriggerAction::NONE;
    uint32_t exceptionVec = 0;
    Valid<RtlRedirect> redirect{};
    LqPtr lqIdx{};
    SqPtr sqIdx{};
    // VLS exception fields
    bool vls_vpu_vill = false;
    uint8_t vls_vpu_vsew = 0;
    uint8_t vls_vpu_veew = 0;
    uint8_t vls_vpu_vlmul = 0;
    uint8_t vls_vpu_nf = 0;
    uint8_t vls_vstart = 0;
    bool vls_vstartEn = false;
    bool vls_isVecLoad = false;
    bool vls_isVlm = false;
    bool vls_isStrided = false;
    bool vls_isIndexed = false;
    bool vls_isWhole = false;
    uint8_t vls_vdIdx = 0;
    uint8_t vls_vuopIdx = 0;
};

struct RabCommitInfo {
    uint8_t ldest = 0;
    uint8_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool isMove = false;
};

struct RabCommitIO {
    bool isCommit = false;
    bool isWalk = false;
    std::array<bool, DefaultConfigParams::RabCommitWidth> commitValid{};
    std::array<bool, DefaultConfigParams::RabCommitWidth> walkValid{};
    std::array<RabCommitInfo, DefaultConfigParams::RabCommitWidth> info{};
    std::array<RobPtr, DefaultConfigParams::RabCommitWidth> robIdx{};
};

struct VlCommitIO {
    bool isCommit = false;
    bool isWalk = false;
    std::array<bool, DefaultConfigParams::RabCommitWidth> commitValid{};
    std::array<bool, DefaultConfigParams::RabCommitWidth> walkValid{};
    std::array<uint8_t, DefaultConfigParams::RabCommitWidth> pdestVl{};
};

struct RobCommitEntryBundle {
    bool walk_v = false;
    bool commit_v = false;
    bool commit_w = false;
    uint8_t realDestSize = 0;
    bool interrupt_safe = false;
    bool wflags = false;
    uint8_t fflags = 0;
    bool vxsat = false;
    bool isRVC = false;
    bool needVTB = false;
    bool isHls = false;
    bool isVls = false;
    bool vls = false;
    bool mmio = false;
    uint8_t commitType = 0;
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    bool fpWen = false;
    bool rfWen = false;
    bool needFlush = false;
    RtlTracePipe traceBlockInPipe{};
    bool dirtyFs = false;
    bool dirtyVs = false;
    uint8_t debug_ldest = 0;
    uint8_t debug_pdest = 0;
    uint64_t debug_pc = 0;
    uint32_t debug_instr = 0;
    uint64_t debug_fuType = 0;
    uint8_t debug_fusionNum = 0;
};

struct RobCommitIO {
    bool isCommit = false;
    bool isWalk = false;
    std::array<bool, DefaultConfigParams::CommitWidth> commitValid{};
    std::array<bool, DefaultConfigParams::CommitWidth> walkValid{};
    std::array<RobCommitEntryBundle, DefaultConfigParams::CommitWidth> info{};
    std::array<RobPtr, DefaultConfigParams::CommitWidth> robIdx{};
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_CTRLBLOCK_TYPES_HH__
