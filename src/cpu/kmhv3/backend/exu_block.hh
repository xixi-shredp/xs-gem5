// 1:1 Cycle-Exact Chisel-to-C++ Functional Units & ExuBlocks
// Mirrors rtl/src/main/scala/xiangshan/backend/{exu/*,fu/*}
#ifndef __CPU_KMHV3_BACKEND_EXU_BLOCK_HH__
#define __CPU_KMHV3_BACKEND_EXU_BLOCK_HH__

#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/csr_module.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

// ============================================================================
// Helper Pipelined Stage Wrapper (HasPipelineReg in FuncUnit.scala)
// Models N internal pipeline stages with flush checking at every stage
// ============================================================================
template <size_t Latency>
class PipedStageBuffer {
    static_assert(Latency >= 1);
private:
    std::array<Reg<bool>, Latency> validRegs{};
    std::array<RegEnable<ExuOutputBundle>, Latency> dataRegs{};

public:
    PipedStageBuffer() { reset(); }

    void reset() {
        for (size_t i = 0; i < Latency; ++i) {
            validRegs[i].reset();
            dataRegs[i].reset();
        }
    }

    void evalComb(bool inValid, const ExuOutputBundle& inComputed,
                  const Valid<RedirectBundle>& flush,
                  bool outReady, bool& inReady,
                  bool& outValid, ExuOutputBundle& outBits) {
        std::array<bool, Latency> rdyVec{};
        rdyVec[Latency - 1] = outReady || !validRegs[Latency - 1].read();
        for (size_t i = Latency - 1; i > 0; --i) {
            rdyVec[i - 1] = rdyVec[i] || !validRegs[i - 1].read();
        }
        inReady = rdyVec[0];

        // Stage 0
        bool s0Flush = inValid && flush.valid && robNeedFlush(inComputed.uop.robIdx, flush.bits);
        if (rdyVec[0]) {
            bool en0 = inValid && !s0Flush;
            validRegs[0].write(en0);
            dataRegs[0].update(inComputed, en0);
        } else {
            bool curFlush = validRegs[0].read() && flush.valid &&
                            robNeedFlush(dataRegs[0].read().uop.robIdx, flush.bits);
            validRegs[0].write(validRegs[0].read() && !curFlush);
        }

        // Stages 1 .. Latency-1
        for (size_t i = 1; i < Latency; ++i) {
            bool prevV = validRegs[i - 1].read();
            const auto& prevD = dataRegs[i - 1].read();
            bool prevFlush = prevV && flush.valid && robNeedFlush(prevD.uop.robIdx, flush.bits);
            if (rdyVec[i]) {
                bool en = prevV && !prevFlush;
                validRegs[i].write(en);
                dataRegs[i].update(prevD, en);
            } else {
                bool curFlush = validRegs[i].read() && flush.valid &&
                                robNeedFlush(dataRegs[i].read().uop.robIdx, flush.bits);
                validRegs[i].write(validRegs[i].read() && !curFlush);
            }
        }

        bool tailV = validRegs[Latency - 1].read();
        const auto& tailD = dataRegs[Latency - 1].read();
        // ExeUnitImp*.sv: inPipe_2_1..inPipe_2_L flush at clock edges only; io_out_valid is inPipe_2_L directly
        outValid = tailV;
        outBits  = tailD;
    }

    [[nodiscard]] bool isActive() const noexcept {
        for (size_t i = 0; i < Latency; ++i) {
            if (validRegs[i].read()) return true;
        }
        return false;
    }

    void posedge(bool rst) {
        if (rst) {
            reset();
        } else {
            for (size_t i = 0; i < Latency; ++i) {
                validRegs[i].posedge();
                dataRegs[i].posedge();
            }
        }
    }
};

// ============================================================================
// 1. AluFu (Alu.scala - CertainLatency(0), full RV64I + Zba/Zbb/Zbs/Zicond)
// ============================================================================
class AluFu {
public:
    [[nodiscard]] static uint64_t compute(uint16_t func, uint64_t src1, uint64_t src2,
                                          uint64_t pc = 0, bool isRVC = false) noexcept {
        auto sext32 = [](uint64_t x) -> uint64_t {
            return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(x & 0xFFFFFFFFULL)));
        };
        uint8_t op = static_cast<uint8_t>(func & 0x7Fu);
        switch (op) {
        // Shift & Zbs
        case 0b0000000: return (src1 & 0xFFFFFFFFULL) << (src2 & 0x3Fu); // slli.uw
        case 0b0000001: return src1 << (src2 & 0x3Fu);                   // sll
        case 0b0000010: return src1 & ~(1ULL << (src2 & 0x3Fu));         // bclr
        case 0b0000011: return src1 | (1ULL << (src2 & 0x3Fu));          // bset
        case 0b0000100: return src1 ^ (1ULL << (src2 & 0x3Fu));          // binv
        case 0b0000101: return src1 >> (src2 & 0x3Fu);                   // srl
        case 0b0000110: return (src1 >> (src2 & 0x3Fu)) & 1ULL;          // bext
        case 0b0000111: return static_cast<uint64_t>(static_cast<int64_t>(src1) >> (src2 & 0x3Fu)); // sra
        case 0b0001000:
        case 0b0001001: return std::rotl(src1, static_cast<int>(src2 & 0x3Fu)); // rol
        case 0b0001010:
        case 0b0001011: return std::rotr(src1, static_cast<int>(src2 & 0x3Fu)); // ror

        // RV64 W-ops
        case 0b0010000: return sext32(src1 + src2);                      // addw
        case 0b0010001: return sext32((src1 & 1ULL) + src2);             // oddaddw
        case 0b0010010: return sext32(src1 - src2);                      // subw
        case 0b0010011: {                                                // lui32addw
            int32_t lo12 = static_cast<int32_t>(src2 << 20) >> 20;
            uint32_t hi20 = static_cast<uint32_t>(src2) & 0xFFFFF000u;
            return sext32(static_cast<uint32_t>(lo12) + hi20);
        }
        case 0b0010100: return (src1 + src2) & 1ULL;                     // addwbit
        case 0b0010101: return (src1 + src2) & 0xFFULL;                  // addwbyte
        case 0b0010110: return (src1 + src2) & 0xFFFFULL;                // addwzexth
        case 0b0010111: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>((src1 + src2) & 0xFFFFULL))); // addwsexth
        case 0b0011000: return sext32(static_cast<uint32_t>(src1) << (src2 & 0x1Fu)); // sllw
        case 0b0011001: return sext32(static_cast<uint32_t>(src1) >> (src2 & 0x1Fu)); // srlw
        case 0b0011010:
        case 0b0011011: return sext32(static_cast<uint32_t>(static_cast<int32_t>(src1) >> (src2 & 0x1Fu))); // sraw
        case 0b0011100:
        case 0b0011110: return sext32(std::rotl(static_cast<uint32_t>(src1), static_cast<int>(src2 & 0x1Fu))); // rolw
        case 0b0011101:
        case 0b0011111: return sext32(std::rotr(static_cast<uint32_t>(src1), static_cast<int>(src2 & 0x1Fu))); // rorw

        // ADD & Zba
        case 0b0100000: return (src1 & 0xFFFFFFFFULL) + src2;            // add.uw
        case 0b0100001: return (src1 & 1ULL) + src2;                     // oddadd
        case 0b0100010: return src1 + src2;                              // add
        case 0b0100011: {                                                // lui32add
            int64_t lo12 = (static_cast<int64_t>(src2) << 52) >> 52;
            return static_cast<uint64_t>(lo12) + (src2 & ~0xFFFULL);
        }
        case 0b0100100: return (src1 >> 29) + src2;                      // sr29add
        case 0b0100101: return (src1 >> 30) + src2;                      // sr30add
        case 0b0100110: return (src1 >> 31) + src2;                      // sr31add
        case 0b0100111: return (src1 >> 32) + src2;                      // sr32add
        case 0b0101000: return ((src1 & 0xFFFFFFFFULL) << 1) + src2;     // sh1add.uw
        case 0b0101001: return (src1 << 1) + src2;                       // sh1add
        case 0b0101010: return ((src1 & 0xFFFFFFFFULL) << 2) + src2;     // sh2add.uw
        case 0b0101011: return (src1 << 2) + src2;                       // sh2add
        case 0b0101100: return ((src1 & 0xFFFFFFFFULL) << 3) + src2;     // sh3add.uw
        case 0b0101101: return (src1 << 3) + src2;                       // sh3add
        case 0b0101110: return ((src1 & 0xFFFFFFFFULL) << 4) + src2;     // sh4add.uw
        case 0b0101111: return (src1 << 4) + src2;                       // sh4add

        // SUB, Compare, Min/Max
        case 0b0110000: return src1 - src2;                              // sub
        case 0b0110001: return (src1 < src2) ? 1ULL : 0ULL;              // sltu
        case 0b0110010: return (static_cast<int64_t>(src1) < static_cast<int64_t>(src2)) ? 1ULL : 0ULL; // slt
        case 0b0110100: return (src1 > src2) ? src1 : src2;              // maxu
        case 0b0110101: return (src1 < src2) ? src1 : src2;              // minu
        case 0b0110110: return (static_cast<int64_t>(src1) > static_cast<int64_t>(src2)) ? src1 : src2; // max
        case 0b0110111: return (static_cast<int64_t>(src1) < static_cast<int64_t>(src2)) ? src1 : src2; // min

        // Logic & Misc
        case 0b1000000: return src1 & src2;                              // and
        case 0b1000001: return src1 & ~src2;                             // andn
        case 0b1000010: return src1 | src2;                              // or
        case 0b1000011: return src1 | ~src2;                             // orn
        case 0b1000100: return src1 ^ src2;                              // xor
        case 0b1000101: return ~(src1 ^ src2);                           // xnor
        case 0b1000110: {                                                // orc.b
            uint64_t r = 0;
            for (int b = 0; b < 8; ++b) {
                if ((src1 >> (b * 8)) & 0xFFULL) r |= (0xFFULL << (b * 8));
            }
            return r;
        }
        case 0b1001000: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(src1 & 0xFFULL)));   // sext.b
        case 0b1001001: return ((src2 & 0xFFULL) << 8) | (src1 & 0xFFULL);                                          // packh
        case 0b1001010: return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(src1 & 0xFFFFULL))); // sext.h
        case 0b1001011: return sext32(((src2 & 0xFFFFULL) << 16) | (src1 & 0xFFFFULL));                             // packw
        case 0b1010000: {                                                // revb (brev8)
            uint64_t r = 0;
            for (int b = 0; b < 8; ++b) {
                uint8_t byte = static_cast<uint8_t>((src1 >> (b * 8)) & 0xFFULL);
                uint8_t rev  = 0;
                for (int k = 0; k < 8; ++k) {
                    if ((byte >> k) & 1u) rev |= static_cast<uint8_t>(1u << (7 - k));
                }
                r |= (static_cast<uint64_t>(rev) << (b * 8));
            }
            return r;
        }
        case 0b1010001: return __builtin_bswap64(src1);                  // rev8
        case 0b1010010: return (src2 << 32) | (src1 & 0xFFFFFFFFULL);    // pack
        case 0b1010011: return (src1 & ~0xFFULL) | src2;                 // orh48
        case 0b1011000: return (src1 & 0xFFFFFFFFULL) << 1;              // szewl1
        case 0b1011001: return (src1 & 0xFFFFFFFFULL) << 2;              // szewl2
        case 0b1011010: return (src1 & 0xFFFFFFFFULL) << 3;              // szewl3
        case 0b1011011: return (src1 >> 8) & 0xFFULL;                    // byte2
        case 0b1100000: return (src1 & src2) & 1ULL;                     // andlsb
        case 0b1100001: return (src1 & src2) & 0xFFFFULL;                // andzexth (zext.h)
        case 0b1100010: return (src1 | src2) & 1ULL;                     // orlsb
        case 0b1100011: return (src1 | src2) & 0xFFFFULL;                // orzexth
        case 0b1100100: return (src1 ^ src2) & 1ULL;                     // xorlsb
        case 0b1100101: return (src1 ^ src2) & 0xFFFFULL;                // xorzexth
        case 0b1100110: return ((src1 & 0xFFULL) ? 1ULL : 0ULL);         // orcblsb
        case 0b1100111: {                                                // orcbzexth
            uint64_t r = 0;
            if (src1 & 0x00FFULL) r |= 0x00FFULL;
            if (src1 & 0xFF00ULL) r |= 0xFF00ULL;
            return r;
        }

        // Zicond
        case 0b1110100: return (src2 == 0ULL) ? 0ULL : src1;             // czero.eqz
        case 0b1110110: return (src2 != 0ULL) ? 0ULL : src1;             // czero.nez

        // JAL / JALR / AUIPC link/address in ALU (Alu.scala:383 jmpRes = pc + src2)
        case 0b1111000: // jal
        case 0b1111001: // jalr
            return (src2 != 0ULL) ? (pc + src2) : (pc + (isRVC ? 2ULL : 4ULL));
        case 0b1111010: // auipc
            return pc + src2;

        default:
            return src1 + src2;
        }
    }
};

// ============================================================================
// 2. BjuFu (Branch.scala & Jump.scala - CertainLatency(0))
// ============================================================================
class BjuFu {
public:
    struct FullEvalResult {
        uint64_t linkData = 0;
        Valid<BackendRedirect> redirect{};
        BackendBJUResolve resolve{};
    };

    // 1:1 BranchUnit.scala + JumpUnit.scala E0 combinational evaluation
    static FullEvalResult evaluateE0(
        uint64_t fuType,
        uint16_t fuOpType,
        uint64_t src0,
        uint64_t src1,
        uint64_t imm64,
        uint64_t ftqStartPc50,
        uint64_t predTarget50,
        uint8_t nextPcOffset,
        bool fixedTaken,
        bool predTaken,
        bool isRVC,
        uint8_t rasAction,
        FtqPtr ftqIdx,
        uint8_t ftqOffset,
        RobPtr robIdx,
        bool sv39,
        bool sv48) noexcept
    {
        FullEvalResult res{};
        bool shouldSext = sv39 || sv48;
        uint64_t pcExt = shouldSext ? BackendImmExtractor::signExt50To64(ftqStartPc50 & ((1ULL << 50) - 1ULL))
                                    : (ftqStartPc50 & ((1ULL << 50) - 1ULL));
        int64_t thisPcOff = BackendImmExtractor::getPcOffset(ftqOffset, isRVC);
        uint64_t instrPc  = pcExt + static_cast<uint64_t>(thisPcOff);

        bool isJmp = (fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Jmp)) != 0;
        if (isJmp) {
            bool isJalr  = (fuOpType & 0x1u) != 0;
            bool isAuipc = (fuOpType & 0x2u) != 0;
            uint64_t snpc = pcExt + static_cast<uint64_t>(nextPcOffset);
            uint64_t target64 = isJalr ? ((src0 + imm64) & ~1ULL) : (pcExt + imm64);
            res.linkData = isAuipc ? target64 : snpc;

            if (!isAuipc) {
                uint64_t realTarget50 = target64 & ((1ULL << 50) - 1ULL);
                bool targetWrong  = (realTarget50 != (predTarget50 & ((1ULL << 50) - 1ULL)));
                bool needRedirect = !fixedTaken || targetWrong;
                bool needTrain    = !predTaken || targetWrong;

                bool bare = !sv39 && !sv48;
                bool iaf = bare && ((target64 >> 48) != 0ULL);
                bool ipf = (sv39 && ((static_cast<int64_t>(target64 << 25) >> 25) != static_cast<int64_t>(target64))) ||
                           (sv48 && ((static_cast<int64_t>(target64 << 16) >> 16) != static_cast<int64_t>(target64)));

                uint8_t brType = isJalr ? 3u : 2u; // 2=Direct(JAL), 3=Indirect(JALR)
                res.resolve.valid      = true;
                res.resolve.ftqIdx     = ftqIdx;
                res.resolve.ftqOffset  = ftqOffset;
                res.resolve.pc         = (pcExt >> 1) & ((1ULL << 49) - 1ULL);
                res.resolve.target     = (target64 >> 1) & ((1ULL << 49) - 1ULL);
                res.resolve.fullPc     = instrPc;
                res.resolve.fullTarget = target64;
                res.resolve.taken      = true;
                res.resolve.mispredict = needTrain;
                res.resolve.branchType = brType;
                res.resolve.rasAction  = rasAction & 0x3u;
                res.resolve.isRVC      = isRVC;

                if (needRedirect || iaf || ipf) {
                    res.redirect.valid = true;
                    auto& r = res.redirect.bits;
                    r.level      = RedirectLevel::FlushAfter;
                    r.robIdx     = robIdx;
                    r.ftqIdx     = ftqIdx;
                    r.ftqOffset  = ftqOffset;
                    // JumpUnit.scala:49-62: redirect := 0.U.asTypeOf(redirect); isRVC and canTrain remain 0.U
                    r.isRVC      = false;
                    r.pc         = ftqStartPc50 & ((1ULL << 50) - 1ULL);
                    r.target     = target64 & ((1ULL << 51) - 1ULL);
                    r.fullTarget = target64;
                    r.taken      = true;
                    r.isMisPred  = needRedirect;
                    r.canTrain   = false;
                    r.branchType = brType;
                    r.rasAction  = rasAction & 0x3u;
                    r.backendIAF = iaf;
                    r.backendIPF = ipf;
                    r.debugIsCtrl = true;
                }
            }
            return res;
        }

        // BranchUnit (BranchUnit.scala & package.scala:689-698 BRUOpType.getBranchType = func(3, 1))
        // 0b000 = beq/bne, 0b010 = blt/bge (signed), 0b100 = bltu/bgeu (unsigned)
        uint8_t brKind = static_cast<uint8_t>((fuOpType >> 1) & 0x7u);
        bool inv = (fuOpType & 0x1u) != 0;
        bool cmp = false;
        if (brKind == 0b000u) cmp = (src0 == src1);
        else if (brKind == 0b010u) cmp = (static_cast<int64_t>(src0) < static_cast<int64_t>(src1));
        else if (brKind == 0b100u) cmp = (src0 < src1);
        bool taken = inv ? !cmp : cmp;

        // Note: imm64 from BypassNetwork already has immSB + thisPcOffset!
        uint64_t target64 = taken ? (pcExt + imm64) : (pcExt + static_cast<uint64_t>(nextPcOffset));
        uint64_t realTarget50 = target64 & ((1ULL << 50) - 1ULL);
        bool dirWrong    = (taken != fixedTaken);
        bool targetWrong = fixedTaken && taken && (realTarget50 != (predTarget50 & ((1ULL << 50) - 1ULL)));
        bool isMisPred   = dirWrong || targetWrong;

        res.resolve.valid      = true;
        res.resolve.ftqIdx     = ftqIdx;
        res.resolve.ftqOffset  = ftqOffset;
        res.resolve.pc         = (pcExt >> 1) & ((1ULL << 49) - 1ULL);
        res.resolve.target     = (target64 >> 1) & ((1ULL << 49) - 1ULL);
        res.resolve.fullPc     = instrPc;
        res.resolve.fullTarget = target64;
        res.resolve.taken      = taken;
        res.resolve.mispredict = isMisPred;
        res.resolve.branchType = 1u; // Conditional
        res.resolve.rasAction  = 0u;
        res.resolve.isRVC      = isRVC;

        if (isMisPred) {
            res.redirect.valid = true;
            auto& r = res.redirect.bits;
            r.level      = RedirectLevel::FlushAfter;
            r.robIdx     = robIdx;
            r.ftqIdx     = ftqIdx;
            r.ftqOffset  = ftqOffset;
            // BranchUnit.scala:61-76: redirect.bits := 0.U.asTypeOf(...); isRVC and canTrain remain 0.U
            r.isRVC      = false;
            r.pc         = ftqStartPc50 & ((1ULL << 50) - 1ULL);
            r.target     = target64 & ((1ULL << 51) - 1ULL);
            r.fullTarget = target64;
            r.taken      = taken;
            r.isMisPred  = true;
            r.canTrain   = false;
            r.branchType = 1u;
            r.rasAction  = 0u;
            r.debugIsCtrl = true;
        }
        return res;
    }

    static ExuOutputBundle evaluate(const ExuInputBundle& in, uint64_t predTarget = 0) noexcept {
        ExuOutputBundle out{};
        out.uop = in.uop;
        uint64_t src1 = in.src[0];
        uint64_t src2 = in.src[1];
        uint16_t func = in.uop.fuOpType;
        uint64_t pc   = in.uop.pc;
        uint64_t snpc = pc + (in.uop.pd.isRVC ? 2ULL : 4ULL);

        bool isJump = ((func & 0x78u) == 0x78u) || (in.uop.pd.brType >= 2);
        bool taken = false;
        uint64_t realTarget = snpc;

        if (isJump) {
            bool isJalr = (func & 0x1u) != 0 || (in.uop.pd.brType == 3);
            bool isAuipc = (func & 0x2u) != 0;
            uint64_t rawTgt = isJalr
                ? (src1 + static_cast<uint64_t>(in.uop.imm))
                : (pc + static_cast<uint64_t>(in.uop.imm));
            if (isJalr) rawTgt &= ~1ULL;
            if (isAuipc) {
                out.data = rawTgt;
                return out;
            }
            taken = true;
            realTarget = rawTgt;
            out.data = snpc;
        } else {
            uint8_t brType = static_cast<uint8_t>((func >> 1) & 0x7u);
            bool inv = (func & 0x1u) != 0;
            bool baseCond = false;
            if (brType == 0b000) baseCond = (src1 == src2);
            else if (brType == 0b010) baseCond = (static_cast<int64_t>(src1) < static_cast<int64_t>(src2));
            else if (brType == 0b100) baseCond = (src1 < src2);
            taken = baseCond ^ inv;
            realTarget = taken ? (pc + static_cast<uint64_t>(in.uop.imm)) : snpc;
            out.data = 0ULL;
        }

        bool dirWrong = (taken != in.uop.pred_taken);
        bool tgtWrong = taken && in.uop.pred_taken && (predTarget != 0) && (realTarget != predTarget);
        bool isMisPred = dirWrong || tgtWrong;

        if (isMisPred) {
            out.redirect.valid = true;
            out.redirect.bits.robIdx = in.uop.robIdx;
            out.redirect.bits.ftqIdx = in.uop.ftqPtr;
            out.redirect.bits.ftqOffset = in.uop.ftqOffset;
            out.redirect.bits.level = RedirectLevel::FlushAfter;
            out.redirect.bits.cfiUpdate.pc = pc;
            out.redirect.bits.cfiUpdate.target = realTarget;
            out.redirect.bits.cfiUpdate.pd_valid = in.uop.pd.valid;
            out.redirect.bits.cfiUpdate.pd_isRVC = in.uop.pd.isRVC;
            out.redirect.bits.cfiUpdate.pd_brType = in.uop.pd.brType;
            out.redirect.bits.cfiUpdate.pd_isCall = in.uop.pd.isCall;
            out.redirect.bits.cfiUpdate.pd_isRet = in.uop.pd.isRet;
            out.redirect.bits.cfiUpdate.predTaken = in.uop.pred_taken;
            out.redirect.bits.cfiUpdate.taken = taken;
            out.redirect.bits.cfiUpdate.isMisPred = true;
        }
        return out;
    }
};

// ============================================================================
// 3. MulFu (Multiplier.scala / MulUnit.scala - CertainLatency(2))
// 2 internal pipeline register stages -> 3 cycles total from Exu input to WB
// ============================================================================
class MulFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<2> pipe{};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    MulFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] static uint64_t computeMul(uint16_t func, uint64_t src1, uint64_t src2) noexcept {
        bool isMulw7 = (func & 0xFu) == 0b1100u;
        uint64_t a = isMulw7 ? (src1 & 0x7FULL) : src1;
        uint64_t b = src2;
        bool isW = (func & 0x4u) != 0;
        uint8_t op = static_cast<uint8_t>(func & 0x3u); // 0=mul, 1=mulh, 2=mulhsu, 3=mulhu

        if (isW) {
            int64_t p = static_cast<int64_t>(static_cast<int32_t>(a)) *
                        static_cast<int64_t>(static_cast<int32_t>(b));
            return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(p)));
        }
        if (op == 0) {
            return a * b;
        } else if (op == 1) { // mulh (signed * signed)
            __int128 prod = static_cast<__int128>(static_cast<int64_t>(a)) *
                            static_cast<__int128>(static_cast<int64_t>(b));
            return static_cast<uint64_t>(static_cast<unsigned __int128>(prod) >> 64);
        } else if (op == 2) { // mulhsu (signed * unsigned)
            __int128 prod = static_cast<__int128>(static_cast<int64_t>(a)) *
                            static_cast<__int128>(static_cast<unsigned __int128>(b));
            return static_cast<uint64_t>(static_cast<unsigned __int128>(prod) >> 64);
        } else { // mulhu (unsigned * unsigned)
            unsigned __int128 prod = static_cast<unsigned __int128>(a) *
                                     static_cast<unsigned __int128>(b);
            return static_cast<uint64_t>(prod >> 64);
        }
    }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            computed.data = computeMul(io_in.bits.uop.fuOpType, io_in.bits.src[0], io_in.bits.src[1]);
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override {
        pipe.posedge(in_reset);
    }
};

// ============================================================================
// 4. BkuFu (Bku.scala - CertainLatency(2))
// ============================================================================
class BkuFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<2> pipe{};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    BkuFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] static uint64_t computeBku(uint16_t func, uint64_t src1, uint64_t src2) noexcept {
        uint8_t op = static_cast<uint8_t>(func & 0x3Fu);
        switch (op) {
        case 0b000000: { // clmul
            uint64_t res = 0;
            for (int i = 0; i < 64; ++i)
                if ((src2 >> i) & 1ULL) res ^= (src1 << i);
            return res;
        }
        case 0b000001: { // clmulh
            uint64_t res = 0;
            for (int i = 1; i < 64; ++i)
                if ((src2 >> i) & 1ULL) res ^= (src1 >> (64 - i));
            return res;
        }
        case 0b000010: { // clmulr
            uint64_t res = 0;
            for (int i = 0; i < 64; ++i)
                if ((src2 >> i) & 1ULL) res ^= (src1 >> (63 - i));
            return res;
        }
        case 0b000100: { // xpermn
            uint64_t res = 0;
            for (int i = 0; i < 16; ++i) {
                uint8_t idx = (src2 >> (i * 4)) & 0xFu;
                uint64_t nib = (src1 >> (idx * 4)) & 0xFULL;
                res |= (nib << (i * 4));
            }
            return res;
        }
        case 0b000101: { // xpermb
            uint64_t res = 0;
            for (int i = 0; i < 8; ++i) {
                uint8_t idx = (src2 >> (i * 8)) & 0xFFu;
                uint64_t byte = (idx < 8) ? ((src1 >> (idx * 8)) & 0xFFULL) : 0ULL;
                res |= (byte << (i * 8));
            }
            return res;
        }
        case 0b001000: return std::countl_zero(src1);                            // clz
        case 0b001001: return std::countl_zero(static_cast<uint32_t>(src1));     // clzw
        case 0b001010: return std::countr_zero(src1);                            // ctz
        case 0b001011: return std::countr_zero(static_cast<uint32_t>(src1));     // ctzw
        case 0b001100: return std::popcount(src1);                               // cpop
        case 0b001101: return std::popcount(static_cast<uint32_t>(src1));        // cpopw
        default:       return src1 ^ src2;
        }
    }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            computed.data = computeBku(io_in.bits.uop.fuOpType, io_in.bits.src[0], io_in.bits.src[1]);
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override {
        pipe.posedge(in_reset);
    }
};

// ============================================================================
// 5. SRT16DividerFu (SRT16Divider.scala & DivUnit.scala - Exact 7-state FSM!)
// ============================================================================
class SRT16DividerFu : public XSModule {
public:
    enum class State : uint8_t {
        Idle   = 0,
        Pre0   = 1,
        Pre1   = 2,
        Iter   = 3,
        Post0  = 4,
        Post1  = 5,
        Finish = 6
    };

private:
    bool in_reset = true;

    // Hardware FSM & Datapath Registers matching SRT16DividerDataModule.sv 1:1
    Reg<State> state_reg{State::Idle};
    RegEnable<DynInstUop> uop_reg{};
    RegEnable<bool> isW_reg{false};
    RegEnable<bool> isHi_reg{false};
    RegEnable<bool> sign_reg{false};
    RegEnable<bool> aSign_reg{false};
    RegEnable<bool> dSign_reg{false};
    RegEnable<uint64_t> aOrig_reg{0};
    RegEnable<uint64_t> aAbs_reg{0};
    RegEnable<uint64_t> dAbs_reg{0};

    RegEnable<uint64_t> aNorm_reg{0};
    RegEnable<uint64_t> dNorm_reg{0};
    RegEnable<uint8_t> aLZC_reg{0};
    RegEnable<uint8_t> dLZC_reg{0};
    RegEnable<bool> aTooSmall_reg{false};

    RegEnable<bool> special_reg{false};
    RegEnable<uint8_t> iterNum_reg{0};
    RegEnable<uint64_t> quotSpecial_reg{0};
    RegEnable<uint64_t> remSpecial_reg{0};

    // Radix-16 (4 bits/cycle) iterative division registers
    RegEnable<unsigned __int128> remIter_reg{};
    RegEnable<uint64_t> quotIter_reg{0};
    RegEnable<int> bitPos_reg{0};

    RegEnable<uint64_t> quotPost_reg{0};
    RegEnable<uint64_t> remPost_reg{0};
    RegEnable<uint64_t> qFinal_reg{0};
    RegEnable<uint64_t> rFinal_reg{0};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    bool io_outValidAhead3Cycle = false;
    bool io_outValidNext = false;

    SRT16DividerFu() { io_out.ready = true; reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            state_reg.reset();
            uop_reg.reset();
            isW_reg.reset();
            isHi_reg.reset();
            sign_reg.reset();
            aSign_reg.reset();
            dSign_reg.reset();
            aOrig_reg.reset();
            aAbs_reg.reset();
            dAbs_reg.reset();
            aNorm_reg.reset();
            dNorm_reg.reset();
            aLZC_reg.reset();
            dLZC_reg.reset();
            aTooSmall_reg.reset();
            special_reg.reset();
            iterNum_reg.reset();
            quotSpecial_reg.reset();
            remSpecial_reg.reset();
            remIter_reg.reset();
            quotIter_reg.reset();
            bitPos_reg.reset();
            quotPost_reg.reset();
            remPost_reg.reset();
            qFinal_reg.reset();
            rFinal_reg.reset();
        }
        evalComb();
    }

    void evalComb() override {
        State st = state_reg.read();
        io_in.ready = (!in_reset) && (st == State::Idle);

        bool kill_w = io_in.valid && io_flush.valid && robNeedFlush(io_in.bits.uop.robIdx, io_flush.bits);
        bool kill_r = (st != State::Idle) && io_flush.valid && robNeedFlush(uop_reg.read().robIdx, io_flush.bits);

        io_out.valid = (st == State::Finish) && !special_reg.read() && !kill_r;
        io_outValidNext = (st == State::Post1);
        io_outValidAhead3Cycle = false;

        ExuOutputBundle outB{};
        outB.uop = uop_reg.read();
        uint64_t rawRes = isHi_reg.read() ? rFinal_reg.read() : qFinal_reg.read();
        if (isW_reg.read()) {
            rawRes = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(rawRes & 0xFFFFFFFFULL)));
        }
        outB.data = rawRes;
        io_out.bits = outB;

        if (kill_r) {
            state_reg.write(State::Idle);
            return;
        }

        bool in_fire = io_in.valid && io_in.ready;
        State nextState = st;

        switch (st) {
        case State::Idle: {
            if (in_fire && !kill_w) {
                uint16_t func = io_in.bits.uop.fuOpType;
                bool isW  = (func & 0x4u) != 0;
                bool sign = (func & 0x2u) == 0;
                bool isHi = (func & 0x1u) != 0;

                auto cvtInput = [&](uint64_t x) -> uint64_t {
                    if (!isW) return x;
                    if (sign) return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(x & 0xFFFFFFFFULL)));
                    return x & 0xFFFFFFFFULL;
                };
                uint64_t a = cvtInput(io_in.bits.src[0]);
                uint64_t d = cvtInput(io_in.bits.src[1]);
                bool aS = sign && ((a >> 63) != 0);
                bool dS = sign && ((d >> 63) != 0);
                uint64_t aAbs = aS ? (0ULL - a) : a;
                uint64_t dAbs = dS ? (0ULL - d) : d;

                uop_reg.write(io_in.bits.uop);
                isW_reg.write(isW);
                isHi_reg.write(isHi);
                sign_reg.write(sign);
                aSign_reg.write(aS);
                dSign_reg.write(dS);
                aOrig_reg.write(a);
                aAbs_reg.write(aAbs);
                dAbs_reg.write(dAbs);
                nextState = State::Pre0;
            }
            break;
        }
        case State::Pre0: {
            uint64_t aAbs = aAbs_reg.read();
            uint64_t dAbs = dAbs_reg.read();
            uint8_t aLZC = static_cast<uint8_t>(std::countl_zero(aAbs)); // 0..64
            uint8_t dLZC = static_cast<uint8_t>(std::countl_zero(dAbs)); // 0..64
            uint8_t lzcDiff = static_cast<uint8_t>((dLZC & 0x3Fu) - (aLZC & 0x3Fu)) & 0x7Fu;
            bool tooSmall = ((aLZC >> 6) != 0) || ((lzcDiff >> 6) != 0);

            aNorm_reg.write(aAbs << (aLZC & 0x3Fu));
            dNorm_reg.write(dAbs << (dLZC & 0x3Fu));
            aLZC_reg.write(aLZC);
            dLZC_reg.write(dLZC);
            aTooSmall_reg.write(tooSmall);
            nextState = State::Pre1;
            break;
        }
        case State::Pre1: {
            uint8_t aLZC = aLZC_reg.read();
            uint8_t dLZC = dLZC_reg.read();
            bool dIsOne  = ((dLZC & 0x3Fu) == 63u) && (dNorm_reg.read() != 0ULL);
            bool dIsZero = (dNorm_reg.read() == 0ULL);
            bool tooSmall = aTooSmall_reg.read();
            bool special = dIsOne || dIsZero || tooSmall;

            uint8_t lzcRegDiff = static_cast<uint8_t>((dLZC & 0x3Fu) - (aLZC & 0x3Fu)) & 0x7Fu;
            uint8_t iterNum = static_cast<uint8_t>(((lzcRegDiff + 1u) >> 2) & 0xFu);

            uint64_t qSpec = 0ULL;
            uint64_t rSpec = 0ULL;
            if (dIsZero) {
                qSpec = ~0ULL;
                rSpec = aOrig_reg.read();
            } else if (tooSmall) {
                qSpec = 0ULL;
                rSpec = aOrig_reg.read();
            } else { // dIsOne (divisor is +1 or -1)
                qSpec = dSign_reg.read() ? (0ULL - aOrig_reg.read()) : aOrig_reg.read();
                rSpec = 0ULL;
            }

            special_reg.write(special);
            iterNum_reg.write(iterNum);
            quotSpecial_reg.write(qSpec);
            remSpecial_reg.write(rSpec);

            // Initialize radix-16 digit recurrence: align top radix-16 group
            int totalBits = static_cast<int>(lzcRegDiff); // 0..63 quotient bit index
            int topAligned = static_cast<int>(iterNum) * 4;
            remIter_reg.write(static_cast<unsigned __int128>(aAbs_reg.read()));
            quotIter_reg.write(0ULL);
            bitPos_reg.write(topAligned);
            (void)totalBits;

            io_outValidAhead3Cycle = special;
            nextState = special ? State::Post1 : State::Iter;
            break;
        }
        case State::Iter: {
            // Perform 1 genuine radix-16 step (4 quotient bits: bitPos+3 down to bitPos)
            unsigned __int128 rem = remIter_reg.read();
            uint64_t quot = quotIter_reg.read();
            unsigned __int128 div = static_cast<unsigned __int128>(dAbs_reg.read());
            int basePos = bitPos_reg.read();

            for (int sub = 3; sub >= 0; --sub) {
                int pos = basePos + sub;
                if (pos >= 0 && pos < 64) {
                    unsigned __int128 shiftedDiv = div << pos;
                    if (rem >= shiftedDiv) {
                        rem -= shiftedDiv;
                        quot |= (1ULL << pos);
                    }
                }
            }
            remIter_reg.write(rem);
            quotIter_reg.write(quot);
            bitPos_reg.write(basePos - 4);

            uint8_t curIter = iterNum_reg.read();
            bool finalIter = (curIter == 0u);
            iterNum_reg.write(static_cast<uint8_t>((curIter - 1u) & 0xFu));

            io_outValidAhead3Cycle = finalIter;
            nextState = finalIter ? State::Post0 : State::Iter;
            break;
        }
        case State::Post0: {
            uint64_t qMag = quotIter_reg.read();
            uint64_t rMag = static_cast<uint64_t>(remIter_reg.read());
            bool qNeg = aSign_reg.read() ^ dSign_reg.read();
            bool rNeg = aSign_reg.read();
            quotPost_reg.write(qNeg ? (0ULL - qMag) : qMag);
            remPost_reg.write(rNeg ? (0ULL - rMag) : rMag);
            nextState = State::Post1;
            break;
        }
        case State::Post1: {
            if (special_reg.read()) {
                qFinal_reg.write(quotSpecial_reg.read());
                rFinal_reg.write(remSpecial_reg.read());
            } else {
                qFinal_reg.write(quotPost_reg.read());
                rFinal_reg.write(remPost_reg.read());
            }
            nextState = State::Finish;
            break;
        }
        case State::Finish: {
            if (special_reg.read()) {
                // Matches SRT16Divider.scala:93,99: special delays out_valid by 1 cycle in s_finish
                special_reg.write(false);
                nextState = State::Finish;
            } else if (io_out.ready) {
                nextState = State::Idle;
            }
            break;
        }
        }
        state_reg.write(nextState);
    }

    void posedge() override {
        if (in_reset) {
            reset(true);
            return;
        }
        state_reg.posedge();
        uop_reg.posedge();
        isW_reg.posedge();
        isHi_reg.posedge();
        sign_reg.posedge();
        aSign_reg.posedge();
        dSign_reg.posedge();
        aOrig_reg.posedge();
        aAbs_reg.posedge();
        dAbs_reg.posedge();
        aNorm_reg.posedge();
        dNorm_reg.posedge();
        aLZC_reg.posedge();
        dLZC_reg.posedge();
        aTooSmall_reg.posedge();
        special_reg.posedge();
        iterNum_reg.posedge();
        quotSpecial_reg.posedge();
        remSpecial_reg.posedge();
        remIter_reg.posedge();
        quotIter_reg.posedge();
        bitPos_reg.posedge();
        quotPost_reg.posedge();
        remPost_reg.posedge();
        qFinal_reg.posedge();
        rFinal_reg.posedge();
    }

    [[nodiscard]] State getState() const noexcept { return state_reg.read(); }
};

// ============================================================================
// 6. FenceFu (Fence.scala - Exact 6-state FSM)
// ============================================================================
class FenceFu : public XSModule {
public:
    enum class State : uint8_t { Idle = 0, Wait = 1, Tlb = 2, ICache = 3, Fence = 4, NoFence = 5 };

private:
    bool in_reset = true;
    Reg<State> state_reg{State::Idle};
    RegEnable<DynInstUop> uop_reg{};
    RegEnable<uint64_t> addr_reg{0};
    RegEnable<uint64_t> asid_reg{0};

public:
    bool io_sbIsEmpty = true;
    bool io_flushSb = false;
    bool io_fencei = false;
    SfenceBundle io_sfence{};
    BackendSfenceBundle io_backendSfence{};

    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    FenceFu() { io_out.ready = true; reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            state_reg.reset();
            uop_reg.reset();
            addr_reg.reset();
            asid_reg.reset();
        }
        evalComb();
    }

    void evalComb() override {
        State st = state_reg.read();
        io_in.ready = (!in_reset) && (st == State::Idle);
        io_flushSb  = (st == State::Wait);
        io_fencei   = (st == State::ICache);

        uint16_t func = uop_reg.read().fuOpType & 0x1Fu;
        io_sfence = SfenceBundle{};
        io_backendSfence = BackendSfenceBundle{};
        if (st == State::Tlb && (func == 0b10001u || func == 0b10011u || func == 0b10100u)) {
            bool rs1Zero = (uop_reg.read().imm & 0x1Fu) == 0;
            bool rs2Zero = ((uop_reg.read().imm >> 5) & 0x1Fu) == 0;
            io_sfence.valid = true;
            io_sfence.rs1 = rs1Zero;
            io_sfence.rs2 = rs2Zero;
            io_sfence.addr = addr_reg.read();
            io_sfence.asid = static_cast<uint16_t>(asid_reg.read() & 0xFFFFu);
            io_sfence.flushPipe = uop_reg.read().flushPipe;

            io_backendSfence.valid = true;
            io_backendSfence.rs1   = rs1Zero;
            io_backendSfence.rs2   = rs2Zero;
            io_backendSfence.addr  = addr_reg.read() & ((1ULL << 50) - 1ULL);
            io_backendSfence.id    = static_cast<uint16_t>(asid_reg.read() & 0xFFFFu);
            io_backendSfence.hv    = (func == 0b10011u);
            io_backendSfence.hg    = (func == 0b10100u);
        }

        io_out.valid = (st != State::Idle) && (st != State::Wait);
        io_out.bits = ExuOutputBundle{};
        if (io_out.valid) {
            io_out.bits.uop = uop_reg.read();
            if (uop_reg.read().flushPipe) {
                io_out.bits.redirect.valid = true;
                io_out.bits.redirect.bits.robIdx = uop_reg.read().robIdx;
                io_out.bits.redirect.bits.ftqIdx = uop_reg.read().ftqPtr;
                io_out.bits.redirect.bits.ftqOffset = uop_reg.read().ftqOffset;
                io_out.bits.redirect.bits.level = RedirectLevel::FlushAfter;
                io_out.bits.redirect.bits.isFlushPipe = true;
                io_out.bits.redirect.bits.cfiUpdate.pc = uop_reg.read().pc;
                io_out.bits.redirect.bits.cfiUpdate.target =
                    uop_reg.read().pc + (uop_reg.read().pd.isRVC ? 2ULL : 4ULL);
            }
        }

        State nxt = st;
        if (st == State::Idle && io_in.fire()) {
            uop_reg.write(io_in.bits.uop);
            addr_reg.write(io_in.bits.src[0]);
            asid_reg.write(io_in.bits.src[1]);
            nxt = State::Wait;
        } else if (st == State::Wait && io_sbIsEmpty) {
            if (func == 0b10010u) nxt = State::ICache;
            else if (func == 0b10001u || func == 0b10011u || func == 0b10100u) nxt = State::Tlb;
            else if (func == 0b10000u) nxt = State::Fence;
            else nxt = State::NoFence;
        } else if (st != State::Idle && st != State::Wait) {
            nxt = State::Idle;
        }
        state_reg.write(nxt);
    }

    void posedge() override {
        if (in_reset) {
            reset(true);
            return;
        }
        state_reg.posedge();
        uop_reg.posedge();
        addr_reg.posedge();
        asid_reg.posedge();
    }
};

// ============================================================================
// 7. Floating-Point & Int<->FP Functional Units (1:1 with ctrlblock/decode.cc)
//    VSew (fpu_fmt): 1 = FP16 (H), 2 = FP32 (S), 3 = FP64 (D), 0 = legacy fallback
// ============================================================================
struct FpuHelpers {
    static constexpr uint64_t boxF16(uint16_t bits) noexcept {
        return 0xFFFFFFFFFFFF0000ULL | static_cast<uint64_t>(bits);
    }
    static constexpr uint64_t boxF32(uint32_t bits) noexcept {
        return 0xFFFFFFFF00000000ULL | static_cast<uint64_t>(bits);
    }
    static uint32_t unboxRawF32(uint64_t v) noexcept {
        return ((v >> 32) == 0xFFFFFFFFULL) ? static_cast<uint32_t>(v) : 0x7FC00000u;
    }
    static uint16_t unboxRawF16(uint64_t v) noexcept {
        return ((v >> 16) == 0xFFFFFFFFFFFFULL) ? static_cast<uint16_t>(v) : 0x7E00u;
    }
    static float unboxF32(uint64_t v) noexcept {
        uint32_t raw = unboxRawF32(v);
        float f = 0.0f;
        std::memcpy(&f, &raw, sizeof(float));
        return f;
    }
    static uint64_t packF32(float f) noexcept {
        uint32_t raw = 0;
        std::memcpy(&raw, &f, sizeof(uint32_t));
        if ((raw & 0x7F800000u) == 0x7F800000u && (raw & 0x007FFFFFu) != 0u) {
            raw = 0x7FC00000u; // RISC-V canonical 32-bit quiet NaN
        }
        return boxF32(raw);
    }
    static double unboxF64(uint64_t v) noexcept {
        double d = 0.0;
        std::memcpy(&d, &v, sizeof(double));
        return d;
    }
    static uint64_t packF64(double d) noexcept {
        uint64_t raw = 0;
        std::memcpy(&raw, &d, sizeof(uint64_t));
        if ((raw & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL &&
            (raw & 0x000FFFFFFFFFFFFFULL) != 0ULL) {
            raw = 0x7FF8000000000000ULL; // RISC-V canonical 64-bit quiet NaN
        }
        return raw;
    }

    // IEEE-754 / RISC-V rounding for float -> integer conversions
    // rm: 0=RNE, 1=RTZ, 2=RDN, 3=RUP, 4=RMM
    static double roundByRm(double x, uint8_t rm) noexcept {
        switch (rm & 0x7u) {
        case 1:  return std::trunc(x);
        case 2:  return std::floor(x);
        case 3:  return std::ceil(x);
        case 4:  return (x >= 0.0) ? std::floor(x + 0.5) : std::ceil(x - 0.5);
        default: { // 0: RNE (round ties to even)
            double fl = std::floor(x);
            double diff = x - fl;
            if (diff < 0.5) return fl;
            if (diff > 0.5) return fl + 1.0;
            // Exact half-way: pick even integer
            double half = fl * 0.5;
            return (std::floor(half) == half) ? fl : (fl + 1.0);
        }
        }
    }

    static uint64_t cvtFpToInt(double val, bool dstIs64, bool isSigned, uint8_t effRm, uint8_t& fflags) noexcept {
        fflags = 0;
        if (std::isnan(val)) {
            fflags |= 0x10u; // NV
            if (dstIs64) return isSigned ? 0x7FFFFFFFFFFFFFFFULL : 0xFFFFFFFFFFFFFFFFULL;
            return isSigned ? 0x000000007FFFFFFFULL : 0xFFFFFFFFFFFFFFFFULL; // sext32(UINT32_MAX) == -1
        }
        double r = roundByRm(val, effRm);
        bool inexact = std::isfinite(val) && (r != val);

        if (dstIs64) {
            if (isSigned) {
                // INT64 range: [-2^63, 2^63 - 1]
                constexpr double kMinI64 = -9223372036854775808.0; // -2^63 (exact)
                constexpr double kLimI64 =  9223372036854775808.0; // +2^63 (first out-of-range)
                if (r >= kLimI64 || val == INFINITY) {
                    fflags |= 0x10u;
                    return 0x7FFFFFFFFFFFFFFFULL;
                }
                if (r < kMinI64 || val == -INFINITY) {
                    fflags |= 0x10u;
                    return 0x8000000000000000ULL;
                }
                if (inexact) fflags |= 0x01u; // NX
                return static_cast<uint64_t>(static_cast<int64_t>(r));
            } else {
                constexpr double kLimU64 = 18446744073709551616.0; // +2^64
                if (val == INFINITY || r >= kLimU64) {
                    fflags |= 0x10u;
                    return 0xFFFFFFFFFFFFFFFFULL;
                }
                if (val == -INFINITY || r < 0.0) {
                    fflags |= 0x10u;
                    return 0ULL;
                }
                if (inexact) fflags |= 0x01u;
                return static_cast<uint64_t>(r);
            }
        } else {
            if (isSigned) {
                if (val == INFINITY || r > 2147483647.0) {
                    fflags |= 0x10u;
                    return 0x000000007FFFFFFFULL;
                }
                if (val == -INFINITY || r < -2147483648.0) {
                    fflags |= 0x10u;
                    return 0xFFFFFFFF80000000ULL;
                }
                if (inexact) fflags |= 0x01u;
                int32_t i32 = static_cast<int32_t>(r);
                return static_cast<uint64_t>(static_cast<int64_t>(i32));
            } else {
                if (val == INFINITY || r > 4294967295.0) {
                    fflags |= 0x10u;
                    return 0xFFFFFFFFFFFFFFFFULL; // sext32(0xFFFFFFFFu)
                }
                if (val == -INFINITY || r < 0.0) {
                    fflags |= 0x10u;
                    return 0ULL;
                }
                if (inexact) fflags |= 0x01u;
                uint32_t u32 = static_cast<uint32_t>(r);
                return static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(u32)));
            }
        }
    }

    static uint64_t fminF32(uint64_t rawA, uint64_t rawB, uint8_t& fflags) noexcept {
        uint32_t a = unboxRawF32(rawA), b = unboxRawF32(rawB);
        bool aNaN = ((a & 0x7F800000u) == 0x7F800000u) && ((a & 0x007FFFFFu) != 0u);
        bool bNaN = ((b & 0x7F800000u) == 0x7F800000u) && ((b & 0x007FFFFFu) != 0u);
        bool aSNaN = aNaN && ((a & 0x00400000u) == 0u);
        bool bSNaN = bNaN && ((b & 0x00400000u) == 0u);
        if (aSNaN || bSNaN) fflags |= 0x10u;
        if (aNaN && bNaN) return boxF32(0x7FC00000u);
        if (aNaN) return boxF32(b);
        if (bNaN) return boxF32(a);
        if ((a & 0x7FFFFFFFu) == 0u && (b & 0x7FFFFFFFu) == 0u) {
            return boxF32((a | b)); // -0.0 < +0.0 -> sign bit 1 wins for min
        }
        float fa = unboxF32(rawA), fb = unboxF32(rawB);
        return boxF32((fa < fb) ? a : b);
    }

    static uint64_t fmaxF32(uint64_t rawA, uint64_t rawB, uint8_t& fflags) noexcept {
        uint32_t a = unboxRawF32(rawA), b = unboxRawF32(rawB);
        bool aNaN = ((a & 0x7F800000u) == 0x7F800000u) && ((a & 0x007FFFFFu) != 0u);
        bool bNaN = ((b & 0x7F800000u) == 0x7F800000u) && ((b & 0x007FFFFFu) != 0u);
        bool aSNaN = aNaN && ((a & 0x00400000u) == 0u);
        bool bSNaN = bNaN && ((b & 0x00400000u) == 0u);
        if (aSNaN || bSNaN) fflags |= 0x10u;
        if (aNaN && bNaN) return boxF32(0x7FC00000u);
        if (aNaN) return boxF32(b);
        if (bNaN) return boxF32(a);
        if ((a & 0x7FFFFFFFu) == 0u && (b & 0x7FFFFFFFu) == 0u) {
            return boxF32((a & b)); // +0.0 > -0.0 -> sign bit 0 wins for max
        }
        float fa = unboxF32(rawA), fb = unboxF32(rawB);
        return boxF32((fa > fb) ? a : b);
    }

    static uint64_t fminF64(uint64_t a, uint64_t b, uint8_t& fflags) noexcept {
        bool aNaN = ((a & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((a & 0x000FFFFFFFFFFFFFULL) != 0ULL);
        bool bNaN = ((b & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((b & 0x000FFFFFFFFFFFFFULL) != 0ULL);
        bool aSNaN = aNaN && ((a & 0x0008000000000000ULL) == 0ULL);
        bool bSNaN = bNaN && ((b & 0x0008000000000000ULL) == 0ULL);
        if (aSNaN || bSNaN) fflags |= 0x10u;
        if (aNaN && bNaN) return 0x7FF8000000000000ULL;
        if (aNaN) return b;
        if (bNaN) return a;
        if ((a & 0x7FFFFFFFFFFFFFFFULL) == 0ULL && (b & 0x7FFFFFFFFFFFFFFFULL) == 0ULL) {
            return (a | b);
        }
        double da = unboxF64(a), db = unboxF64(b);
        return (da < db) ? a : b;
    }

    static uint64_t fmaxF64(uint64_t a, uint64_t b, uint8_t& fflags) noexcept {
        bool aNaN = ((a & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((a & 0x000FFFFFFFFFFFFFULL) != 0ULL);
        bool bNaN = ((b & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL) && ((b & 0x000FFFFFFFFFFFFFULL) != 0ULL);
        bool aSNaN = aNaN && ((a & 0x0008000000000000ULL) == 0ULL);
        bool bSNaN = bNaN && ((b & 0x0008000000000000ULL) == 0ULL);
        if (aSNaN || bSNaN) fflags |= 0x10u;
        if (aNaN && bNaN) return 0x7FF8000000000000ULL;
        if (aNaN) return b;
        if (bNaN) return a;
        if ((a & 0x7FFFFFFFFFFFFFFFULL) == 0ULL && (b & 0x7FFFFFFFFFFFFFFFULL) == 0ULL) {
            return (a & b);
        }
        double da = unboxF64(a), db = unboxF64(b);
        return (da > db) ? a : b;
    }

    // Evaluates FCMP (FEQ=0, FLT=1, FLE=2) and FCLASS (0b1000 = 8)
    static uint64_t evalFcmpOrFclass(uint16_t fuOpType, uint8_t fmt, uint64_t s0, uint64_t s1, uint8_t& fflags) noexcept {
        fflags = 0;
        bool isF32 = (fmt == 2u) || (fmt == 0u && ((fuOpType & 0x80u) != 0));
        bool isF16 = (fmt == 1u);
        uint8_t op4 = static_cast<uint8_t>(fuOpType & 0xFu);

        if (op4 == 0b1000u) { // FCLASS.{S,D,H}
            if (isF16) {
                uint16_t b = unboxRawF16(s0);
                bool neg = (b >> 15) != 0;
                uint16_t exp = (b >> 10) & 0x1Fu;
                uint16_t man = b & 0x3FFu;
                if (exp == 0x1Fu) {
                    if (man == 0u) return neg ? (1ULL << 0) : (1ULL << 7);
                    return ((man & 0x200u) == 0u) ? (1ULL << 8) : (1ULL << 9);
                }
                if (exp == 0u) {
                    if (man == 0u) return neg ? (1ULL << 3) : (1ULL << 4);
                    return neg ? (1ULL << 2) : (1ULL << 5);
                }
                return neg ? (1ULL << 1) : (1ULL << 6);
            } else if (isF32) {
                uint32_t b = unboxRawF32(s0);
                bool neg = (b >> 31) != 0;
                uint32_t exp = (b >> 23) & 0xFFu;
                uint32_t man = b & 0x7FFFFFu;
                if (exp == 0xFFu) {
                    if (man == 0u) return neg ? (1ULL << 0) : (1ULL << 7);
                    return ((man & 0x400000u) == 0u) ? (1ULL << 8) : (1ULL << 9);
                }
                if (exp == 0u) {
                    if (man == 0u) return neg ? (1ULL << 3) : (1ULL << 4);
                    return neg ? (1ULL << 2) : (1ULL << 5);
                }
                return neg ? (1ULL << 1) : (1ULL << 6);
            } else {
                bool neg = (s0 >> 63) != 0;
                uint64_t exp = (s0 >> 52) & 0x7FFULL;
                uint64_t man = s0 & 0xFFFFFFFFFFFFFULL;
                if (exp == 0x7FFULL) {
                    if (man == 0ULL) return neg ? (1ULL << 0) : (1ULL << 7);
                    return ((man & 0x8000000000000ULL) == 0ULL) ? (1ULL << 8) : (1ULL << 9);
                }
                if (exp == 0ULL) {
                    if (man == 0ULL) return neg ? (1ULL << 3) : (1ULL << 4);
                    return neg ? (1ULL << 2) : (1ULL << 5);
                }
                return neg ? (1ULL << 1) : (1ULL << 6);
            }
        }

        // FEQ (0), FLT (1), FLE (2)
        if (isF32) {
            uint32_t ra = unboxRawF32(s0), rb = unboxRawF32(s1);
            float a = unboxF32(s0), b = unboxF32(s1);
            bool aNaN = std::isnan(a), bNaN = std::isnan(b);
            if (aNaN || bNaN) {
                bool aSNaN = aNaN && ((ra & 0x00400000u) == 0u);
                bool bSNaN = bNaN && ((rb & 0x00400000u) == 0u);
                if (op4 != 0u || aSNaN || bSNaN) fflags |= 0x10u;
                return 0ULL;
            }
            bool res = (op4 == 0u) ? (a == b) : (op4 == 1u) ? (a < b) : (a <= b);
            return res ? 1ULL : 0ULL;
        } else {
            double a = unboxF64(s0), b = unboxF64(s1);
            bool aNaN = std::isnan(a), bNaN = std::isnan(b);
            if (aNaN || bNaN) {
                bool aSNaN = aNaN && ((s0 & 0x0008000000000000ULL) == 0ULL);
                bool bSNaN = bNaN && ((s1 & 0x0008000000000000ULL) == 0ULL);
                if (op4 != 0u || aSNaN || bSNaN) fflags |= 0x10u;
                return 0ULL;
            }
            bool res = (op4 == 0u) ? (a == b) : (op4 == 1u) ? (a < b) : (a <= b);
            return res ? 1ULL : 0ULL;
        }
    }
};

class I2fFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<3> pipe{}; // I2F.sv: CertainLatency(2, extraValue = 1) = 3 cycles

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback
    uint8_t io_fpuRm = 0;
    uint8_t io_csrFrm = 0;
    bool io_fpuWflags = false;

    I2fFu() { io_out.ready = true; reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint16_t op = io_in.bits.uop.fuOpType;
            uint64_t s0 = io_in.bits.src[0];

            if ((op & 0x100u) != 0) {
                // RTL FMV.{D,W,H}.X (decode.cc:316-318: fuOpType = 0b101000000)
                if (io_fpuFmt == 2u) {
                    computed.data = FpuHelpers::boxF32(static_cast<uint32_t>(s0));
                } else if (io_fpuFmt == 1u) {
                    computed.data = FpuHelpers::boxF16(static_cast<uint16_t>(s0));
                } else {
                    computed.data = s0;
                }
            } else if ((op & 0x1C0u) == 0x040u && io_fpuFmt != 0u) {
                // RTL FCVT.{S,D}.{W,WU,L,LU} (decode.cc:308-315)
                bool isSigned = (op & 0x1u) != 0;
                uint8_t szCtl = static_cast<uint8_t>((op >> 3) & 0x3u); // 00=same, 01=widen(32->64), 10=narrow(64->32)
                bool srcIs64  = (szCtl == 0b10u) || (szCtl == 0b00u && io_fpuFmt == 3u);
                bool dstIsF64 = (szCtl == 0b01u) || (szCtl == 0b00u && io_fpuFmt == 3u);

                if (dstIsF64) {
                    double dv = 0.0;
                    if (srcIs64) {
                        dv = isSigned ? static_cast<double>(static_cast<int64_t>(s0))
                                      : static_cast<double>(s0);
                    } else {
                        dv = isSigned ? static_cast<double>(static_cast<int32_t>(s0))
                                      : static_cast<double>(static_cast<uint32_t>(s0));
                    }
                    computed.data = FpuHelpers::packF64(dv);
                } else {
                    float fv = 0.0f;
                    if (srcIs64) {
                        fv = isSigned ? static_cast<float>(static_cast<int64_t>(s0))
                                      : static_cast<float>(s0);
                    } else {
                        fv = isSigned ? static_cast<float>(static_cast<int32_t>(s0))
                                      : static_cast<float>(static_cast<uint32_t>(s0));
                    }
                    computed.data = FpuHelpers::packF32(fv);
                }
            } else {
                // Legacy standalone fallback
                bool isDouble = (op & 0x8u) != 0;
                bool isMv     = (op & 0x10u) != 0;
                bool isSigned = (op & 0x1u) == 0;
                bool is64Int  = (op & 0x2u) != 0;
                if (isMv) {
                    computed.data = isDouble ? s0 : FpuHelpers::boxF32(static_cast<uint32_t>(s0));
                } else if (isDouble) {
                    double dv = is64Int
                        ? (isSigned ? static_cast<double>(static_cast<int64_t>(s0)) : static_cast<double>(s0))
                        : (isSigned ? static_cast<double>(static_cast<int32_t>(s0)) : static_cast<double>(static_cast<uint32_t>(s0)));
                    computed.data = FpuHelpers::packF64(dv);
                } else {
                    float fv = is64Int
                        ? (isSigned ? static_cast<float>(static_cast<int64_t>(s0)) : static_cast<float>(s0))
                        : (isSigned ? static_cast<float>(static_cast<int32_t>(s0)) : static_cast<float>(static_cast<uint32_t>(s0)));
                    computed.data = FpuHelpers::packF32(fv);
                }
            }
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class FaluFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<1> pipe{};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback
    uint8_t io_fpuRm = 0;
    uint8_t io_csrFrm = 0;

    FaluFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint16_t op = io_in.bits.uop.fuOpType;
            bool isF32 = (io_fpuFmt == 2u) || (io_fpuFmt == 0u && ((op & 0x80u) != 0));
            bool isF16 = (io_fpuFmt == 1u);
            uint8_t sub = static_cast<uint8_t>(op & 0x1Fu);
            uint64_t s0 = io_in.bits.src[0];
            uint64_t s1 = io_in.bits.src[1];
            uint8_t fflags = 0;

            if (sub == 0b00110u || sub == 0b00111u || sub == 0b01000u) {
                // FSGNJ (0b00110), FSGNJN (0b00111), FSGNJX (0b01000) (decode.cc:336-344)
                if (isF16) {
                    uint16_t a = FpuHelpers::unboxRawF16(s0);
                    uint16_t b = FpuHelpers::unboxRawF16(s1);
                    uint16_t sign = (sub == 0b00110u) ? (b & 0x8000u)
                                  : (sub == 0b00111u) ? (~b & 0x8000u)
                                  : ((a ^ b) & 0x8000u);
                    computed.data = FpuHelpers::boxF16(static_cast<uint16_t>((a & 0x7FFFu) | sign));
                } else if (isF32) {
                    uint32_t a = FpuHelpers::unboxRawF32(s0);
                    uint32_t b = FpuHelpers::unboxRawF32(s1);
                    uint32_t sign = (sub == 0b00110u) ? (b & 0x80000000u)
                                  : (sub == 0b00111u) ? (~b & 0x80000000u)
                                  : ((a ^ b) & 0x80000000u);
                    computed.data = FpuHelpers::boxF32((a & 0x7FFFFFFFu) | sign);
                } else {
                    uint64_t signMask = 0x8000000000000000ULL;
                    uint64_t sign = (sub == 0b00110u) ? (s1 & signMask)
                                  : (sub == 0b00111u) ? (~s1 & signMask)
                                  : ((s0 ^ s1) & signMask);
                    computed.data = (s0 & ~signMask) | sign;
                }
            } else if (sub == 0b00010u) {
                computed.data = isF32 ? FpuHelpers::fminF32(s0, s1, fflags)
                                      : FpuHelpers::fminF64(s0, s1, fflags);
            } else if (sub == 0b00011u) {
                computed.data = isF32 ? FpuHelpers::fmaxF32(s0, s1, fflags)
                                      : FpuHelpers::fmaxF64(s0, s1, fflags);
            } else if (isF32) {
                float a = FpuHelpers::unboxF32(s0);
                float b = FpuHelpers::unboxF32(s1);
                float r = (sub == 0b00001u) ? (a - b) : (a + b);
                computed.data = FpuHelpers::packF32(r);
            } else {
                double a = FpuHelpers::unboxF64(s0);
                double b = FpuHelpers::unboxF64(s1);
                double r = (sub == 0b00001u) ? (a - b) : (a + b);
                computed.data = FpuHelpers::packF64(r);
            }
            computed.fflags = fflags;
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class FmacFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<3> pipe{};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback
    uint8_t io_fpuRm = 0;
    uint8_t io_csrFrm = 0;

    FmacFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint16_t op = io_in.bits.uop.fuOpType;
            bool isF32 = (io_fpuFmt == 2u) || (io_fpuFmt == 0u && ((op & 0x80u) != 0));
            // Exact decode.cc:346-371:
            // 0b00000 = FMUL, 0b00001 = FMADD (+a*b + c), 0b00011 = FMSUB (+a*b - c),
            // 0b00010 = FNMADD (-a*b - c), 0b00100 = FNMSUB (-a*b + c)
            uint8_t sub = static_cast<uint8_t>(op & 0x7u);
            if (isF32) {
                float a = FpuHelpers::unboxF32(io_in.bits.src[0]);
                float b = FpuHelpers::unboxF32(io_in.bits.src[1]);
                float c = FpuHelpers::unboxF32(io_in.bits.src[2]);
                float r = (sub == 0u) ? (a * b)
                        : (sub == 1u) ? std::fma(a, b, c)
                        : (sub == 3u) ? std::fma(a, b, -c)
                        : (sub == 2u) ? std::fma(-a, b, -c)
                        : std::fma(-a, b, c);
                computed.data = FpuHelpers::packF32(r);
            } else {
                double a = FpuHelpers::unboxF64(io_in.bits.src[0]);
                double b = FpuHelpers::unboxF64(io_in.bits.src[1]);
                double c = FpuHelpers::unboxF64(io_in.bits.src[2]);
                double r = (sub == 0u) ? (a * b)
                         : (sub == 1u) ? std::fma(a, b, c)
                         : (sub == 3u) ? std::fma(a, b, -c)
                         : (sub == 2u) ? std::fma(-a, b, -c)
                         : std::fma(-a, b, c);
                computed.data = FpuHelpers::packF64(r);
            }
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class FcvtFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<3> pipe{}; // FCVT.sv: CertainLatency(2, extraValue = 1) = 3 cycles

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback
    uint8_t io_fpuRm = 0;
    uint8_t io_csrFrm = 0;

    FcvtFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint16_t op = io_in.bits.uop.fuOpType;
            uint64_t s0 = io_in.bits.src[0];
            uint8_t effRm = (io_fpuRm == 7u) ? (io_csrFrm & 0x7u) : (io_fpuRm & 0x7u);
            uint8_t fflags = 0;

            if ((op & 0x100u) != 0) {
                // RTL FMV.X.{D,W,H} (decode.cc:330-332: fuOpType = 0b110000000)
                if (io_fpuFmt == 2u) {
                    computed.data = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(s0)));
                } else if (io_fpuFmt == 1u) {
                    computed.data = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(s0)));
                } else {
                    computed.data = s0;
                }
            } else if (io_fpuFmt != 0u && ((op & 0xC0u) == 0xC0u)) {
                // RTL FCVT.S.D (0b11010100, narrow) & FCVT.D.S (0b11001100, widen) (decode.cc:328-329)
                uint8_t szCtl = static_cast<uint8_t>((op >> 3) & 0x3u);
                if (szCtl == 0b10u) { // narrow: F64 -> F32
                    computed.data = FpuHelpers::packF32(static_cast<float>(FpuHelpers::unboxF64(s0)));
                } else { // widen: F32 -> F64
                    computed.data = FpuHelpers::packF64(static_cast<double>(FpuHelpers::unboxF32(s0)));
                }
            } else if (io_fpuFmt != 0u && ((op & 0xC0u) == 0x80u)) {
                // RTL FCVT.{W,WU,L,LU}.{S,D} (decode.cc:320-327)
                bool isSigned = (op & 0x1u) != 0;
                uint8_t szCtl = static_cast<uint8_t>((op >> 3) & 0x3u); // 00=same, 01=widen(f32->i64), 10=narrow(f64->i32)
                bool srcIsF64 = (szCtl == 0b10u) || (szCtl == 0b00u && io_fpuFmt == 3u);
                bool dstIsI64 = (szCtl == 0b01u) || (szCtl == 0b00u && io_fpuFmt == 3u);
                double dval = srcIsF64 ? FpuHelpers::unboxF64(s0)
                                       : static_cast<double>(FpuHelpers::unboxF32(s0));
                computed.data = FpuHelpers::cvtFpToInt(dval, dstIsI64, isSigned, effRm, fflags);
                computed.fflags = fflags;
            } else {
                // Legacy standalone fallback
                bool isMv  = (op & 0x20u) != 0;
                bool isF32 = (op & 0x80u) != 0;
                if (isMv) {
                    computed.data = isF32
                        ? static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(s0)))
                        : s0;
                } else if (io_in.bits.uop.rfWen) {
                    double d = isF32 ? static_cast<double>(FpuHelpers::unboxF32(s0)) : FpuHelpers::unboxF64(s0);
                    computed.data = FpuHelpers::cvtFpToInt(d, true, true, effRm, fflags);
                    computed.fflags = fflags;
                } else {
                    if (isF32) computed.data = FpuHelpers::packF64(static_cast<double>(FpuHelpers::unboxF32(s0)));
                    else computed.data = FpuHelpers::packF32(static_cast<float>(FpuHelpers::unboxF64(s0)));
                }
            }
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class FcmpFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<3> pipe{}; // FCMP.sv: CertainLatency(0, extraValue = 3) = 3 cycles

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback

    FcmpFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint8_t fflags = 0;
            computed.data = FpuHelpers::evalFcmpOrFclass(
                computed.uop.fuOpType, io_fpuFmt, io_in.bits.src[0], io_in.bits.src[1], fflags);
            computed.fflags = fflags;
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class FdivSqrtFu : public XSModule {
public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};
    uint8_t io_fpuFmt = 0; // 1=H, 2=S, 3=D, 0=legacy fallback
    uint8_t io_fpuRm = 0;
    uint8_t io_csrFrm = 0;
    bool io_fpuWflags = false;
    bool io_wakeupSuccess = true;
    bool io_outValidAhead3Cycle = false;

private:
    bool in_reset = true;
    bool lastFlush_i = false;

    // FDivSqrt wrapper ctrl latch (FDivSqrt.sv:147-166)
    RegEnable<DynInstUop> outCtrl_uop_reg{};
    RegEnable<uint8_t> outCtrl_fmt_reg{3};

    // FloatDividerR64 state (FloatDivider.scala:145-210)
    // fsm_q bits: 0=PRE_0, 1=PRE_1, 2=PRE_2, 3=ITER, 4=POST_0, 5=POST_1
    Reg<uint8_t> div_fsm_q{0x01};
    Reg<bool> div_wakeupSuccessReg{true};
    Reg<uint8_t> div_outValidBlock{0};
    Reg<uint8_t> div_iter_num_q{0};
    Reg<uint8_t> div_fmt_onehot_q{0};
    Reg<uint16_t> div_out_exp_diff_q{0};
    Reg<bool> div_a_lt_b_shifted_q{false};
    Reg<uint64_t> div_res_q{0};
    Reg<uint8_t> div_fflags_q{0};

    // fpsqrt_r16 state (fpsqrt_r16.scala:60-725)
    // fsm_q bits: 0=PRE_0, 1=PRE_1, 2=ITER, 3=POST_0
    Reg<uint8_t> sqrt_fsm_q{0x01};
    Reg<bool> sqrt_wakeupSuccessReg{true};
    Reg<uint8_t> sqrt_outValidBlock{0};
    Reg<uint8_t> sqrt_iter_num_q{0};
    Reg<uint8_t> sqrt_fmt_q{0};
    Reg<uint64_t> sqrt_res_q{0};
    Reg<uint8_t> sqrt_fflags_q{0};

    static uint8_t lzd53(uint64_t frac52) noexcept {
        // ShiftLeftPriorityWithLZDResult(53) with io_src = {1'b0, frac52[51:0]}
        if (frac52 == 0ULL) return 53u;
        // frac52 != 0: top bit is at most 51; __builtin_clzll on 64-bit puts bit 51 at clz = 12 -> lzd = 1
        return static_cast<uint8_t>(__builtin_clzll(frac52) - 11);
    }

    static bool roundNeedInc(uint8_t rm, bool sign, bool lsb, bool roundBit, bool stickyBit) noexcept {
        switch (rm & 0x7u) {
            case 0u: return roundBit && (stickyBit || lsb); // RNE
            case 1u: return false;                          // RTZ
            case 2u: return sign && (roundBit || stickyBit);// RDN
            case 3u: return (!sign) && (roundBit || stickyBit); // RUP
            case 4u: return roundBit;                       // RMM
            default: return false;
        }
    }

    struct FpUnpacked {
        bool sign = false;
        int32_t exp = 0;       // unbiased normalized exponent
        uint64_t sig = 0;      // normalized significand with hidden 1 at bit Fbits (10, 23, or 52)
        uint64_t rawFrac52 = 0;// aligned to [51:0] as in FloatDividerR64
        uint16_t rawExp = 0;
        bool expIsZero = false;
        bool expIsMax = false;
        bool isZero = false;
        bool isInf = false;
        bool isQNaN = false;
        bool isSNaN = false;
        bool isNaN = false;
    };

    static FpUnpacked unpack(uint64_t raw, uint8_t fmt, bool isCanonNaN) noexcept {
        FpUnpacked u{};
        const int fbits = (fmt == 1u) ? 10 : (fmt == 2u) ? 23 : 52;
        const int ebits = (fmt == 1u) ? 5  : (fmt == 2u) ? 8  : 11;
        const int bias  = (1 << (ebits - 1)) - 1;
        const uint16_t emax = static_cast<uint16_t>((1u << ebits) - 1u);

        uint64_t v = (fmt == 1u) ? (raw & 0xFFFFULL)
                   : (fmt == 2u) ? (raw & 0xFFFFFFFFULL)
                   : raw;
        u.sign = ((v >> (fbits + ebits)) & 1ULL) != 0;
        u.rawExp = static_cast<uint16_t>((v >> fbits) & emax);
        uint64_t frac = v & ((1ULL << fbits) - 1ULL);
        u.rawFrac52 = frac << (52 - fbits);
        u.expIsZero = (u.rawExp == 0u);
        u.expIsMax  = (u.rawExp == emax);
        bool fracZero = (frac == 0ULL);
        bool qbit = ((frac >> (fbits - 1)) & 1ULL) != 0;

        u.isZero = (!isCanonNaN) && u.expIsZero && fracZero;
        u.isInf  = (!isCanonNaN) && u.expIsMax && fracZero;
        u.isQNaN = isCanonNaN || (u.expIsMax && qbit);
        u.isSNaN = (!isCanonNaN) && u.expIsMax && (!qbit) && (!fracZero);
        u.isNaN  = u.isQNaN || u.isSNaN;

        if (!u.isZero && !u.isInf && !u.isNaN) {
            if (u.expIsZero) {
                int lz = __builtin_clzll(frac) - (63 - fbits); // >= 1
                u.sig = frac << lz;
                u.exp = 1 - bias - lz;
            } else {
                u.sig = (1ULL << fbits) | frac;
                u.exp = static_cast<int32_t>(u.rawExp) - bias;
            }
        }
        return u;
    }

    static uint64_t boxRes(uint64_t bits, uint8_t fmt) noexcept {
        if (fmt == 1u) return 0xFFFFFFFFFFFF0000ULL | (bits & 0xFFFFULL);
        if (fmt == 2u) return 0xFFFFFFFF00000000ULL | (bits & 0xFFFFFFFFULL);
        return bits;
    }

    static uint64_t evalDivVal(uint64_t rawA, uint64_t rawB, uint8_t fmt, uint8_t rm,
                               bool aCanonNaN, bool bCanonNaN, uint8_t& fflags) noexcept {
        fflags = 0;
        const int fbits = (fmt == 1u) ? 10 : (fmt == 2u) ? 23 : 52;
        const int ebits = (fmt == 1u) ? 5  : (fmt == 2u) ? 8  : 11;
        const int bias  = (1 << (ebits - 1)) - 1;
        const int emax  = (1 << ebits) - 1;
        const uint64_t qnan = (static_cast<uint64_t>(emax) << fbits) | (1ULL << (fbits - 1));

        FpUnpacked a = unpack(rawA, fmt, aCanonNaN);
        FpUnpacked b = unpack(rawB, fmt, bCanonNaN);
        bool outSign = a.sign ^ b.sign;

        bool opInvalid = (a.isInf && b.isInf) || (a.isZero && b.isZero) || a.isSNaN || b.isSNaN;
        if (a.isNaN || b.isNaN || opInvalid) {
            if (opInvalid) fflags |= 0x10u; // NV
            return boxRes(qnan, fmt);       // FloatDivider.scala:352 out_sign_d = 0 on NaN
        }
        if (a.isInf || b.isZero) {
            if (!a.isInf && b.isZero) fflags |= 0x08u; // DZ
            return boxRes((static_cast<uint64_t>(outSign) << (fbits + ebits)) | (static_cast<uint64_t>(emax) << fbits), fmt);
        }
        if (a.isZero || b.isInf) {
            return boxRes(static_cast<uint64_t>(outSign) << (fbits + ebits), fmt);
        }

        // Exact quotient: a.sig, b.sig in [2^fbits, 2^(fbits+1) - 1]
        int32_t resExp = a.exp - b.exp;
        __uint128_t num = static_cast<__uint128_t>(a.sig);
        if (a.sig < b.sig) {
            num <<= 1;
            resExp -= 1;
        }
        // Shift num left by (fbits + 2) so q has hidden 1 at bit (fbits + 2), guard at bit 2, round at bit 1
        num <<= (fbits + 2);
        __uint128_t den = static_cast<__uint128_t>(b.sig);
        uint64_t q = static_cast<uint64_t>(num / den); // in [2^(fbits+2), 2^(fbits+3)-1]
        bool remNz = (num % den) != 0;

        int32_t biasedExp = resExp + bias;
        if (biasedExp >= emax) {
            // Normal rounding couldn't reduce exponent; check overflow
            fflags |= 0x04u | 0x01u; // OF | NX
            bool ovfToInf = (rm == 0u) || (rm == 4u) || (rm == 3u && !outSign) || (rm == 2u && outSign);
            uint64_t expOut = ovfToInf ? static_cast<uint64_t>(emax) : static_cast<uint64_t>(emax - 1);
            uint64_t fracOut = ovfToInf ? 0ULL : ((1ULL << fbits) - 1ULL);
            return boxRes((static_cast<uint64_t>(outSign) << (fbits + ebits)) | (expOut << fbits) | fracOut, fmt);
        }

        if (biasedExp >= 1) {
            bool lsb = ((q >> 2) & 1ULL) != 0;
            bool rb  = ((q >> 1) & 1ULL) != 0;
            bool sb  = ((q & 1ULL) != 0) || remNz;
            uint64_t sigOut = q >> 2; // (fbits + 1) bits
            if (roundNeedInc(rm, outSign, lsb, rb, sb)) {
                sigOut += 1ULL;
                if (sigOut >= (1ULL << (fbits + 1))) {
                    sigOut >>= 1;
                    biasedExp += 1;
                }
            }
            if (rb || sb) fflags |= 0x01u; // NX
            if (biasedExp >= emax) {
                fflags |= 0x04u | 0x01u;
                bool ovfToInf = (rm == 0u) || (rm == 4u) || (rm == 3u && !outSign) || (rm == 2u && outSign);
                uint64_t expOut = ovfToInf ? static_cast<uint64_t>(emax) : static_cast<uint64_t>(emax - 1);
                uint64_t fracOut = ovfToInf ? 0ULL : ((1ULL << fbits) - 1ULL);
                return boxRes((static_cast<uint64_t>(outSign) << (fbits + ebits)) | (expOut << fbits) | fracOut, fmt);
            }
            uint64_t fracOut = sigOut & ((1ULL << fbits) - 1ULL);
            return boxRes((static_cast<uint64_t>(outSign) << (fbits + ebits)) |
                          (static_cast<uint64_t>(biasedExp) << fbits) | fracOut, fmt);
        }

        // Subnormal / underflow: shift right by (1 - biasedExp)
        int32_t rsh = 1 - biasedExp; // >= 1
        // Compute RISC-V tininess AFTER rounding (exact unrounded value shifted as if unbounded exponent at emin = 1 - bias:
        // tininess-after-rounding is false iff unrounded value * 2^(bias - 1 + fbits) rounds to >= 2^fbits!)
        // Wait: check FloatDividerR64.sv:280-295 exact UF formula!
        uint64_t qSub = 0;
        bool rb = false;
        bool sb = remNz;
        if (rsh < 62) {
            uint64_t lostMask = (1ULL << rsh) - 1ULL;
            if ((q & lostMask) != 0ULL) sb = true;
            // After shifting q right by rsh: bit 2 is subnormal LSB, bit 1 is round, bit 0 goes into sticky
            uint64_t qShifted = q >> rsh;
            if ((qShifted & 1ULL) != 0ULL) sb = true;
            rb = ((qShifted >> 1) & 1ULL) != 0;
            qSub = qShifted >> 2;
        } else {
            if (q != 0ULL) sb = true;
            rb = false;
            qSub = 0ULL;
        }
        bool lsb = (qSub & 1ULL) != 0;
        bool inexact = rb || sb;
        uint64_t sigOut = qSub;
        if (roundNeedInc(rm, outSign, lsb, rb, sb)) {
            sigOut += 1ULL;
        }

        // Check tininess-after-rounding: if rsh == 1, check if rounding at normal precision (unshifted by 1, i.e., bit 2 is guard?
        // Actually in IEEE-754 tininess-after-rounding, when biasedExp == 0 (rsh == 1), q has hidden 1 at bit (fbits+2);
        // shifted by rsh=1, hidden 1 is at bit (fbits+1), so q >> 2 has bit (fbits-1) = 1. For it to become >= 2^fbits with unbounded
        // exponent (1 extra bit of precision, i.e. rounding q at bit 2 instead of bit 3!), q is [2^(fbits+2)..2^(fbits+3)-1]:
        // rounding at bit 2 gives >= 2^(fbits+3) iff all bits [fbits+2 : 2] are 1 AND unbounded roundNeedInc is true!
        bool tinyAfterRound = true;
        if (sigOut >= (1ULL << fbits)) {
            tinyAfterRound = false;
        } else if (rsh == 1) {
            bool allOnes = ((q >> 2) == ((2ULL << fbits) - 1ULL));
            if (allOnes) {
                bool uLsb = true;
                bool uRb  = ((q >> 1) & 1ULL) != 0;
                bool uSb  = ((q & 1ULL) != 0) || remNz;
                if (roundNeedInc(rm, outSign, uLsb, uRb, uSb)) {
                    tinyAfterRound = false;
                }
            }
        }

        if (inexact) {
            fflags |= 0x01u;
            if (tinyAfterRound) fflags |= 0x02u; // UF
        }
        uint64_t expOut = (sigOut >= (1ULL << fbits)) ? 1ULL : 0ULL;
        uint64_t fracOut = sigOut & ((1ULL << fbits) - 1ULL);
        return boxRes((static_cast<uint64_t>(outSign) << (fbits + ebits)) | (expOut << fbits) | fracOut, fmt);
    }

    static uint64_t evalSqrtVal(uint64_t rawA, uint8_t fmt, uint8_t rm,
                                bool aCanonNaN, uint8_t& fflags) noexcept {
        fflags = 0;
        const int fbits = (fmt == 1u) ? 10 : (fmt == 2u) ? 23 : 52;
        const int ebits = (fmt == 1u) ? 5  : (fmt == 2u) ? 8  : 11;
        const int bias  = (1 << (ebits - 1)) - 1;
        const int emax  = (1 << ebits) - 1;
        const uint64_t qnan = (static_cast<uint64_t>(emax) << fbits) | (1ULL << (fbits - 1));

        FpUnpacked a = unpack(rawA, fmt, aCanonNaN);
        bool opInvalid = (a.sign && !a.isZero && !a.isQNaN) || a.isSNaN;
        if (a.isNaN || opInvalid) {
            if (opInvalid) fflags |= 0x10u; // NV
            return boxRes(qnan, fmt);
        }
        if (a.isZero) {
            return boxRes(static_cast<uint64_t>(a.sign) << (fbits + ebits), fmt);
        }
        if (a.isInf) {
            return boxRes(static_cast<uint64_t>(emax) << fbits, fmt);
        }

        // a = a.sig * 2^(a.exp - fbits), with a.sig in [2^fbits, 2^(fbits+1)-1]
        // Make exponent even: if a.exp is odd, multiply radicand by 2 and subtract 1 from exp
        int32_t e = a.exp;
        __uint128_t rad = static_cast<__uint128_t>(a.sig);
        if ((e & 1) != 0) {
            rad <<= 1;
            e -= 1;
        }
        int32_t outExp = (e >> 1) + bias;
        // We want integer floor(sqrt(rad * 2^(fbits + 4))) so result r is in [2^(fbits+2), 2^(fbits+3)-1]:
        // bit (fbits+2) = hidden 1, bits [fbits+1:2] = fbits fraction, bit 1 = round, bit 0 = low
        __uint128_t target = rad << (fbits + 4);
        uint64_t lo = (1ULL << (fbits + 2));
        uint64_t hi = (1ULL << (fbits + 3)) - 1ULL;
        while (lo < hi) {
            uint64_t mid = lo + ((hi - lo + 1ULL) >> 1);
            if (static_cast<__uint128_t>(mid) * static_cast<__uint128_t>(mid) <= target) {
                lo = mid;
            } else {
                hi = mid - 1ULL;
            }
        }
        uint64_t r = lo;
        bool remNz = (static_cast<__uint128_t>(r) * static_cast<__uint128_t>(r)) != target;
        bool lsb = ((r >> 2) & 1ULL) != 0;
        bool rb  = ((r >> 1) & 1ULL) != 0;
        bool sb  = ((r & 1ULL) != 0) || remNz;
        uint64_t sigOut = r >> 2;
        if (roundNeedInc(rm, false, lsb, rb, sb)) {
            sigOut += 1ULL;
            if (sigOut >= (1ULL << (fbits + 1))) {
                sigOut >>= 1;
                outExp += 1;
            }
        }
        if (rb || sb) fflags |= 0x01u; // NX (sqrt never overflows or underflows!)
        uint64_t fracOut = sigOut & ((1ULL << fbits) - 1ULL);
        return boxRes((static_cast<uint64_t>(outExp) << fbits) | fracOut, fmt);
    }

public:
    FdivSqrtFu() { io_out.ready = true; reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            outCtrl_uop_reg.reset();
            outCtrl_fmt_reg.reset();
            div_fsm_q.reset();
            div_wakeupSuccessReg.reset();
            div_outValidBlock.reset();
            div_iter_num_q.reset();
            div_fmt_onehot_q.reset();
            div_out_exp_diff_q.reset();
            div_a_lt_b_shifted_q.reset();
            div_res_q.reset();
            div_fflags_q.reset();
            sqrt_fsm_q.reset();
            sqrt_wakeupSuccessReg.reset();
            sqrt_outValidBlock.reset();
            sqrt_iter_num_q.reset();
            sqrt_fmt_q.reset();
            sqrt_res_q.reset();
            sqrt_fflags_q.reset();
        }
        evalComb();
    }

    [[nodiscard]] bool isActive() const noexcept {
        return in_reset ||
               div_fsm_q.read() != 0x01u || sqrt_fsm_q.read() != 0x01u ||
               div_outValidBlock.read() != 0u || sqrt_outValidBlock.read() != 0u ||
               !div_wakeupSuccessReg.read() || !sqrt_wakeupSuccessReg.read();
    }

    void setWakeupSuccess(bool ok) noexcept {
        io_wakeupSuccess = ok;
        div_wakeupSuccessReg.write(lastFlush_i ? true : ok);
        sqrt_wakeupSuccessReg.write(lastFlush_i ? true : ok);
    }

    void evalComb() override {
        const uint8_t dfsm = div_fsm_q.read();
        const uint8_t sfsm = sqrt_fsm_q.read();
        const bool div_ready  = (dfsm & 0x01u) != 0;
        const bool sqrt_ready = (sfsm & 0x01u) != 0;
        const bool start_ready = (!in_reset) && div_ready && sqrt_ready;
        io_in.ready = start_ready;

        const bool start_fire = start_ready && io_in.valid;
        const RobPtr thisRobIdx = (start_ready || start_fire)
            ? io_in.bits.uop.robIdx
            : outCtrl_uop_reg.read().robIdx;
        const bool flush_i = io_flush.valid && robNeedFlush(thisRobIdx, io_flush.bits);
        lastFlush_i = flush_i;

        const uint16_t op = io_in.bits.uop.fuOpType;
        const bool is_sqrt = (op & 0x1u) != 0;
        const uint8_t fmt = (io_fpuFmt != 0u) ? io_fpuFmt : (((op & 0x80u) != 0) ? 2u : 3u);
        const uint8_t rm  = (io_fpuRm != 7u) ? (io_fpuRm & 0x7u) : (io_csrFrm & 0x7u);

        const uint64_t src0 = io_in.bits.src[0];
        const uint64_t src1 = io_in.bits.src[1];
        const bool aCanonNaN = (fmt == 2u && (src0 >> 32) != 0xFFFFFFFFULL) ||
                               (fmt == 1u && (src0 >> 16) != 0xFFFFFFFFFFFFULL);
        const bool bCanonNaN = (fmt == 2u && (src1 >> 32) != 0xFFFFFFFFULL) ||
                               (fmt == 1u && (src1 >> 16) != 0xFFFFFFFFFFFFULL);

        // --- 1. FloatDividerR64 combinational ---
        const bool div_start_v = (!in_reset) && (!is_sqrt) && io_in.valid;
        const bool div_start_hs = div_start_v && div_ready;
        FpUnpacked da = unpack(src0, fmt, aCanonNaN);
        FpUnpacked db = unpack(src1, fmt, bCanonNaN);
        const bool div_early = da.isNaN || db.isNaN ||
                               (da.isInf && db.isInf) || (da.isZero && db.isZero) ||
                               da.isInf || db.isZero || da.isZero || db.isInf;
        const bool div_b_pow2 = (db.rawFrac52 == 0ULL);
        const bool div_init_1 = !(da.expIsZero || db.expIsZero);

        const uint16_t cur_exp_diff = div_out_exp_diff_q.read() & 0x1FFFu;
        const bool div_res_denorm = ((cur_exp_diff & 0xFFFu) == 0u) || (((cur_exp_diff >> 12) & 1u) != 0u);
        const bool div_ahead3 =
            (!div_wakeupSuccessReg.read()) ||
            (div_start_hs && (div_early || div_b_pow2)) ||
            (((dfsm & 0x08u) != 0) && (div_iter_num_q.read() == (div_res_denorm ? 1u : 2u))) ||
            (((dfsm & 0x04u) != 0) && ((div_fmt_onehot_q.read() & 0x1u) != 0));
        const bool div_finish_v = (div_outValidBlock.read() == 0u) &&
            (((dfsm & 0x20u) != 0) || (((dfsm & 0x10u) != 0) && !div_res_denorm));

        // --- 2. fpsqrt_r16 combinational ---
        const bool sqrt_start_v = (!in_reset) && is_sqrt && io_in.valid;
        const bool sqrt_start_hs = sqrt_start_v && sqrt_ready;
        const bool sqrt_op_inv = (da.sign && !da.isZero && !da.isQNaN) || da.isSNaN;
        const bool sqrt_early = da.isNaN || sqrt_op_inv || da.isInf || da.isZero || (da.rawFrac52 == 0ULL);
        const bool sqrt_need_2c = da.expIsZero;
        const bool sqrt_ahead3 =
            (!sqrt_wakeupSuccessReg.read()) ||
            (sqrt_start_hs && sqrt_early) ||
            (((sfsm & 0x04u) != 0) && (sqrt_iter_num_q.read() == 2u));
        const bool sqrt_finish_v = ((sfsm & 0x08u) != 0) && (sqrt_outValidBlock.read() == 0u);

        // --- 3. Wrapper outputs (FDivSqrt.sv:216-255) ---
        const bool finish_v = (!in_reset) && (div_finish_v || sqrt_finish_v);
        const bool finish_ready_i = io_out.ready && finish_v;
        io_out.valid = finish_v;
        io_outValidAhead3Cycle = (!in_reset) && (div_ahead3 || sqrt_ahead3);

        ExuOutputBundle outB{};
        outB.uop = start_fire ? io_in.bits.uop : outCtrl_uop_reg.read();
        uint64_t rawRes = (div_finish_v ? div_res_q.read() : 0ULL) |
                          (sqrt_finish_v ? sqrt_res_q.read() : 0ULL);
        uint8_t outFmt = start_fire ? fmt : outCtrl_fmt_reg.read();
        outB.data = boxRes(rawRes, outFmt);
        outB.fflags = (div_finish_v ? div_fflags_q.read() : 0u) |
                      (sqrt_finish_v ? sqrt_fflags_q.read() : 0u);
        io_out.bits = outB;

        outCtrl_uop_reg.update(io_in.bits.uop, start_fire);
        outCtrl_fmt_reg.update(fmt, start_fire);

        // --- 4. Next-state updates for FloatDividerR64 ---
        uint8_t next_dfsm = 0x01u;
        if (flush_i) {
            next_dfsm = 0x01u;
        } else if (dfsm == 0x01u) {
            if (div_start_v) {
                next_dfsm = div_early ? 0x20u : (div_b_pow2 ? 0x10u : (div_init_1 ? 0x04u : 0x02u));
            } else {
                next_dfsm = 0x01u;
            }
        } else if (dfsm == 0x02u) {
            next_dfsm = 0x04u;
        } else if (dfsm == 0x04u) {
            next_dfsm = 0x08u;
        } else if (dfsm == 0x08u) {
            next_dfsm = (div_iter_num_q.read() == 0u) ? 0x10u : 0x08u;
        } else if (dfsm == 0x10u) {
            next_dfsm = div_res_denorm ? 0x20u : (finish_ready_i ? 0x01u : 0x10u);
        } else if (dfsm == 0x20u) {
            next_dfsm = finish_ready_i ? 0x01u : 0x20u;
        }
        div_fsm_q.write(next_dfsm);
        div_wakeupSuccessReg.write(flush_i ? true : io_wakeupSuccess);

        if ((div_start_hs && (div_early || div_b_pow2)) || div_ahead3) {
            div_outValidBlock.write(0x2u);
        } else if ((dfsm & 0x01u) == 0) {
            div_outValidBlock.write(static_cast<uint8_t>(div_outValidBlock.read() >> 1));
        } else {
            div_outValidBlock.write(div_outValidBlock.read());
        }

        if (div_start_hs) {
            uint8_t foh = (fmt == 1u) ? 0x1u : (fmt == 2u) ? 0x2u : 0x4u;
            div_fmt_onehot_q.write(foh);
            uint8_t a_lsh = da.expIsZero ? lzd53(da.rawFrac52) : 0u;
            uint8_t b_lsh = db.expIsZero ? lzd53(db.rawFrac52) : 0u;
            uint16_t a_exp_b = da.rawExp | (da.expIsZero ? 1u : 0u);
            uint16_t b_exp_b = db.rawExp | (db.expIsZero ? 1u : 0u);
            uint16_t bias_c  = (fmt == 1u) ? 15u : (fmt == 2u) ? 127u : 1023u;
            uint16_t exp_diff = static_cast<uint16_t>(((a_exp_b + bias_c) - a_lsh - b_exp_b + b_lsh) & 0x1FFFu);
            div_out_exp_diff_q.write(exp_diff);

            uint64_t a_lsh_frac52 = da.expIsZero ? ((da.rawFrac52 << a_lsh) & ((1ULL << 52) - 1ULL)) : da.rawFrac52;
            uint64_t b_lsh_frac52 = db.expIsZero ? ((db.rawFrac52 << b_lsh) & ((1ULL << 52) - 1ULL)) : db.rawFrac52;
            div_a_lt_b_shifted_q.write(a_lsh_frac52 < b_lsh_frac52);
            div_iter_num_q.write((da.rawFrac52 < db.rawFrac52) ? 1u : 0u);

            uint8_t ff = 0;
            uint64_t rval = evalDivVal(src0, src1, fmt, rm, aCanonNaN, bCanonNaN, ff);
            div_res_q.write(rval);
            div_fflags_q.write(ff);
        } else {
            div_fmt_onehot_q.write(div_fmt_onehot_q.read());
            div_a_lt_b_shifted_q.write(div_a_lt_b_shifted_q.read());
            div_res_q.write(div_res_q.read());
            div_fflags_q.write(div_fflags_q.read());

            if ((dfsm & 0x04u) != 0) {
                div_out_exp_diff_q.write(static_cast<uint16_t>((div_out_exp_diff_q.read() - (div_iter_num_q.read() & 1u)) & 0x1FFFu));
            } else {
                div_out_exp_diff_q.write(div_out_exp_diff_q.read());
            }

            if ((dfsm & 0x02u) != 0) {
                div_iter_num_q.write(div_a_lt_b_shifted_q.read() ? 1u : 0u);
            } else if ((dfsm & 0x04u) != 0) {
                uint8_t foh = div_fmt_onehot_q.read();
                uint8_t needed = (foh & 1u) ? 1u : ((foh & 2u) ? 3u : 8u);
                div_iter_num_q.write(needed);
            } else if ((dfsm & 0x08u) != 0) {
                div_iter_num_q.write(static_cast<uint8_t>((div_iter_num_q.read() - 1u) & 0xFu));
            } else {
                div_iter_num_q.write(div_iter_num_q.read());
            }
        }

        // --- 5. Next-state updates for fpsqrt_r16 ---
        uint8_t next_sfsm = 0x01u;
        if (flush_i) {
            next_sfsm = 0x01u;
        } else if (sfsm == 0x01u) {
            if (sqrt_start_v) {
                next_sfsm = sqrt_early ? 0x08u : (sqrt_need_2c ? 0x02u : 0x04u);
            } else {
                next_sfsm = 0x01u;
            }
        } else if (sfsm == 0x02u) {
            next_sfsm = 0x04u;
        } else if (sfsm == 0x04u) {
            next_sfsm = (sqrt_iter_num_q.read() == 0u) ? 0x08u : 0x04u;
        } else if (sfsm == 0x08u) {
            next_sfsm = finish_ready_i ? 0x01u : 0x08u;
        }
        sqrt_fsm_q.write(next_sfsm);
        sqrt_wakeupSuccessReg.write(flush_i ? true : io_wakeupSuccess);

        if ((sqrt_start_hs && sqrt_early) || sqrt_ahead3) {
            sqrt_outValidBlock.write(0x2u);
        } else if ((sfsm & 0x01u) == 0) {
            sqrt_outValidBlock.write(static_cast<uint8_t>(sqrt_outValidBlock.read() >> 1));
        } else {
            sqrt_outValidBlock.write(sqrt_outValidBlock.read());
        }

        if (sqrt_start_hs) {
            uint8_t foh = (fmt == 1u) ? 0x1u : (fmt == 2u) ? 0x2u : 0x4u;
            sqrt_fmt_q.write(foh);
            uint8_t needed = (fmt == 1u) ? 2u : (fmt == 2u) ? 5u : 12u;
            if (sqrt_need_2c) {
                uint8_t lsh = lzd53(da.rawFrac52);
                sqrt_iter_num_q.write(static_cast<uint8_t>(((lsh & 0x3u) << 1) | (lsh & 1u)));
            } else {
                sqrt_iter_num_q.write(needed);
            }
            uint8_t ff = 0;
            uint64_t rval = evalSqrtVal(src0, fmt, rm, aCanonNaN, ff);
            sqrt_res_q.write(rval);
            sqrt_fflags_q.write(ff);
        } else {
            sqrt_fmt_q.write(sqrt_fmt_q.read());
            sqrt_res_q.write(sqrt_res_q.read());
            sqrt_fflags_q.write(sqrt_fflags_q.read());
            if ((sfsm & 0x02u) != 0) {
                uint8_t foh = sqrt_fmt_q.read();
                uint8_t needed = (foh & 1u) ? 2u : ((foh & 2u) ? 5u : 12u);
                sqrt_iter_num_q.write(needed);
            } else if ((sfsm & 0x04u) != 0) {
                sqrt_iter_num_q.write(static_cast<uint8_t>((sqrt_iter_num_q.read() - 1u) & 0xFu));
            } else {
                sqrt_iter_num_q.write(sqrt_iter_num_q.read());
            }
        }
    }

    void posedge() override {
        if (in_reset) {
            reset(true);
            return;
        }
        outCtrl_uop_reg.posedge();
        outCtrl_fmt_reg.posedge();
        div_fsm_q.posedge();
        div_wakeupSuccessReg.posedge();
        div_outValidBlock.posedge();
        div_iter_num_q.posedge();
        div_fmt_onehot_q.posedge();
        div_out_exp_diff_q.posedge();
        div_a_lt_b_shifted_q.posedge();
        div_res_q.posedge();
        div_fflags_q.posedge();
        sqrt_fsm_q.posedge();
        sqrt_wakeupSuccessReg.posedge();
        sqrt_outValidBlock.posedge();
        sqrt_iter_num_q.posedge();
        sqrt_fmt_q.posedge();
        sqrt_res_q.posedge();
        sqrt_fflags_q.posedge();
    }
};

// ============================================================================
// 8. Vector Functional Units (VSetFu 0c, VIAluFu 1c)
// ============================================================================
class VSetFu {
public:
    struct VSetResult {
        uint8_t vl = 0;
        uint8_t vlmax = 0;
        uint64_t vtype = 0;
        bool illegal = false;
        bool vtypeValid = false;
        bool vlIsZero = true;
        bool vlIsVlmax = false;
    };

    // 1:1 VsetModule.sv / VsetModule_10.sv core computation
    [[nodiscard]] static VSetResult evalCore(
        uint64_t avl,
        bool vtypeIllegalIn,
        uint64_t vtypeReserved,
        uint8_t vtypeLow8,
        uint16_t func,
        bool checkOldVt = false,
        bool oldVill = false,
        uint8_t oldVsew = 0,
        uint8_t oldVlmul = 0) noexcept
    {
        VSetResult r{};
        uint8_t vsew  = static_cast<uint8_t>((vtypeLow8 >> 3) & 0x7u);
        uint8_t vlmul = static_cast<uint8_t>(vtypeLow8 & 0x7u);
        uint8_t log2Vsew = static_cast<uint8_t>((vsew + 3u) & 0x7u);
        uint8_t shift = static_cast<uint8_t>(((vlmul - 1u) - log2Vsew) & 0x7u);
        uint16_t vlmax15 = static_cast<uint16_t>(1u << shift);
        uint16_t vlenDivVsew = static_cast<uint16_t>(1u << ((7u - log2Vsew) & 0x7u));

        uint8_t maxLog2 = ((vlmul & 0x4u) != 0) ? static_cast<uint8_t>((vlmul - 2u) & 0x7u) : 6u;
        bool illegal = (vlmul == 4u) || ((vsew & 0x4u) != 0) || (log2Vsew > maxLog2) ||
                       (vtypeReserved != 0ULL) || vtypeIllegalIn;
        if (checkOldVt && ((func & 0x2u) != 0)) {
            bool ratioDiff = (((vlmul - vsew) & 0x7u) != ((oldVlmul - oldVsew) & 0x7u));
            if (oldVill || ratioDiff) illegal = true;
        }

        r.illegal = illegal;
        r.vtype   = illegal ? (1ULL << 63) : static_cast<uint64_t>(vtypeLow8);
        r.vlmax   = static_cast<uint8_t>((vlmax15 >= vlenDivVsew) ? (vlmax15 & 0xFFu) : (vlenDivVsew & 0xFFu));

        bool hasAvlReg = ((func >> 6) & 0x3u) != 0u;
        bool setVlmax  = (func & 0x1u) != 0u;
        if (illegal) {
            r.vl = 0u;
        } else if ((hasAvlReg && setVlmax) || (avl > static_cast<uint64_t>(vlmax15))) {
            r.vl = static_cast<uint8_t>(vlmax15 & 0xFFu);
        } else {
            r.vl = static_cast<uint8_t>(avl & 0xFFu);
        }
        r.vtypeValid = ((func >> 6) & 0x1u) != 0u;
        r.vlIsZero   = (r.vl == 0u);
        r.vlIsVlmax  = (r.vl == r.vlmax);
        return r;
    }

    // 1:1 VSetRiWi.sv & VSetRiWvf.sv
    // fuOpType bits: [0]=setVlmax, [1]=keepVl, [5]=destType, [6]=isVsetvl, [7]=isVsetvli
    [[nodiscard]] static VSetResult evalRiW(uint16_t fuOpType, uint64_t src0, uint64_t src1) noexcept {
        bool isVsetvl  = ((fuOpType >> 6) & 1u) != 0;
        bool isVsetvli = ((fuOpType >> 7) & 1u) != 0;
        bool hasAvlReg = isVsetvl || isVsetvli;
        uint64_t avl   = hasAvlReg ? src0 : ((src1 >> 10) & 0x1FULL);
        bool illIn     = isVsetvl && (((src1 >> 63) & 1u) != 0);
        uint64_t resv  = isVsetvl ? ((src1 >> 8) & ((1ULL << 55) - 1ULL))
                       : hasAvlReg ? ((src1 >> 8) & 0x7ULL)
                                   : ((src1 >> 8) & 0x3ULL);
        return evalCore(avl, illIn, resv, static_cast<uint8_t>(src1 & 0xFFu), fuOpType, false);
    }

    // 1:1 VSetRvfWvf.sv
    [[nodiscard]] static VSetResult evalRvfWvf(
        uint16_t fuOpType, uint8_t dataVl, uint64_t src1,
        bool oldVill = false, uint8_t oldVsew = 0, uint8_t oldVlmul = 0) noexcept
    {
        if ((fuOpType & 0x1FFu) == 0x16u) {
            VSetResult r{};
            r.vl = dataVl;
            r.vtypeValid = false;
            r.vlIsZero = false;
            r.vlIsVlmax = false;
            return r;
        }
        bool isVsetvl  = ((fuOpType >> 6) & 1u) != 0;
        bool isVsetvli = ((fuOpType >> 7) & 1u) != 0;
        bool hasAvlReg = isVsetvl || isVsetvli;
        bool illIn     = isVsetvl && (((src1 >> 63) & 1u) != 0);
        uint64_t resv  = isVsetvl ? ((src1 >> 8) & ((1ULL << 55) - 1ULL))
                       : hasAvlReg ? ((src1 >> 8) & 0x7ULL)
                                   : ((src1 >> 8) & 0x3ULL);
        return evalCore(static_cast<uint64_t>(dataVl), illIn, resv,
                        static_cast<uint8_t>(src1 & 0xFFu), fuOpType,
                        true, oldVill, oldVsew, oldVlmul);
    }

    // Legacy helper kept for standalone unit tests
    [[nodiscard]] static VSetResult compute(uint64_t avl, uint64_t vtypeReq, bool setVlmax) noexcept {
        uint16_t func = static_cast<uint16_t>(0x40u | (setVlmax ? 0x1u : 0x0u));
        return evalRiW(func, avl, vtypeReq);
    }
};

// 1:1 IntFPToVec.sv (CertainLatency(2, extraValue = 1) = 3 cycles; ALU2 i2v & FEX0 f2v)
class IntFPToVecFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<3> pipe{};

    static constexpr std::array<uint16_t, 32> kFliH = {
        0xBC00, 0x0400, 0x0100, 0x0200, 0x1C00, 0x2000, 0x2C00, 0x3000,
        0x3400, 0x3500, 0x3600, 0x3700, 0x3800, 0x3900, 0x3A00, 0x3B00,
        0x3C00, 0x3D00, 0x3E00, 0x3F00, 0x4000, 0x4100, 0x4200, 0x4400,
        0x4800, 0x4C00, 0x5800, 0x5C00, 0x7800, 0x7800, 0x7C00, 0x7E00
    };
    static constexpr std::array<uint16_t, 32> kFliS = {
        0xBF80, 0x0080, 0x3780, 0x3800, 0x3B80, 0x3C00, 0x3D80, 0x3E00,
        0x3E80, 0x3EA0, 0x3EC0, 0x3EE0, 0x3F00, 0x3F20, 0x3F40, 0x3F60,
        0x3F80, 0x3FA0, 0x3FC0, 0x3FE0, 0x4000, 0x4020, 0x4040, 0x4080,
        0x4100, 0x4180, 0x4300, 0x4380, 0x4700, 0x4780, 0x7F80, 0x7FC0
    };
    static constexpr std::array<uint16_t, 32> kFliD = {
        0xBFF0, 0x0010, 0x3EF0, 0x3F00, 0x3F70, 0x3F80, 0x3FB0, 0x3FC0,
        0x3FD0, 0x3FD4, 0x3FD8, 0x3FDC, 0x3FE0, 0x3FE4, 0x3FE8, 0x3FEC,
        0x3FF0, 0x3FF4, 0x3FF8, 0x3FFC, 0x4000, 0x4004, 0x4008, 0x4010,
        0x4020, 0x4030, 0x4060, 0x4070, 0x40E0, 0x40F0, 0x7FF0, 0x7FF8
    };

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    IntFPToVecFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    [[nodiscard]] static Vec128 computeData(uint16_t op, uint64_t src0, uint64_t src1) noexcept {
        bool b7 = ((op >> 7) & 1u) != 0;
        bool b6 = ((op >> 6) & 1u) != 0;
        bool b5 = ((op >> 5) & 1u) != 0;
        bool b4 = ((op >> 4) & 1u) != 0;
        bool b3 = ((op >> 3) & 1u) != 0;
        bool b2 = ((op >> 2) & 1u) != 0;
        uint8_t eew = static_cast<uint8_t>(op & 0x3u);

        bool isFliH = b7 &&  b6 && !b5;
        bool isFliS = b7 && !b6 && !b5;
        bool isFliD = b7 && !b6 &&  b5;
        bool isFli  = isFliH || isFliS || isFliD;
        bool isFp   = !isFli && b2;

        uint8_t fliIdx = static_cast<uint8_t>(op & 0x1Fu);
        uint64_t scalaData = 0ULL;
        if (isFli) {
            if (isFliH)      scalaData = 0xFFFFFFFFFFFF0000ULL | static_cast<uint64_t>(kFliH[fliIdx]);
            else if (isFliS) scalaData = 0xFFFFFFFF00000000ULL | (static_cast<uint64_t>(kFliS[fliIdx]) << 16);
            else             scalaData = static_cast<uint64_t>(kFliD[fliIdx]) << 48;
        } else {
            scalaData = b3 ? src1 : src0;
        }

        Vec128 res{};
        if (!isFli && b4) {
            if (eew == 0u) {
                bool badBox = isFp && ((scalaData >> 8) != 0x00FFFFFFFFFFFFFFULL);
                uint64_t v = badBox ? 0x78ULL : (scalaData & 0xFFULL);
                uint64_t w64 = v * 0x0101010101010101ULL;
                res = {w64, w64};
            } else if (eew == 1u) {
                bool badBox = isFp && ((scalaData >> 16) != 0x0000FFFFFFFFFFFFULL);
                uint64_t v = badBox ? 0x7E00ULL : (scalaData & 0xFFFFULL);
                uint64_t w64 = v | (v << 16) | (v << 32) | (v << 48);
                res = {w64, w64};
            } else if (eew == 2u) {
                bool badBox = isFp && ((scalaData >> 32) != 0x00000000FFFFFFFFULL);
                uint64_t v = badBox ? 0x7FC00000ULL : (scalaData & 0xFFFFFFFFULL);
                uint64_t w64 = v | (v << 32);
                res = {w64, w64};
            } else {
                res = {scalaData, scalaData};
            }
        } else {
            res.hi = 0ULL;
            if (!isFli && isFp) {
                if (eew == 0u)      res.lo = 0xFFFFFFFFFFFFFF00ULL | (scalaData & 0xFFULL);
                else if (eew == 1u) res.lo = 0xFFFFFFFFFFFF0000ULL | (scalaData & 0xFFFFULL);
                else if (eew == 2u) res.lo = 0xFFFFFFFF00000000ULL | (scalaData & 0xFFFFFFFFULL);
                else                res.lo = scalaData;
            } else {
                res.lo = scalaData;
            }
        }
        return res;
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            Vec128 d = computeData(io_in.bits.uop.fuOpType, io_in.bits.src[0], io_in.bits.src[1]);
            computed.data   = d.lo;
            computed.dataHi = d.hi;
        }
        // IntFPToVec.sv:143-145,233: fixValidVec_1..3 shifts validVec_0 without io_flush gating
        pipe.evalComb(io_in.valid && !in_reset, computed, Valid<RedirectBundle>{},
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

class VIAluFu : public XSModule {
private:
    bool in_reset = true;
    PipedStageBuffer<1> pipe{};

public:
    Valid<RedirectBundle> io_flush{};
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    VIAluFu() { io_out.ready = true; reset(true); }

    [[nodiscard]] bool isActive() const noexcept { return in_reset || pipe.isActive(); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) pipe.reset();
        evalComb();
    }

    void evalComb() override {
        ExuOutputBundle computed{};
        if (io_in.valid) {
            computed.uop = io_in.bits.uop;
            uint8_t op = static_cast<uint8_t>(io_in.bits.uop.fuOpType & 0xFu);
            uint64_t a0 = io_in.bits.src[0], a1 = io_in.bits.vecSrcHi[0];
            uint64_t b0 = io_in.bits.src[1], b1 = io_in.bits.vecSrcHi[1];
            switch (op) {
            case 0: computed.data = a0 + b0; computed.dataHi = a1 + b1; break; // vadd.vv (64b lanes)
            case 1: computed.data = a0 - b0; computed.dataHi = a1 - b1; break; // vsub.vv
            case 2: computed.data = a0 & b0; computed.dataHi = a1 & b1; break; // vand.vv
            case 3: computed.data = a0 | b0; computed.dataHi = a1 | b1; break; // vor.vv
            case 4: computed.data = a0 ^ b0; computed.dataHi = a1 ^ b1; break; // vxor.vv
            default: computed.data = a0;     computed.dataHi = a1;      break; // vmv
            }
        }
        pipe.evalComb(io_in.valid && !in_reset, computed, io_flush,
                      io_out.ready, io_in.ready, io_out.valid, io_out.bits);
    }

    void posedge() override { pipe.posedge(in_reset); }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_BACKEND_EXU_BLOCK_HH__
