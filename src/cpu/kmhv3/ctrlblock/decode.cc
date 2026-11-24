#include "cpu/kmhv3/ctrlblock/decode.hh"
#include "cpu/kmhv3/ctrlblock/decode_table_gen.hh"

namespace gem5::kmhv3 {

namespace {

namespace SplitType {
    static constexpr uint8_t SCA_SIM   = 0b000000;
    static constexpr uint8_t VEC_MVNR  = 0b000100;
    static constexpr uint8_t VSET      = 0b010001;
    static constexpr uint8_t VEC_VVV   = 0b010010;
    static constexpr uint8_t VEC_VXV   = 0b010011;
    static constexpr uint8_t VEC_0XV   = 0b010100;
    static constexpr uint8_t VEC_VVW   = 0b010101;
    static constexpr uint8_t VEC_WVW   = 0b010110;
    static constexpr uint8_t VEC_VXW   = 0b010111;
    static constexpr uint8_t VEC_WXW   = 0b011000;
    static constexpr uint8_t VEC_WVV   = 0b011001;
    static constexpr uint8_t VEC_WXV   = 0b011010;
    static constexpr uint8_t VEC_EXT2  = 0b011011;
    static constexpr uint8_t VEC_EXT4  = 0b011100;
    static constexpr uint8_t VEC_EXT8  = 0b011101;
    static constexpr uint8_t VEC_VVM   = 0b011110;
    static constexpr uint8_t VEC_VXM   = 0b011111;
    static constexpr uint8_t VEC_US_LDST   = 0b110001;
    static constexpr uint8_t VEC_S_LDST    = 0b110010;
    static constexpr uint8_t VEC_I_LDST    = 0b110011;
    static constexpr uint8_t VEC_US_FF_LD  = 0b110100;
    static constexpr uint8_t AMO_CAS_BHWD  = 0b110101;
    static constexpr uint8_t AMO_CAS_Q     = 0b110111;
    static constexpr uint8_t VEC_VFV       = 0b111000;
    static constexpr uint8_t VEC_VFW       = 0b111001;
    static constexpr uint8_t VEC_WFW       = 0b111010;
    static constexpr uint8_t VEC_VFM       = 0b111011;
    static constexpr uint8_t DUMMY         = 0b111111;
} // namespace SplitType

enum DecFlags : uint8_t {
    DF_NONE      = 0,
    DF_XWEN      = 1 << 0,
    DF_FWEN      = 1 << 1,
    DF_VWEN      = 1 << 2,
    DF_NOSPEC    = 1 << 3,
    DF_BLOCKBACK = 1 << 4,
    DF_FLUSHPIPE = 1 << 5,
    DF_COMPRESS  = 1 << 6,
};


using namespace RtlSrcType;
using namespace RtlSelImm;
using namespace FuTypeOH;

// 1:1 RISC-V RV64GCB + Zicsr/Fence + Zicbom/Zicboz + Svinval + H + Zicond + Zimop + Zfh/Zfa + RVV table
// First-match-wins per Chisel ListLookup in DecodeUnit.scala
using decode_tables::kDecodeTable;

uint32_t extractMinImm(uint32_t instr, uint8_t selImm) noexcept {
    switch (selImm) {
        case IMM_I:
            return (instr >> 20) & 0xFFFu;
        case IMM_S:
            return (((instr >> 25) & 0x7Fu) << 5) | ((instr >> 7) & 0x1Fu);
        case IMM_SB:
            return (((instr >> 31) & 1u) << 11) |
                   (((instr >> 7) & 1u) << 10) |
                   (((instr >> 25) & 0x3Fu) << 4) |
                   ((instr >> 8) & 0xFu);
        case IMM_U:
            return (instr >> 12) & 0xFFFFFu;
        case IMM_UJ:
            return (((instr >> 31) & 1u) << 19) |
                   (((instr >> 12) & 0xFFu) << 11) |
                   (((instr >> 20) & 1u) << 10) |
                   (((instr >> 25) & 0x3Fu) << 4) |
                   ((instr >> 21) & 0xFu);
        case IMM_Z:
            return (((instr >> 7) & 0x1Fu) << 17) |
                   (((instr >> 15) & 0x1Fu) << 12) |
                   ((instr >> 20) & 0xFFFu);
        case IMM_OPIVIS:
        case IMM_OPIVIU:
            return (instr >> 15) & 0x1Fu;
        case IMM_VSETVLI:
            return (instr >> 20) & 0x7FFu;
        case IMM_VSETIVLI:
            return (((instr >> 15) & 0x1Fu) << 10) | ((instr >> 20) & 0x3FFu);
        case IMM_VRORVI:
            return (((instr >> 26) & 1u) << 5) | ((instr >> 15) & 0x1Fu);
        default:
            return 0u;
    }
}

} // namespace

// =========================================================================
// DecodeUnitComp (1:1 Chisel complex multi-uop decoder)
// =========================================================================

// 1:1 VecExceptionGen (VecExceptionGen.scala)
bool checkVecExceptionGen(const DecodeOutUop& lat) noexcept {
    const uint32_t instr = lat.instr;
    const uint8_t opcode = instr & 0x7Fu;
    const uint8_t rd = (instr >> 7) & 0x1Fu;
    const uint8_t funct3 = (instr >> 12) & 0x7u;
    const uint8_t rs1 = (instr >> 15) & 0x1Fu;
    const uint8_t rs2 = (instr >> 20) & 0x1Fu;
    const uint8_t vm = (instr >> 25) & 0x1u;
    const uint8_t mop = (instr >> 26) & 0x3u;
    const uint8_t mew = (instr >> 28) & 0x1u;
    const uint8_t nf = (instr >> 29) & 0x7u;

    const bool isVall = FuTypeOH::isVall(lat.fuType);
    const bool isVArith = FuTypeOH::isVArith(lat.fuType);
    const bool isVArithMem = isVArith || FuTypeOH::isVls(lat.fuType) || FuTypeOH::has(lat.fuType, FuTypeOH::VMOVE);

    const bool vsetInst = ((instr & 0x8000707Fu) == 0x00007057u) ||
                          ((instr & 0xC000707Fu) == 0xC0007057u) ||
                          ((instr & 0xFE00707Fu) == 0x80007057u);
    const bool validWholeNf = (nf == 0u || nf == 1u || nf == 3u || nf == 7u);
    const bool lsWholeLoad = (opcode == 0x07u) && (mew == 0u) && (mop == 0u) && (vm == 1u) &&
                             (rs2 == 0b01000u) && validWholeNf && (funct3 == 0u || funct3 >= 5u);
    const bool lsWholeStore = (opcode == 0x27u) && (mew == 0u) && (mop == 0u) && (vm == 1u) &&
                              (rs2 == 0b01000u) && validWholeNf && (funct3 == 0u);
    const bool lsWholeInst = lsWholeLoad || lsWholeStore;

    const bool lsMaskInst = ((instr & 0xFFF0707Fu) == 0x02B00007u) ||
                            ((instr & 0xFFF0707Fu) == 0x02B00027u);
    const bool lsStrideInst = ((opcode == 0x07u || opcode == 0x27u) && (mew == 0u) && (mop == 0u) &&
                               (rs2 == 0u) && (funct3 == 0u || funct3 >= 5u));

    const bool notDependVtypeInst = vsetInst || lsWholeInst;
    const bool villIllegal = lat.vpu.vill && isVall && !notDependVtypeInst;
    const bool vstartIllegal = isVArith && (lat.vpu.vstart != 0u);

    const uint8_t sew = lat.vpu.vsew & 0x3u;
    const uint8_t lmul = static_cast<uint8_t>(((~lat.vpu.vlmul & 0x4u) | (lat.vpu.vlmul & 0x3u)) & 0x7u);
    const uint8_t w2 = funct3 & 0x3u;

    const bool lsEmulIllegal = lsStrideInst && (((lmul + w2) < (sew + 1u)) || ((lmul + w2) > (sew + 7u)));
    const uint8_t segEmul = static_cast<uint8_t>((lmul + w2 - sew) & 0x7u);
    const uint8_t emulNumPow = ((segEmul & 0x4u) != 0) ? (segEmul & 0x3u) : 0u;
    const uint8_t segRegNum = static_cast<uint8_t>((nf + 1u) << emulNumPow);
    const uint8_t segRegMax = static_cast<uint8_t>(rd + segRegNum);
    const bool lsSegIllegal = lsStrideInst && (nf != 0u) && ((segRegNum > 8u) || (segRegMax > 32u));

    auto regNumNotAlign = [](uint8_t reg, uint8_t emul) noexcept -> bool {
        return (emul == 5u && ((reg & 0x1u) != 0u)) ||
               (emul == 6u && ((reg & 0x3u) != 0u)) ||
               (emul == 7u && ((reg & 0x7u) != 0u));
    };
    auto nfToLmul = [](uint8_t n) noexcept -> uint8_t {
        if (n == 0u) return 4u;
        if (n == 1u) return 5u;
        if (n == 3u) return 6u;
        return 7u;
    };

    const bool vs1NotAlign = RtlSrcType::isVp(lat.srcType[0]) && regNumNotAlign(rs1, lmul);
    const bool vs2NotAlign = RtlSrcType::isVp(lat.srcType[1]) && regNumNotAlign(rs2, lmul);
    uint8_t vdEmul = lmul;
    if (lsMaskInst) {
        vdEmul = 4u;
    } else if (lsWholeInst) {
        vdEmul = nfToLmul(nf);
    } else if (lsStrideInst) {
        vdEmul = static_cast<uint8_t>((lmul + w2 - sew) & 0x7u);
    }
    const bool vdNotAlign = (RtlSrcType::isVp(lat.srcType[2]) || lat.vecWen) && regNumNotAlign(rd, vdEmul);
    const bool regNumIllegal = isVArithMem && (vs1NotAlign || vs2NotAlign || vdNotAlign);
    const bool v0Overlap = isVArithMem && lat.vecWen && (vm == 0u) && (rd == 0u) && !lsMaskInst;

    return villIllegal || lsEmulIllegal || lsSegIllegal || regNumIllegal || v0Overlap || vstartIllegal;
}

void DecodeUnitComp::reset() {
    state_reg.reset();
    uopRes_reg.reset();
    count_reg.reset();
    latchedInst_reg.reset();
    latchedUopInfo_reg.reset();

    io_redirect = false;
    io_csrCtrl = CustomCSRCtrl{};
    io_in_valid = false;
    io_in_ready = true;
    io_in_simpleDecodedInst = DecodeOutUop{};
    io_in_uopInfo = RtlUopInfo{};
    io_out_valid.fill(false);
    io_out_ready.fill(false);
    io_out_bits.fill(DecodeOutUop{});
    io_complexNum = 0;
}

void DecodeUnitComp::evalComb() {
    State state = state_reg.read();
    uint8_t uopRes = uopRes_reg.read();
    uint8_t count = count_reg.read();
    uint8_t readyCounter = io_out_ready[0] ? static_cast<uint8_t>(RenameWidth) : 0u;
    bool thisAllOut = (uopRes <= readyCounter);

    io_in_ready = (state == S_IDLE) || (state == S_ACTIVE && thisAllOut);
    bool inFire = io_in_valid && io_in_ready;

    // Pre-latch VSET fuOpType adjustment matching DecodeUnitComp.scala:98
    DecodeOutUop inInst = io_in_simpleDecodedInst;
    if (inFire && inInst.isVset) {
        uint8_t rd = (inInst.instr >> 7) & 0x1Fu;
        uint8_t rs1 = (inInst.instr >> 15) & 0x1Fu;
        if (rd == 0 && rs1 == 0) {
            inInst.fuOpType |= (1u << 1); // keepVl
        } else if (rs1 == 0) {
            inInst.fuOpType |= (1u << 0); // setVlmax
        }
    }
    latchedInst_reg.update(inInst, inFire);
    latchedUopInfo_reg.update(io_in_uopInfo, inFire);

    // Build csBundle[0..MaxUopSize-1] from latchedInst
    const DecodeOutUop& lat = latchedInst_reg.read();
    const RtlUopInfo& uinfo = latchedUopInfo_reg.read();
    uint8_t numOfWB = (uinfo.numOfWB == 0) ? 1u : uinfo.numOfWB;
    uint8_t lmul = (uinfo.lmul == 0) ? 1u : uinfo.lmul;

    uint8_t src1 = (lat.instr >> 15) & 0x1Fu;
    uint8_t src2 = (lat.instr >> 20) & 0x1Fu;
    uint8_t dest = (lat.instr >> 7) & 0x1Fu;
    uint8_t vstartReg = lat.vpu.vstart;

    const bool vecIllegalInst = checkVecExceptionGen(lat);
    std::array<DecodeOutUop, MaxUopSize> csBundle{};
    for (size_t i = 0; i < MaxUopSize; ++i) {
        csBundle[i] = lat;
        csBundle[i].numWB = numOfWB;
        if (vecIllegalInst) {
            csBundle[i].exceptionVec |= (1u << 2);
        }
        csBundle[i].firstUop = false;
        csBundle[i].lastUop = false;
        csBundle[i].vlsInstr = false;
    }
    csBundle[0].firstUop = true;
    csBundle[(numOfWB - 1) & 0x3Fu].lastUop = true;
    csBundle[(numOfWB - 1) & 0x3Fu].blockBackward = (vstartReg != 0);
    csBundle[0].flushPipe = (vstartReg != 0);

    switch (lat.uopSplitType) {
        case SplitType::AMO_CAS_BHWD: {
            uint16_t amocasOp = lat.fuOpType & 0x7Fu;
            csBundle[0].uopIdx = 0;
            csBundle[0].fuOpType = static_cast<uint16_t>((1u << 7) | amocasOp);
            csBundle[0].lsrc[0] = 0;
            csBundle[0].lsrc[1] = src2;
            csBundle[0].rfWen = false;
            csBundle[0].waitForward = true;
            csBundle[0].blockBackward = false;
            csBundle[0].flushPipe = false;

            csBundle[1].uopIdx = 1;
            csBundle[1].fuOpType = amocasOp;
            csBundle[1].lsrc[0] = src1;
            csBundle[1].lsrc[1] = dest;
            csBundle[1].waitForward = false;
            csBundle[1].blockBackward = true;
            break;
        }
        case SplitType::AMO_CAS_Q: {
            constexpr uint16_t amocasQ = 0b1011100u;
            csBundle[0].uopIdx = 0;
            csBundle[0].fuOpType = static_cast<uint16_t>((1u << 7) | amocasQ);
            csBundle[0].lsrc[0] = 0;
            csBundle[0].lsrc[1] = src2;
            csBundle[0].rfWen = false;
            csBundle[0].waitForward = true;
            csBundle[0].blockBackward = false;
            csBundle[0].flushPipe = false;

            csBundle[1].uopIdx = 1;
            csBundle[1].fuOpType = amocasQ;
            csBundle[1].lsrc[0] = src1;
            csBundle[1].lsrc[1] = dest;
            csBundle[1].waitForward = false;
            csBundle[1].blockBackward = false;

            csBundle[2].uopIdx = 2;
            csBundle[2].fuOpType = static_cast<uint16_t>((3u << 7) | amocasQ);
            csBundle[2].lsrc[0] = 0;
            csBundle[2].lsrc[1] = (src2 == 0) ? 0 : static_cast<uint8_t>(src2 + 1);
            csBundle[2].rfWen = false;
            csBundle[2].waitForward = false;
            csBundle[2].blockBackward = false;

            csBundle[3].uopIdx = 3;
            csBundle[3].fuOpType = static_cast<uint16_t>((2u << 7) | amocasQ);
            csBundle[3].lsrc[0] = 0;
            csBundle[3].lsrc[1] = (dest == 0) ? 0 : static_cast<uint8_t>(dest + 1);
            csBundle[3].ldest = (dest == 0) ? 0 : static_cast<uint8_t>(dest + 1);
            csBundle[3].waitForward = false;
            csBundle[3].blockBackward = true;
            break;
        }
        case SplitType::VSET: {
            if (lat.isVset) {
                // 1:1 DecodeUnitComp.scala:260-332 (latchedInst.fuOpType preserved unless I2V)
                bool isVsetvl = ((lat.fuOpType >> 6) & 1u) != 0;
                bool isVsetvli = ((lat.fuOpType >> 7) & 1u) != 0;
                csBundle[0].fuType = FuTypeOH::mask(FuTypeOH::VSETIWI);
                csBundle[0].flushPipe = isVsetvl || (vstartReg != 0);
                csBundle[0].blockBackward = false;
                csBundle[0].rfWen = true;

                csBundle[1].ldest = 0;
                csBundle[1].vecWen = false;
                csBundle[1].vlWen = true;
                csBundle[1].flushPipe = false;
                csBundle[1].blockBackward = isVsetvl || (vstartReg != 0);

                if (isVsetvli && dest == 0 && src1 == 0) {
                    csBundle[0].rfWen = false;
                    csBundle[0].fpWen = false;
                    csBundle[0].vecWen = false;
                    csBundle[0].vlWen = false;
                    csBundle[1].fuType = FuTypeOH::mask(FuTypeOH::VSETFWF);
                    csBundle[1].srcType[0] = RtlSrcType::NO;
                    csBundle[1].srcType[2] = RtlSrcType::NO;
                    csBundle[1].srcType[3] = RtlSrcType::NO;
                    csBundle[1].vlRen = true;
                } else if (isVsetvl && dest == 0 && src1 == 0) {
                    csBundle[0].srcType[0] = RtlSrcType::XP;
                    csBundle[0].srcType[1] = RtlSrcType::NO;
                    csBundle[0].lsrc[0] = src2;
                    csBundle[0].lsrc[1] = 0;
                    csBundle[0].ldest = 32; // VECTOR_TMP_REG_LMUL
                    csBundle[0].fuType = FuTypeOH::mask(FuTypeOH::I2V);
                    csBundle[0].fuOpType = 0b00011u; // Cat(i2Vec=000, e64=11)
                    csBundle[0].rfWen = false;
                    csBundle[0].fpWen = false;
                    csBundle[0].vecWen = true;
                    csBundle[0].vlWen = false;

                    csBundle[1].fuType = FuTypeOH::mask(FuTypeOH::VSETFWF);
                    csBundle[1].srcType[0] = RtlSrcType::NO;
                    csBundle[1].srcType[1] = RtlSrcType::VP;
                    csBundle[1].srcType[2] = RtlSrcType::NO;
                    csBundle[1].srcType[3] = RtlSrcType::NO;
                    csBundle[1].lsrc[1] = 32;
                    csBundle[1].vlRen = true;
                    csBundle[1].vecWen = false;
                    csBundle[1].vlWen = true;
                    csBundle[1].ldest = 0;
                } else if (dest == 0) {
                    csBundle[0].rfWen = false;
                    csBundle[0].fpWen = false;
                    csBundle[0].vecWen = false;
                    csBundle[0].vlWen = false;
                } else if (isVsetvl) {
                    csBundle[0].fuType = FuTypeOH::mask(FuTypeOH::VSETIWF);
                    csBundle[0].ldest = 0;
                    csBundle[0].rfWen = false;
                    csBundle[0].vlWen = true;

                    csBundle[1].fuType = FuTypeOH::mask(FuTypeOH::VSETIWI);
                    csBundle[1].ldest = dest;
                    csBundle[1].rfWen = true;
                    csBundle[1].vlWen = false;
                }
            }
            break;
        }
        case SplitType::VEC_VVV: {
            for (size_t i = 0; i < 8; ++i) {
                csBundle[i].lsrc[0] = static_cast<uint8_t>(src1 + i);
                csBundle[i].lsrc[1] = static_cast<uint8_t>(src2 + i);
                csBundle[i].lsrc[2] = static_cast<uint8_t>(dest + i);
                csBundle[i].ldest = static_cast<uint8_t>(dest + i);
                csBundle[i].uopIdx = static_cast<uint8_t>(i);
            }
            break;
        }
        case SplitType::VEC_VXV: {
            bool isImm = (lat.srcType[0] == RtlSrcType::IMM);
            csBundle[0].srcType[0] = isImm ? RtlSrcType::IMM : RtlSrcType::XP;
            csBundle[0].srcType[1] = RtlSrcType::IMM;
            csBundle[0].srcType[2] = RtlSrcType::IMM;
            csBundle[0].lsrc[1] = 0;
            csBundle[0].ldest = 32;
            csBundle[0].fuType = FuTypeOH::mask(FuTypeOH::I2V);
            csBundle[0].fuOpType = static_cast<uint16_t>(((isImm ? 0b110u : 0b100u) << 2) | (lat.vpu.vsew & 3u));
            csBundle[0].vecWen = true;
            csBundle[0].vpu.isReverse = false;
            for (size_t i = 0; i < 8; ++i) {
                csBundle[i + 1].srcType[0] = RtlSrcType::VP;
                csBundle[i + 1].lsrc[0] = 32;
                csBundle[i + 1].lsrc[1] = static_cast<uint8_t>(src2 + i);
                csBundle[i + 1].lsrc[2] = static_cast<uint8_t>(dest + i);
                csBundle[i + 1].ldest = static_cast<uint8_t>(dest + i);
                csBundle[i + 1].uopIdx = static_cast<uint8_t>(i);
            }
            break;
        }
        case SplitType::VEC_US_LDST: {
            uint8_t mop = (lat.instr >> 26) & 0x3u;
            uint8_t nf = (lat.instr >> 29) & 0x7u;
            bool isUsSegment = (mop == 0u) && (((nf != 0u) && (src2 == 0u)) || (src2 == 0b10000u));
            csBundle[0].srcType[0] = RtlSrcType::XP;
            csBundle[0].srcType[1] = RtlSrcType::IMM;
            csBundle[0].lsrc[1] = 0;
            csBundle[0].ldest = 32;
            csBundle[0].fuType = FuTypeOH::mask(FuTypeOH::I2V);
            csBundle[0].fuOpType = 0b00011u;
            csBundle[0].rfWen = false;
            csBundle[0].fpWen = false;
            csBundle[0].vecWen = true;
            csBundle[0].vlsInstr = true;
            for (size_t i = 0; i < 8; ++i) {
                csBundle[i + 1].srcType[0] = RtlSrcType::VP;
                csBundle[i + 1].lsrc[0] = 32;
                csBundle[i + 1].lsrc[2] = static_cast<uint8_t>(dest + i);
                csBundle[i + 1].ldest = static_cast<uint8_t>(dest + i);
                csBundle[i + 1].uopIdx = static_cast<uint8_t>(i);
                csBundle[i + 1].vlsInstr = true;
            }
            csBundle[0].waitForward = isUsSegment;
            csBundle[(numOfWB - 1) & 0x3Fu].blockBackward = isUsSegment;
            break;
        }
        default:
            (void)lmul;
            break;
    }

    for (size_t i = 0; i < 8; ++i) {
        csBundle[i].vpu.isDependOldVd =
            lat.vpu.isDependOldVd || ((csBundle[i].ldest == dest) && (vstartReg != 0));
    }
    csBundle[(numOfWB - 1) & 0x3Fu].flushPipe = lat.flushPipe;
    for (size_t k = 0; k < MaxUopSize; ++k) {
        csBundle[k].vpu.vuopIdx = csBundle[k].uopIdx;
        csBundle[k].vpu.lastUop = csBundle[k].lastUop;
    }

    uint8_t complexNum = (uopRes > readyCounter) ? readyCounter : uopRes;
    io_complexNum = (state == S_ACTIVE) ? complexNum : 0u;
    for (size_t i = 0; i < RenameWidth; ++i) {
        io_out_valid[i] = (io_complexNum > i);
        size_t idx = static_cast<size_t>(count) * RenameWidth + i;
        io_out_bits[i] = (idx < MaxUopSize) ? csBundle[idx] : csBundle[0];
    }

    // FSM next state
    State stateNext = state;
    uint8_t uopResNext = uopRes;
    uint8_t countNext = count;
    if (state == S_IDLE) {
        if (io_in_valid) {
            stateNext = S_ACTIVE;
            uopResNext = io_in_uopInfo.numOfWB;
            countNext = 0;
        }
    } else {
        if (thisAllOut) {
            if (io_in_valid) {
                stateNext = S_ACTIVE;
                uopResNext = io_in_uopInfo.numOfWB;
            } else {
                stateNext = S_IDLE;
                uopResNext = 0;
            }
            countNext = 0;
        } else {
            stateNext = S_ACTIVE;
            uopResNext = static_cast<uint8_t>(uopRes - readyCounter);
            countNext = static_cast<uint8_t>(count + (io_out_ready[0] ? 1u : 0u));
        }
    }

    state_reg.write(io_redirect ? S_IDLE : stateNext);
    uopRes_reg.write(io_redirect ? 0u : uopResNext);
    count_reg.write(io_redirect ? 0u : countNext);
}

void DecodeUnitComp::posedge() {
    state_reg.posedge();
    uopRes_reg.posedge();
    count_reg.posedge();
    latchedInst_reg.posedge();
    latchedUopInfo_reg.posedge();
}

// =========================================================================
// Decode::decodeOneRtl (1:1 Chisel DecodeUnit + UopInfoGen)
// =========================================================================

void Decode::decodeOneRtl(const DecodeInUop& in,
                          const CustomCSRCtrl& csrCtrl,
                          const CSRToDecode& fromCSR,
                          uint8_t vstart,
                          DecodeOutUop& d,
                          bool& isComplex,
                          RtlUopInfo& uopInfo) {
    d = DecodeOutUop{};
    d.foldpc = in.foldpc & 0x3FFu;
    d.exceptionVec = in.exceptionVec;
    d.satpFlushFirstFetchFault = in.satpFlushFirstFetchFault;
    d.isFetchMalAddr = in.isFetchMalAddr;
    d.trigger = in.trigger;
    d.isRVC = in.isRVC;
    d.fixedTaken = in.fixedTaken;
    d.predTaken = in.predTaken;
    d.crossPageIPFFix = in.crossPageIPFFix;
    d.ftqPtr = in.ftqPtr;
    d.ftqOffset = in.ftqOffset & 0x1Fu;
    d.isLastInFtqEntry = in.isLastInFtqEntry;
    d.instr = in.instr;
    d.pc = in.pc;

    const uint32_t instr = in.instr;
    const uint8_t opcode = instr & 0x7Fu;
    const uint8_t opcode5 = (instr >> 2) & 0x1Fu;
    const uint8_t rd = (instr >> 7) & 0x1Fu;
    const uint8_t funct3 = (instr >> 12) & 0x7u;
    const uint8_t rs1 = (instr >> 15) & 0x1Fu;
    const uint8_t rs2 = (instr >> 20) & 0x1Fu;
    const uint8_t fs3 = (instr >> 27) & 0x1Fu;
    const uint16_t csrIdx = (instr >> 20) & 0xFFFu;
    const uint8_t nf = (instr >> 29) & 0x7u;
    const uint8_t mop = (instr >> 26) & 0x3u;
    const uint8_t vm = (instr >> 25) & 0x1u;

    d.srcType = {0, 0, 0, 0, 0};
    uint64_t preFuType = 0;
    uint16_t preFuOpType = 0;
    d.rfWen = false;
    d.fpWen = false;
    d.vecWen = false;
    d.v0Wen = false;
    d.vlWen = false;
    d.waitForward = false;
    d.blockBackward = false;
    d.flushPipe = false;
    d.canRobCompress = false;
    d.uopSplitType = SplitType::SCA_SIM;
    d.selImm = RtlSelImm::INVALID_INSTR;

    for (const auto& row : kDecodeTable) {
        if ((instr & row.mask) == row.match) {
            d.srcType[0] = row.s0;
            d.srcType[1] = row.s1;
            d.srcType[2] = row.s2;
            preFuType = (row.fuId < 63u) ? FuTypeOH::mask(row.fuId) : 0ULL;
            preFuOpType = row.fuOp;
            d.selImm = row.selImm;
            d.uopSplitType = row.split;
            d.rfWen = (row.flags & DF_XWEN) != 0;
            d.fpWen = (row.flags & DF_FWEN) != 0;
            d.vecWen = (row.flags & DF_VWEN) != 0;
            d.waitForward = (row.flags & DF_NOSPEC) != 0;
            d.blockBackward = (row.flags & DF_BLOCKBACK) != 0;
            d.flushPipe = (row.flags & DF_FLUSHPIPE) != 0;
            d.canRobCompress = (row.flags & DF_COMPRESS) != 0;
            break;
        }
    }

    d.uopIdx = 0;
    d.firstUop = true;
    d.lastUop = true;

    const bool isZimop = ((instr & 0xB3C0707Fu) == 0x81C04073u) ||
                         ((instr & 0xB200707Fu) == 0x82004073u);
    const bool isMv = ((instr & 0xFFF0707Fu) == 0x00000013u);
    d.isMove = (isMv || isZimop) && (rd != 0) && !csrCtrl.singlestep;

    const bool isFMA = ((opcode & 0x73u) == 0x43u);
    d.lsrc[0] = rs1;
    d.lsrc[1] = rs2;
    d.lsrc[2] = isFMA ? fs3 : rd;
    d.lsrc[3] = 0;
    d.ldest = rd;

    const bool isCsr = (opcode5 == 0b11100u) && ((funct3 & 0x3u) != 0);
    const bool isCsrr = isCsr && ((funct3 & 0x2u) != 0) && (rs1 == 0);
    const bool isCsrrVlenb = isCsrr && (csrIdx == 0xC22u);
    const bool isCsrrVl = isCsrr && (csrIdx == 0xC20u);

    const bool isSoftPrefetch = (opcode == 0b0010011u) && (funct3 == 0b110u) && (rd == 0);
    const bool isPreW = isSoftPrefetch && (rs2 == 3u);
    const bool isPreR = isSoftPrefetch && (rs2 == 1u);
    const bool isPreI = isSoftPrefetch && (rs2 == 0u);
    const bool isFLI = (((instr >> 27) & 0x1Fu) == 0b11110u) && (rs2 == 1u) &&
                       (funct3 == 0u) && (opcode5 == 0b10100u);

    d.srcType[3] = (vm == 0) ? RtlSrcType::VP : RtlSrcType::NO;
    d.vlRen = true;

    // DecodeUnit.scala:1182-1211 Wire last-connects onto decodedInst BEFORE commitType/exceptionII/numWB
    if (isCsrrVl) {
        d.srcType[0] = RtlSrcType::NO;
        d.srcType[1] = RtlSrcType::NO;
        d.srcType[2] = RtlSrcType::NO;
        d.srcType[3] = RtlSrcType::NO;
        d.vlRen = true;
        d.waitForward = false;
        d.blockBackward = false;
    } else if (isCsrrVlenb) {
        d.srcType[0] = RtlSrcType::XP;
        d.srcType[1] = RtlSrcType::IMM;
        d.srcType[2] = RtlSrcType::NO;
        d.srcType[3] = RtlSrcType::NO;
        d.vlRen = false;
        d.selImm = RtlSelImm::IMM_I;
        d.waitForward = false;
        d.blockBackward = false;
        d.canRobCompress = true;
    } else if (isPreW || isPreR || isPreI) {
        d.selImm = RtlSelImm::IMM_S;
        preFuType = FuTypeOH::mask(FuTypeOH::LDU);
        d.canRobCompress = false;
    } else if (isZimop) {
        d.srcType[0] = RtlSrcType::XP;
        d.srcType[1] = RtlSrcType::IMM;
        d.lsrc[0] = 0;
    }

    const bool numWBIs2 = FuTypeOH::isStore(preFuType) ||
                          (FuTypeOH::isJump(preFuType) && (rd != 0));
    d.numWB = numWBIs2 ? 2u : 1u;

    const bool isCboZero  = (instr & 0xFFF07FFFu) == 0x0040200Fu;
    const bool isCboClean = (instr & 0xFFF07FFFu) == 0x0010200Fu;
    const bool isCboFlush = (instr & 0xFFF07FFFu) == 0x0020200Fu;
    const bool isCboInval = (instr & 0xFFF07FFFu) == 0x0000200Fu;

    const bool isAes64ks1iIllegal = FuTypeOH::has(preFuType, FuTypeOH::BKU) &&
                                    (preFuOpType == 0x25u) && (((instr >> 20) & 0xFu) > 0xAu);
    const bool isAmocasQ = FuTypeOH::isAMO(preFuType) && (preFuOpType == 0b1011100u);
    const bool isAmocasQIllegal = isAmocasQ && (((rd & 1u) != 0) || ((rs2 & 1u) != 0));

    // RiscvInst.scala:82-96 exact 5-bit opcode + WIDTH[2]/0 predicates
    const bool isVecArith = (opcode5 == 0b10101u);
    const bool isVecLoad  = (opcode5 == 0b00001u) && (funct3 == 0u || (funct3 & 0x4u) != 0u);
    const bool isVecStore = (opcode5 == 0b01001u) && (funct3 == 0u || (funct3 & 0x4u) != 0u);
    const bool isVls = isVecLoad || isVecStore;

    d.wfflags = decode_tables::matchAny(instr, decode_tables::kWfflagsTable);
    const bool scalaNeedFrm =
        decode_tables::matchAny(instr, decode_tables::kScalaNeedFrmTable) ||
        FuTypeOH::has(preFuType, FuTypeOH::I2F) ||
        FuTypeOH::has(preFuType, FuTypeOH::FMAC) ||
        FuTypeOH::has(preFuType, FuTypeOH::FDIVSQRT);
    const bool vectorNeedFrm =
        decode_tables::matchAny(instr, decode_tables::kVectorNeedFrmTable) ||
        FuTypeOH::has(preFuType, FuTypeOH::VFALU) ||
        FuTypeOH::has(preFuType, FuTypeOH::VFMA) ||
        FuTypeOH::has(preFuType, FuTypeOH::VFDIV) ||
        FuTypeOH::has(preFuType, FuTypeOH::VFCVT);

    const bool isHlsvLd = FuTypeOH::has(preFuType, FuTypeOH::LDU) && ((preFuOpType & 0x1B0u) == 0x010u);
    const bool isHlsvSt = FuTypeOH::has(preFuType, FuTypeOH::STU) && ((preFuOpType & 0x1B0u) == 0x010u);
    const bool isFpLdSt = (FuTypeOH::has(preFuType, FuTypeOH::LDU) || FuTypeOH::has(preFuType, FuTypeOH::STU)) &&
                          (preFuOpType >= 1u && preFuOpType <= 3u) && ((instr & 0x4u) != 0u);
    const bool isOPFVF = (opcode == 0x57u) && (funct3 == 5u);
    const bool isOPFVV = (opcode == 0x57u) && (funct3 == 1u);
    const bool isFpOrF2v = FuTypeOH::isFArith(preFuType) ||
                           FuTypeOH::has(preFuType, FuTypeOH::I2F) ||
                           FuTypeOH::has(preFuType, FuTypeOH::I2V) ||
                           FuTypeOH::has(preFuType, FuTypeOH::F2V);

    const bool exceptionII =
        (d.selImm == RtlSelImm::INVALID_INSTR) ||
        (fromCSR.illegalInst_sfenceVMA && FuTypeOH::isFence(preFuType) && preFuOpType == 0x11u) ||
        (fromCSR.illegalInst_sfencePart && FuTypeOH::isFence(preFuType) && preFuOpType == 0x00u) ||
        (fromCSR.illegalInst_hfenceGVMA && FuTypeOH::isFence(preFuType) && preFuOpType == 0x14u) ||
        (fromCSR.illegalInst_hfenceVVMA && FuTypeOH::isFence(preFuType) && preFuOpType == 0x13u) ||
        (fromCSR.illegalInst_hlsv && (isHlsvLd || isHlsvSt)) ||
        (fromCSR.illegalInst_fsIsOff && (isFpOrF2v || isFpLdSt || isOPFVF || isOPFVV)) ||
        (fromCSR.illegalInst_vsIsOff && (FuTypeOH::isVall(preFuType) || isCsrrVl || isCsrrVlenb)) ||
        (fromCSR.illegalInst_wfi && FuTypeOH::isCsr(preFuType) && ((preFuOpType & 0x22u) == 0x20u)) ||
        (fromCSR.illegalInst_wrs_nto && FuTypeOH::isCsr(preFuType) && ((preFuOpType & 0x23u) == 0x22u)) ||
        (scalaNeedFrm && (funct3 == 5u || funct3 == 6u || (funct3 == 7u && fromCSR.illegalInst_frm))) ||
        (vectorNeedFrm && fromCSR.illegalInst_frm) ||
        (fromCSR.illegalInst_cboZ && isCboZero) ||
        (fromCSR.illegalInst_cboCF && (isCboClean || isCboFlush)) ||
        (fromCSR.illegalInst_cboI && isCboInval) ||
        isAes64ks1iIllegal ||
        isAmocasQIllegal;

    const bool exceptionVI =
        (fromCSR.virtualInst_sfenceVMA && FuTypeOH::isFence(preFuType) && preFuOpType == 0x11u) ||
        (fromCSR.virtualInst_sfencePart && FuTypeOH::isFence(preFuType) && preFuOpType == 0x00u) ||
        (fromCSR.virtualInst_hfence && FuTypeOH::isFence(preFuType) && (preFuOpType == 0x14u || preFuOpType == 0x13u)) ||
        (fromCSR.virtualInst_hlsv && (isHlsvLd || isHlsvSt)) ||
        (fromCSR.virtualInst_wfi && FuTypeOH::isCsr(preFuType) && ((preFuOpType & 0x22u) == 0x20u)) ||
        (fromCSR.virtualInst_wrs_nto && FuTypeOH::isCsr(preFuType) && ((preFuOpType & 0x23u) == 0x22u)) ||
        (fromCSR.virtualInst_cboZ && isCboZero) ||
        (fromCSR.virtualInst_cboCF && (isCboClean || isCboFlush)) ||
        (fromCSR.virtualInst_cboI && isCboInval);

    if (exceptionII || ((in.exceptionVec >> 2) & 1u)) d.exceptionVec |= (1u << 2);
    if (exceptionVI) d.exceptionVec |= (1u << 22);
    if (RtlTriggerAction::isExp(in.trigger)) d.exceptionVec |= (1u << 3);
    else d.exceptionVec &= ~(1u << 3);

    const bool isLs = FuTypeOH::isLoadStore(preFuType);
    const bool isStore = FuTypeOH::isStore(preFuType);
    const bool isAMO = FuTypeOH::isAMO(preFuType);
    const bool isVStore = FuTypeOH::isVStore(preFuType);
    const bool isVload = FuTypeOH::isVLoad(preFuType);
    d.commitType = static_cast<uint8_t>(((isLs || isVls) ? 2u : 0u) |
                                        (((isStore && !isAMO) || isVStore) ? 1u : 0u));
    d.isVset = FuTypeOH::isVset(preFuType);

    d.vpu = RtlVPUCtrl{};
    d.vpu.vill = in.vtype.illegal;
    d.vpu.vma = in.vtype.vma;
    d.vpu.vta = in.vtype.vta;
    d.vpu.vsew = in.vtype.vsew;
    d.vpu.vlmul = in.vtype.vlmul;
    d.vpu.vm = (vm != 0);
    d.vpu.nf = nf;
    d.vpu.veew = funct3 & 0x3u;
    d.vpu.vstart = vstart;
    d.vpu.specVill = in.specvtype.illegal;
    d.vpu.specVma = in.specvtype.vma;
    d.vpu.specVta = in.specvtype.vta;
    d.vpu.specVsew = in.specvtype.vsew;
    d.vpu.specVlmul = in.specvtype.vlmul;

    d.vpu.isReverse = decode_tables::matchAny(instr, decode_tables::kIsReverseTable);
    d.vpu.isExt = decode_tables::matchAny(instr, decode_tables::kIsExtTable);
    d.vpu.isNarrow = decode_tables::matchAny(instr, decode_tables::kIsNarrowTable);
    d.vpu.isDstMask = decode_tables::matchAny(instr, decode_tables::kIsDstMaskTable);
    d.vpu.isOpMask = decode_tables::matchAny(instr, decode_tables::kIsOpMaskTable);

    const bool isVlx = isVload && (preFuOpType == 0xE0u || preFuOpType == 0xA0u);
    const bool isVle = isVload && (preFuOpType == 0x80u || preFuOpType == 0x90u || preFuOpType == 0xC0u);
    const bool isVlm = isVload && (preFuOpType == 0x8Bu);
    const bool isFof = isVload && (preFuOpType == 0x90u);
    const bool isFmaNeedVd = FuTypeOH::has(preFuType, FuTypeOH::VFMA) && ((preFuOpType & 0xFu) != 0u);
    const bool isWritePartVdSplit = (d.uopSplitType == 0x24u) ||
                                    (d.uopSplitType == SplitType::VEC_0XV) ||
                                    (d.uopSplitType == 0x2Cu);
    const bool posEmulFrac = (static_cast<uint8_t>(d.vpu.vlmul + d.vpu.veew) < d.vpu.vsew);
    const uint8_t negLmul = static_cast<uint8_t>((~d.vpu.vlmul & 0x4u) | (d.vpu.vlmul & 0x3u));
    const bool negEmulFrac = (static_cast<uint8_t>(negLmul + d.vpu.veew) < static_cast<uint8_t>(3u + d.vpu.vsew));
    const bool emulIsFrac = ((d.vpu.vlmul & 0x4u) != 0) ? negEmulFrac : posEmulFrac;

    d.vpu.isDependOldVd = FuTypeOH::has(preFuType, FuTypeOH::VPPU) ||
                          decode_tables::matchAny(instr, decode_tables::kIsDependOldVdExtraTable) ||
                          isFmaNeedVd ||
                          isVStore ||
                          (d.vpu.isDstMask && !d.vpu.isOpMask) ||
                          d.vpu.isNarrow ||
                          isVlx ||
                          isFof;
    d.vpu.isWritePartVd = isWritePartVdSplit || isVlm || (isVle && emulIsFrac);
    d.vpu.isVleff = isFof && (nf == 0u);
    d.vlsInstr = isVls;

    if (decode_tables::matchAny(instr, decode_tables::kScalarSew32Table)) {
        d.fpu.fmt = 2u;
    } else if (decode_tables::matchAny(instr, decode_tables::kScalarSew16Table)) {
        d.fpu.fmt = 1u;
    } else {
        d.fpu.fmt = 3u;
    }
    d.fpu.wflags = d.wfflags;
    d.fpu.rm = funct3;

    // 1:1 UopInfoGen matching UopInfoGen.scala / UopInfoGen.sv
    const bool isAmoCas = (opcode5 == 0b01011u) && (((instr >> 27) & 0x1Fu) == 0b00101u);
    const bool isVlsr = (preFuOpType == 0x88u) || (preFuOpType == 0x108u);
    const bool isVlsm = (preFuOpType == 0x8Bu) || (preFuOpType == 0x10Bu);
    const uint8_t vlmul = d.vpu.vlmul & 0x7u;
    const uint8_t vsew = d.vpu.vsew & 0x7u;
    const uint8_t vmvn = (instr >> 15) & 0x7u;
    const uint8_t lmul = (vlmul == 3u) ? 8u : (vlmul == 2u) ? 4u : (vlmul == 1u) ? 2u : 1u;
    const uint8_t simpleLmul = (vlmul == 3u) ? 3u : (vlmul == 2u) ? 2u : (vlmul == 1u) ? 1u : 0u;
    const uint8_t vemul = static_cast<uint8_t>((((d.vpu.veew + ((vlmul + 1u) & 0x7u)) & 0x7u) + (0x8u | ((~vsew) & 0x7u))) & 0xFu);
    const uint8_t simpleEmul = (vemul >= 1u && vemul <= 3u) ? vemul : 0u;
    const uint8_t rawStrided = static_cast<uint8_t>((1u << simpleEmul) * (nf + 1u));
    const uint8_t stridedOut = (rawStrided <= 8u) ? rawStrided : 0u;

    const uint8_t emulVal = static_cast<uint8_t>(1u << simpleEmul);
    const uint8_t lmulVal = static_cast<uint8_t>(1u << simpleLmul);
    uint8_t indexedOut = 0u;
    if (nf == 0u) {
        indexedOut = (lmulVal <= 8u) ? ((emulVal > lmulVal) ? emulVal : lmulVal) : 0u;
    } else {
        const uint8_t prod = static_cast<uint8_t>(lmulVal * (nf + 1u));
        indexedOut = (prod <= 8u) ? ((prod > emulVal) ? prod : emulVal) : 0u;
    }

    const uint8_t numRg = (vlmul == 3u) ? 64u : (vlmul == 2u) ? 16u : (vlmul == 1u) ? 4u : 1u;
    const uint8_t foldLast = (vsew == 3u) ? 7u : (vsew == 2u) ? 6u : (vsew == 1u) ? 5u : 0u;
    const uint8_t foldTime = static_cast<uint8_t>((((vlmul & 4u) ? vlmul : 0u) - foldLast) & 0x7u);
    const uint8_t vfredSum = static_cast<uint8_t>((lmul + foldTime) & 0xFu);
    const uint8_t numVFRED = vfredSum ? vfredSum : 1u;
    const uint8_t uvlMax = (vsew == 3u) ? 2u : (vsew == 2u) ? 4u : (vsew == 1u) ? 8u : 1u;
    const uint8_t vlMax = (vlmul & 4u)
        ? static_cast<uint8_t>(uvlMax >> ((0u - (vlmul & 3u)) & 3u))
        : static_cast<uint8_t>((uvlMax << (vlmul & 3u)) & 0x7Fu);
    const uint8_t numVFREDOSUM = vlMax ? vlMax : 1u;
    const uint8_t numVslideP1 = static_cast<uint8_t>(((vlmul == 3u) ? 36u : (vlmul == 2u) ? 10u : (((vlmul == 1u) ? 2u : 0u) | 1u)) + 1u);
    const uint8_t numWX = (vlmul == 2u) ? 9u : (vlmul == 1u) ? 5u : static_cast<uint8_t>(2u | (vlmul == 0u ? 1u : 0u));
    const uint8_t numWV = (vlmul == 2u) ? 8u : (vlmul == 1u) ? 4u : (vlmul == 0u) ? 2u : 1u;

    uint8_t wbCnt = 1u;
    switch (d.uopSplitType & 0x3Fu) {
        case 0x04: wbCnt = static_cast<uint8_t>(vmvn + 1u); break;
        case 0x11: case 0x14: case 0x35: wbCnt = 2u; break;
        case 0x37: wbCnt = 4u; break;
        case 0x12: case 0x1B: case 0x1C: case 0x1D: case 0x1E: case 0x24: case 0x29: wbCnt = lmul; break;
        case 0x13: case 0x1F: case 0x20: case 0x21: case 0x38: case 0x3B: wbCnt = static_cast<uint8_t>(lmul + 1u); break;
        case 0x15: case 0x16: case 0x19: wbCnt = numWV; break;
        case 0x17: case 0x18: case 0x1A: case 0x39: case 0x3A: wbCnt = numWX; break;
        case 0x22: case 0x23: case 0x2C: wbCnt = static_cast<uint8_t>(lmul << 1); break;
        case 0x25: case 0x27: wbCnt = numVslideP1; break;
        case 0x2A: wbCnt = static_cast<uint8_t>(((lmul << 1) - 1u) & 0x1Fu); break;
        case 0x2D: wbCnt = numRg; break;
        case 0x2E: wbCnt = static_cast<uint8_t>((numRg + 1u) & 0x7Fu); break;
        case 0x2F: wbCnt = (vsew == 0u && vlmul != 3u) ? static_cast<uint8_t>((numRg << 1) & 0x7Fu) : numRg; break;
        case 0x30: wbCnt = (vlmul == 3u) ? 43u : (vlmul == 2u) ? 13u : (vlmul == 1u) ? 4u : 1u; break;
        case 0x31: wbCnt = isVlsr ? static_cast<uint8_t>(nf + 2u) : (isVlsm ? 2u : static_cast<uint8_t>(stridedOut + 1u)); break;
        case 0x32: case 0x34: wbCnt = static_cast<uint8_t>(stridedOut + 2u); break;
        case 0x33: wbCnt = static_cast<uint8_t>((indexedOut + 1u) & 0x7Fu); break;
        case 0x3C: wbCnt = numVFRED; break;
        case 0x3D: wbCnt = numVFREDOSUM; break;
        default: wbCnt = 1u; break;
    }
    isComplex = isVecArith || isVls || isAmoCas;
    uopInfo.numOfWB = wbCnt;
    uopInfo.lmul = lmul;

    // DecodeUnit.scala:1214-1240 io.deq.decodedInst overrides
    d.rfWen = (d.ldest != 0) && d.rfWen;

    if (isCsrrVl) {
        d.fuType = FuTypeOH::mask(FuTypeOH::VSETFWF);
    } else if (isCsrrVlenb) {
        d.fuType = FuTypeOH::mask(FuTypeOH::ALU);
    } else if (FuTypeOH::has(preFuType, FuTypeOH::VSTU) && nf != 0 && ((mop == 0 && rs2 != 0b01000u) || mop != 0)) {
        d.fuType = FuTypeOH::mask(FuTypeOH::VSEGSTU);
    } else if (FuTypeOH::has(preFuType, FuTypeOH::VLDU) && nf != 0 && ((mop == 0 && rs2 != 0b01000u) || mop != 0)) {
        d.fuType = FuTypeOH::mask(FuTypeOH::VSEGLDU);
    } else {
        d.fuType = preFuType;
    }

    if (isCsrrVlenb) {
        d.imm = 16u;
    } else if (isZimop) {
        d.imm = 0u;
    } else {
        d.imm = extractMinImm(instr, d.selImm);
    }

    if (isCsrrVl) {
        d.fuOpType = 0x16u;
    } else if (isCsrrVlenb) {
        d.fuOpType = 0x22u;
    } else if (isFLI) {
        d.fuOpType = static_cast<uint16_t>((1u << 7) | (((instr >> 25) & 0x3u) << 5) | rs1);
    } else if (isPreW || isPreR || isPreI) {
        d.fuOpType = isPreW ? 0xAu : (isPreR ? 0x9u : 0x8u);
    } else if (isCboInval && fromCSR.special_cboI2F) {
        d.fuOpType = 0xDu;
    } else {
        d.fuOpType = preFuOpType;
    }
}

// =========================================================================
// Decode (1:1 DecodeStage + legacy compatibility methods)
// =========================================================================

Decode::Decode() {
    reset(true);
}

void Decode::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        for (auto& uop : decoded_uops) {
            uop = MicroOp{};
        }
        decoderComp.reset();
        trapInstValid_reg.reset();
        trapInstBits_reg.reset();
        recoveryFlag_reg.reset();

        io_redirect = Valid<RtlRedirect>{};
        io_canAccept = true;
        io_in_valid.fill(false);
        io_in_ready.fill(false);
        io_in_bits.fill(DecodeInUop{});
        io_out_valid.fill(false);
        io_out_ready.fill(false);
        io_out_bits.fill(DecodeOutUop{});
        for (size_t i = 0; i < RenameWidth; ++i) {
            io_intRat[i] = {RatReadPort{}, RatReadPort{}};
            io_fpRat[i] = {RatReadPort{}, RatReadPort{}, RatReadPort{}};
            io_vecRat[i] = {RatReadPort{}, RatReadPort{}, RatReadPort{}};
            io_v0Rat[i] = RatReadPort{};
            io_vlRat[i] = RatReadPort{};
        }
        io_csrCtrl = CustomCSRCtrl{};
        io_fromCSR = CSRToDecode{};
        io_fusion.fill(false);
        io_backendCanAccept = true;
        io_fromRob_isResumeVType = false;
        io_vstart = 0;
        io_toCSR_trapInstInfo = Valid<TrapInstInfo>{};
    }
}

void Decode::evalComb() {
    uint8_t readyCounter = io_out_ready[0] ? static_cast<uint8_t>(RenameWidth) : 0u;

    std::array<DecodeOutUop, DecodeWidth> simpleDecodedInst{};
    std::array<bool, DecodeWidth> rawComplex{};
    std::array<RtlUopInfo, DecodeWidth> uopInfos{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        decodeOneRtl(io_in_bits[i], io_csrCtrl, io_fromCSR, io_vstart,
                     simpleDecodedInst[i], rawComplex[i], uopInfos[i]);
    }

    std::array<bool, DecodeWidth> isComplexVec{};
    std::array<bool, DecodeWidth> isSimpleVec{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        isComplexVec[i] = io_in_valid[i] && rawComplex[i];
        isSimpleVec[i] = io_in_valid[i] && !rawComplex[i];
    }

    // First evaluate current complexNum from decoderComp's current state + io_out_ready
    uint8_t curCompState = decoderComp.state_reg.read();
    uint8_t curUopRes = decoderComp.uopRes_reg.read();
    uint8_t curCompNum = (curCompState == DecodeUnitComp::S_ACTIVE)
        ? ((curUopRes > readyCounter) ? readyCounter : curUopRes)
        : 0u;

    bool complexValid = false;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (isComplexVec[i] && (i + curCompNum) <= readyCounter) {
            complexValid = true;
        }
    }

    DecodeOutUop complexInst{};
    RtlUopInfo complexUopInfo{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (isComplexVec[i]) {
            complexInst = simpleDecodedInst[i];
            complexUopInfo = uopInfos[i];
            break;
        }
    }

    decoderComp.io_redirect = io_redirect.valid;
    decoderComp.io_csrCtrl = io_csrCtrl;
    decoderComp.io_in_valid = complexValid && !io_fromRob_isResumeVType;
    decoderComp.io_in_simpleDecodedInst = complexInst;
    decoderComp.io_in_uopInfo = complexUopInfo;
    decoderComp.io_out_ready = io_out_ready;
    decoderComp.evalComb();

    uint8_t complexNum = decoderComp.io_complexNum;

    std::array<bool, DecodeWidth> simplePrefixVec{};
    bool allSimpleSoFar = true;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        allSimpleSoFar = allSimpleSoFar && isSimpleVec[i];
        simplePrefixVec[i] = allSimpleSoFar;
    }

    std::array<bool, DecodeWidth> firstComplexOH{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (isComplexVec[i]) {
            firstComplexOH[i] = true;
            break;
        }
    }

    io_canAccept = !io_redirect.valid &&
                   (io_out_ready[0] || decoderComp.io_in_ready) &&
                   !io_fromRob_isResumeVType;

    for (size_t i = 0; i < DecodeWidth; ++i) {
        bool rdy = !io_redirect.valid &&
                   (((simplePrefixVec[i] && (i + complexNum) < readyCounter) ||
                     (firstComplexOH[i] && (i + complexNum) <= readyCounter && decoderComp.io_in_ready)) ||
                    !io_in_valid[0]) &&
                   !io_fromRob_isResumeVType;
        io_in_ready[i] = rdy;
    }

    for (size_t i = 0; i < DecodeWidth; ++i) {
        DecodeOutUop fin{};
        bool finValid = false;
        if (complexNum > i) {
            fin = decoderComp.io_out_bits[i];
            finValid = decoderComp.io_out_valid[i];
        } else {
            size_t sidx = (i - complexNum) & (DecodeWidth - 1);
            fin = simpleDecodedInst[sidx];
            finValid = simplePrefixVec[sidx];
        }

        io_out_valid[i] = finValid && !io_fromRob_isResumeVType;
        DecodeOutUop out = fin;
        if (fin.vpu.isReverse) {
            out.lsrc[0] = fin.lsrc[1];
            out.lsrc[1] = fin.lsrc[0];
            out.srcType[0] = fin.srcType[1];
            out.srcType[1] = fin.srcType[0];
        }
        out.v0Wen = (fin.vecWen && fin.ldest == 0) || fin.v0Wen;
        out.vecWen = fin.vecWen && (fin.ldest != 0);

        bool srcHasV0 = false;
        for (size_t s = 0; s < 4; ++s) {
            // Note: DecodeStage.scala:252 checks finalDecodedInst (fin) before swap, which has same set {0..3}
            if (RtlSrcType::isVp(fin.srcType[s]) && fin.lsrc[s] == 0) {
                srcHasV0 = true;
            }
        }
        if (srcHasV0) {
            out.srcType[3] = RtlSrcType::V0;
        }
        io_out_bits[i] = out;

        // RAT read ports
        bool hold = !io_out_ready[i];
        io_intRat[i][0].addr = out.lsrc[0] & 0x1Fu;
        io_intRat[i][1].addr = out.lsrc[1] & 0x1Fu;
        io_intRat[i][0].hold = hold;
        io_intRat[i][1].hold = hold;

        io_fpRat[i][0].addr = out.lsrc[0] & 0x3Fu;
        io_fpRat[i][1].addr = out.lsrc[1] & 0x3Fu;
        io_fpRat[i][2].addr = out.lsrc[2] & 0x3Fu;
        io_fpRat[i][0].hold = hold;
        io_fpRat[i][1].hold = hold;
        io_fpRat[i][2].hold = hold;

        io_vecRat[i][0].addr = out.lsrc[0] & 0x3Fu;
        io_vecRat[i][1].addr = out.lsrc[1] & 0x3Fu;
        io_vecRat[i][2].addr = out.lsrc[2] & 0x3Fu;
        io_vecRat[i][0].hold = hold;
        io_vecRat[i][1].hold = hold;
        io_vecRat[i][2].hold = hold;

        io_v0Rat[i].addr = 0;
        io_v0Rat[i].hold = hold;
        io_vlRat[i].addr = 0;
        io_vlRat[i].hold = hold;
    }

    // TrapInstInfo to CSR
    bool hasIllegal = false;
    TrapInstInfo illegalInfo{};
    for (size_t i = 0; i < DecodeWidth; ++i) {
        bool ill = io_out_valid[i] && io_out_ready[i] &&
                   (((io_out_bits[i].exceptionVec >> 2) & 1u) != 0 ||
                    ((io_out_bits[i].exceptionVec >> 22) & 1u) != 0);
        if (ill && !hasIllegal) {
            hasIllegal = true;
            illegalInfo.instr = io_out_bits[i].instr;
            illegalInfo.ftqPtr = io_out_bits[i].ftqPtr;
            illegalInfo.ftqOffset = io_out_bits[i].ftqOffset;
        }
    }
    io_toCSR_trapInstInfo.valid = trapInstValid_reg.read();
    io_toCSR_trapInstInfo.bits = trapInstBits_reg.read();
    trapInstValid_reg.write(hasIllegal && !io_redirect.valid);
    trapInstBits_reg.write(illegalInfo);

    bool anyInFire = false;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (io_in_valid[i] && io_in_ready[i]) anyInFire = true;
    }
    if (io_redirect.valid) {
        recoveryFlag_reg.write(true);
    } else if (anyInFire) {
        recoveryFlag_reg.write(false);
    } else {
        recoveryFlag_reg.write(recoveryFlag_reg.read());
    }
}

void Decode::posedge() {
    if (in_reset) return;
    decoderComp.posedge();
    trapInstValid_reg.posedge();
    trapInstBits_reg.posedge();
    recoveryFlag_reg.posedge();
}

// =========================================================================
// Legacy Standalone Helper API (preserved for backend/*, mem/*, test_kmhv3_pipeline)
// =========================================================================

Decode::MicroOp Decode::decodeInst(const IBuffer::Instruction& inst) {
    MicroOp uop{};
    uop.pc = inst.pc;
    uop.raw_inst = inst.raw_inst;
    uop.is_rvc = inst.is_rvc;
    uop.ftq_idx = inst.ftq_idx;
    uop.valid = inst.valid;

    uint32_t raw = inst.raw_inst;
    uint32_t opcode = raw & 0x7F;
    uint32_t rd = (raw >> 7) & 0x1F;
    uint32_t rs1 = (raw >> 15) & 0x1F;
    uint32_t rs2 = (raw >> 20) & 0x1F;

    uop.ldest = static_cast<uint8_t>(rd);
    uop.lsrc1 = static_cast<uint8_t>(rs1);
    uop.lsrc2 = static_cast<uint8_t>(rs2);

    switch (opcode) {
        case 0x33:
        case 0x3B:
            uop.fu_type = FuType::ALU;
            uop.rf_wen = (rd != 0);
            break;
        case 0x13:
        case 0x1B:
            uop.fu_type = FuType::ALU;
            uop.rf_wen = (rd != 0);
            uop.imm = static_cast<int64_t>(static_cast<int32_t>(raw) >> 20);
            break;
        case 0x37:
        case 0x17:
            uop.fu_type = FuType::ALU;
            uop.rf_wen = (rd != 0);
            uop.imm = static_cast<int64_t>(static_cast<int32_t>(raw & 0xFFFFF000));
            break;
        case 0x6F:
        case 0x67:
            uop.fu_type = FuType::BJU;
            uop.rf_wen = (rd != 0);
            uop.is_branch = true;
            break;
        case 0x63:
            uop.fu_type = FuType::BJU;
            uop.rf_wen = false;
            uop.is_branch = true;
            break;
        case 0x03:
            uop.fu_type = FuType::LDU;
            uop.rf_wen = (rd != 0);
            uop.is_load = true;
            break;
        case 0x23:
            uop.fu_type = FuType::STA;
            uop.rf_wen = false;
            uop.is_store = true;
            break;
        case 0x73:
            uop.fu_type = FuType::CSR;
            uop.rf_wen = (rd != 0);
            break;
        default:
            uop.fu_type = FuType::ALU;
            uop.rf_wen = (rd != 0);
            break;
    }
    return uop;
}

void Decode::detectFusion(size_t count) {
    for (size_t i = 0; i + 1 < count; ++i) {
        if (!decoded_uops[i].valid || !decoded_uops[i + 1].valid) continue;
        uint32_t op1 = decoded_uops[i].raw_inst & 0x7F;
        uint32_t op2 = decoded_uops[i + 1].raw_inst & 0x7F;
        if (op1 == 0x37 && op2 == 0x13 && decoded_uops[i].ldest == decoded_uops[i + 1].lsrc1) {
            decoded_uops[i].is_fused = true;
            decoded_uops[i + 1].is_fused = true;
        }
    }
}

size_t Decode::decodeBundle(const std::array<IBuffer::Instruction, DecodeWidth>& insts, size_t count) {
    if (in_reset) return 0;
    size_t actual = 0;
    for (size_t i = 0; i < DecodeWidth; ++i) {
        if (i < count && insts[i].valid) {
            decoded_uops[i] = decodeInst(insts[i]);
            actual++;
        } else {
            decoded_uops[i] = MicroOp{};
        }
    }
    detectFusion(actual);
    return actual;
}

} // namespace gem5::kmhv3
