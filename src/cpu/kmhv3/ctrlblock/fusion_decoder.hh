#ifndef __CPU_KMHV3_CTRLBLOCK_FUSION_DECODER_HH__
#define __CPU_KMHV3_CTRLBLOCK_FUSION_DECODER_HH__

#include <array>
#include <cstdint>
#include <functional>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"

namespace gem5::kmhv3 {

struct FusionMatchResult {
    bool matched = false;
    uint64_t wb_data = 0;
    uint8_t extra_rs = 0;
};

struct FusionDecodeInfo {
    bool rs2FromRs1 = false;
    bool rs2FromRs2 = false;
    bool rs2FromZero = false;
};

struct FusionDecodeReplace {
    Valid<uint64_t> fuType{};
    Valid<uint16_t> fuOpType{};
    Valid<uint8_t> lsrc2{};
    Valid<uint8_t> src2Type{};
    Valid<uint8_t> selImm{};
    Valid<uint32_t> imm{};

    void update(DecodeOutUop& cs) const noexcept {
        if (fuType.valid) cs.fuType = fuType.bits;
        if (fuOpType.valid) cs.fuOpType = fuOpType.bits;
        if (lsrc2.valid) cs.lsrc[1] = lsrc2.bits;
        if (src2Type.valid) cs.srcType[1] = src2Type.bits;
        if (selImm.valid) cs.selImm = selImm.bits;
        if (imm.valid) cs.imm = imm.bits;
    }
};

/**
 * 1:1 Chisel FusionDecoder matching
 * rtl/src/main/scala/xiangshan/backend/decode/FusionDecoder.scala
 */
class FusionDecoder {
public:
    static constexpr size_t DecodeWidth = DefaultConfigParams::DecodeWidth;
    static constexpr size_t NumPairs = DecodeWidth - 1;
    static constexpr size_t NumCases = 28;

    // Exact instruction match helpers matching Rocket Instructions & Bitmanip
    static constexpr bool isSLLI(uint32_t i) noexcept { return (i & 0xFC00707Fu) == 0x00001013u; }
    static constexpr bool isSRLI(uint32_t i) noexcept { return (i & 0xFC00707Fu) == 0x00005013u; }
    static constexpr bool isSLLIW(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x0000101Bu; }
    static constexpr bool isSRLIW(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x0000501Bu; }
    static constexpr bool isSRAIW(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x4000501Bu; }
    static constexpr bool isADD(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x00000033u; }
    static constexpr bool isADDW(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x0000003Bu; }
    static constexpr bool isADDI(uint32_t i) noexcept { return (i & 0x0000707Fu) == 0x00000013u; }
    static constexpr bool isADDIW(uint32_t i) noexcept { return (i & 0x0000707Fu) == 0x0000001Bu; }
    static constexpr bool isANDI(uint32_t i) noexcept { return (i & 0x0000707Fu) == 0x00007013u; }
    static constexpr bool isAND(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x00007033u; }
    static constexpr bool isORI(uint32_t i) noexcept { return (i & 0x0000707Fu) == 0x00006013u; }
    static constexpr bool isOR(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x00006033u; }
    static constexpr bool isXORI(uint32_t i) noexcept { return (i & 0x0000707Fu) == 0x00004013u; }
    static constexpr bool isXOR(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x00004033u; }
    static constexpr bool isORCB(uint32_t i) noexcept { return (i & 0xFFF0707Fu) == 0x28705013u; }
    static constexpr bool isZEXTH(uint32_t i) noexcept { return (i & 0xFFF0707Fu) == 0x0800403Bu; }
    static constexpr bool isSEXTH(uint32_t i) noexcept { return (i & 0xFFF0707Fu) == 0x60501013u; }
    static constexpr bool isMULW(uint32_t i) noexcept { return (i & 0xFE00707Fu) == 0x0200003Bu; }
    static constexpr bool isLUI(uint32_t i) noexcept { return (i & 0x0000007Fu) == 0x00000037u; }

    // Hardware IO ports (T0: DecodeStage input, T1: Rename input)
    bool io_disableFusion = false;
    std::array<Valid<uint32_t>, DecodeWidth> io_in{};
    std::array<bool, NumPairs> io_inReady{};
    std::array<DecodeOutUop, NumPairs> io_dec{};

    std::array<Valid<FusionDecodeReplace>, NumPairs> io_out{};
    std::array<FusionDecodeInfo, NumPairs> io_info{};
    std::array<bool, DecodeWidth> io_clear{};

    // Per-pair T0->T1 registers
    std::array<RegEnable<bool>, NumPairs> instrPairValid_reg{};
    std::array<RegEnable<uint32_t>, NumPairs> fusionVec_reg{};
    std::array<RegEnable<bool>, NumPairs> notHint_reg{};
    std::array<RegEnable<bool>, NumPairs> enabled_reg{};
    std::array<RegEnable<bool>, NumPairs> destToRs1_reg{};
    std::array<RegEnable<uint8_t>, NumPairs> lsrc2MuxRes_reg{};
    std::array<RegEnable<uint32_t>, NumPairs> imm32_reg{};

    FusionDecoder() { reset(); }

    void reset() {
        io_disableFusion = false;
        io_in.fill(Valid<uint32_t>{});
        io_inReady.fill(false);
        io_dec.fill(DecodeOutUop{});
        io_out.fill(Valid<FusionDecodeReplace>{});
        io_info.fill(FusionDecodeInfo{});
        io_clear.fill(false);

        for (size_t i = 0; i < NumPairs; ++i) {
            instrPairValid_reg[i].reset();
            fusionVec_reg[i].reset();
            notHint_reg[i].reset();
            enabled_reg[i].reset();
            destToRs1_reg[i].reset();
            lsrc2MuxRes_reg[i].reset();
            imm32_reg[i].reset();
        }
    }

    static uint32_t evalPairFusionMask(uint32_t i0, uint32_t i1) noexcept {
        uint8_t rd0 = (i0 >> 7) & 0x1Fu;
        uint8_t rd1 = (i1 >> 7) & 0x1Fu;
        uint8_t rs1_1 = (i1 >> 15) & 0x1Fu;
        uint8_t rs2_1 = (i1 >> 20) & 0x1Fu;
        uint32_t shamt6_0 = (i0 >> 20) & 0x3Fu;
        uint32_t shamt6_1 = (i1 >> 20) & 0x3Fu;
        uint32_t shamt5_0 = (i0 >> 20) & 0x1Fu;
        uint32_t shamt5_1 = (i1 >> 20) & 0x1Fu;
        uint32_t imm12_0 = (i0 >> 20) & 0xFFFu;
        uint32_t imm12_1 = (i1 >> 20) & 0xFFFu;

        bool sameDest = (rd0 == rd1);
        bool destToRs1 = (rd0 == rs1_1);
        bool destToRs2 = (rd0 == rs2_1);
        bool rs1EqRs2_1 = (rs1_1 == rs2_1);
        bool logic0 = isANDI(i0) || isAND(i0) || isORI(i0) || isOR(i0) ||
                      isXORI(i0) || isXOR(i0) || isORCB(i0);
        bool addw0 = isADDIW(i0) || isADDW(i0);

        uint32_t m = 0;
        // 0: FusedAdduw: slli 32 + srli 32
        if (isSLLI(i0) && shamt6_0 == 32 && isSRLI(i1) && shamt6_1 == 32 && sameDest && destToRs1) m |= (1u << 0);
        // 1: FusedZexth: slli 48 + srli 48
        if (isSLLI(i0) && shamt6_0 == 48 && isSRLI(i1) && shamt6_1 == 48 && sameDest && destToRs1) m |= (1u << 1);
        // 2: FusedZexth1: slliw 16 + srliw 16
        if (isSLLIW(i0) && shamt5_0 == 16 && isSRLIW(i1) && shamt5_1 == 16 && sameDest && destToRs1) m |= (1u << 2);
        // 3: FusedSexth: slliw 16 + sraiw 16
        if (isSLLIW(i0) && shamt5_0 == 16 && isSRAIW(i1) && shamt5_1 == 16 && sameDest && destToRs1) m |= (1u << 3);
        // 4: FusedSh1add: slli 1 + add
        if (isSLLI(i0) && shamt6_0 == 1 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 4);
        // 5: FusedSh2add: slli 2 + add
        if (isSLLI(i0) && shamt6_0 == 2 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 5);
        // 6: FusedSh3add: slli 3 + add
        if (isSLLI(i0) && shamt6_0 == 3 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 6);
        // 7: FusedSzewl1: slli 32 + srli 31
        if (isSLLI(i0) && shamt6_0 == 32 && isSRLI(i1) && shamt6_1 == 31 && sameDest && destToRs1) m |= (1u << 7);
        // 8: FusedSzewl2: slli 32 + srli 30
        if (isSLLI(i0) && shamt6_0 == 32 && isSRLI(i1) && shamt6_1 == 30 && sameDest && destToRs1) m |= (1u << 8);
        // 9: FusedSzewl3: slli 32 + srli 29
        if (isSLLI(i0) && shamt6_0 == 32 && isSRLI(i1) && shamt6_1 == 29 && sameDest && destToRs1) m |= (1u << 9);
        // 10: FusedByte2: srli 8 + andi 255
        if (isSRLI(i0) && shamt6_0 == 8 && isANDI(i1) && imm12_1 == 255 && sameDest && destToRs1) m |= (1u << 10);
        // 11: FusedSh4add: slli 4 + add
        if (isSLLI(i0) && shamt6_0 == 4 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 11);
        // 12: FusedSr29add: srli 29 + add
        if (isSRLI(i0) && shamt6_0 == 29 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 12);
        // 13: FusedSr30add: srli 30 + add
        if (isSRLI(i0) && shamt6_0 == 30 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 13);
        // 14: FusedSr31add: srli 31 + add
        if (isSRLI(i0) && shamt6_0 == 31 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 14);
        // 15: FusedSr32add: srli 32 + add
        if (isSRLI(i0) && shamt6_0 == 32 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 15);
        // 16: FusedOddadd: andi 1 + add
        if (isANDI(i0) && imm12_0 == 1 && isADD(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 16);
        // 17: FusedOddaddw: andi 1 + addw
        if (isANDI(i0) && imm12_0 == 1 && isADDW(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 17);
        // 18: FusedOrh48: andi 0xf00 + or
        if (isANDI(i0) && imm12_0 == 0xf00u && isOR(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 18);
        // 19: FusedMulw7: andi 127 + mulw
        if (isANDI(i0) && imm12_0 == 127 && isMULW(i1) && !rs1EqRs2_1 && sameDest && (destToRs1 || destToRs2)) m |= (1u << 19);
        // 20: FusedAddwbyte: addw/addiw + andi 0xff
        if (addw0 && isANDI(i1) && imm12_1 == 0xffu && sameDest && destToRs1) m |= (1u << 20);
        // 21: FusedAddwbit: addw/addiw + andi 0x1
        if (addw0 && isANDI(i1) && imm12_1 == 0x1u && sameDest && destToRs1) m |= (1u << 21);
        // 22: FusedAddwzexth: addw/addiw + zext.h
        if (addw0 && isZEXTH(i1) && sameDest && destToRs1) m |= (1u << 22);
        // 23: FusedAddwsexth: addw/addiw + sext.h
        if (addw0 && isSEXTH(i1) && sameDest && destToRs1) m |= (1u << 23);
        // 24: FusedLogiclsb: logic + andi 1
        if (logic0 && isANDI(i1) && imm12_1 == 1u && sameDest && destToRs1) m |= (1u << 24);
        // 25: FusedLogicZexth: logic + zext.h
        if (logic0 && isZEXTH(i1) && sameDest && destToRs1) m |= (1u << 25);
        // 26: FusedLui32: lui + addi
        if (isLUI(i0) && isADDI(i1) && sameDest && destToRs1) m |= (1u << 26);
        // 27: FusedLui32w: lui + addiw
        if (isLUI(i0) && isADDIW(i1) && sameDest && destToRs1) m |= (1u << 27);

        return m;
    }

    void evalComb() {
        io_clear[0] = false;
        for (size_t i = 0; i < NumPairs; ++i) {
            bool pairValid = instrPairValid_reg[i].read();
            uint32_t fv = fusionVec_reg[i].read();
            bool notHint = notHint_reg[i].read();
            bool enabled = enabled_reg[i].read();
            bool destToRs1 = destToRs1_reg[i].read();
            uint8_t muxRes = lsrc2MuxRes_reg[i].read();
            uint32_t imm32 = imm32_reg[i].read();

            bool thisCleared = io_clear[i];
            bool outValid = pairValid && !thisCleared && (fv != 0) && notHint && enabled;
            io_out[i].valid = outValid;
            io_clear[i + 1] = outValid;

            FusionDecodeReplace rep{};
            // 1. fuType: only FusedMulw7 (bit 19) changes fuType from ALU -> MUL
            if ((fv & (1u << 19)) != 0) {
                rep.fuType.valid = true;
                rep.fuType.bits = FuTypeOH::mask(FuTypeOH::MUL);
            }

            // 2. fuOpType: all 28 cases replace fuOpType!
            if (fv != 0) {
                rep.fuOpType.valid = true;
                uint16_t decOp = io_dec[i].fuOpType;
                if (fv & (1u << 0)) rep.fuOpType.bits = 0b0100000u; // adduw
                else if (fv & ((1u << 1) | (1u << 2))) rep.fuOpType.bits = 0b1001011u; // packw
                else if (fv & (1u << 3)) rep.fuOpType.bits = 0b1001010u; // sexth
                else if (fv & (1u << 4)) rep.fuOpType.bits = 0b0101001u; // sh1add
                else if (fv & (1u << 5)) rep.fuOpType.bits = 0b0101011u; // sh2add
                else if (fv & (1u << 6)) rep.fuOpType.bits = 0b0101101u; // sh3add
                else if (fv & (1u << 7)) rep.fuOpType.bits = 0b1011000u; // szewl1
                else if (fv & (1u << 8)) rep.fuOpType.bits = 0b1011001u; // szewl2
                else if (fv & (1u << 9)) rep.fuOpType.bits = 0b1011010u; // szewl3
                else if (fv & (1u << 10)) rep.fuOpType.bits = 0b1011011u; // byte2
                else if (fv & (1u << 11)) rep.fuOpType.bits = 0b0101111u; // sh4add
                else if (fv & (1u << 12)) rep.fuOpType.bits = 0b0100100u; // sr29add
                else if (fv & (1u << 13)) rep.fuOpType.bits = 0b0100101u; // sr30add
                else if (fv & (1u << 14)) rep.fuOpType.bits = 0b0100110u; // sr31add
                else if (fv & (1u << 15)) rep.fuOpType.bits = 0b0100111u; // sr32add
                else if (fv & (1u << 16)) rep.fuOpType.bits = 0b0100001u; // oddadd
                else if (fv & (1u << 17)) rep.fuOpType.bits = 0b0010001u; // oddaddw
                else if (fv & (1u << 18)) rep.fuOpType.bits = 0b1010011u; // orh48
                else if (fv & (1u << 19)) rep.fuOpType.bits = 0b01100u;   // mulw7
                else if (fv & (1u << 20)) rep.fuOpType.bits = 0b0010101u; // addwbyte
                else if (fv & (1u << 21)) rep.fuOpType.bits = 0b0010100u; // addwbit
                else if (fv & (1u << 22)) rep.fuOpType.bits = 0b0010110u; // addwzexth
                else if (fv & (1u << 23)) rep.fuOpType.bits = 0b0010111u; // addwsexth
                else if (fv & (1u << 24)) rep.fuOpType.bits = static_cast<uint16_t>((0b110u << 4) | (((decOp >> 1) & 0x7u) << 1) | 0u);
                else if (fv & (1u << 25)) rep.fuOpType.bits = static_cast<uint16_t>((0b110u << 4) | (((decOp >> 1) & 0x7u) << 1) | 1u);
                else if (fv & (1u << 26)) rep.fuOpType.bits = 0b0100011u; // lui32add
                else if (fv & (1u << 27)) rep.fuOpType.bits = 0b0010011u; // lui32addw
            }

            // 3. src2Type: cases whose thisInstr had IMM and fusedInstr has XP/DC:
            //    0..2 (ADD_UW, PACKW), 3 (SEXT_H has DC==IMM==0 so compareAndGet is None!),
            //    4..6 (SH1..3ADD), 11..19 (ADD/OR/MULW -> XP)
            constexpr uint32_t kSrc2XpMask =
                (1u << 0) | (1u << 1) | (1u << 2) |
                (1u << 4) | (1u << 5) | (1u << 6) |
                (1u << 11) | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15) |
                (1u << 16) | (1u << 17) | (1u << 18) | (1u << 19);
            if ((fv & kSrc2XpMask) != 0) {
                rep.src2Type.valid = true;
                rep.src2Type.bits = RtlSrcType::XP;
            }

            // 4. selImm & imm: FusedLui32 (26) and FusedLui32w (27)
            if ((fv & ((1u << 26) | (1u << 27))) != 0) {
                rep.selImm.valid = true;
                rep.selImm.bits = RtlSelImm::IMM_LUI32;
                rep.imm.valid = true;
                rep.imm.bits = imm32;
            }

            // 5. lsrc2 & info
            constexpr uint32_t kZeroMask = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3);
            constexpr uint32_t kMuxMask =
                (1u << 4) | (1u << 5) | (1u << 6) |
                (1u << 11) | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15) |
                (1u << 16) | (1u << 17) | (1u << 18) | (1u << 19);

            bool src2WithZero = (fv & kZeroMask) != 0;
            bool src2WithMux = (fv & kMuxMask) != 0;
            io_info[i].rs2FromZero = enabled && src2WithZero;
            io_info[i].rs2FromRs1 = enabled && src2WithMux && !destToRs1;
            io_info[i].rs2FromRs2 = enabled && src2WithMux && destToRs1;

            rep.lsrc2.valid = enabled && (src2WithMux || src2WithZero);
            rep.lsrc2.bits = src2WithMux ? muxRes : 0u;
            io_out[i].bits = rep;

            // Update T0 -> T1 registers
            bool fire = io_in[i].valid && io_inReady[i];
            instrPairValid_reg[i].update(io_in[i].valid && io_in[i + 1].valid, io_inReady[i]);
            uint32_t i0 = io_in[i].bits;
            uint32_t i1 = io_in[i + 1].bits;
            fusionVec_reg[i].update(evalPairFusionMask(i0, i1), fire);
            bool nh = (((i0 >> 7) & 0x1Fu) != 0) && (((i1 >> 7) & 0x1Fu) != 0);
            notHint_reg[i].update(nh, fire);
            enabled_reg[i].update(!io_disableFusion, fire);
            bool d2r1 = (((i0 >> 7) & 0x1Fu) == ((i1 >> 15) & 0x1Fu));
            destToRs1_reg[i].update(d2r1, fire);
            uint8_t rs1_1 = (i1 >> 15) & 0x1Fu;
            uint8_t rs2_1 = (i1 >> 20) & 0x1Fu;
            lsrc2MuxRes_reg[i].update(d2r1 ? rs2_1 : rs1_1, fire);
            uint32_t lui32Imm = ((i0 >> 12) << 12) | ((i1 >> 20) & 0xFFFu);
            imm32_reg[i].update(lui32Imm, fire);
        }
    }

    void posedge() {
        for (size_t i = 0; i < NumPairs; ++i) {
            instrPairValid_reg[i].posedge();
            fusionVec_reg[i].posedge();
            notHint_reg[i].posedge();
            enabled_reg[i].posedge();
            destToRs1_reg[i].posedge();
            lsrc2MuxRes_reg[i].posedge();
            imm32_reg[i].posedge();
        }
    }

    // Backward-compatible functional helper used by standalone tests
    static inline FusionMatchResult tryFuse(
        uint32_t inst0, uint32_t inst1,
        const std::function<uint64_t(uint8_t)>& getGPR) noexcept {

        FusionMatchResult res{};
        uint32_t op0 = inst0 & 0x7f;
        uint32_t op1 = inst1 & 0x7f;
        uint8_t rd0 = (inst0 >> 7) & 0x1f;
        uint8_t rd1 = (inst1 >> 7) & 0x1f;
        uint8_t rs1_0 = (inst0 >> 15) & 0x1f;
        uint8_t rs1_1 = (inst1 >> 15) & 0x1f;
        uint8_t rs2_1 = (inst1 >> 20) & 0x1f;
        uint32_t funct3_0 = (inst0 >> 12) & 0x7;
        uint32_t funct3_1 = (inst1 >> 12) & 0x7;
        uint32_t funct7_0 = (inst0 >> 25) & 0x7f;
        uint32_t funct7_1 = (inst1 >> 25) & 0x7f;

        if (rd0 == 0 || rd1 == 0 || rd0 != rd1) {
            return res;
        }

        if (op0 == 0x37 && (op1 == 0x13 || op1 == 0x1b) && funct3_1 == 0 && rd0 == rs1_1) {
            int64_t imm20 = static_cast<int64_t>(static_cast<int32_t>(inst0 & 0xfffff000));
            int64_t imm12 = static_cast<int64_t>(static_cast<int32_t>(inst1) >> 20);
            res.matched = true;
            if (op1 == 0x1b) {
                uint32_t sum32 = static_cast<uint32_t>(imm20) + static_cast<uint32_t>(imm12);
                res.wb_data = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(sum32)));
            } else {
                res.wb_data = static_cast<uint64_t>(imm20 + imm12);
            }
            return res;
        }

        if (op0 == 0x13 && funct3_0 == 1 && (inst0 >> 26) == 0 && ((inst0 >> 20) & 0x3f) == 32 &&
            op1 == 0x13 && funct3_1 == 5 && (inst1 >> 26) == 0 && ((inst1 >> 20) & 0x3f) == 32 &&
            rd0 == rs1_1) {
            res.matched = true;
            res.wb_data = getGPR(rs1_0) & 0xffffffffULL;
            return res;
        }

        if (op0 == 0x13 && funct3_0 == 1 && (inst0 >> 26) == 0 && ((inst0 >> 20) & 0x3f) == 48 &&
            op1 == 0x13 && funct3_1 == 5 && (inst1 >> 26) == 0 && ((inst1 >> 20) & 0x3f) == 48 &&
            rd0 == rs1_1) {
            res.matched = true;
            res.wb_data = getGPR(rs1_0) & 0xffffULL;
            return res;
        }

        if (op0 == 0x1b && funct3_0 == 1 && funct7_0 == 0 && ((inst0 >> 20) & 0x1f) == 16 &&
            op1 == 0x1b && funct3_1 == 5 && funct7_1 == 0x20 && ((inst1 >> 20) & 0x1f) == 16 &&
            rd0 == rs1_1) {
            res.matched = true;
            res.wb_data = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(getGPR(rs1_0) & 0xffff)));
            return res;
        }

        if (op0 == 0x13 && funct3_0 == 1 && (inst0 >> 26) == 0 &&
            op1 == 0x33 && funct3_1 == 0 && funct7_1 == 0 &&
            (rd0 == rs1_1 || rd0 == rs2_1) && (rs1_1 != rs2_1)) {
            uint32_t shamt = (inst0 >> 20) & 0x3f;
            if (shamt >= 1 && shamt <= 4) {
                uint8_t other_rs = (rd0 == rs1_1) ? rs2_1 : rs1_1;
                res.matched = true;
                res.extra_rs = other_rs;
                res.wb_data = (getGPR(rs1_0) << shamt) + getGPR(other_rs);
                return res;
            }
        }

        if (op0 == 0x13 && funct3_0 == 7 && ((static_cast<int32_t>(inst0) >> 20) == 1) &&
            op1 == 0x33 && funct3_1 == 0 && funct7_1 == 0 &&
            (rd0 == rs1_1 || rd0 == rs2_1) && (rs1_1 != rs2_1)) {
            uint8_t other_rs = (rd0 == rs1_1) ? rs2_1 : rs1_1;
            res.matched = true;
            res.extra_rs = other_rs;
            res.wb_data = (getGPR(rs1_0) & 1) + getGPR(other_rs);
            return res;
        }

        if (op0 == 0x13 && funct3_0 == 7 && ((static_cast<int32_t>(inst0) >> 20) == 1) &&
            op1 == 0x3b && funct3_1 == 0 && funct7_1 == 0 &&
            (rd0 == rs1_1 || rd0 == rs2_1) && (rs1_1 != rs2_1)) {
            uint8_t other_rs = (rd0 == rs1_1) ? rs2_1 : rs1_1;
            res.matched = true;
            res.extra_rs = other_rs;
            uint32_t sum32 = static_cast<uint32_t>(getGPR(rs1_0) & 1) + static_cast<uint32_t>(getGPR(other_rs));
            res.wb_data = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(sum32)));
            return res;
        }

        return res;
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_CTRLBLOCK_FUSION_DECODER_HH__
