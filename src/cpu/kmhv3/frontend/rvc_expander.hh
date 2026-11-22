#ifndef __CPU_KMHV3_FRONTEND_RVC_EXPANDER_HH__
#define __CPU_KMHV3_FRONTEND_RVC_EXPANDER_HH__

#include <cstdint>

namespace gem5::kmhv3 {

/**
 * RvcExpander: Expands 16-bit RISC-V C (RVC + Zcb + Zcmop) instructions into 32-bit instructions.
 * Mirrors rtl/src/main/scala/xiangshan/frontend/ifu/RvcExpander.scala
 * and freechips.rocketchip.rocket.RVCDecoder(x, fsIsOff, xLen=64, fLen=64, useAddiForMv=true).
 */
class RvcExpander {
public:
    struct Result {
        uint32_t bits = 0;
        bool ill = false;
        bool is_rvc = false;
    };

    static inline Result decode(uint32_t x, bool fs_is_off = false) noexcept {
        Result res{};
        uint32_t op = x & 0x3u;
        uint32_t funct3 = (x >> 13) & 0x7u;
        res.is_rvc = (op != 3u);
        if (!res.is_rvc) {
            res.bits = x;
            res.ill = false;
            return res;
        }

        uint32_t rs1p = 8u + ((x >> 7) & 0x7u);
        uint32_t rs2p = 8u + ((x >> 2) & 0x7u);
        uint32_t rs2  = (x >> 2) & 0x1fu;
        uint32_t rd   = (x >> 7) & 0x1fu;

        uint32_t addi4spnImm =
            (((x >> 7) & 0xfu) << 6) |
            (((x >> 11) & 0x3u) << 4) |
            (((x >> 5) & 0x1u) << 3) |
            (((x >> 6) & 0x1u) << 2);
        uint32_t lbImm = (((x >> 5) & 0x1u) << 1) | ((x >> 6) & 0x1u);
        uint32_t lhImm = (((x >> 5) & 0x1u) << 1);
        uint32_t lwImm =
            (((x >> 5) & 0x1u) << 6) |
            (((x >> 10) & 0x7u) << 3) |
            (((x >> 6) & 0x1u) << 2);
        uint32_t ldImm =
            (((x >> 5) & 0x3u) << 6) |
            (((x >> 10) & 0x7u) << 3);
        uint32_t lwspImm =
            (((x >> 2) & 0x3u) << 6) |
            (((x >> 12) & 0x1u) << 5) |
            (((x >> 4) & 0x7u) << 2);
        uint32_t ldspImm =
            (((x >> 2) & 0x7u) << 6) |
            (((x >> 12) & 0x1u) << 5) |
            (((x >> 5) & 0x3u) << 3);
        uint32_t swspImm =
            (((x >> 7) & 0x3u) << 6) |
            (((x >> 9) & 0xfu) << 2);
        uint32_t sdspImm =
            (((x >> 7) & 0x7u) << 6) |
            (((x >> 10) & 0x7u) << 3);

        uint32_t sign12 = (x >> 12) & 0x1u;
        uint32_t addiImm = (sign12 ? 0xfe0u : 0u) | ((x >> 2) & 0x1fu); // 12-bit
        uint32_t luiImm20 = (sign12 ? 0xfffe0u : 0u) | ((x >> 2) & 0x1fu); // upper 20 bits [31:12]
        uint32_t addi16spImm =
            (sign12 ? 0xe00u : 0u) |
            (((x >> 3) & 0x3u) << 7) |
            (((x >> 5) & 0x1u) << 6) |
            (((x >> 2) & 0x1u) << 5) |
            (((x >> 6) & 0x1u) << 4); // 12-bit
        uint32_t jImm =
            (sign12 ? 0x1ff800u : 0u) |
            (((x >> 8) & 0x1u) << 10) |
            (((x >> 9) & 0x3u) << 8) |
            (((x >> 6) & 0x1u) << 7) |
            (((x >> 7) & 0x1u) << 6) |
            (((x >> 2) & 0x1u) << 5) |
            (((x >> 11) & 0x1u) << 4) |
            (((x >> 3) & 0x7u) << 1); // 21-bit
        uint32_t bImm =
            (sign12 ? 0x1f00u : 0u) |
            (((x >> 5) & 0x3u) << 6) |
            (((x >> 2) & 0x1u) << 5) |
            (((x >> 10) & 0x3u) << 3) |
            (((x >> 3) & 0x3u) << 1); // 13-bit
        uint32_t shamt = (sign12 << 5) | ((x >> 2) & 0x1fu);

        if (op == 0u) {
            switch (funct3) {
                case 0u: { // c.addi4spn
                    bool nz = (((x >> 5) & 0xffu) != 0u);
                    res.ill = !nz;
                    uint32_t opc = nz ? 0x13u : 0x1fu;
                    res.bits = (addi4spnImm << 20) | (2u << 15) | (0u << 12) | (rs2p << 7) | opc;
                    break;
                }
                case 1u: // c.fld
                    res.ill = fs_is_off;
                    res.bits = (ldImm << 20) | (rs1p << 15) | (3u << 12) | (rs2p << 7) | 0x07u;
                    break;
                case 2u: // c.lw
                    res.ill = false;
                    res.bits = (lwImm << 20) | (rs1p << 15) | (2u << 12) | (rs2p << 7) | 0x03u;
                    break;
                case 3u: // c.ld (RV64)
                    res.ill = false;
                    res.bits = (ldImm << 20) | (rs1p << 15) | (3u << 12) | (rs2p << 7) | 0x03u;
                    break;
                case 4u: { // Zcb load/store
                    res.ill = (sign12 != 0u) || ((((x >> 11) & 1u) != 0u) && (((x >> 10) & 1u) != 0u) && (((x >> 6) & 1u) != 0u));
                    uint32_t sub = (x >> 10) & 0x3u;
                    if (sub == 0u) { // c.lbu
                        res.bits = (lbImm << 20) | (rs1p << 15) | (4u << 12) | (rs2p << 7) | 0x03u;
                    } else if (sub == 1u) { // c.lh / c.lhu
                        uint32_t f3 = (((x >> 6) & 1u) != 0u) ? 1u : 5u;
                        res.bits = (lhImm << 20) | (rs1p << 15) | (f3 << 12) | (rs2p << 7) | 0x03u;
                    } else if (sub == 2u) { // c.sb
                        res.bits = (rs2p << 20) | (rs1p << 15) | (0u << 12) | ((lbImm & 0x3u) << 7) | 0x23u;
                    } else { // c.sh
                        res.bits = (rs2p << 20) | (rs1p << 15) | (1u << 12) | ((lhImm & 0x3u) << 7) | 0x23u;
                    }
                    break;
                }
                case 5u: // c.fsd
                    res.ill = fs_is_off;
                    res.bits = (((ldImm >> 5) & 0x7fu) << 25) | (rs2p << 20) | (rs1p << 15) | (3u << 12) | ((ldImm & 0x1fu) << 7) | 0x27u;
                    break;
                case 6u: // c.sw
                    res.ill = false;
                    res.bits = (((lwImm >> 5) & 0x7fu) << 25) | (rs2p << 20) | (rs1p << 15) | (2u << 12) | ((lwImm & 0x1fu) << 7) | 0x23u;
                    break;
                case 7u: // c.sd (RV64)
                    res.ill = false;
                    res.bits = (((ldImm >> 5) & 0x7fu) << 25) | (rs2p << 20) | (rs1p << 15) | (3u << 12) | ((ldImm & 0x1fu) << 7) | 0x23u;
                    break;
            }
        } else if (op == 1u) {
            switch (funct3) {
                case 0u: // c.addi / c.nop
                    res.ill = false;
                    if (rd == 0u) {
                        res.bits = 0x00000013u;
                    } else {
                        res.bits = (addiImm << 20) | (rd << 15) | (0u << 12) | (rd << 7) | 0x13u;
                    }
                    break;
                case 1u: { // c.addiw (RV64)
                    res.ill = (rd == 0u);
                    uint32_t opc = (rd != 0u) ? 0x1bu : 0x1fu;
                    res.bits = (addiImm << 20) | (rd << 15) | (0u << 12) | (rd << 7) | opc;
                    break;
                }
                case 2u: // c.li
                    res.ill = false;
                    res.bits = (addiImm << 20) | (0u << 15) | (0u << 12) | (rd << 7) | 0x13u;
                    break;
                case 3u: { // c.addi16sp / c.lui / c.mop
                    bool immz = (sign12 == 0u) && (((x >> 2) & 0x1fu) == 0u);
                    bool mop = (((x >> 11) & 1u) == 0u) && (((x >> 7) & 1u) != 0u);
                    res.ill = immz && !mop;
                    bool zcmop = (((x >> 7) & 1u) != 0u) && (((x >> 2) & 0x1fu) == 0u) && (((x >> 11) & 0x3u) == 0u);
                    if (zcmop) {
                        res.bits = 0x00000013u;
                    } else if (rd == 2u) {
                        uint32_t opc = (addiImm != 0u) ? 0x13u : 0x1fu;
                        res.bits = (addi16spImm << 20) | (2u << 15) | (0u << 12) | (2u << 7) | opc;
                    } else {
                        uint32_t opc = (addiImm != 0u) ? 0x37u : 0x3fu;
                        res.bits = (luiImm20 << 12) | (rd << 7) | opc;
                    }
                    break;
                }
                case 4u: { // arith / zcb
                    res.ill = (((x >> 10) & 0x7u) == 0x7u) && (((x >> 3) & 0xfu) == 0xfu);
                    uint32_t sel = (x >> 10) & 0x3u;
                    if (sel == 0u) { // c.srli
                        res.bits = (shamt << 20) | (rs1p << 15) | (5u << 12) | (rs1p << 7) | 0x13u;
                    } else if (sel == 1u) { // c.srai
                        res.bits = (1u << 30) | (shamt << 20) | (rs1p << 15) | (5u << 12) | (rs1p << 7) | 0x13u;
                    } else if (sel == 2u) { // c.andi
                        res.bits = (addiImm << 20) | (rs1p << 15) | (7u << 12) | (rs1p << 7) | 0x13u;
                    } else { // rtype
                        uint32_t rsel = (sign12 << 2) | ((x >> 5) & 0x3u);
                        if (rsel == 7u) { // zcb unary
                            uint32_t zop = (x >> 2) & 0x7u;
                            switch (zop) {
                                case 0u: res.bits = (0xffu << 20) | (rs1p << 15) | (7u << 12) | (rs1p << 7) | 0x13u; break; // c.zext.b
                                case 1u: res.bits = (0x604u << 20) | (rs1p << 15) | (1u << 12) | (rs1p << 7) | 0x13u; break; // c.sext.b
                                case 2u: res.bits = (0x080u << 20) | (rs1p << 15) | (4u << 12) | (rs1p << 7) | 0x3bu; break; // c.zext.h
                                case 3u: res.bits = (0x605u << 20) | (rs1p << 15) | (1u << 12) | (rs1p << 7) | 0x13u; break; // c.sext.h
                                case 4u: res.bits = (0x04u << 25) | (0u << 20) | (rs1p << 15) | (0u << 12) | (rs1p << 7) | 0x3bu; break; // c.zext.w
                                case 5u: res.bits = (0xfffu << 20) | (rs1p << 15) | (4u << 12) | (rs1p << 7) | 0x13u; break; // c.not
                                default: res.bits = 0u; break;
                            }
                        } else {
                            static constexpr uint32_t functTbl[8] = {0u, 4u, 6u, 7u, 0u, 0u, 0u, 3u};
                            uint32_t funct = functTbl[rsel];
                            uint32_t sub = (((x >> 5) & 0x3u) == 0u) ? (1u << 30) : 0u;
                            uint32_t opc = sign12 ? ((((x >> 6) & 1u) != 0u) ? 0x33u : 0x3bu) : 0x33u;
                            uint32_t mul = (rsel == 6u) ? (1u << 25) : 0u;
                            res.bits = ((rs2p << 20) | (rs1p << 15) | (funct << 12) | (rs1p << 7) | opc) | sub | mul;
                        }
                    }
                    break;
                }
                case 5u: // c.j
                    res.ill = false;
                    res.bits =
                        (((jImm >> 20) & 0x1u) << 31) |
                        (((jImm >> 1) & 0x3ffu) << 21) |
                        (((jImm >> 11) & 0x1u) << 20) |
                        (((jImm >> 12) & 0xffu) << 12) |
                        (0u << 7) | 0x6fu;
                    break;
                case 6u: // c.beqz
                case 7u: { // c.bnez
                    res.ill = false;
                    uint32_t f3 = (funct3 == 7u) ? 1u : 0u;
                    res.bits =
                        (((bImm >> 12) & 0x1u) << 31) |
                        (((bImm >> 5) & 0x3fu) << 25) |
                        (0u << 20) |
                        (rs1p << 15) |
                        (f3 << 12) |
                        (((bImm >> 1) & 0xfu) << 8) |
                        (((bImm >> 11) & 0x1u) << 7) | 0x63u;
                    break;
                }
            }
        } else { // op == 2u
            uint32_t load_opc = (rd != 0u) ? 0x03u : 0x1fu;
            switch (funct3) {
                case 0u: // c.slli
                    res.ill = false;
                    res.bits = (shamt << 20) | (rd << 15) | (1u << 12) | (rd << 7) | 0x13u;
                    break;
                case 1u: // c.fldsp
                    res.ill = fs_is_off;
                    res.bits = (ldspImm << 20) | (2u << 15) | (3u << 12) | (rd << 7) | 0x07u;
                    break;
                case 2u: // c.lwsp
                    res.ill = (rd == 0u);
                    res.bits = (lwspImm << 20) | (2u << 15) | (2u << 12) | (rd << 7) | load_opc;
                    break;
                case 3u: // c.ldsp
                    res.ill = (rd == 0u);
                    res.bits = (ldspImm << 20) | (2u << 15) | (3u << 12) | (rd << 7) | load_opc;
                    break;
                case 4u: { // c.jr / c.mv / c.ebreak / c.jalr / c.add
                    res.ill = (((x >> 2) & 0x7ffu) == 0u);
                    if (sign12 == 0u) {
                        if (rs2 != 0u) { // c.mv -> addi rd, rs2, 0
                            res.bits = (0u << 20) | (rs2 << 15) | (0u << 12) | (rd << 7) | 0x13u;
                        } else if (rd != 0u) { // c.jr
                            res.bits = (rs2 << 20) | (rd << 15) | (0u << 12) | (0u << 7) | 0x67u;
                        } else { // reserved
                            res.bits = (rs2 << 20) | (rd << 15) | (0u << 12) | (0u << 7) | 0x1fu;
                        }
                    } else {
                        if (rs2 != 0u) { // c.add
                            res.bits = (rs2 << 20) | (rd << 15) | (0u << 12) | (rd << 7) | 0x33u;
                        } else if (rd != 0u) { // c.jalr
                            res.bits = (rs2 << 20) | (rd << 15) | (0u << 12) | (1u << 7) | 0x67u;
                        } else { // c.ebreak
                            res.bits = 0x00100073u;
                        }
                    }
                    break;
                }
                case 5u: // c.fsdsp
                    res.ill = fs_is_off;
                    res.bits = (((sdspImm >> 5) & 0x7fu) << 25) | (rs2 << 20) | (2u << 15) | (3u << 12) | ((sdspImm & 0x1fu) << 7) | 0x27u;
                    break;
                case 6u: // c.swsp
                    res.ill = false;
                    res.bits = (((swspImm >> 5) & 0x7fu) << 25) | (rs2 << 20) | (2u << 15) | (2u << 12) | ((swspImm & 0x1fu) << 7) | 0x23u;
                    break;
                case 7u: // c.sdsp
                    res.ill = false;
                    res.bits = (((sdspImm >> 5) & 0x7fu) << 25) | (rs2 << 20) | (2u << 15) | (3u << 12) | ((sdspImm & 0x1fu) << 7) | 0x23u;
                    break;
            }
        }
        return res;
    }

    static inline uint32_t expand(uint16_t inst16) noexcept {
        auto r = decode(static_cast<uint32_t>(inst16), false);
        return r.ill ? 0u : r.bits;
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_FRONTEND_RVC_EXPANDER_HH__
