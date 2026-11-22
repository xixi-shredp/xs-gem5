#ifndef __CPU_KMHV3_MEM_ATOMICS_HH__
#define __CPU_KMHV3_MEM_ATOMICS_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"

namespace gem5::kmhv3 {

struct AtomicDCacheReq {
    bool     valid       = false;
    bool     ready       = true;
    uint8_t  cmd         = 0;
    uint64_t addr        = 0;
    uint64_t vaddr       = 0;
    uint64_t amo_data    = 0;
    uint64_t amo_data_hi = 0;
    uint16_t amo_mask    = 0;
    uint64_t amo_cmp     = 0;
    uint64_t amo_cmp_hi  = 0;
};

struct AtomicDCacheResp {
    bool     valid      = false;
    uint64_t data       = 0;
    uint64_t data_hi    = 0;
    bool     id         = false; // lrsc_valid
    bool     miss       = false;
    bool     error      = false;
    bool     tl_denied  = false;
    bool     tl_corrupt = false;
    bool     replay     = false;
};

struct AmoIssueIn {
    bool           valid    = false;
    uint64_t       fuType   = 0;
    uint16_t       fuOpType = 0;
    uint64_t       src0     = 0;
    RobPtr352      robIdx{};
    LqPtr120       lqIdx{};
    MultiFlagSqPtr sqIdx{};
    uint8_t        pdest    = 0;
    bool           rfWen    = false;
    bool           isRVC    = false;
};

struct AmoStdIn {
    bool     valid    = false;
    uint16_t fuOpType = 0;
    uint64_t data     = 0;
};

struct AmoWritebackOut {
    bool      toRob_valid   = false;
    RobPtr352 robIdx{};
    LqPtr120  lqIdx{};
    uint32_t  exceptionVec  = 0;
    bool      isMMIO        = false;
    bool      isRVC         = false;
    uint64_t  paddr         = 0;
    uint64_t  vaddr         = 0;
    bool      toIntRf_valid = false;
    uint8_t   pdest         = 0;
    uint64_t  data          = 0;
};

/**
 * AtomicsUnit: Exact 1:1 FSM matching AtomicsUnit.scala & AtomicsUnit.sv.
 */
class AtomicsUnit {
public:
    enum class State : uint8_t {
        Invalid          = 0,
        TlbAndFlushSbReq = 1,
        Pm               = 2,
        WaitFlushSbResp  = 3,
        CacheReq         = 4,
        CacheResp        = 5,
        CacheRespLatch   = 6,
        Finish           = 7,
        Finish2          = 8,
        ExtraWb2         = 9,
        ExtraWb          = 10
    };

private:
    State state      = State::Invalid;
    State next_state = State::Invalid;

    Reg<bool>    out_valid{false};
    Reg<bool>    data_valid{false};
    Reg<bool>    pdest1_valid{false};
    Reg<bool>    pdest2_valid{false};
    Reg<uint8_t> std_cnt{0};
    Reg<bool>    have_sent_first_tlb_req{false};
    Reg<bool>    atom_override_xtval{false};

    AmoIssueIn uop{}, next_uop{};
    uint64_t   rs1 = 0,   next_rs1 = 0;
    uint64_t   rd_l = 0,  next_rd_l = 0;
    uint64_t   rs2_l = 0, next_rs2_l = 0;
    uint64_t   rd_h = 0,  next_rd_h = 0;
    uint64_t   rs2_h = 0, next_rs2_h = 0;
    uint8_t    pdest1 = 0, next_pdest1 = 0;
    uint8_t    pdest2 = 0, next_pdest2 = 0;

    uint64_t   paddr = 0,  next_paddr = 0;
    uint64_t   gpaddr = 0, next_gpaddr = 0;
    bool       is_for_vs_nonleaf = false, next_is_for_vs_nonleaf = false;
    uint8_t    pbmt_reg = 0, next_pbmt_reg = 0;

    uint64_t   dc_resp_lo = 0, next_dc_resp_lo = 0;
    uint64_t   dc_resp_hi = 0, next_dc_resp_hi = 0;
    bool       dc_resp_denied = false,  next_dc_resp_denied = false;
    bool       dc_resp_corrupt = false, next_dc_resp_corrupt = false;

    uint64_t   resp_data = 0,    next_resp_data = 0;
    uint64_t   resp_data_hi = 0, next_resp_data_hi = 0;
    uint32_t   excp_vec = 0,     next_excp_vec = 0;
    bool       is_mmio = false,  next_is_mmio = false;

    // 2-cycle feedbackSlow delay (GatedValidRegNext(GatedValidRegNext(io.in.valid)))
    DelayN<bool, 2>           fb_valid_pipe{false};
    RegEnable<RobPtr352>      fb_rob_reg{};
    RegEnable<MultiFlagSqPtr> fb_sq_reg{};
    RegEnable<LqPtr120>       fb_lq_reg{};

    static constexpr uint8_t lookupAmoCmd(uint16_t op7) noexcept {
        switch (op7 & 0x7Fu) {
            case LSUOp::AMOSWAP_B: case LSUOp::AMOSWAP_H:
            case LSUOp::AMOSWAP_W: case LSUOp::AMOSWAP_D: return MemOpCmd::M_XA_SWAP;
            case LSUOp::AMOADD_B:  case LSUOp::AMOADD_H:
            case LSUOp::AMOADD_W:  case LSUOp::AMOADD_D:  return MemOpCmd::M_XA_ADD;
            case LSUOp::AMOXOR_B:  case LSUOp::AMOXOR_H:
            case LSUOp::AMOXOR_W:  case LSUOp::AMOXOR_D:  return MemOpCmd::M_XA_XOR;
            case LSUOp::AMOAND_B:  case LSUOp::AMOAND_H:
            case LSUOp::AMOAND_W:  case LSUOp::AMOAND_D:  return MemOpCmd::M_XA_AND;
            case LSUOp::AMOOR_B:   case LSUOp::AMOOR_H:
            case LSUOp::AMOOR_W:   case LSUOp::AMOOR_D:   return MemOpCmd::M_XA_OR;
            case LSUOp::AMOMIN_B:  case LSUOp::AMOMIN_H:
            case LSUOp::AMOMIN_W:  case LSUOp::AMOMIN_D:  return MemOpCmd::M_XA_MIN;
            case LSUOp::AMOMAX_B:  case LSUOp::AMOMAX_H:
            case LSUOp::AMOMAX_W:  case LSUOp::AMOMAX_D:  return MemOpCmd::M_XA_MAX;
            case LSUOp::AMOMINU_B: case LSUOp::AMOMINU_H:
            case LSUOp::AMOMINU_W: case LSUOp::AMOMINU_D: return MemOpCmd::M_XA_MINU;
            case LSUOp::AMOMAXU_B: case LSUOp::AMOMAXU_H:
            case LSUOp::AMOMAXU_W: case LSUOp::AMOMAXU_D: return MemOpCmd::M_XA_MAXU;
            case LSUOp::LR_W:      case LSUOp::LR_D:      return MemOpCmd::M_XLR;
            case LSUOp::SC_W:      case LSUOp::SC_D:      return MemOpCmd::M_XSC;
            case LSUOp::AMOCAS_B:  return MemOpCmd::M_XA_CASB;
            case LSUOp::AMOCAS_H:  return MemOpCmd::M_XA_CASH;
            case LSUOp::AMOCAS_W:  return MemOpCmd::M_XA_CASW;
            case LSUOp::AMOCAS_D:  return MemOpCmd::M_XA_CASD;
            case LSUOp::AMOCAS_Q:  return MemOpCmd::M_XA_CASQ;
            default:               return 0u;
        }
    }

    static constexpr void genWdataAMO(uint64_t d_lo, uint64_t d_hi, uint8_t sz,
                                      uint64_t &out_lo, uint64_t &out_hi) noexcept {
        switch (sz) {
            case 0: {
                uint64_t v = (d_lo & 0xFFULL) * 0x0101010101010101ULL;
                out_lo = v; out_hi = v;
                break;
            }
            case 1: {
                uint64_t v = (d_lo & 0xFFFFULL) * 0x0001000100010001ULL;
                out_lo = v; out_hi = v;
                break;
            }
            case 2: {
                uint64_t w = d_lo & 0xFFFFFFFFULL;
                uint64_t v = w | (w << 32);
                out_lo = v; out_hi = v;
                break;
            }
            case 3:
                out_lo = d_lo; out_hi = d_lo;
                break;
            case 4:
                out_lo = d_lo; out_hi = d_hi;
                break;
            default:
                out_lo = 0; out_hi = 0;
                break;
        }
    }

    static constexpr uint16_t genWmaskAMO(uint64_t pa, uint8_t sz) noexcept {
        uint8_t sh = static_cast<uint8_t>(pa & 0x7ULL);
        switch (sz) {
            case 0: return static_cast<uint16_t>(0x1U << sh);
            case 1: return static_cast<uint16_t>(0x3U << sh);
            case 2: return static_cast<uint16_t>(0xFU << sh);
            case 3: return 0x00FFU;
            case 4: return 0xFFFFU;
            default: return 0U;
        }
    }

public:
    bool                   in_ready             = true;
    bool                   feedback_slow_valid  = false;
    bool                   feedback_slow_hit    = true;
    RobPtr352              feedback_slow_robIdx{};
    MultiFlagSqPtr         feedback_slow_sqIdx{};
    LqPtr120               feedback_slow_lqIdx{};

    L1TlbReq               dtlb_req{};
    bool                   flush_sbuffer_valid  = false;
    AtomicDCacheReq        dcache_req{};
    AmoWritebackOut        wb_out{};
    MemExceptionInfoBundle excp_info{};

    void reset() {
        state = next_state = State::Invalid;
        out_valid.reset();
        data_valid.reset();
        pdest1_valid.reset();
        pdest2_valid.reset();
        std_cnt.reset();
        have_sent_first_tlb_req.reset();
        atom_override_xtval.reset();
        fb_valid_pipe.reset(false);
        excp_vec = next_excp_vec = 0;
        is_mmio  = next_is_mmio  = false;
    }

    void evalComb(const AmoIssueIn& in,
                  const std::array<AmoStdIn, 2>& std_in,
                  const L1TlbResp& dtlb_resp,
                  const PMPRespBundle& pmp_resp,
                  bool sbuffer_empty,
                  bool dcache_req_ready,
                  bool dcache_block_lr,
                  const AtomicDCacheResp& dcache_resp,
                  const RedirectMemBundle& redirect,
                  bool cache_error_enable = false) {
        next_state             = state;
        next_uop               = uop;
        next_rs1               = rs1;
        next_rd_l              = rd_l;
        next_rs2_l             = rs2_l;
        next_rd_h              = rd_h;
        next_rs2_h             = rs2_h;
        next_pdest1            = pdest1;
        next_pdest2            = pdest2;
        next_paddr             = paddr;
        next_gpaddr            = gpaddr;
        next_is_for_vs_nonleaf = is_for_vs_nonleaf;
        next_pbmt_reg          = pbmt_reg;
        next_dc_resp_lo        = dc_resp_lo;
        next_dc_resp_hi        = dc_resp_hi;
        next_dc_resp_denied    = dc_resp_denied;
        next_dc_resp_corrupt   = dc_resp_corrupt;
        next_resp_data         = resp_data;
        next_resp_data_hi      = resp_data_hi;
        next_excp_vec          = excp_vec;
        next_is_mmio           = is_mmio;

        const uint16_t op7         = uop.fuOpType & 0x7Fu;
        const bool is_lr           = (op7 == LSUOp::LR_W || op7 == LSUOp::LR_D);
        const bool is_sc           = (op7 == LSUOp::SC_W || op7 == LSUOp::SC_D);
        const bool is_amocas       = (((op7 >> 3) & 0xFu) == 0b1011u);
        const bool is_amocas_q     = (op7 == LSUOp::AMOCAS_Q);
        const bool is_amocas_not_q = is_amocas && !is_amocas_q;
        const uint8_t amo_sz       = static_cast<uint8_t>(op7 & 0x7u);

        in_ready = (state == State::Invalid) ||
                   (is_amocas_q && (!pdest2_valid.read() || !pdest1_valid.read()));
        const bool in_fire = in.valid && in_ready;

        // 2-cycle feedbackSlow (AtomicsUnit.scala:483-487)
        feedback_slow_valid  = fb_valid_pipe.evalComb(in.valid);
        feedback_slow_hit    = true;
        feedback_slow_robIdx = fb_rob_reg.read();
        feedback_slow_sqIdx  = fb_sq_reg.read();
        feedback_slow_lqIdx  = fb_lq_reg.read();
        fb_rob_reg.update(in.robIdx, in.valid);
        fb_sq_reg.update(in.sqIdx, in.valid);
        fb_lq_reg.update(in.lqIdx, in.valid);

        bool next_ov          = out_valid.read();
        bool next_dv          = data_valid.read();
        bool next_p1v         = pdest1_valid.read();
        bool next_p2v         = pdest2_valid.read();
        bool next_hsftr       = have_sent_first_tlb_req.read();
        bool next_xtval       = atom_override_xtval.read();
        uint8_t cur_std_cnt   = std_cnt.read();
        uint8_t added_std_cnt = 0;

        for (size_t i = 0; i < 2; ++i) {
            if (std_in[i].valid) {
                ++added_std_cnt;
                uint8_t u_idx = static_cast<uint8_t>((std_in[i].fuOpType >> 7) & 0x3u);
                if (u_idx == 0)      next_rd_l  = std_in[i].data;
                else if (u_idx == 1) next_rs2_l = std_in[i].data;
                else if (u_idx == 2) next_rd_h  = std_in[i].data;
                else                 next_rs2_h = std_in[i].data;
            }
        }
        uint8_t new_std_cnt = static_cast<uint8_t>((cur_std_cnt + added_std_cnt) & 0x7u);

        // AtomicsUnit.scala:181-187 (evaluates registered stdCnt!)
        const uint8_t req_std_cnt = is_amocas_q ? 4u : (is_amocas_not_q ? 2u : 1u);
        if (!next_dv) {
            next_dv = (state != State::Invalid) && (cur_std_cnt == req_std_cnt);
        }

        if (in_fire) {
            uint8_t sta_uop_idx = static_cast<uint8_t>((in.fuOpType >> 7) & 0x3u);
            if (sta_uop_idx == 0) {
                next_p1v    = true;
                next_pdest1 = in.pdest;
            } else if (sta_uop_idx == 2) {
                next_p2v    = true;
                next_pdest2 = in.pdest;
            }
        }

        // DTLB request (AtomicsUnit.scala:494-502)
        dtlb_req = L1TlbReq{};
        if (state == State::TlbAndFlushSbReq) {
            dtlb_req.valid       = true;
            dtlb_req.vaddr       = rs1 & ((1ULL << 50) - 1ULL);
            dtlb_req.fullva      = rs1;
            dtlb_req.checkfullva = true;
            dtlb_req.cmd         = is_lr ? 0x4u : 0x5u; // TlbCmd.atom_read / atom_write
            dtlb_req.robIdx      = uop.robIdx;
        }

        // Sbuffer flush request (AtomicsUnit.scala:505-509)
        flush_sbuffer_valid = !sbuffer_empty &&
            (state == State::TlbAndFlushSbReq || state == State::Pm || state == State::WaitFlushSbResp);

        // DCache request (AtomicsUnit.scala:544-614)
        dcache_req = AtomicDCacheReq{};
        dcache_req.cmd   = lookupAmoCmd(op7);
        dcache_req.addr  = paddr & 0xFFFFFFFFFFFFULL;
        dcache_req.vaddr = rs1 & ((1ULL << 50) - 1ULL);
        const uint64_t eff_rs2_lo = is_amocas ? rs2_l : rd_l;
        genWdataAMO(eff_rs2_lo, rs2_h, amo_sz, dcache_req.amo_data, dcache_req.amo_data_hi);
        genWdataAMO(rd_l, rd_h, amo_sz, dcache_req.amo_cmp, dcache_req.amo_cmp_hi);
        dcache_req.amo_mask = genWmaskAMO(paddr, amo_sz);
        dcache_req.valid    = (state == State::CacheReq) &&
                              ((dcache_req.cmd == MemOpCmd::M_XLR) ? !dcache_block_lr : data_valid.read());

        // Writeback output (AtomicsUnit.scala:516-542 & AtomicsUnit.sv:1101)
        const bool state_sta_wb = (state == State::Finish || state == State::Finish2);
        const bool pdest_ok     = (state == State::Finish2) ? pdest2_valid.read() : pdest1_valid.read();
        const bool to_rob_valid = out_valid.read() && pdest_ok;

        wb_out = AmoWritebackOut{};
        wb_out.toRob_valid   = to_rob_valid;
        wb_out.robIdx        = uop.robIdx;
        wb_out.lqIdx         = uop.lqIdx;
        wb_out.exceptionVec  = excp_vec;
        wb_out.isMMIO        = is_mmio;
        wb_out.isRVC         = uop.isRVC;
        wb_out.paddr         = paddr & 0xFFFFFFFFFFFFULL;
        wb_out.vaddr         = rs1 & ((1ULL << 50) - 1ULL);
        wb_out.toIntRf_valid = state_sta_wb;
        wb_out.pdest         = (state == State::Finish2) ? pdest2 : pdest1;
        wb_out.data          = (state == State::Finish2) ? resp_data_hi : resp_data;

        // ExceptionInfo output (AtomicsUnit.scala:467-477)
        excp_info = MemExceptionInfoBundle{};
        excp_info.valid             = atom_override_xtval.read();
        excp_info.robIdx            = uop.robIdx;
        excp_info.vaddr             = rs1;
        excp_info.gpaddr            = gpaddr & ((1ULL << 50) - 1ULL);
        excp_info.isForVSnonLeafPTE = is_for_vs_nonleaf;
        excp_info.exceptionVec      = excp_vec;
        excp_info.vaNeedExt         = false;
        excp_info.isHyper           = false;
        excp_info.uopIdx            = 0;
        excp_info.vl                = 0;
        excp_info.vstart            = 0;

        auto resetFSM = [&]() {
            next_state  = State::Invalid;
            next_ov     = false;
            next_dv     = false;
            new_std_cnt = 0;
            next_p1v    = false;
            next_p2v    = false;
        };

        switch (state) {
        case State::Invalid:
            if (in_fire) {
                next_uop   = in;
                next_rs1   = in.src0;
                next_state = State::TlbAndFlushSbReq;
                next_hsftr = false;
            }
            break;

        case State::TlbAndFlushSbReq:
            // Do not accept TLB resp in the first cycle (AtomicsUnit.scala:250-255)
            next_hsftr = true;
            if (dtlb_resp.valid && have_sent_first_tlb_req.read()) {
                next_paddr             = dtlb_resp.paddr;
                next_gpaddr            = dtlb_resp.gpaddr;
                next_rs1               = dtlb_resp.fullva;
                next_is_for_vs_nonleaf = dtlb_resp.isForVSnonLeafPTE;

                bool addr_aligned = true;
                if (amo_sz == 1)      addr_aligned = ((rs1 & 0x1ULL) == 0ULL);
                else if (amo_sz == 2) addr_aligned = ((rs1 & 0x3ULL) == 0ULL);
                else if (amo_sz == 3) addr_aligned = ((rs1 & 0x7ULL) == 0ULL);
                else if (amo_sz == 4) addr_aligned = ((rs1 & 0xFULL) == 0ULL);

                uint32_t ev = excp_vec;
                // Clear & rewrite the 8 TLB/align exception bits exactly like AtomicsUnit.scala:268-278
                constexpr uint32_t TlbClearMask =
                    (1u << ExcpIdx::loadAddrMisaligned) |
                    (1u << ExcpIdx::storeAddrMisaligned) |
                    (1u << ExcpIdx::storePageFault) |
                    (1u << ExcpIdx::loadPageFault) |
                    (1u << ExcpIdx::storeAccessFault) |
                    (1u << ExcpIdx::loadAccessFault) |
                    (1u << ExcpIdx::storeGuestPageFault) |
                    (1u << ExcpIdx::loadGuestPageFault) |
                    (1u << ExcpIdx::breakPoint);
                ev &= ~TlbClearMask;
                if (!addr_aligned && is_lr)  ev |= (1u << ExcpIdx::loadAddrMisaligned);
                if (!addr_aligned && !is_lr) ev |= (1u << ExcpIdx::storeAddrMisaligned);
                if (dtlb_resp.pf_st)         ev |= (1u << ExcpIdx::storePageFault);
                if (dtlb_resp.pf_ld)         ev |= (1u << ExcpIdx::loadPageFault);
                if (dtlb_resp.af_st)         ev |= (1u << ExcpIdx::storeAccessFault);
                if (dtlb_resp.af_ld)         ev |= (1u << ExcpIdx::loadAccessFault);
                if (dtlb_resp.gpf_st)        ev |= (1u << ExcpIdx::storeGuestPageFault);
                if (dtlb_resp.gpf_ld)        ev |= (1u << ExcpIdx::loadGuestPageFault);
                next_excp_vec = ev;

                if (!dtlb_resp.miss) {
                    next_pbmt_reg = dtlb_resp.pbmt & 0x3u;
                    if (!addr_aligned) {
                        next_state = State::Finish;
                        next_ov    = true;
                        next_xtval = true;
                    } else {
                        next_state = State::Pm;
                    }
                }
            }
            break;

        case State::Pm: {
            const bool pbmt_io  = (pbmt_reg == 2u);
            const bool pbmt_nc  = (pbmt_reg == 1u);
            const bool pbmt_pma = (pbmt_reg == 0u);
            next_is_mmio = pbmt_io || (pbmt_pma && pmp_resp.mmio);

            constexpr uint32_t VaExcpMask =
                (1u << ExcpIdx::storePageFault) |
                (1u << ExcpIdx::loadPageFault) |
                (1u << ExcpIdx::storeGuestPageFault) |
                (1u << ExcpIdx::loadGuestPageFault) |
                (1u << ExcpIdx::storeAccessFault) |
                (1u << ExcpIdx::loadAccessFault);
            const bool exception_va         = ((excp_vec & VaExcpMask) != 0u);
            const bool exception_pa_mmio_nc = pmp_resp.mmio || pbmt_io || pbmt_nc;
            const bool exception_pa         = pmp_resp.st || pmp_resp.ld || exception_pa_mmio_nc;

            uint32_t ev = excp_vec;
            if ((pmp_resp.ld || exception_pa_mmio_nc) && is_lr) {
                ev |= (1u << ExcpIdx::loadAccessFault);
            }
            if (pmp_resp.st || ((pmp_resp.ld || exception_pa_mmio_nc) && !is_lr)) {
                ev |= (1u << ExcpIdx::storeAccessFault);
            }
            next_excp_vec = ev;

            if (exception_va || exception_pa) {
                next_state = State::Finish;
                next_ov    = true;
                next_xtval = true;
            } else {
                next_state = sbuffer_empty ? State::CacheReq : State::WaitFlushSbResp;
            }
            break;
        }

        case State::WaitFlushSbResp:
            if (sbuffer_empty) {
                next_state = State::CacheReq;
            }
            break;

        case State::CacheReq:
            if (dcache_req.valid && dcache_req_ready) {
                next_state = State::CacheResp;
            }
            break;

        case State::CacheResp:
            if (dcache_resp.valid) {
                if (dcache_resp.miss) {
                    if (dcache_resp.replay) {
                        next_state = State::CacheReq;
                    }
                } else {
                    next_dc_resp_lo      = dcache_resp.data;
                    next_dc_resp_hi      = dcache_resp.data_hi;
                    next_dc_resp_denied  = dcache_resp.tl_denied || dcache_resp.error;
                    next_dc_resp_corrupt = dcache_resp.tl_corrupt;
                    next_state           = State::CacheRespLatch;
                }
            }
            break;

        case State::CacheRespLatch: {
            const __uint128_t raw128 = (static_cast<__uint128_t>(dc_resp_hi) << 64) |
                                       static_cast<__uint128_t>(dc_resp_lo);
            const uint8_t sh = static_cast<uint8_t>((paddr & 0x7ULL) << 3);
            const __uint128_t sel128 = raw128 >> sh;
            const uint64_t sel_lo = static_cast<uint64_t>(sel128);
            const uint64_t sel_hi = static_cast<uint64_t>(sel128 >> 64);

            if (is_sc) {
                next_resp_data    = dc_resp_lo;
                next_resp_data_hi = 0ULL;
            } else {
                switch (amo_sz) {
                case 0:
                    next_resp_data    = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(sel_lo & 0xFFULL)));
                    next_resp_data_hi = (next_resp_data >> 63) ? ~0ULL : 0ULL;
                    break;
                case 1:
                    next_resp_data    = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int16_t>(sel_lo & 0xFFFFULL)));
                    next_resp_data_hi = (next_resp_data >> 63) ? ~0ULL : 0ULL;
                    break;
                case 2:
                    next_resp_data    = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(sel_lo & 0xFFFFFFFFULL)));
                    next_resp_data_hi = (next_resp_data >> 63) ? ~0ULL : 0ULL;
                    break;
                case 3:
                    next_resp_data    = sel_lo;
                    next_resp_data_hi = (sel_lo >> 63) ? ~0ULL : 0ULL;
                    break;
                case 4:
                default:
                    next_resp_data    = sel_lo;
                    next_resp_data_hi = sel_hi;
                    break;
                }
            }

            if ((dc_resp_denied || dc_resp_corrupt) && cache_error_enable) {
                uint32_t ev = excp_vec;
                ev &= ~((1u << ExcpIdx::loadAccessFault) | (1u << ExcpIdx::storeAccessFault) | (1u << ExcpIdx::hardwareError));
                if (is_lr && dc_resp_denied)   ev |= (1u << ExcpIdx::loadAccessFault);
                if (!is_lr && dc_resp_denied)  ev |= (1u << ExcpIdx::storeAccessFault);
                if (dc_resp_corrupt && !dc_resp_denied) ev |= (1u << ExcpIdx::hardwareError);
                next_excp_vec = ev;
            }

            next_state = State::Finish;
            next_ov    = true;
            break;
        }

        case State::Finish:
            if (to_rob_valid) {
                if (is_amocas_q) {
                    next_state = State::Finish2;
                    next_ov    = true;
                } else if (is_amocas_not_q) {
                    next_state = State::ExtraWb;
                    next_ov    = true;
                } else {
                    resetFSM();
                }
            }
            break;

        case State::Finish2:
            if (to_rob_valid) {
                next_state = State::ExtraWb2;
            }
            break;

        case State::ExtraWb2:
            if (to_rob_valid) {
                next_state = State::ExtraWb;
            }
            break;

        case State::ExtraWb:
            if (to_rob_valid) {
                resetFSM();
            }
            break;
        }

        // AtomicsUnit.scala:451-453
        if (redirect.valid) {
            next_xtval = false;
        }

        out_valid.write(next_ov);
        data_valid.write(next_dv);
        pdest1_valid.write(next_p1v);
        pdest2_valid.write(next_p2v);
        std_cnt.write(new_std_cnt);
        have_sent_first_tlb_req.write(next_hsftr);
        atom_override_xtval.write(next_xtval);
    }

    void posedge(bool in_reset = false) {
        fb_valid_pipe.posedge();
        fb_rob_reg.posedge();
        fb_sq_reg.posedge();
        fb_lq_reg.posedge();
        uop               = next_uop;
        rs1               = next_rs1;
        rd_l              = next_rd_l;
        rs2_l             = next_rs2_l;
        rd_h              = next_rd_h;
        rs2_h             = next_rs2_h;
        pdest1            = next_pdest1;
        pdest2            = next_pdest2;
        paddr             = next_paddr;
        gpaddr            = next_gpaddr;
        is_for_vs_nonleaf = next_is_for_vs_nonleaf;
        pbmt_reg          = next_pbmt_reg;
        dc_resp_lo        = next_dc_resp_lo;
        dc_resp_hi        = next_dc_resp_hi;
        dc_resp_denied    = next_dc_resp_denied;
        dc_resp_corrupt   = next_dc_resp_corrupt;
        resp_data         = next_resp_data;
        resp_data_hi      = next_resp_data_hi;
        is_mmio           = next_is_mmio;

        if (in_reset) {
            reset();
        } else {
            state    = next_state;
            excp_vec = next_excp_vec;
            out_valid.posedge();
            data_valid.posedge();
            pdest1_valid.posedge();
            pdest2_valid.posedge();
            std_cnt.posedge();
            have_sent_first_tlb_req.posedge();
            atom_override_xtval.posedge();
        }
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_MEM_ATOMICS_HH__
