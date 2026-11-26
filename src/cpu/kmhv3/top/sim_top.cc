#include "cpu/kmhv3/top/sim_top.hh"

#include <dlfcn.h>
#include <algorithm>
#include <cassert>
#include <cinttypes>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

namespace gem5::kmhv3 {

namespace {

inline RtlRedirect toRtlRedirect(const BackendRedirect& b) noexcept {
    RtlRedirect r{};
    r.isRVC       = b.isRVC;
    r.robIdx      = b.robIdx;
    r.ftqIdx      = b.ftqIdx;
    r.ftqOffset   = b.ftqOffset;
    r.level       = (b.level == RedirectLevel::Flush) ? 1u : 0u;
    r.interrupt   = b.interrupt;
    r.isMisPred   = b.isMisPred;
    r.taken       = b.taken;
    r.canTrain    = b.canTrain;
    r.branchType  = b.branchType;
    r.rasAction   = b.rasAction;
    r.pc          = b.pc;
    r.target      = b.target;
    r.fullTarget  = b.fullTarget;
    r.backendIAF  = b.backendIAF;
    r.backendIPF  = b.backendIPF;
    r.backendIGPF = b.backendIGPF;
    r.satpFlush   = b.satpFlush;
    r.stFtqIdx    = b.stFtqIdx;
    r.stFtqOffset = b.stFtqOffset;
    r.stIsRVC     = b.stIsRVC;
    r.debugIsCtrl = b.debugIsCtrl;
    r.debugIsMemVio = b.debugIsMemVio;
    return r;
}

inline BackendRedirect toBackendRedirect(const RtlRedirect& r) noexcept {
    BackendRedirect b{};
    b.isRVC       = r.isRVC;
    b.robIdx      = r.robIdx;
    b.ftqIdx      = r.ftqIdx;
    b.ftqOffset   = r.ftqOffset;
    b.level       = r.flushItself() ? RedirectLevel::Flush : RedirectLevel::FlushAfter;
    b.interrupt   = r.interrupt;
    b.isMisPred   = r.isMisPred;
    b.taken       = r.taken;
    b.canTrain    = r.canTrain;
    b.branchType  = r.branchType;
    b.rasAction   = r.rasAction;
    b.pc          = r.pc;
    b.target      = r.target;
    b.fullTarget  = r.fullTarget;
    b.backendIAF  = r.backendIAF;
    b.backendIPF  = r.backendIPF;
    b.backendIGPF = r.backendIGPF;
    b.satpFlush   = r.satpFlush;
    b.stFtqIdx    = r.stFtqIdx;
    b.stFtqOffset = r.stFtqOffset;
    b.stIsRVC     = r.stIsRVC;
    b.debugIsCtrl = r.debugIsCtrl;
    b.debugIsMemVio = r.debugIsMemVio;
    return b;
}

inline RobPtr352 toMemRobPtr(const RobPtr& p) noexcept {
    return RobPtr352{p.flag, static_cast<uint16_t>(p.value)};
}
inline RobPtr fromMemRobPtr(const RobPtr352& p) noexcept {
    return RobPtr{p.flag, static_cast<uint32_t>(p.value)};
}
inline LqPtr120 toMemLqPtr(const LqPtr& p) noexcept {
    return LqPtr120{p.flag, static_cast<uint8_t>(p.value)};
}
inline LqPtr fromMemLqPtr(const LqPtr120& p) noexcept {
    return LqPtr{p.flag, static_cast<uint32_t>(p.value)};
}
inline FtqPtr64 toMemFtqPtr(const FtqPtr& p) noexcept {
    return FtqPtr64{p.flag, static_cast<uint8_t>(p.value)};
}
inline FtqPtr fromMemFtqPtr(const FtqPtr64& p) noexcept {
    return FtqPtr{p.flag, static_cast<uint32_t>(p.value)};
}
inline MultiFlagSqPtr toMemSqPtr(bool first_flag, bool second_flag, uint8_t value) noexcept {
    MultiFlagSqPtr s{};
    s.first_flag  = first_flag;
    s.second_flag = second_flag;
    s.value       = static_cast<uint8_t>(value & 0x3Fu);
    return s;
}
inline MultiFlagSqPtr sqPtr128ToMemSqPtr(const SqPtr& p) noexcept {
    MultiFlagSqPtr s{};
    uint8_t val7  = static_cast<uint8_t>(p.value & 0x7Fu);
    s.first_flag  = p.flag;
    s.second_flag = static_cast<uint8_t>((val7 >> 6) & 1u);
    s.value       = static_cast<uint8_t>(val7 & 0x3Fu);
    return s;
}
inline SqPtr memSqPtrToSqPtr128(const MultiFlagSqPtr& s) noexcept {
    uint32_t upper = (s.second_flag & 1u) ? 64u : 0u;
    return SqPtr{s.first_flag, upper + static_cast<uint32_t>(s.value & 0x3Fu)};
}

// Rocket-Chip TLArbiter helper matching TLXbar_5.sv / TLXbar_6.sv (~readys_mask, MSB N-1 down to 0)
template <size_t N>
inline int rrSelectLowestFirst(const std::array<bool, N>& req, uint8_t mask) noexcept {
    uint8_t unmasked = static_cast<uint8_t>(~mask) & static_cast<uint8_t>((1u << N) - 1u);
    for (int i = static_cast<int>(N) - 1; i >= 0; --i) {
        if (req[static_cast<size_t>(i)] && ((unmasked >> i) & 1u) != 0u) return i;
    }
    for (int i = static_cast<int>(N) - 1; i >= 0; --i) {
        if (req[static_cast<size_t>(i)]) return i;
    }
    return -1;
}

template <size_t N>
inline uint8_t rrUpdateMask(int winner) noexcept {
    if (winner < 0) return static_cast<uint8_t>((1u << N) - 1u);
    return static_cast<uint8_t>((((1u << N) - 1u) << winner) & ((1u << N) - 1u));
}

inline bool tlDHasData(uint8_t opcode) noexcept {
    return opcode == 1u /* AccessAckData */ || opcode == 5u /* GrantData */;
}

inline bool isVecLoadInst(uint32_t raw_inst) noexcept {
    // Matches RiscvInst.scala:88-91: OPCODE5Bit === LOAD_FP (0b00001 -> 0x07) && (WIDTH === 0 || WIDTH(2) === 1)
    if ((raw_inst & 0x7Fu) != 0x07u) return false;
    uint32_t width = (raw_inst >> 12) & 0x7u;
    return (width == 0u) || ((width & 0x4u) != 0u);
}

inline bool isCounterOrCustomSkipCsr(uint32_t raw_inst) noexcept {
    if ((raw_inst & 0x7Fu) != 0x73u) return false;
    uint32_t f3 = (raw_inst >> 12) & 0x7u;
    if (f3 == 0u || f3 == 4u) return false;
    uint32_t csr = (raw_inst >> 20) & 0xFFFu;
    if ((csr >= 0xB00u && csr <= 0xB1Fu) || (csr >= 0xC00u && csr <= 0xC1Fu)) return true;
    if ((csr >= 0x5C0u && csr <= 0x5FFu) || (csr >= 0x7C0u && csr <= 0x7FFu) ||
        (csr >= 0x9C0u && csr <= 0x9FFu) || (csr >= 0xCC0u && csr <= 0xCFFu)) {
        return true;
    }
    return false;
}

inline bool sameMemSfence(const MemSfenceBundle& a, const MemSfenceBundle& b) noexcept {
    return a.valid == b.valid && a.rs1 == b.rs1 && a.rs2 == b.rs2 &&
           a.addr == b.addr && a.id == b.id && a.flushPipe == b.flushPipe &&
           a.hv == b.hv && a.hg == b.hg;
}

inline bool sameMemTlbCsr(const MemTlbCsrBundle& a, const MemTlbCsrBundle& b) noexcept {
    return a.satp_mode == b.satp_mode && a.satp_asid == b.satp_asid &&
           a.satp_ppn == b.satp_ppn && a.satp_changed == b.satp_changed &&
           a.vsatp_mode == b.vsatp_mode && a.vsatp_asid == b.vsatp_asid &&
           a.vsatp_ppn == b.vsatp_ppn && a.vsatp_changed == b.vsatp_changed &&
           a.hgatp_mode == b.hgatp_mode && a.hgatp_vmid == b.hgatp_vmid &&
           a.hgatp_ppn == b.hgatp_ppn && a.hgatp_changed == b.hgatp_changed &&
           a.mbmc_BME == b.mbmc_BME && a.mbmc_CMODE == b.mbmc_CMODE &&
           a.mbmc_BCLEAR == b.mbmc_BCLEAR && a.mbmc_BMA == b.mbmc_BMA &&
           a.priv_mxr == b.priv_mxr && a.priv_sum == b.priv_sum &&
           a.priv_vmxr == b.priv_vmxr && a.priv_vsum == b.priv_vsum &&
           a.priv_virt == b.priv_virt && a.priv_virt_changed == b.priv_virt_changed &&
           a.priv_spvp == b.priv_spvp && a.priv_imode == b.priv_imode &&
           a.priv_dmode == b.priv_dmode && a.priv_debug == b.priv_debug &&
           a.mPBMTE == b.mPBMTE && a.hPBMTE == b.hPBMTE &&
           a.pmm_mseccfg == b.pmm_mseccfg && a.pmm_menvcfg == b.pmm_menvcfg &&
           a.pmm_henvcfg == b.pmm_henvcfg && a.pmm_hstatus == b.pmm_hstatus &&
           a.pmm_senvcfg == b.pmm_senvcfg;
}

inline bool sameCustomCsrCtrl(const CustomCsrCtrlBundle& a, const CustomCsrCtrlBundle& b) noexcept {
    return a.l1I_pf_enable == b.l1I_pf_enable && a.l2_pf_enable == b.l2_pf_enable &&
           a.l1D_pf_enable == b.l1D_pf_enable && a.l1D_pf_train_on_hit == b.l1D_pf_train_on_hit &&
           a.l1D_pf_enable_agt == b.l1D_pf_enable_agt && a.l1D_pf_enable_pht == b.l1D_pf_enable_pht &&
           a.l1D_pf_active_threshold == b.l1D_pf_active_threshold &&
           a.l1D_pf_active_stride == b.l1D_pf_active_stride &&
           a.l1D_pf_stride_enable == b.l1D_pf_stride_enable &&
           a.l2_pf_store_only == b.l2_pf_store_only && a.l2_pf_recv_enable == b.l2_pf_recv_enable &&
           a.l2_pf_pbop_enable == b.l2_pf_pbop_enable && a.l2_pf_vbop_enable == b.l2_pf_vbop_enable &&
           a.l2_pf_cdp_enable == b.l2_pf_cdp_enable &&
           a.l2_pf_delay_latency == b.l2_pf_delay_latency &&
           a.l1D_pf_stream_enable == b.l1D_pf_stream_enable &&
           a.sbuffer_timeout == b.sbuffer_timeout &&
           a.ldld_vio_check_enable == b.ldld_vio_check_enable &&
           a.cache_error_enable == b.cache_error_enable &&
           a.uncache_write_outstanding_enable == b.uncache_write_outstanding_enable &&
           a.power_down_enable == b.power_down_enable &&
           a.flush_l2_enable == b.flush_l2_enable &&
           a.distribute_csr_w_valid == b.distribute_csr_w_valid &&
           a.distribute_csr_w_addr == b.distribute_csr_w_addr &&
           a.distribute_csr_w_data == b.distribute_csr_w_data;
}

inline bool sameTlbToPtwReq(const TlbToPtwReq& a, const TlbToPtwReq& b) noexcept {
    return a.valid == b.valid && a.ready == b.ready && a.vpn == b.vpn &&
           a.s2xlate == b.s2xlate && a.getGpa == b.getGpa &&
           a.memidx_is_ld == b.memidx_is_ld && a.memidx_is_st == b.memidx_is_st &&
           a.memidx_idx == b.memidx_idx;
}

struct MemBlockCoreInputSnapshot {
    std::array<uint64_t, 3> lda_pc{};
    std::array<uint16_t, 2> vec_fuOpType{};
    std::array<bool, 2> vec_sq_f1{};
    std::array<bool, 2> vec_sq_f2{};
    std::array<uint8_t, 2> vec_sq_val{};
    std::array<uint8_t, 2> vec_numLsElem{};
    std::array<LqPtr, 2> vec_lqIdx{};
    MemSfenceBundle sfence{};
    MemTlbCsrBundle tlbCsr{};
    CustomCsrCtrlBundle csrCtrl{};
    bool pf_l2_enable = false;
    bool pf_l1D_enable = false;
    bool pf_l1D_train_on_hit = false;
    bool pf_l1D_enable_agt = false;
    bool pf_l1D_enable_pht = false;
    bool pf_l1D_enable_stride = false;
    bool pf_l1D_enable_stream = false;
    bool pf_l2_pf_store_only = false;
    bool pf_l2_tp_en = false;
    bool pf_l2_bop_en = false;
    bool pf_l2_pbop_en = false;
    bool pf_l2_vbop_en = false;
    bool flushSb = false;
    bool wfiReq = false;
    RobPtr352 lsq_pendingPtr{};
    bool itlb_req_valid = false;
    bool itlb_resp_ready = false;
    TlbToPtwReq itlb_req_bits{};
    std::array<L2ToL1HintBundle, 2> l2_hint{};
    bool l2_tlb_req_valid = false;
    uint64_t l2_tlb_req_vaddr = 0;
    bool l2_tlb_req_isPrefetch = false;
};

inline MemBlockCoreInputSnapshot captureMemBlockInputs(const MemBlock::IO& mb) noexcept {
    MemBlockCoreInputSnapshot s{};
    for (size_t i = 0; i < 3; ++i) {
        s.lda_pc[i] = mb.intIssue_lda[i].pc;
    }
    for (size_t i = 0; i < 2; ++i) {
        s.vec_fuOpType[i]  = mb.vecIssue[i].fuOpType;
        s.vec_sq_f1[i]     = mb.vecIssue[i].sqIdx_first_flag;
        s.vec_sq_f2[i]     = mb.vecIssue[i].sqIdx_second_flag;
        s.vec_sq_val[i]    = mb.vecIssue[i].sqIdx_value;
        s.vec_numLsElem[i] = mb.vecIssue[i].numLsElem;
        s.vec_lqIdx[i]     = mb.vecIssue[i].lqIdx;
    }
    s.sfence  = mb.sfence;
    s.tlbCsr  = mb.tlbCsr;
    s.csrCtrl = mb.csrCtrl;
    s.pf_l2_enable         = mb.pf_l2_enable;
    s.pf_l1D_enable        = mb.pf_l1D_enable;
    s.pf_l1D_train_on_hit  = mb.pf_l1D_train_on_hit;
    s.pf_l1D_enable_agt    = mb.pf_l1D_enable_agt;
    s.pf_l1D_enable_pht    = mb.pf_l1D_enable_pht;
    s.pf_l1D_enable_stride = mb.pf_l1D_enable_stride;
    s.pf_l1D_enable_stream = mb.pf_l1D_enable_stream;
    s.pf_l2_pf_store_only  = mb.pf_l2_pf_store_only;
    s.pf_l2_tp_en          = mb.pf_l2_tp_en;
    s.pf_l2_bop_en         = mb.pf_l2_bop_en;
    s.pf_l2_pbop_en        = mb.pf_l2_pbop_en;
    s.pf_l2_vbop_en        = mb.pf_l2_vbop_en;
    s.flushSb        = mb.flushSb;
    s.wfiReq         = mb.wfiReq;
    s.lsq_pendingPtr = mb.lsq_pendingPtr;
    s.itlb_req_valid  = mb.itlb_req_valid;
    s.itlb_resp_ready = mb.itlb_resp_ready;
    s.itlb_req_bits   = mb.itlb_req_bits;
    s.l2_hint         = mb.l2_hint;
    s.l2_tlb_req_valid = mb.l2_tlb_req.req_valid;
    if (mb.l2_tlb_req.req_valid) {
        s.l2_tlb_req_vaddr      = mb.l2_tlb_req.req_vaddr;
        s.l2_tlb_req_isPrefetch = mb.l2_tlb_req.req_isPrefetch;
    }
    return s;
}

inline bool sameMemBlockInputs(const MemBlockCoreInputSnapshot& a,
                               const MemBlockCoreInputSnapshot& b) noexcept {
    if (a.lda_pc != b.lda_pc) return false;
    if (a.vec_fuOpType != b.vec_fuOpType || a.vec_sq_f1 != b.vec_sq_f1 ||
        a.vec_sq_f2 != b.vec_sq_f2 || a.vec_sq_val != b.vec_sq_val ||
        a.vec_numLsElem != b.vec_numLsElem ||
        a.vec_lqIdx[0] != b.vec_lqIdx[0] || a.vec_lqIdx[1] != b.vec_lqIdx[1]) return false;
    if (!sameMemSfence(a.sfence, b.sfence) ||
        !sameMemTlbCsr(a.tlbCsr, b.tlbCsr) ||
        !sameCustomCsrCtrl(a.csrCtrl, b.csrCtrl)) return false;
    if (a.pf_l2_enable != b.pf_l2_enable || a.pf_l1D_enable != b.pf_l1D_enable ||
        a.pf_l1D_train_on_hit != b.pf_l1D_train_on_hit ||
        a.pf_l1D_enable_agt != b.pf_l1D_enable_agt ||
        a.pf_l1D_enable_pht != b.pf_l1D_enable_pht ||
        a.pf_l1D_enable_stride != b.pf_l1D_enable_stride ||
        a.pf_l1D_enable_stream != b.pf_l1D_enable_stream ||
        a.pf_l2_pf_store_only != b.pf_l2_pf_store_only ||
        a.pf_l2_tp_en != b.pf_l2_tp_en ||
        a.pf_l2_bop_en != b.pf_l2_bop_en ||
        a.pf_l2_pbop_en != b.pf_l2_pbop_en ||
        a.pf_l2_vbop_en != b.pf_l2_vbop_en) return false;
    if (a.flushSb != b.flushSb || a.wfiReq != b.wfiReq ||
        a.lsq_pendingPtr != b.lsq_pendingPtr) return false;
    if (a.itlb_req_valid != b.itlb_req_valid ||
        a.itlb_resp_ready != b.itlb_resp_ready ||
        !sameTlbToPtwReq(a.itlb_req_bits, b.itlb_req_bits)) return false;
    for (size_t i = 0; i < 2; ++i) {
        if (a.l2_hint[i].valid != b.l2_hint[i].valid ||
            a.l2_hint[i].sourceId != b.l2_hint[i].sourceId ||
            a.l2_hint[i].isKeyword != b.l2_hint[i].isKeyword) return false;
    }
    if (a.l2_tlb_req_valid != b.l2_tlb_req_valid) return false;
    if (a.l2_tlb_req_valid &&
        (a.l2_tlb_req_vaddr != b.l2_tlb_req_vaddr ||
         a.l2_tlb_req_isPrefetch != b.l2_tlb_req_isPrefetch)) return false;
    return true;
}

inline bool hasStep4ActiveSignals(const MemBlock::IO& mb) noexcept {
    if (mb.redirect.valid) return true;
    for (const auto& ld : mb.intIssue_lda) if (ld.valid) return true;
    for (const auto& st : mb.intIssue_sta) if (st.valid) return true;
    for (const auto& sd : mb.intIssue_std) if (sd.valid) return true;
    for (const auto& vi : mb.vecIssue)     if (vi.valid) return true;
    for (const auto& eq : mb.enqLsq_req) {
        if (eq.valid || eq.needAlloc != 0 || eq.iqAccept) return true;
    }
    for (const bool wv : mb.wakeupToLRQ_valid) if (wv) return true;
    return false;
}

} // namespace

// =========================================================================
// XSCore Implementation (1:1 XSCore.scala)
// =========================================================================

XSCore::XSCore()
    : frontend(std::make_unique<Frontend>(DefaultConfigParams::FlashResetVector)),
      ctrlblock(std::make_unique<CtrlBlock>()),
      backend(std::make_unique<Backend>()),
      memblock(std::make_unique<MemBlock>()),
      in_reset(true) {
    frontend->setFastCoreMode(true);
    reset(true);
}

XSCore::~XSCore() = default;

void XSCore::reset(bool rst) {
    in_reset = rst;
    frontend->reset(rst);
    ctrlblock->reset(rst);
    backend->reset(rst);
    memblock->reset(rst);
    if (rst) {
        fb_icache_a.reset();
        fb_icache_d.reset();
        fb_iuncache_a.reset();
        fb_iuncache_d.reset();
        fb_ictrl_a.reset();
        fb_ictrl_d.reset();
    }
}

void XSCore::wireBackendAndMemToCtrl() {
    auto& fe = frontend->io;
    auto& cb = *ctrlblock;
    auto& be = backend->io;
    auto& mb = memblock->io;

    cb.io_fromTop_hartId = io_hartId;

    // 1. Frontend -> CtrlBlock (cfVec[0..7], fromFtq, gpAddrMem, wfiSafe)
    for (size_t i = 0; i < CtrlBlock::DecodeWidth; ++i) {
        const auto& cf = fe.cfVec[i];
        cb.io_frontend_cfVec_valid[i] = cf.valid;
        DecodeInUop u{};
        u.instr = cf.instr;
        u.pc    = cf.pc;
        u.foldpc = cf.foldpc;
        uint32_t exc = 0;
        if (cf.exceptionVec_1)  exc |= (1u << 1);
        if (cf.exceptionVec_2)  exc |= (1u << 2);
        if (cf.exceptionVec_12) exc |= (1u << 12);
        if (cf.exceptionVec_19) exc |= (1u << 19);
        if (cf.exceptionVec_20) exc |= (1u << 20);
        u.exceptionVec            = exc;
        u.satpFlushFirstFetchFault = cf.satpFlushFirstFetchFault;
        u.isFetchMalAddr          = cf.backendException;
        u.trigger                 = cf.trigger;
        u.isRVC                   = cf.isRvc;
        u.pd.isRVC                = cf.isRvc;
        u.fixedTaken              = cf.fixedTaken;
        u.predTaken               = cf.predTaken;
        u.pred_taken              = cf.predTaken;
        u.crossPageIPFFix         = cf.crossPageIPFFix;
        u.ftqPtr                  = FtqPtr{cf.ftqPtr_flag, cf.ftqPtr_value};
        u.ftqOffset               = cf.ftqOffset;
        u.isLastInFtqEntry        = cf.isLastInFtqEntry;
        u.vtype                   = RtlVType{cf.vtype.illegal, cf.vtype.vma, cf.vtype.vta, cf.vtype.vsew, cf.vtype.vlmul};
        u.specvtype               = RtlVType{cf.specvtype.illegal, cf.specvtype.vma, cf.specvtype.vta, cf.specvtype.vsew, cf.specvtype.vlmul};
        cb.io_frontend_cfVec_bits[i] = u;
    }

    cb.io_frontend_fromFtq_wen          = fe.fromFtq_wen;
    cb.io_frontend_fromFtq_ftqIdx       = fe.fromFtq_ftqIdx;
    cb.io_frontend_fromFtq_startPc_addr = fe.fromFtq_startPc_addr;

    cb.io_frontend_fromIfu_gpAddrMem_wen                     = fe.fromIfu_gpAddrMem_wen;
    cb.io_frontend_fromIfu_gpAddrMem_waddr                   = fe.fromIfu_gpAddrMem_waddr;
    cb.io_frontend_fromIfu_gpAddrMem_wdata.gpaddr            = fe.fromIfu_gpAddrMem_wdata_gpaddr;
    cb.io_frontend_fromIfu_gpAddrMem_wdata.isForVSnonLeafPTE = fe.fromIfu_gpAddrMem_wdata_isForVSnonLeafPTE;
    cb.io_frontend_wfi_wfiSafe                               = fe.wfi_wfiSafe;

    // 2. Backend CSR / Decode / Resolve / WB / Scheduler -> CtrlBlock
    cb.io_csrCtrl.lvpred_timeout                   = be.customCtrl.lvpred_timeout;
    cb.io_csrCtrl.lvpred_disable                   = be.customCtrl.lvpred_disable;
    cb.io_csrCtrl.no_spec_load                     = be.customCtrl.no_spec_load;
    cb.io_csrCtrl.storeset_wait_store              = be.customCtrl.storeset_wait_store;
    cb.io_csrCtrl.distribute_csr_w_valid           = be.customCtrl.distribute_csr_w_valid;
    cb.io_csrCtrl.distribute_csr_w_bits_addr       = be.customCtrl.distribute_csr_w_addr;
    cb.io_csrCtrl.distribute_csr_w_bits_data       = be.customCtrl.distribute_csr_w_data;
    cb.io_csrCtrl.singlestep                       = be.customCtrl.singlestep;
    cb.io_csrCtrl.fsIsOff                          = be.customCtrl.fsIsOff;
    cb.io_csrCtrl.vsIsOff                          = be.customCtrl.vsIsOff;
    cb.io_csrCtrl.fusion_enable                    = be.customCtrl.fusion_enable;
    cb.io_csrCtrl.wfi_enable                       = be.customCtrl.wfi_enable;

    cb.io_fromCSR_toDecode.illegalInst_sfenceVMA   = be.csrToDecode.illegalInst_sfenceVMA;
    cb.io_fromCSR_toDecode.illegalInst_sfencePart  = be.csrToDecode.illegalInst_sfencePart;
    cb.io_fromCSR_toDecode.illegalInst_hfenceGVMA  = be.csrToDecode.illegalInst_hfenceGVMA;
    cb.io_fromCSR_toDecode.illegalInst_hfenceVVMA  = be.csrToDecode.illegalInst_hfenceVVMA;
    cb.io_fromCSR_toDecode.illegalInst_hlsv        = be.csrToDecode.illegalInst_hlsv;
    cb.io_fromCSR_toDecode.illegalInst_fsIsOff     = be.csrToDecode.illegalInst_fsIsOff;
    cb.io_fromCSR_toDecode.illegalInst_vsIsOff     = be.csrToDecode.illegalInst_vsIsOff;
    cb.io_fromCSR_toDecode.illegalInst_wfi         = be.csrToDecode.illegalInst_wfi;
    cb.io_fromCSR_toDecode.illegalInst_wrs_nto     = be.csrToDecode.illegalInst_wrs_nto;
    cb.io_fromCSR_toDecode.illegalInst_frm         = be.csrToDecode.illegalInst_frm;
    cb.io_fromCSR_toDecode.illegalInst_cboZ        = be.csrToDecode.illegalInst_cboZ;
    cb.io_fromCSR_toDecode.illegalInst_cboCF       = be.csrToDecode.illegalInst_cboCF;
    cb.io_fromCSR_toDecode.illegalInst_cboI        = be.csrToDecode.illegalInst_cboI;
    cb.io_fromCSR_toDecode.virtualInst_sfenceVMA   = be.csrToDecode.virtualInst_sfenceVMA;
    cb.io_fromCSR_toDecode.virtualInst_sfencePart  = be.csrToDecode.virtualInst_sfencePart;
    cb.io_fromCSR_toDecode.virtualInst_hfence      = be.csrToDecode.virtualInst_hfence;
    cb.io_fromCSR_toDecode.virtualInst_hlsv        = be.csrToDecode.virtualInst_hlsv;
    cb.io_fromCSR_toDecode.virtualInst_wfi         = be.csrToDecode.virtualInst_wfi;
    cb.io_fromCSR_toDecode.virtualInst_wrs_nto     = be.csrToDecode.virtualInst_wrs_nto;
    cb.io_fromCSR_toDecode.virtualInst_cboZ        = be.csrToDecode.virtualInst_cboZ;
    cb.io_fromCSR_toDecode.virtualInst_cboCF       = be.csrToDecode.virtualInst_cboCF;
    cb.io_fromCSR_toDecode.virtualInst_cboI        = be.csrToDecode.virtualInst_cboI;
    cb.io_fromCSR_toDecode.special_cboI2F          = be.csrToDecode.special_cboI2F;

    cb.io_fromCSR_instrAddrTransType_sv39 = be.instrAddrTransType_sv39;
    cb.io_fromCSR_instrAddrTransType_sv48 = be.instrAddrTransType_sv48;

    const auto csr_state = backend->getDifftestCSRState();
    cb.io_fromCSR_traceCSR_currentPriv = static_cast<uint8_t>(csr_state.privilegeMode & 0x3u);
    cb.io_fromCSR_traceCSR_mstatus     = csr_state.mstatus;
    cb.io_fromCSR_traceCSR_cause       = (csr_state.privilegeMode == 1) ? csr_state.scause : csr_state.mcause;
    cb.io_fromCSR_traceCSR_tval        = (csr_state.privilegeMode == 1) ? csr_state.stval  : csr_state.mtval;

    cb.io_toDecode_vstart = be.vstart;
    cb.io_toDecode_vsetvlVType.illegal = ((be.vsetvlVType >> 63) & 1ULL) != 0ULL;
    cb.io_toDecode_vsetvlVType.vma     = ((be.vsetvlVType >> 7) & 1ULL) != 0ULL;
    cb.io_toDecode_vsetvlVType.vta     = ((be.vsetvlVType >> 6) & 1ULL) != 0ULL;
    cb.io_toDecode_vsetvlVType.vsew    = static_cast<uint8_t>((be.vsetvlVType >> 3) & 0x7ULL);
    cb.io_toDecode_vsetvlVType.vlmul   = static_cast<uint8_t>(be.vsetvlVType & 0x7ULL);

    for (size_t b = 0; b < 3; ++b) {
        const auto& br = be.bjuResolve[b];
        RtlResolve rr{};
        rr.valid       = br.valid;
        rr.ftqIdx      = br.ftqIdx;
        rr.ftqOffset   = br.ftqOffset;
        rr.taken       = br.taken;
        rr.mispredict  = br.mispredict;
        rr.branchType  = br.branchType;
        rr.rasAction   = br.rasAction;
        rr.target_addr = br.target;
        cb.io_fromBJUResolve[b] = rr;
    }

    for (size_t w = 0; w < CtrlBlock::NumExuWbPorts; ++w) {
        const auto& src = be.wbToCtrl[w];
        WriteBackRobPort dst{};
        dst.valid        = src.valid;
        dst.robIdx       = src.robIdx;
        dst.data         = src.data;
        dst.dataHi       = src.dataHi;
        dst.pdest        = src.pdest;
        dst.vecWen       = src.vecWen;
        dst.v0Wen        = src.v0Wen;
        dst.fflags       = src.fflags;
        dst.wflags       = src.wflags;
        dst.vxsat        = src.vxsat;
        dst.flushPipe    = src.flushPipe;
        dst.replay       = src.replay;
        dst.satpFlush    = src.satpFlush;
        dst.trigger      = src.trigger;
        dst.exceptionVec = src.exceptionVec;
        dst.redirect.valid = src.redirect.valid;
        if (src.redirect.valid) {
            dst.redirect.bits = toRtlRedirect(src.redirect.bits);
        }
        dst.lqIdx = src.lqIdx;
        dst.sqIdx = memSqPtrToSqPtr128(toMemSqPtr(src.sqIdx_first_flag, src.sqIdx_second_flag, src.sqIdx_value));
        dst.vls_vpu_vill      = src.vls_vpu_vill;
        dst.vls_vpu_vsew      = src.vls_vpu_vsew;
        dst.vls_vpu_veew      = src.vls_vpu_veew;
        dst.vls_vpu_vlmul     = src.vls_vpu_vlmul;
        dst.vls_vpu_nf        = src.vls_vpu_nf;
        dst.vls_vstart        = src.vls_vpu_vstart;
        dst.vls_isVecLoad     = src.vls_isVecLoad;
        dst.vls_isVlm         = src.vls_isVlm;
        dst.vls_isStrided     = src.vls_isStrided;
        dst.vls_isIndexed     = src.vls_isIndexed;
        dst.vls_isWhole       = src.vls_isWhole;
        dst.vls_vdIdx         = src.vls_vdIdx;
        dst.vls_vuopIdx       = src.vls_vpu_vuopIdx;
        cb.io_fromWB_wbData[w] = dst;
    }

    cb.io_fromWB_delayedOldestExuRedirect.valid = be.delayedOldestExuRedirect.valid;
    if (be.delayedOldestExuRedirect.valid) {
        cb.io_fromWB_delayedOldestExuRedirect.bits = toRtlRedirect(be.delayedOldestExuRedirect.bits);
    }

    cb.io_toDispatch_IQValidNumVec = be.IQValidNumVec;
    for (size_t i = 0; i < 9; ++i) {
        const auto& wk = be.wakeUpToDispatchInt[i];
        cb.io_toDispatch_wakeUpInt[i] = {wk.valid, wk.rfWen, wk.fpWen, wk.vecWen, wk.v0Wen, wk.vlWen,
                                         wk.pdest, wk.rcDest, wk.is0Lat, wk.loadDependency};
        cb.io_toDispatch_wbPregsInt[i] = be.wbPregsInt[i];
        cb.io_toDispatch_og0Cancel[i]  = be.og0Cancel[i];
    }
    for (size_t i = 0; i < 4; ++i) {
        const auto& wk = be.wakeUpToDispatchFp[i];
        cb.io_toDispatch_wakeUpFp[i] = {wk.valid, wk.rfWen, wk.fpWen, wk.vecWen, wk.v0Wen, wk.vlWen,
                                        wk.pdest, wk.rcDest, wk.is0Lat, wk.loadDependency};
    }
    cb.io_toDispatch_wbPregsFp  = be.wbPregsFp;
    cb.io_toDispatch_wbPregsVec = be.wbPregsVec;
    cb.io_toDispatch_wbPregsV0  = be.wbPregsV0;
    cb.io_toDispatch_wbPregsVl  = be.wbPregsVl;
    cb.io_toDispatch_ldCancel   = mb.ld2Cancel;
    cb.io_toDispatch_vlWriteBackInfo = {be.vlFromIntIsZero, be.vlFromIntIsVlmax, be.vlFromVfIsZero, be.vlFromVfIsVlmax};

    cb.io_toIssueBlock_intUops_ready = be.fromDispatchInt_ready;
    cb.io_toIssueBlock_fpUops_ready  = be.fromDispatchFp_ready;
    cb.io_toIssueBlock_vfUops_ready  = be.fromDispatchVf_ready;

    cb.io_toDataPath_fromDataPathValid     = be.pcTargetMem.fromDataPathValid;
    cb.io_toDataPath_fromDataPathFtqPtr    = be.pcTargetMem.fromDataPathFtqPtrFull;
    cb.io_toDataPath_fromDataPathFtqOffset = be.pcTargetMem.fromDataPathFtqOffset;

    cb.io_robio_csr_intrBitSet      = be.intrBitSet;
    cb.io_robio_csr_wfiEvent        = be.wfiEvent;
    cb.io_robio_csr_trapTarget_pc        = be.trapTargetPc;
    cb.io_robio_csr_trapTarget_raiseIPF  = be.trapTargetRaiseIPF;
    cb.io_robio_csr_trapTarget_raiseIAF  = be.trapTargetRaiseIAF;
    cb.io_robio_csr_trapTarget_raiseIGPF = be.trapTargetRaiseIGPF;
    cb.io_robio_lsq_mmioBusy        = mb.mmioBusy;

    // 3. MemBlock -> CtrlBlock (StoreSet LFST/MDP, MemoryViolation, LsqEnqCtrl)
    for (size_t s = 0; s < 2; ++s) {
        cb.io_fromMem_stIn[s].valid            = mb.updateLFST[s].valid;
        cb.io_fromMem_stIn[s].bits.robIdx      = fromMemRobPtr(mb.updateLFST[s].robIdx);
        cb.io_fromMem_stIn[s].bits.ssid        = mb.updateLFST[s].ssid;
        cb.io_fromMem_stIn[s].bits.storeSetHit = mb.updateLFST[s].storeSetHit;
    }

    cb.io_fromMem_violation.valid = mb.memoryViolation.valid;
    if (mb.memoryViolation.valid) {
        RtlRedirect mv{};
        mv.robIdx         = fromMemRobPtr(mb.memoryViolation.robIdx);
        mv.ftqIdx         = fromMemFtqPtr(mb.memoryViolation.ftqIdx);
        mv.ftqOffset      = mb.memoryViolation.ftqOffset;
        mv.level          = mb.memoryViolation.level;
        mv.isRVC          = mb.memoryViolation.isRVC;
        mv.stFtqIdx       = fromMemFtqPtr(mb.memoryViolation.stFtqIdx);
        mv.stFtqOffset    = mb.memoryViolation.stFtqOffset;
        mv.stIsRVC        = mb.memoryViolation.stIsRVC;
        mv.debugIsMemVio  = true;
        cb.io_fromMem_violation.bits = mv;
    }

    cb.io_fromMem_mdpTrain.valid       = mb.mdpTrain.valid;
    cb.io_fromMem_mdpTrain.ftqIdx      = fromMemFtqPtr(mb.mdpTrain.ftqIdx);
    cb.io_fromMem_mdpTrain.ftqOffset   = mb.mdpTrain.ftqOffset;
    cb.io_fromMem_mdpTrain.isRVC       = mb.mdpTrain.isRVC;
    cb.io_fromMem_mdpTrain.stFtqIdx    = fromMemFtqPtr(mb.mdpTrain.stFtqIdx);
    cb.io_fromMem_mdpTrain.stFtqOffset = mb.mdpTrain.stFtqOffset;
    cb.io_fromMem_mdpTrain.stIsRVC     = mb.mdpTrain.stIsRVC;

    cb.io_fromMemToLsqEnqCtrl_lqDeq.valid         = mb.lqDeq_valid;
    cb.io_fromMemToLsqEnqCtrl_lqDeq.bits          = mb.lqDeq_bits;
    cb.io_fromMemToLsqEnqCtrl_sqDeq.valid         = mb.sqDeq_valid;
    cb.io_fromMemToLsqEnqCtrl_sqDeq.bits          = mb.sqDeq_bits;
    cb.io_fromMemToLsqEnqCtrl_lqRedirectPtr.valid = mb.lqRedirect_valid;
    cb.io_fromMemToLsqEnqCtrl_lqRedirectPtr.bits  = fromMemLqPtr(mb.lqRedirect_bits);
    cb.io_fromMemToLsqEnqCtrl_sqRedirectPtr.valid = mb.sqRedirect_valid;
    cb.io_fromMemToLsqEnqCtrl_sqRedirectPtr.bits  = memSqPtrToSqPtr128(mb.sqRedirect_bits);
    cb.io_fromMemToLsqEnqCtrl_lqRecoverStall      = mb.lqRecoverStall;
    cb.io_fromMemToLsqEnqCtrl_sqRecoverStall      = mb.sqRecoverStall;
    cb.io_toMem_lsqEnqIO_canAccept                = mb.enqLsq_canAccept;
    cb.io_toMem_wfi_wfiSafe                       = mb.wfiSafe;
}

void XSCore::wireCtrlAndMemToBackend() {
    auto& cb = *ctrlblock;
    auto& be = backend->io;
    auto& mb = memblock->io;

    be.hartId      = io_hartId;
    be.clintTime   = io_clintTime;
    be.extIntr     = io_extIntr;
    be.l2FlushDone = io_l2_flush_done;

    be.toIssueBlock_flush.valid = cb.io_toIssueBlock_flush.valid;
    if (cb.io_toIssueBlock_flush.valid) {
        be.toIssueBlock_flush.bits = toBackendRedirect(cb.io_toIssueBlock_flush.bits);
    }
    be.toDataPath_flush.valid = cb.io_toDataPath_flush.valid;
    if (cb.io_toDataPath_flush.valid) {
        be.toDataPath_flush.bits = toBackendRedirect(cb.io_toDataPath_flush.bits);
    }
    be.toExuBlock_flush.valid = cb.io_toExuBlock_flush.valid;
    if (cb.io_toExuBlock_flush.valid) {
        be.toExuBlock_flush.bits = toBackendRedirect(cb.io_toExuBlock_flush.bits);
    }

    for (size_t i = 0; i < 3; ++i) {
        be.ldCancel[i].ld1Cancel = mb.ld1Cancel[i];
        be.ldCancel[i].ld2Cancel = mb.ld2Cancel[i];
    }

    auto convDispUop = [](const DispatchOutUop& u) noexcept -> BackendDispatchUop {
        BackendDispatchUop b{};
        b.isRVC             = u.isRVC;
        b.fixedTaken        = u.fixedTaken;
        b.predTaken         = u.predTaken;
        b.ftqPtr            = u.ftqPtr;
        b.ftqOffset         = u.ftqOffset;
        b.srcType           = u.srcType;
        b.fuType            = u.fuType;
        b.fuOpType          = u.fuOpType;
        b.rfWen             = u.rfWen;
        b.fpWen             = u.fpWen;
        b.vecWen            = u.vecWen;
        b.v0Wen             = u.v0Wen;
        b.vlWen             = u.vlWen;
        b.selImm            = u.selImm;
        b.imm               = u.imm;
        b.flushPipe         = false;
        b.fpu_wflags        = u.fpu.wflags;
        b.fpu_fmt           = u.fpu.fmt;
        b.fpu_rm            = u.fpu.rm;
        b.vpu_vill            = u.vpu.vill;
        b.vpu_vma             = u.vpu.vma;
        b.vpu_vta             = u.vpu.vta;
        b.vpu_vsew            = u.vpu.vsew;
        b.vpu_vlmul           = u.vpu.vlmul;
        b.vpu_specVill        = u.vpu.specVill;
        b.vpu_specVma         = u.vpu.specVma;
        b.vpu_specVta         = u.vpu.specVta;
        b.vpu_specVsew        = u.vpu.specVsew;
        b.vpu_specVlmul       = u.vpu.specVlmul;
        b.vpu_vm              = u.vpu.vm;
        b.vpu_vstart          = u.vpu.vstart;
        b.vpu_vuopIdx         = u.vpu.vuopIdx;
        b.vpu_lastUop         = u.vpu.lastUop;
        b.vpu_nf              = u.vpu.nf;
        b.vpu_veew            = u.vpu.veew;
        b.vpu_isMove          = u.vpu.isMove;
        b.vpu_isDependOldVd   = u.vpu.isDependOldVd;
        b.vpu_isWritePartVd   = u.vpu.isWritePartVd;
        b.vpu_isVleff         = u.vpu.isVleff;
        b.uopIdx            = u.uopIdx;
        b.lastUop           = u.lastUop;
        b.psrc              = u.psrc;
        b.psrcVl            = u.psrcVl;
        b.pdest             = u.pdest;
        b.pdestVl           = u.pdestVl;
        b.robIdx            = u.robIdx;
        b.numLsElem         = u.numLsElem;
        b.rasAction         = u.rasAction;
        b.storeSetHit       = u.storeSetHit;
        b.waitForRobIdx     = u.waitForRobIdx;
        b.loadWaitBit       = u.loadWaitBit;
        b.loadWaitStrict    = u.loadWaitStrict;
        b.ssid              = u.ssid;
        b.srcState          = u.srcState;
        b.srcStateVl        = u.srcStateVl;
        b.srcLoadDependency = u.srcLoadDependency;
        b.useRegCache       = u.useRegCache;
        b.regCacheIdx       = u.regCacheIdx;
        b.lqIdx             = u.lqIdx;
        MultiFlagSqPtr msq  = sqPtr128ToMemSqPtr(u.sqIdx);
        b.sqIdx_first_flag  = msq.first_flag;
        b.sqIdx_second_flag = msq.second_flag;
        b.sqIdx_value       = msq.value;
        b.singleStep        = u.singleStep;
        b.isDropAmocasSta   = u.isDropAmocasSta;
        b.debug_pc          = u.debug_pc;
        b.debug_instr       = u.debug_instr;
        return b;
    };

    be.fromDispatchInt_valid = cb.io_toIssueBlock_intUops_valid;
    for (size_t i = 0; i < 22; ++i) {
        if (cb.io_toIssueBlock_intUops_valid[i]) {
            be.fromDispatchInt_bits[i] = convDispUop(cb.io_toIssueBlock_intUops_bits[i]);
        }
    }
    be.fromDispatchFp_valid = cb.io_toIssueBlock_fpUops_valid;
    for (size_t i = 0; i < 8; ++i) {
        if (cb.io_toIssueBlock_fpUops_valid[i]) {
            be.fromDispatchFp_bits[i] = convDispUop(cb.io_toIssueBlock_fpUops_bits[i]);
        }
    }
    be.fromDispatchVf_valid = cb.io_toIssueBlock_vfUops_valid;
    for (size_t i = 0; i < 8; ++i) {
        if (cb.io_toIssueBlock_vfUops_valid[i]) {
            be.fromDispatchVf_bits[i] = convDispUop(cb.io_toIssueBlock_vfUops_bits[i]);
        }
    }

    be.pcTargetMem.toDataPathPC       = cb.io_toDataPath_toDataPathPC;
    be.pcTargetMem.toDataPathTargetPC = cb.io_toDataPath_toDataPathTargetPC;

    for (size_t s = 0; s < 2; ++s) {
        if (be.storePcReadReq[s].valid) {
            uint64_t raw50 = cb.pc_mem.data_reg.read()[be.storePcReadReq[s].bits.value & 0x3Fu];
            uint64_t startPc = ((raw50 & ((1ULL << 49) - 1ULL)) << 1);
            be.storePcReadData[s] = startPc + (static_cast<uint64_t>(be.storePcReadOffset[s] & 0x1Fu) << 1);
        } else {
            be.storePcReadData[s] = 0;
        }
    }

    // MemBlock -> Backend (ready, writebacks, wakeups, feedback, pointers, exception vaddr)
    for (size_t i = 0; i < 3; ++i) {
        be.toMemExu[i].ready = mb.intIssue_lda[i].ready;
        const auto& lwb = mb.intWb_ld[i];
        BackendMemWritebackPort dst{};
        dst.valid        = lwb.toRob_valid;
        dst.robIdx       = fromMemRobPtr(lwb.robIdx);
        dst.lqIdx        = fromMemLqPtr(lwb.lqIdx);
        dst.exceptionVec = lwb.exceptionVec;
        dst.flushPipe    = lwb.flushPipe;
        dst.replay       = lwb.replayInst;
        dst.isMMIO       = lwb.isMMIO;
        dst.isNCIO       = lwb.isNCIO;
        dst.paddr        = lwb.paddr;
        dst.vaddr        = lwb.vaddr;
        dst.rfWen          = lwb.toIntRf_valid;
        dst.isFromLoadUnit = lwb.isFromLoadUnit;
        dst.fpWen        = lwb.toFpRf_valid;
        dst.pdest        = lwb.toFpRf_valid ? lwb.fp_pdest : lwb.int_pdest;
        dst.data         = lwb.int_data;
        dst.fpData       = lwb.fp_data;
        be.fromMemLduWb[i] = dst;

        const auto& lwk = mb.wakeup[i];
        Valid<IQWakeupBundle> mwk{};
        mwk.valid               = lwk.valid;
        mwk.bits.valid          = lwk.valid;
        mwk.bits.pdest          = lwk.pdest;
        mwk.bits.rfWen          = lwk.rfWen;
        mwk.bits.fpWen          = lwk.fpWen;
        mwk.bits.vecWen         = lwk.vecWen;
        mwk.bits.v0Wen          = lwk.v0Wen;
        mwk.bits.vlWen          = lwk.vlWen;
        mwk.bits.loadDependency = {lwk.lpv0, lwk.lpv1, lwk.lpv2};
        be.memWakeup[i] = mwk;
    }

    for (size_t i = 0; i < 2; ++i) {
        be.toMemExu[3 + i].ready = mb.intIssue_sta[i].ready;
        be.toMemExu[5 + i].ready = mb.intIssue_std[i].ready;

        const auto& swb = mb.intWb_st[i];
        BackendMemWritebackPort sdst{};
        sdst.valid             = swb.toRob_valid;
        sdst.robIdx            = fromMemRobPtr(swb.robIdx);
        sdst.lqIdx             = fromMemLqPtr(swb.lqIdx);
        sdst.sqIdx_first_flag  = swb.sqIdx.first_flag;
        sdst.sqIdx_second_flag = swb.sqIdx.second_flag;
        sdst.sqIdx_value       = swb.sqIdx.value;
        sdst.exceptionVec      = swb.exceptionVec;
        sdst.flushPipe         = swb.flushPipe;
        sdst.replay            = swb.replayInst;
        sdst.isMMIO            = swb.isMMIO;
        sdst.isNCIO            = swb.isNCIO;
        sdst.paddr             = swb.paddr;
        sdst.vaddr             = swb.vaddr;
        be.fromMemStaWb[i] = sdst;

        BackendMemWritebackPort stddst{};
        stddst.valid  = mb.intWb_std_valid[i];
        stddst.robIdx = fromMemRobPtr(mb.intWb_std_robIdx[i]);
        be.fromMemStdWb[i] = stddst;

        be.staIqFeedback[i].feedbackSlow_valid             = mb.staIqFeedback[i].valid;
        be.staIqFeedback[i].feedbackSlow_hit               = mb.staIqFeedback[i].hit;
        be.staIqFeedback[i].feedbackSlow_flushState        = mb.staIqFeedback[i].flushState;
        be.staIqFeedback[i].feedbackSlow_lqIdx             = fromMemLqPtr(mb.staIqFeedback[i].lqIdx);
        be.staIqFeedback[i].feedbackSlow_sqIdx_first_flag  = mb.staIqFeedback[i].sqIdx.first_flag;
        be.staIqFeedback[i].feedbackSlow_sqIdx_second_flag = mb.staIqFeedback[i].sqIdx.second_flag;
        be.staIqFeedback[i].feedbackSlow_sqIdx_value       = mb.staIqFeedback[i].sqIdx.value;

        be.stdIqFeedback[i].feedbackSlow_valid             = mb.stdIqFeedback[i].valid;
        be.stdIqFeedback[i].feedbackSlow_hit               = mb.stdIqFeedback[i].hit;
        be.stdIqFeedback[i].feedbackSlow_flushState        = mb.stdIqFeedback[i].flushState;
        be.stdIqFeedback[i].feedbackSlow_lqIdx             = fromMemLqPtr(mb.stdIqFeedback[i].lqIdx);
        be.stdIqFeedback[i].feedbackSlow_sqIdx_first_flag  = mb.stdIqFeedback[i].sqIdx.first_flag;
        be.stdIqFeedback[i].feedbackSlow_sqIdx_second_flag = mb.stdIqFeedback[i].sqIdx.second_flag;
        be.stdIqFeedback[i].feedbackSlow_sqIdx_value       = mb.stdIqFeedback[i].sqIdx.value;
    }

    for (size_t i = 0; i < 2; ++i) {
        be.toMemVecExu[i].ready = mb.vecIssue[i].ready;
        be.fromMemVecWbFull[i]  = mb.vecWb[i];
        be.vstuIqFeedback[i]    = mb.vstuIqFeedback[i];
    }
    be.diffVlRat_0  = cb.getRename()->vlRat.arch_table_reg.read()[0];
    be.hasDiffVlRat = true;

    be.lqDeqPtr      = fromMemLqPtr(mb.lqDeqPtr);
    be.sqDeqPtr_value = mb.sqDeqPtr.value;
    be.sbIsEmpty     = mb.sbIsEmpty;

    auto sextVAddr50 = [](uint64_t va, bool do_sext) noexcept -> uint64_t {
        if (do_sext && ((va & (1ULL << 49)) != 0ULL)) {
            return va | (~0ULL << 50);
        }
        return va;
    };
    const bool d_sext = (be.tlbCsr.priv_dmode < 3u) &&
                        ((be.tlbCsr.priv_virt ? be.tlbCsr.vsatp_mode : be.tlbCsr.satp_mode) >= 8u);
    const bool i_sext = cb.io_fromCSR_instrAddrTransType_sv39 || cb.io_fromCSR_instrAddrTransType_sv48;

    be.memExceptionVAddr             = sextVAddr50(mb.lsq_vaddr, d_sext);
    be.memExceptionGPAddr            = mb.lsq_gpaddr;
    be.memExceptionIsForVSnonLeafPTE = mb.lsq_isForVSnonLeafPTE;

    const auto& exc = cb.io_robio_exception;
    be.robException.valid                     = exc.valid;
    be.robException.pc                        = sextVAddr50(exc.pc, i_sext);
    be.robException.instr                     = exc.instr;
    be.robException.commitType                = exc.commitType;
    be.robException.exceptionVec              = exc.exceptionVec;
    be.robException.isPcBkpt                  = exc.isPcBkpt;
    be.robException.isFetchMalAddr            = exc.isFetchMalAddr;
    be.robException.gpaddr                    = exc.gpaddr;
    be.robException.singleStep                = exc.singleStep;
    be.robException.crossPageIPFFix           = exc.crossPageIPFFix;
    be.robException.isInterrupt               = exc.isInterrupt;
    be.robException.isHls                     = exc.isHls;
    be.robException.trigger                   = exc.trigger;
    be.robException.isForVSnonLeafPTE         = exc.isForVSnonLeafPTE;
    be.robException.satpFlushFirstFetchFault  = exc.satpFlushFirstFetchFault;
    be.robException.vls                       = exc.vls;

    be.robCommit.fflags       = cb.io_robio_csr_fflags;
    be.robCommit.dirty_fs     = cb.io_robio_csr_dirty_fs;
    be.robCommit.vxsat        = cb.io_robio_csr_vxsat;
    be.robCommit.dirty_vs     = cb.io_robio_csr_dirty_vs;
    be.robCommit.vstart       = cb.io_robio_csr_vstart;
    be.robCommit.retiredInstr = cb.io_robio_csr_perfinfo_retiredInstr;
    be.robCommit.robDeqPtr    = cb.io_robio_robDeqPtr;
}

void XSCore::wireCtrlAndBackendToMem() {
    auto& fe = frontend->io;
    auto& cb = *ctrlblock;
    auto& be = backend->io;
    auto& mb = memblock->io;

    mb.hartId = io_hartId;

    mb.redirect.valid = cb.io_redirect.valid;
    if (cb.io_redirect.valid) {
        const auto& r = cb.io_redirect.bits;
        mb.redirect.robIdx      = toMemRobPtr(r.robIdx);
        mb.redirect.ftqIdx      = toMemFtqPtr(r.ftqIdx);
        mb.redirect.ftqOffset   = r.ftqOffset;
        mb.redirect.level       = r.flushItself();
        mb.redirect.isRVC       = r.isRVC;
        mb.redirect.satpFlush   = r.satpFlush;
        mb.redirect.stFtqIdx    = toMemFtqPtr(r.stFtqIdx);
        mb.redirect.stFtqOffset = r.stFtqOffset;
        mb.redirect.stIsRVC     = r.stIsRVC;
        mb.redirect.target      = r.target;
    }

    mb.sfence.valid = be.sfence.valid;
    mb.sfence.rs1   = be.sfence.rs1;
    mb.sfence.rs2   = be.sfence.rs2;
    mb.sfence.addr  = be.sfence.addr;
    mb.sfence.id    = be.sfence.id;
    mb.sfence.hv    = be.sfence.hv;
    mb.sfence.hg    = be.sfence.hg;

    mb.tlbCsr.satp_mode         = be.tlbCsr.satp_mode;
    mb.tlbCsr.satp_asid         = be.tlbCsr.satp_asid;
    mb.tlbCsr.satp_ppn          = be.tlbCsr.satp_ppn;
    mb.tlbCsr.satp_changed      = be.tlbCsr.satp_changed;
    mb.tlbCsr.vsatp_mode        = be.tlbCsr.vsatp_mode;
    mb.tlbCsr.vsatp_asid        = be.tlbCsr.vsatp_asid;
    mb.tlbCsr.vsatp_ppn         = be.tlbCsr.vsatp_ppn;
    mb.tlbCsr.vsatp_changed     = be.tlbCsr.vsatp_changed;
    mb.tlbCsr.hgatp_mode        = be.tlbCsr.hgatp_mode;
    mb.tlbCsr.hgatp_vmid        = be.tlbCsr.hgatp_vmid;
    mb.tlbCsr.hgatp_ppn         = be.tlbCsr.hgatp_ppn;
    mb.tlbCsr.hgatp_changed     = be.tlbCsr.hgatp_changed;
    mb.tlbCsr.priv_mxr          = be.tlbCsr.priv_mxr;
    mb.tlbCsr.priv_sum          = be.tlbCsr.priv_sum;
    mb.tlbCsr.priv_vmxr         = be.tlbCsr.priv_vmxr;
    mb.tlbCsr.priv_vsum         = be.tlbCsr.priv_vsum;
    mb.tlbCsr.priv_virt         = be.tlbCsr.priv_virt;
    mb.tlbCsr.priv_virt_changed = be.tlbCsr.priv_virt_changed;
    mb.tlbCsr.priv_spvp         = be.tlbCsr.priv_spvp;
    mb.tlbCsr.priv_imode        = be.tlbCsr.priv_imode;
    mb.tlbCsr.priv_dmode        = be.tlbCsr.priv_dmode;
    mb.tlbCsr.pmm_mseccfg       = be.tlbCsr.pmm_mseccfg;
    mb.tlbCsr.pmm_menvcfg       = be.tlbCsr.pmm_menvcfg;
    mb.tlbCsr.pmm_henvcfg       = be.tlbCsr.pmm_henvcfg;
    mb.tlbCsr.pmm_hstatus       = be.tlbCsr.pmm_hstatus;
    mb.tlbCsr.pmm_senvcfg       = be.tlbCsr.pmm_senvcfg;

    mb.csrCtrl.l1I_pf_enable                    = be.customCtrl.l1I_pf_enable;
    mb.csrCtrl.l2_pf_enable                     = be.customCtrl.l2_pf_enable;
    mb.csrCtrl.l1D_pf_enable                    = be.customCtrl.l1D_pf_enable;
    mb.csrCtrl.l1D_pf_train_on_hit              = be.customCtrl.l1D_pf_train_on_hit;
    mb.csrCtrl.l1D_pf_enable_agt                = be.customCtrl.l1D_pf_enable_agt;
    mb.csrCtrl.l1D_pf_enable_pht                = be.customCtrl.l1D_pf_enable_pht;
    mb.csrCtrl.l1D_pf_active_threshold          = be.customCtrl.l1D_pf_active_threshold;
    mb.csrCtrl.l1D_pf_active_stride             = be.customCtrl.l1D_pf_active_stride;
    mb.csrCtrl.l1D_pf_stride_enable             = be.customCtrl.l1D_pf_enable_stride;
    mb.csrCtrl.l2_pf_store_only                 = be.customCtrl.l2_pf_store_only;
    mb.csrCtrl.l2_pf_recv_enable                = be.customCtrl.l2_pf_recv_enable;
    mb.csrCtrl.l2_pf_pbop_enable                = be.customCtrl.l2_pf_pbop_enable;
    mb.csrCtrl.l2_pf_vbop_enable                = be.customCtrl.l2_pf_vbop_enable;
    mb.csrCtrl.l2_pf_cdp_enable                 = be.customCtrl.l2_pf_cdp_enable;
    mb.csrCtrl.l2_pf_delay_latency              = be.customCtrl.l2_pf_delay_latency;
    mb.csrCtrl.l1D_pf_stream_enable             = be.customCtrl.l1D_pf_stream_enable;
    mb.csrCtrl.sbuffer_timeout                  = be.customCtrl.sbuffer_timeout;
    mb.csrCtrl.ldld_vio_check_enable            = be.customCtrl.ldld_vio_check_enable;
    mb.csrCtrl.cache_error_enable               = be.customCtrl.cache_error_enable;
    mb.csrCtrl.uncache_write_outstanding_enable = be.customCtrl.uncache_write_outstanding_enable;
    mb.csrCtrl.distribute_csr_w_valid           = be.customCtrl.distribute_csr_w_valid;
    mb.csrCtrl.distribute_csr_w_addr            = be.customCtrl.distribute_csr_w_addr;
    mb.csrCtrl.distribute_csr_w_data            = be.customCtrl.distribute_csr_w_data;

    mb.pf_l1I_enable        = be.customCtrl.l1I_pf_enable;
    mb.pf_l2_enable         = be.customCtrl.l2_pf_enable;
    mb.pf_l1D_enable        = be.customCtrl.l1D_pf_enable;
    mb.pf_l1D_train_on_hit  = be.customCtrl.l1D_pf_train_on_hit;
    mb.pf_l1D_enable_agt    = be.customCtrl.l1D_pf_enable_agt;
    mb.pf_l1D_enable_pht    = be.customCtrl.l1D_pf_enable_pht;
    mb.pf_l1D_active_page   = be.customCtrl.l1D_pf_active_threshold;
    mb.pf_l1D_active_stride = be.customCtrl.l1D_pf_active_stride;
    mb.pf_l1D_enable_stride = be.customCtrl.l1D_pf_enable_stride;
    mb.pf_l1D_enable_stream = be.customCtrl.l1D_pf_stream_enable;
    mb.pf_l1D_enable_berti  = be.customCtrl.l1D_pf_berti_enable;
    mb.pf_l2_pf_store_only  = be.customCtrl.l2_pf_store_only;
    mb.pf_l2_tp_en          = be.customCtrl.l2_pf_tp_enable;
    mb.pf_l2_pbop_en        = be.customCtrl.l2_pf_pbop_enable;
    mb.pf_l2_vbop_en        = be.customCtrl.l2_pf_vbop_enable;

    mb.flushSb            = be.flushSb;
    mb.wfiReq             = cb.io_toMem_wfi_wfiReq;
    mb.lsq_pendingPtr     = toMemRobPtr(cb.io_robio_lsq.pendingPtr);
    mb.lsq_pendingPtrNext = toMemRobPtr(cb.io_robio_lsq.pendingPtrNext);

    const auto& exc = cb.io_robio_exception;
    mb.isStoreException = exc.valid && (exc.commitType == RtlCommitType::STORE);
    mb.isVlsException   = exc.valid && exc.vls;

    for (size_t k = 0; k < 4; ++k) {
        mb.wakeupToLRQ_valid[k]     = be.wakeupToLRQ[k].valid;
        mb.wakeupToLRQ_sqIdx[k]     = toMemSqPtr(be.wakeupToLRQ[k].sqIdx_first_flag,
                                                 be.wakeupToLRQ[k].sqIdx_second_flag,
                                                 be.wakeupToLRQ[k].sqIdx_value);
        mb.wakeupToLRQ_og1Cancel[k] = be.wakeupToLRQCancel[k].og1Cancel;
    }

    for (size_t i = 0; i < 8; ++i) {
        LsqEnqReqSlot slot{};
        slot.valid     = cb.io_toMem_lsqEnqIO_req[i].valid;
        slot.needAlloc = cb.io_toMem_lsqEnqIO_needAlloc[i];
        slot.iqAccept  = cb.io_toMem_lsqEnqIO_iqAccept[i];
        if (slot.valid) {
            const auto& r = cb.io_toMem_lsqEnqIO_req[i].bits;
            slot.fuType        = r.uop_fuType;
            slot.uopIdx        = r.uop_uopIdx;
            slot.numLsElem     = r.uop_numLsElem;
            slot.robIdx        = toMemRobPtr(r.uop_robIdx);
            slot.reqStartLqIdx = toMemLqPtr(r.reqStartPtr.lqIdx);
            slot.reqEndLqIdx   = toMemLqPtr(r.reqEndPtr.lqIdx);
            slot.reqStartSqIdx = sqPtr128ToMemSqPtr(r.reqStartPtr.sqIdx);
            slot.reqEndSqIdx   = sqPtr128ToMemSqPtr(r.reqEndPtr.sqIdx);
        }
        mb.enqLsq_req[i] = slot;
    }

    for (size_t i = 0; i < 3; ++i) {
        const auto& src = be.toMemExu[i];
        auto& dst = mb.intIssue_lda[i];
        dst.valid          = src.valid;
        dst.fuType         = src.fuType;
        dst.fuOpType       = src.fuOpType;
        dst.src0           = src.src[0];
        dst.imm            = src.imm;
        dst.robIdx         = toMemRobPtr(src.robIdx);
        dst.lqIdx          = toMemLqPtr(src.lqIdx);
        dst.sqIdx          = toMemSqPtr(src.sqIdx_first_flag, src.sqIdx_second_flag, src.sqIdx_value);
        dst.ftqPtr         = toMemFtqPtr(src.ftqIdx);
        dst.ftqOffset      = src.ftqOffset;
        dst.pdest          = src.pdest;
        dst.rfWen          = src.rfWen;
        dst.fpWen          = src.fpWen;
        dst.loadWaitBit    = src.loadWaitBit;
        dst.loadWaitStrict = src.loadWaitStrict;
        dst.waitForRobIdx  = toMemRobPtr(src.waitForRobIdx);
        dst.ssid           = src.ssid;
        dst.storeSetHit    = src.storeSetHit;
        dst.isRVC          = src.isRVC;
        dst.isFirstIssue   = src.isFirstIssue;
        dst.pc             = src.pc;
    }
    for (size_t i = 0; i < 2; ++i) {
        const auto& sta = be.toMemExu[3 + i];
        auto& sdst = mb.intIssue_sta[i];
        sdst.valid        = sta.valid;
        sdst.fuType       = sta.fuType;
        sdst.fuOpType     = sta.fuOpType;
        sdst.src0         = sta.src[0];
        sdst.imm          = sta.imm;
        sdst.robIdx       = toMemRobPtr(sta.robIdx);
        sdst.lqIdx        = toMemLqPtr(sta.lqIdx);
        sdst.sqIdx        = toMemSqPtr(sta.sqIdx_first_flag, sta.sqIdx_second_flag, sta.sqIdx_value);
        sdst.ftqPtr       = toMemFtqPtr(sta.ftqIdx);
        sdst.ftqOffset    = sta.ftqOffset;
        sdst.ssid         = sta.ssid;
        sdst.storeSetHit  = sta.storeSetHit;
        sdst.pdest        = sta.pdest;
        sdst.rfWen        = sta.rfWen;
        sdst.isRVC        = sta.isRVC;
        sdst.isFirstIssue = sta.isFirstIssue;

        const auto& std_src = be.toMemExu[5 + i];
        auto& ddst = mb.intIssue_std[i];
        ddst.valid    = std_src.valid;
        ddst.fuType   = std_src.fuType;
        ddst.fuOpType = std_src.fuOpType;
        ddst.src0     = std_src.src[0];
        ddst.robIdx   = toMemRobPtr(std_src.robIdx);
        ddst.lqIdx    = toMemLqPtr(std_src.lqIdx);
        ddst.sqIdx    = toMemSqPtr(std_src.sqIdx_first_flag, std_src.sqIdx_second_flag, std_src.sqIdx_value);
    }
    mb.storePc = be.toMemStorePc;

    for (size_t i = 0; i < 2; ++i) {
        mb.vecIssue[i] = be.toMemVecExu[i];
    }

    // Frontend ITLB <-> MemBlock L2TLB
    mb.itlb_req_valid        = fe.ptw_req_0_valid;
    mb.itlb_req_bits.valid   = fe.ptw_req_0_valid;
    mb.itlb_req_bits.vpn     = fe.ptw_req_0_vpn;
    mb.itlb_req_bits.s2xlate = fe.ptw_req_0_s2xlate;
    mb.itlb_resp_ready       = fe.ptw_resp_ready;

    // L2 <-> MemBlock Hints & L2TLB
    mb.l2_hint                 = io_l2_hint;
    mb.l2_tlb_req.req_valid      = io_l2_tlb_req.req_valid;
    mb.l2_tlb_req.req_vaddr      = io_l2_tlb_req.req_vaddr;
    mb.l2_tlb_req.req_isPrefetch = io_l2_tlb_req.req_isPrefetch;
}

void XSCore::wireToFrontend() {
    auto& fe = frontend->io;
    auto& cb = *ctrlblock;
    auto& be = backend->io;
    auto& mb = memblock->io;

    fe.hartId            = io_hartId;
    fe.reset_vector_addr = (io_reset_vector >> 1);

    // FrontendBridge Moore ready/valid
    fe.icache_a_ready = fb_icache_a.enqReady();
    fe.icache_d_valid = fb_icache_d.deqValid();
    if (fe.icache_d_valid) {
        const auto& db = fb_icache_d.deqBits();
        fe.icache_d_opcode  = db.opcode;
        fe.icache_d_size    = db.size;
        fe.icache_d_source  = db.source;
        fe.icache_d_denied  = db.denied;
        fe.icache_d_data    = db.data;
        fe.icache_d_corrupt = db.corrupt;
    }

    fe.uncache_a_ready = fb_iuncache_a.enqReady();
    fe.uncache_d_valid = fb_iuncache_d.deqValid();
    if (fe.uncache_d_valid) {
        const auto& ub = fb_iuncache_d.deqBits();
        fe.uncache_d_source  = ub.source;
        fe.uncache_d_denied  = ub.denied;
        fe.uncache_d_data    = ub.data;
        fe.uncache_d_corrupt = ub.corrupt;
    }

    fe.icache_ctrl_a_valid = fb_ictrl_a.deqValid();
    if (fe.icache_ctrl_a_valid) {
        const auto& ca = fb_ictrl_a.deqBits();
        fe.icache_ctrl_a_opcode  = ca.opcode;
        fe.icache_ctrl_a_size    = ca.size;
        fe.icache_ctrl_a_source  = ca.source;
        fe.icache_ctrl_a_address = ca.address;
        fe.icache_ctrl_a_mask    = ca.mask;
        fe.icache_ctrl_a_data    = ca.data;
    }
    fe.icache_ctrl_d_ready = fb_ictrl_d.enqReady();

    // MemBlock ITLB & SoftPrefetch -> Frontend
    fe.ptw_req_0_ready = mb.itlb_req_ready;
    fe.ptw_resp_valid  = mb.itlb_resp_valid;
    if (mb.itlb_resp_valid) {
        const auto& pr = mb.itlb_resp_bits;
        fe.ptw_resp_s2xlate         = pr.s2xlate;
        fe.ptw_resp_s1_entry_tag    = pr.s1_entry_tag;
        fe.ptw_resp_s1_entry_asid   = pr.s1_entry_asid;
        fe.ptw_resp_s1_entry_vmid   = pr.s1_entry_vmid;
        fe.ptw_resp_s1_entry_n      = pr.s1_entry_n != 0;
        fe.ptw_resp_s1_entry_pbmt   = pr.s1_entry_pbmt;
        fe.ptw_resp_s1_entry_perm_d = pr.s1_entry_perm_d != 0;
        fe.ptw_resp_s1_entry_perm_a = pr.s1_entry_perm_a != 0;
        fe.ptw_resp_s1_entry_perm_g = pr.s1_entry_perm_g != 0;
        fe.ptw_resp_s1_entry_perm_u = pr.s1_entry_perm_u != 0;
        fe.ptw_resp_s1_entry_perm_x = pr.s1_entry_perm_x != 0;
        fe.ptw_resp_s1_entry_perm_w = pr.s1_entry_perm_w != 0;
        fe.ptw_resp_s1_entry_perm_r = pr.s1_entry_perm_r != 0;
        fe.ptw_resp_s1_entry_level  = pr.s1_entry_level;
        fe.ptw_resp_s1_entry_v      = pr.s1_entry_v != 0;
        fe.ptw_resp_s1_entry_ppn    = pr.s1_entry_ppn;
        fe.ptw_resp_s1_addr_low     = pr.s1_addr_low;
        fe.ptw_resp_s1_ppn_low      = pr.s1_ppn_low;
        for (size_t k = 0; k < 8; ++k) {
            fe.ptw_resp_s1_valididx[k] = pr.s1_valididx[k] != 0;
            fe.ptw_resp_s1_pteidx[k]   = pr.s1_pteidx[k] != 0;
        }
        fe.ptw_resp_s1_pf           = pr.s1_pf;
        fe.ptw_resp_s1_af           = pr.s1_af;
        fe.ptw_resp_s2_entry_tag    = pr.s2_entry_tag;
        fe.ptw_resp_s2_entry_vmid   = pr.s2_entry_vmid;
        fe.ptw_resp_s2_entry_n      = pr.s2_entry_n != 0;
        fe.ptw_resp_s2_entry_pbmt   = pr.s2_entry_pbmt;
        fe.ptw_resp_s2_entry_ppn    = pr.s2_entry_ppn;
        fe.ptw_resp_s2_entry_perm_d = pr.s2_entry_perm_d != 0;
        fe.ptw_resp_s2_entry_perm_a = pr.s2_entry_perm_a != 0;
        fe.ptw_resp_s2_entry_perm_g = pr.s2_entry_perm_g != 0;
        fe.ptw_resp_s2_entry_perm_u = pr.s2_entry_perm_u != 0;
        fe.ptw_resp_s2_entry_perm_x = pr.s2_entry_perm_x != 0;
        fe.ptw_resp_s2_entry_perm_w = pr.s2_entry_perm_w != 0;
        fe.ptw_resp_s2_entry_perm_r = pr.s2_entry_perm_r != 0;
        fe.ptw_resp_s2_entry_level  = pr.s2_entry_level;
    }

    for (size_t i = 0; i < 3; ++i) {
        fe.softPrefetch_valid[i] = mb.ifetchPrefetch[i].valid;
        fe.softPrefetch_vaddr[i] = mb.ifetchPrefetch[i].vaddr;
    }

    // CtrlBlock -> Frontend (redirect, ftqIdxAhead, resolve, commit, callRetCommit, IBuf)
    fe.toFtq_redirect_valid = cb.io_frontend_toFtq_redirect.valid;
    if (fe.toFtq_redirect_valid) {
        const auto& r = cb.io_frontend_toFtq_redirect.bits;
        fe.toFtq_redirect_ftqIdx_flag   = r.ftqIdx.flag;
        fe.toFtq_redirect_ftqIdx_value  = static_cast<uint8_t>(r.ftqIdx.value & 0x3Fu);
        fe.toFtq_redirect_pc            = r.pc;
        fe.toFtq_redirect_taken         = r.taken;
        fe.toFtq_redirect_ftqOffset     = r.ftqOffset;
        fe.toFtq_redirect_isRVC         = r.isRVC;
        fe.toFtq_redirect_branchType    = r.branchType;
        fe.toFtq_redirect_rasAction     = r.rasAction;
        fe.toFtq_redirect_target        = r.target;
        fe.toFtq_redirect_level         = r.flushItself();
        fe.toFtq_redirect_backendIGPF   = r.backendIGPF;
        fe.toFtq_redirect_backendIPF    = r.backendIPF;
        fe.toFtq_redirect_backendIAF    = r.backendIAF;
        fe.toFtq_redirect_interrupt     = r.interrupt;
        fe.toFtq_redirect_isMisPred     = r.isMisPred;
        fe.toFtq_redirect_satpFlush     = r.satpFlush;
        fe.toFtq_redirect_debugIsCtrl   = r.debugIsCtrl;
        fe.toFtq_redirect_debugIsMemVio = r.debugIsMemVio;
    }

    fe.toFtq_ftqIdxAhead_valid = cb.io_frontend_toFtq_ftqIdxAhead.valid;
    fe.toFtq_ftqIdxAhead_flag  = cb.io_frontend_toFtq_ftqIdxAhead.bits.flag;
    fe.toFtq_ftqIdxAhead_value = static_cast<uint8_t>(cb.io_frontend_toFtq_ftqIdxAhead.bits.value & 0x3Fu);

    for (size_t b = 0; b < 3; ++b) {
        const auto& br = be.bjuResolve[b];
        auto& dst = fe.toFtq_resolve[b];
        dst.valid        = br.valid;
        dst.ftqIdx_flag  = br.ftqIdx.flag;
        dst.ftqIdx_value = static_cast<uint8_t>(br.ftqIdx.value & 0x3Fu);
        dst.ftqOffset    = br.ftqOffset;
        dst.pc_addr      = br.pc;
        dst.target_addr  = br.target;
        dst.taken        = br.taken;
        dst.mispredict   = br.mispredict;
        dst.branchType   = br.branchType;
        dst.rasAction    = br.rasAction;
    }

    fe.toFtq_commit_valid = cb.io_frontend_toFtq_commit.valid;
    fe.toFtq_commit_flag  = cb.io_frontend_toFtq_commit.bits.flag;
    fe.toFtq_commit_value = static_cast<uint8_t>(cb.io_frontend_toFtq_commit.bits.value & 0x3Fu);

    for (size_t i = 0; i < 8; ++i) {
        fe.toFtq_callRetCommit[i].valid        = cb.io_frontend_toFtq_callRetCommit[i].valid;
        fe.toFtq_callRetCommit[i].rasAction    = cb.io_frontend_toFtq_callRetCommit[i].rasAction;
        fe.toFtq_callRetCommit[i].ftqPtr_value = static_cast<uint8_t>(cb.io_frontend_toFtq_callRetCommit[i].ftqPtr.value & 0x3Fu);
    }

    fe.toIBuf_decodeCanAccept       = cb.io_frontend_toIBuf_decodeCanAccept;
    fe.toIBuf_resumingVType         = cb.io_frontend_toIBuf_resumingVType;
    fe.toIBuf_walkToArchVType       = cb.io_frontend_toIBuf_walkToArchVType;
    fe.toIBuf_walkVType_valid       = cb.io_frontend_toIBuf_walkVType.valid;
    fe.toIBuf_walkVType_bits        = {cb.io_frontend_toIBuf_walkVType.bits.illegal, cb.io_frontend_toIBuf_walkVType.bits.vma,
                                       cb.io_frontend_toIBuf_walkVType.bits.vta, cb.io_frontend_toIBuf_walkVType.bits.vsew,
                                       cb.io_frontend_toIBuf_walkVType.bits.vlmul};
    fe.toIBuf_vsetvlVType           = {cb.io_frontend_toIBuf_vsetvlVType.illegal, cb.io_frontend_toIBuf_vsetvlVType.vma,
                                       cb.io_frontend_toIBuf_vsetvlVType.vta, cb.io_frontend_toIBuf_vsetvlVType.vsew,
                                       cb.io_frontend_toIBuf_vsetvlVType.vlmul};
    fe.toIBuf_commitVType_valid     = cb.io_frontend_toIBuf_commitVType.valid;
    fe.toIBuf_commitVType_bits      = {cb.io_frontend_toIBuf_commitVType.bits.illegal, cb.io_frontend_toIBuf_commitVType.bits.vma,
                                       cb.io_frontend_toIBuf_commitVType.bits.vta, cb.io_frontend_toIBuf_commitVType.bits.vsew,
                                       cb.io_frontend_toIBuf_commitVType.bits.vlmul};
    fe.toIBuf_commitVType_hasVsetvl = cb.io_frontend_toIBuf_commitHasVsetvl;
    fe.backendEmpty                 = cb.io_frontend_backendEmpty;
    fe.wfi_wfiReq                   = cb.io_frontend_wfi_wfiReq;

    // Backend CSR / Fence / SFENCE -> Frontend
    fe.sfence_valid = be.sfence.valid;
    fe.sfence_rs1   = be.sfence.rs1;
    fe.sfence_rs2   = be.sfence.rs2;
    fe.sfence_addr  = be.sfence.addr;
    fe.sfence_id    = be.sfence.id;
    fe.sfence_hv    = be.sfence.hv;
    fe.sfence_hg    = be.sfence.hg;
    fe.fencei       = be.fencei;

    fe.tlbCsr_satp_mode         = be.tlbCsr.satp_mode;
    fe.tlbCsr_satp_asid         = be.tlbCsr.satp_asid;
    fe.tlbCsr_satp_ppn          = be.tlbCsr.satp_ppn;
    fe.tlbCsr_satp_changed      = be.tlbCsr.satp_changed;
    fe.tlbCsr_vsatp_mode        = be.tlbCsr.vsatp_mode;
    fe.tlbCsr_vsatp_asid        = be.tlbCsr.vsatp_asid;
    fe.tlbCsr_vsatp_ppn         = be.tlbCsr.vsatp_ppn;
    fe.tlbCsr_vsatp_changed     = be.tlbCsr.vsatp_changed;
    fe.tlbCsr_hgatp_mode        = be.tlbCsr.hgatp_mode;
    fe.tlbCsr_hgatp_vmid        = be.tlbCsr.hgatp_vmid;
    fe.tlbCsr_hgatp_ppn         = be.tlbCsr.hgatp_ppn;
    fe.tlbCsr_hgatp_changed     = be.tlbCsr.hgatp_changed;
    fe.tlbCsr_priv_mxr          = be.tlbCsr.priv_mxr;
    fe.tlbCsr_priv_sum          = be.tlbCsr.priv_sum;
    fe.tlbCsr_priv_vmxr         = be.tlbCsr.priv_vmxr;
    fe.tlbCsr_priv_vsum         = be.tlbCsr.priv_vsum;
    fe.tlbCsr_priv_virt         = be.tlbCsr.priv_virt;
    fe.tlbCsr_priv_virt_changed = be.tlbCsr.priv_virt_changed;
    fe.tlbCsr_priv_spvp         = be.tlbCsr.priv_spvp;
    fe.tlbCsr_priv_imode        = be.tlbCsr.priv_imode;
    fe.tlbCsr_priv_dmode        = be.tlbCsr.priv_dmode;

    fe.csrCtrl_l1I_pf_enable          = be.customCtrl.l1I_pf_enable;
    fe.csrCtrl_ubtbEnable             = be.customCtrl.ubtb_enable;
    fe.csrCtrl_abtbEnable             = be.customCtrl.abtb_enable;
    fe.csrCtrl_mbtbEnable             = be.customCtrl.mbtb_enable;
    fe.csrCtrl_tageEnable             = be.customCtrl.tage_enable;
    fe.csrCtrl_scEnable               = be.customCtrl.sc_enable;
    fe.csrCtrl_ittageEnable           = be.customCtrl.ittage_enable;
    fe.csrCtrl_distribute_csr_w_valid = be.customCtrl.distribute_csr_w_valid;
    fe.csrCtrl_distribute_csr_w_addr  = be.customCtrl.distribute_csr_w_addr;
    fe.csrCtrl_distribute_csr_w_data  = be.customCtrl.distribute_csr_w_data;
    fe.csrCtrl_fsIsOff                = be.customCtrl.fsIsOff;
}

void XSCore::evalComb(bool rst) {
    if (in_reset != rst) {
        reset(rst);
    }
    if (rst) {
        return;
    }

    // Converge combinational DAG across pure 2-phase (.q -> .d) XSCore subsystems:
    // 1. Expose pure Moore (.q) outputs from MemBlock without stale T-1 issue/enq inputs
    memblock->io.redirect.valid = false;
    for (auto& ld : memblock->io.intIssue_lda) ld.valid = false;
    for (auto& st : memblock->io.intIssue_sta) st.valid = false;
    for (auto& sd : memblock->io.intIssue_std) sd.valid = false;
    for (auto& vi : memblock->io.vecIssue)     vi.valid = false;
    for (auto& eq : memblock->io.enqLsq_req)   { eq = {}; eq.iqAccept = false; }
    memblock->io.wakeupToLRQ_valid.fill(false);
    const MemBlockCoreInputSnapshot step1_mb_inputs = captureMemBlockInputs(memblock->io);
    memblock->evalComb();

    // 2. Expose cycle-T Moore (.q) outputs from Backend (toMemExu, wakeupToLRQ, wakeUpToDispatch)
    wireCtrlAndMemToBackend();
    backend->evalComb();

    // 3. Evaluate CtrlBlock Pass 1 (Dispatch needAlloc & ROB/Redirect)
    wireBackendAndMemToCtrl();
    ctrlblock->evalComb();

    // 4. Evaluate MemBlock with cycle-T Backend issue ports + CtrlBlock lsqEnq needAlloc
    wireCtrlAndBackendToMem();
    const auto prev_iq_accept = ctrlblock->io_toMem_lsqEnqIO_iqAccept;
    const bool prev_redir_v   = ctrlblock->io_redirect.valid;
    if (hasStep4ActiveSignals(memblock->io) ||
        !sameMemBlockInputs(step1_mb_inputs, captureMemBlockInputs(memblock->io))) {
        memblock->evalComb();
    }

    // 5. Final Backend pass: latches Dispatch uops, flushes, cycle-T MemBlock wakeup[0..2] & STD writeback
    wireCtrlAndMemToBackend();
    backend->evalComb();

    // 6. Final CtrlBlock settle (latches Backend wbToCtrl incl. STD & final iqAccept)
    wireBackendAndMemToCtrl();
    ctrlblock->evalComb();

    if (ctrlblock->io_redirect.valid != prev_redir_v ||
        ctrlblock->io_toMem_lsqEnqIO_iqAccept != prev_iq_accept) {
        wireCtrlAndBackendToMem();
        memblock->evalComb();
    }

    wireToFrontend();
    frontend->evalComb();

    // Propagate Mealy FTQ/IFU write ports (gated on redirect) directly into CtrlBlock pcMem/gpaMem
    constexpr uint64_t kMask50 = (1ULL << 50) - 1ULL;
    ctrlblock->io_frontend_fromFtq_wen                               = frontend->io.fromFtq_wen;
    ctrlblock->io_frontend_fromFtq_ftqIdx                            = frontend->io.fromFtq_ftqIdx;
    ctrlblock->io_frontend_fromFtq_startPc_addr                      = frontend->io.fromFtq_startPc_addr;
    ctrlblock->pcMem_wen_d1_reg.write(frontend->io.fromFtq_wen);
    ctrlblock->pcMem_waddr_d1_reg.update(static_cast<uint8_t>(frontend->io.fromFtq_ftqIdx & 0x3Fu), frontend->io.fromFtq_wen);
    ctrlblock->pcMem_wdata_d1_reg.update(frontend->io.fromFtq_startPc_addr & kMask50, frontend->io.fromFtq_wen);

    ctrlblock->io_frontend_fromIfu_gpAddrMem_wen                     = frontend->io.fromIfu_gpAddrMem_wen;
    ctrlblock->io_frontend_fromIfu_gpAddrMem_waddr                   = frontend->io.fromIfu_gpAddrMem_waddr;
    ctrlblock->io_frontend_fromIfu_gpAddrMem_wdata.gpaddr            = frontend->io.fromIfu_gpAddrMem_wdata_gpaddr;
    ctrlblock->io_frontend_fromIfu_gpAddrMem_wdata.isForVSnonLeafPTE = frontend->io.fromIfu_gpAddrMem_wdata_isForVSnonLeafPTE;
    ctrlblock->gpa_mem.evalUpdates(frontend->io.fromIfu_gpAddrMem_wen,
                                   frontend->io.fromIfu_gpAddrMem_waddr,
                                   ctrlblock->io_frontend_fromIfu_gpAddrMem_wdata,
                                   ctrlblock->getROB()->io_readGPAMemAddr.valid,
                                   static_cast<uint8_t>(ctrlblock->getROB()->io_readGPAMemAddr.ftqPtr.value),
                                   ctrlblock->getROB()->io_readGPAMemAddr.ftqOffset);
    ctrlblock->io_frontend_wfi_wfiSafe                               = frontend->io.wfi_wfiSafe;

    // Evaluate FrontendBridge 2x Queue2 buffers
    ICacheABundle ica{frontend->io.icache_a_source, frontend->io.icache_a_address, frontend->io.icache_a_user_alias};
    fb_icache_a.evalComb(frontend->io.icache_a_valid, ica, fb_icache_a_out_ready);
    fb_icache_d.evalComb(fb_icache_d_in_valid, fb_icache_d_in_bits, true);

    InstrUncacheABundle iua{frontend->io.uncache_a_address,
                            frontend->io.uncache_a_user_memPageType_NC,
                            frontend->io.uncache_a_user_memBackType_MM};
    fb_iuncache_a.evalComb(frontend->io.uncache_a_valid, iua, fb_iuncache_a_out_ready);
    fb_iuncache_d.evalComb(fb_iuncache_d_in_valid, fb_iuncache_d_in_bits, true);

    fb_ictrl_a.evalComb(fb_ictrl_a_in_valid, fb_ictrl_a_in_bits, frontend->io.icache_ctrl_a_ready);
    ICacheCtrlDBundle icd{frontend->io.icache_ctrl_d_opcode, frontend->io.icache_ctrl_d_size,
                          frontend->io.icache_ctrl_d_source, frontend->io.icache_ctrl_d_data};
    fb_ictrl_d.evalComb(frontend->io.icache_ctrl_d_valid, icd, fb_ictrl_d_out_ready);

    // Export L2TLB response & PMP & WFI to XSTile
    io_l2_tlb_req.resp_valid   = memblock->io.l2_tlb_req.resp_valid;
    io_l2_tlb_req.resp_paddr_0 = memblock->io.l2_tlb_req.resp_paddr_0;
    io_l2_tlb_req.resp_pbmt_0  = memblock->io.l2_tlb_req.resp_pbmt_0;
    io_l2_tlb_req.resp_miss    = memblock->io.l2_tlb_req.resp_miss;
    io_l2_tlb_req.resp_gpf_ld  = memblock->io.l2_tlb_req.resp_gpf_ld;
    io_l2_tlb_req.resp_pf_ld   = memblock->io.l2_tlb_req.resp_pf_ld;
    io_l2_tlb_req.resp_af_ld   = memblock->io.l2_tlb_req.resp_af_ld;
    io_l2_pmp_resp             = memblock->io.l2_pmp_resp;
    io_cpu_wfi                 = ctrlblock->io_toTop_cpuWfi;
}

void XSCore::posedge(bool rst) {
    if (in_reset != rst) {
        reset(rst);
    }
    frontend->posedge();
    ctrlblock->posedge();
    backend->posedge();
    memblock->posedge();

    fb_icache_a.posedge(rst);
    fb_icache_d.posedge(rst);
    fb_iuncache_a.posedge(rst);
    fb_iuncache_d.posedge(rst);
    fb_ictrl_a.posedge(rst);
    fb_ictrl_d.posedge(rst);
}

// =========================================================================
// XSTile Implementation (1:1 XSTile.scala + L2Top.scala)
// =========================================================================

XSTile::XSTile()
    : core(std::make_unique<XSCore>()),
      l2_cache(std::make_unique<CoupledL2>()),
      current_reset(true) {
    l2_cache->setFastTileMode(true);
    reset();
}

XSTile::~XSTile() = default;

void XSTile::reset() {
    current_reset = true;
    core->reset(true);
    l2_cache->reset(true);

    ptw_l2_buf_a.reset();
    ptw_l2_buf_d.reset();
    for (size_t s = 0; s < 4; ++s) {
        slice_buf_a[s].reset();
        slice_buf_b[s].reset();
        slice_buf_c[s].reset();
        slice_buf_d[s].reset();
        slice_buf_e[s].reset();
        xbar5_a_mask[s] = Reg<uint8_t>{0x7u};
        xbar5_d_beats_left[s].reset();
        xbar5_d_locked_src[s].reset();
    }
    xbar5_b_mask[0] = Reg<uint8_t>{0x3u};
    xbar5_b_mask[1] = Reg<uint8_t>{0x3u};
    xbar5_d_mask[0] = Reg<uint8_t>{0x3u};
    xbar5_d_mask[1] = Reg<uint8_t>{0x3u};
    xbar5_d_mask[2] = Reg<uint8_t>{0xFu};
    xbar5_d_mask[3] = Reg<uint8_t>{0xFu};
    xbar6_a_mask = Reg<uint8_t>{0x3u};

    i_mmio_buf_a.reset();
    i_mmio_buf_d.reset();
    d_mmio_buf_a.reset();
    d_mmio_buf_d.reset();
    l2_mmio_buf_a.reset();
    l2_mmio_buf_d.reset();
    ictrl_mmio_buf_a.reset();
    ictrl_mmio_buf_d.reset();

    clint_time_valid_reg.reset();
    clint_time_bits_reg.reset();
    reset_vec_delay.reset(DefaultConfigParams::FlashResetVector);
    tile_intr_buf.reset();
}

void XSTile::evalComb(bool tile_reset) {
    if (current_reset != tile_reset) {
        current_reset = tile_reset;
        core->reset(tile_reset);
        l2_cache->reset(tile_reset);
    }
    if (tile_reset) {
        return;
    }

    auto& mb = core->getMemBlock()->io;

    // ---------------------------------------------------------------------
    // Step 1: Wire Moore Queue2 outputs from L2Top buffers into CoupledL2
    //         and evaluate CoupledL2 (producing l2_hint, l2_tlb_req, TL B/D)
    // ---------------------------------------------------------------------
    l2_cache->nodeID = io_nodeID;
    for (size_t s = 0; s < 4; ++s) {
        auto& tl = l2_cache->tl_in[s];
        tl.a_valid = slice_buf_a[s].deqValid();
        if (tl.a_valid) {
            const auto& ab = slice_buf_a[s].deqBits();
            tl.a_opcode          = ab.opcode;
            tl.a_param           = ab.param;
            tl.a_size            = ab.size;
            tl.a_source          = ab.source;
            tl.a_address         = ab.address;
            tl.a_user_reqSource  = ab.user_reqSource;
            tl.a_user_alias      = ab.user_alias;
            tl.a_user_vaddr      = ab.user_vaddr;
            tl.a_user_needHint   = ab.user_needHint;
            tl.a_echo_isKeyword  = ab.echo_isKeyword;
            tl.a_corrupt         = ab.corrupt;
        }
        tl.b_ready = slice_buf_b[s].enqReady();

        tl.c_valid = slice_buf_c[s].deqValid();
        if (tl.c_valid) {
            const auto& cb = slice_buf_c[s].deqBits();
            tl.c_opcode  = cb.opcode;
            tl.c_param   = cb.param;
            tl.c_size    = cb.size;
            tl.c_source  = cb.source;
            tl.c_address = cb.address;
            tl.c_data.words = cb.data;
            tl.c_corrupt = cb.corrupt;
        }
        tl.d_ready = slice_buf_d[s].enqReady();

        tl.e_valid = slice_buf_e[s].deqValid();
        if (tl.e_valid) {
            tl.e_sink = slice_buf_e[s].deqBits().sink;
        }
    }

    l2_cache->mmio_in.a_valid = l2_mmio_buf_a.deqValid();
    if (l2_cache->mmio_in.a_valid) {
        const auto& ma = l2_mmio_buf_a.deqBits();
        l2_cache->mmio_in.a_opcode             = ma.opcode;
        l2_cache->mmio_in.a_param              = ma.param;
        l2_cache->mmio_in.a_size               = ma.size;
        l2_cache->mmio_in.a_source             = ma.source;
        l2_cache->mmio_in.a_address            = ma.address;
        l2_cache->mmio_in.a_user_memBackType_MM = ma.user_memBackType_MM;
        l2_cache->mmio_in.a_user_memPageType_NC = ma.user_memPageType_NC;
        l2_cache->mmio_in.a_mask               = ma.mask;
        l2_cache->mmio_in.a_data               = ma.data;
        l2_cache->mmio_in.a_corrupt            = ma.corrupt;
    }
    l2_cache->mmio_in.d_ready = l2_mmio_buf_d.enqReady();

    // Clear combinational L1 -> L2 prefetch & TLB resp before core->evalComb()
    l2_cache->pf_recv_in.addr_valid = false;
    l2_cache->l2_tlb_req.resp_valid = false;

    struct L2CoreInputSnapshot {
        l2::PfRecvInBundle pf_recv;
        l2::PfCtrlFromCoreBundle pf_ctrl;
        bool resp_valid;
        uint64_t resp_paddr_0;
        uint8_t resp_pbmt;
        bool resp_miss;
        bool resp_excp_gpf_ld;
        bool resp_excp_pf_ld;
        bool resp_excp_af_ld;
        bool pmp_resp_ld;
        bool pmp_resp_mmio;
    };
    auto captureL2CoreInputs = [&]() noexcept -> L2CoreInputSnapshot {
        return L2CoreInputSnapshot{
            l2_cache->pf_recv_in,
            l2_cache->pfCtrlFromCore,
            l2_cache->l2_tlb_req.resp_valid,
            l2_cache->l2_tlb_req.resp_paddr_0,
            l2_cache->l2_tlb_req.resp_pbmt,
            l2_cache->l2_tlb_req.resp_miss,
            l2_cache->l2_tlb_req.resp_excp_gpf_ld,
            l2_cache->l2_tlb_req.resp_excp_pf_ld,
            l2_cache->l2_tlb_req.resp_excp_af_ld,
            l2_cache->l2_tlb_req.pmp_resp_ld,
            l2_cache->l2_tlb_req.pmp_resp_mmio,
        };
    };
    auto sameL2CoreInputs = [](const L2CoreInputSnapshot& a,
                               const L2CoreInputSnapshot& b) noexcept -> bool {
        return a.pf_recv.addr_valid == b.pf_recv.addr_valid &&
               (!a.pf_recv.addr_valid ||
                (a.pf_recv.addr == b.pf_recv.addr &&
                 a.pf_recv.pf_source == b.pf_recv.pf_source)) &&
               a.pf_ctrl.l2_pf_master_en == b.pf_ctrl.l2_pf_master_en &&
               a.pf_ctrl.l2_pf_recv_en == b.pf_ctrl.l2_pf_recv_en &&
               a.pf_ctrl.l2_pbop_en == b.pf_ctrl.l2_pbop_en &&
               a.pf_ctrl.l2_vbop_en == b.pf_ctrl.l2_vbop_en &&
               a.pf_ctrl.l2_tp_en == b.pf_ctrl.l2_tp_en &&
               a.pf_ctrl.l2_cdp_en == b.pf_ctrl.l2_cdp_en &&
               a.pf_ctrl.l2_pf_delay_latency == b.pf_ctrl.l2_pf_delay_latency &&
               a.resp_valid == b.resp_valid &&
               a.resp_paddr_0 == b.resp_paddr_0 &&
               a.resp_pbmt == b.resp_pbmt &&
               a.resp_miss == b.resp_miss &&
               a.resp_excp_gpf_ld == b.resp_excp_gpf_ld &&
               a.resp_excp_pf_ld == b.resp_excp_pf_ld &&
               a.resp_excp_af_ld == b.resp_excp_af_ld &&
               a.pmp_resp_ld == b.pmp_resp_ld &&
               a.pmp_resp_mmio == b.pmp_resp_mmio;
    };
    L2CoreInputSnapshot last_l2_inputs = captureL2CoreInputs();
    l2_cache->evalComb();

    // ---------------------------------------------------------------------
    // Step 2: Wire L2Top -> XSCore (hints, L2TLB req, clintTime, interrupts,
    //         TLXbar_5 B/D channels -> DCache / ICache / PTW)
    // ---------------------------------------------------------------------
    core->io_hartId       = io_hartId;
    core->io_reset_vector = reset_vec_delay.evalComb(io_reset_vector);
    core->io_clintTime    = {clint_time_valid_reg.read(), clint_time_bits_reg.read()};
    core->io_extIntr      = tile_intr_buf.read();
    clint_time_valid_reg.write(io_clintTime.valid);
    clint_time_bits_reg.update(io_clintTime.bits, io_clintTime.valid);
    tile_intr_buf.write(io_extIntr);

    for (size_t ch = 0; ch < 2; ++ch) {
        core->io_l2_hint[ch].valid     = l2_cache->l2_hint[ch].valid;
        core->io_l2_hint[ch].sourceId  = static_cast<uint8_t>(l2_cache->l2_hint[ch].sourceId & 0xFu);
        core->io_l2_hint[ch].isKeyword = l2_cache->l2_hint[ch].isKeyword;
    }
    core->io_l2_tlb_req.req_valid      = l2_cache->l2_tlb_req.req_valid;
    core->io_l2_tlb_req.req_vaddr      = l2_cache->l2_tlb_req.req_vaddr;
    core->io_l2_tlb_req.req_isPrefetch = l2_cache->l2_tlb_req.req_isPrefetch;

    // TLXbar_5 Channel B (1:1 TLXbar_5.sv readys_mask_4 / readys_mask_6 2-way RR: Slice 0/2 -> dcache_0, Slice 1/3 -> dcache_1)
    std::array<bool, 4> slice_b_deq_ready{false, false, false, false};
    std::array<int, 2> b_win_rel{-1, -1};
    for (size_t ch = 0; ch < 2; ++ch) {
        size_t s0 = ch;
        size_t s1 = ch + 2;
        std::array<bool, 2> b_req{slice_buf_b[s0].deqValid(), slice_buf_b[s1].deqValid()};
        int w = rrSelectLowestFirst<2>(b_req, xbar5_b_mask[ch].read());
        b_win_rel[ch] = w;
        mb.dcache_tl[ch].b_valid = (w >= 0);
        if (w >= 0) {
            size_t pick = (w == 0) ? s0 : s1;
            const auto& bb = slice_buf_b[pick].deqBits();
            mb.dcache_tl[ch].b_bits.opcode  = bb.opcode;
            mb.dcache_tl[ch].b_bits.param   = bb.param;
            mb.dcache_tl[ch].b_bits.size    = 6;
            mb.dcache_tl[ch].b_bits.source  = 0;
            mb.dcache_tl[ch].b_bits.address = bb.address;
            mb.dcache_tl[ch].b_bits.data    = bb.data;
            slice_b_deq_ready[pick] = true; // refreshed after core->evalComb() with b_ready
        }
    }

    // TLXbar_5 Channel D (Slices 0..3 -> dcache_0(0), dcache_1(1), ICache(2), PTW(3))
    // Decode target client for each slice's head D beat:
    //   0x40..0x7F -> dcache_0 (0), 0x00..0x3F -> dcache_1 (1), 0x90..0x9F -> ICache (2), 0x80..0x8F -> PTW (3)
    auto decodeDTarget = [](uint8_t src) noexcept -> int {
        if ((src & 0xF0u) == 0x90u) return 2;
        if ((src & 0xF0u) == 0x80u) return 3;
        if ((src & 0xC0u) == 0x40u) return 0;
        return 1;
    };

    std::array<int, 4> d_win_slice{-1, -1, -1, -1};
    // dcache_0 (target 0: slices 0, 2) & dcache_1 (target 1: slices 1, 3)
    for (size_t ch = 0; ch < 2; ++ch) {
        size_t s0 = ch;
        size_t s1 = ch + 2;
        std::array<bool, 2> req{
            slice_buf_d[s0].deqValid() && decodeDTarget(slice_buf_d[s0].deqBits().source) == static_cast<int>(ch),
            slice_buf_d[s1].deqValid() && decodeDTarget(slice_buf_d[s1].deqBits().source) == static_cast<int>(ch)
        };
        if (xbar5_d_beats_left[ch].read() > 0) {
            uint8_t lk = xbar5_d_locked_src[ch].read() & 1u;
            d_win_slice[ch] = req[lk] ? static_cast<int>(lk == 0 ? s0 : s1) : -1;
        } else {
            int w = rrSelectLowestFirst<2>(req, xbar5_d_mask[ch].read());
            d_win_slice[ch] = (w == 0) ? static_cast<int>(s0) : (w == 1 ? static_cast<int>(s1) : -1);
        }
    }
    // ICache (target 2: slices 0..3) & PTW (target 3: slices 0..3)
    for (size_t tgt = 2; tgt < 4; ++tgt) {
        std::array<bool, 4> req{};
        for (size_t s = 0; s < 4; ++s) {
            req[s] = slice_buf_d[s].deqValid() && decodeDTarget(slice_buf_d[s].deqBits().source) == static_cast<int>(tgt);
        }
        if (xbar5_d_beats_left[tgt].read() > 0) {
            uint8_t lk = xbar5_d_locked_src[tgt].read() & 3u;
            d_win_slice[tgt] = req[lk] ? static_cast<int>(lk) : -1;
        } else {
            d_win_slice[tgt] = rrSelectLowestFirst<4>(req, xbar5_d_mask[tgt].read());
        }
    }

    for (size_t ch = 0; ch < 2; ++ch) {
        int ws = d_win_slice[ch];
        mb.dcache_tl[ch].d_valid = (ws >= 0);
        if (ws >= 0) {
            const auto& db = slice_buf_d[ws].deqBits();
            mb.dcache_tl[ch].d_bits.opcode = db.opcode;
            mb.dcache_tl[ch].d_bits.param  = db.param;
            mb.dcache_tl[ch].d_bits.size   = db.size;
            mb.dcache_tl[ch].d_bits.source = static_cast<uint8_t>(db.source & 0x3Fu);
            mb.dcache_tl[ch].d_bits.sink   = static_cast<uint16_t>(((3u - static_cast<uint32_t>(ws)) << 8) | db.sink);
            mb.dcache_tl[ch].d_bits.denied = db.denied;
            mb.dcache_tl[ch].d_bits.data   = db.data;
            mb.dcache_tl[ch].d_bits.corrupt = db.corrupt;
        }
    }

    core->fb_icache_d_in_valid = (d_win_slice[2] >= 0) && core->fb_icache_d.enqReady();
    if (d_win_slice[2] >= 0) {
        const auto& db = slice_buf_d[d_win_slice[2]].deqBits();
        core->fb_icache_d_in_bits.opcode  = db.opcode;
        core->fb_icache_d_in_bits.size    = db.size;
        core->fb_icache_d_in_bits.source  = static_cast<uint8_t>(db.source & 0xFu);
        core->fb_icache_d_in_bits.denied  = db.denied;
        core->fb_icache_d_in_bits.data    = db.data;
        core->fb_icache_d_in_bits.corrupt = db.corrupt;
    }

    mb.ptw_tl_a_ready = ptw_l2_buf_a.enqReady();
    mb.ptw_tl_d_valid = ptw_l2_buf_d.deqValid();
    if (mb.ptw_tl_d_valid) {
        mb.ptw_tl_d_bits = ptw_l2_buf_d.deqBits();
    }

    // Uncached D-channel Moore buffers -> FrontendBridge & MemBlock
    core->fb_iuncache_a_out_ready = i_mmio_buf_a.enqReady();
    core->fb_iuncache_d_in_valid  = i_mmio_buf_d.deqValid() && core->fb_iuncache_d.enqReady();
    if (i_mmio_buf_d.deqValid()) {
        const auto& ud = i_mmio_buf_d.deqBits();
        core->fb_iuncache_d_in_bits.source  = (ud.source & 1u) != 0u;
        core->fb_iuncache_d_in_bits.denied  = ud.denied;
        core->fb_iuncache_d_in_bits.data    = ud.data;
        core->fb_iuncache_d_in_bits.corrupt = ud.corrupt;
    }

    mb.uncache_tl_a_ready = d_mmio_buf_a.enqReady();
    mb.uncache_tl_d_valid = d_mmio_buf_d.deqValid();
    if (mb.uncache_tl_d_valid) {
        const auto& ud = d_mmio_buf_d.deqBits();
        mb.uncache_tl_d_bits.opcode  = ud.opcode;
        mb.uncache_tl_d_bits.param   = ud.param;
        mb.uncache_tl_d_bits.size    = ud.size;
        mb.uncache_tl_d_bits.source  = static_cast<uint8_t>(ud.source & 0xFu);
        mb.uncache_tl_d_bits.sink    = ud.sink ? 1u : 0u;
        mb.uncache_tl_d_bits.denied  = ud.denied;
        mb.uncache_tl_d_bits.data    = ud.data;
        mb.uncache_tl_d_bits.corrupt = ud.corrupt;
    }

    core->fb_ictrl_a_in_valid = ictrl_mmio_buf_a.deqValid();
    if (core->fb_ictrl_a_in_valid) {
        core->fb_ictrl_a_in_bits = ictrl_mmio_buf_a.deqBits();
    }
    core->fb_ictrl_d_out_ready = ictrl_mmio_buf_d.enqReady();

    // ---------------------------------------------------------------------
    // Step 3: Compute TLXbar_5 A/C/E ready backpressure & evaluate XSCore
    // ---------------------------------------------------------------------
    // First compute C/E ready (1-to-2 demux per DCache channel, zero multi-master contention)
    for (size_t ch = 0; ch < 2; ++ch) {
        size_t cs = (mb.dcache_tl[ch].c_bits.address >> 6) & 3ULL;
        mb.dcache_tl[ch].c_ready = ((cs & 1ULL) == ch) ? slice_buf_c[cs].enqReady() : false;

        uint16_t esink = mb.dcache_tl[ch].e_bits.sink;
        size_t es = 3u - ((esink >> 8) & 3u);
        mb.dcache_tl[ch].e_ready = slice_buf_e[es].enqReady();
        mb.dcache_tl[ch].a_ready = true; // refined right after core->evalComb()
    }
    core->fb_icache_a_out_ready = true;

    core->evalComb(false);

    auto syncCoreToL2Prefetch = [&]() {
        l2_cache->pf_recv_in.addr_valid = mb.l2_pf_sender_out.addr_valid;
        l2_cache->pf_recv_in.addr       = mb.l2_pf_sender_out.addr;
        l2_cache->pf_recv_in.pf_source  = mb.l2_pf_sender_out.pf_source;

        const auto& cc = core->getBackend()->io.customCtrl;
        l2_cache->pfCtrlFromCore.l2_pf_master_en     = mb.outer_l2Pf_en;
        l2_cache->pfCtrlFromCore.l2_pf_recv_en       = cc.l2_pf_recv_enable;
        l2_cache->pfCtrlFromCore.l2_pbop_en          = mb.outer_l2Pf_pbop_en;
        l2_cache->pfCtrlFromCore.l2_vbop_en          = mb.outer_l2Pf_vbop_en;
        l2_cache->pfCtrlFromCore.l2_tp_en            = mb.outer_l2Pf_tp_en;
        l2_cache->pfCtrlFromCore.l2_cdp_en           = cc.l2_pf_cdp_enable;
        l2_cache->pfCtrlFromCore.l2_pf_delay_latency = cc.l2_pf_delay_latency;

        l2_cache->l2_tlb_req.resp_valid       = core->io_l2_tlb_req.resp_valid;
        l2_cache->l2_tlb_req.resp_paddr_0     = core->io_l2_tlb_req.resp_paddr_0;
        l2_cache->l2_tlb_req.resp_pbmt        = core->io_l2_tlb_req.resp_pbmt_0;
        l2_cache->l2_tlb_req.resp_miss        = core->io_l2_tlb_req.resp_miss;
        l2_cache->l2_tlb_req.resp_excp_gpf_ld = core->io_l2_tlb_req.resp_gpf_ld;
        l2_cache->l2_tlb_req.resp_excp_pf_ld  = core->io_l2_tlb_req.resp_pf_ld;
        l2_cache->l2_tlb_req.resp_excp_af_ld  = core->io_l2_tlb_req.resp_af_ld;
        l2_cache->l2_tlb_req.pmp_resp_ld      = core->io_l2_pmp_resp.ld;
        l2_cache->l2_tlb_req.pmp_resp_mmio    = core->io_l2_pmp_resp.mmio;
    };
    syncCoreToL2Prefetch();
    L2CoreInputSnapshot cur_l2_inputs = captureL2CoreInputs();
    if (!sameL2CoreInputs(last_l2_inputs, cur_l2_inputs)) {
        l2_cache->evalComb();
        last_l2_inputs = cur_l2_inputs;
    }

    // ---------------------------------------------------------------------
    // Step 4: Settle TLXbar_5 (A, B, C, D, E) & TLXbar_6 (MMIO)
    // ---------------------------------------------------------------------
    // Candidates for TLXbar_5 Channel A:
    //   slot 0: dcache_0 (on slices 0,2) or dcache_1 (on slices 1,3)
    //   slot 1: core->fb_icache_a
    //   slot 2: ptw_l2_buf_a
    std::array<bool, 2> dc_a_granted{false, false};
    bool ic_a_granted  = false;
    bool ptw_a_granted = false;

    for (size_t s = 0; s < 4; ++s) {
        size_t ch = s & 1u;
        bool dc_v  = mb.dcache_tl[ch].a_valid && (((mb.dcache_tl[ch].a_bits.address >> 6) & 3ULL) == s);
        bool ic_v  = core->fb_icache_a.deqValid() && (((core->fb_icache_a.deqBits().address >> 6) & 3ULL) == s);
        bool ptw_v = ptw_l2_buf_a.deqValid() && (((ptw_l2_buf_a.deqBits().address >> 6) & 3ULL) == s);

        std::array<bool, 3> req{dc_v, ic_v, ptw_v};
        int win = rrSelectLowestFirst<3>(req, xbar5_a_mask[s].read());
        bool out_rdy = slice_buf_a[s].enqReady();

        CachedABeat ab{};
        bool a_fire = (win >= 0) && out_rdy;
        if (win == 0) {
            const auto& da = mb.dcache_tl[ch].a_bits;
            ab.opcode         = da.opcode;
            ab.param          = da.param;
            ab.size           = da.size;
            ab.source         = static_cast<uint8_t>(((ch == 0) ? 0x40u : 0x00u) | (da.source & 0x3Fu));
            ab.address        = da.address;
            ab.user_reqSource = da.user_reqSource;
            ab.user_alias     = da.user_alias;
            ab.user_vaddr     = da.user_vaddr;
            ab.user_needHint  = da.user_needHint;
            ab.mask           = da.mask;
            ab.data           = da.data;
            ab.corrupt        = da.corrupt;
            dc_a_granted[ch]  = out_rdy;
        } else if (win == 1) {
            const auto& ia = core->fb_icache_a.deqBits();
            ab.opcode         = 4u; // Get
            ab.param          = 0u;
            ab.size           = 6u;
            ab.source         = static_cast<uint8_t>(0x90u | (ia.source & 0xFu));
            ab.address        = ia.address;
            ab.user_reqSource = 1u;
            ab.user_alias     = ia.user_alias;
            ic_a_granted      = out_rdy;
        } else if (win == 2) {
            const auto& pa = ptw_l2_buf_a.deqBits();
            ab.opcode         = pa.opcode;
            ab.param          = pa.param;
            ab.size           = pa.size;
            ab.source         = static_cast<uint8_t>(0x80u | (pa.source & 0xFu));
            ab.address        = pa.address;
            ab.user_reqSource = pa.user_reqSource;
            ab.mask           = pa.mask;
            ab.data           = pa.data;
            ab.corrupt        = pa.corrupt;
            ptw_a_granted     = out_rdy;
        }

        slice_buf_a[s].evalComb(win >= 0, ab, l2_cache->tl_in[s].a_ready);
        xbar5_a_mask[s].write(a_fire ? rrUpdateMask<3>(win) : xbar5_a_mask[s].read());
    }

    // Re-settle XSCore outer ready signals ONLY if DCache/ICache A or C/E ready changed
    bool outer_ready_changed = false;
    for (size_t ch = 0; ch < 2; ++ch) {
        size_t s_target = (mb.dcache_tl[ch].a_bits.address >> 6) & 3ULL;
        bool new_a_rdy = mb.dcache_tl[ch].a_valid ? dc_a_granted[ch] : slice_buf_a[s_target].enqReady();
        size_t cs = (mb.dcache_tl[ch].c_bits.address >> 6) & 3ULL;
        bool new_c_rdy = ((cs & 1ULL) == ch) ? slice_buf_c[cs].enqReady() : false;
        size_t es = 3u - ((mb.dcache_tl[ch].e_bits.sink >> 8) & 3u);
        bool new_e_rdy = slice_buf_e[es].enqReady();
        if (new_a_rdy != mb.dcache_tl[ch].a_ready ||
            new_c_rdy != mb.dcache_tl[ch].c_ready ||
            new_e_rdy != mb.dcache_tl[ch].e_ready) {
            outer_ready_changed = true;
        }
        mb.dcache_tl[ch].a_ready = new_a_rdy;
        mb.dcache_tl[ch].c_ready = new_c_rdy;
        mb.dcache_tl[ch].e_ready = new_e_rdy;
    }
    bool new_ic_rdy = core->fb_icache_a.deqValid() ? ic_a_granted : true;
    if (new_ic_rdy != core->fb_icache_a_out_ready) {
        outer_ready_changed = true;
    }
    core->fb_icache_a_out_ready = new_ic_rdy;
    if (outer_ready_changed) {
        core->evalComb(false);
        syncCoreToL2Prefetch();
        L2CoreInputSnapshot step4_l2_inputs = captureL2CoreInputs();
        if (!sameL2CoreInputs(last_l2_inputs, step4_l2_inputs)) {
            l2_cache->evalComb();
            last_l2_inputs = step4_l2_inputs;
        }
    }

    // Update ptw_l2_buf_a & ptw_l2_buf_d
    ptw_l2_buf_a.evalComb(mb.ptw_tl_a_valid, mb.ptw_tl_a_bits, ptw_a_granted);
    PtwTlBundleD ptw_d_in{};
    bool ptw_d_in_valid = (d_win_slice[3] >= 0);
    if (ptw_d_in_valid) {
        const auto& db = slice_buf_d[d_win_slice[3]].deqBits();
        ptw_d_in.opcode  = db.opcode;
        ptw_d_in.param   = db.param;
        ptw_d_in.size    = db.size;
        ptw_d_in.source  = static_cast<uint8_t>(db.source & 0xFu);
        ptw_d_in.sink    = db.sink;
        ptw_d_in.denied  = db.denied;
        ptw_d_in.corrupt = db.corrupt;
        ptw_d_in.data    = db.data;
    }
    ptw_l2_buf_d.evalComb(ptw_d_in_valid, ptw_d_in, mb.ptw_tl_d_ready);

    // Update slice_buf_b, slice_buf_c, slice_buf_d, slice_buf_e & D multi-beat locks
    std::array<bool, 4> slice_d_deq_ready{false, false, false, false};
    std::array<bool, 4> d_tgt_ready{
        mb.dcache_tl[0].d_ready,
        mb.dcache_tl[1].d_ready,
        core->fb_icache_d.enqReady(),
        ptw_l2_buf_d.enqReady()
    };
    for (size_t tgt = 0; tgt < 4; ++tgt) {
        int ws = d_win_slice[tgt];
        bool fire = (ws >= 0) && d_tgt_ready[tgt];
        if (ws >= 0 && d_tgt_ready[tgt]) {
            slice_d_deq_ready[ws] = true;
        }
        uint8_t cur_bl = xbar5_d_beats_left[tgt].read();
        uint8_t cur_lk = xbar5_d_locked_src[tgt].read();
        uint8_t cur_mk = xbar5_d_mask[tgt].read();
        if (fire) {
            const auto& db = slice_buf_d[ws].deqBits();
            if (cur_bl > 0) {
                xbar5_d_beats_left[tgt].write(static_cast<uint8_t>(cur_bl - 1u));
                xbar5_d_locked_src[tgt].write(cur_lk);
                xbar5_d_mask[tgt].write(cur_mk);
            } else {
                bool two_beats = tlDHasData(db.opcode) && (db.size >= 6u);
                xbar5_d_beats_left[tgt].write(two_beats ? 1u : 0u);
                if (tgt < 2) {
                    uint8_t rel = (static_cast<size_t>(ws) == tgt) ? 0u : 1u;
                    xbar5_d_locked_src[tgt].write(rel);
                    xbar5_d_mask[tgt].write(rrUpdateMask<2>(static_cast<int>(rel)));
                } else {
                    xbar5_d_locked_src[tgt].write(static_cast<uint8_t>(ws));
                    xbar5_d_mask[tgt].write(rrUpdateMask<4>(ws));
                }
            }
        } else {
            xbar5_d_beats_left[tgt].write(cur_bl);
            xbar5_d_locked_src[tgt].write(cur_lk);
            xbar5_d_mask[tgt].write(cur_mk);
        }
    }

    for (size_t ch = 0; ch < 2; ++ch) {
        bool b_fire = (b_win_rel[ch] >= 0) && mb.dcache_tl[ch].b_ready;
        xbar5_b_mask[ch].write(b_fire ? rrUpdateMask<2>(b_win_rel[ch]) : xbar5_b_mask[ch].read());
    }
    for (size_t s = 0; s < 4; ++s) {
        size_t ch = s & 1u;
        const auto& tl = l2_cache->tl_in[s];

        bool b_rdy = slice_b_deq_ready[s] && mb.dcache_tl[ch].b_ready;
        CachedBBeat b_in{tl.b_opcode, tl.b_param, tl.b_address, tl.b_data.words};
        slice_buf_b[s].evalComb(tl.b_valid, b_in, b_rdy);

        bool c_v = mb.dcache_tl[ch].c_valid && (((mb.dcache_tl[ch].c_bits.address >> 6) & 3ULL) == s);
        CachedCBeat c_in{};
        if (c_v) {
            const auto& dc = mb.dcache_tl[ch].c_bits;
            c_in.opcode  = dc.opcode;
            c_in.param   = dc.param;
            c_in.size    = dc.size;
            c_in.source  = static_cast<uint8_t>(((ch == 0) ? 0x40u : 0x00u) | (dc.source & 0x3Fu));
            c_in.address = dc.address;
            c_in.data    = dc.data;
            c_in.corrupt = dc.corrupt;
        }
        slice_buf_c[s].evalComb(c_v, c_in, tl.c_ready);

        CachedDBeat d_in{};
        d_in.opcode         = tl.d_opcode;
        d_in.param          = tl.d_param;
        d_in.size           = tl.d_size;
        d_in.source         = tl.d_source;
        d_in.sink           = tl.d_sink;
        d_in.denied         = tl.d_denied;
        d_in.echo_isKeyword = tl.d_echo_isKeyword;
        d_in.data           = tl.d_data.words;
        d_in.corrupt        = tl.d_corrupt;
        slice_buf_d[s].evalComb(tl.d_valid, d_in, slice_d_deq_ready[s]);

        uint16_t esink = mb.dcache_tl[ch].e_bits.sink;
        bool e_v = mb.dcache_tl[ch].e_valid && ((3u - ((esink >> 8) & 3u)) == s);
        CachedEBeat e_in{static_cast<uint8_t>(esink & 0xFFu)};
        slice_buf_e[s].evalComb(e_v, e_in, tl.e_ready);
    }

    // ---------------------------------------------------------------------
    // Step 5: TLXbar_6 (Uncached MMIO: InstrUncache [0] + Data Uncache [1])
    // ---------------------------------------------------------------------
    UncachedABeat ia_in{};
    if (core->fb_iuncache_a.deqValid()) {
        const auto& u = core->fb_iuncache_a.deqBits();
        ia_in.opcode             = 4u; // Get
        ia_in.size               = 3u; // 8B
        ia_in.source             = 0u;
        ia_in.address            = u.address;
        ia_in.user_memBackType_MM = u.user_memBackType_MM;
        ia_in.user_memPageType_NC = u.user_memPageType_NC;
        ia_in.mask               = 0xFFu;
    }

    UncachedABeat da_in{};
    if (mb.uncache_tl_a_valid) {
        const auto& u = mb.uncache_tl_a_bits;
        da_in.opcode             = u.opcode;
        da_in.param              = u.param;
        da_in.size               = u.size;
        da_in.source             = u.source & 0xFu;
        da_in.address            = u.address;
        da_in.user_memBackType_MM = u.user_memBackType_MM;
        da_in.user_memPageType_NC = u.user_memPageType_NC;
        da_in.mask               = u.mask;
        da_in.data               = u.data;
        da_in.corrupt            = u.corrupt;
    }

    std::array<bool, 2> mmio_req{i_mmio_buf_a.deqValid(), d_mmio_buf_a.deqValid()};
    int mmio_win = rrSelectLowestFirst<2>(mmio_req, xbar6_a_mask.read());

    bool to_ictrl = false;
    UncachedABeat sel_mmio{};
    if (mmio_win == 0) {
        sel_mmio = i_mmio_buf_a.deqBits();
        sel_mmio.source = 0x10u; // {4'h8, 1'b0}
    } else if (mmio_win == 1) {
        sel_mmio = d_mmio_buf_a.deqBits();
        sel_mmio.source = static_cast<uint8_t>(sel_mmio.source & 0xFu);
    }
    if (mmio_win >= 0) {
        // ICacheCtrl range: 0x38020000 .. 0x38020fff
        to_ictrl = ((sel_mmio.address & ~0xFFFULL) == 0x38020000ULL);
    }

    bool mmio_sink_rdy = to_ictrl ? ictrl_mmio_buf_a.enqReady() : l2_mmio_buf_a.enqReady();
    bool mmio_a_fire   = (mmio_win >= 0) && mmio_sink_rdy;
    xbar6_a_mask.write(mmio_a_fire ? rrUpdateMask<2>(mmio_win) : xbar6_a_mask.read());

    i_mmio_buf_a.evalComb(core->fb_iuncache_a.deqValid(), ia_in, (mmio_win == 0) && mmio_sink_rdy);
    d_mmio_buf_a.evalComb(mb.uncache_tl_a_valid, da_in, (mmio_win == 1) && mmio_sink_rdy);

    XSCore::ICacheCtrlABundle ictrl_a_in{};
    if (mmio_win >= 0 && to_ictrl) {
        ictrl_a_in.opcode  = sel_mmio.opcode;
        ictrl_a_in.size    = sel_mmio.size;
        ictrl_a_in.source  = sel_mmio.source;
        ictrl_a_in.address = static_cast<uint32_t>(sel_mmio.address);
        ictrl_a_in.mask    = sel_mmio.mask;
        ictrl_a_in.data    = sel_mmio.data;
    }
    ictrl_mmio_buf_a.evalComb((mmio_win >= 0) && to_ictrl, ictrl_a_in,
                              core->fb_ictrl_a.enqReady());
    l2_mmio_buf_a.evalComb((mmio_win >= 0) && !to_ictrl, sel_mmio,
                           l2_cache->mmio_in.a_ready);

    // MMIO D-channel return (L2 mmio_in.d or ICacheCtrl.d -> i_mmio_buf_d / d_mmio_buf_d)
    UncachedDBeat l2_md_in{};
    l2_md_in.opcode  = l2_cache->mmio_in.d_opcode;
    l2_md_in.param   = l2_cache->mmio_in.d_param;
    l2_md_in.size    = l2_cache->mmio_in.d_size;
    l2_md_in.source  = l2_cache->mmio_in.d_source;
    l2_md_in.sink    = l2_cache->mmio_in.d_sink;
    l2_md_in.denied  = l2_cache->mmio_in.d_denied;
    l2_md_in.data    = l2_cache->mmio_in.d_data;
    l2_md_in.corrupt = l2_cache->mmio_in.d_corrupt;

    bool has_l2_md    = l2_mmio_buf_d.deqValid();
    bool has_ictrl_md = ictrl_mmio_buf_d.deqValid();
    UncachedDBeat md_out{};
    bool md_valid = has_l2_md || has_ictrl_md;
    if (has_l2_md) {
        md_out = l2_mmio_buf_d.deqBits();
    } else if (has_ictrl_md) {
        const auto& cd = ictrl_mmio_buf_d.deqBits();
        md_out.opcode = cd.opcode;
        md_out.size   = cd.size;
        md_out.source = cd.source;
        md_out.data   = cd.data;
    }

    bool md_to_i = md_valid && ((md_out.source & 0x10u) != 0u);
    bool md_to_d = md_valid && ((md_out.source & 0x10u) == 0u);
    bool md_rdy  = md_to_i ? i_mmio_buf_d.enqReady() : d_mmio_buf_d.enqReady();

    l2_mmio_buf_d.evalComb(l2_cache->mmio_in.d_valid, l2_md_in, has_l2_md && md_rdy);
    ictrl_mmio_buf_d.evalComb(core->fb_ictrl_d.deqValid(), core->fb_ictrl_d.deqBits(),
                              !has_l2_md && has_ictrl_md && md_rdy);

    i_mmio_buf_d.evalComb(md_to_i, md_out, core->fb_iuncache_d.enqReady());
    d_mmio_buf_d.evalComb(md_to_d, md_out, mb.uncache_tl_d_ready);
}

void XSTile::posedge(bool tile_reset) {
    if (current_reset != tile_reset) {
        current_reset = tile_reset;
        core->reset(tile_reset);
        l2_cache->reset(tile_reset);
    }
    core->posedge(tile_reset);
    l2_cache->posedge();

    ptw_l2_buf_a.posedge(tile_reset);
    ptw_l2_buf_d.posedge(tile_reset);
    for (size_t s = 0; s < 4; ++s) {
        slice_buf_a[s].posedge(tile_reset);
        slice_buf_b[s].posedge(tile_reset);
        slice_buf_c[s].posedge(tile_reset);
        slice_buf_d[s].posedge(tile_reset);
        slice_buf_e[s].posedge(tile_reset);
        if (tile_reset) {
            xbar5_a_mask[s] = Reg<uint8_t>{0x7u};
            xbar5_d_beats_left[s].reset();
            xbar5_d_locked_src[s].reset();
        } else {
            xbar5_a_mask[s].posedge();
            xbar5_d_beats_left[s].posedge();
            xbar5_d_locked_src[s].posedge();
        }
    }
    if (tile_reset) {
        xbar5_b_mask[0] = Reg<uint8_t>{0x3u};
        xbar5_b_mask[1] = Reg<uint8_t>{0x3u};
        xbar5_d_mask[0] = Reg<uint8_t>{0x3u};
        xbar5_d_mask[1] = Reg<uint8_t>{0x3u};
        xbar5_d_mask[2] = Reg<uint8_t>{0xFu};
        xbar5_d_mask[3] = Reg<uint8_t>{0xFu};
        xbar6_a_mask    = Reg<uint8_t>{0x3u};
        clint_time_valid_reg.reset();
        clint_time_bits_reg.reset();
        reset_vec_delay.reset(DefaultConfigParams::FlashResetVector);
        tile_intr_buf.reset();
    } else {
        for (auto& m : xbar5_b_mask) m.posedge();
        for (auto& m : xbar5_d_mask) m.posedge();
        xbar6_a_mask.posedge();
        clint_time_valid_reg.posedge();
        clint_time_bits_reg.posedge();
        reset_vec_delay.posedge();
        tile_intr_buf.posedge();
    }

    i_mmio_buf_a.posedge(tile_reset);
    i_mmio_buf_d.posedge(tile_reset);
    d_mmio_buf_a.posedge(tile_reset);
    d_mmio_buf_d.posedge(tile_reset);
    l2_mmio_buf_a.posedge(tile_reset);
    l2_mmio_buf_d.posedge(tile_reset);
    ictrl_mmio_buf_a.posedge(tile_reset);
    ictrl_mmio_buf_d.posedge(tile_reset);
}

// =========================================================================
// XSTop Implementation (1:1 SoC.scala / XSTop.sv)
// =========================================================================

XSTop::XSTop()
    : tile(std::make_unique<XSTile>()),
      llc(std::make_unique<OpenLLC>()) {
    tile->getL2()->setLLC(llc.get());
    tile->io_nodeID = 0;
    llc->nodeID = 2;
    reset_gen.reset();
}

XSTop::~XSTop() = default;

void XSTop::reset() {
    current_reset = true;
    reset_gen.reset();
    tile->reset();
    llc->reset(true);
}

void XSTop::evalComb(bool raw_reset) {
    reset_gen.evalComb(raw_reset);
    bool rst = reset_gen.isReset();
    if (current_reset != raw_reset) {
        current_reset = raw_reset;
        llc->reset(raw_reset);
    }

    tile->io_clintTime = io_clintTime;
    tile->io_extIntr   = io_extIntr;

    auto& l2 = *tile->getL2();
    // Wire L2.chi -> OpenLLC.rn
    llc->rn.txsactive        = l2.chi.txsactive;
    llc->rn.syscoreq         = l2.chi.syscoreq;
    llc->rn.tx_linkactivereq = l2.chi.tx_linkactivereq;
    llc->rn.tx_req_flitpend  = l2.chi.tx_req_flitpend;
    llc->rn.tx_req_flitv     = l2.chi.tx_req_flitv;
    llc->rn.tx_req_flit      = l2.chi.tx_req_flit;
    llc->rn.tx_rsp_flitpend  = l2.chi.tx_rsp_flitpend;
    llc->rn.tx_rsp_flitv     = l2.chi.tx_rsp_flitv;
    llc->rn.tx_rsp_flit      = l2.chi.tx_rsp_flit;
    llc->rn.tx_dat_flitpend  = l2.chi.tx_dat_flitpend;
    llc->rn.tx_dat_flitv     = l2.chi.tx_dat_flitv;
    llc->rn.tx_dat_flit      = l2.chi.tx_dat_flit;
    llc->rn.rx_linkactiveack = l2.chi.rx_linkactiveack;
    llc->rn.rx_rsp_lcrdv     = l2.chi.rx_rsp_lcrdv;
    llc->rn.rx_dat_lcrdv     = l2.chi.rx_dat_lcrdv;
    llc->rn.rx_snp_lcrdv     = l2.chi.rx_snp_lcrdv;

    llc->evalComb();

    // Wire OpenLLC.rn -> L2.chi
    l2.chi.rxsactive        = llc->rn.rxsactive;
    l2.chi.syscoack         = llc->rn.syscoack;
    l2.chi.tx_linkactiveack = llc->rn.tx_linkactiveack;
    l2.chi.tx_req_lcrdv     = llc->rn.tx_req_lcrdv;
    l2.chi.tx_rsp_lcrdv     = llc->rn.tx_rsp_lcrdv;
    l2.chi.tx_dat_lcrdv     = llc->rn.tx_dat_lcrdv;
    l2.chi.rx_linkactivereq = llc->rn.rx_linkactivereq;
    l2.chi.rx_rsp_flitpend  = llc->rn.rx_rsp_flitpend;
    l2.chi.rx_rsp_flitv     = llc->rn.rx_rsp_flitv;
    l2.chi.rx_rsp_flit      = llc->rn.rx_rsp_flit;
    l2.chi.rx_dat_flitpend  = llc->rn.rx_dat_flitpend;
    l2.chi.rx_dat_flitv     = llc->rn.rx_dat_flitv;
    l2.chi.rx_dat_flit      = llc->rn.rx_dat_flit;
    l2.chi.rx_snp_flitpend  = llc->rn.rx_snp_flitpend;
    l2.chi.rx_snp_flitv     = llc->rn.rx_snp_flitv;
    l2.chi.rx_snp_flit      = llc->rn.rx_snp_flit;

    tile->evalComb(rst);

    // Re-propagate newly evaluated L2.chi TX signals into OpenLLC.rn for posedge
    llc->rn.txsactive        = l2.chi.txsactive;
    llc->rn.syscoreq         = l2.chi.syscoreq;
    llc->rn.tx_linkactivereq = l2.chi.tx_linkactivereq;
    llc->rn.tx_req_flitpend  = l2.chi.tx_req_flitpend;
    llc->rn.tx_req_flitv     = l2.chi.tx_req_flitv;
    llc->rn.tx_req_flit      = l2.chi.tx_req_flit;
    llc->rn.tx_rsp_flitpend  = l2.chi.tx_rsp_flitpend;
    llc->rn.tx_rsp_flitv     = l2.chi.tx_rsp_flitv;
    llc->rn.tx_rsp_flit      = l2.chi.tx_rsp_flit;
    llc->rn.tx_dat_flitpend  = l2.chi.tx_dat_flitpend;
    llc->rn.tx_dat_flitv     = l2.chi.tx_dat_flitv;
    llc->rn.tx_dat_flit      = l2.chi.tx_dat_flit;
    llc->rn.rx_linkactiveack = l2.chi.rx_linkactiveack;
    llc->rn.rx_rsp_lcrdv     = l2.chi.rx_rsp_lcrdv;
    llc->rn.rx_dat_lcrdv     = l2.chi.rx_dat_lcrdv;
    llc->rn.rx_snp_lcrdv     = l2.chi.rx_snp_lcrdv;
    llc->evalComb();
}

void XSTop::posedge(bool raw_reset) {
    bool prev_rst = reset_gen.isReset();
    reset_gen.posedge(raw_reset);
    if (current_reset != raw_reset) {
        current_reset = raw_reset;
        llc->reset(raw_reset);
    }
    tile->posedge(prev_rst);
    llc->posedge();
}

// =========================================================================
// XiangShanSim Implementation (1:1 SimTop.scala)
// =========================================================================

XiangShanSim::XiangShanSim(size_t ram_size)
    : xs_top(std::make_unique<XSTop>()),
      soc_bridge(std::make_unique<SoCUncoreBridge>()),
      flash(std::make_unique<AXI4Flash>()),
      ram(std::make_unique<AXI4RAM>(ram_size)) {
    soc_bridge->setExternalMemory(flash.get(), ram.get());
}

XiangShanSim::~XiangShanSim() = default;

void XiangShanSim::reset() {
    xs_top->reset();
    flash->reset();
    ram->reset();
    soc_bridge->reset(true);
    soc_bridge->setExternalMemory(flash.get(), ram.get());
    rtc_counter = 0;
    rtc_tick = false;
}

void XiangShanSim::evalComb(bool raw_reset) {
    bool soc_rst = xs_top->getResetGen().isReset();
    soc_bridge->evalComb(soc_rst, xs_top->getLLC()->sn);

    xs_top->io_clintTime.valid = soc_bridge->clintTimeValid();
    xs_top->io_clintTime.bits  = soc_bridge->clintTimeBits();
    xs_top->io_extIntr.mtip    = soc_bridge->mtip();
    xs_top->io_extIntr.msip    = soc_bridge->msip();
    xs_top->io_extIntr.meip    = soc_bridge->meip();
    xs_top->io_extIntr.seip    = soc_bridge->seip();

    xs_top->evalComb(raw_reset);

    // Settle newly generated OpenLLC.sn TX flits into SoCUncoreBridge
    soc_rst = xs_top->getResetGen().isReset();
    soc_bridge->evalComb(soc_rst, xs_top->getLLC()->sn);

    rtc_tick = ((rtc_counter + 1) >= RtcClockDiv);
}

void XiangShanSim::posedge(bool raw_reset) {
    xs_top->posedge(raw_reset);
    soc_bridge->posedge();
    rtc_counter++;
    if (rtc_counter >= RtcClockDiv) {
        rtc_counter = 0;
    }
}

// =========================================================================
// SimTop Implementation
// =========================================================================

SimTop::SimTop(size_t ram_size)
    : sim(std::make_unique<XiangShanSim>(ram_size)) {
    reset();
}

SimTop::~SimTop() {
    closeTraceFile();
    closeDifftest();
}

void SimTop::reset() {
    sim->reset();
    cycle_count = 0;
    retired_insts = 0;
    raw_reset = true;
    trap_occurred = false;
    trap_code = 0;
    trap_pc = 0;
    difftest_synced = false;
    commit_int_pdest.fill(0);
    for (size_t i = 0; i < 32; ++i) {
        commit_fp_pdest[i] = static_cast<uint8_t>(i);
    }
    for (size_t i = 0; i < 47; ++i) {
        commit_vec_pdest[i] = static_cast<uint8_t>(i);
    }
    commit_v0_pdest = 0;
    commit_vl_pdest = 0;
    rob_skip_flags.fill(false);
    rob_pc_sext.fill(false);
    arch_event_delay = {};
    rob_arch_groups.fill(RobArchUpdateGroup{});
    prev_rob_excp_valid = false;
    last_commit_data.fill(0);
    prev_commit_retire_cnt = 0;
    trace_delayer = {};
    pending_trap = {};
}

void SimTop::performColdBootReset(size_t hold_cycles) {
    raw_reset = true;
    for (size_t i = 0; i < hold_cycles; ++i) {
        sim->evalComb(true);
        sim->posedge(true);
    }
    raw_reset = false;
    cycle_count = 0;
    retired_insts = 0;
    trap_occurred = false;
    trap_code = 0;
    trap_pc = 0;
    difftest_synced = false;
    commit_int_pdest.fill(0);
    for (size_t i = 0; i < 32; ++i) {
        commit_fp_pdest[i] = static_cast<uint8_t>(i);
    }
    for (size_t i = 0; i < 47; ++i) {
        commit_vec_pdest[i] = static_cast<uint8_t>(i);
    }
    commit_v0_pdest = 0;
    commit_vl_pdest = 0;
    rob_skip_flags.fill(false);
    rob_pc_sext.fill(false);
    arch_event_delay = {};
    rob_arch_groups.fill(RobArchUpdateGroup{});
    prev_rob_excp_valid = false;
    last_commit_data.fill(0);
    prev_commit_retire_cnt = 0;
    trace_delayer = {};
    pending_trap = {};
}

bool SimTop::loadWorkload(const std::string& cpt_path,
                          bool raw_cpt,
                          const std::string& gcpt_restorer,
                          uint64_t overwrite_nbytes) {
    if (cpt_path.empty()) return false;

    // Run 50-cycle hardware reset hold matching Emulator::Emulator() before loading RAM
    performColdBootReset(50);

    bool loaded = false;
    is_flash_workload = false;
    flash_bin_path.clear();
    flash_bin_size = 0;
    const size_t slash_pos = cpt_path.find_last_of("/\\");
    const std::string base_name = (slash_pos == std::string::npos) ? cpt_path : cpt_path.substr(slash_pos + 1);
    if (base_name.find("flash") != std::string::npos) {
        loaded = getFlash()->loadFromFile(cpt_path, 0);
        if (loaded) {
            is_flash_workload = true;
            flash_bin_path = cpt_path;
            std::ifstream fsz(cpt_path, std::ios::binary | std::ios::ate);
            if (fsz.is_open()) flash_bin_size = static_cast<size_t>(fsz.tellg());
        }
    } else if (raw_cpt || (cpt_path.size() >= 4 && cpt_path.substr(cpt_path.size() - 4) == ".bin")) {
        loaded = getRam()->loadRawBinary(cpt_path, 0);
    } else if (cpt_path.size() >= 5 && cpt_path.substr(cpt_path.size() - 5) == ".zstd") {
        loaded = getRam()->loadZstdMemory(cpt_path, 0);
        if (loaded && !gcpt_restorer.empty()) {
            // 1. Overwrite ONLY first overwrite_nbytes (default 0xe00) of RAM (matches emu.cpp:113)
            std::ifstream gfile(gcpt_restorer, std::ios::binary);
            if (!gfile.is_open()) return false;
            size_t cap = std::min<size_t>(overwrite_nbytes, getRam()->getCapacity());
            std::vector<uint8_t> buf(cap, 0);
            gfile.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(cap));
            std::streamsize nread = gfile.gcount();
            if (nread <= 0) return false;
            getRam()->write(AXI4RAM::DefaultBaseAddr, buf.data(), static_cast<size_t>(nread));

            // 2. Keep default 6-instruction KMHv3 AXI4Flash springboard at 0x10000000
            //    (sets mnstatus.NMIE=1, clears mstatus.MDT=0, jumps to 0x80000000; matches flash.cpp:75-85)
        }
    } else {
        loaded = getRam()->loadRawBinary(cpt_path, 0);
    }

    if (!loaded) return false;
    syncMemoryToDifftest();
    return true;
}

bool SimTop::openTraceFile(const std::string& filepath) {
    closeTraceFile();
    if (filepath.empty()) return true;
    trace_fp = std::fopen(filepath.c_str(), "w");
    if (!trace_fp) return false;
    trace_path = filepath;
    return true;
}

void SimTop::closeTraceFile() {
    if (trace_fp) {
        std::fflush(trace_fp);
        std::fclose(trace_fp);
        trace_fp = nullptr;
    }
    trace_path.clear();
}

bool SimTop::isCoreInReset() const noexcept {
    return sim->getTop()->inReset();
}

void SimTop::evalComb() {
    sim->evalComb(raw_reset);
}

void SimTop::posedge() {
    sim->posedge(raw_reset);
}

void SimTop::fillDifftestRegFile(NemuDiffRegFile& out, uint64_t pc) const noexcept {
    out = NemuDiffRegFile{};
    auto* be = sim->getTop()->getTile()->getCore()->getBackend();
    out.gpr[0] = 0;
    for (size_t r = 1; r < 32; ++r) {
        out.gpr[r] = be->readIntPreg(commit_int_pdest[r]);
    }
    for (size_t r = 0; r < 32; ++r) {
        out.fpr[r] = be->readFpPreg(commit_fp_pdest[r]);
    }
    {
        const Vec128 v0 = be->readV0Preg(commit_v0_pdest);
        out.vr[0][0] = v0.lo;
        out.vr[0][1] = v0.hi;
        for (size_t r = 1; r < 32; ++r) {
            const Vec128 vr = be->readVfPreg(commit_vec_pdest[r]);
            out.vr[r][0] = vr.lo;
            out.vr[r][1] = vr.hi;
        }
    }
    const auto cs = be->getDifftestCSRState();
    out.pc       = pc;
    out.mode     = cs.privilegeMode;
    out.mstatus  = cs.mstatus;
    out.sstatus  = cs.sstatus;
    out.mepc     = cs.mepc;
    out.sepc     = cs.sepc;
    out.mtval    = cs.mtval;
    out.stval    = cs.stval;
    out.mtvec    = cs.mtvec;
    out.stvec    = cs.stvec;
    out.mcause   = cs.mcause;
    out.scause   = cs.scause;
    out.satp     = cs.satp;
    out.mip      = cs.mip;
    out.mie      = cs.mie;
    out.mscratch = cs.mscratch;
    out.sscratch = cs.sscratch;
    out.mideleg  = cs.mideleg;
    out.medeleg  = cs.medeleg;
    out.fcsr     = cs.fcsr;
    out.vstart   = cs.vstart;
    out.vxsat    = cs.vxsat;
    out.vxrm     = cs.vxrm;
    out.vcsr     = cs.vcsr;
    out.vl       = be->readVlPreg(commit_vl_pdest);
    out.vtype    = cs.vtype;
    out.vlenb    = cs.vlenb;
}

SimTop::StepSummary SimTop::stepCycle() {
    StepSummary sum{};
    evalComb();

    if (!isCoreInReset()) {
        auto* core = sim->getTop()->getTile()->getCore();
        auto* cb   = core->getCtrlBlock();
        auto* rob  = cb->getROB();
        auto* be   = core->getBackend();

        // 1. Drain 3-cycle DiffInstrCommit Delayer (Rob.scala:1744 delay = 3)
        if (trace_fp && trace_delayer[2].count > 0) {
            for (uint8_t k = 0; k < trace_delayer[2].count; ++k) {
                const auto& tr = trace_delayer[2].recs[k];
                std::fprintf(trace_fp,
                    "{\"cycle\": %" PRIu64 ", \"cmt_idx\": %u, \"pc\": \"0x%" PRIx64 "\", "
                    "\"inst\": \"0x%08x\", \"rfwen\": %d, \"wdest\": %d, "
                    "\"data\": \"0x%" PRIx64 "\", \"robIdx\": %u, \"isLoad\": %d, \"isStore\": %d}\n",
                    tr.cycle, tr.cmt_idx, tr.pc, tr.inst, tr.wen_flag,
                    tr.wdest, tr.data, tr.rob_idx, tr.is_load, tr.is_store);
            }
        }
        trace_delayer[2] = trace_delayer[1];
        trace_delayer[1] = trace_delayer[0];
        trace_delayer[0] = TraceDelayerStage{};

        // Sync DiffCMOInvalEvent (NewStoreQueue.scala:1330-1333) to NEMU when cbo.inval retires in SQ
        const auto& lsq_io = core->getMemBlock()->getLSQ()->io;
        if (difftest_enabled && difftest_synced && lsq_io.cmo_inval_event_valid &&
            difftest.memcpy && getRam() && getRam()->getRawPtr()) {
            const uint64_t line_pa = lsq_io.cmo_inval_event_paddr & ~63ULL;
            if (line_pa >= AXI4RAM::DefaultBaseAddr) {
                const uint64_t off = line_pa - AXI4RAM::DefaultBaseAddr;
                if (off + 64ULL <= getRam()->getCapacity()) {
                    difftest.memcpy(line_pa, getRam()->getRawPtr() + off, 64ULL, true);
                }
            }
        }

        // 2. Advance 1-cycle registered instrCnt (Rob.scala:1261-1269 isCommitReg)
        retired_insts += prev_commit_retire_cnt;
        sum.committed = prev_commit_retire_cnt;
        prev_commit_retire_cnt = 0;

        auto decodeInstrSize = [](uint8_t encoded) noexcept -> uint32_t {
            if (encoded == 0) return 1u;
            uint32_t idx = 0;
            for (uint32_t instrNum = 1; instrNum <= 8; ++instrNum) {
                for (uint32_t iret = instrNum; iret <= 2 * instrNum; ++iret) {
                    ++idx;
                    if (idx == encoded) return instrNum;
                }
            }
            return 1u;
        };

        // Track per-ROB-entry architectural updates (handling multi-uop ROB compression) & skip flags
        if (rob->io_enq_canAccept && !rob->io_redirect.valid) {
            for (size_t i = 0; i < ROB::RenameWidth; ++i) {
                if (!rob->io_enq_req[i].valid) continue;
                const auto& eu = rob->io_enq_req[i].bits;
                const size_t slot = eu.robIdx.value % DefaultConfigParams::RobSize;
                if (eu.firstUop) {
                    rob_skip_flags[slot] = false;
                    rob_pc_sext[slot]    = cb->io_fromCSR_instrAddrTransType_sv39 ||
                                           cb->io_fromCSR_instrAddrTransType_sv48;
                    rob_arch_groups[slot] = RobArchUpdateGroup{};
                    rob_arch_groups[slot].first_fpWen  = eu.fpWen;
                    rob_arch_groups[slot].first_vecWen = eu.vecWen;
                    rob_arch_groups[slot].first_v0Wen  = eu.v0Wen;
                }
                auto& grp = rob_arch_groups[slot];
                if (grp.count < grp.updates.size() &&
                    (eu.rfWen || eu.fpWen || eu.vecWen || eu.v0Wen || eu.vlWen)) {
                    grp.updates[grp.count++] = RobArchDestUpdate{
                        eu.ldest, eu.pdest, eu.pdestVl,
                        eu.rfWen, eu.fpWen, eu.vecWen, eu.v0Wen, eu.vlWen
                    };
                }
            }
        }
        for (size_t w = 0; w < 24; ++w) {
            const auto& wb = be->io.wbToCtrl[w];
            if (wb.valid && (wb.isMMIO || wb.isNCIO || wb.debug_isMMIO || wb.debug_isNCIO || wb.isPerfCnt)) {
                rob_skip_flags[wb.robIdx.value % DefaultConfigParams::RobSize] = true;
            }
        }

        // Handle 1:1 NewCSR DiffArchEvent sync with NEMU Difftest (NewCSR.scala:1674-1683 & traps.cpp:66-106)
        const auto cur_cs = be->getDifftestCSRState();
        const uint32_t cur_ip_mask =
            (cur_cs.platformIRPMeip ? (1u << 0) : 0u) |
            (cur_cs.platformIRPMtip ? (1u << 1) : 0u) |
            (cur_cs.platformIRPMsip ? (1u << 2) : 0u) |
            (cur_cs.platformIRPSeip ? (1u << 3) : 0u) |
            (cur_cs.platformIRPStip ? (1u << 4) : 0u) |
            (cur_cs.platformIRPVseip ? (1u << 5) : 0u) |
            (cur_cs.platformIRPVstip ? (1u << 6) : 0u) |
            (cur_cs.localCounterOverflowInterruptReq ? (1u << 7) : 0u);
        if (difftest_enabled && difftest_synced && difftest.non_reg_interrupt_pending &&
            cur_ip_mask != prev_non_reg_ip_mask) {
            prev_non_reg_ip_mask = cur_ip_mask;
            struct NonRegInterruptPending {
                bool platformIRPMeip;
                bool platformIRPMtip;
                bool platformIRPMsip;
                bool platformIRPSeip;
                bool platformIRPStip;
                bool platformIRPVseip;
                bool platformIRPVstip;
                bool fromAIAMeip;
                bool fromAIASeip;
                bool localCounterOverflowInterruptReq;
            } ip{
                cur_cs.platformIRPMeip,
                cur_cs.platformIRPMtip,
                cur_cs.platformIRPMsip,
                cur_cs.platformIRPSeip,
                cur_cs.platformIRPStip,
                cur_cs.platformIRPVseip,
                cur_cs.platformIRPVstip,
                false,
                false,
                cur_cs.localCounterOverflowInterruptReq
            };
            difftest.non_reg_interrupt_pending(&ip);
        }
        if (difftest_enabled && difftest_synced && cur_cs.archEventValid) {
            if (cur_cs.archIsInterrupt) {
                if (difftest.interrupt_delegate) {
                    struct InterruptDelegate {
                        bool irToHS;
                        bool irToVS;
                    } deleg{cur_cs.archIrToHS, cur_cs.archIrToVS};
                    difftest.interrupt_delegate(&deleg);
                }
                if (difftest.raise_intr) {
                    difftest.raise_intr((1ULL << 63) | cur_cs.archCauseNo);
                }
            } else {
                const uint64_t cause = cur_cs.archCauseNo;
                const bool use_guide = (cause == 12 || cause == 13 || cause == 15 ||
                                        cause == 19 || cause == 20 || cause == 21 || cause == 23);
                if (use_guide && difftest.guided_exec) {
                    struct ExecutionGuide {
                        bool force_raise_exception;
                        uint64_t exception_num;
                        uint64_t mtval;
                        uint64_t stval;
                        uint64_t mtval2;
                        uint64_t htval;
                        uint64_t vstval;
                        bool force_set_jump_target;
                        uint64_t jump_target;
                    } guide{};
                    guide.force_raise_exception = true;
                    guide.exception_num         = cause;
                    guide.mtval                 = cur_cs.mtval;
                    guide.stval                 = cur_cs.stval;
                    guide.htval                 = cur_cs.htval;
                    guide.vstval                = cur_cs.vstval;
                    guide.force_set_jump_target = false;
                    difftest.guided_exec(&guide);
                } else if (difftest.step) {
                    difftest.step(1);
                }
            }
        }

        // Inspect ROB commit slots (matches Rob.scala:1744-1790 & tools/emu_tracer.cc)
        if (!pending_trap.valid && rob->io_commits.isCommit) {
            uint32_t cmt_idx = 0;
            uint32_t pending_diff_steps = 0;
            uint64_t last_diff_pc = 0;
            uint32_t last_diff_inst = 0;
            std::array<uint8_t, 32> snap_int_pdest = commit_int_pdest;
            std::array<uint8_t, 32> snap_fp_pdest  = commit_fp_pdest;
            std::array<uint8_t, 47> snap_vec_pdest = commit_vec_pdest;
            uint8_t snap_v0_pdest = commit_v0_pdest;

            auto flushPendingDifftest = [&]() -> bool {
                if (pending_diff_steps == 0) return true;
                for (uint32_t s = 0; s < pending_diff_steps; ++s) { difftest.step(1); }
                pending_diff_steps = 0;
                NemuDiffRegFile ref_state{};
                difftest.regcpy(&ref_state, false /* REF_TO_DUT */, false);
                for (size_t r = 1; r < 32; ++r) {
                    uint64_t dut_v = be->readIntPreg(snap_int_pdest[r]);
                    if (dut_v != ref_state.gpr[r]) {
                        sum.difftest_error = true;
                        std::ostringstream oss;
                        oss << "Difftest GPR x" << r
                            << " mismatch at cycle=" << cycle_count
                            << " pc=0x" << std::hex << last_diff_pc << " inst=0x" << last_diff_inst
                            << ": DUT=0x" << dut_v << " != REF=0x" << ref_state.gpr[r];
                        sum.difftest_msg = oss.str();
                        return false;
                    }
                }
                for (size_t f = 0; f < 32; ++f) {
                    uint64_t dut_v = be->readFpPreg(snap_fp_pdest[f]);
                    if (dut_v != ref_state.fpr[f]) {
                        sum.difftest_error = true;
                        std::ostringstream oss;
                        oss << "Difftest FPR f" << f
                            << " mismatch at cycle=" << cycle_count
                            << " pc=0x" << std::hex << last_diff_pc << " inst=0x" << last_diff_inst
                            << ": DUT=0x" << dut_v << " != REF=0x" << ref_state.fpr[f];
                        sum.difftest_msg = oss.str();
                        return false;
                    }
                }
                for (size_t v = 0; v < 32; ++v) {
                    const Vec128 dut_vr = (v == 0) ? be->readV0Preg(snap_v0_pdest)
                                                   : be->readVfPreg(snap_vec_pdest[v]);
                    if (dut_vr.lo != ref_state.vr[v][0] || dut_vr.hi != ref_state.vr[v][1]) {
                        sum.difftest_error = true;
                        std::ostringstream oss;
                        oss << "Difftest VR v" << v
                            << " mismatch at cycle=" << cycle_count
                            << " pc=0x" << std::hex << last_diff_pc << " inst=0x" << last_diff_inst
                            << ": DUT=(0x" << dut_vr.hi << ",0x" << dut_vr.lo
                            << ") != REF=(0x" << ref_state.vr[v][1] << ",0x" << ref_state.vr[v][0] << ")";
                        sum.difftest_msg = oss.str();
                        return false;
                    }
                }
                return true;
            };

            for (size_t i = 0; i < ROB::CommitWidth; ++i) {
                if (!rob->io_commits.commitValid[i]) continue;
                const auto& info = rob->io_commits.info[i];
                const uint32_t r_idx = rob->io_commits.robIdx[i].value;
                const size_t r_slot  = r_idx % DefaultConfigParams::RobSize;
                const uint64_t pc    = (rob_pc_sext[r_slot] && ((info.debug_pc & (1ULL << 49)) != 0ULL))
                                         ? (info.debug_pc | (~0ULL << 50))
                                         : info.debug_pc;
                const uint32_t inst  = info.debug_instr;
                const auto& grp      = rob_arch_groups[r_slot];

                // Check nemu_trap (0x0000006b / opcode 0x6b -> 3-cycle drain matching emu_tracer.cc:57-73)
                if ((inst & 0x7Fu) == 0x6Bu) {
                    pending_trap.valid        = true;
                    pending_trap.pc           = pc;
                    pending_trap.code         = be->readIntPreg(commit_int_pdest[10]); // a0 = x10
                    pending_trap.drain_cycles = 0;
                    break;
                }

                // Sync initial DUT arch state to NEMU at FirstInstrCommit (0x10000000 FlashResetVector)
                if (difftest_enabled && !difftest_synced && pc >= DefaultConfigParams::FlashResetVector) {
                    if (!flushPendingDifftest()) break;
                    NemuDiffRegFile init_sync{};
                    fillDifftestRegFile(init_sync, pc);
                    if (difftest.regcpy) {
                        difftest.regcpy(&init_sync, true /* DUT_TO_REF */, false);
                    }
                    difftest_synced = true;
                }

                // Exact Rob.scala:1751-1756 & Preprocess.scala:87-88 commit packet fields for JSONL trace
                const bool is_vload   = isVecLoadInst(inst);
                const bool pkt_rfwen  = info.rfWen && ((info.debug_ldest & 0x1Fu) != 0u);
                const bool pkt_fpwen  = grp.first_fpWen;
                const bool pkt_vecwen = grp.first_vecWen;
                if (pkt_fpwen) {
                    last_commit_data[i] = be->readFpPreg(info.debug_pdest);
                } else if (pkt_rfwen) {
                    last_commit_data[i] = be->readIntPreg(info.debug_pdest);
                }
                uint64_t data = last_commit_data[i];

                // Apply all compressed uops architectural pdest updates in program order
                if (grp.count > 0) {
                    for (uint8_t u = 0; u < grp.count; ++u) {
                        const auto& up = grp.updates[u];
                        if (up.fpWen) {
                            commit_fp_pdest[up.ldest & 0x1Fu] = up.pdest;
                        } else if (up.rfWen && (up.ldest & 0x1Fu) != 0u) {
                            commit_int_pdest[up.ldest & 0x1Fu] = up.pdest;
                        }
                        if (up.vecWen && up.ldest < commit_vec_pdest.size()) {
                            commit_vec_pdest[up.ldest] = up.pdest;
                        }
                        if (up.v0Wen) {
                            commit_v0_pdest = up.pdest;
                        }
                        if (up.vlWen) {
                            commit_vl_pdest = up.pdestVl;
                        }
                    }
                } else {
                    if (pkt_fpwen) commit_fp_pdest[info.debug_ldest & 0x1Fu] = info.debug_pdest;
                    else if (pkt_rfwen) commit_int_pdest[info.debug_ldest & 0x1Fu] = info.debug_pdest;
                }

                int wen_flag    = (pkt_rfwen || pkt_fpwen || pkt_vecwen) ? 1 : 0;
                int trace_wdest = is_vload ? static_cast<int>((inst >> 7) & 0x1Fu)
                                           : static_cast<int>(info.debug_ldest);
                int is_load     = (info.commitType == RtlCommitType::LOAD) ? 1 : 0;
                int is_store    = (info.commitType == RtlCommitType::STORE) ? 1 : 0;
                uint32_t instr_size = decodeInstrSize(info.traceBlockInPipe.iretire);

                if (pc != 0 && trace_delayer[0].count < 8) {
                    trace_delayer[0].recs[trace_delayer[0].count++] = TraceCommitRecord{
                        cycle_count, cmt_idx, pc, inst, wen_flag,
                        trace_wdest, data, r_idx, is_load, is_store
                    };
                }
                if (pc != 0) {
                    cmt_idx++;
                }
                prev_commit_retire_cnt += instr_size;

                // Compare-only NEMU Difftest check (Rob.scala:1768: nFused = instrSize - 1)
                if (difftest_enabled && difftest_synced && difftest.step && difftest.regcpy) {
                    bool skip = info.mmio ||
                                rob_skip_flags[r_slot] ||
                                isCounterOrCustomSkipCsr(inst);
                    if (skip) {
                        if (!flushPendingDifftest()) break;
                        NemuDiffRegFile ref_state{};
                        difftest.regcpy(&ref_state, false /* REF_TO_DUT */, false);
                        ref_state.pc = pc + (info.isRVC ? 2ULL : 4ULL);
                        for (size_t r = 1; r < 32; ++r) {
                            ref_state.gpr[r] = be->readIntPreg(commit_int_pdest[r]);
                        }
                        for (size_t r = 0; r < 32; ++r) {
                            ref_state.fpr[r] = be->readFpPreg(commit_fp_pdest[r]);
                        }
                        {
                            const Vec128 v0 = be->readV0Preg(commit_v0_pdest);
                            ref_state.vr[0][0] = v0.lo;
                            ref_state.vr[0][1] = v0.hi;
                            for (size_t r = 1; r < 32; ++r) {
                                const Vec128 vr = be->readVfPreg(commit_vec_pdest[r]);
                                ref_state.vr[r][0] = vr.lo;
                                ref_state.vr[r][1] = vr.hi;
                            }
                            ref_state.vl = be->readVlPreg(commit_vl_pdest);
                        }
                        difftest.regcpy(&ref_state, true /* DUT_TO_REF */, true);
                    } else {
                        pending_diff_steps += instr_size;
                        last_diff_pc = pc;
                        last_diff_inst = inst;
                        snap_int_pdest = commit_int_pdest;
                        snap_fp_pdest  = commit_fp_pdest;
                        snap_vec_pdest = commit_vec_pdest;
                        snap_v0_pdest  = commit_v0_pdest;
                    }
                }
            }
            if (!sum.difftest_error && difftest_enabled && difftest_synced && difftest.step && difftest.regcpy) {
                flushPendingDifftest();
            }
        }

        if (pending_trap.valid) {
            if (pending_trap.drain_cycles < 3) {
                pending_trap.drain_cycles++;
            } else {
                trap_occurred = true;
                trap_pc       = pending_trap.pc;
                trap_code     = pending_trap.code;
                sum.has_trap  = true;
                sum.trap_pc   = trap_pc;
                sum.trap_code = trap_code;
                if (trace_fp) {
                    std::fflush(trace_fp);
                }
            }
        }
    }

    posedge();
    cycle_count++;
    return sum;
}

void SimTop::step(size_t n) {
    for (size_t i = 0; i < n; ++i) {
        stepCycle();
        if (trap_occurred) break;
    }
}

void SimTop::syncMemoryToDifftest() {
    if (!difftest_enabled) return;
    if (difftest.load_flash) {
        if (is_flash_workload && !flash_bin_path.empty() && flash_bin_size > 0) {
            difftest.load_flash(flash_bin_path.c_str(), flash_bin_size);
        } else {
            difftest.load_flash(nullptr, 0);
        }
    }
    auto mcpy = difftest.memcpy_init ? difftest.memcpy_init : difftest.memcpy;
    if (mcpy && getRam() && getRam()->getRawPtr()) {
        uint8_t* base_ptr = getRam()->getRawPtr();
        const uint64_t base_addr = getRam()->getBaseAddr();
        const size_t cap = getRam()->getCapacity();
        if (getRam()->hasTrackedSegments()) {
            for (const auto& seg : getRam()->getNonZeroSegments()) {
                if (seg.offset >= cap || seg.size == 0) {
                    continue;
                }
                const size_t len = std::min<size_t>(
                    seg.size, cap - static_cast<size_t>(seg.offset));
                mcpy(
                    base_addr + seg.offset,
                    base_ptr + seg.offset,
                    len,
                    true /* DUT_TO_REF */
                );
            }
        } else {
            const size_t extent = std::min<size_t>(getRam()->getLoadedExtent(), cap);
            constexpr size_t kChunk = 65536ULL;
            for (size_t off = 0; off < extent; off += kChunk) {
                const size_t len = std::min<size_t>(kChunk, extent - off);
                const uint8_t* p = base_ptr + off;
                bool non_zero = false;
                const size_t n64 = len / sizeof(uint64_t);
                const auto* p64 = reinterpret_cast<const uint64_t*>(p);
                for (size_t k = 0; k < n64; ++k) {
                    if (p64[k] != 0ULL) { non_zero = true; break; }
                }
                if (!non_zero) {
                    for (size_t k = n64 * sizeof(uint64_t); k < len; ++k) {
                        if (p[k] != 0u) { non_zero = true; break; }
                    }
                }
                if (non_zero) {
                    mcpy(
                        base_addr + off,
                        base_ptr + off,
                        len,
                        true /* DUT_TO_REF */
                    );
                }
            }
        }
    }
}

bool SimTop::initDifftest(const std::string& ref_so) {
    closeDifftest();
    if (ref_so.empty()) return false;

    void* handle = nullptr;
#if defined(__APPLE__)
    handle = dlopen(ref_so.c_str(), RTLD_LAZY | RTLD_LOCAL);
#else
    handle = dlmopen(LM_ID_NEWLM, ref_so.c_str(), RTLD_LAZY | RTLD_DEEPBIND);
    if (!handle) {
        handle = dlopen(ref_so.c_str(), RTLD_LAZY | RTLD_DEEPBIND);
    }
#endif
    if (!handle) {
        return false;
    }

    difftest.handle     = handle;
    difftest.init       = reinterpret_cast<void (*)()>(dlsym(handle, "difftest_init"));
    difftest.init_v2    = reinterpret_cast<void (*)(size_t)>(dlsym(handle, "difftest_init_v2"));
    difftest.step       = reinterpret_cast<void (*)(uint64_t)>(dlsym(handle, "difftest_exec"));
    difftest.regcpy     = reinterpret_cast<void (*)(void*, bool, bool)>(dlsym(handle, "difftest_regcpy"));
    difftest.csrcpy     = reinterpret_cast<void (*)(void*, bool)>(dlsym(handle, "difftest_csrcpy"));
    difftest.memcpy     = reinterpret_cast<void (*)(uint64_t, void*, size_t, bool)>(dlsym(handle, "difftest_memcpy"));
    difftest.raise_intr  = reinterpret_cast<void (*)(uint64_t)>(dlsym(handle, "difftest_raise_intr"));
    difftest.interrupt_delegate = reinterpret_cast<void (*)(void*)>(dlsym(handle, "difftest_interrupt_delegate"));
    difftest.non_reg_interrupt_pending = reinterpret_cast<void (*)(void*)>(dlsym(handle, "difftest_non_reg_interrupt_pending"));
    difftest.guided_exec = reinterpret_cast<void (*)(void*)>(dlsym(handle, "difftest_guided_exec"));
    difftest.load_flash  = reinterpret_cast<void (*)(const char*, size_t)>(dlsym(handle, "difftest_load_flash"));
    difftest.set_ramsize = reinterpret_cast<void (*)(size_t)>(dlsym(handle, "difftest_set_ramsize"));
    difftest.memcpy_init = reinterpret_cast<void (*)(uint64_t, void*, size_t, bool)>(dlsym(handle, "difftest_memcpy_init"));

    if (difftest.set_ramsize && getRam() && getRam()->getCapacity() > 0) {
        difftest.set_ramsize(getRam()->getCapacity());
    }

    if (difftest.init_v2) {
        difftest.init_v2(sizeof(NemuDiffRegFile));
    } else if (difftest.init) {
        difftest.init();
    }

    difftest_enabled = true;
    difftest_synced  = false;
    difftest_path    = ref_so;
    return true;
}

void SimTop::closeDifftest() {
    if (difftest.handle) {
        dlclose(difftest.handle);
        difftest = DifftestHooks{};
    }
    difftest_enabled = false;
    difftest_synced  = false;
    difftest_path.clear();
}

} // namespace gem5::kmhv3
