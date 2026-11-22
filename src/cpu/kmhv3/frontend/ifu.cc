#include "cpu/kmhv3/frontend/ifu.hh"
#include <bit>

namespace gem5::kmhv3 {

namespace {
inline uint64_t getJalOffsetGuarded(uint32_t inst, bool is_rvc) noexcept {
    if (is_rvc) {
        uint64_t imm =
            (((inst >> 12) & 1ULL) << 11) |
            (((inst >> 8)  & 1ULL) << 10) |
            (((inst >> 9)  & 3ULL) << 8)  |
            (((inst >> 6)  & 1ULL) << 7)  |
            (((inst >> 7)  & 1ULL) << 6)  |
            (((inst >> 2)  & 1ULL) << 5)  |
            (((inst >> 11) & 1ULL) << 4)  |
            (((inst >> 3)  & 7ULL) << 1);
        return maskGuardedPc(signExt64(imm, 12));
    }
    uint64_t imm =
        (((inst >> 31) & 1ULL) << 20) |
        (((inst >> 12) & 0xffULL) << 12) |
        (((inst >> 20) & 1ULL) << 11) |
        (((inst >> 21) & 0x3ffULL) << 1);
    return maskGuardedPc(signExt64(imm, 21));
}

inline uint64_t getBrOffsetGuarded(uint32_t inst, bool is_rvc) noexcept {
    if (is_rvc) {
        uint64_t imm =
            (((inst >> 12) & 1ULL) << 8) |
            (((inst >> 5)  & 3ULL) << 6) |
            (((inst >> 2)  & 1ULL) << 5) |
            (((inst >> 10) & 3ULL) << 3) |
            (((inst >> 3)  & 3ULL) << 1);
        return maskGuardedPc(signExt64(imm, 9));
    }
    uint64_t imm =
        (((inst >> 31) & 1ULL) << 12) |
        (((inst >> 7)  & 1ULL) << 11) |
        (((inst >> 25) & 0x3fULL) << 5) |
        (((inst >> 8)  & 0xfULL) << 1);
    return maskGuardedPc(signExt64(imm, 13));
}

inline uint8_t evalTriggerLane(uint64_t pc50,
                               const std::array<TriggerReg, 4>& tdata,
                               const std::array<bool, 4>& tenable,
                               bool debug_mode,
                               bool can_raise_bp) noexcept {
    if (debug_mode) return 0xFu; // TriggerAction.None = 15
    std::array<bool, 4> hit{};
    for (size_t k = 0; k < 4; ++k) {
        if (!tenable[k] || tdata[k].select) {
            hit[k] = false;
            continue;
        }
        uint64_t td2 = tdata[k].tdata2 & maskBits(FrontendParams::VAddrBits);
        switch (tdata[k].matchType & 3u) {
            case 0u: hit[k] = (pc50 == td2); break;
            case 2u: hit[k] = (pc50 >= td2); break;
            case 3u: hit[k] = (pc50 < td2);  break;
            default: hit[k] = false;         break;
        }
    }
    std::array<bool, 4> can_fire{};
    for (size_t k = 0; k < 4; ++k) {
        bool prev_chain_ok = (k == 0) || !tdata[k - 1].chain || hit[k - 1];
        bool self_not_mid_chain = !tdata[k].chain || (k == 3);
        can_fire[k] = hit[k] && prev_chain_ok && self_not_mid_chain;
    }
    bool fire_dbg = false;
    bool fire_bp  = false;
    for (size_t k = 0; k < 4; ++k) {
        if (can_fire[k] && tdata[k].action == 1u) fire_dbg = true;
        if (can_fire[k] && tdata[k].action == 0u) fire_bp  = true;
    }
    if (fire_dbg) return 0x1u;
    if (fire_bp && can_raise_bp) return 0x0u;
    return 0xFu;
}
} // namespace

IFU::IFU(uint64_t reset_vec)
    : current_pc(reset_vec),
      in_reset(true),
      redirect_valid(false),
      redirect_target(0),
      req_ready(false) {
    reset(true);
}

void IFU::reset(bool rst) {
    in_reset.write(rst);
    in_reset.posedge();
    if (rst) {
        current_pc.reset();
        redirect_valid = false;
        redirect_target = 0;
        fetch_stage1 = {};
        fetch_stage2 = {};
        req_ready = false;

        // InstrUncache
        uc_state_q = uc_state_d = UC_Invalid;
        uc_needFlush_q = uc_needFlush_d = false;
        uc_req_addr_q = uc_req_addr_d = 0;
        uc_req_mm_q = uc_req_mm_d = false;
        uc_req_nc_q = uc_req_nc_d = false;
        uc_resending_q = uc_resending_d = false;
        uc_respData_q = uc_respData_d = {0, 0};
        uc_respCorrupt_q = uc_respCorrupt_d = false;
        uc_respDenied_q = uc_respDenied_d = false;

        // IfuUncacheUnit
        uu_state_q = uu_state_d = UU_Idle;
        uu_data_q = uu_data_d = 0;
        uu_excp_q = uu_excp_d = ExceptionType{};
        uu_needResend_q = uu_needResend_d = false;
        uu_finish_q = uu_finish_d = false;
        uu_paddr_q = uu_paddr_d = 0;
        uu_isMmio_q = uu_isMmio_d = false;
        uu_pbmt_q = uu_pbmt_d = 0;

        trig_q.fill(TriggerReg{});
        trig_d = trig_q;

        // S0/S1
        s0_prevHalfRvi_q = s0_prevHalfRvi_d = false;
        s1_valid_q = s1_valid_d = false;
        s1_prevEnqPtr_q = s1_prevEnqPtr_d = IBufPtr{false, 0};
        s1_prevHalfRvi_q = s1_prevHalfRvi_d = false;
        s1_prevHalfData_q = s1_prevHalfData_d = 0;
        s1_prevHalfPc_q = s1_prevHalfPc_d = 0;

        // S2
        s2_valid_q = s2_valid_d = false;
        s2_firstValid_q = s2_firstValid_d = false;
        s2_secondValid_q = s2_secondValid_d = false;
        s2_prevHalfRvi_q = s2_prevHalfRvi_d = false;
        s2_reqIsUncache_q = s2_reqIsUncache_d = false;
        uncacheBusy_q = uncacheBusy_d = false;
        uncachePc_q = uncachePc_d = 0;
        isFirstInstr_q = isFirstInstr_d = true;

        // WB & PredChecker S2
        s1_fire_no_flush_next_q = s1_fire_no_flush_next_d = false;
        wb_valid_q = wb_valid_d = false;
        pc_wbValid_q = pc_wbValid_d = false;
        pc_misValid_q = pc_misValid_d = false;

        td_stages_q.fill(FrontendTopDownBundle{});
        td_stages_d = td_stages_q;

        cur_wb_redirect_valid = false;
        cur_wb_redirect_bits = FrontendRedirect{};
        cur_from_icache_ready = false;
        cur_to_ibuf_valid = false;
        cur_to_ibuf_bits = FetchToIBufferBundle{};
        cur_uc_wfi_safe = true;
    } else {
        req_ready = true;
    }
}

void IFU::redirect(uint64_t target) {
    redirect_valid = true;
    redirect_target = target;
    current_pc.write(target);
}

void IFU::evalComb() {
    if (in_reset.read()) {
        req_ready = false;
        return;
    }
    req_ready = true;
    if (redirect_valid) {
        current_pc.write(redirect_target);
    } else {
        current_pc.write(current_pc.read() + 32);
    }
}

void IFU::evalEarlyWbRedirect(bool backend_redirect_valid,
                              bool ibuf_ready,
                              bool /*csr_fs_is_off*/) {
    // CheckFlushWb from WB & PredChecker S2 registers
    FrontendRedirect check_wb{};
    bool check_wb_valid = wb_valid_q && pc_wbValid_q && pc_misValid_q;
    BranchAttribute check_attr = pc_invalidTaken_q ? BranchAttribute{} : pc_attr_q;
    uint64_t fixed_target = pc_fixedIsJump_q ? pc_jumpTarget_q : pc_seqTarget_q;
    check_wb.canTrain  = check_attr.isDirect() || check_attr.isReturn();
    check_wb.ftqIdx    = pc_selectBlock_q ? wb_fb_q[1].ftqIdx : wb_fb_q[0].ftqIdx;
    check_wb.pc        = maskPc(pc_selectBlock_q ? wb_fb_q[1].startVAddr : wb_fb_q[0].startVAddr);
    check_wb.taken     = pc_fixedTaken_q;
    check_wb.ftqOffset = pc_endOffset_q;
    check_wb.isRVC     = pc_isRvc_q;
    check_wb.attribute = check_attr;
    check_wb.target    = maskGuardedPc(fixed_target);

    // UncacheFlushWb from S2 & IfuUncacheUnit registers
    bool uu_resp_valid = uu_finish_q;
    bool uu_need_resend = uu_needResend_q && uu_resp_valid;
    bool s2_uncache_can_go = (uu_resp_valid && !uu_needResend_q) || !s2_useUncacheFetch_q;

    uint32_t s2_uc_data = s2_prevHalfRvi_q
        ? ((uu_data_q & 0xffffu) << 16) | static_cast<uint32_t>(s2_prevHalfData_q)
        : uu_data_q;
    bool uc_is_rvc = (s2_uc_data & 3u) != 3u;
    uint8_t uc_mis_off = (uc_is_rvc || s2_prevHalfRvi_q || uu_need_resend) ? 0u : 1u;
    uint64_t uc_target = maskGuardedPc(s2_fb_q[0].startVAddr +
                         ((uc_is_rvc || s2_prevHalfRvi_q || uu_need_resend) ? 2ULL : 4ULL));

    bool uc_wb_valid = s2_valid_q && ibuf_ready && s2_reqIsUncache_q &&
                       !backend_redirect_valid && (s2_uncache_can_go || uu_need_resend);
    FrontendRedirect uc_wb{};
    uc_wb.canTrain  = false;
    uc_wb.ftqIdx    = s2_fb_q[0].ftqIdx;
    uc_wb.pc        = maskPc(s2_fb_q[0].startVAddr);
    uc_wb.taken     = false;
    uc_wb.ftqOffset = uc_mis_off;
    uc_wb.isRVC     = uc_is_rvc;
    uc_wb.attribute = s2_reqIsUncache_q ? BranchAttribute::decode(s2_uc_data) : BranchAttribute{};
    uc_wb.target    = uc_target;

    if (wb_valid_q) {
        cur_wb_redirect_valid = check_wb_valid;
        cur_wb_redirect_bits  = check_wb;
    } else {
        cur_wb_redirect_valid = uc_wb_valid;
        cur_wb_redirect_bits  = uc_wb;
    }
}

void IFU::evalFull(FrontendPortIO& io,
                   const ICacheToIfuOut& from_icache,
                   bool backend_redirect_valid,
                   const BpuFlushInfo& bpu_flush,
                   const FrontendTopDownBundle& ftq_topdown,
                   const BackendRedirectTopdown& backend_topdown,
                   bool ibuf_ready,
                   bool ibuf_empty,
                   bool csr_fs_is_off,
                   bool trig_upd_valid,
                   uint8_t trig_upd_addr,
                   uint8_t trig_upd_matchType,
                   bool trig_upd_select,
                   uint8_t trig_upd_action,
                   bool trig_upd_chain,
                   uint64_t trig_upd_tdata2,
                   const std::array<bool, 4>& trig_enable_vec,
                   bool trig_debug_mode,
                   bool trig_can_raise_bp,
                   bool wfi_req) {
    // Re-ensure cur_wb_redirect_* is up to date
    evalEarlyWbRedirect(backend_redirect_valid, ibuf_ready, csr_fs_is_off);

    // Update FrontendTrigger config registers
    trig_d = trig_q;
    if (trig_upd_valid && trig_upd_addr < 4u) {
        trig_d[trig_upd_addr].matchType = trig_upd_matchType;
        trig_d[trig_upd_addr].select    = trig_upd_select;
        trig_d[trig_upd_addr].action    = trig_upd_action;
        trig_d[trig_upd_addr].chain     = trig_upd_chain;
        trig_d[trig_upd_addr].tdata2    = trig_upd_tdata2;
    }

    // -------------------------------------------------------------------------
    // 1. WB Redirect internal signals & stage flush wires
    // -------------------------------------------------------------------------
    bool check_wb_valid = wb_valid_q && pc_wbValid_q && pc_misValid_q;
    bool wb_redir_valid = check_wb_valid;
    bool wb_redir_is_half = (!pc_selectBlock_q ? wb_firstEndHalf_q : wb_totalEndHalf_q) && pc_invalidTaken_q;
    uint8_t wb_redir_cnt  = wb_instrCount_q;
    IBufPtr wb_redir_ptr  = wb_prevEnqPtr_q;
    uint64_t wb_redir_hpc = !pc_selectBlock_q ? wb_firstEndHalfPc_q : wb_totalEndHalfPc_q;
    uint16_t wb_redir_hd  = !pc_selectBlock_q ? wb_firstEndHalfData_q : wb_totalEndHalfData_q;

    bool s2_wb_not_flush = (wb_fb_q[0].ftqIdx == s2_fb_q[0].ftqIdx) && s2_valid_q && wb_valid_q;
    bool s2_flush = backend_redirect_valid || (wb_redir_valid && !s2_wb_not_flush);

    // -------------------------------------------------------------------------
    // 2. InstrUncache & IfuUncacheUnit evaluation
    // -------------------------------------------------------------------------
    bool uu_resp_valid  = uu_finish_q;
    bool uu_need_resend = uu_needResend_q && uu_resp_valid;
    bool s2_uncache_can_go = (uu_resp_valid && !uu_needResend_q) || !s2_useUncacheFetch_q;
    bool s2_uc_cross_mask  = s2_valid_q && uu_resp_valid && uu_needResend_q;
    bool s2_to_ibuf_valid  = s2_valid_q && (!s2_reqIsUncache_q || (s2_uncache_can_go && s2_reqIsUncache_q)) && !s2_flush;

    uint8_t s2_shift = static_cast<uint8_t>(s2_prevEnqPtr_q.value & 3u);

    // InstrUncache combinational outputs
    bool uc_req_ready = (uc_state_q == UC_Invalid);
    bool uu_to_uc_valid = (uu_state_q == UU_SendReq) && ibuf_ready;
    bool uu_to_uc_fire  = uu_to_uc_valid && uc_req_ready;

    bool uc_to_uu_valid = (uc_state_q == UC_SendResp) && !uc_needFlush_q;
    bool uc_to_uu_fire  = uc_to_uu_valid; // IfuUncacheUnit fromUncache.ready is always true!

    uint64_t uc_aligned_addr = (uc_req_addr_q >> 3) & maskBits(45);
    uint64_t uc_resend_addr  = (uc_aligned_addr + 1ULL) & maskBits(45);
    bool uc_cross_bus  = ((uc_req_addr_q >> 1) & 3ULL) == 3ULL;
    bool uc_cross_page = ((uc_req_addr_q >> 1) & 0x7ffULL) == 0x7ffULL;

    io.uncache_a_valid = (uc_state_q == UC_RefillReq) && !wfi_req;
    io.uncache_a_address = (uc_resending_q ? uc_resend_addr : uc_aligned_addr) << 3;
    io.uncache_a_user_memBackType_MM = uc_req_mm_q;
    io.uncache_a_user_memPageType_NC = uc_req_nc_q;
    bool uc_a_fire = io.uncache_a_valid && io.uncache_a_ready;

    bool uc_d_fire = (uc_state_q == UC_RefillResp) && io.uncache_d_valid && (!io.uncache_d_source);
    cur_uc_wfi_safe = (uc_state_q != UC_RefillResp);

    // InstrUncache next-state (io.flush of InstrUncache is false.B in Frontend.scala!)
    uc_state_d       = uc_state_q;
    uc_needFlush_d   = uc_needFlush_q;
    uc_req_addr_d    = uc_req_addr_q;
    uc_req_mm_d      = uc_req_mm_q;
    uc_req_nc_d      = uc_req_nc_q;
    uc_resending_d   = uc_resending_q;
    uc_respData_d    = uc_respData_q;
    uc_respCorrupt_d = uc_respCorrupt_q;
    uc_respDenied_d  = uc_respDenied_q;

    if ((uc_state_q == UC_SendResp) && uc_needFlush_q) {
        uc_needFlush_d = false;
    }
    if (uu_to_uc_fire) {
        uc_req_addr_d = uu_paddr_q;
        uc_req_mm_d   = !uu_isMmio_q;
        uc_req_nc_d   = (uu_pbmt_q == 1u);
    }
    switch (uc_state_q) {
        case UC_Invalid:
            if (uu_to_uc_fire) uc_state_d = UC_RefillReq;
            break;
        case UC_RefillReq:
            if (uc_a_fire) uc_state_d = UC_RefillResp;
            break;
        case UC_RefillResp:
            if (uc_d_fire) {
                uint8_t sel = static_cast<uint8_t>((uc_req_addr_q >> 1) & 3u);
                uint32_t shifted = 0;
                if (sel == 0u) shifted = static_cast<uint32_t>(io.uncache_d_data & 0xffffffffULL);
                else if (sel == 1u) shifted = static_cast<uint32_t>((io.uncache_d_data >> 16) & 0xffffffffULL);
                else if (sel == 2u) shifted = static_cast<uint32_t>((io.uncache_d_data >> 32) & 0xffffffffULL);
                else shifted = static_cast<uint32_t>((io.uncache_d_data >> 48) & 0xffffULL);

                bool resp_is_rvc = (shifted & 3u) != 3u;
                bool need_rs = uc_cross_bus && !uc_cross_page && !io.uncache_d_corrupt && !resp_is_rvc && !uc_resending_q;
                uc_state_d     = need_rs ? UC_RefillReq : UC_SendResp;
                uc_resending_d = need_rs;
                if (uc_resending_q) {
                    uc_respData_d[1] = static_cast<uint16_t>(io.uncache_d_data & 0xffffULL);
                } else {
                    uc_respData_d[0] = static_cast<uint16_t>(shifted & 0xffffu);
                    uc_respData_d[1] = static_cast<uint16_t>((shifted >> 16) & 0xffffu);
                }
                uc_respCorrupt_d = io.uncache_d_corrupt;
                uc_respDenied_d  = io.uncache_d_denied;
            }
            break;
        case UC_SendResp:
            if (uc_to_uu_fire || uc_needFlush_q) uc_state_d = UC_Invalid;
            break;
        default:
            uc_state_d = UC_Invalid;
            break;
    }

    // IfuUncacheUnit next-state
    bool uu_req_valid = s2_valid_q && s2_useUncacheFetch_q && !uncacheBusy_q;
    bool uu_req_ready = (uu_state_q == UU_Idle);
    bool uu_req_fire  = uu_req_valid && uu_req_ready;
    bool empty_after  = io.backendEmpty && ibuf_empty;

    uu_state_d      = uu_state_q;
    uu_data_d       = uu_data_q;
    uu_excp_d       = uu_excp_q;
    uu_needResend_d = uu_needResend_q;
    uu_paddr_d      = uu_paddr_q;
    uu_isMmio_d     = uu_isMmio_q;
    uu_pbmt_d       = uu_pbmt_q;

    switch (uu_state_q) {
        case UU_Idle:
            if (uu_req_valid) {
                bool should_wait = s2_meta_q[0].pmpMmio || (s2_meta_q[0].itlbPbmt == 2u);
                uu_state_d  = should_wait ? UU_WaitLastCommit : UU_SendReq;
                uu_paddr_d  = s2_meta_q[0].pAddr;
                uu_isMmio_d = s2_meta_q[0].pmpMmio;
                uu_pbmt_d   = s2_meta_q[0].itlbPbmt;
            }
            break;
        case UU_WaitLastCommit:
            if (isFirstInstr_q || empty_after) uu_state_d = UU_SendReq;
            break;
        case UU_SendReq:
            if (uu_to_uc_fire) uu_state_d = UU_WaitResp;
            break;
        case UU_WaitResp:
            if (uc_to_uu_fire) {
                uint32_t d32 = static_cast<uint32_t>(uc_respData_q[0]) |
                               (static_cast<uint32_t>(uc_respData_q[1]) << 16);
                bool uc_cp_resend = uc_cross_page && !uc_respCorrupt_q && ((d32 & 3u) == 3u);
                uu_state_d      = UU_Idle;
                uu_excp_d       = ExceptionType::fromTileLink(uc_respCorrupt_q, uc_respDenied_q);
                uu_needResend_d = uc_cp_resend;
                uu_data_d       = d32;
            }
            break;
        default:
            uu_state_d = UU_Idle;
            break;
    }
    uu_finish_d = (uu_state_q == UU_WaitResp) && uc_to_uu_fire;
    if (s2_flush) {
        uu_state_d      = UU_Idle;
        uu_data_d       = 0;
        uu_excp_d       = ExceptionType{};
        uu_needResend_d = false;
        uu_paddr_d      = 0;
        uu_finish_d     = false;
    }

    uncacheBusy_d = uncacheBusy_q;
    uncachePc_d   = uncachePc_q;
    if (s2_flush) {
        uncacheBusy_d = false;
        uncachePc_d   = 0;
    } else if (uu_req_fire) {
        uncacheBusy_d = true;
        uncachePc_d   = s2_prevHalfRvi_q ? s2_prevHalfPc_q : s2_alignedPc_q[s2_shift];
    } else if (uu_resp_valid) {
        uncacheBusy_d = false;
    }

    // -------------------------------------------------------------------------
    // 3. IFU Stage 2: RVC Expand, PreDecode, PredChecker S1, Trigger, toIBuffer
    // -------------------------------------------------------------------------
    bool s2_ready = (ibuf_ready && (s2_uncache_can_go || !s2_reqIsUncache_q)) || !s2_valid_q;
    bool s2_fire  = s2_to_ibuf_valid && ibuf_ready;

    isFirstInstr_d = isFirstInstr_q;
    if (isFirstInstr_q && s2_fire) isFirstInstr_d = false;

    bool uc_redir_valid = s2_valid_q && ibuf_ready && s2_reqIsUncache_q && (s2_uncache_can_go || uu_need_resend);
    uint8_t uc_redir_cnt = uu_need_resend ? 0u : 1u;
    IBufPtr uc_redir_ptr = s2_prevEnqPtr_q;
    bool uc_redir_is_half = uu_need_resend;
    uint64_t uc_redir_hpc = uncachePc_q;
    uint16_t uc_redir_hd  = static_cast<uint16_t>(uu_data_q & 0xffffu);

    bool s1_flush = backend_redirect_valid || uc_redir_valid || wb_redir_valid;

    // 36x RVC Expanders + PreDecode + PredChecker S1
    std::array<uint32_t, 36> s2_exp_inst{};
    uint64_t s2_rvc_ill_mask = 0;
    std::array<BranchAttribute, 36> s2_br_attr{};
    std::array<uint64_t, 36> s2_jump_off{};
    std::array<bool, 36> remask_fault{};
    std::array<bool, 36> fixed_taken{};

    for (size_t i = 0; i < 36; ++i) {
        const auto& ins = s2_alignedInstr_q[i];
        auto dec = RvcExpander::decode(ins.data, csr_fs_is_off);
        s2_exp_inst[i] = dec.ill ? ins.data : dec.bits;
        if (dec.ill) s2_rvc_ill_mask |= (1ULL << i);

        BranchAttribute attr = BranchAttribute::decode(ins.data);
        s2_br_attr[i] = attr;
        bool is_br = attr.isConditional();
        s2_jump_off[i] = is_br ? getBrOffsetGuarded(ins.data, ins.isRvc)
                               : getJalOffsetGuarded(ins.data, ins.isRvc);

        bool jal_f  = attr.isDirect() && ins.valid && !ins.isPredTaken;
        bool jalr_f = attr.isIndirect() && !attr.hasPop() && ins.valid && !ins.isPredTaken;
        bool ret_f  = attr.hasPop() && ins.valid && !ins.isPredTaken;
        bool not_cfi_f = ins.valid && attr.isNone() && ins.isPredTaken;

        remask_fault[i] = jal_f || jalr_f || ret_f || ins.invalidTaken || not_cfi_f;
        fixed_taken[i]  = attr.isIndirect() || attr.isDirect() || (ins.isPredTaken && !attr.isNone());
    }

    uint64_t fixed_instr_valid = 0;
    bool fault_seen = false;
    uint8_t mis_idx = 0;
    for (uint8_t i = 0; i < 36; ++i) {
        if (s2_alignedInstr_q[i].valid && !fault_seen) {
            fixed_instr_valid |= (1ULL << i);
        }
        if (!fault_seen && remask_fault[i]) {
            fault_seen = true;
            mis_idx    = i;
        }
    }

    // PredChecker Stage 1 -> Stage 2 registers (RegEnable(..., s2_valid_q))
    pc_wbValid_d = s2_valid_q;
    if (s2_valid_q) {
        const auto& mins = s2_alignedInstr_q[mis_idx];
        const auto& mattr = s2_br_attr[mis_idx];
        bool is_jal_or_br = mattr.isConditional() || (mattr.isDirect() && !mattr.isCall());
        // Wait: in PreDecodeInfo (Bundles.scala): isJal = isDirect && !isCall? Let us check isJal in PreDecodeInfo!
        // Wait: ALL JALs (including JAL rd=x1 CALL!) are direct jumps whose target is PC + jalOffset!
        // Let us verify: pdInfo.isJal is brAttribute.isDirect! So (isDirect || isConditional) uses jumpTarget!
        is_jal_or_br = mattr.isDirect() || mattr.isConditional();

        pc_misValid_d     = fault_seen;
        pc_misIdx_d       = mis_idx;
        pc_isRvc_d        = mins.isRvc;
        pc_attr_d         = mattr;
        pc_invalidTaken_d = mins.invalidTaken;
        pc_selectBlock_d  = mins.blockSel;
        pc_jumpTarget_d   = maskGuardedPc(s2_alignedPc_q[mis_idx] + s2_jump_off[mis_idx]);
        pc_seqTarget_d    = maskGuardedPc(s2_alignedPc_q[mis_idx] +
                                          ((mins.isRvc || mins.invalidTaken) ? 2ULL : 4ULL));
        pc_fixedIsJump_d  = mins.valid && fault_seen && is_jal_or_br;
        pc_endOffset_d    = mins.endOffset;
        pc_finalPc_d      = maskPc(s2_alignedPc_q[mis_idx]);
        pc_fixedTaken_d   = fixed_taken[mis_idx];
    } else {
        pc_misValid_d     = pc_misValid_q;
        pc_misIdx_d       = pc_misIdx_q;
        pc_isRvc_d        = pc_isRvc_q;
        pc_attr_d         = pc_attr_q;
        pc_invalidTaken_d = pc_invalidTaken_q;
        pc_selectBlock_d  = pc_selectBlock_q;
        pc_jumpTarget_d   = pc_jumpTarget_q;
        pc_seqTarget_d    = pc_seqTarget_q;
        pc_fixedIsJump_d  = pc_fixedIsJump_q;
        pc_endOffset_d    = pc_endOffset_q;
        pc_finalPc_d      = pc_finalPc_q;
        pc_fixedTaken_d   = pc_fixedTaken_q;
    }

    // Compute S1 ready/fire before prevInstrCount (since prevInstrCount checks s1_fire!)
    bool s1_fire  = s1_valid_q && s2_ready;
    bool s1_ready = s1_fire || !s1_valid_q;

    bool s1_req_is_uncache = s1_valid_q && s1_metaIn_q[0].isUncache();
    bool s1_use_uc_fetch   = s1_req_is_uncache &&
                             (s1_metaIn_q[0].exception ||
                              ExceptionType::fromEcc(from_icache.corrupt[0][0] || from_icache.corrupt[0][1], s1_valid_q)).isNone();

    // Populate cur_to_ibuf_valid & cur_to_ibuf_bits
    cur_to_ibuf_valid = s2_to_ibuf_valid;
    cur_to_ibuf_bits  = FetchToIBufferBundle{};
    cur_to_ibuf_bits.instrs         = s2_exp_inst;
    cur_to_ibuf_bits.valid          = s2_alignedValid_q;
    cur_to_ibuf_bits.enqEnable      = fixed_instr_valid;
    cur_to_ibuf_bits.prevIBufEnqPtr = s2_prevEnqPtr_q;
    cur_to_ibuf_bits.foldpc         = s2_alignedFoldPc_q;
    cur_to_ibuf_bits.prevInstrCount = s1_fire
        ? (s1_req_is_uncache ? 1u : s1_specInstrCnt_q)
        : (s2_reqIsUncache_q ? 1u : s2_instrCount_q);

    uint64_t rvc_mask = 0;
    uint64_t pred_taken_mask = 0;
    uint64_t fixed_taken_mask = 0;
    uint64_t last_in_ftq_mask = 0;
    for (size_t i = 0; i < 36; ++i) {
        if (s2_alignedInstr_q[i].isRvc) rvc_mask |= (1ULL << i);
        cur_to_ibuf_bits.pc[i]     = maskPc(s2_alignedPc_q[i]);
        cur_to_ibuf_bits.ftqPtr[i] = s2_alignedInstr_q[i].blockSel ? s2_fb_q[1].ftqIdx : s2_fb_q[0].ftqIdx;
        cur_to_ibuf_bits.endOffset[i] = s2_alignedInstr_q[i].endOffset;
        if (s2_alignedInstr_q[i].isPredTaken && !s2_reqIsUncache_q) pred_taken_mask |= (1ULL << i);
        if (fixed_taken[i] && !s2_reqIsUncache_q) fixed_taken_mask |= (1ULL << i);

        bool enq_i = ((fixed_instr_valid >> i) & 1ULL) != 0ULL;
        bool last_i = enq_i;
        if (i < 35) {
            bool enq_next = ((fixed_instr_valid >> (i + 1)) & 1ULL) != 0ULL;
            bool same_sel = (s2_alignedInstr_q[i].blockSel == s2_alignedInstr_q[i + 1].blockSel);
            last_i = enq_i ^ (same_sel && enq_next);
        }
        if (last_i) last_in_ftq_mask |= (1ULL << i);

        cur_to_ibuf_bits.triggered[i] = evalTriggerLane(
            cur_to_ibuf_bits.pc[i], trig_q, trig_enable_vec, trig_debug_mode, trig_can_raise_bp);
    }
    cur_to_ibuf_bits.isRvc            = rvc_mask;
    cur_to_ibuf_bits.predTakenMask    = pred_taken_mask;
    cur_to_ibuf_bits.fixedTakenMask   = fixed_taken_mask;
    cur_to_ibuf_bits.isLastInFtqEntry = last_in_ftq_mask;

    bool any_rvc_ill = ((fixed_instr_valid & s2_rvc_ill_mask) != 0ULL);
    ExceptionType s2_rvc_excp = ExceptionType::fromRvcExpander(any_rvc_ill, s2_valid_q);
    cur_to_ibuf_bits.exceptionType      = s2_meta_q[0].exception || s2_rvc_excp;
    cur_to_ibuf_bits.isBackendException = s2_meta_q[0].isBackendException;
    cur_to_ibuf_bits.hasSatpFlush       = s2_meta_q[0].hasSatpFlush;
    cur_to_ibuf_bits.exceptionCrossPage = s2_meta_q[0].exception.hasException() && s2_prevHalfRvi_q;
    cur_to_ibuf_bits.exceptionMask      = s2_meta_q[0].exception.hasException()
        ? (1ULL << s2_shift)
        : (fixed_instr_valid & s2_rvc_ill_mask);

    if (s2_reqIsUncache_q) {
        uint32_t uc_inst = s2_prevHalfRvi_q
            ? (((uu_data_q & 0xffffu) << 16) | static_cast<uint32_t>(s2_prevHalfData_q))
            : uu_data_q;
        bool uc_rvc = (uc_inst & 3u) != 3u;
        auto uc_dec = RvcExpander::decode(uc_inst, csr_fs_is_off);
        ExceptionType uc_rvc_excp = ExceptionType::fromRvcExpander(uc_dec.ill, true);

        cur_to_ibuf_bits.instrs[s2_shift] = uc_dec.ill ? uc_inst : uc_dec.bits;
        cur_to_ibuf_bits.pc[s2_shift]     = maskPc(uncachePc_q);
        if (uc_rvc) cur_to_ibuf_bits.isRvc |= (1ULL << s2_shift);
        else cur_to_ibuf_bits.isRvc &= ~(1ULL << s2_shift);
        cur_to_ibuf_bits.endOffset[s2_shift] = (uc_rvc || s2_prevHalfRvi_q) ? 0u : 1u;

        cur_to_ibuf_bits.exceptionType = s2_meta_q[0].exception || uu_excp_q || uc_rvc_excp;
        cur_to_ibuf_bits.exceptionCrossPage =
            s2_prevHalfRvi_q && (s2_meta_q[0].exception.hasException() || uu_excp_q.hasException());
        cur_to_ibuf_bits.exceptionMask = (1ULL << s2_shift);
        cur_to_ibuf_bits.valid         = (1ULL << s2_shift);
        cur_to_ibuf_bits.enqEnable     = (1ULL << s2_shift);

        uint64_t new_enq = cur_to_ibuf_bits.enqEnable;
        uint64_t new_last = 0;
        for (size_t i = 0; i < 36; ++i) {
            bool ei = ((new_enq >> i) & 1ULL) != 0ULL;
            bool li = ei;
            if (i < 35) {
                bool en = ((new_enq >> (i + 1)) & 1ULL) != 0ULL;
                bool ss = (s2_alignedInstr_q[i].blockSel == s2_alignedInstr_q[i + 1].blockSel);
                li = ei ^ (ss && en);
            }
            if (li) new_last |= (1ULL << i);
        }
        cur_to_ibuf_bits.isLastInFtqEntry = new_last;
    }

    // Drive io.fromIfu_gpAddrMem_*
    io.fromIfu_gpAddrMem_wen  = s2_to_ibuf_valid && s2_meta_q[0].exception.isGpf();
    io.fromIfu_gpAddrMem_waddr = s2_fb_q[0].ftqIdx.value;
    io.fromIfu_gpAddrMem_wdata_gpaddr = s2_meta_q[0].gpAddr & maskBits(FrontendParams::VAddrBits);
    io.fromIfu_gpAddrMem_wdata_isForVSnonLeafPTE = s2_meta_q[0].isForVSnonLeafPTE;

    // IfuPerfAnalysis 3-stage topdown
    td_stages_d[0] = ftq_topdown;
    td_stages_d[1] = td_stages_q[0];
    td_stages_d[2] = td_stages_q[1];
    if (from_icache.topdown.iCacheMissBubble) td_stages_d[1].reasons |= (1u << TopDownReason::ICacheMissBubble);
    if (from_icache.topdown.itlbMissBubble)   td_stages_d[1].reasons |= (1u << TopDownReason::ITLBMissBubble);
    for (size_t i = 0; i < 3; ++i) {
        td_stages_d[i].backendRedirectOverride(backend_topdown);
        if (cur_wb_redirect_valid) {
            td_stages_d[i].reasons |= (1u << TopDownReason::BTBMissBubble);
        }
    }
    cur_to_ibuf_bits.topdownInfo = td_stages_q[2];

    // WB registers update
    bool wb_enable = s1_fire_no_flush_next_q && !s2_reqIsUncache_q && !s2_flush;
    wb_valid_d = wb_enable;
    if (wb_enable) {
        wb_firstValid_d       = s2_firstValid_q;
        wb_secondValid_d      = s2_secondValid_q;
        wb_fb_d               = s2_fb_q;
        wb_prevEnqPtr_d       = s2_prevEnqPtr_q;
        wb_instrCount_d       = static_cast<uint8_t>(std::popcount(cur_to_ibuf_bits.enqEnable));
        wb_firstEndHalf_d     = s2_firstEndHalf_q;
        wb_firstEndHalfPc_d   = s2_firstEndHalfPc_q;
        wb_firstEndHalfData_d = s2_firstEndHalfData_q;
        wb_totalEndHalf_d     = s2_totalEndHalf_q;
        wb_totalEndHalfPc_d   = s2_totalEndHalfPc_q;
        wb_totalEndHalfData_d = s2_totalEndHalfData_q;
    } else {
        wb_firstValid_d       = wb_firstValid_q;
        wb_secondValid_d      = wb_secondValid_q;
        wb_fb_d               = wb_fb_q;
        wb_prevEnqPtr_d       = wb_prevEnqPtr_q;
        wb_instrCount_d       = wb_instrCount_q;
        wb_firstEndHalf_d     = wb_firstEndHalf_q;
        wb_firstEndHalfPc_d   = wb_firstEndHalfPc_q;
        wb_firstEndHalfData_d = wb_firstEndHalfData_q;
        wb_totalEndHalf_d     = wb_totalEndHalf_q;
        wb_totalEndHalfPc_d   = wb_totalEndHalfPc_q;
        wb_totalEndHalfData_d = wb_totalEndHalfData_q;
    }

    // -------------------------------------------------------------------------
    // 4. IFU Stage 1: Compact, Bank Align, Half-RVI Stitch -> S2 registers
    // -------------------------------------------------------------------------
    std::array<MetaSlot, 2> s1_meta = s1_metaIn_q;
    for (size_t i = 0; i < 2; ++i) {
        bool c = from_icache.corrupt[i][0] || from_icache.corrupt[i][1];
        s1_meta[i].exception = s1_metaIn_q[i].exception || ExceptionType::fromEcc(c, s1_valid_q);
    }

    // Compact s1_compactIn_q (matching Helpers.scala:compact())
    std::array<RawInstr, 32> s1_compacted{};
    uint8_t valid_so_far = 0;
    for (uint8_t i = 0; i < 32; ++i) {
        if (s1_compactIn_q[i].valid) {
            if (valid_so_far < 32) {
                s1_compacted[valid_so_far] = s1_compactIn_q[i];
            }
            valid_so_far++;
        }
    }

    uint32_t s1_first_raw_valid = s1_totalRawValid_q & s1_firstRange_q;
    uint32_t s1_first_end_mask  = s1_instrEndMask_q & s1_firstRange_q;
    std::array<bool, 2> s1_inv_taken{
        s1_fb_q[0].takenCfiOffsetValid && s1_firstEndHalf_q,
        s1_fb_q[1].valid && s1_fb_q[1].takenCfiOffsetValid && s1_totalEndHalf_q
    };
    std::array<uint8_t, 2> s1_pred_idx{
        static_cast<uint8_t>((std::popcount(s1_first_raw_valid) - 1) & 0x1f),
        static_cast<uint8_t>((std::popcount(s1_totalRawValid_q) - 1) & 0x1f)
    };

    uint8_t s1_first_cnt = static_cast<uint8_t>(std::popcount(s1_first_end_mask));
    uint8_t s1_instr_cnt = s1_meta[0].exception.hasException()
        ? 1u
        : (s1_inv_taken[0] ? s1_first_cnt : s1_specInstrCnt_q);
    uint32_t s1_instr_valid_mask = (s1_instr_cnt >= 32u) ? 0xffffffffu : ((1u << s1_instr_cnt) - 1u);

    uint32_t s1_pt_mask0 = (s1_fb_q[0].valid && s1_fb_q[0].takenCfiOffsetValid) ? (1u << s1_pred_idx[0]) : 0u;
    uint32_t s1_pt_mask1 = (s1_fb_q[1].valid && s1_fb_q[1].takenCfiOffsetValid) ? (1u << s1_pred_idx[1]) : 0u;
    uint32_t s1_merged_pt  = s1_pt_mask0 | s1_pt_mask1;
    uint32_t s1_merged_inv = (s1_inv_taken[0] ? s1_pt_mask0 : 0u) | (s1_inv_taken[1] ? s1_pt_mask1 : 0u);

    uint8_t s1_shift = static_cast<uint8_t>(s1_prevEnqPtr_q.value & 3u);
    std::array<RawInstr, 36> s1_aligned_instr{};
    std::array<uint64_t, 36> s1_aligned_pc{};
    for (size_t i = 0; i < 36; ++i) {
        if (i >= s1_shift && (i - s1_shift) < 32u) {
            s1_aligned_instr[i] = s1_compacted[i - s1_shift];
        }
        const auto& ins = s1_aligned_instr[i];
        if (ins.isCrossBlockInstr) {
            s1_aligned_pc[i] = maskGuardedPc(s1_fb_q[1].startVAddr - 2ULL);
        } else {
            uint64_t base = ins.blockSel ? s1_fb_q[1].startVAddr : s1_fb_q[0].startVAddr;
            s1_aligned_pc[i] = maskGuardedPc(base + (static_cast<uint64_t>(ins.startOffset) << 1));
        }
    }

    uint64_t s1_aligned_valid = static_cast<uint64_t>(s1_instr_valid_mask) << s1_shift;
    uint64_t s1_aligned_pt    = static_cast<uint64_t>(s1_merged_pt) << s1_shift;
    uint64_t s1_aligned_inv   = static_cast<uint64_t>(s1_merged_inv) << s1_shift;

    if (s1_prevHalfRvi_q) {
        s1_aligned_pc[s1_shift] = s1_prevHalfPc_q;
        s1_aligned_instr[s1_shift].data =
            ((s1_aligned_instr[s1_shift].data & 0xffffu) << 16) | static_cast<uint32_t>(s1_prevHalfData_q);
        s1_aligned_instr[s1_shift].isPrevEndHalfRvi = true;
        s1_aligned_instr[s1_shift].endOffset = 0u;
    }
    for (size_t i = 0; i < 36; ++i) {
        s1_aligned_instr[i].valid        = ((s1_aligned_valid >> i) & 1ULL) != 0ULL;
        s1_aligned_instr[i].isPredTaken  = ((s1_aligned_pt >> i) & 1ULL) != 0ULL;
        s1_aligned_instr[i].invalidTaken = ((s1_aligned_inv >> i) & 1ULL) != 0ULL;
    }

    std::array<uint16_t, 36> s1_fold_pc{};
    for (size_t i = 0; i < 36; ++i) {
        s1_fold_pc[i] = xorFoldPc(s1_aligned_pc[i]);
    }

    uint8_t s1_first_end_pos = s1_fb_q[0].takenCfiOffsetBits & 0x1fu;
    uint64_t s1_first_half_pc = maskGuardedPc(s1_fb_q[0].startVAddr + (static_cast<uint64_t>(s1_first_end_pos) << 1));
    uint64_t s1_total_half_pc = s1_fb_q[1].valid
        ? maskGuardedPc(s1_fb_q[1].startVAddr + (static_cast<uint64_t>(s1_fb_q[1].takenCfiOffsetBits & 0x1fu) << 1))
        : s1_first_half_pc;
    uint16_t s1_first_half_data = s1_instrData_q[s1_first_end_pos];
    uint16_t s1_total_half_data = s1_instrData_q[s1_totalEndPos_q & 0x1fu];

    // Update S1 persistent state (s1_prevHalfData, s1_prevHalfPc, s1_prevEnqPtr)
    s1_prevHalfData_d = s1_prevHalfData_q;
    s1_prevHalfPc_d   = s1_prevHalfPc_q;
    if (backend_redirect_valid) {
        s1_prevHalfData_d = 0;
        s1_prevHalfPc_d   = 0;
    } else if (wb_redir_valid) {
        s1_prevHalfData_d = wb_redir_hd;
        s1_prevHalfPc_d   = wb_redir_hpc;
    } else if (uc_redir_valid) {
        s1_prevHalfData_d = uc_redir_hd;
        s1_prevHalfPc_d   = uc_redir_hpc;
    } else if (s1_fire) {
        s1_prevHalfData_d = s1_total_half_data;
        s1_prevHalfPc_d   = s1_total_half_pc;
    }

    s1_prevEnqPtr_d = s1_prevEnqPtr_q;
    if (backend_redirect_valid) {
        s1_prevEnqPtr_d = IBufPtr{false, 0};
    } else if (wb_redir_valid) {
        s1_prevEnqPtr_d = wb_redir_ptr + wb_redir_cnt;
    } else if (uc_redir_valid) {
        s1_prevEnqPtr_d = uc_redir_ptr + uc_redir_cnt;
    } else if (s1_fire && !s1_meta[0].isUncache()) {
        s1_prevEnqPtr_d = s1_prevEnqPtr_q + s1_instr_cnt;
    }

    // Update S2 ValidHold & S1->S2 registers
    s2_valid_d = s2_valid_q;
    if (s2_fire || s2_uc_cross_mask) s2_valid_d = false;
    if (s1_fire && !s1_flush) s2_valid_d = true;
    if (s2_flush) s2_valid_d = false;

    s2_firstValid_d = s2_firstValid_q;
    if (s2_fire) s2_firstValid_d = false;
    if (s1_fire && !s1_flush && s1_fb_q[0].valid) s2_firstValid_d = true;
    if (s2_flush) s2_firstValid_d = false;

    s2_secondValid_d = s2_secondValid_q;
    if (s2_fire) s2_secondValid_d = false;
    if (s1_fire && !s1_flush && s1_fb_q[1].valid) s2_secondValid_d = true;
    if (s2_flush) s2_secondValid_d = false;

    s1_fire_no_flush_next_d = s1_fire && !s1_flush;

    if (s1_fire) {
        s2_fb_d               = s1_fb_q;
        s2_prevEnqPtr_d       = s1_prevEnqPtr_q;
        s2_prevHalfRvi_d      = s1_prevHalfRvi_q;
        s2_prevHalfPc_d       = s1_prevHalfPc_q;
        s2_prevHalfData_d     = s1_prevHalfData_q;
        s2_firstEndHalf_d     = s1_firstEndHalf_q;
        s2_firstEndHalfPc_d   = s1_first_half_pc;
        s2_firstEndHalfData_d = s1_first_half_data;
        s2_totalEndHalf_d     = s1_totalEndHalf_q;
        s2_totalEndHalfPc_d   = s1_total_half_pc;
        s2_totalEndHalfData_d = s1_total_half_data;
        s2_instrCount_d       = s1_instr_cnt;
        s2_alignedValid_d     = s1_aligned_valid;
        s2_meta_d             = s1_meta;
        s2_alignedInstr_d     = s1_aligned_instr;
        s2_alignedPc_d        = s1_aligned_pc;
        s2_alignedFoldPc_d    = s1_fold_pc;
        s2_reqIsUncache_d     = s1_req_is_uncache;
        s2_useUncacheFetch_d  = s1_use_uc_fetch;
        s2_perf_d             = s1_perf_q;
    } else {
        s2_fb_d               = s2_fb_q;
        s2_prevEnqPtr_d       = s2_prevEnqPtr_q;
        s2_prevHalfRvi_d      = s2_prevHalfRvi_q;
        s2_prevHalfPc_d       = s2_prevHalfPc_q;
        s2_prevHalfData_d     = s2_prevHalfData_q;
        s2_firstEndHalf_d     = s2_firstEndHalf_q;
        s2_firstEndHalfPc_d   = s2_firstEndHalfPc_q;
        s2_firstEndHalfData_d = s2_firstEndHalfData_q;
        s2_totalEndHalf_d     = s2_totalEndHalf_q;
        s2_totalEndHalfPc_d   = s2_totalEndHalfPc_q;
        s2_totalEndHalfData_d = s2_totalEndHalfData_q;
        s2_instrCount_d       = s2_instrCount_q;
        s2_alignedValid_d     = s2_alignedValid_q;
        s2_meta_d             = s2_meta_q;
        s2_alignedInstr_d     = s2_alignedInstr_q;
        s2_alignedPc_d        = s2_alignedPc_q;
        s2_alignedFoldPc_d    = s2_alignedFoldPc_q;
        s2_reqIsUncache_d     = s2_reqIsUncache_q;
        s2_useUncacheFetch_d  = s2_useUncacheFetch_q;
        s2_perf_d             = s2_perf_q;
    }

    // -------------------------------------------------------------------------
    // 5. IFU Stage 0: InstrBoundary -> S1 registers & fromICache.req.ready
    // -------------------------------------------------------------------------
    bool s0_valid = from_icache.reqValid;
    std::array<FetchBlockInfo, 2> s0_fb{};
    std::array<MetaSlot, 2> s0_meta{};
    for (size_t i = 0; i < 2; ++i) {
        const auto& r = from_icache.reqBits[i];
        s0_fb[i].valid               = r.valid;
        s0_fb[i].ftqIdx              = r.ftqIdx;
        s0_fb[i].startVAddr          = r.startVAddr;
        s0_fb[i].takenCfiOffsetValid = r.takenCfiOffsetValid;
        s0_fb[i].takenCfiOffsetBits  = r.takenCfiOffsetBits;
        s0_fb[i].range               = r.range;
        s0_fb[i].size                = r.size;
        s0_fb[i].pcUpperBitsPlus1    = 0;

        s0_meta[i].exception          = r.exception;
        s0_meta[i].pmpMmio            = r.pmpMmio;
        s0_meta[i].isBackendException = r.isBackendException;
        s0_meta[i].hasSatpFlush       = r.hasSatpFlush;
        s0_meta[i].isForVSnonLeafPTE  = r.isForVSnonLeafPTE;
        s0_meta[i].itlbPbmt           = r.itlbPbmt;
        s0_meta[i].pAddr              = r.pAddr;
        s0_meta[i].gpAddr             = r.gpAddr;
    }

    bool s0_flush_bpu = bpu_flush.shouldFlushByStage3(s0_fb[0].ftqIdx, s0_valid);
    bool s0_flush     = s1_flush || s0_flush_bpu;
    cur_from_icache_ready = s1_ready || s0_flush;
    bool s0_fire      = s0_valid && s1_ready && !s0_flush;

    // IfuData.fromICacheReq
    auto getHalfWord = [](const std::array<uint64_t, 8>& data, uint8_t hw_idx) -> uint16_t {
        uint8_t idx = hw_idx & 0x1fu;
        return static_cast<uint16_t>((data[idx >> 2] >> ((idx & 3u) * 16)) & 0xffffu);
    };
    auto getRvcBit = [](uint32_t rvc_map, uint8_t hw_idx) -> bool {
        return ((rvc_map >> (hw_idx & 0x1fu)) & 1u) != 0u;
    };

    uint8_t r0_start_off = static_cast<uint8_t>((from_icache.reqBits[0].startVAddr >> 1) & 0x1fu);
    uint8_t r1_start_off = static_cast<uint8_t>((from_icache.reqBits[1].startVAddr >> 1) & 0x1fu);
    uint8_t total_size   = from_icache.reqBits[0].size +
                           (from_icache.reqBits[1].valid ? from_icache.reqBits[1].size : 0u);

    std::array<uint16_t, 32> s0_data_hw{};
    uint32_t s0_rvc_map  = 0;
    uint32_t s0_range    = 0;
    uint32_t s0_blockSel = 0;

    for (uint8_t i = 0; i < 32; ++i) {
        bool from_r0 = (i < from_icache.reqBits[0].size);
        uint8_t idx0 = static_cast<uint8_t>((r0_start_off + i) & 0x3fu);
        uint8_t idx1 = static_cast<uint8_t>((r1_start_off + (i - from_icache.reqBits[0].size)) & 0x3fu);
        if (from_r0) {
            s0_data_hw[i] = getHalfWord(from_icache.reqBits[0].data, idx0);
            if (getRvcBit(from_icache.reqBits[0].maybeRvcMap, idx0)) s0_rvc_map |= (1u << i);
        } else if (from_icache.reqBits[1].valid) {
            s0_data_hw[i] = getHalfWord(from_icache.reqBits[1].data, idx1);
            if (getRvcBit(from_icache.reqBits[1].maybeRvcMap, idx1)) s0_rvc_map |= (1u << i);
        } else {
            s0_data_hw[i] = 0u;
        }
        if (i < total_size) s0_range |= (1u << i);
        if (from_icache.reqBits[1].valid && i >= from_icache.reqBits[0].size) s0_blockSel |= (1u << i);
    }

    uint8_t s0_total_end_pos = s0_fb[1].valid
        ? static_cast<uint8_t>((s0_fb[1].takenCfiOffsetBits + s0_fb[0].size) & 0x1fu)
        : (s0_fb[0].takenCfiOffsetBits & 0x1fu);

    // InstrBoundary calculation
    std::array<bool, 32> boundary{};
    for (uint8_t i = 0; i < 32; ++i) {
        if (i == 0) {
            boundary[0] = !s0_prevHalfRvi_q;
        } else {
            bool prev_rvc = ((s0_rvc_map >> (i - 1)) & 1u) != 0u;
            boundary[i] = !boundary[i - 1] || prev_rvc;
        }
    }

    std::array<RawInstr, 32> s0_raw_vec{};
    uint32_t s0_end_mask    = 0;
    uint32_t s0_raw_valid   = 0;
    uint32_t s0_first_range = 0;

    for (uint8_t i = 0; i < 32; ++i) {
        bool is_start  = boundary[i];
        bool maybe_rvc = ((s0_rvc_map >> i) & 1u) != 0u;
        bool in_range  = ((s0_range >> i) & 1u) != 0u;
        bool bsel      = ((s0_blockSel >> i) & 1u) != 0u;
        bool bsel_next = (i < 31u) ? (((s0_blockSel >> (i + 1)) & 1u) != 0u) : false;

        bool cross_blk_ft = (i < 31u) && s0_fb[1].valid && !s0_fb[0].takenCfiOffsetValid &&
                            (i == (s0_fb[0].takenCfiOffsetBits & 0x1fu)) && !bsel && bsel_next;
        bool fixed_bsel = bsel || (cross_blk_ft && !maybe_rvc);

        auto& ins = s0_raw_vec[i];
        ins.valid = ((i == 0) ? (s0_prevHalfRvi_q || is_start) : is_start) && in_range;
        ins.data  = (i == 31u)
            ? static_cast<uint32_t>(s0_data_hw[31])
            : (static_cast<uint32_t>(s0_data_hw[i]) | (static_cast<uint32_t>(s0_data_hw[i + 1]) << 16));
        ins.isRvc             = is_start && maybe_rvc;
        ins.blockSel          = fixed_bsel;
        ins.isPredTaken       = false;
        ins.invalidTaken      = false;
        ins.isPrevEndHalfRvi  = false;
        ins.isCrossBlockInstr = cross_blk_ft && !maybe_rvc;

        uint8_t start_off = fixed_bsel ? static_cast<uint8_t>((i - s0_fb[0].size) & 0x1fu) : i;
        ins.startOffset = start_off;
        ins.endOffset   = maybe_rvc ? start_off : static_cast<uint8_t>((start_off + 1u) & 0x1fu);

        if ((!is_start || (is_start && maybe_rvc)) && in_range) s0_end_mask |= (1u << i);
        if (ins.valid) s0_raw_valid |= (1u << i);
        if (!ins.blockSel) s0_first_range |= (1u << i);
    }

    uint8_t first_end_pos = s0_fb[0].takenCfiOffsetBits & 0x1fu;
    bool s0_first_end_half = (((s0_range >> first_end_pos) & 1u) != 0u) &&
                             boundary[first_end_pos] &&
                             (((s0_rvc_map >> first_end_pos) & 1u) == 0u);
    bool s0_total_end_half = (((s0_range >> s0_total_end_pos) & 1u) != 0u) &&
                             boundary[s0_total_end_pos] &&
                             (((s0_rvc_map >> s0_total_end_pos) & 1u) == 0u);

    uint8_t s0_instr_cnt = s0_meta[0].exception.hasException()
        ? 1u
        : static_cast<uint8_t>(std::popcount(s0_end_mask));

    s0_prevHalfRvi_d = s0_prevHalfRvi_q;
    if (backend_redirect_valid) {
        s0_prevHalfRvi_d = false;
    } else if (wb_redir_valid) {
        s0_prevHalfRvi_d = wb_redir_is_half;
    } else if (uc_redir_valid) {
        s0_prevHalfRvi_d = uc_redir_is_half;
    } else if (s0_fire && !s0_meta[0].isUncache()) {
        s0_prevHalfRvi_d = s0_total_end_half;
    }

    // Update S1 ValidHold & S0->S1 registers
    s1_valid_d = s1_valid_q;
    if (s1_fire) s1_valid_d = false;
    if (s0_fire && !s0_flush) s1_valid_d = true;
    if (s1_flush) s1_valid_d = false;

    if (s0_fire) {
        s1_fb_d            = s0_fb;
        s1_totalEndPos_d   = s0_total_end_pos;
        s1_instrEndMask_d  = s0_end_mask;
        s1_compactIn_d     = s0_raw_vec;
        s1_specInstrCnt_d  = s0_instr_cnt;
        s1_firstRange_d    = s0_first_range;
        s1_totalRawValid_d = s0_raw_valid;
        s1_firstEndHalf_d  = s0_first_end_half;
        s1_totalEndHalf_d  = s0_total_end_half;
        s1_prevHalfRvi_d   = s0_prevHalfRvi_q;
        s1_instrData_d     = s0_data_hw;
        s1_metaIn_d        = s0_meta;
        s1_perf_d          = from_icache.perf;
    } else {
        s1_fb_d            = s1_fb_q;
        s1_totalEndPos_d   = s1_totalEndPos_q;
        s1_instrEndMask_d  = s1_instrEndMask_q;
        s1_compactIn_d     = s1_compactIn_q;
        s1_specInstrCnt_d  = s1_specInstrCnt_q;
        s1_firstRange_d    = s1_firstRange_q;
        s1_totalRawValid_d = s1_totalRawValid_q;
        s1_firstEndHalf_d  = s1_firstEndHalf_q;
        s1_totalEndHalf_d  = s1_totalEndHalf_q;
        s1_prevHalfRvi_d   = s1_prevHalfRvi_q;
        s1_instrData_d     = s1_instrData_q;
        s1_metaIn_d        = s1_metaIn_q;
        s1_perf_d          = s1_perf_q;
    }
}

void IFU::posedge() {
    if (in_reset.read()) return;

    current_pc.posedge();
    redirect_valid = false;
    fetch_stage2 = fetch_stage1;
    fetch_stage1.pc = current_pc.read();
    fetch_stage1.valid = true;

    // Commit InstrUncache & IfuUncacheUnit
    uc_state_q       = uc_state_d;
    uc_needFlush_q   = uc_needFlush_d;
    uc_req_addr_q    = uc_req_addr_d;
    uc_req_mm_q      = uc_req_mm_d;
    uc_req_nc_q      = uc_req_nc_d;
    uc_resending_q   = uc_resending_d;
    uc_respData_q    = uc_respData_d;
    uc_respCorrupt_q = uc_respCorrupt_d;
    uc_respDenied_q  = uc_respDenied_d;

    uu_state_q      = uu_state_d;
    uu_data_q       = uu_data_d;
    uu_excp_q       = uu_excp_d;
    uu_needResend_q = uu_needResend_d;
    uu_finish_q     = uu_finish_d;
    uu_paddr_q      = uu_paddr_d;
    uu_isMmio_q     = uu_isMmio_d;
    uu_pbmt_q       = uu_pbmt_d;

    trig_q = trig_d;

    // Commit S0/S1
    s0_prevHalfRvi_q  = s0_prevHalfRvi_d;
    s1_valid_q        = s1_valid_d;
    s1_fb_q           = s1_fb_d;
    s1_totalEndPos_q  = s1_totalEndPos_d;
    s1_instrEndMask_q = s1_instrEndMask_d;
    s1_compactIn_q    = s1_compactIn_d;
    s1_specInstrCnt_q = s1_specInstrCnt_d;
    s1_firstRange_q   = s1_firstRange_d;
    s1_totalRawValid_q = s1_totalRawValid_d;
    s1_firstEndHalf_q = s1_firstEndHalf_d;
    s1_totalEndHalf_q = s1_totalEndHalf_d;
    s1_prevEnqPtr_q   = s1_prevEnqPtr_d;
    s1_prevHalfRvi_q  = s1_prevHalfRvi_d;
    s1_prevHalfData_q = s1_prevHalfData_d;
    s1_prevHalfPc_q   = s1_prevHalfPc_d;
    s1_instrData_q    = s1_instrData_d;
    s1_metaIn_q       = s1_metaIn_d;
    s1_perf_q         = s1_perf_d;

    // Commit S2
    s2_valid_q            = s2_valid_d;
    s2_firstValid_q       = s2_firstValid_d;
    s2_secondValid_q      = s2_secondValid_d;
    s2_fb_q               = s2_fb_d;
    s2_prevEnqPtr_q       = s2_prevEnqPtr_d;
    s2_prevHalfRvi_q      = s2_prevHalfRvi_d;
    s2_prevHalfPc_q       = s2_prevHalfPc_d;
    s2_prevHalfData_q     = s2_prevHalfData_d;
    s2_firstEndHalf_q     = s2_firstEndHalf_d;
    s2_firstEndHalfPc_q   = s2_firstEndHalfPc_d;
    s2_firstEndHalfData_q = s2_firstEndHalfData_d;
    s2_totalEndHalf_q     = s2_totalEndHalf_d;
    s2_totalEndHalfPc_q   = s2_totalEndHalfPc_d;
    s2_totalEndHalfData_q = s2_totalEndHalfData_d;
    s2_instrCount_q       = s2_instrCount_d;
    s2_alignedValid_q     = s2_alignedValid_d;
    s2_meta_q             = s2_meta_d;
    s2_alignedInstr_q     = s2_alignedInstr_d;
    s2_alignedPc_q        = s2_alignedPc_d;
    s2_alignedFoldPc_q    = s2_alignedFoldPc_d;
    s2_reqIsUncache_q     = s2_reqIsUncache_d;
    s2_useUncacheFetch_q  = s2_useUncacheFetch_d;
    s2_perf_q             = s2_perf_d;

    uncacheBusy_q  = uncacheBusy_d;
    uncachePc_q    = uncachePc_d;
    isFirstInstr_q = isFirstInstr_d;

    // Commit WB & PredChecker S2
    s1_fire_no_flush_next_q = s1_fire_no_flush_next_d;
    wb_valid_q              = wb_valid_d;
    wb_firstValid_q         = wb_firstValid_d;
    wb_secondValid_q        = wb_secondValid_d;
    wb_fb_q                 = wb_fb_d;
    wb_prevEnqPtr_q         = wb_prevEnqPtr_d;
    wb_instrCount_q         = wb_instrCount_d;
    wb_firstEndHalf_q       = wb_firstEndHalf_d;
    wb_firstEndHalfPc_q     = wb_firstEndHalfPc_d;
    wb_firstEndHalfData_q   = wb_firstEndHalfData_d;
    wb_totalEndHalf_q       = wb_totalEndHalf_d;
    wb_totalEndHalfPc_q     = wb_totalEndHalfPc_d;
    wb_totalEndHalfData_q   = wb_totalEndHalfData_d;

    pc_wbValid_q      = pc_wbValid_d;
    pc_misValid_q     = pc_misValid_d;
    pc_misIdx_q       = pc_misIdx_d;
    pc_isRvc_q        = pc_isRvc_d;
    pc_attr_q         = pc_attr_d;
    pc_invalidTaken_q = pc_invalidTaken_d;
    pc_selectBlock_q  = pc_selectBlock_d;
    pc_jumpTarget_q   = pc_jumpTarget_d;
    pc_seqTarget_q    = pc_seqTarget_d;
    pc_fixedIsJump_q  = pc_fixedIsJump_d;
    pc_endOffset_q    = pc_endOffset_d;
    pc_finalPc_q      = pc_finalPc_d;
    pc_fixedTaken_q   = pc_fixedTaken_d;

    td_stages_q = td_stages_d;
}

} // namespace gem5::kmhv3
