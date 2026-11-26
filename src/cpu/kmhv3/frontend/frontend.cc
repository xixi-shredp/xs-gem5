#include "cpu/kmhv3/frontend/frontend.hh"

namespace gem5::kmhv3 {

Frontend::Frontend(uint64_t reset_vec)
    : pc(reset_vec),
      in_reset(true),
      ptw_ready(false),
      icache_ctrl_ready(false),
      redirect_pending(false),
      ifu(std::make_unique<IFU>(reset_vec)),
      bpu(std::make_unique<BPU>()),
      ftq(std::make_unique<FTQ>()),
      ibuffer(std::make_unique<IBuffer>()),
      icache(std::make_unique<ICache>()),
      itlb(std::make_unique<ITLB>()) {
    io.reset_vector_addr = (reset_vec >> 1) & maskBits(47);
    reset(true);
}

Frontend::~Frontend() = default;

void Frontend::reset(bool rst) {
    in_reset = rst;
    io.resetInFrontend = rst;

    ifu->reset(rst);
    bpu->reset(rst);
    ftq->reset(rst);
    ibuffer->reset(rst);
    icache->reset(rst);
    itlb->reset(rst);

    if (rst) {
        pc = (io.reset_vector_addr << 1);
        ptw_ready = false;
        icache_ctrl_ready = false;
        redirect_pending = false;

        needFlush_q = needFlush_d = false;
        tlbCsrDelay.reset();
        csrCtrlDelay.reset();
        sfenceDelay.reset();
        wfiReqDelay.reset(false);
        wfiSafeDelay.reset(false);

        csrPfEnable_q = csrPfEnable_d = false;
        fencei_q = fencei_d = false;
        errReg1_valid_q = errReg1_valid_d = false;
        errReg1_bits_q = errReg1_bits_d = 0;
        errReg2_valid_q = errReg2_valid_d = false;
        errReg2_bits_q = errReg2_bits_d = 0;
    }
    evalComb();
}

void Frontend::redirect(uint64_t target) {
    pc = target;
    redirect_pending = true;
    ifu->redirect(target);
    evalComb();
}

void Frontend::evalComb() {
    io.resetInFrontend = in_reset;

    // -------------------------------------------------------------------------
    // 0. Unpack & Evaluate FrontendInlinedImp Top-Level DelayN / RegNext Glue
    // -------------------------------------------------------------------------
    needFlush_d = io.toFtq_redirect_valid;

    TlbCsrState rawTlbCsr{};
    rawTlbCsr.satp_mode         = io.tlbCsr_satp_mode;
    rawTlbCsr.satp_asid         = io.tlbCsr_satp_asid;
    rawTlbCsr.satp_ppn          = io.tlbCsr_satp_ppn;
    rawTlbCsr.satp_changed      = io.tlbCsr_satp_changed;
    rawTlbCsr.vsatp_mode        = io.tlbCsr_vsatp_mode;
    rawTlbCsr.vsatp_asid        = io.tlbCsr_vsatp_asid;
    rawTlbCsr.vsatp_ppn         = io.tlbCsr_vsatp_ppn;
    rawTlbCsr.vsatp_changed     = io.tlbCsr_vsatp_changed;
    rawTlbCsr.hgatp_mode        = io.tlbCsr_hgatp_mode;
    rawTlbCsr.hgatp_vmid        = io.tlbCsr_hgatp_vmid;
    rawTlbCsr.hgatp_ppn         = io.tlbCsr_hgatp_ppn;
    rawTlbCsr.hgatp_changed     = io.tlbCsr_hgatp_changed;
    rawTlbCsr.mbmc_BME          = io.tlbCsr_mbmc_BME;
    rawTlbCsr.mbmc_CMODE        = io.tlbCsr_mbmc_CMODE;
    rawTlbCsr.mbmc_BCLEAR       = io.tlbCsr_mbmc_BCLEAR;
    rawTlbCsr.mbmc_BMA          = io.tlbCsr_mbmc_BMA;
    rawTlbCsr.priv_mxr          = io.tlbCsr_priv_mxr;
    rawTlbCsr.priv_sum          = io.tlbCsr_priv_sum;
    rawTlbCsr.priv_vmxr         = io.tlbCsr_priv_vmxr;
    rawTlbCsr.priv_vsum         = io.tlbCsr_priv_vsum;
    rawTlbCsr.priv_virt         = io.tlbCsr_priv_virt;
    rawTlbCsr.priv_virt_changed = io.tlbCsr_priv_virt_changed;
    rawTlbCsr.priv_spvp         = io.tlbCsr_priv_spvp;
    rawTlbCsr.priv_imode        = io.tlbCsr_priv_imode;
    rawTlbCsr.priv_dmode        = io.tlbCsr_priv_dmode;
    rawTlbCsr.priv_debug        = io.tlbCsr_priv_debug;
    rawTlbCsr.mPBMTE            = io.tlbCsr_mPBMTE;
    rawTlbCsr.hPBMTE            = io.tlbCsr_hPBMTE;
    rawTlbCsr.pmm_mseccfg       = io.tlbCsr_pmm_mseccfg;
    rawTlbCsr.pmm_menvcfg       = io.tlbCsr_pmm_menvcfg;
    rawTlbCsr.pmm_henvcfg       = io.tlbCsr_pmm_henvcfg;
    rawTlbCsr.pmm_hstatus       = io.tlbCsr_pmm_hstatus;
    rawTlbCsr.pmm_senvcfg       = io.tlbCsr_pmm_senvcfg;

    FrontendCsrCtrlState rawCsrCtrl{};
    rawCsrCtrl.l1I_pf_enable           = io.csrCtrl_l1I_pf_enable;
    rawCsrCtrl.bp_ctrl.ubtbEnable      = io.csrCtrl_ubtbEnable;
    rawCsrCtrl.bp_ctrl.abtbEnable      = io.csrCtrl_abtbEnable;
    rawCsrCtrl.bp_ctrl.mbtbEnable      = io.csrCtrl_mbtbEnable;
    rawCsrCtrl.bp_ctrl.tageEnable      = io.csrCtrl_tageEnable;
    rawCsrCtrl.bp_ctrl.scEnable        = io.csrCtrl_scEnable;
    rawCsrCtrl.bp_ctrl.ittageEnable    = io.csrCtrl_ittageEnable;
    rawCsrCtrl.distribute_csr_w_valid  = io.csrCtrl_distribute_csr_w_valid;
    rawCsrCtrl.distribute_csr_w_addr   = io.csrCtrl_distribute_csr_w_addr;
    rawCsrCtrl.distribute_csr_w_data   = io.csrCtrl_distribute_csr_w_data;
    rawCsrCtrl.fsIsOff                 = io.csrCtrl_fsIsOff;
    rawCsrCtrl.trig_upd_valid          = io.csrCtrl_trigger_tUpdate_valid;
    rawCsrCtrl.trig_upd_addr           = io.csrCtrl_trigger_tUpdate_addr;
    rawCsrCtrl.trig_upd_matchType      = io.csrCtrl_trigger_tUpdate_matchType;
    rawCsrCtrl.trig_upd_select         = io.csrCtrl_trigger_tUpdate_select;
    rawCsrCtrl.trig_upd_action         = io.csrCtrl_trigger_tUpdate_action;
    rawCsrCtrl.trig_upd_chain          = io.csrCtrl_trigger_tUpdate_chain;
    rawCsrCtrl.trig_upd_tdata2         = io.csrCtrl_trigger_tUpdate_tdata2;
    rawCsrCtrl.trig_enable_vec         = io.csrCtrl_trigger_tEnableVec;
    rawCsrCtrl.trig_debug_mode         = io.csrCtrl_trigger_debugMode;
    rawCsrCtrl.trig_can_raise_bp       = io.csrCtrl_trigger_triggerCanRaiseBpExp;

    SfenceState rawSfence{};
    rawSfence.valid     = io.sfence_valid;
    rawSfence.rs1       = io.sfence_rs1;
    rawSfence.rs2       = io.sfence_rs2;
    rawSfence.addr      = io.sfence_addr;
    rawSfence.id        = io.sfence_id;
    rawSfence.flushPipe = false;
    rawSfence.hv        = io.sfence_hv;
    rawSfence.hg        = io.sfence_hg;

    const TlbCsrState& dlyTlbCsr           = tlbCsrDelay.evalComb(rawTlbCsr);
    const FrontendCsrCtrlState& dlyCsrCtrl = csrCtrlDelay.evalComb(rawCsrCtrl);
    const SfenceState& dlySfence           = sfenceDelay.evalComb(rawSfence);
    bool dlyWfiReq                         = wfiReqDelay.evalComb(io.wfi_wfiReq);

    csrPfEnable_d = dlyCsrCtrl.l1I_pf_enable;
    fencei_d      = io.fencei;

    ItlbPtwRespBundle ptwResp{};
    ptwResp.s2xlate      = io.ptw_resp_s2xlate;
    ptwResp.s1_tag       = io.ptw_resp_s1_entry_tag;
    ptwResp.s1_asid      = io.ptw_resp_s1_entry_asid;
    ptwResp.s1_vmid      = io.ptw_resp_s1_entry_vmid;
    ptwResp.s1_n         = io.ptw_resp_s1_entry_n;
    ptwResp.s1_pbmt      = io.ptw_resp_s1_entry_pbmt;
    ptwResp.s1_perm_d    = io.ptw_resp_s1_entry_perm_d;
    ptwResp.s1_perm_a    = io.ptw_resp_s1_entry_perm_a;
    ptwResp.s1_perm_g    = io.ptw_resp_s1_entry_perm_g;
    ptwResp.s1_perm_u    = io.ptw_resp_s1_entry_perm_u;
    ptwResp.s1_perm_x    = io.ptw_resp_s1_entry_perm_x;
    ptwResp.s1_perm_w    = io.ptw_resp_s1_entry_perm_w;
    ptwResp.s1_perm_r    = io.ptw_resp_s1_entry_perm_r;
    ptwResp.s1_level     = io.ptw_resp_s1_entry_level;
    ptwResp.s1_v         = io.ptw_resp_s1_entry_v;
    ptwResp.s1_ppn       = io.ptw_resp_s1_entry_ppn;
    ptwResp.s1_addr_low  = io.ptw_resp_s1_addr_low;
    ptwResp.s1_ppn_low   = io.ptw_resp_s1_ppn_low;
    ptwResp.s1_valididx  = io.ptw_resp_s1_valididx;
    ptwResp.s1_pteidx    = io.ptw_resp_s1_pteidx;
    ptwResp.s1_pf        = io.ptw_resp_s1_pf;
    ptwResp.s1_af        = io.ptw_resp_s1_af;
    ptwResp.s2_tag       = io.ptw_resp_s2_entry_tag;
    ptwResp.s2_vmid      = io.ptw_resp_s2_entry_vmid;
    ptwResp.s2_n         = io.ptw_resp_s2_entry_n;
    ptwResp.s2_pbmt      = io.ptw_resp_s2_entry_pbmt;
    ptwResp.s2_perm_d    = io.ptw_resp_s2_entry_perm_d;
    ptwResp.s2_perm_a    = io.ptw_resp_s2_entry_perm_a;
    ptwResp.s2_perm_g    = io.ptw_resp_s2_entry_perm_g;
    ptwResp.s2_perm_u    = io.ptw_resp_s2_entry_perm_u;
    ptwResp.s2_perm_x    = io.ptw_resp_s2_entry_perm_x;
    ptwResp.s2_perm_w    = io.ptw_resp_s2_entry_perm_w;
    ptwResp.s2_perm_r    = io.ptw_resp_s2_entry_perm_r;
    ptwResp.s2_level     = io.ptw_resp_s2_entry_level;
    ptwResp.s2_ppn       = io.ptw_resp_s2_entry_ppn;
    ptwResp.s2_gpf       = io.ptw_resp_s2_gpf;
    ptwResp.s2_gaf       = io.ptw_resp_s2_gaf;

    // -------------------------------------------------------------------------
    // 1. Acyclic 14-Step Frontend Combinational DAG
    // -------------------------------------------------------------------------
    // Step 1: IBuffer registered outputs (cfVec, stallReason, in_ready, empty)
    ibuffer->evalOutputs(io);

    // Step 2: FTQ early backend redirect receiver
    ftq->evalEarlyRedirect(io);

    // Step 3: IFU early F3/WB redirect (depends on backendRedirect.valid, ibuf.in_ready, fsIsOff)
    ifu->evalEarlyWbRedirect(ftq->getBackendRedirectValid(),
                             ibuffer->getInReady(),
                             dlyCsrCtrl.fsIsOff);

    // Step 4: FTQ main redirect mux & FtqToBpu outputs
    ftq->evalMain(io, ifu->getWbRedirectValid(), ifu->getWbRedirectBits());

    // Step 5: BPU S0..S3 + T0 evaluation
    uint64_t resetVecByte = (io.reset_vector_addr & maskBits(47)) << 1;
    bpu->evalPipeline(resetVecByte,
                      dlyCsrCtrl.bp_ctrl,
                      ftq->getFromBpuPredReady(),
                      ftq->getToBpuPtr(),
                      ftq->getToBpuRedirectValid(),
                      ftq->getToBpuRedirectBits(),
                      ftq->getToBpuTrainValid(),
                      ftq->getToBpuTrainBits(),
                      ftq->getToBpuCommitValid(),
                      ftq->getToBpuCommitBits());

    // Step 6: FTQ fetch/prefetch requests, ResolveQueue, CommitQueue, toBackend
    ftq->evalRequests(io,
                      bpu->getPredValid(),
                      bpu->getPredBits(),
                      bpu->getMetaValid(),
                      bpu->getS3FtqPtr(),
                      bpu->getRedirectMeta(),
                      bpu->getResolveMeta(),
                      bpu->getCommitMeta(),
                      bpu->getTrainReady(),
                      bpu->getTopdown());

    // Step 7: ITLB PMP & S1 translation response + PTW outputs
    itlb->evalCsrAndPmp(dlyTlbCsr,
                        dlyCsrCtrl.distribute_csr_w_valid,
                        dlyCsrCtrl.distribute_csr_w_addr,
                        dlyCsrCtrl.distribute_csr_w_data);
    itlb->evalRespPhase(dlyTlbCsr, dlySfence, false,
                        io.ptw_req_0_ready, io.ptw_resp_valid, ptwResp);

    io.ptw_req_0_valid   = itlb->getPtwReqValid();
    io.ptw_req_0_vpn     = itlb->getPtwReqVpn();
    io.ptw_req_0_s2xlate = itlb->getPtwReqS2xlate();
    io.ptw_resp_ready    = itlb->getPtwRespReady();

    // Step 8: ICache Phase 1 (CtrlUnit, Meta/Data read resp, WayLookup, PrefetchPipe, MainPipe->toIfu)
    icache->evalPhase1(io,
                       *itlb,
                       dlyTlbCsr,
                       ftq->getRedirectValid(),
                       ftq->getBpuFlush(),
                       ftq->getToPrefetchValid(),
                       ftq->getToPrefetchBits(),
                       ftq->getToMainPipeValid(),
                       ftq->getToMainPipeBits(),
                       csrPfEnable_q,
                       fencei_q,
                       dlyWfiReq);

    // Step 9: ITLB S0 request acceptance & PTWFilter/PTWRepeaterNB next states
    itlb->evalReqPhase(icache->getItlbReq(),
                       dlyTlbCsr,
                       dlySfence,
                       icache->getItlbFlushPipe(),
                       io.ptw_req_0_ready,
                       io.ptw_resp_valid,
                       ptwResp);

    // Step 10: IFU full F0..F3 + InstrUncache evaluation
    ifu->evalFull(io,
                  icache->getToIfu(),
                  ftq->getBackendRedirectValid(),
                  ftq->getBpuFlush(),
                  ftq->getToIfuTopdown(),
                  ftq->getBackendRedirectTopdown(),
                  ibuffer->getInReady(),
                  ibuffer->getEmpty(),
                  dlyCsrCtrl.fsIsOff,
                  dlyCsrCtrl.trig_upd_valid,
                  dlyCsrCtrl.trig_upd_addr,
                  dlyCsrCtrl.trig_upd_matchType,
                  dlyCsrCtrl.trig_upd_select,
                  dlyCsrCtrl.trig_upd_action,
                  dlyCsrCtrl.trig_upd_chain,
                  dlyCsrCtrl.trig_upd_tdata2,
                  dlyCsrCtrl.trig_enable_vec,
                  dlyCsrCtrl.trig_debug_mode,
                  dlyCsrCtrl.trig_can_raise_bp,
                  dlyWfiReq);

    // Step 11: ICache Phase 2 (MainPipe S1/S0, MissUnit TileLink A/D, SRAM writes)
    icache->evalPhase2(io,
                       ifu->getFromICacheReady(),
                       ftq->getRedirectValid(),
                       ftq->getBpuFlush(),
                       ftq->getToPrefetchValid(),
                       ftq->getToPrefetchBits(),
                       ftq->getToMainPipeValid(),
                       ftq->getToMainPipeBits(),
                       fencei_q,
                       dlyWfiReq);

    // Step 12: FTQ pointer advancement finalize (pfPtr_d, fetchPtr_d)
    ftq->evalFinalize(icache->getToPrefetchReady(),
                      icache->getToMainPipeReady(),
                      icache->getRealTwoFetchValid());

    // Step 13: IBuffer enqueue from IFU + dequeue/bypass + VTypeGen + flush + TopDown
    ibuffer->evalEnqDeq(io,
                        ifu->getToIBufValid(),
                        ifu->getToIBufBits(),
                        needFlush_q,
                        ftq->getBackendRedirectTopdown());

    // Step 14: WFI safe & L1BusErrorUnitInfo outputs
    bool rawWfiSafe = dlyWfiReq && icache->getWfiSafe() && ifu->getUncacheWfiSafe();
    io.wfi_wfiSafe  = wfiSafeDelay.evalComb(rawWfiSafe);

    errReg1_valid_d = icache->getErrorValid();
    errReg1_bits_d  = icache->getErrorBits();
    errReg2_valid_d = errReg1_valid_q;
    errReg2_bits_d  = errReg1_valid_q ? errReg1_bits_q : 0ULL;

    io.error_ecc_valid = errReg2_valid_q;
    io.error_ecc_bits  = errReg2_bits_q;

    // Legacy status mirrors
    if (in_reset) {
        ptw_ready         = false;
        icache_ctrl_ready = false;
    } else {
        ptw_ready         = io.ptw_resp_ready;
        icache_ctrl_ready = io.icache_ctrl_a_ready;
    }
}

void Frontend::exposeMooreOutputs() {
    ibuffer->evalOutputs(io);
    static const ItlbPtwRespBundle kEmptyPtwResp{};
    itlb->evalRespPhase(tlbCsrDelay.read(), sfenceDelay.read(), false,
                        io.ptw_req_0_ready, io.ptw_resp_valid, kEmptyPtwResp);
    io.ptw_req_0_valid   = itlb->getPtwReqValid();
    io.ptw_req_0_vpn     = itlb->getPtwReqVpn();
    io.ptw_req_0_s2xlate = itlb->getPtwReqS2xlate();
    io.ptw_resp_ready    = itlb->getPtwRespReady();
    io.wfi_wfiSafe       = wfiSafeDelay.read();
    io.error_ecc_valid   = errReg2_valid_q;
    io.error_ecc_bits    = errReg2_bits_q;
    ptw_ready            = !in_reset && io.ptw_resp_ready;
}

void Frontend::posedge() {
    uint64_t resetVecByte = (io.reset_vector_addr & maskBits(47)) << 1;
    if (in_reset) {
        bpu->posedgeWithReset(true, resetVecByte);
        return;
    }

    needFlush_q = needFlush_d;
    tlbCsrDelay.posedge();
    csrCtrlDelay.posedge();
    sfenceDelay.posedge();
    wfiReqDelay.posedge();
    wfiSafeDelay.posedge();

    csrPfEnable_q   = csrPfEnable_d;
    fencei_q        = fencei_d;
    errReg1_valid_q = errReg1_valid_d;
    errReg1_bits_q  = errReg1_bits_d;
    errReg2_valid_q = errReg2_valid_d;
    errReg2_bits_q  = errReg2_bits_d;

    ifu->posedge();
    bpu->posedgeWithReset(false, resetVecByte);
    ftq->posedge();
    ibuffer->posedge();
    icache->posedge();
    itlb->posedge();

    if (redirect_pending) {
        redirect_pending = false;
    } else {
        pc += 32;
    }

    if (fast_core_mode) {
        exposeMooreOutputs();
    } else {
        evalComb();
    }
}

} // namespace gem5::kmhv3
