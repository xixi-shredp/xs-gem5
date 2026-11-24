#include "cpu/kmhv3/backend/backend.hh"

namespace gem5::kmhv3 {

Backend::Backend()
    : in_reset(true),
      iq_ready(false),
      exu_valid(false),
      int_region(std::make_unique<IntRegion>()),
      fp_region(std::make_unique<FpRegion>()),
      vec_region(std::make_unique<VecRegion>()),
      wb_fu_busy_table(std::make_unique<WbFuBusyTable>()) {
    reset(true);
}

Backend::~Backend() = default;

void Backend::reset(bool rst) {
    in_reset = rst;
    int_region->reset(rst);
    fp_region->reset(rst);
    vec_region->reset(rst);
    wb_fu_busy_table->reset(rst);

    if (rst) {
        iq_ready = false;
        exu_valid = false;
        clintTimeValid_reg.reset();
        clintTimeBits_reg.reset();
        extIntr_reg.reset();
        l2FlushDone_reg.reset();
        instrAddrSv39_reg.reset();
        instrAddrSv48_reg.reset();
        vsetvlVType_reg.reset();
    } else {
        evalComb();
    }
}

void Backend::evalComb() {
    auto* dp  = int_region->getDataPath();
    auto* csr = int_region->getCsr();
    auto* fen = int_region->getFenceFu();

    // ------------------------------------------------------------------------
    // 1. Feed top-level Hart / Flush / Cancel / CSR / Fence / MemBlock inputs
    // ------------------------------------------------------------------------
    int_region->io_hartId = io.hartId;
    int_region->io_flush  = io_flush;
    fp_region->io_flush   = io_flush;
    vec_region->io_flush  = io_flush;

    int_region->io_toIssueBlock_flush = io.toIssueBlock_flush;
    int_region->io_toDataPath_flush   = io.toDataPath_flush;
    int_region->io_toExuBlock_flush   = io.toExuBlock_flush;

    fp_region->io_toIssueBlock_flush  = io.toIssueBlock_flush;
    fp_region->io_toExuBlock_flush    = io.toExuBlock_flush;

    vec_region->io_toIssueBlock_flush = io.toIssueBlock_flush;
    vec_region->io_toExuBlock_flush   = io.toExuBlock_flush;

    int_region->io_ldCancel = io.ldCancel;
    fp_region->io_ldCancel  = io.ldCancel;
    vec_region->io_ldCancel = io.ldCancel;

    // 1-cycle registered Top -> CSR inputs (Backend.scala:422,460)
    csr->io_hartId    = io.hartId;
    csr->io_clintTime = {clintTimeValid_reg.read(), clintTimeBits_reg.read()};
    csr->io_extIntr   = extIntr_reg.read();
    csr->io_robException = io.robException;
    BackendRobCommitCsrIn effCommit = io.robCommit;
    if (effCommit.vtype.valid && effCommit.hasVsetvl) {
        uint64_t vt = vsetvlVType_reg.read();
        effCommit.vtype.bits = (vt & (1ULL << 63)) | (vt & 0xFFULL);
    }
    csr->io_robCommit = effCommit;
    csr->io_vpuVl = io.hasDiffVlRat
        ? Valid<uint64_t>{true, static_cast<uint64_t>(vec_region->readVlPreg(io.diffVlRat_0 & 0x1Fu))}
        : Valid<uint64_t>{false, 0ULL};
    csr->io_memExceptionVAddr = io.memExceptionVAddr;
    csr->io_memExceptionGPAddr = io.memExceptionGPAddr;
    csr->io_memExceptionIsForVSnonLeafPTE = io.memExceptionIsForVSnonLeafPTE;

    clintTimeValid_reg.write(io.clintTime.valid);
    clintTimeBits_reg.update(io.clintTime.bits, io.clintTime.valid);
    extIntr_reg.write(io.extIntr);
    l2FlushDone_reg.write(io.l2FlushDone);

    fen->io_sbIsEmpty = io.sbIsEmpty;

    // 38-Channel Dispatch -> Regions
    int_region->io_useDispatchPorts      = io.useDispatchPorts;
    int_region->io_requireMemFeedback    = io.memConnected;
    int_region->io_useExternalLoadWakeup = io.memConnected;
    int_region->io_fromDispatch_valid    = io.fromDispatchInt_valid;
    int_region->io_fromDispatch_bits     = io.fromDispatchInt_bits;

    fp_region->io_useDispatchPorts   = io.useDispatchPorts;
    fp_region->io_fromDispatch_valid = io.fromDispatchFp_valid;
    fp_region->io_fromDispatch_bits  = io.fromDispatchFp_bits;

    vec_region->io_useDispatchPorts   = io.useDispatchPorts;
    vec_region->io_requireMemFeedback = io.memConnected;
    vec_region->io_fromDispatch_valid = io.fromDispatchVf_valid;
    vec_region->io_fromDispatch_bits  = io.fromDispatchVf_bits;
    vec_region->io_lqDeqPtr           = io.lqDeqPtr;
    vec_region->io_sqDeqPtr_value     = io.sqDeqPtr_value;
    vec_region->io_diffVlRat_0        = io.diffVlRat_0;

    // MemBlock -> Regions (ready, writebacks, fast load wakeups, STA/STD/VSTU feedback)
    for (size_t m = 0; m < 7; ++m) {
        int_region->io_toMemIssue[m].ready = io.toMemExu[m].ready;
        int_region->io_toMemExuReady[m]    = io.toMemExu[m].ready;
    }
    for (size_t m = 0; m < 2; ++m) {
        vec_region->io_toMemVecExuReady[m] = io.toMemVecExu[m].ready;
    }
    int_region->io_fromMemLduWb      = io.fromMemLduWb;
    int_region->io_fromMemStaWb      = io.fromMemStaWb;
    int_region->io_fromMemStdWb      = io.fromMemStdWb;
    int_region->io_fromMemLoadWakeup = io.memWakeup;
    int_region->io_staFeedback       = io.staIqFeedback;
    int_region->io_stdFeedback       = io.stdIqFeedback;
    vec_region->io_vstuIqFeedback    = io.vstuIqFeedback;
    vec_region->io_fromMemVecWbFull  = io.fromMemVecWbFull;
    vec_region->io_fromVecMemWb      = io.fromMemVecWb;

    // CtrlBlock pcTargetMem -> DataPath
    dp->io_fromPcTargetMem.toDataPathPC       = io.pcTargetMem.toDataPathPC;
    dp->io_fromPcTargetMem.toDataPathTargetPC = io.pcTargetMem.toDataPathTargetPC;

    // ------------------------------------------------------------------------
    // 2. Evaluate FpRegion, VecRegion, IntRegion, & WbFuBusyTable
    //    (Cross-region registered paths break all combinational loops cleanly)
    // ------------------------------------------------------------------------
    fp_region->io_frm = csr->getFrm();
    vec_region->io_frm = csr->getFrm();
    vec_region->io_vxrm = csr->getVxrm();
    vec_region->io_vstart = csr->getVstart();

    // Wire shared-port WbFuBusyTable (WbFuBusyTable.scala):
    //   FpWB(0): ALU2 (iqs_alu_bju[2]) <-> FEX0 (iqs_fp[0])
    //   IntWB(3): ALU3 (iqs_alu_exu[0]) <-> FEX0 (iqs_fp[0])
    int_region->getAluBjuIQ(2)->presentDeqOutputs();
    int_region->getAluExuIQ(0)->presentDeqOutputs();
    fp_region->getFpIQ(0)->presentDeqOutputs();
    int_region->getAluBjuIQ(2)->io_fpWbBusyIn[0]  = fp_region->getFpIQ(0)->io_fpWbBusyOut[0];
    fp_region->getFpIQ(0)->io_fpWbBusyIn[0]       = int_region->getAluBjuIQ(2)->io_fpWbBusyOut[0];
    int_region->getAluExuIQ(0)->io_intWbBusyIn[0] = fp_region->getFpIQ(0)->io_intWbBusyOut[0];
    fp_region->getFpIQ(0)->io_intWbBusyIn[0]      = int_region->getAluExuIQ(0)->io_intWbBusyOut[0];

    // Pre-evaluate IntRegion ALU2 I2F combinational wakeup (E0) & data (E3) + STD/LDU registered outputs for FpRegion
    int_region->preEvalI2F();
    int_region->getStdIQ(0)->presentDeqOutputs();
    int_region->getStdIQ(1)->presentDeqOutputs();
    for (size_t m = 0; m < 3; ++m) {
        auto* liq = int_region->getLduIQ(m);
        liq->io_useExternalLoadWakeup = io.memConnected;
        liq->io_ldCancel = io.ldCancel;
        liq->presentWakeupOutputs();
    }

    // Feed STD0/1 FP psrc addresses from registered IQ deqOg1Payload into FpPregFile ports 12 & 13
    fp_region->io_stdFpRaddr[0]   = int_region->getStdIQ(0)->io_deqOg1Payload[0].psrc[0];
    fp_region->io_stdFpRaddr[1]   = int_region->getStdIQ(1)->io_deqOg1Payload[0].psrc[0];
    fp_region->io_fromI2FWb       = int_region->io_toFpI2FWb;
    fp_region->io_fromI2FWakeup   = int_region->io_toFpI2FWakeup;
    fp_region->io_fromIntF2IReady = int_region->io_toFpF2IReady;

    // Route LDU FP writebacks & wakeups into FpRegion before FpRegion::evalComb()
    for (size_t m = 0; m < 3; ++m) {
        Valid<ExuOutputBundle> fpl{};
        if (io.fromMemLduWb[m].valid && io.fromMemLduWb[m].fpWen) {
            fpl.valid = true;
            fpl.bits.uop.robIdx = io.fromMemLduWb[m].robIdx;
            fpl.bits.uop.pdest  = io.fromMemLduWb[m].pdest;
            fpl.bits.uop.fpWen  = true;
            fpl.bits.data = (io.fromMemLduWb[m].fpData != 0 || !io.fromMemLduWb[m].rfWen)
                ? io.fromMemLduWb[m].fpData
                : io.fromMemLduWb[m].data;
        }
        fp_region->io_fromLduFpWb[m]   = fpl;
        fp_region->io_wakeupFromLdu[m] = int_region->getLduIQ(m)->io_wakeupToIQ[0];
    }

    vec_region->preEvalCrossWb();

    {
        const auto& alu2Deq = int_region->getAluBjuIQ(2)->io_deqIssue[0];
        const auto& alu3Deq = int_region->getAluExuIQ(0)->io_deqIssue[0];
        const auto& fex0Deq = fp_region->getFpIQ(0)->io_deqIssue[0];
        fp_region->io_fpIQ0DpReady = dp->evalFp0WbNotBlock(
            alu2Deq.valid && alu2Deq.fpWen,
            alu3Deq.valid && alu3Deq.rfWen,
            fex0Deq.valid && fex0Deq.rfWen,
            fex0Deq.valid && fex0Deq.fpWen,
            fex0Deq.valid && fex0Deq.v0Wen);
    }
    fp_region->io_fromVfFpWb = vec_region->io_toFpWb;
    fp_region->evalComb();

    dp->io_fpRfRdataIn_12           = fp_region->io_stdFpRdata[0];
    dp->io_fpRfRdataIn_13           = fp_region->io_stdFpRdata[1];
    dp->io_fromFpIQ                 = fp_region->io_fpIQOut;
    int_region->io_fromF2IWb        = fp_region->io_toIntF2IWb;
    int_region->io_wakeupFromF2I    = fp_region->io_toIntF2IWakeup;
    int_region->io_wakeupFromFp     = fp_region->io_wakeUpToDispatch;
    int_region->io_fromFpExuBypass  = fp_region->io_fpExuBypassOut;
    int_region->io_fromVfToIntWb    = vec_region->io_toIntWb;

    int_region->evalComb();

    vec_region->io_fromIntVlWb      = int_region->io_toVecVlWb;
    vec_region->io_fromIntI2VWb     = int_region->io_toVecI2VWb;
    vec_region->io_fromFpF2VWb      = fp_region->io_toVecF2VWb;
    vec_region->io_vlFromIntIsZero  = int_region->io_vlIsZero;
    vec_region->io_vlFromIntIsVlmax = int_region->io_vlIsVlmax;
    vec_region->evalComb();

    wb_fu_busy_table->evalComb();

    // ------------------------------------------------------------------------
    // 3. Publish all Top-Level Backend Outputs (CtrlBlock, MemBlock, Frontend)
    // ------------------------------------------------------------------------
    io.fromDispatchInt_ready = int_region->io_fromDispatch_ready;
    io.fromDispatchFp_ready  = fp_region->io_fromDispatch_ready;
    io.fromDispatchVf_ready  = vec_region->io_fromDispatch_ready;

    for (size_t i = 0; i < 14; ++i) io.IQValidNumVec[i]      = int_region->io_IQValidNumVec[i];
    for (size_t i = 0; i < 4; ++i)  io.IQValidNumVec[14 + i] = fp_region->io_IQValidNumVec[i];
    for (size_t i = 0; i < 4; ++i)  io.IQValidNumVec[18 + i] = vec_region->io_IQValidNumVec[i];

    io.wakeUpToDispatchInt = int_region->io_wakeUpToDispatch;
    io.wakeUpToDispatchFp  = fp_region->io_wakeUpToDispatch;
    io.og0Cancel           = int_region->io_og0CancelToDispatch;

    for (size_t p = 0; p < 9; ++p) {
        io.wbPregsInt[p] = {int_region->io_toIntPreg[p].wen, int_region->io_toIntPreg[p].pdest};
    }
    for (size_t p = 0; p < 8; ++p) {
        io.wbPregsFp[p] = {fp_region->io_toFpPreg[p].wen, fp_region->io_toFpPreg[p].addr};
    }
    for (size_t p = 0; p < 6; ++p) {
        io.wbPregsVec[p] = {vec_region->io_toVfPreg[p].wen, vec_region->io_toVfPreg[p].addr};
    }
    for (size_t p = 0; p < 4; ++p) {
        io.wbPregsV0[p] = {vec_region->io_toV0Preg[p].wen, vec_region->io_toV0Preg[p].addr};
        io.wbPregsVl[p] = {vec_region->io_toVlPreg[p].wen, vec_region->io_toVlPreg[p].addr};
    }

    io.vlFromIntIsZero  = int_region->io_vlIsZero;
    io.vlFromIntIsVlmax = int_region->io_vlIsVlmax;
    io.vlFromVfIsZero   = vec_region->io_vlIsZero;
    io.vlFromVfIsVlmax  = vec_region->io_vlIsVlmax;

    // pcTargetMem & storePcRead
    io.pcTargetMem.fromDataPathValid      = dp->io_fromPcTargetMem.fromDataPathValid;
    io.pcTargetMem.fromDataPathFtqPtr     = dp->io_fromPcTargetMem.fromDataPathFtqPtr;
    io.pcTargetMem.fromDataPathFtqPtrFull = dp->io_fromPcTargetMem.fromDataPathFtqPtrFull;
    io.pcTargetMem.fromDataPathFtqOffset  = dp->io_fromPcTargetMem.fromDataPathFtqOffset;
    io.storePcReadReq    = int_region->io_storePcReadReq;
    io.storePcReadOffset = int_region->io_storePcReadOffset;
    io.toMemStorePc      = io.storePcReadData;

    // 24-Channel WbDataPath -> CtrlBlock ROB
    for (size_t i = 0; i < 16; ++i) io.wbToCtrl[i]      = int_region->io_wbToCtrlFull[i];
    for (size_t i = 0; i < 4; ++i)  io.wbToCtrl[16 + i] = fp_region->io_wbToCtrlFull[i];
    for (size_t i = 0; i < 4; ++i)  io.wbToCtrl[20 + i] = vec_region->io_wbToCtrlFull[i];

    io.delayedOldestExuRedirect = int_region->io_delayedOldestExuRedirect;
    io.bjuResolve               = int_region->io_bjuResolve;

    // MemBlock Issue & LRQ Wakeup
    io.toMemExu          = int_region->io_toMemIssue;
    io.toMemVecExu       = vec_region->io_toMemVecExu;
    io.wakeupToLRQ       = int_region->io_wakeupToLRQ;
    io.wakeupToLRQCancel = int_region->io_wakeupToLRQCancel;
    io.diffVl            = vec_region->io_diffVl;

    // CSR & Fence Outputs
    io.customCtrl   = csr->io_customCtrl;
    io.tlbCsr       = csr->io_tlbCsr;
    io.csrToDecode  = csr->io_csrToDecode;
    io.sfence       = fen->io_backendSfence;
    io.fencei       = fen->io_fencei;
    io.flushSb      = fen->io_flushSb;
    io.intrBitSet   = csr->io_intrBitSet;
    io.wfiEvent     = csr->io_wfiEvent;
    io.trapTargetPc        = csr->io_trapTargetPc;
    io.trapTargetRaiseIPF  = csr->io_trapTargetRaiseIPF;
    io.trapTargetRaiseIAF  = csr->io_trapTargetRaiseIAF;
    io.trapTargetRaiseIGPF = csr->io_trapTargetRaiseIGPF;
    io.vstart       = static_cast<uint8_t>(csr->getVstart() & 0x7Fu);

    // 1-cycle registered instrAddrTransType & vsetvlVType (Backend.scala:204,436)
    io.instrAddrTransType_sv39 = instrAddrSv39_reg.read();
    io.instrAddrTransType_sv48 = instrAddrSv48_reg.read();
    bool imodeSubM = (csr->io_tlbCsr.priv_imode < 3u);
    uint8_t effMode = csr->io_tlbCsr.priv_virt ? csr->io_tlbCsr.vsatp_mode : csr->io_tlbCsr.satp_mode;
    instrAddrSv39_reg.write(imodeSubM && effMode == 8u);
    instrAddrSv48_reg.write(imodeSubM && effMode == 9u);

    io.vsetvlVType = vsetvlVType_reg.read();
    bool anyVset = int_region->io_vsetVType.valid || vec_region->io_vsetVType.valid;
    uint64_t nextVsetVType = int_region->io_vsetVType.valid
        ? int_region->io_vsetVType.bits
        : vec_region->io_vsetVType.bits;
    vsetvlVType_reg.update(nextVsetVType, anyVset);

    if (in_reset) {
        iq_ready = false;
        exu_valid = false;
        return;
    }

    iq_ready = int_region->isReady();
    exu_valid = false;
    for (const auto& wb : io.wbToCtrl) {
        if (wb.valid) {
            exu_valid = true;
            break;
        }
    }
}

void Backend::posedge() {
    int_region->posedge();
    fp_region->posedge();
    vec_region->posedge();
    wb_fu_busy_table->posedge();

    if (in_reset) {
        clintTimeValid_reg.reset();
        clintTimeBits_reg.reset();
        extIntr_reg.reset();
        l2FlushDone_reg.reset();
        instrAddrSv39_reg.reset();
        instrAddrSv48_reg.reset();
        vsetvlVType_reg.reset();
    } else {
        clintTimeValid_reg.posedge();
        clintTimeBits_reg.posedge();
        extIntr_reg.posedge();
        l2FlushDone_reg.posedge();
        instrAddrSv39_reg.posedge();
        instrAddrSv48_reg.posedge();
        vsetvlVType_reg.posedge();
    }
}

} // namespace gem5::kmhv3
