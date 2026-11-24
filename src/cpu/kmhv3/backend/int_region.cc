#include "cpu/kmhv3/backend/int_region.hh"

namespace gem5::kmhv3 {

IntRegion::IntRegion() {
    static constexpr uint64_t kAlu0Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Alu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Csr) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Fence);
    static constexpr uint64_t kAlu1Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Alu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Div);
    static constexpr uint64_t kAlu2Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Alu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::I2f) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Vsetiwi) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Vsetiwf) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::I2v);
    static constexpr uint64_t kBjuMask  = BackendFuTypeOH::mask(BackendFuTypeOH::Brh) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Jmp);
    static constexpr uint64_t kAlu3Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Alu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Bku);
    static constexpr uint64_t kAluMulMask = BackendFuTypeOH::mask(BackendFuTypeOH::Alu) |
                                            BackendFuTypeOH::mask(BackendFuTypeOH::Mul);
    static constexpr uint64_t kLduMask  = BackendFuTypeOH::mask(BackendFuTypeOH::Ldu);
    static constexpr uint64_t kStaMask  = BackendFuTypeOH::mask(BackendFuTypeOH::Stu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Mou);

    static constexpr FuBusyTable::LatEntry kBkuLat[] = {
        {BackendFuTypeOH::Alu, 0},
        {BackendFuTypeOH::Bku, 2}
    };
    static constexpr FuBusyTable::LatEntry kMulLat[] = {
        {BackendFuTypeOH::Alu, 0},
        {BackendFuTypeOH::Mul, 2}
    };
    static constexpr FuBusyTable::LatEntry kI2fLat[] = {
        {BackendFuTypeOH::Jmp, 0},
        {BackendFuTypeOH::Alu, 0},
        {BackendFuTypeOH::Vsetiwi, 0},
        {BackendFuTypeOH::Vsetiwf, 0},
        {BackendFuTypeOH::I2v, 3},
        {BackendFuTypeOH::I2f, 3}
    };

    for (size_t i = 0; i < 3; ++i) {
        iqs_alu_bju[i].setAluDeqNeedPickJump(true);
    }
    iqs_alu_bju[0].configurePort(0, kAlu0Mask, 0, true);
    iqs_alu_bju[0].configurePort(1, kBjuMask,  1, false);
    iqs_alu_bju[0].setExuWakeupBlocksDeq0(true);
    iqs_alu_bju[1].configurePort(0, kAlu1Mask, 2, true);
    iqs_alu_bju[1].configurePort(1, kBjuMask,  3, false);
    iqs_alu_bju[1].setExuWakeupBlocksDeq0(true);
    iqs_alu_bju[2].configurePort(0, kAlu2Mask, 4, true, kI2fLat, 6);
    iqs_alu_bju[2].configurePort(1, kBjuMask,  5, false);

    iqs_alu_exu[0].configurePort(0, kAlu3Mask,   6, true, kBkuLat, 2);
    iqs_alu_exu[1].configurePort(0, kAluMulMask, 7, true, kMulLat, 2);
    iqs_alu_exu[2].configurePort(0, kAluMulMask, 8, true, kMulLat, 2);

    for (size_t i = 0; i < 3; ++i) {
        iqs_ldu[i].configurePort(0, kLduMask, static_cast<uint8_t>(9 + i), true, nullptr, 0, true);
        iqs_ldu[i].setMemIQKind(LduIQ::MemIQKind::Ldu, false);
    }
    for (size_t i = 0; i < 2; ++i) {
        iqs_sta[i].configurePort(0, kStaMask, static_cast<uint8_t>(12 + i), false, nullptr, 0, true);
        iqs_sta[i].setMemIQKind(StaIQ::MemIQKind::Sta, false);
        iqs_std[i].configurePort(0, kStaMask, static_cast<uint8_t>(14 + i), false, nullptr, 0, true);
        iqs_std[i].setMemIQKind(StdIQ::MemIQKind::Std, false);
    }

    io_toMemExuReady.fill(true);
    for (auto& m : io_toMemIssue) m.ready = true;
    reset(true);
}

void IntRegion::reset(bool rst) {
    in_reset = rst;
    for (auto& iq : iqs_alu_bju) iq.reset(rst);
    for (auto& iq : iqs_alu_exu) iq.reset(rst);
    for (auto& iq : iqs_ldu)     iq.reset(rst);
    for (auto& iq : iqs_sta)     iq.reset(rst);
    for (auto& iq : iqs_std)     iq.reset(rst);

    rcTagTable.reset(rst);
    dataPath.reset(rst);
    bypassNet.reset(rst);
    csrMod.reset(rst);
    fenceFu.reset(rst);
    divFu.reset(rst);
    i2fFu.reset(rst);
    i2vFu.reset(rst);
    bkuFu.reset(rst);
    mulFus[0].reset(rst);
    mulFus[1].reset(rst);

    if (rst) {
        iq_ready = false;
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        for (auto& r : og1Extra_regs) r.reset();
        for (auto& p : pipeToALU) p.reset();
        for (auto& p : pipeToBJU) p.reset();
        for (auto& v : toMemValid_regs) v.reset();
        for (auto& b : toMemBits_regs)  b.reset();
        i2fCrossValid_reg.reset();
        i2fCrossBits_reg.reset();
        i2fWakeup_reg.reset();
        delayedOldestRedirValid_reg.reset();
        delayedOldestRedirBits_reg.reset();
        io_fromDispatch_ready.fill(false);
        for (auto& res : exu_results) res = ExuResult{};
    } else {
        evalComb();
    }
}

void IntRegion::preEvalI2F() {
    if (in_reset) {
        io_toFpI2FWb = {};
        io_toVecI2VWb = {};
        io_toFpI2FWakeup = {};
        return;
    }
    Valid<BackendRedirect> flushCopy{flushCopyValid_reg.read(), flushCopyBits_reg.read()};
    Valid<BackendRedirect> effExuFlush = io_toExuBlock_flush.valid ? io_toExuBlock_flush : flushCopy;
    Valid<RedirectBundle> exuFlushBundle{effExuFlush.valid, effExuFlush.bits.toRedirectBundle()};

    bool rawE0Valid = pipeToALU[2].valid();
    bool e0Valid = rawE0Valid;
    const auto& p = pipeToALU[2].bits();
    if (e0Valid && effExuFlush.valid && robNeedFlush(p.exu.robIdx, effExuFlush.bits)) {
        e0Valid = false;
    }
    bool isI2f = e0Valid && ((p.exu.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::I2f)) != 0);
    bool isI2v = rawE0Valid && ((p.exu.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::I2v)) != 0);

    ExuInputBundle eb{};
    eb.uop = p.uop;
    eb.uop.fuOpType  = p.exu.fuOpType;
    eb.uop.robIdx    = p.exu.robIdx;
    eb.uop.pdest     = p.exu.pdest;
    eb.uop.rfWen     = p.exu.rfWen;
    eb.uop.fpWen     = p.exu.fpWen;
    eb.uop.vecWen    = p.exu.vecWen;
    eb.uop.v0Wen     = p.exu.v0Wen;
    eb.uop.vlWen     = p.exu.vlWen;
    eb.uop.flushPipe = p.exu.flushPipe;
    eb.uop.ftqPtr    = p.exu.ftqIdx;
    eb.uop.ftqOffset = p.exu.ftqOffset;
    eb.uop.pd.isRVC  = p.exu.isRVC;
    eb.uop.imm       = p.exu.imm;
    eb.uop.fpu_wflags = p.hasDisp ? p.disp.fpu_wflags : p.exu.fpu_wflags;
    if (p.hasDisp && p.disp.debug_instr != 0) eb.uop.instr = p.disp.debug_instr;
    eb.src[0] = p.exu.src[0];
    eb.src[1] = p.exu.src[1];

    i2fFu.io_flush     = exuFlushBundle;
    i2fFu.io_in.valid  = isI2f;
    i2fFu.io_in.bits   = eb;
    i2fFu.io_fpuFmt    = p.hasDisp ? p.disp.fpu_fmt : p.exu.fpu_fmt;
    i2fFu.io_fpuRm     = p.hasDisp ? p.disp.fpu_rm  : p.exu.fpu_rm;
    i2fFu.io_fpuWflags = p.hasDisp ? p.disp.fpu_wflags : p.exu.fpu_wflags;
    i2fFu.io_csrFrm    = csrMod.getFrm();
    i2fFu.io_out.ready = true;
    i2fFu.evalComb();

    i2vFu.io_flush     = exuFlushBundle;
    i2vFu.io_in.valid  = isI2v;
    i2vFu.io_in.bits   = eb;
    i2vFu.io_out.ready = true;
    i2vFu.evalComb();

    // ExuBlock.sv:2537-2544 & WbDataPath_2.sv:1131-1135: combinational I2F/I2V DataOut (E3) & I2FWakeupOut (E0)
    if (i2fFu.io_out.valid && i2fFu.io_out.bits.uop.fpWen) {
        io_toFpI2FWb = {true, i2fFu.io_out.bits};
    } else if (i2vFu.io_out.valid && i2vFu.io_out.bits.uop.fpWen) {
        io_toFpI2FWb = {true, i2vFu.io_out.bits};
    } else {
        io_toFpI2FWb = {};
    }
    io_toVecI2VWb = i2vFu.io_out.valid
        ? Valid<ExuOutputBundle>{true, i2vFu.io_out.bits}
        : Valid<ExuOutputBundle>{};

    io_toFpI2FWakeup = {};
    if ((isI2f || isI2v) && p.exu.fpWen) {
        IQWakeupBundle wk{};
        wk.valid      = true;
        wk.robIdx     = p.exu.robIdx;
        wk.exuIdx     = 16; // FEX0 (needDataFromI2F)
        wk.wakeupSlot = 1;
        wk.pdest      = p.exu.pdest;
        wk.fpWen      = true;
        io_toFpI2FWakeup = {true, wk};
    }
}

void IntRegion::evalComb() {
    if (in_reset) {
        iq_ready = false;
    }

    // ------------------------------------------------------------------------
    // 0. 1-cycle flushCopyReg + effective DataPath / ExuBlock flushes
    //    (Region.scala:163, Region.sv:50120,63768)
    // ------------------------------------------------------------------------
    Valid<BackendRedirect> rawIssueFlush{};
    if (io_toIssueBlock_flush.valid) {
        rawIssueFlush = io_toIssueBlock_flush;
    } else if (io_flush.valid) {
        rawIssueFlush.valid = true;
        rawIssueFlush.bits = BackendRedirect::fromRedirectBundle(io_flush.bits);
    }

    Valid<BackendRedirect> flushCopy{flushCopyValid_reg.read(), flushCopyBits_reg.read()};
    flushCopyValid_reg.write(rawIssueFlush.valid);
    flushCopyBits_reg.update(rawIssueFlush.bits, rawIssueFlush.valid);

    Valid<BackendRedirect> effDpFlush  = io_toDataPath_flush.valid ? io_toDataPath_flush : flushCopy;
    Valid<BackendRedirect> effExuFlush = io_toExuBlock_flush.valid ? io_toExuBlock_flush : flushCopy;

    Valid<RedirectBundle> iqFlushBundle{flushCopy.valid, flushCopy.bits.toRedirectBundle()};
    Valid<RedirectBundle> dpFlushBundle{effDpFlush.valid, effDpFlush.bits.toRedirectBundle()};
    Valid<RedirectBundle> exuFlushBundle{effExuFlush.valid, effExuFlush.bits.toRedirectBundle()};

    // Address translation mode for BJU PC sign-extension & canonical check
    bool imodeUserOrSup = (csrMod.io_tlbCsr.priv_imode < 3u);
    uint8_t effSatpMode = csrMod.io_tlbCsr.priv_virt
        ? csrMod.io_tlbCsr.vsatp_mode
        : csrMod.io_tlbCsr.satp_mode;
    bool sv39 = imodeUserOrSup && (effSatpMode == 8u);
    bool sv48 = imodeUserOrSup && (effSatpMode == 9u);
    bool shouldSextPc = sv39 || sv48;

    // ------------------------------------------------------------------------
    // 1. Evaluate E0 Integer ExuBlock from pipeToALU[0..5] & pipeToBJU[0..2]
    //    Alu & Bju execute COMBINATIONALLY in E0, feeding BypassNetwork.fromExus
    //    (E0 -> OG1 forwarding) and WbDataPath!
    // ------------------------------------------------------------------------
    static constexpr std::array<size_t, 6> kAluExuCh = {0, 2, 4, 6, 7, 8};
    static constexpr std::array<size_t, 3> kBjuExuCh = {1, 3, 5};

    std::array<BackendWriteBackRobPort, 9> intExuWb{};
    std::array<Valid<ExuOutputBundle>, 9> legacyExuWb{};
    std::array<bool, 6> aluPipeOutReady{true, true, true, true, true, true};
    std::array<bool, 6> aluPipeRightOutFire{};
    for (size_t a = 0; a < 6; ++a) aluPipeRightOutFire[a] = pipeToALU[a].valid();

    io_vsetVType = {};
    io_vlIsZero  = false;
    io_vlIsVlmax = false;
    io_toVecVlWb = {};
    io_bjuResolve.fill(BackendBJUResolve{});
    io_bjuRedirects.fill(Valid<RedirectBundle>{});

    auto makeExuInFromPipe = [&](const IntPipePayload& p) -> ExuInputBundle {
        ExuInputBundle eb{};
        eb.uop = p.uop;
        eb.uop.fuOpType  = p.exu.fuOpType;
        eb.uop.robIdx    = p.exu.robIdx;
        eb.uop.pdest     = p.exu.pdest;
        eb.uop.rfWen     = p.exu.rfWen;
        eb.uop.fpWen     = p.exu.fpWen;
        eb.uop.vecWen    = p.exu.vecWen;
        eb.uop.v0Wen     = p.exu.v0Wen;
        eb.uop.vlWen     = p.exu.vlWen;
        eb.uop.flushPipe = p.exu.flushPipe;
        eb.uop.ftqPtr    = p.exu.ftqIdx;
        eb.uop.ftqOffset = p.exu.ftqOffset;
        eb.uop.pd.isRVC  = p.exu.isRVC;
        eb.uop.imm       = p.exu.imm;
        uint64_t pcExt = shouldSextPc
            ? BackendImmExtractor::signExt50To64(p.exu.pc & ((1ULL << 50) - 1ULL))
            : (p.exu.pc & ((1ULL << 50) - 1ULL));
        eb.uop.pc = pcExt + static_cast<uint64_t>(BackendImmExtractor::getPcOffset(p.exu.ftqOffset, p.exu.isRVC));
        eb.uop.fpu_wflags = p.hasDisp ? p.disp.fpu_wflags : p.exu.fpu_wflags;
        if (p.hasDisp && p.disp.debug_instr != 0) {
            eb.uop.instr = p.disp.debug_instr;
        }
        eb.src[0] = p.exu.src[0];
        eb.src[1] = p.exu.src[1];
        return eb;
    };

    // 1A. Evaluate ALU0..5 + multi-cycle/pipelined FUs (CSR, Fence, Div, I2f, VSet, Bku, Mul0..1)
    Valid<ExuOutputBundle> rawI2fOut{};
    for (size_t a = 0; a < 6; ++a) {
        size_t ch = kAluExuCh[a];
        // ExeUnitImp*.sv: 0-latency Alu uses raw pipeToALU.valid; >=1c / uncertain FUs gate on effExuFlush!
        bool rawE0Valid = pipeToALU[a].valid();
        bool e0Valid = rawE0Valid;
        const auto& p = pipeToALU[a].bits();
        if (e0Valid && effExuFlush.valid && robNeedFlush(p.exu.robIdx, effExuFlush.bits)) {
            e0Valid = false;
        }
        uint64_t foh = p.exu.fuType;
        ExuInputBundle eb = makeExuInFromPipe(p);

        bool isAlu = rawE0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Alu)) != 0);
        uint64_t pcExt = shouldSextPc
            ? BackendImmExtractor::signExt50To64(p.exu.pc & ((1ULL << 50) - 1ULL))
            : (p.exu.pc & ((1ULL << 50) - 1ULL));

        BackendWriteBackRobPort wb{};
        ExuOutputBundle leg{};

        if (a == 0) {
            bool isCsr = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Csr)) != 0);
            bool isFen = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Fence)) != 0);

            fenceFu.io_in.valid = isFen;
            fenceFu.io_in.bits  = eb;
            fenceFu.io_out.ready = !isAlu;
            fenceFu.evalComb();

            csrMod.io_hartId = io_hartId;
            csrMod.io_flush  = exuFlushBundle;
            csrMod.io_in.valid = isCsr;
            csrMod.io_in.bits  = eb;
            csrMod.io_out.ready = !(isAlu || fenceFu.io_out.valid);
            csrMod.evalComb();

            // Region.scala:484 & Region.sv:73029: rightOut.ready := true.B (rightOutFire == pipeToALU0.valid)
            aluPipeOutReady[0]     = true;
            aluPipeRightOutFire[0] = pipeToALU[0].valid();

            // ExeUnitImp.sv:660-663: fuOutValidOH_0 = Alu, fuOutValidOH_2 = Fence, fuOutValidOH_1 = ~(Alu|Fence)&Csr
            if (isAlu) {
                uint64_t r = AluFu::compute(p.exu.fuOpType, p.exu.src[0], p.exu.src[1], pcExt, p.exu.isRVC);
                wb.valid     = true;
                wb.robIdx    = p.exu.robIdx;
                wb.data      = r;
                wb.pdest     = p.exu.pdest;
                wb.rfWen     = p.exu.rfWen;
                wb.flushPipe = p.exu.flushPipe;
                leg.uop = eb.uop;
                leg.data = r;
            } else if (fenceFu.io_out.valid) {
                const auto& fo = fenceFu.io_out.bits;
                wb.valid     = true;
                wb.robIdx    = fo.uop.robIdx;
                wb.data      = fo.data;
                wb.pdest     = static_cast<uint8_t>(fo.uop.pdest & 0xFFu);
                wb.rfWen     = fo.uop.rfWen;
                wb.flushPipe = fo.uop.flushPipe;
                leg = fo;
            } else if (csrMod.io_out.valid) {
                const auto& co = csrMod.io_out.bits;
                wb.valid        = true;
                wb.robIdx       = co.uop.robIdx;
                wb.data         = co.data;
                wb.pdest        = static_cast<uint8_t>(co.uop.pdest & 0xFFu);
                wb.rfWen        = co.uop.rfWen && !co.exceptionValid;
                wb.flushPipe    = co.uop.flushPipe;
                wb.satpFlush    = csrMod.io_satpFlushOut;
                wb.exceptionVec = csrMod.io_exceptionVecOut;
                wb.isPerfCnt    = csrMod.io_isPerfCntOut;
                wb.redirect     = csrMod.io_redirectOut;
                leg = co;
            }
        } else if (a == 1) {
            // ExeUnit.scala:268 & Region.sv:73229: rightOut.ready := true.B; Alu has priority over Div;
            // busy Div uops are rejected at OG1 via DataPath og1FailedVec2_1_0!
            bool isDiv = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Div)) != 0);
            divFu.io_flush = exuFlushBundle;
            divFu.io_in.valid = isDiv;
            divFu.io_in.bits  = eb;
            divFu.io_out.ready = !isAlu;
            divFu.evalComb();

            aluPipeOutReady[1]     = true;
            aluPipeRightOutFire[1] = pipeToALU[1].valid();

            if (isAlu) {
                uint64_t r = AluFu::compute(p.exu.fuOpType, p.exu.src[0], p.exu.src[1], pcExt, p.exu.isRVC);
                wb.valid  = true;
                wb.robIdx = p.exu.robIdx;
                wb.data   = r;
                wb.pdest  = p.exu.pdest;
                wb.rfWen  = p.exu.rfWen;
                leg.uop = eb.uop;
                leg.data = r;
            } else if (divFu.io_out.valid) {
                const auto& do_ = divFu.io_out.bits;
                wb.valid  = true;
                wb.robIdx = do_.uop.robIdx;
                wb.data   = do_.data;
                wb.pdest  = static_cast<uint8_t>(do_.uop.pdest & 0xFFu);
                wb.rfWen  = do_.uop.rfWen;
                leg = do_;
            }
        } else if (a == 2) {
            bool isI2f = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::I2f)) != 0);
            bool isI2v = rawE0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::I2v)) != 0);
            bool isVsetiwi = rawE0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Vsetiwi)) != 0);
            bool isVsetiwf = rawE0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Vsetiwf)) != 0);

            i2fFu.io_flush = exuFlushBundle;
            i2fFu.io_in.valid = isI2f;
            i2fFu.io_in.bits  = eb;
            i2fFu.io_fpuFmt   = p.hasDisp ? p.disp.fpu_fmt : p.exu.fpu_fmt;
            i2fFu.io_fpuRm    = p.hasDisp ? p.disp.fpu_rm  : p.exu.fpu_rm;
            i2fFu.io_fpuWflags = p.hasDisp ? p.disp.fpu_wflags : p.exu.fpu_wflags;
            i2fFu.io_csrFrm   = csrMod.getFrm();
            i2fFu.io_out.ready = true;
            i2fFu.evalComb();

            i2vFu.io_flush    = exuFlushBundle;
            i2vFu.io_in.valid = isI2v;
            i2vFu.io_in.bits  = eb;
            i2vFu.io_out.ready = true;
            i2vFu.evalComb();

            io_toVecI2VWb = i2vFu.io_out.valid
                ? Valid<ExuOutputBundle>{true, i2vFu.io_out.bits}
                : Valid<ExuOutputBundle>{};

            if (i2fFu.io_out.valid) {
                rawI2fOut = {true, i2fFu.io_out.bits};
                wb.valid  = true;
                wb.robIdx = i2fFu.io_out.bits.uop.robIdx;
                wb.data   = i2fFu.io_out.bits.data;
                wb.pdest  = static_cast<uint8_t>(i2fFu.io_out.bits.uop.pdest & 0xFFu);
                wb.fpWen  = i2fFu.io_out.bits.uop.fpWen;
                wb.fflags = i2fFu.io_out.bits.fflags & 0x1Fu;
                // ExeUnit.scala:421 & ExeUnitImp_4.sv:945-946: wflags := _i2f_io_out_bits_ctrl_fpu_wflags
                wb.wflags = i2fFu.io_out.bits.uop.fpu_wflags;
                leg = i2fFu.io_out.bits;
            } else if (i2vFu.io_out.valid) {
                if (i2vFu.io_out.bits.uop.fpWen) {
                    rawI2fOut = {true, i2vFu.io_out.bits};
                }
                wb.valid  = true;
                wb.robIdx = i2vFu.io_out.bits.uop.robIdx;
                wb.data   = i2vFu.io_out.bits.data;
                wb.dataHi = i2vFu.io_out.bits.dataHi;
                wb.pdest  = static_cast<uint8_t>(i2vFu.io_out.bits.uop.pdest & 0xFFu);
                wb.fpWen  = i2vFu.io_out.bits.uop.fpWen;
                wb.vecWen = i2vFu.io_out.bits.uop.vecWen;
                wb.v0Wen  = i2vFu.io_out.bits.uop.v0Wen;
                leg = i2vFu.io_out.bits;
            } else if (isVsetiwi || isVsetiwf) {
                // 1:1 VSetRiWi.sv & VSetRiWvf.sv (DataPath already puts imm into p.exu.src[1] when selImm != X)
                uint64_t effSrc1 = p.exu.src[1];
                auto vr = VSetFu::evalRiW(p.exu.fuOpType, p.exu.src[0], effSrc1);
                wb.valid   = true;
                wb.robIdx  = p.exu.robIdx;
                wb.data    = vr.vl;
                wb.pdest   = p.exu.pdest;
                wb.pdestVl = isVsetiwf ? static_cast<uint8_t>(p.exu.pdestVl & 0x1Fu) : 0u;
                wb.rfWen   = isVsetiwi && p.exu.rfWen;
                wb.vlWen   = isVsetiwf && p.exu.vlWen;
                if (isVsetiwf) {
                    io_vsetVType = {vr.vtypeValid, vr.vtype};
                    io_vlIsZero  = vr.vlIsZero;
                    io_vlIsVlmax = vr.vlIsVlmax;
                    io_toVecVlWb = {p.exu.vlWen, static_cast<uint8_t>(p.exu.pdestVl & 0x1Fu), vr.vl};
                }
                leg.uop = eb.uop;
                leg.data = vr.vl;
            } else if (isAlu) {
                uint64_t r = AluFu::compute(p.exu.fuOpType, p.exu.src[0], p.exu.src[1], pcExt, p.exu.isRVC);
                wb.valid  = true;
                wb.robIdx = p.exu.robIdx;
                wb.data   = r;
                wb.pdest  = p.exu.pdest;
                wb.rfWen  = p.exu.rfWen;
                leg.uop = eb.uop;
                leg.data = r;
            }
        } else if (a == 3) {
            bool isBku = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Bku)) != 0);
            bkuFu.io_flush = exuFlushBundle;
            bkuFu.io_in.valid = isBku;
            bkuFu.io_in.bits  = eb;
            bkuFu.io_out.ready = true;
            bkuFu.evalComb();

            if (bkuFu.io_out.valid) {
                wb.valid  = true;
                wb.robIdx = bkuFu.io_out.bits.uop.robIdx;
                wb.data   = bkuFu.io_out.bits.data;
                wb.pdest  = static_cast<uint8_t>(bkuFu.io_out.bits.uop.pdest & 0xFFu);
                wb.rfWen  = bkuFu.io_out.bits.uop.rfWen;
                leg = bkuFu.io_out.bits;
            } else if (isAlu) {
                uint64_t r = AluFu::compute(p.exu.fuOpType, p.exu.src[0], p.exu.src[1], pcExt, p.exu.isRVC);
                wb.valid  = true;
                wb.robIdx = p.exu.robIdx;
                wb.data   = r;
                wb.pdest  = p.exu.pdest;
                wb.rfWen  = p.exu.rfWen;
                leg.uop = eb.uop;
                leg.data = r;
            }
        } else {
            size_t mIdx = a - 4;
            bool isMul = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Mul)) != 0);
            mulFus[mIdx].io_flush = exuFlushBundle;
            mulFus[mIdx].io_in.valid = isMul;
            mulFus[mIdx].io_in.bits  = eb;
            mulFus[mIdx].io_out.ready = true;
            mulFus[mIdx].evalComb();

            if (mulFus[mIdx].io_out.valid) {
                wb.valid  = true;
                wb.robIdx = mulFus[mIdx].io_out.bits.uop.robIdx;
                wb.data   = mulFus[mIdx].io_out.bits.data;
                wb.pdest  = static_cast<uint8_t>(mulFus[mIdx].io_out.bits.uop.pdest & 0xFFu);
                wb.rfWen  = mulFus[mIdx].io_out.bits.uop.rfWen;
                leg = mulFus[mIdx].io_out.bits;
            } else if (isAlu) {
                uint64_t r = AluFu::compute(p.exu.fuOpType, p.exu.src[0], p.exu.src[1], pcExt, p.exu.isRVC);
                wb.valid  = true;
                wb.robIdx = p.exu.robIdx;
                wb.data   = r;
                wb.pdest  = p.exu.pdest;
                wb.rfWen  = p.exu.rfWen;
                leg.uop = eb.uop;
                leg.data = r;
            }
        }

        intExuWb[ch] = wb;
        legacyExuWb[ch] = {wb.valid, leg};
    }

    // Combinational cross-region I2F DataOut (E3) & I2FWakeupOut (E0) (ExuBlock.scala:65-70,85-88)
    io_toFpI2FWb = (rawI2fOut.valid && rawI2fOut.bits.uop.fpWen)
        ? Valid<ExuOutputBundle>{true, rawI2fOut.bits}
        : Valid<ExuOutputBundle>{};
    io_toFpI2FWakeup = {};
    {
        bool a2Valid = pipeToALU[2].valid();
        const auto& p2 = pipeToALU[2].bits();
        if (a2Valid && effExuFlush.valid && robNeedFlush(p2.exu.robIdx, effExuFlush.bits)) {
            a2Valid = false;
        }
        if (a2Valid && ((p2.exu.fuType & (BackendFuTypeOH::mask(BackendFuTypeOH::I2f) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::I2v))) != 0) && p2.exu.fpWen) {
            IQWakeupBundle wk{};
            wk.valid      = true;
            wk.robIdx     = p2.exu.robIdx;
            wk.exuIdx     = 16; // FEX0 (needDataFromI2F)
            wk.wakeupSlot = 1;
            wk.pdest      = p2.exu.pdest;
            wk.fpWen      = true;
            io_toFpI2FWakeup = {true, wk};
        }
    }

    // 1B. Evaluate BJU0..2 COMBINATIONALLY in E0 (pipeToBJU[0..2])
    // Region.scala:493, ExeUnit.scala:153,161,174, BranchUnit.scala:50,76, JumpUnit.scala:68, ResolveQueue.scala:51:
    // 0-latency BranchUnit/JumpUnit in E0 is NOT flushed by exuBlock.io.flush (exuRedirects is flush-filtered
    // downstream at Region.scala:738, while io_bjuResolve must emit so ResolveQueue keeps same-FTQ-block resolves).
    for (size_t b = 0; b < 3; ++b) {
        size_t ch = kBjuExuCh[b];
        bool e0Valid = pipeToBJU[b].valid();
        const auto& p = pipeToBJU[b].bits();
        if (e0Valid) {
            auto bjuEval = BjuFu::evaluateE0(
                p.exu.fuType, p.exu.fuOpType,
                p.exu.src[0], p.exu.src[1], p.exu.imm64,
                p.exu.pc, p.exu.predTarget, p.exu.nextPcOffset,
                p.exu.fixedTaken, p.exu.predTaken, p.exu.isRVC, p.exu.rasAction,
                p.exu.ftqIdx, p.exu.ftqOffset, p.exu.robIdx,
                sv39, sv48
            );
            io_bjuResolve[b] = bjuEval.resolve;

            BackendWriteBackRobPort wb{};
            wb.valid    = true;
            wb.robIdx   = p.exu.robIdx;
            wb.data     = bjuEval.linkData;
            wb.pdest    = p.exu.pdest;
            wb.rfWen    = p.exu.rfWen;
            wb.isRVC    = p.exu.isRVC;
            wb.redirect = bjuEval.redirect;
            intExuWb[ch] = wb;

            ExuOutputBundle leg{};
            leg.uop = makeExuInFromPipe(p).uop;
            leg.data = bjuEval.linkData;
            if (bjuEval.redirect.valid) {
                leg.redirect = {true, bjuEval.redirect.bits.toRedirectBundle()};
                io_bjuRedirects[b] = leg.redirect;
            }
            legacyExuWb[ch] = {true, leg};
        }
    }

    // ------------------------------------------------------------------------
    // 2. WbDataPath (RealWBCollideChecker -> io_toIntPreg[0..8], io_wbToCtrlFull[0..15],
    //    and 1-cycle registered io_delayedOldestExuRedirect)
    // ------------------------------------------------------------------------
    // Normalize LDU0..2 writebacks (support both Phase-2 io_fromMemLduWb and legacy io_fromMemWb)
    std::array<BackendMemWritebackPort, 3> effLduWb{};
    for (size_t m = 0; m < 3; ++m) {
        if (io_fromMemLduWb[m].valid) {
            effLduWb[m] = io_fromMemLduWb[m];
        } else if (io_fromMemWb[m].valid) {
            const auto& lw = io_fromMemWb[m].bits;
            effLduWb[m].valid  = true;
            effLduWb[m].robIdx = lw.uop.robIdx;
            effLduWb[m].pdest  = static_cast<uint8_t>(lw.uop.pdest & 0xFFu);
            effLduWb[m].rfWen  = lw.uop.rfWen;
            effLduWb[m].fpWen  = lw.uop.fpWen;
            effLduWb[m].data   = lw.data;
            effLduWb[m].fpData = lw.data;
            effLduWb[m].isFromLoadUnit = true;
        }

        // Route FP load writebacks to FpRegion (Region.scala:129)
        io_toFpLduWb[m] = {};
        if (effLduWb[m].valid && effLduWb[m].fpWen) {
            ExuOutputBundle fpl{};
            fpl.uop.robIdx = effLduWb[m].robIdx;
            fpl.uop.pdest  = effLduWb[m].pdest;
            fpl.uop.fpWen  = true;
            fpl.data       = (effLduWb[m].fpData != 0 || !effLduWb[m].rfWen)
                ? effLduWb[m].fpData
                : effLduWb[m].data;
            io_toFpLduWb[m] = {true, fpl};
        }
    }

    // IntWbArbiter ports 0, 1, 2, 5
    io_toIntPreg[0] = {intExuWb[0].valid && intExuWb[0].rfWen, intExuWb[0].pdest, intExuWb[0].data};
    io_toIntPreg[1] = {intExuWb[2].valid && intExuWb[2].rfWen, intExuWb[2].pdest, intExuWb[2].data};
    io_toIntPreg[2] = {intExuWb[4].valid && intExuWb[4].rfWen, intExuWb[4].pdest, intExuWb[4].data};

    // Port 3: RealWBArbiter2 (prio 0 = ALU3/Bku ch 6, prio 1 = FEX0 F2I)
    bool p3_alu3_rdy = true, p3_f2i_rdy = true;
    RealWBArbiter2::Entry p3_in0{
        intExuWb[6].valid && intExuWb[6].rfWen, true, false, false, false, false,
        intExuWb[6].pdest, intExuWb[6].data, 0ULL
    };
    RealWBArbiter2::Entry p3_in1{
        io_fromF2IWb.valid && io_fromF2IWb.bits.uop.rfWen, true, false, false, false, false,
        static_cast<uint8_t>(io_fromF2IWb.bits.uop.pdest & 0xFFu), io_fromF2IWb.bits.data, 0ULL
    };
    auto p3_win = RealWBArbiter2::arbitrate(p3_in0, p3_in1, p3_alu3_rdy, p3_f2i_rdy);
    (void)p3_alu3_rdy;
    io_toFpF2IReady = p3_f2i_rdy;
    io_toIntPreg[3] = {p3_win.valid, p3_win.pdest, p3_win.data};

    // Port 4: RealWBArbiter2 (prio 0 = ALU4/Mul0 ch 7, prio 1 = VFEX0)
    bool p4_alu4_rdy = true, p4_vf0_rdy = true;
    RealWBArbiter2::Entry p4_in0{
        intExuWb[7].valid && intExuWb[7].rfWen, true, false, false, false, false,
        intExuWb[7].pdest, intExuWb[7].data, 0ULL
    };
    RealWBArbiter2::Entry p4_in1{
        io_fromVfToIntWb.valid && io_fromVfToIntWb.bits.uop.rfWen, true, false, false, false, false,
        static_cast<uint8_t>(io_fromVfToIntWb.bits.uop.pdest & 0xFFu), io_fromVfToIntWb.bits.data, 0ULL
    };
    auto p4_win = RealWBArbiter2::arbitrate(p4_in0, p4_in1, p4_alu4_rdy, p4_vf0_rdy);
    (void)p4_alu4_rdy;
    (void)p4_vf0_rdy;
    io_toIntPreg[4] = {p4_win.valid, p4_win.pdest, p4_win.data};

    // Port 5: ALU5/Mul1 (ch 8); Ports 6..8: LDU0..2
    io_toIntPreg[5] = {intExuWb[8].valid && intExuWb[8].rfWen, intExuWb[8].pdest, intExuWb[8].data};
    for (size_t m = 0; m < 3; ++m) {
        io_toIntPreg[6 + m] = {effLduWb[m].valid && effLduWb[m].rfWen, effLduWb[m].pdest, effLduWb[m].data};
    }

    // Populate io_wbToCtrlFull[0..15] & legacy io_wbToCtrl[0..8]
    for (size_t ch = 0; ch < 9; ++ch) {
        io_wbToCtrlFull[ch] = intExuWb[ch];
        io_wbToCtrl[ch]     = legacyExuWb[ch];
    }
    auto convMemWb = [](const BackendMemWritebackPort& mw) -> BackendWriteBackRobPort {
        BackendWriteBackRobPort w{};
        if (mw.valid) {
            w.valid        = true;
            w.robIdx       = mw.robIdx;
            w.data         = mw.data;
            w.pdest        = mw.pdest;
            w.rfWen        = mw.rfWen;
            w.fpWen        = mw.fpWen;
            w.exceptionVec = mw.exceptionVec;
            w.trigger      = mw.trigger;
            w.flushPipe    = mw.flushPipe;
            w.replay       = mw.replay;
            w.lqIdx        = mw.lqIdx;
            w.sqIdx_first_flag  = mw.sqIdx_first_flag;
            w.sqIdx_second_flag = mw.sqIdx_second_flag;
            w.sqIdx_value       = mw.sqIdx_value;
            w.debug_isMMIO = mw.isMMIO;
            w.debug_isNCIO = mw.isNCIO;
            w.debug_paddr  = mw.paddr;
            w.debug_vaddr  = mw.vaddr;
        }
        return w;
    };
    for (size_t m = 0; m < 3; ++m) io_wbToCtrlFull[9 + m]  = convMemWb(effLduWb[m]);
    for (size_t s = 0; s < 2; ++s) io_wbToCtrlFull[12 + s] = convMemWb(io_fromMemStaWb[s]);
    for (size_t s = 0; s < 2; ++s) io_wbToCtrlFull[14 + s] = convMemWb(io_fromMemStdWb[s]);

    // 1-cycle Registered Oldest Exu Redirect across channels {0, 1, 3, 5} (Region.scala:735-748)
    io_delayedOldestExuRedirect.valid = delayedOldestRedirValid_reg.read();
    io_delayedOldestExuRedirect.bits  = delayedOldestRedirBits_reg.read();

    static constexpr std::array<size_t, 4> kRedirChannels = {0, 1, 3, 5};
    bool anyExuRedir = false;
    BackendRedirect oldestRedir{};
    for (size_t rc : kRedirChannels) {
        const auto& wb = io_wbToCtrlFull[rc];
        if (!wb.valid || !wb.redirect.valid) continue;
        bool killedByRaw  = rawIssueFlush.valid && robNeedFlush(wb.robIdx, rawIssueFlush.bits);
        bool killedByCopy = flushCopy.valid && robNeedFlush(wb.robIdx, flushCopy.bits);
        if (killedByRaw || killedByCopy) continue;

        BackendRedirect cand = wb.redirect.bits;
        cand.debugIsCtrl   = true;
        cand.debugIsMemVio = false;
        if (!anyExuRedir || (cand.robIdx < oldestRedir.robIdx)) {
            anyExuRedir = true;
            oldestRedir = cand;
        }
    }
    delayedOldestRedirValid_reg.write(anyExuRedir);
    delayedOldestRedirBits_reg.update(oldestRedir, anyExuRedir);

    // ------------------------------------------------------------------------
    // 3. DataPath (OG0 -> OG1) + BypassNetwork (OG1)
    // ------------------------------------------------------------------------
    dataPath.io_hartId   = io_hartId;
    dataPath.io_flush    = dpFlushBundle;
    dataPath.io_ldCancel = io_ldCancel;
    dataPath.io_fromIntWb = io_toIntPreg;

    // Present post-posedge registered OG0 outputs on all 13 IssueQueues before DataPath!
    for (auto& iq : iqs_alu_bju) iq.presentDeqOutputs();
    for (auto& iq : iqs_alu_exu) iq.presentDeqOutputs();
    for (auto& iq : iqs_ldu)     iq.presentDeqOutputs();
    for (auto& iq : iqs_sta)     iq.presentDeqOutputs();
    for (auto& iq : iqs_std)     iq.presentDeqOutputs();

    // Collect OG0 deqIssue & deqOg1Payload from all 13 IssueQueues
    std::array<Og1ExtraInfo, 16> og0ExtraIn{};
    for (size_t i = 0; i < 3; ++i) {
        dataPath.io_fromIntIQ[i * 2 + 0]              = iqs_alu_bju[i].io_deqIssue[0];
        dataPath.io_fromIntIQDeqOg1Payload[i * 2 + 0] = iqs_alu_bju[i].io_deqOg1Payload[0];
        og0ExtraIn[i * 2 + 0] = {iqs_alu_bju[i].io_deqUop[0],
                                 iqs_alu_bju[i].io_deqExtra[0].disp,
                                 iqs_alu_bju[i].io_deqExtra[0].hasDisp};

        dataPath.io_fromIntIQ[i * 2 + 1]              = iqs_alu_bju[i].io_deqIssue[1];
        dataPath.io_fromIntIQDeqOg1Payload[i * 2 + 1] = iqs_alu_bju[i].io_deqOg1Payload[1];
        og0ExtraIn[i * 2 + 1] = {iqs_alu_bju[i].io_deqUop[1],
                                 iqs_alu_bju[i].io_deqExtra[1].disp,
                                 iqs_alu_bju[i].io_deqExtra[1].hasDisp};
    }
    for (size_t i = 0; i < 3; ++i) {
        dataPath.io_fromIntIQ[6 + i]              = iqs_alu_exu[i].io_deqIssue[0];
        dataPath.io_fromIntIQDeqOg1Payload[6 + i] = iqs_alu_exu[i].io_deqOg1Payload[0];
        og0ExtraIn[6 + i] = {iqs_alu_exu[i].io_deqUop[0],
                             iqs_alu_exu[i].io_deqExtra[0].disp,
                             iqs_alu_exu[i].io_deqExtra[0].hasDisp};
    }
    for (size_t i = 0; i < 3; ++i) {
        dataPath.io_fromIntIQ[9 + i]              = iqs_ldu[i].io_deqIssue[0];
        dataPath.io_fromIntIQDeqOg1Payload[9 + i] = iqs_ldu[i].io_deqOg1Payload[0];
        og0ExtraIn[9 + i] = {iqs_ldu[i].io_deqUop[0],
                             iqs_ldu[i].io_deqExtra[0].disp,
                             iqs_ldu[i].io_deqExtra[0].hasDisp};
    }
    for (size_t i = 0; i < 2; ++i) {
        dataPath.io_fromIntIQ[12 + i]              = iqs_sta[i].io_deqIssue[0];
        dataPath.io_fromIntIQDeqOg1Payload[12 + i] = iqs_sta[i].io_deqOg1Payload[0];
        og0ExtraIn[12 + i] = {iqs_sta[i].io_deqUop[0],
                              iqs_sta[i].io_deqExtra[0].disp,
                              iqs_sta[i].io_deqExtra[0].hasDisp};

        dataPath.io_fromIntIQ[14 + i]              = iqs_std[i].io_deqIssue[0];
        dataPath.io_fromIntIQDeqOg1Payload[14 + i] = iqs_std[i].io_deqOg1Payload[0];
        og0ExtraIn[14 + i] = {iqs_std[i].io_deqUop[0],
                              iqs_std[i].io_deqExtra[0].disp,
                              iqs_std[i].io_deqExtra[0].hasDisp};
    }

    // Backpressure from S0 toMemValid_regs[0..2] (LDU0..2) into DataPath OG1
    // Region.scala:495-496: ExeUnit.io.in.ready (CSR/Fence on ch 0, Div on ch 2) & ldCancelResp -> DataPath
    dataPath.io_toIntExu[0].ready = csrMod.io_in.ready && fenceFu.io_in.ready && aluPipeOutReady[0] &&
                                    !loadShouldCancel(dataPath.getS1LoadDependency(0), io_ldCancel);
    dataPath.io_toIntExu[2].ready = divFu.io_in.ready && aluPipeOutReady[1] &&
                                    !loadShouldCancel(dataPath.getS1LoadDependency(2), io_ldCancel);
    for (size_t a = 2; a < 6; ++a) dataPath.io_toIntExu[kAluExuCh[a]].ready = aluPipeOutReady[a];
    for (size_t b = 0; b < 3; ++b) dataPath.io_toIntExu[kBjuExuCh[b]].ready = true;
    for (size_t m = 0; m < 3; ++m) {
        bool extRdy = io_toMemIssue[m].ready && io_toMemExuReady[m];
        // Region.scala:510 & DataPath.sv:3735: toMemExuInput.ready := toMem(i)(j).ready
        dataPath.io_toIntExu[9 + m].ready = extRdy;
    }
    for (size_t m = 3; m < 7; ++m) {
        dataPath.io_toIntExu[9 + m].ready = true;
    }

    // Evaluate BypassNetwork with E0 Exu outputs (ALU0..5 + LDU0..2 + FEX0..3) & DataPath OG1
    // ExeUnit.scala:305-318 + BypassNetwork.scala:59: ALU3 (a == 3, ch = 6) muxes F2IDataIn!
    for (size_t a = 0; a < 6; ++a) {
        size_t ch = kAluExuCh[a];
        if (a == 3 && io_fromF2IWb.valid && io_fromF2IWb.bits.uop.rfWen &&
            !(intExuWb[ch].valid && intExuWb[ch].rfWen)) {
            bypassNet.fromExus[a] = {
                true, true,
                static_cast<uint8_t>(io_fromF2IWb.bits.uop.pdest & 0xFFu),
                io_fromF2IWb.bits.data
            };
        } else {
            bypassNet.fromExus[a] = {intExuWb[ch].valid, intExuWb[ch].rfWen, intExuWb[ch].pdest, intExuWb[ch].data};
        }
    }
    for (size_t m = 0; m < 3; ++m) {
        // BypassNetwork.scala:60: gate intWen with isFromLoadUnit so AtomicsUnit WBs do not overwrite MemRegCache
        bypassNet.fromExus[6 + m] = {
            effLduWb[m].valid,
            effLduWb[m].rfWen && effLduWb[m].isFromLoadUnit,
            effLduWb[m].pdest,
            effLduWb[m].data
        };
    }
    bypassNet.fromFpExus = io_fromFpExuBypass;

    // Two-pass DataPath <-> BypassNetwork RegCache write connection (acyclic in RTL:
    // BypassNetwork reads DataPath S1 regs & writes DataPath RC write ports!)
    bypassNet.fromDataPath = dataPath.io_toIntExu;
    bypassNet.fromDataPathRCData = dataPath.io_toBypassNetworkRCData;
    bypassNet.evalComb();
    dataPath.io_fromBypassNetwork = bypassNet.toDataPathRCWrite;

    dataPath.evalComb();

    // Re-evaluate BypassNetwork with freshly combinational DataPath S1 outputs (pc/predTarget/rcData)
    bypassNet.fromDataPath = dataPath.io_toIntExu;
    bypassNet.fromDataPathRCData = dataPath.io_toBypassNetworkRCData;
    bypassNet.evalComb();
    dataPath.io_fromBypassNetwork = bypassNet.toDataPathRCWrite;

    // Latch companion OG0 -> OG1 metadata whenever OG0 advances to S1
    std::array<Og1ExtraInfo, 16> curOg1Extra{};
    for (size_t ch = 0; ch < 16; ++ch) {
        curOg1Extra[ch] = og1Extra_regs[ch].read();
        bool og0Advance = dataPath.io_fromIntIQ[ch].valid &&
                          dataPath.io_fromIntIQ_ready[ch] &&
                          !dataPath.io_toIntIQ[ch].og0_failed;
        if (og0Advance) {
            og1Extra_regs[ch].write(og0ExtraIn[ch]);
        }
    }

    // ------------------------------------------------------------------------
    // 4. Latch OG1 -> E0 (pipeToALU0..5, pipeToBJU0..2) & OG1 -> S0 (toMem0..6)
    // ------------------------------------------------------------------------
    for (size_t a = 0; a < 6; ++a) {
        size_t ch = kAluExuCh[a];
        const auto& og1Out = bypassNet.toExus[ch];
        IntPipePayload pay{og1Out, curOg1Extra[ch].uop, curOg1Extra[ch].disp, curOg1Extra[ch].hasDisp};
        bool ldKill = loadShouldCancel(og1Out.loadDependency, io_ldCancel);
        bool flKill = og1Out.valid && flushCopy.valid && robNeedFlush(og1Out.robIdx, flushCopy.bits);
        pipeToALU[a].evalComb(og1Out.valid, pay, aluPipeOutReady[a], aluPipeRightOutFire[a], ldKill || flKill);
    }
    for (size_t b = 0; b < 3; ++b) {
        size_t ch = kBjuExuCh[b];
        const auto& og1Out = bypassNet.toExus[ch];
        IntPipePayload pay{og1Out, curOg1Extra[ch].uop, curOg1Extra[ch].disp, curOg1Extra[ch].hasDisp};
        bool ldKill = loadShouldCancel(og1Out.loadDependency, io_ldCancel);
        bool flKill = og1Out.valid && flushCopy.valid && robNeedFlush(og1Out.robIdx, flushCopy.bits);
        pipeToBJU[b].evalComb(og1Out.valid, pay, true, pipeToBJU[b].valid(), ldKill || flKill);
    }

    // Present current S0 toMemIssue[0..6] & compute s0Resp + next-cycle toMem registers (Region.scala:511-536)
    std::array<Valid<IQRespBundle>, 7> memS0Resp{};
    for (size_t m = 0; m < 7; ++m) {
        bool curValid = toMemValid_regs[m].read();
        BackendMemIssuePort curBits = toMemBits_regs[m].read();
        bool extRdy = io_toMemIssue[m].ready && io_toMemExuReady[m];

        curBits.valid = curValid;
        curBits.ready = extRdy;
        io_toMemIssue[m] = curBits;

        // Keep legacy io_toMemExu[m] synchronized
        DataPath::IntExuOut legMem{};
        legMem.valid        = curValid;
        legMem.ready        = extRdy;
        legMem.fuType       = curBits.fuType;
        legMem.fuOpType     = curBits.fuOpType;
        legMem.src          = curBits.src;
        legMem.imm64        = curBits.imm;
        legMem.robIdx       = curBits.robIdx;
        legMem.pdest        = curBits.pdest;
        legMem.rfWen        = curBits.rfWen;
        legMem.fpWen        = curBits.fpWen;
        legMem.ftqIdx       = curBits.ftqIdx;
        legMem.ftqOffset    = curBits.ftqOffset;
        legMem.pc           = curBits.pc;
        legMem.isFirstIssue = curBits.isFirstIssue;
        legMem.isRVC        = curBits.isRVC;
        legMem.flushPipe    = curBits.flushPipe;
        legMem.lqIdx        = curBits.lqIdx;
        legMem.sqIdx_first_flag  = curBits.sqIdx_first_flag;
        legMem.sqIdx_second_flag = curBits.sqIdx_second_flag;
        legMem.sqIdx_value       = curBits.sqIdx_value;
        legMem.storeSetHit    = curBits.storeSetHit;
        legMem.waitForRobIdx  = curBits.waitForRobIdx;
        legMem.loadWaitBit    = curBits.loadWaitBit;
        legMem.loadWaitStrict = curBits.loadWaitStrict;
        legMem.ssid           = curBits.ssid;
        io_toMemExu[m] = legMem;

        bool isStOrStd = (m >= 3);
        bool s0Fire = curValid && extRdy;
        memS0Resp[m].valid = true;
        // Region.scala:528-534: Ldu (m < 3) uses snResp (failed = false.B, finalSuccess = toMem.fire, lqIdx)
        memS0Resp[m].bits.failed = isStOrStd ? (curValid && !extRdy) : false;
        memS0Resp[m].bits.finalSuccess = s0Fire && !isStOrStd;
        memS0Resp[m].bits.fuType = curBits.fuType;
        memS0Resp[m].bits.lqIdx  = curBits.lqIdx;
        memS0Resp[m].bits.sqIdx_first_flag  = curBits.sqIdx_first_flag;
        memS0Resp[m].bits.sqIdx_second_flag = curBits.sqIdx_second_flag;
        memS0Resp[m].bits.sqIdx_value       = curBits.sqIdx_value;

        // Prepare next S0 entry from OG1 bypassNet.toExus[9 + m]
        const auto& og1M = bypassNet.toExus[9 + m];
        bool ldKill = loadShouldCancel(og1M.loadDependency, io_ldCancel);
        bool flKill = og1M.valid && flushCopy.valid && robNeedFlush(og1M.robIdx, flushCopy.bits);
        bool validAfterCancel = og1M.valid && !ldKill && !flKill;

        BackendMemIssuePort nxtM{};
        nxtM.valid        = validAfterCancel;
        nxtM.fuType       = og1M.fuType;
        nxtM.fuOpType     = og1M.fuOpType;
        nxtM.src          = og1M.src;
        nxtM.imm          = og1M.imm64;
        nxtM.robIdx       = og1M.robIdx;
        nxtM.pdest        = og1M.pdest;
        nxtM.rfWen        = og1M.rfWen;
        nxtM.fpWen        = og1M.fpWen;
        nxtM.ftqIdx       = og1M.ftqIdx;
        nxtM.ftqOffset    = og1M.ftqOffset;
        // Backend.scala:485: pc := source.bits.data.pc + (ftqOffset << 1)
        nxtM.pc           = ((og1M.pc + (static_cast<uint64_t>(og1M.ftqOffset & 0x1Fu) << 1)) & ((1ULL << 50) - 1ULL));
        nxtM.isFirstIssue = og1M.isFirstIssue;
        nxtM.isRVC        = og1M.isRVC;
        nxtM.flushPipe    = og1M.flushPipe;
        nxtM.lqIdx        = og1M.lqIdx;
        nxtM.sqIdx_first_flag  = og1M.sqIdx_first_flag;
        nxtM.sqIdx_second_flag = og1M.sqIdx_second_flag;
        nxtM.sqIdx_value       = og1M.sqIdx_value;
        nxtM.storeSetHit    = og1M.storeSetHit;
        nxtM.waitForRobIdx  = og1M.waitForRobIdx;
        nxtM.loadWaitBit    = og1M.loadWaitBit;
        nxtM.loadWaitStrict = og1M.loadWaitStrict;
        nxtM.ssid           = og1M.ssid;

        if (m < 3) {
            bool keepStalled = curValid && !s0Fire &&
                               !(flushCopy.valid && robNeedFlush(curBits.robIdx, flushCopy.bits));
            bool loadNew = validAfterCancel && (!curValid || s0Fire);
            toMemValid_regs[m].write(loadNew || keepStalled);
            toMemBits_regs[m].update(nxtM, loadNew);
        } else {
            toMemValid_regs[m].write(validAfterCancel);
            toMemBits_regs[m].update(nxtM, validAfterCancel);
        }
    }

    for (size_t s = 0; s < 2; ++s) {
        io_storePcReadReq[s] = {io_toMemIssue[3 + s].valid, io_toMemIssue[3 + s].ftqIdx};
        io_storePcReadOffset[s] = io_toMemIssue[3 + s].ftqOffset;
    }

    // ------------------------------------------------------------------------
    // 5. RegCacheTagTable + Wakeups + 22-Channel Dispatch (inc. STA+STD Split!)
    //    + Evaluate all 13 IssueQueues
    // ------------------------------------------------------------------------
    for (size_t i = 0; i < 3; ++i) {
        iqs_ldu[i].io_useExternalLoadWakeup = io_useExternalLoadWakeup;
        iqs_ldu[i].io_loadWakeUpIn = io_fromMemLoadWakeup[i];
    }
    for (size_t i = 0; i < 2; ++i) {
        iqs_sta[i].setMemIQKind(StaIQ::MemIQKind::Sta, io_requireMemFeedback);
        iqs_std[i].setMemIQKind(StdIQ::MemIQKind::Std, io_requireMemFeedback);
    }

    // Refresh post-posedge MultiWakeupQueue outputs with freshly computed DataPath og0Cancel/og1Cancel/rcIdx!
    auto refreshIQWakeup = [&](auto& iq, int rcWriteSlot) {
        iq.io_flush     = iqFlushBundle;
        iq.io_og0Cancel = dataPath.io_og0Cancel;
        iq.io_og1Cancel = dataPath.io_og1Cancel;
        iq.io_ldCancel  = io_ldCancel;
        if (rcWriteSlot >= 0) {
            iq.io_replaceRCIdx[0] = dataPath.io_toWakeupQueueRCIdx[rcWriteSlot];
        }
        iq.presentWakeupOutputs();
    };
    for (size_t i = 0; i < 3; ++i) {
        refreshIQWakeup(iqs_alu_bju[i], static_cast<int>(i));
        refreshIQWakeup(iqs_alu_exu[i], static_cast<int>(3 + i));
        refreshIQWakeup(iqs_ldu[i],     static_cast<int>(6 + i));
    }

    std::array<IQWakeupBundle, 16> iqWakeups{};
    for (size_t i = 0; i < 3; ++i) {
        iqWakeups[i] = iqs_alu_bju[i].io_wakeupToIQ[0];
        iqWakeups[i].wakeupSlot = static_cast<uint8_t>(1 + i);
        iqWakeups[3 + i] = iqs_alu_exu[i].io_wakeupToIQ[0];
        iqWakeups[3 + i].wakeupSlot = static_cast<uint8_t>(4 + i);
        iqWakeups[6 + i] = iqs_ldu[i].io_wakeupToIQ[0];
        iqWakeups[6 + i].wakeupSlot = static_cast<uint8_t>(7 + i);
        io_toFpLduWakeup[i] = iqWakeups[6 + i];
    }
    for (size_t f = 0; f < 4; ++f) {
        const auto& fw = io_wakeupFromFp[f];
        IQWakeupBundle fwk{};
        fwk.valid = fw.valid;
        fwk.exuIdx = static_cast<uint8_t>(16 + f);
        fwk.wakeupSlot = static_cast<uint8_t>(10 + f); // slots 10..13 -> FEX0..3 for STD!
        fwk.pdest = fw.pdest;
        fwk.rfWen = fw.rfWen;
        fwk.fpWen = fw.fpWen;
        fwk.loadDependency = fw.loadDependency;
        iqWakeups[9 + f] = fwk;
    }
    // IssueQueue.scala:863-870: wakeupFromF2I enters iqs_alu_exu[1] (ALU3) enqAppend (lat = 0)

    // IssueQueue.scala:388-401 & Region.sv:50947,62296: ONLY io_fromIntWb_4 (vecWBIndices)
    // connects to io_wakeupFromWB on Int/Mem IssueQueues!
    std::array<WBWakeupBundle, 16> wbWakeups{};
    wbWakeups[0] = {io_toIntPreg[4].wen, io_toIntPreg[4].pdest, io_toIntPreg[4].wen, false, false, false, false};

    for (size_t w = 0; w < 9; ++w) {
        rcTagTable.wakeupFromIQ[w] = {iqWakeups[w].valid, iqWakeups[w].rfWen, iqWakeups[w].pdest,
                                      iqWakeups[w].rcIdx, iqWakeups[w].loadDependency, iqWakeups[w].is0Lat};
        rcTagTable.og0CancelForWrite[w] = (w < 6) ? dataPath.io_og0Cancel[kAluExuCh[w]] : false;
    }
    rcTagTable.ldCancel = io_ldCancel;
    rcTagTable.evalComb();

    // 22-Channel Dispatch -> IssueBlocks wiring (Region.scala:132-145, 290-316)
    if (io_useDispatchPorts) {
        auto trimTo2Src = [](BackendDispatchUop d) -> BackendDispatchUop {
            for (size_t s = 2; s < 5; ++s) { d.srcType[s] = 0; d.srcState[s] = true; }
            return d;
        };
        auto trimTo1Src = [](BackendDispatchUop d) -> BackendDispatchUop {
            for (size_t s = 1; s < 5; ++s) { d.srcType[s] = 0; d.srcState[s] = true; }
            return d;
        };

        for (size_t i = 0; i < 3; ++i) {
            for (size_t e = 0; e < 2; ++e) {
                size_t ch = i * 2 + e;
                iqs_alu_bju[i].io_enq[e].valid = io_fromDispatch_valid[ch];
                iqs_alu_bju[i].io_enq[e].bits.disp = trimTo2Src(io_fromDispatch_bits[ch]);
                iqs_alu_bju[i].io_enq[e].bits.hasDispatchUop = true;

                size_t chEx = 6 + i * 2 + e;
                iqs_alu_exu[i].io_enq[e].valid = io_fromDispatch_valid[chEx];
                iqs_alu_exu[i].io_enq[e].bits.disp = trimTo2Src(io_fromDispatch_bits[chEx]);
                iqs_alu_exu[i].io_enq[e].bits.hasDispatchUop = true;

                size_t chLd = 12 + i * 2 + e;
                iqs_ldu[i].io_enq[e].valid = io_fromDispatch_valid[chLd];
                iqs_ldu[i].io_enq[e].bits.disp = trimTo1Src(io_fromDispatch_bits[chLd]);
                iqs_ldu[i].io_enq[e].bits.hasDispatchUop = true;
            }
        }

        // Simultaneous STA + STD enqueue on Dispatch groups 9 ([18..19]) & 10 ([20..21])
        for (size_t s = 0; s < 2; ++s) {
            for (size_t e = 0; e < 2; ++e) {
                size_t chSt = 18 + s * 2 + e;
                bool vld = io_fromDispatch_valid[chSt];
                const auto& srcUop = io_fromDispatch_bits[chSt];

                BackendDispatchUop staUop = trimTo1Src(srcUop);
                iqs_sta[s].io_enq[e].valid = vld && !srcUop.isDropAmocasSta;
                iqs_sta[s].io_enq[e].bits.disp = staUop;
                iqs_sta[s].io_enq[e].bits.hasDispatchUop = true;

                BackendDispatchUop stdUop = srcUop;
                stdUop.srcType[0]           = srcUop.srcType[1];
                stdUop.psrc[0]              = srcUop.psrc[1];
                stdUop.srcState[0]          = srcUop.srcState[1];
                stdUop.srcLoadDependency[0] = srcUop.srcLoadDependency[1];
                stdUop.useRegCache[0]       = srcUop.useRegCache[1];
                stdUop.regCacheIdx[0]       = srcUop.regCacheIdx[1];
                stdUop = trimTo1Src(stdUop);

                iqs_std[s].io_enq[e].valid = vld;
                iqs_std[s].io_enq[e].bits.disp = stdUop;
                iqs_std[s].io_enq[e].bits.hasDispatchUop = true;
            }
        }
    }

    auto wireCommonIQ = [&](auto& iq, size_t chBase, int rcWriteSlot) {
        iq.io_flush        = iqFlushBundle;
        iq.io_wakeupFromIQ = iqWakeups;
        iq.io_wakeupFromWB = wbWakeups;
        iq.io_og0Cancel    = dataPath.io_og0Cancel;
        iq.io_og1Cancel    = dataPath.io_og1Cancel;
        iq.io_ldCancel     = io_ldCancel;
        iq.io_og0Resp[0]   = {dataPath.io_toIntIQ[chBase].og0_failed, false, dataPath.io_toIntIQ[chBase].og0_fuType};
        iq.io_og1Resp[0]   = {dataPath.io_toIntIQ[chBase].og1_failed,
                              dataPath.io_toIntIQ[chBase].og1_finalSuccess,
                              dataPath.io_toIntIQ[chBase].og1_fuType};
        iq.io_deqReady[0]  = dataPath.io_fromIntIQ_ready[chBase];
        if (rcWriteSlot >= 0) {
            iq.io_replaceRCIdx[0] = dataPath.io_toWakeupQueueRCIdx[rcWriteSlot];
        }
    };

    for (size_t i = 0; i < 3; ++i) {
        size_t ch0 = i * 2 + 0;
        size_t ch1 = i * 2 + 1;
        wireCommonIQ(iqs_alu_bju[i], ch0, static_cast<int>(i));
        iqs_alu_bju[i].io_og0Resp[1]  = {dataPath.io_toIntIQ[ch1].og0_failed, false, dataPath.io_toIntIQ[ch1].og0_fuType};
        iqs_alu_bju[i].io_og1Resp[1]  = {dataPath.io_toIntIQ[ch1].og1_failed,
                                         dataPath.io_toIntIQ[ch1].og1_finalSuccess,
                                         dataPath.io_toIntIQ[ch1].og1_fuType};
        iqs_alu_bju[i].io_deqReady[1] = dataPath.io_fromIntIQ_ready[ch1];

        // Uncertain wakeup from CSR (iq 0) & SRT16Divider (iq 1)
        iqs_alu_bju[i].io_wakeupFromExu.valid = false;
        if (i == 0 && csrMod.io_outValidAhead3Cycle) {
            IQWakeupBundle cw{};
            cw.valid = true;
            cw.robIdx = csrMod.io_outRobIdxAhead3Cycle;
            cw.exuIdx = 0;
            cw.wakeupSlot = 1;
            cw.pdest = csrMod.io_outPdestAhead3Cycle;
            cw.rfWen = csrMod.io_outRfWenAhead3Cycle;
            iqs_alu_bju[0].io_wakeupFromExu = {true, cw};
        } else if (i == 1 && divFu.io_outValidAhead3Cycle) {
            const auto& duop = divFu.io_out.bits.uop;
            IQWakeupBundle dw{};
            dw.valid = true;
            dw.robIdx = duop.robIdx;
            dw.exuIdx = 2;
            dw.wakeupSlot = 2;
            dw.pdest = static_cast<uint8_t>(duop.pdest & 0xFFu);
            dw.rfWen = duop.rfWen;
            iqs_alu_bju[1].io_wakeupFromExu = {true, dw};
        }

        iqs_alu_bju[i].evalComb();
    }
    for (size_t i = 0; i < 3; ++i) {
        wireCommonIQ(iqs_alu_exu[i], 6 + i, static_cast<int>(3 + i));
        iqs_alu_exu[i].io_wakeupFromExu.valid = false;
        if (i == 0 && io_wakeupFromF2I.valid) {
            iqs_alu_exu[0].io_wakeupFromExu = {true, io_wakeupFromF2I};
        }
        iqs_alu_exu[i].evalComb();
    }
    for (size_t i = 0; i < 3; ++i) {
        wireCommonIQ(iqs_ldu[i], 9 + i, static_cast<int>(6 + i));
        iqs_ldu[i].io_s0Resp[0] = memS0Resp[i];
        iqs_ldu[i].evalComb();
    }
    for (size_t i = 0; i < 2; ++i) {
        wireCommonIQ(iqs_sta[i], 12 + i, -1);
        iqs_sta[i].io_s0Resp[0] = memS0Resp[3 + i];
        iqs_sta[i].io_s2Resp[0] = {};
        if (io_staFeedback[i].feedbackSlow_valid) {
            IQRespBundle fb{};
            fb.failed       = !io_staFeedback[i].feedbackSlow_hit;
            fb.finalSuccess = io_staFeedback[i].feedbackSlow_hit;
            fb.lqIdx        = io_staFeedback[i].feedbackSlow_lqIdx;
            fb.sqIdx_first_flag  = io_staFeedback[i].feedbackSlow_sqIdx_first_flag;
            fb.sqIdx_second_flag = io_staFeedback[i].feedbackSlow_sqIdx_second_flag;
            fb.sqIdx_value       = io_staFeedback[i].feedbackSlow_sqIdx_value;
            iqs_sta[i].io_s2Resp[0] = {true, fb};
        }
        iqs_sta[i].evalComb();

        wireCommonIQ(iqs_std[i], 14 + i, -1);
        iqs_std[i].io_s0Resp[0] = memS0Resp[5 + i];
        iqs_std[i].io_s2Resp[0] = {};
        if (io_stdFeedback[i].feedbackSlow_valid) {
            IQRespBundle fb{};
            fb.failed       = !io_stdFeedback[i].feedbackSlow_hit;
            fb.finalSuccess = io_stdFeedback[i].feedbackSlow_hit;
            fb.lqIdx        = io_stdFeedback[i].feedbackSlow_lqIdx;
            fb.sqIdx_first_flag  = io_stdFeedback[i].feedbackSlow_sqIdx_first_flag;
            fb.sqIdx_second_flag = io_stdFeedback[i].feedbackSlow_sqIdx_second_flag;
            fb.sqIdx_value       = io_stdFeedback[i].feedbackSlow_sqIdx_value;
            iqs_std[i].io_s2Resp[0] = {true, fb};
        }
        iqs_std[i].evalComb();
    }

    // Export Dispatch ready, IQValidNumVec[0..13], wakeUpToDispatch[0..8], og0Cancel[0..8], & LRQ Wakeup
    if (io_useDispatchPorts) {
        for (size_t i = 0; i < 3; ++i) {
            for (size_t e = 0; e < 2; ++e) {
                io_fromDispatch_ready[i * 2 + e]      = iqs_alu_bju[i].io_enq[e].ready;
                io_fromDispatch_ready[6 + i * 2 + e]  = iqs_alu_exu[i].io_enq[e].ready;
                io_fromDispatch_ready[12 + i * 2 + e] = iqs_ldu[i].io_enq[e].ready;
            }
        }
        for (size_t s = 0; s < 2; ++s) {
            bool combReady = iqs_sta[s].io_enq[0].ready && iqs_std[s].io_enq[0].ready;
            io_fromDispatch_ready[18 + s * 2 + 0] = combReady;
            io_fromDispatch_ready[18 + s * 2 + 1] = combReady;
        }
    }

    for (size_t i = 0; i < 3; ++i) {
        io_IQValidNumVec[i * 2 + 0] = iqs_alu_bju[i].io_validCntDeqVec[0];
        io_IQValidNumVec[i * 2 + 1] = iqs_alu_bju[i].io_validCntDeqVec[1];
        io_IQValidNumVec[6 + i]     = iqs_alu_exu[i].io_validCntDeqVec[0];
        io_IQValidNumVec[9 + i]     = iqs_ldu[i].io_validCntDeqVec[0];
    }
    for (size_t s = 0; s < 2; ++s) {
        io_IQValidNumVec[12 + s] = iqs_sta[s].io_validCntDeqVec[0];
        io_wakeupToLRQ[s]           = iqs_sta[s].io_wakeupToLRQ;
        io_wakeupToLRQCancel[s]     = iqs_sta[s].io_wakeupToLRQCancel;
        io_wakeupToLRQ[2 + s]       = iqs_std[s].io_wakeupToLRQ;
        io_wakeupToLRQCancel[2 + s] = iqs_std[s].io_wakeupToLRQCancel;
    }

    for (size_t w = 0; w < 9; ++w) {
        const auto& wk = (w < 3) ? iqs_alu_bju[w].io_wakeupToIQ[0]
                       : (w < 6) ? iqs_alu_exu[w - 3].io_wakeupToIQ[0]
                                 : iqs_ldu[w - 6].io_wakeupToIQ[0];
        io_wakeUpToDispatch[w] = {
            wk.valid, wk.rfWen, wk.fpWen, wk.vecWen, wk.v0Wen, wk.vlWen,
            wk.pdest, wk.rcIdx, wk.is0Lat, wk.loadDependency
        };
        io_og0CancelToDispatch[w] = dataPath.io_og0Cancel[w];
    }

    if (!in_reset) {
        iq_ready = iqs_alu_bju[0].io_enq[0].ready || iqs_alu_exu[0].io_enq[0].ready;
    }

    for (size_t r = 0; r < 4; ++r) {
        exu_results[r].valid   = io_wbToCtrlFull[r].valid;
        exu_results[r].pdest   = io_wbToCtrlFull[r].pdest;
        exu_results[r].data    = io_wbToCtrlFull[r].data;
        exu_results[r].rob_idx = io_wbToCtrlFull[r].robIdx.value;
    }
}

void IntRegion::posedge() {
    for (auto& iq : iqs_alu_bju) iq.posedge();
    for (auto& iq : iqs_alu_exu) iq.posedge();
    for (auto& iq : iqs_ldu)     iq.posedge();
    for (auto& iq : iqs_sta)     iq.posedge();
    for (auto& iq : iqs_std)     iq.posedge();

    rcTagTable.posedge();
    dataPath.posedge();
    bypassNet.posedge();
    csrMod.posedge();
    fenceFu.posedge();
    divFu.posedge();
    i2fFu.posedge();
    i2vFu.posedge();
    bkuFu.posedge();
    mulFus[0].posedge();
    mulFus[1].posedge();

    if (in_reset) {
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        for (auto& r : og1Extra_regs) r.reset();
        for (auto& p : pipeToALU) p.reset();
        for (auto& p : pipeToBJU) p.reset();
        for (auto& v : toMemValid_regs) v.reset();
        for (auto& b : toMemBits_regs)  b.reset();
        i2fCrossValid_reg.reset();
        i2fCrossBits_reg.reset();
        i2fWakeup_reg.reset();
        delayedOldestRedirValid_reg.reset();
        delayedOldestRedirBits_reg.reset();
    } else {
        flushCopyValid_reg.posedge();
        flushCopyBits_reg.posedge();
        for (auto& r : og1Extra_regs) r.posedge();
        for (auto& p : pipeToALU) p.posedge(false);
        for (auto& p : pipeToBJU) p.posedge(false);
        for (auto& v : toMemValid_regs) v.posedge();
        for (auto& b : toMemBits_regs)  b.posedge();
        i2fCrossValid_reg.posedge();
        i2fCrossBits_reg.posedge();
        i2fWakeup_reg.posedge();
        delayedOldestRedirValid_reg.posedge();
        delayedOldestRedirBits_reg.posedge();
    }
}

size_t IntRegion::getQueueSize() const noexcept {
    size_t sum = 0;
    for (const auto& iq : iqs_alu_bju) sum += iq.io_validCnt;
    for (const auto& iq : iqs_alu_exu) sum += iq.io_validCnt;
    for (const auto& iq : iqs_ldu)     sum += iq.io_validCnt;
    for (const auto& iq : iqs_sta)     sum += iq.io_validCnt;
    for (const auto& iq : iqs_std)     sum += iq.io_validCnt;
    return sum;
}

bool IntRegion::enqueueUop(const DynInstUop& uop, size_t iqIdx) {
    if (in_reset) return false;
    size_t sel = iqIdx % 3;
    auto& iq = iqs_alu_bju[sel];
    iq.io_enq[0].valid = true;
    iq.io_enq[0].bits.hasDispatchUop = false;
    iq.io_enq[0].bits.uop = uop;
    iq.io_enq[0].bits.fuTypeOH = BackendFuTypeOH::fromCommonFuType(uop.fuType);
    iq.evalComb();
    return iq.io_enq[0].ready;
}

uint64_t IntRegion::readPreg(uint8_t preg) const noexcept {
    return dataPath.getIntPregFile().directRead(preg);
}

void IntRegion::writePreg(uint8_t preg, uint64_t data) noexcept {
    dataPath.getIntPregFile().directWrite(preg, data);
}

void IntRegion::flush() {
    RedirectBundle rb{};
    rb.level = RedirectLevel::Flush;
    rb.robIdx = RobPtr{false, 0};
    io_flush.valid = true;
    io_flush.bits = rb;
    evalComb();
}

} // namespace gem5::kmhv3
