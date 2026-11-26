#include "cpu/kmhv3/backend/fp_region.hh"

namespace gem5::kmhv3 {

FpRegion::FpRegion() {
    static constexpr uint64_t kFex0Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Falu) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Fmac) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Fcvt) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::Fcmp) |
                                          BackendFuTypeOH::mask(BackendFuTypeOH::F2v);
    static constexpr uint64_t kFex12Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Falu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Fmac) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::FDivSqrt);
    static constexpr uint64_t kFex3Mask  = BackendFuTypeOH::mask(BackendFuTypeOH::Falu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Fmac);

    static constexpr FuBusyTable::LatEntry kFex0Lat[] = {
        {BackendFuTypeOH::Falu, 1},
        {BackendFuTypeOH::Fcvt, 3},
        {BackendFuTypeOH::Fcmp, 3},
        {BackendFuTypeOH::Fmac, 3},
        {BackendFuTypeOH::F2v,  3}
    };
    static constexpr FuBusyTable::LatEntry kFex123Lat[] = {
        {BackendFuTypeOH::Falu, 1},
        {BackendFuTypeOH::Fmac, 3}
    };

    iqs_fp[0].configurePort(0, kFex0Mask,  16, false, kFex0Lat,   5);
    iqs_fp[1].configurePort(0, kFex12Mask, 17, false, kFex123Lat, 2);
    iqs_fp[2].configurePort(0, kFex12Mask, 18, false, kFex123Lat, 2);
    iqs_fp[3].configurePort(0, kFex3Mask,  19, false, kFex123Lat, 2);

    reset(true);
}

void FpRegion::reset(bool rst) {
    in_reset = rst;
    for (auto& iq : iqs_fp) iq.reset(rst);
    for (auto& f : faluFus) f.reset(rst);
    for (auto& f : fmacFus) f.reset(rst);
    fcvtFu.reset(rst);
    fcmpFu.reset(rst);
    f2vFu.reset(rst);
    fdivFus[0].reset(rst);
    fdivFus[1].reset(rst);

    if (rst) {
        fp_ready = false;
        active_q_ = true;
        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;
        io_fpIQ0DpReady = true;
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        for (auto& r : fpOg1_regs) r.reset();
        for (auto& r : fpBypassData_regs) r.reset();
        for (auto& r : lastFdivFire_regs) r.reset();
        for (auto& p : pipeToFEX) p.reset();
        f2iCrossValid_reg.reset();
        f2iCrossBits_reg.reset();
        f2iWakeup_reg.reset();
        io_fromDispatch_ready.fill(false);
    } else {
        fp_ready = true;
        evalComb();
    }
}

bool FpRegion::computeActiveQ() const noexcept {
    if (in_reset) return true;
    for (size_t i = 0; i < 4; ++i) {
        if (!iqs_fp[i].isIdleForGate()) return true;
    }
    if (flushCopyValid_reg.read()) return true;
    for (size_t i = 0; i < 4; ++i) {
        if (fpOg1_regs[i].read().valid) return true;
        if (pipeToFEX[i].valid()) return true;
        if (faluFus[i].isActive()) return true;
        if (fmacFus[i].isActive()) return true;
    }
    if (lastFdivFire_regs[0].read() || lastFdivFire_regs[1].read()) return true;
    if (fcvtFu.isActive() || fcmpFu.isActive() || f2vFu.isActive()) return true;
    if (fdivFus[0].isActive() || fdivFus[1].isActive()) return true;
    if (f2iCrossValid_reg.read() || f2iWakeup_reg.read().valid) return true;
    if (fpBypassData_regs[0].read() != 0ULL) return true;
    return false;
}

bool FpRegion::hasActiveInputs() const noexcept {
    if (io_toIssueBlock_flush.valid || io_flush.valid || io_toExuBlock_flush.valid) return true;
    if (io_useDispatchPorts) {
        for (size_t ch = 0; ch < 8; ++ch) {
            if (io_fromDispatch_valid[ch]) return true;
        }
    } else {
        for (size_t i = 0; i < 4; ++i) {
            if (iqs_fp[i].io_enq[0].valid || iqs_fp[i].io_enq[1].valid) return true;
        }
    }
    if (io_fromI2FWb.valid || io_fromI2FWakeup.valid) return true;
    for (size_t m = 0; m < 3; ++m) {
        if (io_fromLduFpWb[m].valid) return true;
    }
    if (io_fromVfFpWb[0].valid || io_fromVfFpWb[1].valid) return true;
    return false;
}

void FpRegion::evalComb() {
    if (!in_reset && !active_q_ && !eval_dirty_ && !hasActiveInputs()) {
        io_stdFpRdata[0] = fpRegFile.evalReadPortOnly(12, io_stdFpRaddr[0]);
        io_stdFpRdata[1] = fpRegFile.evalReadPortOnly(13, io_stdFpRaddr[1]);
        if (!outputs_clean_) {
            io_fpIQOut.fill({});
            io_fpExuBypassOut.fill({});
            io_toIntF2IWb = {};
            io_toVecF2VWb = {};
            io_toIntF2IWakeup = {};
            io_toFpPreg.fill({});
            io_wbToCtrlFull.fill({});
            io_wakeUpToDispatch.fill({});
            io_IQValidNumVec.fill(0);
            for (size_t i = 0; i < 4; ++i) {
                iqs_fp[i].io_enq[0].ready = true;
                iqs_fp[i].io_enq[1].ready = true;
                iqs_fp[i].io_deqIssue[0].valid = false;
                iqs_fp[i].io_wakeupToIQ[0] = {};
                iqs_fp[i].io_validCntDeqVec[0] = 0;
                iqs_fp[i].io_intWbBusyOut[0] = 0;
                iqs_fp[i].io_fpWbBusyOut[0] = 0;
            }
            outputs_clean_ = true;
        }
        if (io_useDispatchPorts) {
            io_fromDispatch_ready.fill(true);
        }
        fp_ready = true;
        idle_skipped_comb_ = true;
        return;
    }
    eval_dirty_ = true;
    idle_skipped_comb_ = false;
    outputs_clean_ = false;

    if (in_reset) {
        fp_ready = false;
    }

    // ------------------------------------------------------------------------
    // 0. 1-cycle flushCopyReg + effective ExuBlock flush (Region.scala:163,400)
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

    Valid<BackendRedirect> effExuFlush = io_toExuBlock_flush.valid ? io_toExuBlock_flush : flushCopy;
    Valid<RedirectBundle> iqFlushBundle{flushCopy.valid, flushCopy.bits.toRedirectBundle()};
    Valid<RedirectBundle> exuFlushBundle{effExuFlush.valid, effExuFlush.bits.toRedirectBundle()};

    // ------------------------------------------------------------------------
    // 1. Evaluate E0 Functional Units from pipeToFEX[0..3] (NO extra WB reg!)
    // ------------------------------------------------------------------------
    std::array<Valid<ExuOutputBundle>, 4> fexOut{};
    std::array<bool, 4> fexInReady{true, true, true, true};
    std::array<bool, 4> fexRightOutFire{};
    for (size_t i = 0; i < 4; ++i) fexRightOutFire[i] = pipeToFEX[i].valid();

    for (size_t i = 0; i < 4; ++i) {
        bool e0Valid = pipeToFEX[i].valid();
        const auto& e0P = pipeToFEX[i].bits();
        if (e0Valid && effExuFlush.valid && robNeedFlush(e0P.exuIn.uop.robIdx, effExuFlush.bits)) {
            e0Valid = false;
        }
        uint64_t foh = e0P.fuTypeOH;
        uint8_t fmt  = e0P.hasDisp ? e0P.disp.fpu_fmt : 0u;
        uint8_t rm   = e0P.hasDisp ? e0P.disp.fpu_rm  : 0u;

        faluFus[i].io_flush    = exuFlushBundle;
        faluFus[i].io_fpuFmt   = fmt;
        faluFus[i].io_fpuRm    = rm;
        faluFus[i].io_csrFrm   = io_frm;
        faluFus[i].io_in.valid = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Falu)) != 0);
        faluFus[i].io_in.bits  = e0P.exuIn;
        faluFus[i].io_out.ready = true;
        faluFus[i].evalComb();

        fmacFus[i].io_flush    = exuFlushBundle;
        fmacFus[i].io_fpuFmt   = fmt;
        fmacFus[i].io_fpuRm    = rm;
        fmacFus[i].io_csrFrm   = io_frm;
        fmacFus[i].io_in.valid = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Fmac)) != 0);
        fmacFus[i].io_in.bits  = e0P.exuIn;
        fmacFus[i].io_out.ready = true;
        fmacFus[i].evalComb();

        if (fmacFus[i].io_out.valid) {
            fexOut[i] = {true, fmacFus[i].io_out.bits};
        } else if (faluFus[i].io_out.valid) {
            fexOut[i] = {true, faluFus[i].io_out.bits};
        }

        if (i == 0) {
            fcvtFu.io_flush    = exuFlushBundle;
            fcvtFu.io_fpuFmt   = fmt;
            fcvtFu.io_fpuRm    = rm;
            fcvtFu.io_csrFrm   = io_frm;
            fcvtFu.io_in.valid = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Fcvt)) != 0);
            fcvtFu.io_in.bits  = e0P.exuIn;
            fcvtFu.io_out.ready = io_fromIntF2IReady;
            fcvtFu.evalComb();

            // FCMP / FCLASS (FCMP.sv: CertainLatency(0, extraValue = 3) = 3 cycles)
            bool isFcmp = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::Fcmp)) != 0);
            fcmpFu.io_flush    = exuFlushBundle;
            fcmpFu.io_fpuFmt   = fmt;
            fcmpFu.io_in.valid = isFcmp;
            fcmpFu.io_in.bits  = e0P.exuIn;
            fcmpFu.io_out.ready = io_fromIntF2IReady;
            fcmpFu.evalComb();

            bool isF2v = pipeToFEX[i].valid() && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::F2v)) != 0);
            f2vFu.io_flush    = exuFlushBundle;
            f2vFu.io_in.valid = isF2v;
            f2vFu.io_in.bits  = e0P.exuIn;
            f2vFu.io_out.ready = true;
            f2vFu.evalComb();

            if (fcvtFu.io_out.valid && !fexOut[0].valid) {
                fexOut[0] = {true, fcvtFu.io_out.bits};
            } else if (fcmpFu.io_out.valid && !fexOut[0].valid) {
                fexOut[0] = {true, fcmpFu.io_out.bits};
            } else if (f2vFu.io_out.valid && !fexOut[0].valid) {
                fexOut[0] = {true, f2vFu.io_out.bits};
            }
        } else if (i == 1 || i == 2) {
            size_t dIdx = i - 1;
            bool isFdiv = e0Valid && ((foh & BackendFuTypeOH::mask(BackendFuTypeOH::FDivSqrt)) != 0);
            fdivFus[dIdx].io_flush    = exuFlushBundle;
            fdivFus[dIdx].io_fpuFmt   = fmt;
            fdivFus[dIdx].io_fpuRm    = rm;
            fdivFus[dIdx].io_csrFrm   = io_frm;
            // ExeUnit.scala:268: certain-latency Falu/Fmac has priority over uncertain FdivSqrt!
            fdivFus[dIdx].io_in.valid = isFdiv;
            fdivFus[dIdx].io_in.bits  = e0P.exuIn;
            fdivFus[dIdx].io_out.ready = !fexOut[i].valid;
            fdivFus[dIdx].evalComb();

            bool e0Hold = isFdiv && !fdivFus[dIdx].io_in.ready;
            fexInReady[i]      = !e0Hold;
            fexRightOutFire[i] = pipeToFEX[i].valid() && !e0Hold;

            if (fdivFus[dIdx].io_out.valid && !fexOut[i].valid) {
                fexOut[i] = {true, fdivFus[dIdx].io_out.bits};
            }
        }
    }

    // Combinational Cross-Region F2I DataOut (E3) & F2IWakeupOut (E0) (ExuBlock.scala:72-77,89-93)
    io_toIntF2IWb = {};
    if (fexOut[0].valid && fexOut[0].bits.uop.rfWen) {
        io_toIntF2IWb = {true, fexOut[0].bits};
    }
    io_toVecF2VWb = {};
    if (fexOut[0].valid && (fexOut[0].bits.uop.vecWen || fexOut[0].bits.uop.v0Wen)) {
        io_toVecF2VWb = {true, fexOut[0].bits};
    }
    io_toIntF2IWakeup = {};
    {
        bool fex0E0Valid = pipeToFEX[0].valid();
        const auto& fex0E0 = pipeToFEX[0].bits();
        if (fex0E0Valid && effExuFlush.valid && robNeedFlush(fex0E0.exuIn.uop.robIdx, effExuFlush.bits)) {
            fex0E0Valid = false;
        }
        if (fex0E0Valid && fex0E0.exuIn.uop.rfWen) {
            io_toIntF2IWakeup.valid      = true;
            io_toIntF2IWakeup.robIdx     = fex0E0.exuIn.uop.robIdx;
            io_toIntF2IWakeup.exuIdx     = 6; // ALU3 (needDataFromF2I)
            io_toIntF2IWakeup.wakeupSlot = 4; // fromExus[3] -> es = 4
            io_toIntF2IWakeup.pdest      = static_cast<uint8_t>(fex0E0.exuIn.uop.pdest & 0xFFu);
            io_toIntF2IWakeup.rfWen      = true;
        }
    }

    // ------------------------------------------------------------------------
    // 2. FpWbDataPath (RealWBCollideChecker_1.sv -> io_toFpPreg[0..7] & wbToCtrl[16..19])
    // ------------------------------------------------------------------------
    bool p0_fex0_rdy = true, p0_i2f_rdy = true;
    RealWBArbiter2::Entry p0_in0{
        fexOut[0].valid && fexOut[0].bits.uop.fpWen,
        false, true, false, false, false,
        static_cast<uint8_t>(fexOut[0].bits.uop.pdest & 0xFFu),
        fexOut[0].bits.data, 0ULL
    };
    RealWBArbiter2::Entry p0_in1{
        io_fromI2FWb.valid && io_fromI2FWb.bits.uop.fpWen,
        false, true, false, false, false,
        static_cast<uint8_t>(io_fromI2FWb.bits.uop.pdest & 0xFFu),
        io_fromI2FWb.bits.data, 0ULL
    };
    auto p0_win = RealWBArbiter2::arbitrate(p0_in0, p0_in1, p0_fex0_rdy, p0_i2f_rdy);
    (void)p0_fex0_rdy;
    (void)p0_i2f_rdy;

    io_toFpPreg[0] = {p0_win.valid, p0_win.pdest, p0_win.data};
    for (size_t i = 1; i <= 3; ++i) {
        bool wen = fexOut[i].valid && fexOut[i].bits.uop.fpWen;
        io_toFpPreg[i] = {wen, static_cast<uint8_t>(fexOut[i].bits.uop.pdest & 0xFFu), fexOut[i].bits.data};
    }
    for (size_t m = 0; m < 2; ++m) {
        bool wen = io_fromLduFpWb[m].valid && io_fromLduFpWb[m].bits.uop.fpWen;
        io_toFpPreg[4 + m] = {wen, static_cast<uint8_t>(io_fromLduFpWb[m].bits.uop.pdest & 0xFFu), io_fromLduFpWb[m].bits.data};
    }
    bool p6_ldu2_rdy = true, p6_vf0_rdy = true;
    RealWBArbiter2::Entry p6_in0{
        io_fromLduFpWb[2].valid && io_fromLduFpWb[2].bits.uop.fpWen,
        false, true, false, false, false,
        static_cast<uint8_t>(io_fromLduFpWb[2].bits.uop.pdest & 0xFFu),
        io_fromLduFpWb[2].bits.data, 0ULL
    };
    RealWBArbiter2::Entry p6_in1{
        io_fromVfFpWb[0].valid && io_fromVfFpWb[0].bits.uop.fpWen,
        false, true, false, false, false,
        static_cast<uint8_t>(io_fromVfFpWb[0].bits.uop.pdest & 0xFFu),
        io_fromVfFpWb[0].bits.data, 0ULL
    };
    auto p6_win = RealWBArbiter2::arbitrate(p6_in0, p6_in1, p6_ldu2_rdy, p6_vf0_rdy);
    (void)p6_ldu2_rdy;
    (void)p6_vf0_rdy;
    io_toFpPreg[6] = {p6_win.valid, p6_win.pdest, p6_win.data};
    io_toFpPreg[7] = {
        io_fromVfFpWb[1].valid && io_fromVfFpWb[1].bits.uop.fpWen,
        static_cast<uint8_t>(io_fromVfFpWb[1].bits.uop.pdest & 0xFFu),
        io_fromVfFpWb[1].bits.data
    };

    fpRegFile.writePorts = io_toFpPreg;

    for (size_t i = 0; i < 4; ++i) {
        BackendWriteBackRobPort wb{};
        if (fexOut[i].valid) {
            wb.valid  = true;
            wb.robIdx = fexOut[i].bits.uop.robIdx;
            wb.data   = fexOut[i].bits.data;
            wb.pdest  = static_cast<uint8_t>(fexOut[i].bits.uop.pdest & 0xFFu);
            wb.rfWen  = fexOut[i].bits.uop.rfWen;
            wb.fpWen  = fexOut[i].bits.uop.fpWen;
            wb.vecWen = fexOut[i].bits.uop.vecWen;
            wb.v0Wen  = fexOut[i].bits.uop.v0Wen;
            wb.fflags = fexOut[i].bits.fflags & 0x1Fu;
            // ExeUnit.scala:421 & ExeUnitImp_9/10/12.sv: wflags := fu.io.out.bits.ctrl.fpu.wflags (F2v has no fpu ctrl)
            bool isF2vOut = (i == 0) && f2vFu.io_out.valid && !fmacFus[0].io_out.valid &&
                            !faluFus[0].io_out.valid && !fcvtFu.io_out.valid && !fcmpFu.io_out.valid;
            wb.wflags = !isF2vOut && fexOut[i].bits.uop.fpu_wflags;
        }
        io_wbToCtrlFull[i] = wb;
        bool i2fOnFex0 = (i == 0) && io_fromI2FWb.valid && io_fromI2FWb.bits.uop.fpWen;
        bool fexFpValid = (fexOut[i].valid && fexOut[i].bits.uop.fpWen) || i2fOnFex0;
        uint8_t fexFpPdest = i2fOnFex0
            ? static_cast<uint8_t>(io_fromI2FWb.bits.uop.pdest & 0xFFu)
            : static_cast<uint8_t>(fexOut[i].bits.uop.pdest & 0xFFu);
        uint64_t fexFpData = i2fOnFex0 ? io_fromI2FWb.bits.data : fexOut[i].bits.data;
        io_fpExuBypassOut[i] = {fexFpValid, false, fexFpPdest, fexFpData};
    }

    // ------------------------------------------------------------------------
    // 3. FpPregFile Read (OG0) + FpBypassNetwork (OG1 -> pipeToFEX[0..3])
    // ------------------------------------------------------------------------
    for (size_t i = 0; i < 4; ++i) {
        iqs_fp[i].presentDeqOutputs();
        const auto& ext = iqs_fp[i].io_deqExtra[0];
        fpRegFile.raddr[i * 3 + 0] = ext.psrc[0];
        fpRegFile.raddr[i * 3 + 1] = ext.psrc[1];
        fpRegFile.raddr[i * 3 + 2] = ext.psrc[2];
    }
    fpRegFile.raddr[12] = io_stdFpRaddr[0];
    fpRegFile.raddr[13] = io_stdFpRaddr[1];
    fpRegFile.evalComb();

    io_stdFpRdata[0] = fpRegFile.rdata[12];
    io_stdFpRdata[1] = fpRegFile.rdata[13];

    // Update 7-source FP bypass data registers (0..3 = FEX0..3, 4..6 = LDU0..2; BypassNetwork.scala:103-117)
    // ExeUnit.scala:320-335 + BypassNetwork.scala:111: FEX0 muxes I2FDataIn & removes clock gate!
    std::array<uint64_t, 7> fpForwardData{};
    for (size_t i = 0; i < 4; ++i) {
        bool i2fOnFex0 = (i == 0) && io_fromI2FWb.valid && io_fromI2FWb.bits.uop.fpWen;
        fpForwardData[i] = i2fOnFex0 ? io_fromI2FWb.bits.data : fexOut[i].bits.data;
        fpBypassData_regs[i].update(fpForwardData[i], (i == 0) ? true : fexOut[i].valid);
    }
    for (size_t m = 0; m < 3; ++m) {
        fpForwardData[4 + m] = io_fromLduFpWb[m].bits.data;
        fpBypassData_regs[4 + m].update(io_fromLduFpWb[m].bits.data, io_fromLduFpWb[m].valid);
    }

    // Evaluate OG1 -> E0 pipeToFEX[0..3]
    for (size_t i = 0; i < 4; ++i) {
        const auto& og1 = fpOg1_regs[i].read();
        FpPipePayload nextE0{};
        nextE0.exuIn.uop = og1.uop;
        if (og1.hasDisp) nextE0.exuIn.uop.fpu_wflags = og1.disp.fpu_wflags;
        nextE0.disp      = og1.disp;
        nextE0.hasDisp   = og1.hasDisp;
        nextE0.fuTypeOH  = og1.fuType;

        for (size_t k = 0; k < 3; ++k) {
            uint8_t ds = og1.dataSources[k];
            uint8_t es = og1.exuSources[k] & 0xFu;
            uint8_t oh = (es >= 1 && es <= 7) ? static_cast<uint8_t>(1u << (es - 1)) : 0u;

            uint64_t val = 0ULL;
            if (DataSourceEnc::readForward(ds)) {
                for (size_t b = 0; b < 7; ++b) {
                    if ((oh >> b) & 1u) val |= fpForwardData[b];
                }
            } else if (DataSourceEnc::readBypass(ds)) {
                for (size_t b = 0; b < 7; ++b) {
                    if ((oh >> b) & 1u) val |= fpBypassData_regs[b].read();
                }
            } else if (DataSourceEnc::readRegOH(ds)) {
                val = fpRegFile.rdata[i * 3 + k];
            }
            nextE0.exuIn.src[k] = val;
        }

        bool ldKill = loadShouldCancel(og1.loadDependency, io_ldCancel);
        bool flKill = og1.valid && flushCopy.valid && robNeedFlush(og1.uop.robIdx, flushCopy.bits);
        bool og1UncFail = false;
        if (i == 1 || i == 2) {
            size_t dIdx = i - 1;
            bool isUnc = (og1.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::FDivSqrt)) != 0;
            bool fdivRdy = fdivFus[dIdx].io_in.ready && fexInReady[i] && !ldKill;
            og1UncFail = og1.valid && isUnc && (!fdivRdy || lastFdivFire_regs[dIdx].read());
            lastFdivFire_regs[dIdx].write(og1.valid && isUnc && !og1UncFail && !flKill);
        }
        pipeToFEX[i].evalComb(og1.valid && !og1UncFail, nextE0, fexInReady[i], fexRightOutFire[i], ldKill || flKill);

        // Latch OG0 -> OG1 for next cycle
        const auto& iss = iqs_fp[i].io_deqIssue[0];
        const auto& ext = iqs_fp[i].io_deqExtra[0];
        io_fpIQOut[i].valid  = iss.valid;
        io_fpIQOut[i].fuType = iss.fuType;
        io_fpIQOut[i].robIdx = iss.robIdx;
        io_fpIQOut[i].rfWen  = iss.rfWen;
        io_fpIQOut[i].fpWen  = iss.fpWen;
        io_fpIQOut[i].vecWen = iss.vecWen;
        io_fpIQOut[i].v0Wen  = iss.v0Wen;

        bool fpDpReady = (i == 0) ? io_fpIQ0DpReady : true;
        bool s0Fire = iss.valid && fpDpReady;
        FpOg1Entry nxtOg1{};
        bool og0LdKill = loadShouldCancel(iss.loadDependency, io_ldCancel);
        bool og0FlKill = iss.valid && flushCopy.valid && robNeedFlush(iss.robIdx, flushCopy.bits);
        nxtOg1.valid = s0Fire && !og0LdKill && !og0FlKill;
        nxtOg1.uop   = iqs_fp[i].io_deqUop[0];
        nxtOg1.disp  = ext.disp;
        nxtOg1.hasDisp = ext.hasDisp;
        nxtOg1.fuType = iss.fuType;
        for (size_t k = 0; k < 3; ++k) {
            nxtOg1.dataSources[k] = ext.dataSources[k];
            nxtOg1.exuSources[k]  = ext.exuSources[k];
            nxtOg1.rfData[k]      = fpRegFile.rdata[i * 3 + k];
            nxtOg1.loadDependency[k] = static_cast<uint8_t>((iss.loadDependency[k] << 1) & 0x3u);
        }
        fpOg1_regs[i].write(nxtOg1);
    }

    // ------------------------------------------------------------------------
    // 4. Wakeups + Dispatch Enqueue + Evaluate all 4 FpIQs
    // ------------------------------------------------------------------------
    for (size_t i = 0; i < 4; ++i) {
        iqs_fp[i].io_flush    = iqFlushBundle;
        iqs_fp[i].io_ldCancel = io_ldCancel;
        iqs_fp[i].presentWakeupOutputs();
    }
    std::array<IQWakeupBundle, 16> iqWakeups{};
    for (size_t i = 0; i < 4; ++i) {
        iqWakeups[i] = iqs_fp[i].io_wakeupToIQ[0];
        iqWakeups[i].wakeupSlot = static_cast<uint8_t>(1 + i); // slots 1..4 -> FEX0..3
    }
    for (size_t m = 0; m < 3; ++m) {
        iqWakeups[4 + m] = io_wakeupFromLdu[m];
        iqWakeups[4 + m].wakeupSlot = static_cast<uint8_t>(5 + m); // slots 5..7 -> LDU0..2
    }
    // IssueQueue.scala:854-861: I2FWakeupIn enters iqs_fp[0].wakeupQueues[0].enqAppend (lat = 0)

    // IssueQueue.scala:388-401 & IssueQueueFalu*.sv: FpScheduler IQs have zero wakeupFromWB ports!
    std::array<WBWakeupBundle, 16> wbWakeups{};

    for (size_t i = 0; i < 4; ++i) {
        if (io_useDispatchPorts) {
            for (size_t e = 0; e < 2; ++e) {
                size_t ch = i * 2 + e;
                iqs_fp[i].io_enq[e].valid = io_fromDispatch_valid[ch];
                BackendDispatchUop d = io_fromDispatch_bits[ch];
                d.srcType[3] = 0; d.srcState[3] = true;
                d.srcType[4] = 0; d.srcState[4] = true;
                iqs_fp[i].io_enq[e].bits.disp = d;
                iqs_fp[i].io_enq[e].bits.hasDispatchUop = true;
            }
        }

        iqs_fp[i].io_flush = iqFlushBundle;
        iqs_fp[i].io_wakeupFromIQ = iqWakeups;
        iqs_fp[i].io_wakeupFromWB = wbWakeups;
        iqs_fp[i].io_ldCancel = io_ldCancel;
        bool fpDpReady = (i == 0) ? io_fpIQ0DpReady : true;
        iqs_fp[i].io_deqReady[0] = fpDpReady;

        // I2F E0 wakeup on FEX0 (iq 0) & Uncertain FdivSqrt wakeup on FEX1/2 (iq 1..2)
        iqs_fp[i].io_wakeupFromExu.valid = false;
        if (i == 0 && io_fromI2FWakeup.valid) {
            iqs_fp[0].io_wakeupFromExu = io_fromI2FWakeup;
        } else if ((i == 1 || i == 2) && fdivFus[i - 1].io_outValidAhead3Cycle) {
            const auto& duop = fdivFus[i - 1].io_out.bits.uop;
            IQWakeupBundle dw{};
            dw.valid = true;
            dw.robIdx = duop.robIdx;
            dw.exuIdx = static_cast<uint8_t>(16 + i);
            dw.wakeupSlot = static_cast<uint8_t>(1 + i);
            dw.pdest = static_cast<uint8_t>(duop.pdest & 0xFFu);
            dw.fpWen = duop.fpWen;
            iqs_fp[i].io_wakeupFromExu = {true, dw};
        }

        // DataPath_1.sv:2360-2380, 6160-6164: og0resp_failed = valid & ~ready_0; og1resp_failed = og1FailedVec2
        bool og0Fail = iqs_fp[i].io_deqIssue[0].valid && !fpDpReady;
        bool og1Unc = false;
        if (i == 1 || i == 2) {
            size_t dIdx = i - 1;
            const auto& curOg1 = fpOg1_regs[i].read();
            bool isUnc = (curOg1.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::FDivSqrt)) != 0;
            bool fdivRdy = fdivFus[dIdx].io_in.ready && fexInReady[i] &&
                           !loadShouldCancel(curOg1.loadDependency, io_ldCancel);
            og1Unc = curOg1.valid && isUnc && (!fdivRdy || lastFdivFire_regs[dIdx].read());
        }
        bool og1Fail = (i == 1 || i == 2) ? og1Unc : (fpOg1_regs[i].read().valid && !fexInReady[i]);
        iqs_fp[i].io_og0Resp[0] = {og0Fail, false, iqs_fp[i].io_deqIssue[0].fuType};
        iqs_fp[i].io_og1Resp[0] = {og1Fail, fpOg1_regs[i].read().valid && !og1Fail, fpOg1_regs[i].read().fuType};
        iqs_fp[i].evalComb();
        if (i == 1 || i == 2) {
            fdivFus[i - 1].setWakeupSuccess(iqs_fp[i].io_wakeupFromExu_ready);
        }

        if (io_useDispatchPorts) {
            io_fromDispatch_ready[i * 2 + 0] = iqs_fp[i].io_enq[0].ready;
            io_fromDispatch_ready[i * 2 + 1] = iqs_fp[i].io_enq[1].ready;
        }

        const auto& wkOut = iqs_fp[i].io_wakeupToIQ[0];
        io_wakeUpToDispatch[i] = {
            wkOut.valid, wkOut.rfWen, wkOut.fpWen, wkOut.vecWen, wkOut.v0Wen, wkOut.vlWen,
            wkOut.pdest, wkOut.rcIdx, wkOut.is0Lat, wkOut.loadDependency
        };
        io_IQValidNumVec[i] = iqs_fp[i].io_validCntDeqVec[0];
    }

    if (!in_reset) {
        fp_ready = iqs_fp[0].io_enq[0].ready || iqs_fp[1].io_enq[0].ready;
    }
}

void FpRegion::posedge() {
    if (!in_reset && idle_skipped_comb_ && !eval_dirty_) {
        fpRegFile.posedgeReadPortOnly(12);
        fpRegFile.posedgeReadPortOnly(13);
        idle_skipped_comb_ = false;
        return;
    }
    for (auto& iq : iqs_fp) iq.posedge();
    fpRegFile.posedge(in_reset);
    for (auto& f : faluFus) f.posedge();
    for (auto& f : fmacFus) f.posedge();
    fcvtFu.posedge();
    fcmpFu.posedge();
    f2vFu.posedge();
    fdivFus[0].posedge();
    fdivFus[1].posedge();

    if (in_reset) {
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        for (auto& r : fpOg1_regs) r.reset();
        for (auto& r : fpBypassData_regs) r.reset();
        for (auto& r : lastFdivFire_regs) r.reset();
        for (auto& p : pipeToFEX) p.reset();
        f2iCrossValid_reg.reset();
        f2iCrossBits_reg.reset();
        f2iWakeup_reg.reset();
    } else {
        flushCopyValid_reg.posedge();
        flushCopyBits_reg.posedge();
        for (auto& r : fpOg1_regs) r.posedge();
        for (auto& r : fpBypassData_regs) r.posedge();
        for (auto& r : lastFdivFire_regs) r.posedge();
        for (auto& p : pipeToFEX) p.posedge(false);
        f2iCrossValid_reg.posedge();
        f2iCrossBits_reg.posedge();
        f2iWakeup_reg.posedge();
    }
    if (in_reset) {
        active_q_ = true;
        outputs_clean_ = false;
    } else {
        active_q_ = computeActiveQ();
    }
    eval_dirty_ = false;
    idle_skipped_comb_ = false;
}

bool FpRegion::enqueueUop(const DynInstUop& uop, size_t iqIdx) {
    if (in_reset) return false;
    eval_dirty_ = true;
    idle_skipped_comb_ = false;
    outputs_clean_ = false;
    auto& iq = iqs_fp[iqIdx & 3u];
    iq.io_enq[0].valid = true;
    iq.io_enq[0].bits.hasDispatchUop = false;
    iq.io_enq[0].bits.uop = uop;
    iq.io_enq[0].bits.fuTypeOH = BackendFuTypeOH::fromCommonFuType(uop.fuType);
    iq.evalComb();
    return iq.io_enq[0].ready;
}

uint64_t FpRegion::readPreg(uint8_t preg) const noexcept {
    return fpRegFile.directRead(preg);
}

void FpRegion::writePreg(uint8_t preg, uint64_t data) noexcept {
    fpRegFile.directWrite(preg, data);
}

void FpRegion::flush() {
    RedirectBundle rb{};
    rb.level = RedirectLevel::Flush;
    rb.robIdx = RobPtr{false, 0};
    io_flush.valid = true;
    io_flush.bits = rb;
    evalComb();
}

} // namespace gem5::kmhv3
