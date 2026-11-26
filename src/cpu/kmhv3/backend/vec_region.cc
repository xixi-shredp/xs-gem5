#include "cpu/kmhv3/backend/vec_region.hh"

namespace gem5::kmhv3 {

namespace {

// MaskExtractor.sv: expand packed element mask bits into 16-bit byte-level mask
inline uint16_t extractByteMask16(uint16_t maskIn, uint8_t vsew) noexcept {
    switch (vsew & 0x7u) {
    case 0u:
        return maskIn;
    case 1u: {
        uint16_t out = 0;
        for (size_t i = 0; i < 8; ++i) {
            if ((maskIn >> i) & 1u) out |= static_cast<uint16_t>(0x3u << (i * 2));
        }
        return out;
    }
    case 2u: {
        uint16_t out = 0;
        for (size_t i = 0; i < 4; ++i) {
            if ((maskIn >> i) & 1u) out |= static_cast<uint16_t>(0xFu << (i * 4));
        }
        return out;
    }
    case 3u: {
        uint16_t out = 0;
        if (maskIn & 0x1u) out |= 0x00FFu;
        if (maskIn & 0x2u) out |= 0xFF00u;
        return out;
    }
    default:
        return 0u;
    }
}

// BypassNetwork.sv:2284-2408, 5664-5673: compute 16-bit vpu_maskVecGen (Vec(2, UInt(8.W)))
inline uint16_t computeMaskVecGen(uint64_t fuType, uint16_t fuOpType, bool vm,
                                  uint8_t vsew, uint8_t vuopIdx,
                                  const Vec128& originSrc3,
                                  uint64_t vmaskLo, uint64_t vmaskHi) noexcept {
    using uint128_t = unsigned __int128;
    constexpr uint64_t kVecMemMask =
        BackendFuTypeOH::mask(BackendFuTypeOH::Vldu) |
        BackendFuTypeOH::mask(BackendFuTypeOH::Vstu) |
        BackendFuTypeOH::mask(BackendFuTypeOH::Vsegldu) |
        BackendFuTypeOH::mask(BackendFuTypeOH::Vsegstu);

    uint128_t srcMask = 0;
    bool isVipuZeroCase = ((fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Vipu)) != 0) &&
                          (((fuOpType >> 7) & 0x3u) == 1u) &&
                          (((fuOpType & 0x3Fu) == 0x04u) || ((fuOpType & 0x3Fu) == 0x14u));
    if ((fuType & kVecMemMask) != 0 || ((fuType & ~kVecMemMask) != 0)) {
        // Note: in BypassNetwork.sv, VFEX0..1 use vpu_vm ? ~0 : originSrc3 (unless vipu mask op),
        // and VLSU0..1 use vpu_vm ? ~0 : originSrc3 when fuType is Vldu/Vstu/Vsegldu/Vsegstu else vpu_vmask.
        bool useOriginOrOnes = ((fuType & kVecMemMask) != 0) ||
                               ((fuType & (BackendFuTypeOH::mask(BackendFuTypeOH::VialuF) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vimac) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vppu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vipu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfalu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfma) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfdiv) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfcvt))) != 0);
        if (!useOriginOrOnes) {
            srcMask = (static_cast<uint128_t>(vmaskHi) << 64) | static_cast<uint128_t>(vmaskLo);
        } else if (isVipuZeroCase) {
            srcMask = 0;
        } else if (vm) {
            srcMask = ~static_cast<uint128_t>(0);
        } else {
            srcMask = (static_cast<uint128_t>(originSrc3.hi) << 64) | static_cast<uint128_t>(originSrc3.lo);
        }
    }

    uint8_t idx = vuopIdx & 0x7u;
    switch (vsew & 0x7u) {
    case 0u: { // e8: 16 bits -> [15:8] and [7:0]
        return static_cast<uint16_t>((srcMask >> (idx * 16)) & 0xFFFFu);
    }
    case 1u: { // e16: 8 bits -> hi4 in [11:8], lo4 in [3:0]
        uint16_t m8 = static_cast<uint16_t>((srcMask >> (idx * 8)) & 0xFFu);
        return static_cast<uint16_t>(((m8 & 0xF0u) << 4) | (m8 & 0x0Fu));
    }
    case 2u: { // e32: 4 bits -> hi2 in [9:8], lo2 in [1:0]
        uint16_t m4 = static_cast<uint16_t>((srcMask >> (idx * 4)) & 0xFu);
        return static_cast<uint16_t>(((m4 & 0xCu) << 6) | (m4 & 0x3u));
    }
    case 3u: { // e64: 2 bits -> hi1 in [8], lo1 in [0]
        uint16_t m2 = static_cast<uint16_t>((srcMask >> (idx * 2)) & 0x3u);
        return static_cast<uint16_t>(((m2 & 0x2u) << 7) | (m2 & 0x1u));
    }
    default:
        return 0u;
    }
}

} // namespace

void VecRegion::VldMergeUnit::evalComb(const VecMemWritebackBundle& wb, uint8_t csrVstart,
                                       const Valid<BackendRedirect>& flush) {
    using uint128_t = unsigned __int128;

    // 1. Compute combinational output from registered wbReg
    out_valid   = valid_reg.read();
    const auto& r = bits_reg.read();
    out_pdest   = r.pdest & 0x7Fu;
    out_pdestVl = r.pdestVl & 0x1Fu;
    out_vecWen  = r.vecWen;
    out_v0Wen   = r.v0Wen;
    out_vlWen   = r.vlWen;
    out_vlData  = r.vlData;

    if (r.vlWen) {
        out_vecData = r.vecData;
        out_v0Data  = r.vecData;
    } else {
        uint8_t eew = r.isIndexed ? (r.vsew & 0x7u) : (r.veew & 0x3u);
        uint8_t sh  = (eew <= 3u) ? eew : 0u;
        uint8_t startBytes = static_cast<uint8_t>((static_cast<uint16_t>(r.vstart) << sh) & 0xFFu);
        uint8_t vlBytes    = static_cast<uint8_t>((static_cast<uint16_t>(r.vl)     << sh) & 0xFFu);

        auto contLow1s = [](uint8_t n) noexcept -> uint128_t {
            if (n == 0u) return 0;
            if (n >= 128u) return ~static_cast<uint128_t>(0);
            return (static_cast<uint128_t>(1) << n) - 1;
        };
        uint128_t bodyEn = (~contLow1s(startBytes)) & contLow1s(vlBytes);
        uint128_t tailEn = ~contLow1s(vlBytes);

        uint8_t vdIdx = r.vdIdxInField & 0x7u;
        uint16_t bodyEnInVd = static_cast<uint16_t>((bodyEn >> (vdIdx * 16)) & 0xFFFFu);
        uint16_t tailEnInVd = static_cast<uint16_t>((tailEn >> (vdIdx * 16)) & 0xFFFFu);

        uint16_t maskUsed = r.vm ? 0xFFFFu : static_cast<uint16_t>(r.vmask_lo & 0xFFFFu);
        uint16_t extMask  = extractByteMask16(maskUsed, eew);
        uint16_t maskOff  = static_cast<uint16_t>(~extMask);
        bool ta = r.isMasked || r.vta;

        bool beginGeEnd = (r.vstart >= r.vl);
        uint16_t activeEn   = beginGeEnd ? 0u : static_cast<uint16_t>(bodyEnInVd & extMask);
        uint16_t agnosticEn = beginGeEnd ? 0u
                                         : static_cast<uint16_t>(((r.vma ? maskOff : 0u) & bodyEnInVd) |
                                                                 (ta ? tailEnInVd : 0u));

        uint128_t rawVd = (static_cast<uint128_t>(r.vecData.hi) << 64) | static_cast<uint128_t>(r.vecData.lo);
        uint128_t merged = 0;
        for (size_t b = 0; b < 16; ++b) {
            uint8_t oldByte = static_cast<uint8_t>((rawVd >> (b * 8)) & 0xFFu);
            uint8_t outByte = ((activeEn >> b) & 1u) ? oldByte
                            : (((agnosticEn >> b) & 1u) ? 0xFFu : oldByte);
            merged |= (static_cast<uint128_t>(outByte) << (b * 8));
        }
        Vec128 vdOut{static_cast<uint64_t>(merged), static_cast<uint64_t>(merged >> 64)};
        out_vecData = vdOut;
        out_v0Data  = vdOut;
    }

    // 2. Latch incoming writeback into wbReg (VldMergeUnit.sv:106-139)
    bool killed = wb.valid && flush.valid && robNeedFlush(wb.robIdx, flush.bits);
    valid_reg.write(wb.valid && !killed);
    if (wb.valid) {
        VldMguLatch nxt{};
        nxt.vma          = wb.vls_vpu_vma;
        nxt.vta          = wb.vls_vpu_vta;
        nxt.vsew         = wb.vls_vpu_vsew;
        nxt.vm           = wb.vls_vpu_vm;
        nxt.vstart       = csrVstart & 0x7Fu;
        nxt.vmask_lo     = wb.vls_vpu_vmask_lo;
        nxt.vmask_hi     = wb.vls_vpu_vmask_hi;
        nxt.vl           = wb.vls_vpu_vl;
        nxt.veew         = wb.vls_vpu_veew;
        nxt.vdIdxInField = wb.vls_vdIdxInField;
        nxt.isIndexed    = wb.vls_isIndexed;
        nxt.isMasked     = wb.vls_isMasked;
        nxt.pdest        = wb.pdest & 0x7Fu;
        nxt.pdestVl      = wb.pdestVl & 0x1Fu;
        nxt.vecWen       = wb.vecWen;
        nxt.vecData      = Vec128{wb.data_lo, wb.data_hi};
        nxt.v0Wen        = wb.v0Wen;
        nxt.vlWen        = wb.vlWen;
        nxt.vlData       = static_cast<uint8_t>(wb.data_lo & 0xFFu);
        bits_reg.update(nxt, true);
    } else {
        bits_reg.update(bits_reg.read(), false);
    }
}

VecRegion::VecRegion() {
    static constexpr uint64_t kVfex0Mask = BackendFuTypeOH::mask(BackendFuTypeOH::VialuF) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vimac) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vppu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vipu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfalu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vmove) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfma) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfcvt) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vsetfwf);
    static constexpr uint64_t kVfex1Mask = BackendFuTypeOH::mask(BackendFuTypeOH::VialuF) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vidiv) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfalu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfma) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vfdiv);
    static constexpr uint64_t kVlsu0Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Vldu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vstu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vsegldu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vsegstu);
    static constexpr uint64_t kVlsu1Mask = BackendFuTypeOH::mask(BackendFuTypeOH::Vldu) |
                                           BackendFuTypeOH::mask(BackendFuTypeOH::Vstu);

    static constexpr FuBusyTable::LatEntry kVfex0Lat[] = {
        {BackendFuTypeOH::Vsetfwf, 0},
        {BackendFuTypeOH::VialuF, 1},
        {BackendFuTypeOH::Vfalu, 1}
    };
    static constexpr FuBusyTable::LatEntry kVecLat[] = {
        {BackendFuTypeOH::VialuF, 1},
        {BackendFuTypeOH::Vfalu, 1}
    };

    iqs_vec[0].configurePort(0, kVfex0Mask, 20, false, kVfex0Lat, 3);
    iqs_vec[0].setVecIQ(true);
    iqs_vec[1].configurePort(0, kVfex1Mask, 21, false, kVecLat, 2);
    iqs_vec[1].setVecIQ(true);
    iqs_vec[2].configurePort(0, kVlsu0Mask, 22, false, nullptr, 0, true);
    iqs_vec[2].setVecIQ(true);
    iqs_vec[2].setMemIQKind(VecIQ::MemIQKind::VecMem, false);
    iqs_vec[3].configurePort(0, kVlsu1Mask, 23, false, nullptr, 0, true);
    iqs_vec[3].setVecIQ(true);
    iqs_vec[3].setMemIQKind(VecIQ::MemIQKind::VecMem, false);

    reset(true);
}

void VecRegion::reset(bool rst) {
    in_reset = rst;
    for (auto& iq : iqs_vec) iq.reset(rst);
    vialuFus[0].reset(rst);
    vialuFus[1].reset(rst);

    if (rst) {
        vec_ready = false;
        active_q_ = true;
        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;
        vlRegFile.asyncReset();
        for (auto& r : vfWbDelay_regs) r.reset();
        for (auto& r : v0WbDelay_regs) r.reset();
        for (auto& r : vlWbDelay_regs) r.reset();
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        flushCopyDelayValid_reg.reset();
        flushCopyDelayBits_reg.reset();
        for (auto& r : vecOg1_regs) r.reset();
        for (auto& r : vecOg2_regs) r.reset();
        for (auto& p : pipeToVFEX) p.reset();
        for (auto& v : toMemVecValid_regs) v.reset();
        for (auto& b : toMemVecBits_regs) b.reset();
        for (auto& m : vldMgus) m.reset();
        vfToIntValid_reg.reset();
        vfToIntBits_reg.reset();
        io_fromDispatch_ready.fill(false);
        io_toMemVecExu = {};
    } else {
        vec_ready = true;
        evalComb();
    }
}

bool VecRegion::computeActiveQ() const noexcept {
    if (in_reset) return true;
    for (size_t i = 0; i < 4; ++i) {
        if (!iqs_vec[i].isIdleForGate()) return true;
    }
    for (size_t p = 0; p < 6; ++p) {
        if (vfWbDelay_regs[p].read().wen) return true;
    }
    for (size_t p = 0; p < 4; ++p) {
        if (v0WbDelay_regs[p].read().wen) return true;
        if (vlWbDelay_regs[p].read().wen) return true;
    }
    if (flushCopyValid_reg.read() || flushCopyDelayValid_reg.read()) return true;
    for (size_t i = 0; i < 4; ++i) {
        if (vecOg1_regs[i].read().valid || vecOg2_regs[i].read().valid) return true;
    }
    for (size_t i = 0; i < 2; ++i) {
        if (pipeToVFEX[i].valid() || toMemVecValid_regs[i].read()) return true;
        if (vialuFus[i].isActive()) return true;
        if (vldMgus[i].valid_reg.read()) return true;
    }
    if (vfToIntValid_reg.read()) return true;
    return false;
}

bool VecRegion::hasActiveInputs() const noexcept {
    if (io_toIssueBlock_flush.valid || io_flush.valid || io_toExuBlock_flush.valid) return true;
    if (io_useDispatchPorts) {
        for (size_t ch = 0; ch < 8; ++ch) {
            if (io_fromDispatch_valid[ch]) return true;
        }
    } else {
        for (size_t i = 0; i < 4; ++i) {
            if (iqs_vec[i].io_enq[0].valid || iqs_vec[i].io_enq[1].valid) return true;
        }
    }
    if (io_fromIntVlWb.wen || io_fromIntI2VWb.valid || io_fromFpF2VWb.valid) return true;
    for (size_t m = 0; m < 2; ++m) {
        if (io_fromMemVecWbFull[m].valid || io_fromVecMemWb[m].valid || io_vstuIqFeedback[m].valid) {
            return true;
        }
    }
    return false;
}

void VecRegion::preEvalCrossWb() {
    if (in_reset) {
        io_toIntWb = {};
        io_toFpWb = {};
        return;
    }
    if (!active_q_ && !eval_dirty_) {
        if (!outputs_clean_) {
            io_toIntWb = {};
            io_toFpWb = {};
        } else {
            io_toIntWb.valid = false;
            io_toFpWb[0].valid = false;
            io_toFpWb[1].valid = false;
        }
        return;
    }
    Valid<BackendRedirect> flushCopy{flushCopyValid_reg.read(), flushCopyBits_reg.read()};
    Valid<BackendRedirect> effExuFlush = io_toExuBlock_flush.valid ? io_toExuBlock_flush : flushCopy;
    Valid<RedirectBundle> exuFlushBundle{effExuFlush.valid, effExuFlush.bits.toRedirectBundle()};

    bool curVf2IntV = vfToIntValid_reg.read();
    const auto& curVf2IntB = vfToIntBits_reg.read();
    bool vf2IntFlushed = curVf2IntV && effExuFlush.valid && robNeedFlush(curVf2IntB.uop.robIdx, effExuFlush.bits);
    io_toIntWb.valid = curVf2IntV && !vf2IntFlushed;
    io_toIntWb.bits  = curVf2IntB;

    for (size_t i = 0; i < 2; ++i) {
        bool e0Valid = pipeToVFEX[i].valid();
        const auto& e0P = pipeToVFEX[i].bits();
        if (e0Valid && effExuFlush.valid && robNeedFlush(e0P.exuIn.uop.robIdx, effExuFlush.bits)) {
            e0Valid = false;
        }
        bool isVset = e0Valid && ((e0P.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Vsetfwf)) != 0);
        vialuFus[i].io_flush = exuFlushBundle;
        vialuFus[i].io_in.valid = e0Valid && !isVset;
        vialuFus[i].io_in.bits  = e0P.exuIn;
        vialuFus[i].io_out.ready = true;
        vialuFus[i].evalComb();
        io_toFpWb[i].valid = vialuFus[i].io_out.valid && vialuFus[i].io_out.bits.uop.fpWen;
        io_toFpWb[i].bits  = vialuFus[i].io_out.bits;
    }
}

void VecRegion::evalComb() {
    if (!in_reset && !active_q_ && !eval_dirty_ && !hasActiveInputs()) {
        io_diffVl = vlRegFile.directRead(io_diffVlRat_0 & 0x1Fu);
        if (!outputs_clean_) {
            io_toVfPreg.fill({});
            io_toV0Preg.fill({});
            io_toVlPreg.fill({});
            io_toIntWb = {};
            io_toFpWb = {};
            io_vsetVType = {};
            io_vlIsZero = false;
            io_vlIsVlmax = false;
            io_wbToCtrlFull.fill({});
            io_IQValidNumVec.fill(0);
            for (size_t i = 0; i < 4; ++i) {
                iqs_vec[i].io_enq[0].ready = true;
                iqs_vec[i].io_enq[1].ready = true;
                iqs_vec[i].io_deqIssue[0].valid = false;
                iqs_vec[i].io_validCntDeqVec[0] = 0;
            }
            io_toMemVecExu[0] = {};
            io_toMemVecExu[1] = {};
            outputs_clean_ = true;
        }
        io_toMemVecExu[0].valid = false;
        io_toMemVecExu[0].ready = io_toMemVecExuReady[0];
        io_toMemVecExu[1].valid = false;
        io_toMemVecExu[1].ready = io_toMemVecExuReady[1];
        if (io_useDispatchPorts) {
            io_fromDispatch_ready.fill(true);
        }
        vec_ready = true;
        idle_skipped_comb_ = true;
        return;
    }
    eval_dirty_ = true;
    idle_skipped_comb_ = false;
    outputs_clean_ = false;

    if (in_reset) {
        vec_ready = false;
    }

    // ------------------------------------------------------------------------
    // 0. 1-cycle flushCopyReg + 1-cycle s1/s2_flush_next + effective ExuBlock flush
    // ------------------------------------------------------------------------
    Valid<BackendRedirect> rawIssueFlush{};
    if (io_toIssueBlock_flush.valid) {
        rawIssueFlush = io_toIssueBlock_flush;
    } else if (io_flush.valid) {
        rawIssueFlush.valid = true;
        rawIssueFlush.bits = BackendRedirect::fromRedirectBundle(io_flush.bits);
    }
    Valid<BackendRedirect> flushCopy{flushCopyValid_reg.read(), flushCopyBits_reg.read()};
    Valid<BackendRedirect> flushCopyDelay{flushCopyDelayValid_reg.read(), flushCopyDelayBits_reg.read()};
    flushCopyValid_reg.write(rawIssueFlush.valid);
    flushCopyBits_reg.update(rawIssueFlush.bits, rawIssueFlush.valid);
    flushCopyDelayValid_reg.write(flushCopy.valid);
    flushCopyDelayBits_reg.update(flushCopy.bits, flushCopy.valid);

    Valid<BackendRedirect> effExuFlush = io_toExuBlock_flush.valid ? io_toExuBlock_flush : flushCopy;
    Valid<RedirectBundle> iqFlushBundle{flushCopy.valid, flushCopy.bits.toRedirectBundle()};
    Valid<RedirectBundle> exuFlushBundle{effExuFlush.valid, effExuFlush.bits.toRedirectBundle()};

    // ------------------------------------------------------------------------
    // 1. Evaluate E0 Vector Functional Units from pipeToVFEX[0..1]
    // ------------------------------------------------------------------------
    std::array<Valid<ExuOutputBundle>, 2> vfexOut{};
    io_vsetVType = {};
    io_vlIsZero = false;
    io_vlIsVlmax = false;
    VlPregFile::WritePort vfVsetVlWb{};

    for (size_t i = 0; i < 2; ++i) {
        bool rawE0Valid = pipeToVFEX[i].valid();
        bool e0Valid = rawE0Valid;
        const auto& e0P = pipeToVFEX[i].bits();
        if (e0Valid && effExuFlush.valid && robNeedFlush(e0P.exuIn.uop.robIdx, effExuFlush.bits)) {
            e0Valid = false;
        }
        bool hasVsetBit = ((e0P.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Vsetfwf)) != 0);
        bool isVset = e0Valid && hasVsetBit;

        vialuFus[i].io_flush = exuFlushBundle;
        vialuFus[i].io_in.valid = e0Valid && !isVset;
        vialuFus[i].io_in.bits  = e0P.exuIn;
        vialuFus[i].io_out.ready = true;
        vialuFus[i].evalComb();

        if (i == 0 && rawE0Valid && hasVsetBit) {
            auto rawVr = VSetFu::evalRvfWvf(e0P.exuIn.uop.fuOpType, e0P.exuIn.src[0],
                                            e0P.exuIn.src[1], e0P.src1Hi);
            io_vsetVType = {rawVr.vtypeValid, rawVr.vtype};
            io_vlIsZero  = rawVr.vlIsZero;
            io_vlIsVlmax = rawVr.vlIsVlmax;
            {
                ExuOutputBundle vout{};
                vout.uop    = e0P.exuIn.uop;
                vout.data   = rawVr.vl;
                vout.dataHi = 0;
                vfexOut[0]  = {true, vout};
                vfVsetVlWb  = {e0P.vlWen, static_cast<uint8_t>(e0P.pdestVl & 0x1Fu),
                               static_cast<uint8_t>(rawVr.vl & 0xFFu)};
            }
        }
        if (vialuFus[i].io_out.valid) {
            vfexOut[i] = {true, vialuFus[i].io_out.bits};
        }
    }

    // 1-cycle VFEX0 -> IntRegion cross move register
    bool curVf2IntV = vfToIntValid_reg.read();
    const auto& curVf2IntB = vfToIntBits_reg.read();
    bool vf2IntFlushed = curVf2IntV && effExuFlush.valid && robNeedFlush(curVf2IntB.uop.robIdx, effExuFlush.bits);
    io_toIntWb.valid = curVf2IntV && !vf2IntFlushed;
    io_toIntWb.bits  = curVf2IntB;

    bool newVf2Int = vfexOut[0].valid && vfexOut[0].bits.uop.rfWen;
    vfToIntValid_reg.write(newVf2Int);
    vfToIntBits_reg.update(vfexOut[0].bits, newVf2Int);

    for (size_t i = 0; i < 2; ++i) {
        io_toFpWb[i].valid = vfexOut[i].valid && vfexOut[i].bits.uop.fpWen;
        io_toFpWb[i].bits  = vfexOut[i].bits;
    }

    // ------------------------------------------------------------------------
    // 2. WbDataPath_2 + VldMergeUnit[0..1] -> io_toVfPreg[0..5], io_toV0Preg[0..3],
    //    io_toVlPreg[0..3], and combinational io_wbToCtrlFull[0..3] (ch 20..23)
    // ------------------------------------------------------------------------
    std::array<VecMemWritebackBundle, 2> effVecMemWb{};
    for (size_t m = 0; m < 2; ++m) {
        if (io_fromMemVecWbFull[m].valid) {
            effVecMemWb[m] = io_fromMemVecWbFull[m];
        } else if (io_fromVecMemWb[m].valid) {
            const auto& lw = io_fromVecMemWb[m];
            effVecMemWb[m].valid        = true;
            effVecMemWb[m].data_lo      = lw.data;
            effVecMemWb[m].data_hi      = lw.fpData;
            effVecMemWb[m].pdest        = lw.pdest;
            effVecMemWb[m].robIdx       = lw.robIdx;
            effVecMemWb[m].vecWen       = !lw.rfWen && !lw.fpWen;
            effVecMemWb[m].exceptionVec = lw.exceptionVec;
            effVecMemWb[m].trigger      = lw.trigger;
            effVecMemWb[m].isMMIO       = lw.isMMIO;
            effVecMemWb[m].isNCIO       = lw.isNCIO;
            effVecMemWb[m].vls_vpu_vm   = true;
            effVecMemWb[m].vls_vpu_vl   = 16u;
        }
        vldMgus[m].evalComb(effVecMemWb[m], static_cast<uint8_t>(io_vstart & 0x7Fu), effExuFlush);
    }

    io_toVfPreg.fill(VfPregFile::WritePort{});
    io_toV0Preg.fill(V0PregFile::WritePort{});
    io_toVlPreg.fill(VlPregFile::WritePort{});

    // VfPregFile 6 write ports: 0=VFEX0, 1=VFEX1, 2=vldMgu0, 3=vldMgu1, 4=ALU2(I2V), 5=FEX0(F2V)
    for (size_t i = 0; i < 2; ++i) {
        if (vfexOut[i].valid && vfexOut[i].bits.uop.vecWen) {
            const auto& b = vfexOut[i].bits;
            io_toVfPreg[i] = {true, static_cast<uint8_t>(b.uop.pdest & 0x7Fu), Vec128{b.data, b.dataHi}};
        }
    }
    for (size_t m = 0; m < 2; ++m) {
        if (vldMgus[m].out_valid && vldMgus[m].out_vecWen) {
            io_toVfPreg[2 + m] = {true, vldMgus[m].out_pdest, vldMgus[m].out_vecData};
        }
    }
    if (io_fromIntI2VWb.valid && io_fromIntI2VWb.bits.uop.vecWen) {
        const auto& b = io_fromIntI2VWb.bits;
        io_toVfPreg[4] = {true, static_cast<uint8_t>(b.uop.pdest & 0x7Fu), Vec128{b.data, b.dataHi}};
    }
    if (io_fromFpF2VWb.valid && io_fromFpF2VWb.bits.uop.vecWen) {
        const auto& b = io_fromFpF2VWb.bits;
        io_toVfPreg[5] = {true, static_cast<uint8_t>(b.uop.pdest & 0x7Fu), Vec128{b.data, b.dataHi}};
    }

    // V0PregFile 4 write ports: 0=VFEX0, 1=VFEX1, 2=Arb(I2V prio0, vldMgu0 prio1), 3=Arb(F2V prio0, vldMgu1 prio1)
    for (size_t i = 0; i < 2; ++i) {
        if (vfexOut[i].valid && vfexOut[i].bits.uop.v0Wen) {
            const auto& b = vfexOut[i].bits;
            io_toV0Preg[i] = {true, static_cast<uint8_t>(b.uop.pdest & 0x1Fu), Vec128{b.data, b.dataHi}};
        }
    }
    if (io_fromIntI2VWb.valid && io_fromIntI2VWb.bits.uop.v0Wen) {
        const auto& b = io_fromIntI2VWb.bits;
        io_toV0Preg[2] = {true, static_cast<uint8_t>(b.uop.pdest & 0x1Fu), Vec128{b.data, b.dataHi}};
    } else if (vldMgus[0].out_valid && vldMgus[0].out_v0Wen) {
        io_toV0Preg[2] = {true, static_cast<uint8_t>(vldMgus[0].out_pdest & 0x1Fu), vldMgus[0].out_v0Data};
    }
    if (io_fromFpF2VWb.valid && io_fromFpF2VWb.bits.uop.v0Wen) {
        const auto& b = io_fromFpF2VWb.bits;
        io_toV0Preg[3] = {true, static_cast<uint8_t>(b.uop.pdest & 0x1Fu), Vec128{b.data, b.dataHi}};
    } else if (vldMgus[1].out_valid && vldMgus[1].out_v0Wen) {
        io_toV0Preg[3] = {true, static_cast<uint8_t>(vldMgus[1].out_pdest & 0x1Fu), vldMgus[1].out_v0Data};
    }

    // VlPregFile 4 write ports: 0=ALU2(VSetRiWvf), 1=VFEX0(VSetRvfWvf), 2=vldMgu0, 3=vldMgu1
    io_toVlPreg[0] = io_fromIntVlWb;
    io_toVlPreg[1] = vfVsetVlWb;
    for (size_t m = 0; m < 2; ++m) {
        if (vldMgus[m].out_valid && vldMgus[m].out_vlWen) {
            io_toVlPreg[2 + m] = {true, vldMgus[m].out_pdestVl, vldMgus[m].out_vlData};
        }
    }

    // 1-cycle DataPath_2.sv write-port registers feeding Vf/V0/Vl PregFiles
    for (size_t p = 0; p < 6; ++p) {
        vfRegFile.writePorts[p] = vfWbDelay_regs[p].read();
        vfWbDelay_regs[p].write(io_toVfPreg[p]);
    }
    for (size_t p = 0; p < 4; ++p) {
        v0RegFile.writePorts[p] = v0WbDelay_regs[p].read();
        v0WbDelay_regs[p].write(io_toV0Preg[p]);
        vlRegFile.writePorts[p] = vlWbDelay_regs[p].read();
        vlWbDelay_regs[p].write(io_toVlPreg[p]);
    }

    // Combinational ROB writebacks io_wbToCtrlFull[0..3] -> Backend wbToCtrl[20..23]
    for (size_t i = 0; i < 2; ++i) {
        BackendWriteBackRobPort wb{};
        if (vfexOut[i].valid) {
            wb.valid  = true;
            wb.robIdx = vfexOut[i].bits.uop.robIdx;
            wb.data   = vfexOut[i].bits.data;
            wb.dataHi = vfexOut[i].bits.dataHi;
            wb.pdest  = static_cast<uint8_t>(vfexOut[i].bits.uop.pdest & 0xFFu);
            wb.rfWen  = vfexOut[i].bits.uop.rfWen;
            wb.fpWen  = vfexOut[i].bits.uop.fpWen;
            wb.vecWen = vfexOut[i].bits.uop.vecWen;
            wb.v0Wen  = vfexOut[i].bits.uop.v0Wen;
            wb.vlWen  = vfexOut[i].bits.uop.vlWen;
            wb.vxsat  = false;
        }
        io_wbToCtrlFull[i] = wb;
    }
    for (size_t m = 0; m < 2; ++m) {
        BackendWriteBackRobPort wb{};
        if (effVecMemWb[m].valid) {
            const auto& mw = effVecMemWb[m];
            wb.valid                    = true;
            wb.robIdx                   = mw.robIdx;
            wb.data                     = mw.data_lo;
            wb.dataHi                   = mw.data_hi;
            wb.pdest                    = mw.pdest;
            wb.pdestVl                  = mw.pdestVl;
            wb.vecWen                   = mw.vecWen;
            wb.v0Wen                    = mw.v0Wen;
            wb.vlWen                    = mw.vlWen;
            wb.exceptionVec             = mw.exceptionVec;
            wb.trigger                  = mw.trigger;
            wb.isMMIO                   = mw.isMMIO;
            wb.isNCIO                   = mw.isNCIO;
            wb.isPerfCnt                = mw.isPerfCnt;
            wb.vls_vpu_vill             = mw.vls_vpu_vill;
            wb.vls_vpu_vma              = mw.vls_vpu_vma;
            wb.vls_vpu_vta              = mw.vls_vpu_vta;
            wb.vls_vpu_vsew             = mw.vls_vpu_vsew;
            wb.vls_vpu_vlmul            = mw.vls_vpu_vlmul;
            wb.vls_vpu_vm               = mw.vls_vpu_vm;
            wb.vls_vpu_vstart           = mw.vls_vpu_vstart;
            wb.vls_vpu_vuopIdx          = mw.vls_vpu_vuopIdx;
            wb.vls_vpu_lastUop          = mw.vls_vpu_lastUop;
            wb.vls_vpu_vmask_lo         = mw.vls_vpu_vmask_lo;
            wb.vls_vpu_vmask_hi         = mw.vls_vpu_vmask_hi;
            wb.vls_vpu_vl               = mw.vls_vpu_vl;
            wb.vls_vpu_nf               = mw.vls_vpu_nf;
            wb.vls_vpu_veew             = mw.vls_vpu_veew;
            wb.vls_vpu_isMove           = mw.vls_vpu_isMove;
            wb.vls_vpu_isDependOldVd    = mw.vls_vpu_isDependOldVd;
            wb.vls_vpu_isWritePartVd    = mw.vls_vpu_isWritePartVd;
            wb.vls_vpu_isVleff          = mw.vls_vpu_isVleff;
            wb.vls_vpu_maskVecGen       = mw.vls_vpu_maskVecGen;
            wb.vls_oldVdPsrc            = mw.vls_oldVdPsrc;
            wb.vls_vdIdx                = mw.vls_vdIdx;
            wb.vls_vdIdxInField         = mw.vls_vdIdxInField;
            wb.vls_isIndexed            = mw.vls_isIndexed;
            wb.vls_isMasked             = mw.vls_isMasked;
            wb.vls_isStrided            = mw.vls_isStrided;
            wb.vls_isWhole              = mw.vls_isWhole;
            wb.vls_isVecLoad            = mw.vls_isVecLoad;
            wb.vls_isVlm                = mw.vls_isVlm;
        }
        io_wbToCtrlFull[2 + m] = wb;
    }

    // ------------------------------------------------------------------------
    // 3. VecDataPath (OG0 -> OG1) + Og2ForVector (OG1 -> OG2) + BypassNetwork (OG2)
    //    -> pipeToVFEX[0..1] (E0) and toMemVecExu[0..1] (S0)
    // ------------------------------------------------------------------------
    for (size_t i = 0; i < 4; ++i) {
        iqs_vec[i].presentDeqOutputs();
        const auto& ext = iqs_vec[i].io_deqExtra[0];
        vfRegFile.raddr[i * 3 + 0] = static_cast<uint8_t>(ext.psrc[0] & 0x7Fu);
        vfRegFile.raddr[i * 3 + 1] = static_cast<uint8_t>(ext.psrc[1] & 0x7Fu);
        vfRegFile.raddr[i * 3 + 2] = static_cast<uint8_t>(ext.psrc[2] & 0x7Fu);
        uint8_t v0Addr = static_cast<uint8_t>(ext.psrc[3] & 0x1Fu);
        if (!ext.hasDisp) {
            const auto& u = iqs_vec[i].io_deqUop[0];
            for (size_t s = 0; s < 3; ++s) {
                if (u.srcType[s] == SrcType::V0) {
                    v0Addr = static_cast<uint8_t>(u.psrc[s] & 0x1Fu);
                    break;
                }
            }
        }
        v0RegFile.raddr[i] = v0Addr;
        vlRegFile.raddr[i] = static_cast<uint8_t>(ext.psrcVl & 0x1Fu);
    }
    vfRegFile.evalComb();
    v0RegFile.evalComb();
    vlRegFile.evalComb();
    io_diffVl = vlRegFile.directRead(io_diffVlRat_0 & 0x1Fu);

    // Present S0 outputs on io_toMemVecExu[0..1] BEFORE latching OG2 -> S0
    for (size_t m = 0; m < 2; ++m) {
        bool rdy = io_toMemVecExuReady[m];
        VecMemIssueBundle outB = toMemVecBits_regs[m].read();
        outB.valid = toMemVecValid_regs[m].read();
        outB.ready = rdy;
        io_toMemVecExu[m] = outB;
    }

    // Evaluate OG2 (BypassNetwork.sv) -> E0 (VFEX0..1) and S0 (toMemVecRegs[0..1])
    std::array<IQRespBundle, 4> og2RespVec{};
    for (size_t i = 0; i < 4; ++i) {
        const auto& og2 = vecOg2_regs[i].read();
        bool og2LdKill = loadShouldCancel(og2.loadDependency, io_ldCancel);
        bool og2FlKill = og2.valid && flushCopy.valid && robNeedFlush(og2.uop.robIdx, flushCopy.bits);
        bool og2Fire   = og2.valid && !og2LdKill && !og2FlKill;

        bool readReg3 = (og2.dataSources[3] == DataSourceEnc::Reg);
        Vec128 originSrc3 = readReg3 ? og2.v0Data : Vec128{0, 0};
        std::array<Vec128, 4> dataSrc{};
        for (size_t s = 0; s < 3; ++s) {
            if (og2.dataSources[s] == DataSourceEnc::V0 && readReg3) {
                dataSrc[s] = og2.v0Data;
            } else if (!og2.hasDisp && og2.uop.srcType[s] == SrcType::V0) {
                dataSrc[s] = og2.v0Data;
            } else if (og2.dataSources[s] == DataSourceEnc::Reg) {
                dataSrc[s] = og2.vfData[s];
            } else {
                dataSrc[s] = Vec128{0, 0};
            }
        }
        dataSrc[3] = originSrc3;

        uint16_t fuOpType = og2.hasDisp ? og2.disp.fuOpType : og2.uop.fuOpType;
        bool vm           = og2.hasDisp ? og2.disp.vpu_vm   : true;
        uint8_t vsew      = og2.hasDisp ? og2.disp.vpu_vsew : 0u;
        uint8_t vuopIdx   = og2.hasDisp
            ? ((og2.disp.vpu_vuopIdx != 0) ? og2.disp.vpu_vuopIdx : og2.disp.uopIdx)
            : 0u;
        uint64_t vmaskLo  = og2.hasDisp ? og2.disp.vpu_vmask_lo : ~0ULL;
        uint64_t vmaskHi  = og2.hasDisp ? og2.disp.vpu_vmask_hi : ~0ULL;
        uint16_t maskVecGen = computeMaskVecGen(og2.fuType, fuOpType, vm, vsew, vuopIdx,
                                                originSrc3, vmaskLo, vmaskHi);

        if (i < 2) {
            VecPipePayload nextE0{};
            nextE0.disp     = og2.disp;
            nextE0.hasDisp  = og2.hasDisp;
            nextE0.fuTypeOH = og2.fuType;
            nextE0.pdestVl  = og2.pdestVl;
            nextE0.vlWen    = og2.vlWen;
            nextE0.exuIn.uop = og2.uop;
            nextE0.exuIn.src[0] = dataSrc[0].lo;
            nextE0.exuIn.src[1] = dataSrc[1].lo;
            nextE0.exuIn.src[2] = dataSrc[2].lo;
            nextE0.exuIn.vecSrcHi[0] = dataSrc[0].hi;
            nextE0.exuIn.vecSrcHi[1] = dataSrc[1].hi;
            nextE0.src1Hi = dataSrc[1].hi;
            if (og2.hasDisp && og2.dataSources[1] == DataSourceEnc::Imm) {
                uint64_t immVal = BackendImmExtractor::extract64(og2.disp.imm, og2.disp.selImm);
                nextE0.exuIn.src[1] = immVal;
                nextE0.src1Hi = 0;
            }
            bool curE0Kill = pipeToVFEX[i].valid() && effExuFlush.valid &&
                             robNeedFlush(pipeToVFEX[i].bits().exuIn.uop.robIdx, effExuFlush.bits);
            pipeToVFEX[i].evalComb(og2Fire, nextE0, true, pipeToVFEX[i].valid(), curE0Kill);
            og2RespVec[i] = {og2.valid && og2LdKill, og2.valid && !og2LdKill, og2.fuType};
        } else {
            size_t m = i - 2;
            VecMemIssueBundle mb{};
            mb.valid    = og2Fire;
            mb.ready    = true;
            mb.fuType   = og2.fuType;
            mb.fuOpType = fuOpType;
            for (size_t s = 0; s < 4; ++s) {
                mb.src_lo[s] = dataSrc[s].lo;
                mb.src_hi[s] = dataSrc[s].hi;
            }
            mb.vl      = og2.vlData;
            mb.robIdx  = og2.uop.robIdx;
            mb.pdest   = static_cast<uint8_t>(og2.uop.pdest & 0x7Fu);
            mb.pdestVl = og2.pdestVl & 0x1Fu;
            mb.vecWen  = og2.uop.vecWen;
            mb.v0Wen   = og2.uop.v0Wen;
            mb.vlWen   = og2.vlWen;
            if (og2.hasDisp) {
                const auto& d = og2.disp;
                mb.vpu_vill          = d.vpu_vill;
                mb.vpu_vma           = d.vpu_vma;
                mb.vpu_vta           = d.vpu_vta;
                mb.vpu_vsew          = d.vpu_vsew;
                mb.vpu_vlmul         = d.vpu_vlmul;
                mb.vpu_vm            = d.vpu_vm;
                mb.vpu_vstart        = d.vpu_vstart;
                mb.vpu_vuopIdx       = vuopIdx;
                mb.vpu_lastUop       = d.vpu_lastUop || d.lastUop;
                mb.vpu_vmask_lo      = d.vpu_vmask_lo;
                mb.vpu_vmask_hi      = d.vpu_vmask_hi;
                mb.vpu_nf            = d.vpu_nf;
                mb.vpu_veew          = d.vpu_veew;
                mb.vpu_isMove        = d.vpu_isMove;
                mb.vpu_isDependOldVd = d.vpu_isDependOldVd;
                mb.vpu_isWritePartVd = d.vpu_isWritePartVd;
                mb.vpu_isVleff       = d.vpu_isVleff;
                mb.vpu_maskVecGen    = maskVecGen;
                mb.ftqIdx            = d.ftqPtr;
                mb.ftqOffset         = d.ftqOffset;
                mb.numLsElem         = d.numLsElem;
                mb.lqIdx             = d.lqIdx;
                mb.sqIdx_first_flag  = d.sqIdx_first_flag;
                mb.sqIdx_second_flag = d.sqIdx_second_flag;
                mb.sqIdx_value       = d.sqIdx_value;
            } else {
                mb.vpu_vm            = true;
                mb.vpu_maskVecGen    = maskVecGen;
                mb.ftqIdx            = og2.uop.ftqPtr;
                mb.ftqOffset         = og2.uop.ftqOffset;
                mb.lqIdx             = og2.uop.lqIdx;
                mb.sqIdx_second_flag = og2.uop.sqIdx.flag;
                mb.sqIdx_value       = og2.uop.sqIdx.value;
            }
            toMemVecValid_regs[m].write(og2Fire);
            toMemVecBits_regs[m].update(mb, og2Fire);
            og2RespVec[i] = {og2.valid && og2LdKill, false, og2.fuType};
        }
    }

    // Latch OG1 -> OG2 (Og2ForVector.sv: captures synchronous RF rdata in OG1!)
    for (size_t i = 0; i < 4; ++i) {
        const auto& og1 = vecOg1_regs[i].read();
        bool og1LdKill = loadShouldCancel(og1.loadDependency, io_ldCancel);
        bool og1FlKill = og1.valid &&
                         ((flushCopy.valid && robNeedFlush(og1.uop.robIdx, flushCopy.bits)) ||
                          (flushCopyDelay.valid && robNeedFlush(og1.uop.robIdx, flushCopyDelay.bits)));
        VecOg2Entry nxtOg2{};
        nxtOg2.valid       = og1.valid && !og1LdKill && !og1FlKill;
        nxtOg2.uop         = og1.uop;
        nxtOg2.disp        = og1.disp;
        nxtOg2.hasDisp     = og1.hasDisp;
        nxtOg2.fuType      = og1.fuType;
        nxtOg2.dataSources = og1.dataSources;
        nxtOg2.pdestVl     = og1.pdestVl;
        nxtOg2.vlWen       = og1.vlWen;
        nxtOg2.vfData[0]   = vfRegFile.rdata[i * 3 + 0];
        nxtOg2.vfData[1]   = vfRegFile.rdata[i * 3 + 1];
        nxtOg2.vfData[2]   = vfRegFile.rdata[i * 3 + 2];
        nxtOg2.v0Data      = v0RegFile.rdata[i];
        nxtOg2.vlData      = vlRegFile.rdata[i];
        for (size_t k = 0; k < 3; ++k) {
            nxtOg2.loadDependency[k] = static_cast<uint8_t>((og1.loadDependency[k] << 1) & 0x3u);
        }
        vecOg2_regs[i].write(nxtOg2);
    }

    // Latch OG0 -> OG1 (DataPath_2.sv)
    for (size_t i = 0; i < 4; ++i) {
        const auto& iss = iqs_vec[i].io_deqIssue[0];
        const auto& ext = iqs_vec[i].io_deqExtra[0];
        bool og0LdKill = loadShouldCancel(iss.loadDependency, io_ldCancel);
        bool og0FlKill = iss.valid &&
                         ((flushCopy.valid && robNeedFlush(iss.robIdx, flushCopy.bits)) ||
                          (flushCopyDelay.valid && robNeedFlush(iss.robIdx, flushCopyDelay.bits)));
        VecOg1Entry nxtOg1{};
        nxtOg1.valid       = iss.valid && !og0LdKill && !og0FlKill;
        nxtOg1.uop         = iqs_vec[i].io_deqUop[0];
        nxtOg1.disp        = ext.disp;
        nxtOg1.hasDisp     = ext.hasDisp;
        nxtOg1.fuType      = iss.fuType;
        nxtOg1.dataSources = ext.dataSources;
        nxtOg1.pdestVl     = iss.pdestVl;
        nxtOg1.vlWen       = iss.vlWen;
        for (size_t k = 0; k < 3; ++k) {
            nxtOg1.loadDependency[k] = static_cast<uint8_t>((iss.loadDependency[k] << 1) & 0x3u);
        }
        vecOg1_regs[i].write(nxtOg1);
    }

    // ------------------------------------------------------------------------
    // 4. 14-Port WB Wakeups + Dispatch Enqueue + Evaluate all 4 VecIQs
    // ------------------------------------------------------------------------
    std::array<WBWakeupBundle, 16> wbWakeups{};
    for (size_t p = 0; p < 6; ++p) {
        wbWakeups[p] = {io_toVfPreg[p].wen, io_toVfPreg[p].addr, false, false, io_toVfPreg[p].wen, false, false};
    }
    for (size_t p = 0; p < 4; ++p) {
        wbWakeups[6 + p] = {io_toV0Preg[p].wen, io_toV0Preg[p].addr, false, false, false, io_toV0Preg[p].wen, false};
    }
    for (size_t p = 0; p < 4; ++p) {
        wbWakeups[10 + p] = {io_toVlPreg[p].wen, io_toVlPreg[p].addr, false, false, false, false, io_toVlPreg[p].wen};
    }

    for (size_t i = 0; i < 4; ++i) {
        if (i >= 2) {
            iqs_vec[i].setMemIQKind(VecIQ::MemIQKind::VecMem, io_requireMemFeedback);
            iqs_vec[i].io_lqDeqPtr = io_lqDeqPtr;
        }
        iqs_vec[i].io_vlFromIntIsZero  = io_vlFromIntIsZero;
        iqs_vec[i].io_vlFromIntIsVlmax = io_vlFromIntIsVlmax;
        iqs_vec[i].io_vlFromVfIsZero   = io_vlIsZero;
        iqs_vec[i].io_vlFromVfIsVlmax  = io_vlIsVlmax;

        if (io_useDispatchPorts) {
            for (size_t e = 0; e < 2; ++e) {
                size_t ch = i * 2 + e;
                iqs_vec[i].io_enq[e].valid = io_fromDispatch_valid[ch];
                iqs_vec[i].io_enq[e].bits.disp = io_fromDispatch_bits[ch];
                iqs_vec[i].io_enq[e].bits.hasDispatchUop = true;
            }
        }

        iqs_vec[i].io_flush = iqFlushBundle;
        iqs_vec[i].io_wakeupFromWB = wbWakeups;
        iqs_vec[i].io_ldCancel = io_ldCancel;
        iqs_vec[i].io_deqReady[0] = true;

        bool og0Fail = iqs_vec[i].io_deqIssue[0].valid &&
                       loadShouldCancel(iqs_vec[i].io_deqIssue[0].loadDependency, io_ldCancel);
        bool og1Fail = vecOg1_regs[i].read().valid &&
                       loadShouldCancel(vecOg1_regs[i].read().loadDependency, io_ldCancel);
        iqs_vec[i].io_og0Resp[0] = {og0Fail, false, iqs_vec[i].io_deqIssue[0].fuType};
        iqs_vec[i].io_og1Resp[0] = {og1Fail, false, vecOg1_regs[i].read().fuType};
        iqs_vec[i].io_og2Resp[0] = og2RespVec[i];

        if (i >= 2) {
            size_t m = i - 2;
            const auto& s0Out = io_toMemVecExu[m];
            if (s0Out.valid) {
                bool isLoad = ((s0Out.fuType & (BackendFuTypeOH::mask(BackendFuTypeOH::Vldu) |
                                                BackendFuTypeOH::mask(BackendFuTypeOH::Vsegldu))) != 0);
                IQRespBundle sr{};
                sr.failed       = !s0Out.ready;
                sr.finalSuccess = s0Out.ready && (isLoad || !io_requireMemFeedback);
                sr.fuType       = s0Out.fuType;
                iqs_vec[i].io_s0Resp[0] = {true, sr};
            } else {
                iqs_vec[i].io_s0Resp[0] = {};
            }

            const auto& fb = io_vstuIqFeedback[m];
            if (fb.valid) {
                IQRespBundle fnr{};
                fnr.failed            = !fb.hit;
                fnr.finalSuccess      = fb.hit;
                fnr.lqIdx             = fb.lqIdx;
                fnr.sqIdx_first_flag  = fb.sqIdx_first_flag;
                fnr.sqIdx_second_flag = fb.sqIdx_second_flag;
                fnr.sqIdx_value       = fb.sqIdx_value;
                iqs_vec[i].io_snVecResp[0] = {true, fnr};
            } else {
                iqs_vec[i].io_snVecResp[0] = {};
            }
        }

        iqs_vec[i].evalComb();

        if (io_useDispatchPorts) {
            io_fromDispatch_ready[i * 2 + 0] = iqs_vec[i].io_enq[0].ready;
            io_fromDispatch_ready[i * 2 + 1] = iqs_vec[i].io_enq[1].ready;
        }
        io_IQValidNumVec[i] = iqs_vec[i].io_validCntDeqVec[0];
    }

    if (!in_reset) {
        vec_ready = iqs_vec[0].io_enq[0].ready || iqs_vec[1].io_enq[0].ready ||
                    iqs_vec[2].io_enq[0].ready || iqs_vec[3].io_enq[0].ready;
    }
}

void VecRegion::posedge() {
    if (!in_reset && idle_skipped_comb_ && !eval_dirty_) {
        idle_skipped_comb_ = false;
        return;
    }
    for (auto& iq : iqs_vec) iq.posedge();
    vfRegFile.posedge(in_reset);
    v0RegFile.posedge(in_reset);
    vlRegFile.posedge(in_reset);
    vialuFus[0].posedge();
    vialuFus[1].posedge();

    if (in_reset) {
        for (auto& r : vfWbDelay_regs) r.reset();
        for (auto& r : v0WbDelay_regs) r.reset();
        for (auto& r : vlWbDelay_regs) r.reset();
        flushCopyValid_reg.reset();
        flushCopyBits_reg.reset();
        flushCopyDelayValid_reg.reset();
        flushCopyDelayBits_reg.reset();
        for (auto& r : vecOg1_regs) r.reset();
        for (auto& r : vecOg2_regs) r.reset();
        for (auto& p : pipeToVFEX) p.reset();
        for (auto& v : toMemVecValid_regs) v.reset();
        for (auto& b : toMemVecBits_regs) b.reset();
        for (auto& m : vldMgus) m.reset();
        vfToIntValid_reg.reset();
        vfToIntBits_reg.reset();
    } else {
        for (auto& r : vfWbDelay_regs) r.posedge();
        for (auto& r : v0WbDelay_regs) r.posedge();
        for (auto& r : vlWbDelay_regs) r.posedge();
        flushCopyValid_reg.posedge();
        flushCopyBits_reg.posedge();
        flushCopyDelayValid_reg.posedge();
        flushCopyDelayBits_reg.posedge();
        for (auto& r : vecOg1_regs) r.posedge();
        for (auto& r : vecOg2_regs) r.posedge();
        for (auto& p : pipeToVFEX) p.posedge(false);
        for (auto& v : toMemVecValid_regs) v.posedge();
        for (auto& b : toMemVecBits_regs) b.posedge();
        for (auto& m : vldMgus) m.posedge();
        vfToIntValid_reg.posedge();
        vfToIntBits_reg.posedge();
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

bool VecRegion::enqueueUop(const DynInstUop& uop, size_t iqIdx) {
    if (in_reset) return false;
    eval_dirty_ = true;
    idle_skipped_comb_ = false;
    outputs_clean_ = false;
    auto& iq = iqs_vec[iqIdx & 3u];
    iq.io_enq[0].valid = true;
    iq.io_enq[0].bits.hasDispatchUop = false;
    iq.io_enq[0].bits.uop = uop;
    iq.io_enq[0].bits.fuTypeOH = BackendFuTypeOH::fromCommonFuType(uop.fuType);
    iq.evalComb();
    return iq.io_enq[0].ready;
}

void VecRegion::flush() {
    RedirectBundle rb{};
    rb.level = RedirectLevel::Flush;
    rb.robIdx = RobPtr{false, 0};
    io_flush.valid = true;
    io_flush.bits = rb;
    evalComb();
}

} // namespace gem5::kmhv3
