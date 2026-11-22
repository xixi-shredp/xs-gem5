#include "cpu/kmhv3/ctrlblock/dispatch.hh"

namespace gem5::kmhv3 {

namespace {

using namespace FuTypeOH;

struct ExuDeqDesc {
    uint8_t iqIdx;
    uint64_t fuMask;
};

constexpr std::array<ExuDeqDesc, 22> kExuDeqTable = {{
    {0,  mask(ALU) | mask(CSR) | mask(FENCE)},
    {0,  mask(JMP) | mask(BRH)},
    {1,  mask(ALU) | mask(DIV)},
    {1,  mask(JMP) | mask(BRH)},
    {2,  mask(ALU) | mask(I2F) | mask(I2V) | mask(VSETIWI) | mask(VSETIWF)},
    {2,  mask(JMP) | mask(BRH)},
    {3,  mask(ALU) | mask(BKU)},
    {4,  mask(ALU) | mask(MUL)},
    {5,  mask(ALU) | mask(MUL)},
    {6,  mask(LDU)},
    {7,  mask(LDU)},
    {8,  mask(LDU)},
    {9,  mask(STU) | mask(MOU)},
    {10, mask(STU) | mask(MOU)},
    {11, mask(FALU) | mask(FMAC) | mask(FCVT) | mask(FCMP) | mask(F2V)},
    {12, mask(FALU) | mask(FMAC) | mask(FDIVSQRT)},
    {13, mask(FALU) | mask(FMAC) | mask(FDIVSQRT)},
    {14, mask(FALU) | mask(FMAC)},
    {15, mask(VIALUF) | mask(VFALU) | mask(VFMA) | mask(VIMAC) | mask(VPPU) |
         mask(VIPU) | mask(VFCVT) | mask(VSETFWF) | mask(VMOVE)},
    {16, mask(VIALUF) | mask(VFALU) | mask(VFMA) | mask(VFDIV) | mask(VIDIV)},
    {17, mask(VLDU) | mask(VSTU) | mask(VSEGLDU) | mask(VSEGSTU)},
    {18, mask(VLDU) | mask(VSTU)},
}};

constexpr std::array<uint64_t, 9> kMultiExuFuMasks = {{
    mask(JMP) | mask(BRH),                        // 0: jmp_brh
    mask(ALU),                                    // 1: alu
    mask(MUL),                                    // 2: mul
    mask(FALU) | mask(FMAC),                      // 3: falu_fmac
    mask(FDIVSQRT),                               // 4: fdiv
    mask(LDU),                                    // 5: ldu
    mask(STU) | mask(MOU),                        // 6: sta_mou
    mask(VIALUF) | mask(VFALU) | mask(VFMA),      // 7: vialuFix_vfalu_vfma
    mask(VLDU) | mask(VSTU),                      // 8: vldu_vstu
}};

struct SingleIQDesc {
    uint64_t fuMask;
    uint8_t iqIdx;
};

constexpr std::array<SingleIQDesc, 8> kSingleIQTable = {{
    {mask(I2F) | mask(I2V) | mask(VSETIWI) | mask(VSETIWF), 2},
    {mask(F2V) | mask(FCVT) | mask(FCMP),                   11},
    {mask(CSR) | mask(FENCE),                               0},
    {mask(DIV),                                             1},
    {mask(BKU),                                             3},
    {mask(VIPU) | mask(VPPU) | mask(VIMAC) | mask(VMOVE) |
     mask(VFCVT) | mask(VSETFWF),                           15},
    {mask(VIDIV) | mask(VFDIV),                             16},
    {mask(VSEGLDU) | mask(VSEGSTU),                         17},
}};

// Per-IQ srcState mask bitmask over k in {0:Int, 1:Fp, 2:Vec, 3:V0} for j = 0..3
constexpr std::array<std::array<uint8_t, 4>, 19> kIQSrcStateMask = {{
    {0x1, 0x1, 0x0, 0x0}, // IQ 0: ALU0+BJU0
    {0x1, 0x1, 0x0, 0x0}, // IQ 1: ALU1+BJU1
    {0x1, 0x1, 0x0, 0x0}, // IQ 2: ALU2+BJU2
    {0x1, 0x1, 0x0, 0x0}, // IQ 3: ALU3
    {0x1, 0x1, 0x0, 0x0}, // IQ 4: ALU4
    {0x1, 0x1, 0x0, 0x0}, // IQ 5: ALU5
    {0x1, 0x0, 0x0, 0x0}, // IQ 6: LDU0
    {0x1, 0x0, 0x0, 0x0}, // IQ 7: LDU1
    {0x1, 0x0, 0x0, 0x0}, // IQ 8: LDU2
    {0x1, 0x3, 0x0, 0x0}, // IQ 9: STA0 (src1 has maskForStd -> Int|Fp)
    {0x1, 0x3, 0x0, 0x0}, // IQ 10: STA1
    {0x2, 0x2, 0x2, 0x0}, // IQ 11: FEX0
    {0x2, 0x2, 0x2, 0x0}, // IQ 12: FEX1
    {0x2, 0x2, 0x2, 0x0}, // IQ 13: FEX2
    {0x2, 0x2, 0x2, 0x0}, // IQ 14: FEX3
    {0x4, 0x4, 0x4, 0x8}, // IQ 15: VFEX0
    {0x4, 0x4, 0x4, 0x8}, // IQ 16: VFEX1
    {0x4, 0x4, 0x4, 0x8}, // IQ 17: VLSU0
    {0x4, 0x4, 0x4, 0x8}, // IQ 18: VLSU1
}};

template <typename UopVec, typename ValidVec>
void computeUopSelRow(size_t i,
                      const UopVec& uops,
                      const ValidVec& valids,
                      const std::array<std::array<std::array<bool, 19>, 8>, 9>& minIQSelAll,
                      std::array<bool, 19>& outRow) {
    outRow.fill(false);
    if (!valids[i]) return;

    std::array<bool, 9> multiOH{};
    bool anyMulti = false;
    for (size_t g = 0; g < 9; ++g) {
        multiOH[g] = ((uops[i].fuType & kMultiExuFuMasks[g]) != 0);
        if (multiOH[g]) anyMulti = true;
    }

    if (anyMulti) {
        std::array<uint8_t, 9> popOH{};
        for (size_t g = 0; g < 9; ++g) {
            uint8_t pc = 0;
            for (size_t prev = 0; prev < i; ++prev) {
                if (valids[prev] && ((uops[prev].fuType & kMultiExuFuMasks[g]) != 0)) {
                    ++pc;
                }
            }
            popOH[g] = pc;
        }
        uint8_t selRank = 0;
        std::array<std::array<bool, 19>, 8> selMatrix{};
        for (size_t g = 0; g < 9; ++g) {
            if (multiOH[g]) {
                selRank |= popOH[g];
                for (size_t r = 0; r < 8; ++r) {
                    for (size_t q = 0; q < 19; ++q) {
                        if (minIQSelAll[g][r][q]) selMatrix[r][q] = true;
                    }
                }
            }
        }
        outRow = selMatrix[selRank & 0x7u];
    } else {
        for (size_t s = 0; s < 8; ++s) {
            if ((uops[i].fuType & kSingleIQTable[s].fuMask) != 0) {
                outRow[kSingleIQTable[s].iqIdx] = true;
            }
        }
    }
}

} // namespace

Dispatch::Dispatch() {
    reset(true);
}

void Dispatch::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        rcTagTable.reset();
        intBusyTable.reset();
        fpBusyTable.reset();
        vecBusyTable.reset();
        v0BusyTable.reset();
        vlBusyTable.reset();

        singleStepState_reg = Reg<uint8_t>(1);
        robidxStepReg_reg.reset();
        uopSelIQ_reg.reset();
        issueQueueCount_reg.reset();

        iqBal_jmp_brh.resetInit();
        iqBal_alu.resetInit();
        iqBal_mul.resetInit();
        iqBal_falu_fmac.resetInit();
        iqBal_fdiv.resetInit();
        iqBal_ldu.resetInit();
        iqBal_sta_mou.resetInit();
        iqBal_vialu_vfalu_vfma.resetInit();
        iqBal_vldu_vstu.resetInit();

        io_renameIn.fill(Valid<DecodeOutUop>{});
        io_fromRename_valid.fill(false);
        io_fromRename_ready.fill(true);
        io_fromRename_bits.fill(RenameOutUop{});
        io_toRenameAllFire = true;
        io_enqRob_canAccept = true;
        io_enqRob_isEmpty = true;
        io_enqRob_needAlloc.fill(false);
        io_enqRob_req.fill(Valid<EnqRobUop>{});
        io_IQValidNumVec.fill(0);
        io_toIssueQueues_valid.fill(false);
        io_toIssueQueues_ready.fill(true);
        io_toIssueQueues_bits.fill(DispatchOutUop{});
        io_wbPregsInt.fill(Valid<uint8_t>{});
        io_wbPregsFp.fill(Valid<uint8_t>{});
        io_wbPregsVec.fill(Valid<uint8_t>{});
        io_wbPregsV0.fill(Valid<uint8_t>{});
        io_wbPregsVl.fill(Valid<uint8_t>{});
        io_wakeUpInt.fill(DispatchWakeUpPort{});
        io_wakeUpFp.fill(DispatchWakeUpPort{});
        io_og0Cancel.fill(false);
        io_ldCancel.fill(false);
        io_vlWriteBackInfo = VlWriteBackInfo{};
        io_fromLsqEnqCtrl_lsqHeadPtr = LSIdx{};
        io_toLsqEnqCtrl_canAccept = true;
        io_toLsqEnqCtrl_recoverStall = false;
        io_toLsqEnqCtrl_needAlloc.fill(0);
        io_toLsqEnqCtrl_iqAccept.fill(true);
        io_toLsqEnqCtrl_req.fill(Valid<LsqEnqReqBits>{});
        io_redirect = Valid<RtlRedirect>{};
        io_singleStep = false;
        io_lfst_req.fill(Valid<LFSTReq>{});
        io_lfst_resp.fill(Valid<LFSTResp>{});

        head = 0;
        tail = 0;
        count = 0;
        for (auto& u : buffer) {
            u = Decode::MicroOp{};
        }
    }
}

void Dispatch::evalComb() {
    // 1. BusyTables & RegCacheTagTable evaluation
    std::array<Valid<uint8_t>, DispatchWidth> allocInt{};
    std::array<Valid<uint8_t>, DispatchWidth> allocFp{};
    std::array<Valid<uint8_t>, DispatchWidth> allocVec{};
    std::array<Valid<uint8_t>, DispatchWidth> allocV0{};
    std::array<Valid<uint8_t>, DispatchWidth> allocVl{};

    for (size_t i = 0; i < DispatchWidth; ++i) {
        const auto& u = io_fromRename_bits[i];
        bool v = io_fromRename_valid[i];
        allocInt[i] = {v && u.rfWen && !u.isMove, u.pdest};
        allocFp[i]  = {v && u.fpWen, u.pdest};
        allocVec[i] = {v && u.vecWen, u.pdest};
        allocV0[i]  = {v && u.v0Wen, u.pdest};
        allocVl[i]  = {v && u.vlWen, u.pdestVl};
    }

    std::array<uint8_t, 16> intReadAddr{};
    std::array<bool, 16> intReadValid{};
    std::array<uint8_t, 24> fpReadAddr{};
    std::array<uint8_t, 24> vecReadAddr{};
    std::array<uint8_t, 8> v0ReadAddr{};
    std::array<uint8_t, 8> vlReadAddr{};

    for (size_t i = 0; i < DispatchWidth; ++i) {
        const auto& u = io_fromRename_bits[i];
        bool v = io_fromRename_valid[i];
        for (size_t s = 0; s < 2; ++s) {
            intReadAddr[i * 2 + s] = u.psrc[s];
            intReadValid[i * 2 + s] = v && RtlSrcType::isXp(u.srcType[s]);
        }
        for (size_t s = 0; s < 3; ++s) {
            fpReadAddr[i * 3 + s] = u.psrc[s];
            vecReadAddr[i * 3 + s] = u.psrc[s];
        }
        v0ReadAddr[i] = u.psrc[3];
        vlReadAddr[i] = u.psrcVl;
    }

    rcTagTable.evalComb(intReadValid, intReadAddr, io_wakeUpInt, allocInt, io_og0Cancel, io_ldCancel);

    // Filtered wakeups for IntBusyTable (9 ports: wakeUpInt[0..8])
    using IntWake = RtlBusyTable<224, 16, 9, true, true>::FilteredWakeUp;
    std::array<IntWake, 9> intWakes{};
    for (size_t w = 0; w < 6; ++w) {
        const auto& wk = io_wakeUpInt[w];
        bool cancel0 = wk.is0Lat && io_og0Cancel[RtlRegCacheTagTable::kIntOg0Idx[w]];
        intWakes[w].active = wk.valid && wk.rfWen &&
                             !rtlLoadShouldCancel(wk.loadDependency, io_ldCancel) && !cancel0;
        intWakes[w].pdest = wk.pdest;
        intWakes[w].shiftDep = {
            static_cast<uint8_t>((wk.loadDependency[0] << 1) & 0x3u),
            static_cast<uint8_t>((wk.loadDependency[1] << 1) & 0x3u),
            static_cast<uint8_t>((wk.loadDependency[2] << 1) & 0x3u),
        };
    }
    for (size_t w = 0; w < 3; ++w) {
        const auto& wk = io_wakeUpInt[6 + w];
        intWakes[6 + w].active = wk.valid && wk.rfWen;
        intWakes[6 + w].pdest = wk.pdest;
        intWakes[6 + w].shiftDep = {0, 0, 0};
        intWakes[6 + w].shiftDep[w] = 1u;
    }
    intBusyTable.evalComb(intReadAddr, allocInt, io_wbPregsInt, intWakes, io_ldCancel);

    // Filtered wakeups for FpBusyTable (7 ports: wakeUpInt[6..8] + wakeUpFp[0..3])
    using FpWake = RtlBusyTable<256, 24, 8, false, true>::FilteredWakeUp;
    std::array<FpWake, 7> fpWakes{};
    for (size_t w = 0; w < 3; ++w) {
        const auto& wk = io_wakeUpInt[6 + w];
        fpWakes[w].active = wk.valid && wk.fpWen;
        fpWakes[w].pdest = wk.pdest;
        fpWakes[w].shiftDep = {0, 0, 0};
        fpWakes[w].shiftDep[w] = 1u;
    }
    for (size_t w = 0; w < 4; ++w) {
        const auto& wk = io_wakeUpFp[w];
        fpWakes[3 + w].active = wk.valid && wk.fpWen &&
                                !rtlLoadShouldCancel(wk.loadDependency, io_ldCancel);
        fpWakes[3 + w].pdest = wk.pdest;
        fpWakes[3 + w].shiftDep = {
            static_cast<uint8_t>((wk.loadDependency[0] << 1) & 0x3u),
            static_cast<uint8_t>((wk.loadDependency[1] << 1) & 0x3u),
            static_cast<uint8_t>((wk.loadDependency[2] << 1) & 0x3u),
        };
    }
    fpBusyTable.evalComb(fpReadAddr, allocFp, io_wbPregsFp, fpWakes, io_ldCancel);

    // Filtered wakeups for VecBusyTable (2 ports: wakeUpInt[2], wakeUpFp[0])
    using VecWake = RtlBusyTable<128, 24, 6, false, false>::FilteredWakeUp;
    std::array<VecWake, 2> vecWakes{};
    vecWakes[0].active = io_wakeUpInt[2].valid && io_wakeUpInt[2].vecWen &&
                         !(io_wakeUpInt[2].is0Lat && io_og0Cancel[4]);
    vecWakes[0].pdest = io_wakeUpInt[2].pdest;
    vecWakes[1].active = io_wakeUpFp[0].valid && io_wakeUpFp[0].vecWen;
    vecWakes[1].pdest = io_wakeUpFp[0].pdest;
    vecBusyTable.evalComb(vecReadAddr, allocVec, io_wbPregsVec, vecWakes, io_ldCancel);

    // Filtered wakeups for V0BusyTable (2 ports: wakeUpInt[2], wakeUpFp[0])
    using V0Wake = RtlBusyTable<22, 8, 4, false, false>::FilteredWakeUp;
    std::array<V0Wake, 2> v0Wakes{};
    v0Wakes[0].active = io_wakeUpInt[2].valid && io_wakeUpInt[2].v0Wen &&
                        !(io_wakeUpInt[2].is0Lat && io_og0Cancel[4]);
    v0Wakes[0].pdest = io_wakeUpInt[2].pdest;
    v0Wakes[1].active = io_wakeUpFp[0].valid && io_wakeUpFp[0].v0Wen;
    v0Wakes[1].pdest = io_wakeUpFp[0].pdest;
    v0BusyTable.evalComb(v0ReadAddr, allocV0, io_wbPregsV0, v0Wakes, io_ldCancel);

    vlBusyTable.evalComb(vlReadAddr, allocVl, io_wbPregsVl, io_vlWriteBackInfo);

    // 2. allSrcState[8][4][4], allSrcStateVl[8], ignoreOldVdVec[8]
    std::array<std::array<std::array<bool, 4>, 4>, DispatchWidth> allSrcState{};
    std::array<bool, DispatchWidth> allSrcStateVl{};
    std::array<bool, DispatchWidth> ignoreOldVdVec{};

    for (size_t i = 0; i < DispatchWidth; ++i) {
        const auto& u = io_fromRename_bits[i];
        for (size_t j = 0; j < 4; ++j) {
            uint8_t st = u.srcType[j];
            bool imm = RtlSrcType::isImm(st);
            if (j < 2) {
                allSrcState[i][j][0] = (RtlSrcType::isXp(st) && intBusyTable.out_resp[i * 2 + j]) || imm;
            }
            if (j < 3) {
                allSrcState[i][j][1] = (RtlSrcType::isFp(st) && fpBusyTable.out_resp[i * 3 + j]) || imm;
                allSrcState[i][j][2] = (RtlSrcType::isVp(st) && vecBusyTable.out_resp[i * 3 + j]) || imm;
            }
            if (j == 3) {
                allSrcState[i][j][3] = (RtlSrcType::isV0(st) && v0BusyTable.out_resp[i]) || imm;
            }
        }
        allSrcStateVl[i] = vlBusyTable.out_resp[i] || !u.vlRen;

        // j = 2 (numRegSrcVf - 1 = 2) old_vd elimination check
        bool readEn = RtlSrcType::isVp(u.srcType[2]);
        bool vlIsVlmax = vlBusyTable.out_is_vlmax[i];
        bool vlIsNonZero = vlBusyTable.out_is_nonzero[i];
        bool ignoreTail = vlIsVlmax && (u.vpu.vm || u.vpu.vma) && !u.vpu.isWritePartVd;
        bool ignoreWhole = (u.vpu.vm || u.vpu.vma) && u.vpu.vta;
        bool ignoreOldVd = vlBusyTable.out_resp[i] && vlIsNonZero && !u.vpu.isDependOldVd &&
                           (ignoreTail || ignoreWhole);
        ignoreOldVdVec[i] = readEn && ignoreOldVd;
        allSrcState[i][2][2] = (readEn && (vecBusyTable.out_resp[i * 3 + 2] || ignoreOldVd)) ||
                               RtlSrcType::isImm(u.srcType[2]);
    }

    // 3. IQ balance & uopSelIQMatrix
    const auto& curSelIQ = uopSelIQ_reg.read();
    const auto& curIQCount = issueQueueCount_reg.read();

    std::array<uint8_t, ExuNum> needAppend{};
    std::array<uint8_t, ExuNum> nextIQCount{};
    std::array<uint8_t, ExuNum> iqCountAddEnq{};

    for (size_t exu = 0; exu < ExuNum; ++exu) {
        uint8_t iq = kExuDeqTable[exu].iqIdx;
        uint64_t fm = kExuDeqTable[exu].fuMask;
        uint8_t pc = 0;
        for (size_t u = 0; u < DispatchWidth; ++u) {
            if (curSelIQ[u][iq] && ((io_fromRename_bits[u].fuType & fm) != 0)) {
                ++pc;
            }
        }
        needAppend[exu] = pc;
        nextIQCount[exu] = static_cast<uint8_t>((io_IQValidNumVec[exu] + pc) & 0x1Fu);
        iqCountAddEnq[exu] = static_cast<uint8_t>((curIQCount[exu] + pc) & 0x1Fu);
    }
    issueQueueCount_reg.write(nextIQCount);

    std::array<std::array<std::array<bool, IssueQueueNum>, DispatchWidth>, 9> minIQSelAll{};
    iqBal_jmp_brh.evalComb({1, 3, 5}, {0, 1, 2}, iqCountAddEnq, needAppend, minIQSelAll[0]);
    iqBal_alu.evalComb({0, 2, 4, 6, 7, 8}, {0, 1, 2, 3, 4, 5}, iqCountAddEnq, needAppend, minIQSelAll[1]);
    iqBal_mul.evalComb({7, 8}, {4, 5}, iqCountAddEnq, needAppend, minIQSelAll[2]);
    iqBal_falu_fmac.evalComb({14, 15, 16, 17}, {11, 12, 13, 14}, iqCountAddEnq, needAppend, minIQSelAll[3]);
    iqBal_fdiv.evalComb({15, 16}, {12, 13}, iqCountAddEnq, needAppend, minIQSelAll[4]);
    iqBal_ldu.evalComb({9, 10, 11}, {6, 7, 8}, iqCountAddEnq, needAppend, minIQSelAll[5]);
    iqBal_sta_mou.evalComb({12, 13}, {9, 10}, iqCountAddEnq, needAppend, minIQSelAll[6]);
    iqBal_vialu_vfalu_vfma.evalComb({18, 19}, {15, 16}, iqCountAddEnq, needAppend, minIQSelAll[7]);
    iqBal_vldu_vstu.evalComb({20, 21}, {17, 18}, iqCountAddEnq, needAppend, minIQSelAll[8]);

    std::array<std::array<uint8_t, IssueQueueNum>, DispatchWidth> uopSelIQMatrix{};
    for (size_t i = 0; i < DispatchWidth; ++i) {
        for (size_t q = 0; q < IssueQueueNum; ++q) {
            uint8_t pc = 0;
            for (size_t r = 0; r <= i; ++r) {
                if (curSelIQ[r][q]) ++pc;
            }
            uopSelIQMatrix[i][q] = pc;
        }
    }

    std::array<bool, DispatchWidth> uopBlockByIQ{};
    for (size_t i = 0; i < DispatchWidth; ++i) {
        bool blk = false;
        for (size_t q = 0; q < IssueQueueNum; ++q) {
            uint8_t cnt = uopSelIQMatrix[i][q];
            bool qReady = io_toIssueQueues_ready[q * 2];
            if (qReady ? (cnt > 2u) : (cnt > 0u)) {
                blk = true;
                break;
            }
        }
        uopBlockByIQ[i] = blk;
    }

    // 4. allowDispatch, blockedByWaitForward, notBlockedByPrevious, thisCanActualOut, ready/fire
    std::array<bool, DispatchWidth> isLoadVec{};
    std::array<bool, DispatchWidth> isStoreVec{};
    std::array<bool, DispatchWidth> isAMOVec{};
    std::array<bool, DispatchWidth> isVLoadVec{};
    std::array<bool, DispatchWidth> isVStoreVec{};
    std::array<bool, DispatchWidth> isSegmentVec{};
    std::array<bool, DispatchWidth> isfofFixVlUop{};
    std::array<bool, DispatchWidth> allowDispatch{};

    for (size_t i = 0; i < DispatchWidth; ++i) {
        bool v = io_fromRename_valid[i];
        const auto& u = io_fromRename_bits[i];
        isLoadVec[i] = v && FuTypeOH::isLoad(u.fuType);
        isStoreVec[i] = v && FuTypeOH::isStore(u.fuType);
        isAMOVec[i] = v && FuTypeOH::isAMO(u.fuType);
        isVLoadVec[i] = v && FuTypeOH::isVLoad(u.fuType);
        isVStoreVec[i] = v && FuTypeOH::isVStore(u.fuType);
        isSegmentVec[i] = v && FuTypeOH::isVsegls(u.fuType);
        isfofFixVlUop[i] = u.vpu.isVleff && u.lastUop;

        bool prev = (i == 0) ? true : allowDispatch[i - 1];
        if ((isStoreVec[i] || isVStoreVec[i]) && !isSegmentVec[i] && !isfofFixVlUop[i]) {
            allowDispatch[i] = (u.lsqIdxEnd.sqIdx > io_fromLsqEnqCtrl_lsqHeadPtr.sqIdx) && prev;
        } else if ((isLoadVec[i] || isVLoadVec[i]) && !isSegmentVec[i] && !isfofFixVlUop[i]) {
            allowDispatch[i] = (u.lsqIdxEnd.lqIdx > io_fromLsqEnqCtrl_lsqHeadPtr.lqIdx) && prev;
        } else {
            allowDispatch[i] = prev;
        }
    }

    std::array<bool, DispatchWidth> isBlockBackward{};
    std::array<bool, DispatchWidth> isWaitForward{};
    std::array<bool, DispatchWidth> blockedByWaitForward{};
    std::array<bool, DispatchWidth> notBlockedByPrevious{};
    std::array<bool, DispatchWidth> thisCanActualOut{};
    std::array<bool, DispatchWidth> fire{};

    for (size_t i = 0; i < DispatchWidth; ++i) {
        isBlockBackward[i] = io_fromRename_valid[i] && io_fromRename_bits[i].blockBackward;
        isWaitForward[i] = io_fromRename_valid[i] && io_fromRename_bits[i].waitForward;
    }

    blockedByWaitForward[0] = !io_enqRob_isEmpty && isWaitForward[0];
    for (size_t i = 1; i < DispatchWidth; ++i) {
        bool prevAnyValid = false;
        for (size_t j = 0; j < i; ++j) {
            if (io_fromRename_valid[j]) prevAnyValid = true;
        }
        blockedByWaitForward[i] = blockedByWaitForward[i - 1] ||
                                  ((!io_enqRob_isEmpty || prevAnyValid) && isWaitForward[i]);
    }

    for (size_t i = 0; i < DispatchWidth; ++i) {
        bool nb = true;
        for (size_t j = 0; j < i; ++j) {
            if (isBlockBackward[j]) nb = false;
        }
        notBlockedByPrevious[i] = nb;
        thisCanActualOut[i] = !blockedByWaitForward[i] && nb && io_enqRob_canAccept;
        io_fromRename_ready[i] = allowDispatch[i] && !uopBlockByIQ[i] &&
                                 thisCanActualOut[i] && !io_toLsqEnqCtrl_recoverStall;
        fire[i] = io_fromRename_valid[i] && io_fromRename_ready[i];
    }

    bool allFire = true;
    for (size_t i = 0; i < DispatchWidth; ++i) {
        if (io_fromRename_valid[i] && !fire[i]) allFire = false;
    }
    io_toRenameAllFire = allFire;

    // 5. SingleStep FSM (0 = s_holdRobidx, 1 = s_updateRobidx)
    uint8_t curStepState = singleStepState_reg.read();
    RobPtr curStepReg = robidxStepReg_reg.read();
    uint8_t nextStepState = curStepState;
    RobPtr robidxStepHold{false, 0};

    if (!io_singleStep) {
        nextStepState = 1u;
    } else if (io_singleStep && fire[0]) {
        nextStepState = 0u;
        robidxStepHold = io_fromRename_bits[0].robIdx;
    }

    RobPtr robidxCanCommitStepping{false, 0};
    if (curStepState == 1u) {
        robidxCanCommitStepping = robidxStepHold;
    } else {
        if (io_redirect.valid) {
            robidxCanCommitStepping.flag = !curStepReg.flag;
            robidxCanCommitStepping.value = 0;
        } else {
            robidxCanCommitStepping = curStepReg;
        }
    }
    singleStepState_reg.write(nextStepState);
    robidxStepReg_reg.write(robidxCanCommitStepping);

    // 6. LFST requests, enqRob, enqLsq, and fromRenameUpdate
    std::array<Valid<DispatchOutUop>, DispatchWidth> fromRenameUpdate{};
    for (size_t i = 0; i < DispatchWidth; ++i) {
        const auto& u = io_fromRename_bits[i];
        RenameOutUop updated = u;
        if (u.isLUI()) {
            updated.psrc[0] = 0;
        }
        bool uopSingleStep = io_singleStep && (u.robIdx != robidxCanCommitStepping);
        updated.singleStep = uopSingleStep;

        // LFST request
        io_lfst_req[i].valid = fire[i] && updated.storeSetHit;
        io_lfst_req[i].bits.isstore = FuTypeOH::isStore(u.fuType);
        io_lfst_req[i].bits.ssid = updated.ssid;
        io_lfst_req[i].bits.robIdx = updated.robIdx;

        // ROB enqueue
        io_enqRob_needAlloc[i] = io_fromRename_valid[i];
        io_enqRob_req[i].valid = fire[i];
        io_enqRob_req[i].bits = EnqRobUop::fromRenameOut(updated);

        // LSQ enqueue
        if (!fire[i]) {
            io_toLsqEnqCtrl_needAlloc[i] = 0;
        } else if (isStoreVec[i] || isVStoreVec[i]) {
            io_toLsqEnqCtrl_needAlloc[i] = 2;
        } else if (isLoadVec[i] || isVLoadVec[i]) {
            io_toLsqEnqCtrl_needAlloc[i] = 1;
        } else {
            io_toLsqEnqCtrl_needAlloc[i] = 0;
        }
        io_toLsqEnqCtrl_req[i].valid = fire[i] && !isAMOVec[i] && !isSegmentVec[i] && !isfofFixVlUop[i];
        io_toLsqEnqCtrl_req[i].bits.uop_fuType = u.fuType;
        io_toLsqEnqCtrl_req[i].bits.uop_uopIdx = u.uopIdx;
        io_toLsqEnqCtrl_req[i].bits.uop_robIdx = u.robIdx;
        io_toLsqEnqCtrl_req[i].bits.uop_numLsElem = u.numLsElem;
        io_toLsqEnqCtrl_req[i].bits.reqStartPtr = u.lsqIdxStart;
        io_toLsqEnqCtrl_req[i].bits.reqEndPtr = u.lsqIdxEnd;
        io_toLsqEnqCtrl_iqAccept[i] = !io_fromRename_valid[i] || fire[i];

        // DispatchOutUop update
        auto& du = fromRenameUpdate[i].bits;
        du.isRVC = u.lastIsRVC;
        du.fixedTaken = u.fixedTaken;
        du.predTaken = u.predTaken;
        du.ftqPtr = u.ftqPtr + (u.crossFtq ? 1u : 0u);
        du.ftqOffset = u.ftqLastOffset;

        du.srcType = u.srcType;
        if (ignoreOldVdVec[i]) {
            du.srcType[2] = RtlSrcType::NO;
        }
        du.fuType = u.fuType;
        du.fuOpType = u.fuOpType;
        du.rfWen = u.rfWen;
        du.fpWen = u.fpWen;
        du.vecWen = u.vecWen;
        du.v0Wen = u.v0Wen;
        du.vlWen = u.vlWen;
        du.selImm = u.selImm;
        du.imm = u.imm;
        du.fpu = u.fpu;
        du.vpu = u.vpu;
        du.vpu.vuopIdx = u.uopIdx;
        du.vpu.lastUop = u.lastUop;
        du.wfflags = u.wfflags;
        du.uopIdx = u.uopIdx;
        du.lastUop = u.lastUop;
        du.psrc = u.psrc;
        du.psrcVl = u.psrcVl;
        du.pdest = u.pdest;
        du.pdestVl = u.pdestVl;
        du.robIdx = u.robIdx;
        du.numLsElem = u.numLsElem;
        du.rasAction = RtlItype::rasAction(u.traceBlockInPipe.itype);

        du.storeSetHit = u.storeSetHit;
        du.ssid = u.ssid;
        du.loadWaitBit = io_lfst_resp[i].bits.shouldWait;
        du.waitForRobIdx = io_lfst_resp[i].bits.robIdx;
        du.loadWaitStrict = u.loadWaitStrict && io_lfst_resp[i].bits.shouldWait &&
                            io_lfst_resp[i].bits.strictShouldWait;

        for (size_t s = 0; s < 3; ++s) {
            uint8_t st = u.srcType[s];
            const auto& fpDep = fpBusyTable.out_loadDep[i * 3 + s];
            if (s < 2) {
                const auto& intDep = intBusyTable.out_loadDep[i * 2 + s];
                for (size_t d = 0; d < 3; ++d) {
                    uint8_t val = 0;
                    if (RtlSrcType::isFp(st)) val |= fpDep[d];
                    if (RtlSrcType::isXp(st)) val |= intDep[d];
                    du.srcLoadDependency[s][d] = val;
                }
            } else {
                du.srcLoadDependency[s] = RtlSrcType::isFp(st) ? fpDep : std::array<uint8_t, 3>{0, 0, 0};
            }
        }
        du.srcLoadDependency[3] = {0, 0, 0};
        du.srcLoadDependency[4] = {0, 0, 0};

        for (size_t s = 0; s < 2; ++s) {
            du.useRegCache[s] = rcTagTable.out_valid[i * 2 + s];
            du.regCacheIdx[s] = rcTagTable.out_addr[i * 2 + s];
        }
        du.lqIdx = u.lsqIdxStart.lqIdx;
        du.sqIdx = u.lsqIdxStart.sqIdx;
        du.singleStep = uopSingleStep;
        du.isDropAmocasSta = u.isAMOCAS() && ((u.uopIdx & 1u) == 0u);
        du.debug_pc = u.pc;
        du.debug_instr = u.instr;

        fromRenameUpdate[i].valid = fire[i] && !u.isMove && !u.hasException && !uopSingleStep;
    }

    // 7. Route fromRenameUpdate to 38 IQ enqueue channels
    for (size_t q = 0; q < IssueQueueNum; ++q) {
        for (size_t e = 0; e < 2; ++e) {
            size_t ch = q * 2 + e;
            uint8_t targetCnt = static_cast<uint8_t>(e + 1);

            bool found = false;
            size_t selIdx = DispatchWidth - 1;
            for (size_t i = 0; i < DispatchWidth; ++i) {
                if (uopSelIQMatrix[i][q] == targetCnt) {
                    found = true;
                    selIdx = i;
                    break;
                }
            }

            last_iq_sel_uop_idx[ch] = static_cast<uint8_t>(selIdx);
            io_toIssueQueues_valid[ch] = found ? fromRenameUpdate[selIdx].valid : false;
            DispatchOutUop outUop = fromRenameUpdate[selIdx].bits;
            for (size_t j = 0; j < 4; ++j) {
                uint8_t mask = kIQSrcStateMask[q][j];
                bool rdy = false;
                for (size_t k = 0; k < 4; ++k) {
                    if (((mask >> k) & 1u) != 0 && allSrcState[selIdx][j][k]) {
                        rdy = true;
                    }
                }
                outUop.srcState[j] = rdy;
            }
            outUop.srcState[4] = false;
            outUop.srcStateVl = allSrcStateVl[selIdx];
            io_toIssueQueues_bits[ch] = outUop;
        }
    }

    // 8. uopSelIQ next-state update
    auto nextSelIQ = curSelIQ;
    std::array<DecodeOutUop, DispatchWidth> renInBits{};
    std::array<bool, DispatchWidth> renInValids{};
    for (size_t i = 0; i < DispatchWidth; ++i) {
        renInBits[i] = io_renameIn[i].bits;
        renInValids[i] = io_renameIn[i].valid;
    }

    for (size_t i = 0; i < DispatchWidth; ++i) {
        if (io_toRenameAllFire) {
            computeUopSelRow(i, renInBits, renInValids, minIQSelAll, nextSelIQ[i]);
        } else if (io_fromRename_valid[i] && !io_fromRename_ready[i]) {
            computeUopSelRow(i, io_fromRename_bits, io_fromRename_valid, minIQSelAll, nextSelIQ[i]);
        } else if (fire[i]) {
            nextSelIQ[i].fill(false);
        }
    }
    uopSelIQ_reg.write(nextSelIQ);
}

void Dispatch::applyLfstResp() {
    for (size_t ch = 0; ch < IQEnqSum; ++ch) {
        size_t i = last_iq_sel_uop_idx[ch] & 0x7u;
        const auto& u = io_fromRename_bits[i];
        auto& du = io_toIssueQueues_bits[ch];
        du.loadWaitBit = io_lfst_resp[i].bits.shouldWait;
        du.waitForRobIdx = io_lfst_resp[i].bits.robIdx;
        du.loadWaitStrict = u.loadWaitStrict && io_lfst_resp[i].bits.shouldWait &&
                            io_lfst_resp[i].bits.strictShouldWait;
    }
}

void Dispatch::posedge() {
    rcTagTable.posedge(in_reset);
    intBusyTable.posedge(in_reset);
    fpBusyTable.posedge(in_reset);
    vecBusyTable.posedge(in_reset);
    v0BusyTable.posedge(in_reset);
    vlBusyTable.posedge(in_reset);

    if (in_reset) {
        singleStepState_reg = Reg<uint8_t>(1);
        robidxStepReg_reg.reset();
    } else {
        singleStepState_reg.posedge();
        robidxStepReg_reg.posedge();
    }

    // Non-reset registers in RTL latch on every posedge (including during reset)
    uopSelIQ_reg.posedge();
    issueQueueCount_reg.posedge();
    iqBal_jmp_brh.posedge();
    iqBal_alu.posedge();
    iqBal_mul.posedge();
    iqBal_falu_fmac.posedge();
    iqBal_fdiv.posedge();
    iqBal_ldu.posedge();
    iqBal_sta_mou.posedge();
    iqBal_vialu_vfalu_vfma.posedge();
    iqBal_vldu_vstu.posedge();
}

bool Dispatch::push(const Decode::MicroOp& uop) {
    if (in_reset || !canAccept(1)) return false;
    buffer[head] = uop;
    head = (head + 1) % BufferSize;
    count++;
    return true;
}

size_t Dispatch::dispatchToQueues(std::array<Decode::MicroOp, DispatchWidth>& out_uops, size_t max_count) {
    if (in_reset || count == 0) return 0;
    size_t dispatched = 0;
    while (dispatched < max_count && count > 0) {
        out_uops[dispatched] = buffer[tail];
        tail = (tail + 1) % BufferSize;
        count--;
        dispatched++;
    }
    return dispatched;
}

void Dispatch::flush() {
    head = 0;
    tail = 0;
    count = 0;
}

} // namespace gem5::kmhv3
