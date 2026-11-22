#include "cpu/kmhv3/ctrlblock/rename.hh"

namespace gem5::kmhv3 {

namespace {

uint8_t encodeIretire(uint8_t instrNum, uint8_t nonRvcNum) noexcept {
    if (instrNum == 0 || instrNum > 8 || nonRvcNum > instrNum) return 0u;
    // instrSizeTable = (1 to 8).flatMap(n => (0 to n).map(nr => (n, nr)))
    // Offset of n is sum_{k=1}^{n-1}(k + 1) = (n - 1) * (n + 2) / 2
    uint32_t offset = ((static_cast<uint32_t>(instrNum) - 1u) * (static_cast<uint32_t>(instrNum) + 2u)) / 2u;
    return static_cast<uint8_t>(offset + nonRvcNum + 1u);
}

uint8_t jumpTypeGen(uint64_t fuType, uint16_t fuOpType, uint8_t rd, uint8_t rs1) noexcept {
    bool isJal = FuTypeOH::isJump(fuType) && (fuOpType == 0b1111000u);
    bool isJalr = FuTypeOH::isJump(fuType) && (fuOpType == 0b1111001u);
    bool isBranch = FuTypeOH::isBrh(fuType);
    if (!isBranch && !isJal && !isJalr) return RtlItype::NONE;

    if (isBranch) return RtlItype::NON_TAKEN;

    bool rdLink = (rd == 1u || rd == 5u);
    bool rsLink = (rs1 == 1u || rs1 == 5u);
    bool eq = (rd == rs1);
    bool rdX0 = (rd == 0u);

    if (isJalr && rdLink && (!rsLink || eq)) return RtlItype::UNINFERABLE_CALL;
    if (isJal && rdLink) return RtlItype::INFERABLE_CALL;
    if (isJalr && rdX0 && !rsLink) return RtlItype::UNINFERABLE_TAIL_CALL;
    if (isJal && rdX0) return RtlItype::INFERABLE_TAIL_CALL;
    if (isJalr && rdLink && rsLink && !eq) return RtlItype::COROUTINE_SWAP;
    if (isJalr && !rdLink && rsLink) return RtlItype::FUNCTION_RETURN;
    if (isJalr && !rdLink && !rdX0 && !rsLink) return RtlItype::OTHER_UNINFERABLE_JUMP;
    if (isJal && !rdLink && !rdX0) return RtlItype::OTHER_INFERABLE_JUMP;
    return RtlItype::NONE;
}

uint8_t calcNumLsElem(const DecodeOutUop& u) noexcept {
    if (!FuTypeOH::isVls(u.fuType)) return 1u;
    if (u.vpu.isVleff && u.lastUop) return 1u;
    bool isSeg = FuTypeOH::isVsegls(u.fuType);
    uint8_t mop = (u.fuOpType >> 5) & 0x3u;
    bool isAllUS = (mop == 0u) && (((u.fuOpType >> 8) & 1u) != ((u.fuOpType >> 7) & 1u));
    (void)isSeg;
    if (isAllUS) return 2u; // VecMemUnitStrideMaxFlowNum = 2
    uint8_t lmulCnt = ((u.vpu.vlmul & 0x4u) != 0) ? 1u : static_cast<uint8_t>(1u << (u.vpu.vlmul & 0x3u));
    uint8_t vlenBytes = 16u;
    uint8_t elemBytes = static_cast<uint8_t>(1u << (u.vpu.vsew & 0x3u));
    uint8_t perReg = vlenBytes / elemBytes;
    return static_cast<uint8_t>(perReg * lmulCnt);
}

} // namespace

void CompressUnit::eval(const std::array<Valid<DecodeOutUop>, RenameWidth>& in,
                        const std::array<bool, RenameWidth>& oddFtqVec,
                        std::array<bool, RenameWidth>& needRobFlags,
                        std::array<uint8_t, RenameWidth>& instrSizes,
                        std::array<uint8_t, RenameWidth>& masks,
                        std::array<bool, RenameWidth>& canCompressVec) noexcept {
    std::array<int, 2 * RenameWidth + 2> key{};
    key.fill(0);

    for (size_t i = 0; i < RenameWidth; ++i) {
        bool noExc = (in[i].bits.exceptionVec == 0) && !RtlTriggerAction::isDmode(in[i].bits.trigger);
        bool cc = in[i].valid && in[i].bits.lastUop && noExc && in[i].bits.canRobCompress;
        canCompressVec[i] = cc;
        // backendParams.robCompressEn == false in DefaultConfig
        int k0 = cc ? 1 : 0;
        int k1 = (cc && !oddFtqVec[i]) ? 1 : 0;
        key[1 + 2 * i] = k0;
        key[1 + 2 * i + 1] = k1;
    }

    auto cntL = [&](int idx) {
        int c = 0;
        for (int p = idx; p >= 1 && key[p] == 1; --p) ++c;
        return c;
    };
    auto cntR = [&](int idx) {
        int c = 0;
        for (int p = idx; p <= static_cast<int>(2 * RenameWidth) && key[p] == 1; ++p) ++c;
        return c;
    };

    for (size_t idx = 0; idx < RenameWidth; ++idx) {
        int e0 = (~(key[1 + 2 * idx] & key[2 + 2 * idx])) & 1;
        int e1 = (~(key[2 + 2 * idx] & key[3 + 2 * idx])) & 1;
        needRobFlags[idx] = ((e0 | e1) != 0);

        int pos = static_cast<int>(2 * idx + 1);
        if (key[pos] == 0) {
            instrSizes[idx] = 1u;
            masks[idx] = static_cast<uint8_t>(1u << idx);
        } else {
            int l = cntL(pos);
            int r = cntR(pos);
            int sz = (l + r) / 2;
            instrSizes[idx] = static_cast<uint8_t>(sz);
            int start = static_cast<int>(idx) - ((l - 1) / 2);
            uint8_t m = 0;
            for (int b = 0; b < sz; ++b) {
                int slot = start + b;
                if (slot >= 0 && slot < static_cast<int>(RenameWidth)) {
                    m |= static_cast<uint8_t>(1u << slot);
                }
            }
            masks[idx] = m;
        }
    }
}

Rename::Rename() {
    reset(true);
}

void Rename::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        intRat.reset();
        fpRat.reset();
        vecRat.reset();
        v0Rat.reset();
        vlRat.reset();

        intFreeList.reset();
        fpFreeList.reset();
        vecFreeList.reset();
        v0FreeList.reset();
        vlFreeList.reset();

        robIdxHead_reg.reset();
        lastCycleMisprediction_reg.reset();
        lastCycleCreateSnpt_reg.reset();
        notInSameSnpt_reg.reset();

        int_old_pdest_d1_reg.reset();
        fp_free_req_reg.reset();
        vec_free_req_reg.reset();
        v0_free_req_reg.reset();
        vl_free_req_reg.reset();

        for (size_t i = 0; i < RabCommitWidth; ++i) {
            v0OldValid_d1_reg[i].reset();
            v0OldValid_d2_reg[i].reset();
            v0OldBits_reg[i].reset();
            vecOldValid_d1_reg[i].reset();
            vecOldValid_d2_reg[i].reset();
            vecOldBits_reg[i].reset();
        }

        io_hartId = 0;
        io_redirect = Valid<RtlRedirect>{};
        io_rabCommits = RabCommitIO{};
        io_vlCommits = VlCommitIO{};
        io_in_valid.fill(false);
        io_in_ready.fill(false);
        io_in_bits.fill(DecodeOutUop{});
        io_validVec.fill(false);
        io_fusionInfo.fill(FusionDecodeInfo{});
        io_isFusionVec.fill(false);
        io_fusionCross2FtqVec.fill(false);
        io_ssit.fill(SSITEntry{});
        io_waittable.fill(false);

        for (size_t i = 0; i < RenameWidth; ++i) {
            io_intReadPorts[i] = {RatReadPort{}, RatReadPort{}};
            io_fpReadPorts[i] = {RatReadPort{}, RatReadPort{}, RatReadPort{}};
            io_vecReadPorts[i] = {RatReadPort{}, RatReadPort{}, RatReadPort{}};
            io_v0ReadPorts[i] = RatReadPort{};
            io_vlReadPorts[i] = RatReadPort{};
        }

        io_toLsqEnqCtrl_req.fill(Valid<LsqPreCalcReq>{});
        io_toLsqEnqCtrl_respStartPtr.fill(LSIdx{});
        io_toLsqEnqCtrl_respEndPtr.fill(LSIdx{});
        io_toLsqEnqCtrl_canAccept = true;

        io_out_valid.fill(false);
        io_out_ready.fill(false);
        io_out_bits.fill(RenameOutUop{});

        io_singleStep = false;
        io_snpt = SnapshotPort{};
        io_ratSnpt = SnapshotPort{};
        io_snptLastEnq = Valid<RobPtr>{};
        io_snptIsFull = false;
        io_ratOldPdest_v0.fill(Valid<uint8_t>{});
        io_ratOldPdest_vec.fill(Valid<uint8_t>{});

        // Legacy standalone state
        int_freelist.clear();
        fp_freelist.clear();
        for (size_t i = 0; i < ArchRegCount; ++i) {
            int_rat[i] = static_cast<uint8_t>(i);
            committed_int_rat[i] = static_cast<uint8_t>(i);
            fp_rat[i] = static_cast<uint8_t>(i);
        }
        for (size_t p = ArchRegCount; p < IntPregCount; ++p) {
            int_freelist.push_back(static_cast<uint8_t>(p));
        }
        for (size_t p = ArchRegCount; p < FpPregCount; ++p) {
            fp_freelist.push_back(static_cast<uint8_t>(p));
        }
        for (auto& snap : snapshots) snap = Snapshot{};
        snpt_enq_ptr = 0;
        snpt_deq_ptr = 0;
        snpt_count = 0;
    }
}

void Rename::evalPreLsq() {
    // Evaluate FreeList current outputs (io_canAllocate depends only on registers!)
    for (size_t i = 0; i < RenameWidth; ++i) {
        bool isMv = io_in_bits[i].isMove;
        intFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].rfWen && !isMv;
        fpFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].fpWen;
        vecFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].vecWen;
        v0FreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].v0Wen;
        vlFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].vlWen;
    }
    intFreeList.evalOutputs();
    fpFreeList.evalOutputs();
    vecFreeList.evalOutputs();
    v0FreeList.evalOutputs();
    vlFreeList.evalOutputs();

    bool allFlCanAlloc = intFreeList.io_canAllocate &&
                         fpFreeList.io_canAllocate &&
                         vecFreeList.io_canAllocate &&
                         v0FreeList.io_canAllocate &&
                         vlFreeList.io_canAllocate;
    bool notWalk = !io_rabCommits.isWalk && !io_vlCommits.isWalk;

    for (size_t i = 0; i < RenameWidth; ++i) {
        uint8_t numElem = calcNumLsElem(io_in_bits[i]);
        bool isAmo = FuTypeOH::isAMO(io_in_bits[i].fuType);
        bool isSeg = FuTypeOH::isVsegls(io_in_bits[i].fuType);
        bool isFofFix = io_in_bits[i].vpu.isVleff && io_in_bits[i].lastUop;
        bool outValid = io_in_valid[i] && allFlCanAlloc && notWalk && io_toLsqEnqCtrl_canAccept;

        io_toLsqEnqCtrl_req[i].valid = outValid && io_out_ready[0] && !isAmo && !isSeg && !isFofFix;
        io_toLsqEnqCtrl_req[i].bits.num = numElem;
        io_toLsqEnqCtrl_req[i].bits.fuType = io_in_bits[i].fuType;
    }
}

void Rename::evalPostLsq() {
    bool dispatchCanAcc = io_out_ready[0];

    // 1. Evaluate FreeList allocation outputs
    for (size_t i = 0; i < RenameWidth; ++i) {
        bool isMv = io_in_bits[i].isMove;
        intFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].rfWen && !isMv;
        fpFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].fpWen;
        vecFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].vecWen;
        v0FreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].v0Wen;
        vlFreeList.io_allocateReq[i] = io_in_valid[i] && io_in_bits[i].vlWen;

        intFreeList.io_walkReq[i] = io_rabCommits.walkValid[i] && io_rabCommits.info[i].rfWen && !io_rabCommits.info[i].isMove;
        fpFreeList.io_walkReq[i] = io_rabCommits.walkValid[i] && io_rabCommits.info[i].fpWen;
        vecFreeList.io_walkReq[i] = io_rabCommits.walkValid[i] && io_rabCommits.info[i].vecWen;
        v0FreeList.io_walkReq[i] = io_rabCommits.walkValid[i] && io_rabCommits.info[i].v0Wen;
        vlFreeList.io_walkReq[i] = io_vlCommits.walkValid[i];
    }

    intFreeList.evalOutputs();
    fpFreeList.evalOutputs();
    vecFreeList.evalOutputs();
    v0FreeList.evalOutputs();
    vlFreeList.evalOutputs();

    intFreeList.io_redirect = io_redirect.valid;
    fpFreeList.io_redirect = io_redirect.valid;
    vecFreeList.io_redirect = io_redirect.valid;
    v0FreeList.io_redirect = io_redirect.valid;
    vlFreeList.io_redirect = io_redirect.valid;

    intFreeList.io_walk = io_rabCommits.isWalk;
    fpFreeList.io_walk = io_rabCommits.isWalk;
    vecFreeList.io_walk = io_rabCommits.isWalk;
    v0FreeList.io_walk = io_rabCommits.isWalk;
    vlFreeList.io_walk = io_vlCommits.isWalk;

    bool ic = intFreeList.io_canAllocate;
    bool fc = fpFreeList.io_canAllocate;
    bool vc = vecFreeList.io_canAllocate;
    bool v0c = v0FreeList.io_canAllocate;
    bool vlc = vlFreeList.io_canAllocate;
    bool lsqAcc = io_toLsqEnqCtrl_canAccept;

    intFreeList.io_doAllocate = (fc && vc && v0c && vlc && lsqAcc && dispatchCanAcc) || io_rabCommits.isWalk;
    fpFreeList.io_doAllocate  = (ic && vc && v0c && vlc && lsqAcc && dispatchCanAcc) || io_rabCommits.isWalk;
    vecFreeList.io_doAllocate = (ic && fc && v0c && vlc && lsqAcc && dispatchCanAcc) || io_rabCommits.isWalk;
    v0FreeList.io_doAllocate  = (ic && fc && vc && vlc && lsqAcc && dispatchCanAcc) || io_rabCommits.isWalk;
    vlFreeList.io_doAllocate  = (ic && fc && vc && v0c && lsqAcc && dispatchCanAcc) || io_vlCommits.isWalk;

    bool canOut = dispatchCanAcc && ic && fc && vc && v0c && vlc &&
                  !io_rabCommits.isWalk && !io_vlCommits.isWalk && lsqAcc;

    // 2. Read current RAT values (from T1 regs inside each RenameTable)
    for (size_t i = 0; i < RenameWidth; ++i) {
        intRat.io_readPorts[2 * i + 0] = io_intReadPorts[i][0];
        intRat.io_readPorts[2 * i + 1] = io_intReadPorts[i][1];
        for (size_t p = 0; p < 3; ++p) {
            fpRat.io_readPorts[3 * i + p] = io_fpReadPorts[i][p];
            vecRat.io_readPorts[3 * i + p] = io_vecReadPorts[i][p];
        }
        v0Rat.io_readPorts[i] = io_v0ReadPorts[i];
        vlRat.io_readPorts[i] = io_vlReadPorts[i];
    }
    // Preliminary evalComb on RATs to populate io_readPorts[..].data, io_old_pdest, io_need_free
    intRat.evalComb();
    fpRat.evalComb();
    vecRat.evalComb();
    v0Rat.evalComb();
    vlRat.evalComb();

    for (size_t i = 0; i < RenameWidth; ++i) {
        io_intReadPorts[i][0].data = intRat.io_readPorts[2 * i + 0].data;
        io_intReadPorts[i][1].data = intRat.io_readPorts[2 * i + 1].data;
        for (size_t p = 0; p < 3; ++p) {
            io_fpReadPorts[i][p].data = fpRat.io_readPorts[3 * i + p].data;
            io_vecReadPorts[i][p].data = vecRat.io_readPorts[3 * i + p].data;
        }
        io_v0ReadPorts[i].data = v0Rat.io_readPorts[i].data;
        io_vlReadPorts[i].data = vlRat.io_readPorts[i].data;
    }

    // 3. CompressUnit & robIdxHead
    std::array<bool, RenameWidth> crossFtqNumVec{};
    std::array<bool, RenameWidth> oddFtqVec{};
    std::array<bool, RenameWidth> fusionValidVec{};
    uint8_t isFusionMask = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_isFusionVec[i]) isFusionMask |= static_cast<uint8_t>(1u << i);
        fusionValidVec[i] = io_isFusionVec[i] && !io_fusionCross2FtqVec[i];
        bool lastFtq = io_in_bits[i].isLastInFtqEntry;
        bool canComp = io_in_bits[i].canRobCompress;
        if (i == 0) {
            crossFtqNumVec[0] = canComp && lastFtq;
            oddFtqVec[0] = false;
        } else {
            crossFtqNumVec[i] = (crossFtqNumVec[i - 1] ^ lastFtq) && canComp;
            oddFtqVec[i] = crossFtqNumVec[i - 1] && lastFtq;
        }
    }
    uint8_t isFusionPairMask = static_cast<uint8_t>((isFusionMask << 1) | isFusionMask);

    std::array<Valid<DecodeOutUop>, RenameWidth> compIn{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        compIn[i].valid = io_validVec[i] && !io_singleStep;
        compIn[i].bits = io_in_bits[i];
        bool isFusPair = ((isFusionPairMask >> i) & 1u) != 0;
        compIn[i].bits.canRobCompress = io_in_bits[i].canRobCompress && isFusPair; // robCompressEn == false
    }

    std::array<bool, RenameWidth> needRobFlags{};
    std::array<uint8_t, RenameWidth> instrSizesVec{};
    std::array<uint8_t, RenameWidth> compressMasksVec{};
    std::array<bool, RenameWidth> canCompressVec{};
    CompressUnit::eval(compIn, oddFtqVec, needRobFlags, instrSizesVec, compressMasksVec, canCompressVec);

    uint32_t validCount = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_validVec[i] && io_in_bits[i].lastUop && needRobFlags[i]) ++validCount;
    }

    RobPtr robIdxHead = robIdxHead_reg.read();
    bool lastCycleMispred = lastCycleMisprediction_reg.read();
    RobPtr robIdxHeadNext = robIdxHead;
    if (io_redirect.valid) {
        robIdxHeadNext = io_redirect.bits.robIdx;
    } else if (lastCycleMispred) {
        robIdxHeadNext = robIdxHead + 1u;
    } else if (canOut) {
        robIdxHeadNext = robIdxHead + validCount;
    }
    robIdxHead_reg.write(robIdxHeadNext);
    lastCycleMisprediction_reg.write(io_redirect.valid && !io_redirect.bits.flushItself());

    // 4. Build uops[0..7]
    std::array<RenameOutUop, RenameWidth> uops{};
    std::array<bool, RenameWidth> needIntDest{};
    std::array<bool, RenameWidth> needFpDest{};
    std::array<bool, RenameWidth> needVecDest{};
    std::array<bool, RenameWidth> needV0Dest{};
    std::array<bool, RenameWidth> needVlDest{};
    std::array<bool, RenameWidth> isMove{};
    std::array<uint8_t, RenameWidth> instrSize{};

    uint8_t isMoveMask = 0;
    uint8_t fusionValidMask = 0;
    uint8_t lastFtqMask = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        isMove[i] = io_in_bits[i].isMove;
        if (isMove[i]) isMoveMask |= static_cast<uint8_t>(1u << i);
        if (fusionValidVec[i]) fusionValidMask |= static_cast<uint8_t>(1u << i);
        if (io_in_bits[i].isLastInFtqEntry) lastFtqMask |= static_cast<uint8_t>(1u << i);
    }

    uint32_t robOffset = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        const auto& in = io_in_bits[i];
        auto& u = uops[i];
        u.instr = in.instr;
        u.pc = in.pc;
        u.exceptionVec = in.exceptionVec;
        u.satpFlushFirstFetchFault = in.satpFlushFirstFetchFault;
        u.isFetchMalAddr = in.isFetchMalAddr;
        u.trigger = in.trigger;
        u.isRVC = in.isRVC;
        u.fixedTaken = in.fixedTaken;
        u.predTaken = in.predTaken;
        u.crossPageIPFFix = in.crossPageIPFFix;
        u.ftqPtr = in.ftqPtr;
        u.ftqOffset = in.ftqOffset;
        u.commitType = in.commitType;
        u.srcType = in.srcType;
        u.lsrc = in.lsrc;
        u.ldest = in.ldest;
        u.fuType = in.fuType;
        u.fuOpType = in.fuOpType;
        u.rfWen = in.rfWen;
        u.fpWen = in.fpWen;
        u.vecWen = in.vecWen;
        u.v0Wen = in.v0Wen;
        u.vlWen = in.vlWen;
        u.vlRen = in.vlRen;
        u.waitForward = in.waitForward;
        u.blockBackward = in.blockBackward;
        u.flushPipe = in.flushPipe;
        u.selImm = in.selImm;
        u.imm = in.imm;
        u.fpu = in.fpu;
        u.vpu = in.vpu;
        u.vlsInstr = in.vlsInstr;
        u.wfflags = in.wfflags;
        u.isMove = in.isMove;
        u.uopIdx = in.uopIdx;
        u.isVset = in.isVset;
        u.firstUop = in.firstUop;
        u.lastUop = in.lastUop;
        u.numUops = in.numUops;
        u.numWB = in.numWB;
        u.singleStep = io_singleStep;

        u.numLsElem = calcNumLsElem(in);
        u.lsqIdxStart = io_toLsqEnqCtrl_respStartPtr[i];
        u.lsqIdxEnd = io_toLsqEnqCtrl_respEndPtr[i];

        u.storeSetHit = io_ssit[i].valid;
        u.loadWaitStrict = io_ssit[i].strict && io_ssit[i].valid;
        u.ssid = io_ssit[i].ssid;
        u.loadWaitBit = io_waittable[i];
        u.crossFtq = false;
        u.crossFtqCommit = 0;
        u.ftqLastOffset = in.ftqOffset;
        u.lastIsRVC = in.isRVC;

        needIntDest[i] = io_in_valid[i] && in.rfWen;
        needFpDest[i] = io_in_valid[i] && in.fpWen;
        needVecDest[i] = io_in_valid[i] && in.vecWen;
        needV0Dest[i] = io_in_valid[i] && in.v0Wen;
        needVlDest[i] = io_in_valid[i] && in.vlWen;

        io_in_ready[i] = !io_in_valid[0] || canOut;

        u.robIdx = robIdxHead + robOffset;
        if (io_validVec[i] && in.lastUop && needRobFlags[i]) ++robOffset;

        instrSize[i] = static_cast<uint8_t>(instrSizesVec[i] + (io_fusionCross2FtqVec[i] ? 1u : 0u));
        u.fusionNum = static_cast<uint8_t>(__builtin_popcount(compressMasksVec[i] & isFusionMask));

        bool hasExcpExceptFlush = (u.exceptionVec != 0) || RtlTriggerAction::isDmode(u.trigger);
        if (isMove[i] || hasExcpExceptFlush) {
            u.numWB = 0;
        }

        uint8_t mergedMvFus = static_cast<uint8_t>(__builtin_popcount(compressMasksVec[i] & (isMoveMask | fusionValidMask)));
        if (i > 0 && !needRobFlags[i - 1]) {
            u.firstUop = false;
            u.ftqPtr = uops[i - 1].ftqPtr;
            u.ftqOffset = uops[i - 1].ftqOffset;
            u.isRVC = uops[i - 1].isRVC;
            u.numWB = static_cast<uint8_t>(instrSizesVec[i] - mergedMvFus);
        }
        if (!needRobFlags[i]) {
            u.lastUop = false;
            u.numWB = static_cast<uint8_t>(instrSizesVec[i] - mergedMvFus);
        } else {
            u.crossFtqCommit = static_cast<uint8_t>(__builtin_popcount(compressMasksVec[i] & lastFtqMask));
            u.crossFtq = ((u.crossFtqCommit & 2u) != 0) || (((u.crossFtqCommit & 1u) != 0) && !in.isLastInFtqEntry);
        }

        // Compressed wfflags / dirtyFs / dirtyVs across mask
        bool anyWfflags = false;
        bool anyFpWen = false;
        bool anyDirtyVs = false;
        uint8_t nonRvcCnt = 0;
        for (size_t b = 0; b < RenameWidth; ++b) {
            if ((compressMasksVec[i] >> b) & 1u) {
                if (io_in_bits[b].wfflags) anyWfflags = true;
                if (io_in_bits[b].fpWen) anyFpWen = true;
                uint8_t sp = io_in_bits[b].uopSplitType;
                bool isAmocasSp = (sp == 0b110101u || sp == 0b110111u);
                bool noDirtyVop =
                    (FuTypeOH::has(io_in_bits[b].fuType, FuTypeOH::VMOVE) &&
                     (io_in_bits[b].fuOpType == 0b110u || io_in_bits[b].fuOpType == 0b100u)) ||
                    (FuTypeOH::has(io_in_bits[b].fuType, FuTypeOH::VIPU) &&
                     (io_in_bits[b].fuOpType == 0b001001000u || io_in_bits[b].fuOpType == 0b001001001u));
                if (sp != 0 && !isAmocasSp && !noDirtyVop) anyDirtyVs = true;
                if (!io_in_bits[b].isRVC) ++nonRvcCnt;
            }
        }
        u.wfflags = anyWfflags;
        u.dirtyFs = anyFpWen;
        u.dirtyVs = anyDirtyVs;

        // Trace iretire / ilastsize / itype
        u.traceBlockInPipe.iretire = encodeIretire(instrSize[i], nonRvcCnt);
        if (needRobFlags[i]) {
            u.traceBlockInPipe.ilastsize = !in.isRVC;
            uint16_t csrAddr = static_cast<uint16_t>(u.imm & 0xFFFu);
            bool isXret = FuTypeOH::isCsr(u.fuType) && ((u.fuOpType & 0x10u) != 0) && ((csrAddr >> 1) != 0);
            u.traceBlockInPipe.itype = isXret
                ? RtlItype::EXP_INT_RETURN
                : jumpTypeGen(in.fuType, in.fuOpType, in.ldest & 0x1Fu, in.lsrc[0] & 0x1Fu);
        }

        // Initial psrc from RAT read ports
        auto muxSrc012 = [&](size_t sIdx, uint8_t st) -> uint8_t {
            uint8_t low3 = st & 0x7u;
            if (low3 == 0x1u) return io_intReadPorts[i][sIdx].data;
            if (low3 == 0x2u) return io_fpReadPorts[i][sIdx].data;
            if (low3 == 0x4u) return io_vecReadPorts[i][sIdx].data;
            return 0u;
        };
        u.psrc[0] = muxSrc012(0, u.srcType[0]);
        u.psrc[1] = muxSrc012(1, u.srcType[1]);
        uint8_t st2 = u.srcType[2] & 0x6u;
        u.psrc[2] = (st2 == 0x2u) ? io_fpReadPorts[i][2].data : ((st2 == 0x4u) ? io_vecReadPorts[i][2].data : 0u);
        u.psrc[3] = io_v0ReadPorts[i].data;
        u.psrcVl = io_vlReadPorts[i].data;
        u.psrcIntForMove = io_intReadPorts[i][0].data;

        if (i + 1 < RenameWidth) {
            if (io_fusionInfo[i].rs2FromRs2 || io_fusionInfo[i].rs2FromRs1) {
                u.psrc[1] = io_fusionInfo[i].rs2FromRs2
                    ? io_intReadPorts[i + 1][1].data
                    : io_intReadPorts[i + 1][0].data;
            } else if (io_fusionInfo[i].rs2FromZero) {
                u.psrc[1] = 0;
            }
        }

        // Initial pdest from FreeList
        if (needIntDest[i]) u.pdest = intFreeList.io_allocatePhyReg[i];
        else if (needFpDest[i]) u.pdest = fpFreeList.io_allocatePhyReg[i];
        else if (needVecDest[i]) u.pdest = vecFreeList.io_allocatePhyReg[i];
        else if (needV0Dest[i]) u.pdest = v0FreeList.io_allocatePhyReg[i];
        else u.pdest = 0;
        u.pdestVl = vlFreeList.io_allocatePhyReg[i];
    }

    // Backward propagation for compressed ROB entries (!needRobFlags[i])
    for (int i = static_cast<int>(RenameWidth) - 2; i >= 0; --i) {
        if (!needRobFlags[i]) {
            uops[i].crossFtqCommit = uops[i + 1].crossFtqCommit;
            uops[i].crossFtq = uops[i + 1].crossFtq;
            uops[i].ftqLastOffset = uops[i + 1].ftqLastOffset;
            uops[i].lastIsRVC = uops[i + 1].lastIsRVC;
            uops[i].commitType = uops[i + 1].commitType;
            uops[i].traceBlockInPipe.ilastsize = uops[i + 1].traceBlockInPipe.ilastsize;
            uops[i].traceBlockInPipe.itype = uops[i + 1].traceBlockInPipe.itype;
        }
    }

    // 5. Intra-bundle RAW bypass, Move Elimination, fence imm, and fused-lui-load
    for (size_t i = 0; i < RenameWidth; ++i) {
        io_out_valid[i] = io_in_valid[i] && ic && fc && vc && v0c && vlc &&
                          !io_rabCommits.isWalk && !io_vlCommits.isWalk && lsqAcc;
        io_out_bits[i] = uops[i];
        if (FuTypeOH::isFence(io_out_bits[i].fuType)) {
            io_out_bits[i].imm = ((static_cast<uint32_t>(io_in_bits[i].lsrc[1]) & 0x3Fu) << 6) |
                                 (static_cast<uint32_t>(io_in_bits[i].lsrc[0]) & 0x3Fu);
        }
    }

    // Slot 0
    if (io_out_bits[0].isLUI()) {
        io_out_bits[0].psrc[0] = 0;
        io_out_bits[0].psrcIntForMove = 0;
    }
    io_out_bits[0].pdest = isMove[0] ? uops[0].psrc[0] : uops[0].pdest;

    // Slots 1..7 sequential RAW chain
    for (size_t i = 1; i < RenameWidth; ++i) {
        const auto& in = io_in_bits[i];
        for (size_t s = 0; s < 4; ++s) {
            bool intRen = (in.srcType[s] == RtlSrcType::XP);
            bool fpRen  = (in.srcType[s] == RtlSrcType::FP);
            bool vecRen = (in.srcType[s] == RtlSrcType::VP);
            bool v0Ren  = (s == 3) && (in.srcType[s] == RtlSrcType::VP || in.srcType[s] == RtlSrcType::V0);
            uint8_t lsrc = in.lsrc[s];

            uint8_t curPsrc = uops[i].psrc[s];
            uint8_t curMovePsrc = uops[i].psrcIntForMove;
            for (size_t k = 0; k < i; ++k) {
                bool idxMatch = (io_in_bits[k].ldest == lsrc);
                bool wrMatch = (intRen && needIntDest[k]) || (fpRen && needFpDest[k]) || (vecRen && needVecDest[k]);
                bool v0Match = v0Ren && needV0Dest[k];
                if ((idxMatch && wrMatch) || v0Match) {
                    curPsrc = io_out_bits[k].pdest;
                    if (s == 0) curMovePsrc = io_out_bits[k].pdest;
                }
            }
            if (s == 0 && io_out_bits[i].isLUI()) {
                io_out_bits[i].psrc[0] = 0;
                io_out_bits[i].psrcIntForMove = 0;
            } else {
                io_out_bits[i].psrc[s] = curPsrc;
                if (s == 0) io_out_bits[i].psrcIntForMove = curMovePsrc;
            }
        }

        // Vl bypass (MuxCase reverse => highest matching k < i wins)
        uint8_t curVl = uops[i].psrcVl;
        for (size_t k = 0; k < i; ++k) {
            if (io_in_bits[k].vlWen && in.vlRen) {
                curVl = io_out_bits[k].pdestVl;
            }
        }
        io_out_bits[i].psrcVl = curVl;
        io_out_bits[i].pdest = isMove[i] ? io_out_bits[i].psrcIntForMove : uops[i].pdest;

        // Fused-lui-load
        bool lastIsLui = (io_in_bits[i - 1].selImm == RtlSelImm::IMM_U) && (io_in_bits[i - 1].srcType[0] != RtlSrcType::PC);
        bool thisIsLoad = (io_in_bits[i].fuType == FuTypeOH::MASK_LDU);
        bool luiToLoad = io_in_valid[i - 1] && io_in_bits[i - 1].rfWen && (io_in_bits[i - 1].ldest == io_in_bits[i].lsrc[0]);
        if (lastIsLui && thisIsLoad && luiToLoad) {
            uint32_t luiImm = io_in_bits[i - 1].imm & 0xFFFFFu;
            uint32_t ldImm = io_in_bits[i].imm & 0xFFFu;
            io_out_bits[i].srcType[0] = RtlSrcType::IMM;
            io_out_bits[i].imm = (luiImm << 12) | ldImm;
        }
    }

    // 6. Snapshot generation & hasException
    bool allowSnpt = notInSameSnpt_reg.read() && !lastCycleCreateSnpt_reg.read() && io_in_bits[0].firstUop;
    bool genSnapshot = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        bool inFire = io_in_valid[i] && io_in_ready[i];
        bool sn = allowSnpt && FuTypeOH::isJump(io_in_bits[i].fuType) && inFire;
        io_out_bits[i].snapshot = sn;
        io_out_bits[i].hasException = (io_out_bits[i].exceptionVec != 0) || RtlTriggerAction::isDmode(io_out_bits[i].trigger);
        if (io_out_valid[i] && io_out_ready[i] && sn) genSnapshot = true;
    }
    lastCycleCreateSnpt_reg.write(genSnapshot && !io_snptIsFull);
    constexpr uint32_t kSameSnptDist = 32u;
    bool nextNotSame = (RobPtr::distanceBetween(robIdxHeadNext, io_snptLastEnq.bits) >= kSameSnptDist) || !io_snptLastEnq.valid;
    notInSameSnpt_reg.write(nextNotSame);

    // 7. Update RAT write ports & FreeLists
    SnapshotPort flSnpt = io_snpt;
    flSnpt.snptEnq = genSnapshot;

    intFreeList.io_snpt = flSnpt;
    fpFreeList.io_snpt = flSnpt;
    vecFreeList.io_snpt = flSnpt;
    v0FreeList.io_snpt = flSnpt;
    vlFreeList.io_snpt = flSnpt;

    intFreeList.io_commit_doCommit = io_rabCommits.isCommit;
    fpFreeList.io_commit_doCommit = io_rabCommits.isCommit;
    vecFreeList.io_commit_doCommit = io_rabCommits.isCommit;
    v0FreeList.io_commit_doCommit = io_rabCommits.isCommit;
    vlFreeList.io_commit_doCommit = io_vlCommits.isCommit;

    std::array<bool, RabCommitWidth> nextFpFree{};
    std::array<bool, RabCommitWidth> nextVecFree{};
    std::array<bool, RabCommitWidth> nextV0Free{};
    std::array<bool, RabCommitWidth> nextVlFree{};

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        bool cmtValid = io_rabCommits.isCommit && io_rabCommits.commitValid[i];
        bool wlkValid = io_rabCommits.isWalk && io_rabCommits.walkValid[i];

        intFreeList.io_commit_archAlloc[i] = io_rabCommits.commitValid[i] && io_rabCommits.info[i].rfWen && !io_rabCommits.info[i].isMove;
        fpFreeList.io_commit_archAlloc[i] = io_rabCommits.commitValid[i] && io_rabCommits.info[i].fpWen;
        vecFreeList.io_commit_archAlloc[i] = io_rabCommits.commitValid[i] && io_rabCommits.info[i].vecWen;
        v0FreeList.io_commit_archAlloc[i] = io_rabCommits.commitValid[i] && io_rabCommits.info[i].v0Wen;
        vlFreeList.io_commit_archAlloc[i] = io_vlCommits.commitValid[i];

        bool intSpecWen = needIntDest[i] && ic && intFreeList.io_doAllocate && !io_rabCommits.isWalk && !io_redirect.valid;
        bool fpSpecWen  = needFpDest[i]  && fc && fpFreeList.io_doAllocate  && !io_rabCommits.isWalk && !io_redirect.valid;
        bool vecSpecWen = needVecDest[i] && vc && vecFreeList.io_doAllocate && !io_rabCommits.isWalk && !io_redirect.valid;
        bool v0SpecWen  = needV0Dest[i]  && v0c && v0FreeList.io_doAllocate && !io_rabCommits.isWalk && !io_redirect.valid;
        bool vlSpecWen  = needVlDest[i]  && vlc && vlFreeList.io_doAllocate && !io_rabCommits.isWalk && !io_vlCommits.isWalk && !io_redirect.valid;

        // Arch RAT writes
        intRat.io_archWritePorts[i] = {cmtValid && io_rabCommits.info[i].rfWen, static_cast<uint8_t>(io_rabCommits.info[i].ldest & 0x1Fu), io_rabCommits.info[i].pdest};
        fpRat.io_archWritePorts[i]  = {cmtValid && io_rabCommits.info[i].fpWen, io_rabCommits.info[i].ldest, io_rabCommits.info[i].pdest};
        vecRat.io_archWritePorts[i] = {cmtValid && io_rabCommits.info[i].vecWen, io_rabCommits.info[i].ldest, io_rabCommits.info[i].pdest};
        v0Rat.io_archWritePorts[i]  = {cmtValid && io_rabCommits.info[i].v0Wen, 0u, io_rabCommits.info[i].pdest};
        vlRat.io_archWritePorts[i]  = {io_vlCommits.isCommit && io_vlCommits.commitValid[i], 0u, io_vlCommits.pdestVl[i]};

        // Spec RAT writes: walk defaults, overridden by rename when intSpecWen..vlSpecWen
        if (intSpecWen) {
            intRat.io_specWritePorts[i] = {true, static_cast<uint8_t>(io_in_bits[i].ldest & 0x1Fu), io_out_bits[i].pdest};
        } else {
            intRat.io_specWritePorts[i] = {wlkValid && io_rabCommits.info[i].rfWen, static_cast<uint8_t>(io_rabCommits.info[i].ldest & 0x1Fu), io_rabCommits.info[i].pdest};
        }

        if (fpSpecWen) {
            fpRat.io_specWritePorts[i] = {true, io_in_bits[i].ldest, fpFreeList.io_allocatePhyReg[i]};
        } else {
            fpRat.io_specWritePorts[i] = {wlkValid && io_rabCommits.info[i].fpWen, io_rabCommits.info[i].ldest, io_rabCommits.info[i].pdest};
        }

        if (vecSpecWen) {
            vecRat.io_specWritePorts[i] = {true, io_in_bits[i].ldest, vecFreeList.io_allocatePhyReg[i]};
        } else {
            vecRat.io_specWritePorts[i] = {wlkValid && io_rabCommits.info[i].vecWen, io_rabCommits.info[i].ldest, io_rabCommits.info[i].pdest};
        }

        if (v0SpecWen) {
            v0Rat.io_specWritePorts[i] = {true, 0u, v0FreeList.io_allocatePhyReg[i]};
        } else {
            v0Rat.io_specWritePorts[i] = {wlkValid && io_rabCommits.info[i].v0Wen, 0u, io_rabCommits.info[i].pdest};
        }

        if (vlSpecWen) {
            vlRat.io_specWritePorts[i] = {true, 0u, vlFreeList.io_allocatePhyReg[i]};
        } else {
            vlRat.io_specWritePorts[i] = {io_vlCommits.isWalk && io_vlCommits.walkValid[i], 0u, io_vlCommits.pdestVl[i]};
        }

        // FreeList free inputs (note 1-cycle RegNext alignment with RAT old_pdest / need_free!)
        intFreeList.io_freeReq[i] = intRat.io_need_free[i];
        intFreeList.io_freePhyReg[i] = int_old_pdest_d1_reg.read()[i];

        fpFreeList.io_freeReq[i] = fp_free_req_reg.read()[i];
        fpFreeList.io_freePhyReg[i] = fpRat.io_old_pdest[i];

        vecFreeList.io_freeReq[i] = vec_free_req_reg.read()[i];
        vecFreeList.io_freePhyReg[i] = vecRat.io_old_pdest[i];

        v0FreeList.io_freeReq[i] = v0_free_req_reg.read()[i];
        v0FreeList.io_freePhyReg[i] = v0Rat.io_old_pdest[i];

        vlFreeList.io_freeReq[i] = vl_free_req_reg.read()[i];
        vlFreeList.io_freePhyReg[i] = vlRat.io_old_pdest[i];

        nextFpFree[i] = cmtValid && io_rabCommits.info[i].fpWen;
        nextVecFree[i] = cmtValid && io_rabCommits.info[i].vecWen;
        nextV0Free[i] = cmtValid && io_rabCommits.info[i].v0Wen;
        nextVlFree[i] = io_vlCommits.isCommit && io_vlCommits.commitValid[i];

        // ratOldPdest for VecExceptionModule
        bool v0Spcl = io_rabCommits.isCommit && io_rabCommits.isWalk && io_rabCommits.commitValid[i] && io_rabCommits.info[i].v0Wen;
        bool vecSpcl = io_rabCommits.isCommit && io_rabCommits.isWalk && io_rabCommits.commitValid[i] && io_rabCommits.info[i].vecWen;
        v0OldValid_d1_reg[i].write(v0Spcl);
        v0OldValid_d2_reg[i].write(v0OldValid_d1_reg[i].read());
        v0OldBits_reg[i].update(v0Rat.io_old_pdest[i], v0OldValid_d1_reg[i].read());
        io_ratOldPdest_v0[i] = {v0OldValid_d2_reg[i].read(), v0OldBits_reg[i].read()};

        vecOldValid_d1_reg[i].write(vecSpcl);
        vecOldValid_d2_reg[i].write(vecOldValid_d1_reg[i].read());
        vecOldBits_reg[i].update(vecRat.io_old_pdest[i], vecOldValid_d1_reg[i].read());
        io_ratOldPdest_vec[i] = {vecOldValid_d2_reg[i].read(), vecOldBits_reg[i].read()};
    }

    int_old_pdest_d1_reg.write(intRat.io_old_pdest);
    fp_free_req_reg.write(nextFpFree);
    vec_free_req_reg.write(nextVecFree);
    v0_free_req_reg.write(nextV0Free);
    vl_free_req_reg.write(nextVlFree);

    SnapshotPort ratSnpt = io_ratSnpt;
    ratSnpt.snptEnq = genSnapshot;

    intRat.io_redirect = io_redirect.valid;
    fpRat.io_redirect = io_redirect.valid;
    vecRat.io_redirect = io_redirect.valid;
    v0Rat.io_redirect = io_redirect.valid;
    vlRat.io_redirect = io_redirect.valid;

    intRat.io_snpt = ratSnpt;
    fpRat.io_snpt = ratSnpt;
    vecRat.io_snpt = ratSnpt;
    v0Rat.io_snpt = ratSnpt;
    vlRat.io_snpt = ratSnpt;

    // Finalize RAT & FreeList next-state registers
    intRat.evalComb();
    fpRat.evalComb();
    vecRat.evalComb();
    v0Rat.evalComb();
    vlRat.evalComb();

    intFreeList.evalUpdates();
    fpFreeList.evalUpdates();
    vecFreeList.evalUpdates();
    v0FreeList.evalUpdates();
    vlFreeList.evalUpdates();
}

void Rename::evalComb() {
    evalPreLsq();
    evalPostLsq();
}

void Rename::posedge() {
    if (in_reset) return;
    intRat.posedge();
    fpRat.posedge();
    vecRat.posedge();
    v0Rat.posedge();
    vlRat.posedge();

    intFreeList.posedge();
    fpFreeList.posedge();
    vecFreeList.posedge();
    v0FreeList.posedge();
    vlFreeList.posedge();

    robIdxHead_reg.posedge();
    lastCycleMisprediction_reg.posedge();
    lastCycleCreateSnpt_reg.posedge();
    notInSameSnpt_reg.posedge();

    int_old_pdest_d1_reg.posedge();
    fp_free_req_reg.posedge();
    vec_free_req_reg.posedge();
    v0_free_req_reg.posedge();
    vl_free_req_reg.posedge();

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        v0OldValid_d1_reg[i].posedge();
        v0OldValid_d2_reg[i].posedge();
        v0OldBits_reg[i].posedge();
        vecOldValid_d1_reg[i].posedge();
        vecOldValid_d2_reg[i].posedge();
        vecOldBits_reg[i].posedge();
    }
}

// =========================================================================
// Legacy Standalone Helper API (preserved for test_kmhv3_pipeline)
// =========================================================================

bool Rename::canAllocate(size_t int_count, size_t fp_count) const noexcept {
    if (in_reset) return false;
    return int_freelist.size() >= int_count && fp_freelist.size() >= fp_count;
}

bool Rename::renameUop(Decode::MicroOp& uop) {
    if (in_reset || !uop.valid) return false;

    uop.psrc1 = (uop.lsrc1 == 0) ? 0 : int_rat[uop.lsrc1 & 0x1F];
    uop.psrc2 = (uop.lsrc2 == 0) ? 0 : int_rat[uop.lsrc2 & 0x1F];
    uop.psrc3 = (uop.lsrc3 == 0) ? 0 : int_rat[uop.lsrc3 & 0x1F];

    if (uop.rf_wen && uop.ldest != 0) {
        if (int_freelist.empty()) return false;
        uint8_t new_preg = int_freelist.front();
        int_freelist.erase(int_freelist.begin());
        uop.old_pdest = int_rat[uop.ldest & 0x1F];
        uop.pdest = new_preg;
        int_rat[uop.ldest & 0x1F] = new_preg;
    } else if (uop.fp_wen) {
        if (fp_freelist.empty()) return false;
        uint8_t new_preg = fp_freelist.front();
        fp_freelist.erase(fp_freelist.begin());
        uop.old_pdest = fp_rat[uop.ldest & 0x1F];
        uop.pdest = new_preg;
        fp_rat[uop.ldest & 0x1F] = new_preg;
    } else {
        uop.pdest = 0;
        uop.old_pdest = 0;
    }
    return true;
}

uint8_t Rename::takeSnapshot() {
    uint8_t idx = static_cast<uint8_t>(snpt_enq_ptr);
    if (snpt_count == SnapshotCount) {
        snpt_deq_ptr = (snpt_deq_ptr + 1) % SnapshotCount;
    } else {
        snpt_count++;
    }
    snapshots[idx].rat = int_rat;
    snapshots[idx].free_list = int_freelist;
    snapshots[idx].valid = true;
    snpt_enq_ptr = (snpt_enq_ptr + 1) % SnapshotCount;
    return idx;
}

void Rename::restoreSnapshot(uint8_t snap_idx) {
    if (snap_idx < SnapshotCount && snapshots[snap_idx].valid) {
        int_rat = snapshots[snap_idx].rat;
        int_freelist = snapshots[snap_idx].free_list;
        snpt_enq_ptr = (snap_idx + 1) % SnapshotCount;
        size_t count = 0;
        size_t curr = snpt_deq_ptr;
        while (curr != snpt_enq_ptr) {
            if (snapshots[curr].valid) count++;
            curr = (curr + 1) % SnapshotCount;
        }
        snpt_count = count;
    }
}

void Rename::freeSnapshot(uint8_t snap_idx) {
    if (snap_idx < SnapshotCount && snapshots[snap_idx].valid) {
        snapshots[snap_idx].valid = false;
        while (snpt_count > 0 && !snapshots[snpt_deq_ptr].valid) {
            snpt_deq_ptr = (snpt_deq_ptr + 1) % SnapshotCount;
            snpt_count--;
        }
    }
}

void Rename::commitUop(const Decode::MicroOp& uop) {
    if (!uop.valid) return;
    if (uop.rf_wen && uop.ldest != 0) {
        committed_int_rat[uop.ldest & 0x1F] = uop.pdest;
        if (uop.old_pdest >= ArchRegCount) {
            int_freelist.push_back(uop.old_pdest);
        }
    } else if (uop.fp_wen) {
        if (uop.old_pdest >= ArchRegCount) {
            fp_freelist.push_back(uop.old_pdest);
        }
    }
}

} // namespace gem5::kmhv3
