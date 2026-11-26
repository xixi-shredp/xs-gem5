#include "cpu/kmhv3/ctrlblock/rob.hh"

#include <algorithm>

namespace gem5::kmhv3 {

namespace {

constexpr std::pair<uint8_t, uint8_t> decodeIretire(uint8_t encoded) noexcept {
    // Matches Rob.scala:291-306 instrSizeTable:
    // (1..8).flatMap(instrNum => (instrNum..2*instrNum).map(iretireNum => (instrNum, iretireNum)))
    if (encoded == 0) return {0, 0};
    uint32_t idx = 0;
    for (uint8_t instrNum = 1; instrNum <= 8; ++instrNum) {
        for (uint8_t iretireNum = instrNum; iretireNum <= 2 * instrNum; ++iretireNum) {
            ++idx;
            if (idx == encoded) {
                return {instrNum, iretireNum};
            }
        }
    }
    return {0, 0};
}

inline RobPtr lineHeadPtr(const RobPtr& p) noexcept {
    return RobPtr(p.flag, p.value & ~7u);
}

constexpr RobCommitEntryBundle makeCommitEntry(const ROB::HwRobEntry& e) noexcept {
    RobCommitEntryBundle c{};
    c.walk_v = e.valid;
    c.commit_v = e.valid;
    c.commit_w = (e.uopNum == 0);
    c.realDestSize = e.realDestSize;
    c.interrupt_safe = e.interrupt_safe;
    c.rfWen = e.rfWen;
    c.fpWen = e.fpWen;
    c.fflags = e.fflags;
    c.wflags = e.wflags;
    c.vxsat = e.vxsat;
    c.isRVC = e.isRVC;
    c.needVTB = e.needVTB;
    c.isHls = e.isHls;
    c.isVls = e.vls;
    c.vls = e.vls;
    c.mmio = e.mmio;
    c.ftqIdx = e.ftqIdx;
    c.ftqOffset = e.ftqOffset;
    c.commitType = e.commitType;
    c.dirtyFs = e.fpWen || e.wflags;
    c.dirtyVs = e.dirtyVs;
    c.needFlush = e.needFlush;
    c.traceBlockInPipe = e.traceBlockInPipe;
    c.debug_pc = e.debug_pc;
    c.debug_instr = e.debug_instr;
    c.debug_ldest = e.debug_ldest;
    c.debug_pdest = e.debug_pdest;
    c.debug_fuType = e.debug_fuType;
    c.debug_fusionNum = e.debug_fusionNum;
    return c;
}

} // namespace

// =========================================================================
// RenameBuffer (Rab)
// =========================================================================

void RenameBuffer::reset() {
    std::array<RabPtr, RenameWidth> init_enq{};
    for (size_t i = 0; i < RenameWidth; ++i) init_enq[i] = RabPtr(false, static_cast<uint32_t>(i));
    enqPtrVec_reg.init_val = init_enq;
    enqPtrVec_reg.reset();

    std::array<RabPtr, RabCommitWidth> init_deq{};
    for (size_t i = 0; i < RabCommitWidth; ++i) init_deq[i] = RabPtr(false, static_cast<uint32_t>(i));
    deqPtrVec_reg.init_val = init_deq;
    deqPtrVec_reg.reset();

    walkPtr_reg.reset();
    diffPtr_reg.reset();
    walkPtrSnapshots.reset();
    renameBuffer_reg.reset();
    state_reg.reset();
    robWalkEndReg.reset();
    commitSize_reg.reset();
    walkSize_reg.reset();
    specialWalkSize_reg.reset();
    allowEnqueue_reg.reset();
    allowEnqueueForDispatch_reg.reset();
    vecLoadExcpValid_reg.reset();
    currentVdIdx_reg.reset();
    for (size_t i = 0; i < RabCommitWidth; ++i) {
        lprm_valid_reg[i].reset();
        lprm_lreg_reg[i].reset();
        lprm_preg_reg[i].reset();
    }

    in_redirect_valid = false;
    in_req.fill(Valid<EnqRobUop>{});
    in_walkSize = 0;
    in_walkEnd = false;
    in_commitSize = 0;
    in_vecLoadExcp_valid = false;
    in_vecLoadExcp_isStrided = false;
    in_vecLoadExcp_isVlm = false;
    in_snpt = SnapshotPort{};
}

void RenameBuffer::evalComb() {
    const State state = state_reg.read();
    const auto& enqPtrVec = enqPtrVec_reg.read();
    const auto& deqPtrVec = deqPtrVec_reg.read();
    const RabPtr enqPtr = enqPtrVec[0];
    const RabPtr deqPtr = deqPtrVec[0];
    const RabPtr walkPtr = walkPtr_reg.read();
    const auto& buf = renameBuffer_reg.read();

    walkPtrSnapshots.evalComb(in_snpt.snptEnq, enqPtr, in_snpt.snptDeq, in_redirect_valid, in_snpt.flushVec);

    bool next_robWalkEndReg = robWalkEndReg.read();
    if (in_redirect_valid) {
        next_robWalkEndReg = false;
    } else if (in_walkEnd) {
        next_robWalkEndReg = true;
    }
    robWalkEndReg.write(next_robWalkEndReg);

    std::array<bool, RenameWidth> realNeedAlloc{};
    uint32_t enqCount = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        realNeedAlloc[i] = in_req[i].valid && in_req[i].bits.needEnqRab();
        if (realNeedAlloc[i]) ++enqCount;
    }

    const uint16_t commitSize = commitSize_reg.read();
    const uint16_t walkSize = walkSize_reg.read();
    const uint16_t specialWalkSize = specialWalkSize_reg.read();

    out_commits.isCommit = (state == S_IDLE) || (state == S_SPECIAL_WALK);
    out_commits.isWalk = (state == S_WALK) || (state == S_SPECIAL_WALK);

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        out_commits.commitValid[i] = (state == S_IDLE && i < commitSize) ||
                                     (state == S_SPECIAL_WALK && i < specialWalkSize);
        out_commits.walkValid[i] = (state == S_WALK && i < walkSize) ||
                                   (state == S_SPECIAL_WALK && i < specialWalkSize);
        if (state == S_IDLE || state == S_SPECIAL_WALK) {
            RabPtr p = deqPtr + static_cast<uint32_t>(i);
            out_commits.info[i] = buf[p.value].info;
            out_commits.robIdx[i] = buf[p.value].robIdx;
        } else {
            RabPtr p = walkPtr + static_cast<uint32_t>(i);
            out_commits.info[i] = buf[p.value].info;
            out_commits.robIdx[i] = buf[p.value].robIdx;
        }
    }

    uint16_t commitNum = 0;
    if (out_commits.commitValid[0]) {
        for (int i = static_cast<int>(RabCommitWidth) - 1; i >= 0; --i) {
            if (out_commits.commitValid[i]) {
                commitNum = static_cast<uint16_t>(i + 1);
                break;
            }
        }
    }
    uint16_t walkNum = 0;
    if (out_commits.walkValid[0]) {
        for (int i = static_cast<int>(RabCommitWidth) - 1; i >= 0; --i) {
            if (out_commits.walkValid[i]) {
                walkNum = static_cast<uint16_t>(i + 1);
                break;
            }
        }
    }

    uint16_t commitCount = (out_commits.isCommit && !out_commits.isWalk) ? commitNum : 0;
    uint16_t walkCount = (out_commits.isWalk && !out_commits.isCommit) ? walkNum : 0;
    uint16_t specialWalkCount = (out_commits.isCommit && out_commits.isWalk) ? walkNum : 0;

    uint16_t commitSizeNxt = static_cast<uint16_t>((commitSize + in_commitSize - commitCount) & 0x1FFu);
    uint16_t walkSizeNxt = static_cast<uint16_t>((walkSize + in_walkSize - walkCount) & 0x1FFu);
    uint16_t newSpecialWalkSize = (in_redirect_valid && !in_snpt.useSnpt) ? commitSizeNxt : 0;
    uint16_t specialWalkSizeNext = static_cast<uint16_t>((specialWalkSize + newSpecialWalkSize - specialWalkCount) & 0x1FFu);

    commitSize_reg.write((in_redirect_valid && !in_snpt.useSnpt) ? 0 : commitSizeNxt);
    specialWalkSize_reg.write(specialWalkSizeNext);
    walkSize_reg.write(in_redirect_valid ? 0 : walkSizeNxt);

    bool walkEndNext = (walkSizeNxt == 0);
    bool commitEndNext = (commitSizeNxt == 0);
    bool specialWalkEndNext = (specialWalkSize <= RabCommitWidth);
    bool walkEndNextCycle = (robWalkEndReg.read() || (in_walkEnd && in_walkSize == 0)) && (walkSize <= RabCommitWidth);

    State stateNext = state;
    bool next_vecLoadExcpValid = vecLoadExcpValid_reg.read();
    uint8_t next_vdIdx = currentVdIdx_reg.read();

    if (in_redirect_valid) {
        if (in_snpt.useSnpt) {
            stateNext = S_WALK;
        } else {
            stateNext = S_SPECIAL_WALK;
            next_vecLoadExcpValid = in_vecLoadExcp_valid;
            if (in_vecLoadExcp_valid) next_vdIdx = 0;
        }
    } else {
        if (state == S_SPECIAL_WALK) {
            next_vdIdx = static_cast<uint8_t>(next_vdIdx + specialWalkCount);
            if (specialWalkEndNext) {
                stateNext = S_WALK;
                next_vecLoadExcpValid = false;
            }
        } else if (state == S_WALK) {
            if (walkEndNextCycle) {
                stateNext = S_IDLE;
            }
        }
    }
    state_reg.write(stateNext);
    vecLoadExcpValid_reg.write(next_vecLoadExcpValid);
    currentVdIdx_reg.write(next_vdIdx);

    uint32_t deqPtrSteps = (state == S_IDLE) ? commitCount : ((state == S_SPECIAL_WALK) ? specialWalkCount : 0);
    RabPtr deqPtrNext = deqPtr + deqPtrSteps;
    std::array<RabPtr, RabCommitWidth> deqPtrVecNext{};
    for (size_t i = 0; i < RabCommitWidth; ++i) {
        deqPtrVecNext[i] = deqPtrNext + static_cast<uint32_t>(i);
    }
    deqPtrVec_reg.write(deqPtrVecNext);

    RabPtr walkPtrNext = walkPtr;
    uint8_t sel = in_snpt.snptSelect & 0x3u;
    if (state == S_IDLE && stateNext == S_WALK) {
        walkPtrNext = walkPtrSnapshots.snapshots()[sel];
    } else if (state == S_SPECIAL_WALK && stateNext == S_WALK) {
        walkPtrNext = deqPtrVecNext[0];
    } else if (state == S_WALK && in_snpt.useSnpt && in_redirect_valid) {
        walkPtrNext = walkPtrSnapshots.snapshots()[sel];
    } else if (state == S_WALK) {
        walkPtrNext = walkPtr + walkCount;
    }
    walkPtr_reg.write(walkPtrNext);

    diffPtr_reg.write(diffPtr_reg.read() + in_commitSize);

    RabPtr enqPtrNext = (state == S_WALK && stateNext == S_IDLE) ? walkPtrNext : (enqPtr + enqCount);
    std::array<RabPtr, RenameWidth> enqPtrVecNext{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        enqPtrVecNext[i] = enqPtrNext + static_cast<uint32_t>(i);
    }
    enqPtrVec_reg.write(enqPtrVecNext);

    auto next_buf = buf;
    uint32_t prefix = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (realNeedAlloc[i]) {
            uint32_t slot = enqPtrVec[prefix].value;
            RabCommitInfo info{};
            info.ldest = in_req[i].bits.ldest;
            info.pdest = in_req[i].bits.pdest;
            info.rfWen = in_req[i].bits.rfWen;
            info.fpWen = in_req[i].bits.fpWen;
            info.vecWen = in_req[i].bits.vecWen;
            info.v0Wen = in_req[i].bits.v0Wen;
            info.isMove = in_req[i].bits.isMove;
            next_buf[slot].info = info;
            next_buf[slot].robIdx = in_req[i].bits.robIdx;
            ++prefix;
        }
    }
    renameBuffer_reg.write(next_buf);

    uint32_t numValidEntries = RabPtr::distanceBetween(enqPtr, deqPtr);
    allowEnqueue_reg.write(numValidEntries + enqCount <= (Size - RenameWidth));
    allowEnqueueForDispatch_reg.write(numValidEntries + enqCount <= (Size - 2 * RenameWidth));

    out_canEnq = allowEnqueue_reg.read() && (state == S_IDLE);
    out_canEnqForDispatch = allowEnqueueForDispatch_reg.read() && (state == S_IDLE);
    out_enqPtrVec = enqPtrVec;
    out_walkEnd = walkEndNext;
    out_commitEnd = commitEndNext;

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        bool v = (state == S_SPECIAL_WALK) && vecLoadExcpValid_reg.read() && out_commits.commitValid[i];
        lprm_valid_reg[i].write(v);
        lprm_lreg_reg[i].update(out_commits.info[i].ldest, v);
        lprm_preg_reg[i].update(out_commits.info[i].pdest, v);
        out_logicPhyRegMap[i].valid = lprm_valid_reg[i].read();
        out_logicPhyRegMap[i].bits = {lprm_lreg_reg[i].read(), lprm_preg_reg[i].read()};
    }
}

void RenameBuffer::posedge() {
    enqPtrVec_reg.posedge();
    deqPtrVec_reg.posedge();
    walkPtr_reg.posedge();
    diffPtr_reg.posedge();
    walkPtrSnapshots.posedge();
    renameBuffer_reg.posedge();
    state_reg.posedge();
    robWalkEndReg.posedge();
    commitSize_reg.posedge();
    walkSize_reg.posedge();
    specialWalkSize_reg.posedge();
    allowEnqueue_reg.posedge();
    allowEnqueueForDispatch_reg.posedge();
    vecLoadExcpValid_reg.posedge();
    currentVdIdx_reg.posedge();
    for (size_t i = 0; i < RabCommitWidth; ++i) {
        lprm_valid_reg[i].posedge();
        lprm_lreg_reg[i].posedge();
        lprm_preg_reg[i].posedge();
    }
}

// =========================================================================
// VTypeBuffer
// =========================================================================

void VTypeBuffer::reset() {
    state_reg.reset();
    stateLastCycle_reg.reset();
    buf_reg.reset();
    for (auto& r : readAddr_reg) r.reset();

    std::array<VTypeBufPtr, RenameWidth> init_enq{};
    for (size_t i = 0; i < RenameWidth; ++i) init_enq[i] = VTypeBufPtr(false, static_cast<uint32_t>(i));
    enqPtrVec_reg.init_val = init_enq;
    enqPtrVec_reg.reset();

    std::array<VTypeBufPtr, RabCommitWidth> init_deq{};
    for (size_t i = 0; i < RabCommitWidth; ++i) init_deq[i] = VTypeBufPtr(false, static_cast<uint32_t>(i));
    deqPtrVec_reg.init_val = init_deq;
    deqPtrVec_reg.reset();

    walkPtr_reg.reset();
    walkPtrSnapshots.reset();
    walkVTypeSnapshots.reset();
    robWalkEndReg.reset();
    commitSize_reg.reset();
    walkSize_reg.reset();
    spclWalkSize_reg.reset();
    useSnapshot_reg.reset();
    snapshotVType_reg.reset();
    allowEnqueue_reg.reset();
    allowEnqueueForDispatch_reg.reset();
    decodeResumeVType_reg.reset();
    walkToArchVType_reg.reset();

    in_redirect_valid = false;
    in_req.fill(Valid<EnqRobUop>{});
    in_walkSize = 0;
    in_walkEnd = false;
    in_commitSize = 0;
    in_snpt = SnapshotPort{};
}

void VTypeBuffer::evalComb() {
    const State state = state_reg.read();
    const State stateLastCycle = stateLastCycle_reg.read();
    stateLastCycle_reg.write(state);

    const auto& enqPtrVec = enqPtrVec_reg.read();
    const auto& deqPtrVec = deqPtrVec_reg.read();
    const VTypeBufPtr enqPtr = enqPtrVec[0];
    const VTypeBufPtr deqPtr = deqPtrVec[0];
    const VTypeBufPtr walkPtr = walkPtr_reg.read();
    const auto& buf = buf_reg.read();

    RtlVType enqVType = in_req[RenameWidth - 1].bits.vpu.specVType();
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (in_req[i].valid) {
            enqVType = in_req[i].bits.vpu.specVType();
            break;
        }
    }

    walkPtrSnapshots.evalComb(in_snpt.snptEnq, enqPtr, in_snpt.snptDeq, in_redirect_valid, in_snpt.flushVec);
    walkVTypeSnapshots.evalComb(in_snpt.snptEnq, enqVType, in_snpt.snptDeq, in_redirect_valid, in_snpt.flushVec);

    bool robWalkEnd = in_walkEnd || robWalkEndReg.read();
    bool next_robWalkEndReg = robWalkEndReg.read();
    if (in_redirect_valid) next_robWalkEndReg = false;
    else if (in_walkEnd) next_robWalkEndReg = true;
    robWalkEndReg.write(next_robWalkEndReg);

    std::array<bool, RenameWidth> needAllocVec{};
    uint32_t enqCount = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        needAllocVec[i] = in_req[i].valid && in_req[i].bits.vlWen;
        if (needAllocVec[i]) ++enqCount;
    }

    const uint8_t commitSize = commitSize_reg.read();
    const uint8_t walkSize = walkSize_reg.read();
    const uint8_t spclWalkSize = spclWalkSize_reg.read();

    std::array<bool, RabCommitWidth> commitValidVec{};
    std::array<bool, RabCommitWidth> walkValidVec{};
    std::array<RtlVType, RabCommitWidth> infoVec{};
    std::array<bool, RabCommitWidth> hasVsetvlVec{};
    std::array<uint8_t, RabCommitWidth> pdestVlVec{};

    uint8_t commitCount = 0;
    uint8_t walkCount = 0;
    uint8_t spclWalkCount = 0;

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        commitValidVec[i] = (state == S_IDLE && i < commitSize) || (state == S_SPCL_WALK && i < spclWalkSize);
        walkValidVec[i] = (state == S_WALK && i < walkSize) || (state == S_SPCL_WALK && i < spclWalkSize);
        uint8_t raddr = readAddr_reg[i].read() & 0x3Fu;
        infoVec[i] = buf[raddr].vtype;
        hasVsetvlVec[i] = buf[raddr].isVsetvl;
        pdestVlVec[i] = buf[raddr].pdestVl;
        if (state == S_IDLE && commitValidVec[i]) ++commitCount;
        if (state == S_WALK && walkValidVec[i]) ++walkCount;
        if (state == S_SPCL_WALK && walkValidVec[i]) ++spclWalkCount;
    }

    uint8_t commitSizeNext = static_cast<uint8_t>((commitSize + in_commitSize - commitCount) & 0x7Fu);
    uint8_t walkSizeNext = static_cast<uint8_t>((walkSize + in_walkSize - walkCount) & 0x7Fu);
    uint8_t newSpclWalkSize = (in_redirect_valid && !in_snpt.useSnpt) ? commitSizeNext : 0;
    uint8_t spclWalkSizeNext = static_cast<uint8_t>((spclWalkSize + newSpclWalkSize - spclWalkCount) & 0x7Fu);

    commitSize_reg.write((in_redirect_valid && !in_snpt.useSnpt) ? 0 : commitSizeNext);
    spclWalkSize_reg.write(spclWalkSizeNext);
    walkSize_reg.write(in_redirect_valid ? 0 : walkSizeNext);

    bool walkEndNext = (walkSizeNext == 0);
    bool spclWalkEndNext = (spclWalkSizeNext == 0);

    State stateNext = state;
    if (in_redirect_valid) {
        stateNext = in_snpt.useSnpt ? S_WALK : S_SPCL_WALK;
    } else {
        if (state == S_SPCL_WALK && spclWalkEndNext) {
            stateNext = S_WALK;
        } else if (state == S_WALK && robWalkEnd && walkEndNext) {
            stateNext = S_IDLE;
        }
    }
    state_reg.write(stateNext);

    uint32_t deqPtrSteps = (state == S_IDLE) ? commitCount : ((state == S_SPCL_WALK) ? spclWalkCount : 0);
    VTypeBufPtr deqPtrNext = deqPtr + deqPtrSteps;
    std::array<VTypeBufPtr, RabCommitWidth> deqPtrVecNext{};
    for (size_t i = 0; i < RabCommitWidth; ++i) {
        deqPtrVecNext[i] = deqPtrNext + static_cast<uint32_t>(i);
    }
    deqPtrVec_reg.write(deqPtrVecNext);

    uint8_t sel = in_snpt.snptSelect & 0x3u;
    VTypeBufPtr walkPtrNext = walkPtr;
    if (state == S_IDLE && stateNext == S_WALK) {
        walkPtrNext = walkPtrSnapshots.snapshots()[sel];
    } else if (state == S_SPCL_WALK && stateNext == S_WALK) {
        walkPtrNext = deqPtrVecNext[0];
    } else if (state == S_WALK && in_snpt.useSnpt && in_redirect_valid) {
        walkPtrNext = walkPtrSnapshots.snapshots()[sel];
    } else if (state == S_WALK) {
        walkPtrNext = walkPtr + walkCount;
    }
    walkPtr_reg.write(walkPtrNext);

    bool useSnapshotNext = (state == S_IDLE && stateNext == S_WALK) ||
                           (state == S_WALK && in_snpt.useSnpt && in_redirect_valid);
    useSnapshot_reg.write(useSnapshotNext);
    snapshotVType_reg.update(walkVTypeSnapshots.snapshots()[sel], useSnapshotNext);

    VTypeBufPtr enqPtrNext = (state == S_WALK && stateNext == S_IDLE) ? walkPtrNext : (enqPtr + enqCount);
    std::array<VTypeBufPtr, RenameWidth> enqPtrVecNext{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        enqPtrVecNext[i] = enqPtrNext + static_cast<uint32_t>(i);
    }
    enqPtrVec_reg.write(enqPtrVecNext);

    auto next_buf = buf;
    uint32_t prefix = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (needAllocVec[i]) {
            uint32_t slot = enqPtrVec[prefix].value;
            next_buf[slot].vtype = in_req[i].bits.vpu.vtype();
            uint16_t op = in_req[i].bits.fuOpType;
            next_buf[slot].isVsetvl = ((op & 0x40u) != 0) && ((op & 0x80u) == 0);
            next_buf[slot].vlWen = in_req[i].bits.vlWen;
            next_buf[slot].pdestVl = in_req[i].bits.pdestVl;
            ++prefix;
        }
    }
    buf_reg.write(next_buf);

    for (size_t i = 0; i < RabCommitWidth; ++i) {
        VTypeBufPtr rptr = (stateNext == S_WALK)
            ? (walkPtrNext + static_cast<uint32_t>(i))
            : deqPtrVecNext[i];
        bool en = commitValidVec[i] || walkValidVec[i] || (in_commitSize != 0) || (in_walkSize != 0);
        readAddr_reg[i].update(static_cast<uint8_t>(rptr.value), en);
    }

    uint32_t numValidEntries = VTypeBufPtr::distanceBetween(enqPtr, deqPtr);
    allowEnqueue_reg.write(numValidEntries + enqCount <= (Size - RenameWidth));
    allowEnqueueForDispatch_reg.write(numValidEntries + enqCount <= (Size - 2 * RenameWidth));

    RtlVType newestVType = infoVec[0];
    for (int i = static_cast<int>(RabCommitWidth) - 1; i >= 0; --i) {
        if (walkValidVec[i]) {
            newestVType = infoVec[i];
            break;
        }
    }
    RtlVType newestArchVType = infoVec[0];
    bool commitVTypeValid = false;
    bool hasVsetvl = false;
    for (int i = static_cast<int>(RabCommitWidth) - 1; i >= 0; --i) {
        if (commitValidVec[i]) {
            if (!commitVTypeValid) newestArchVType = infoVec[i];
            commitVTypeValid = true;
            if (hasVsetvlVec[i]) hasVsetvl = true;
        }
    }

    Valid<RtlVType> next_resume{};
    bool next_walkToArch = false;
    if (state == S_SPCL_WALK) {
        next_resume.valid = commitVTypeValid;
        next_resume.bits = newestArchVType;
    } else if (useSnapshot_reg.read()) {
        next_resume.valid = true;
        next_resume.bits = snapshotVType_reg.read();
    } else if (state == S_WALK && walkCount != 0) {
        next_resume.valid = true;
        next_resume.bits = newestVType;
    } else if (state == S_WALK && stateLastCycle != S_WALK) {
        next_resume.valid = false;
        next_walkToArch = true;
    } else {
        next_resume.valid = false;
    }
    decodeResumeVType_reg.write(next_resume);
    walkToArchVType_reg.write(next_walkToArch);

    out_canEnq = allowEnqueue_reg.read() && (state == S_IDLE);
    out_canEnqForDispatch = allowEnqueueForDispatch_reg.read() && (state == S_IDLE);
    out_commits.isCommit = (state == S_IDLE) || (state == S_SPCL_WALK);
    out_commits.isWalk = (state == S_WALK) || (state == S_SPCL_WALK);
    for (size_t i = 0; i < RabCommitWidth; ++i) {
        out_commits.commitValid[i] = (state == S_IDLE && i < commitSize) ||
                                     (state == S_SPCL_WALK && i < spclWalkSize);
        out_commits.walkValid[i] = (state == S_WALK && i < walkSize) ||
                                   (state == S_SPCL_WALK && i < spclWalkSize);
        out_commits.pdestVl[i] = pdestVlVec[i];
    }
    out_walkEnd = walkEndNext;

    const auto& cur_resume = decodeResumeVType_reg.read();
    out_isResumeVType = (state != S_IDLE) || cur_resume.valid;
    out_walkVType.valid = cur_resume.valid;
    out_walkVType.bits = cur_resume.valid ? cur_resume.bits : RtlVType{};
    out_commitVType.valid = commitVTypeValid;
    out_commitVType.bits = newestArchVType;
    out_walkToArchVType = walkToArchVType_reg.read();
    out_commitHasVsetvl = hasVsetvl;
}

void VTypeBuffer::posedge() {
    state_reg.posedge();
    stateLastCycle_reg.posedge();
    buf_reg.posedge();
    for (auto& r : readAddr_reg) r.posedge();
    enqPtrVec_reg.posedge();
    deqPtrVec_reg.posedge();
    walkPtr_reg.posedge();
    walkPtrSnapshots.posedge();
    walkVTypeSnapshots.posedge();
    robWalkEndReg.posedge();
    commitSize_reg.posedge();
    walkSize_reg.posedge();
    spclWalkSize_reg.posedge();
    useSnapshot_reg.posedge();
    snapshotVType_reg.posedge();
    allowEnqueue_reg.posedge();
    allowEnqueueForDispatch_reg.posedge();
    decodeResumeVType_reg.posedge();
    walkToArchVType_reg.posedge();
}

// =========================================================================
// RobExceptionGen
// =========================================================================

void RobExceptionGen::reset() {
    lastCycleFlush_reg.reset();
    for (size_t g = 0; g < NumGroups; ++g) {
        s0_out_valid_reg[g].reset();
        s0_out_bits_reg[g].reset();
    }
    s1_out_valid_reg.reset();
    s1_out_bits_reg.reset();
    enq_s1_valid_reg.reset();
    enq_s1_bits_reg.reset();
    currentValid_reg.reset();
    current_reg.reset();

    in_redirect = Valid<RtlRedirect>{};
    in_flush = false;
    in_enq.fill(Valid<ExcpInfo>{});
    in_wb.fill(Valid<ExcpInfo>{});
}

void RobExceptionGen::evalComb() {
    const bool lastCycleFlush = lastCycleFlush_reg.read();
    lastCycleFlush_reg.write(in_flush);

    auto isOlder = [](const ExcpInfo& a, const ExcpInfo& b) noexcept -> bool {
        if (RobPtr::isAfter(b.robIdx, a.robIdx)) return true;
        if (b.robIdx == a.robIdx && b.vuopIdx > a.vuopIdx) return true;
        return false;
    };

    auto needFlushPtr = [&](const RobPtr& p) noexcept -> bool {
        return (in_redirect.valid && in_redirect.bits.needFlush(p)) || in_flush;
    };

    bool any_enq_s0 = false;
    ExcpInfo enq_oldest{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        ExcpInfo e = in_enq[i].bits;
        e.flushPipe = e.flushPipe && !e.hasException;
        bool v = in_enq[i].valid && e.has_exception() && !lastCycleFlush;
        if (v && !any_enq_s0) {
            any_enq_s0 = true;
            enq_oldest = e;
        }
    }
    bool enq_s0_pass = any_enq_s0 && !in_redirect.valid && !in_flush;
    enq_s1_valid_reg.write(enq_s0_pass);
    enq_s1_bits_reg.update(enq_oldest, enq_s0_pass);

    static constexpr std::pair<size_t, size_t> groupRanges[NumGroups] = {
        {0, 1}, {1, 4}, {4, 6}, {6, 8}, {8, 10}
    };
    for (size_t g = 0; g < NumGroups; ++g) {
        auto [beg, end] = groupRanges[g];
        bool grp_valid = false;
        bool has_cand = false;
        ExcpInfo best = in_wb[beg].bits;
        for (size_t k = beg; k < end; ++k) {
            bool raw_v = in_wb[k].valid && in_wb[k].bits.has_exception() && !lastCycleFlush;
            if (raw_v && !needFlushPtr(in_wb[k].bits.robIdx)) {
                grp_valid = true;
            }
            if (raw_v) {
                if (!has_cand || isOlder(in_wb[k].bits, best)) {
                    best = in_wb[k].bits;
                    has_cand = true;
                }
            }
        }
        s0_out_valid_reg[g].write(grp_valid);
        s0_out_bits_reg[g].update(best, grp_valid);
    }

    bool any_s1_valid = false;
    bool has_s0_cand = false;
    ExcpInfo s0_best = s0_out_bits_reg[0].read();
    for (size_t g = 0; g < NumGroups; ++g) {
        bool sv = s0_out_valid_reg[g].read();
        const ExcpInfo& sb = s0_out_bits_reg[g].read();
        if (sv && !needFlushPtr(sb.robIdx)) {
            any_s1_valid = true;
        }
        if (sv) {
            if (!has_s0_cand || isOlder(sb, s0_best)) {
                s0_best = sb;
                has_s0_cand = true;
            }
        }
    }
    s1_out_valid_reg.write(any_s1_valid);
    s1_out_bits_reg.update(s0_best, any_s1_valid);

    const bool curValid = currentValid_reg.read();
    const ExcpInfo& cur = current_reg.read();
    const bool s1_out_valid = s1_out_valid_reg.read();
    const ExcpInfo& s1_out_bits = s1_out_bits_reg.read();
    const bool enq_s1_valid = enq_s1_valid_reg.read();
    const ExcpInfo& enq_s1_bits = enq_s1_bits_reg.read();

    bool next_curValid = curValid;
    ExcpInfo next_cur = cur;

    bool current_flush = needFlushPtr(cur.robIdx);
    bool s1_flush = needFlushPtr(s1_out_bits.robIdx);
    bool isVecUpdate = (s1_out_bits.vstart < cur.vstart) || !cur.vstartEn;

    if (curValid) {
        if (current_flush) {
            next_curValid = s1_flush ? false : s1_out_valid;
        }
        if (s1_out_valid && !s1_flush) {
            if (RobPtr::isAfter(cur.robIdx, s1_out_bits.robIdx)) {
                next_cur = s1_out_bits;
                next_cur.isEnqExcp = false;
            } else if (cur.robIdx == s1_out_bits.robIdx) {
                next_cur.exceptionVec = isVecUpdate ? s1_out_bits.exceptionVec : cur.exceptionVec;
                next_cur.hasException = isVecUpdate ? s1_out_bits.hasException : cur.hasException;
                next_cur.flushPipe = (s1_out_bits.flushPipe || cur.flushPipe) && (s1_out_bits.exceptionVec == 0);
                next_cur.satpFlush = s1_out_bits.satpFlush || cur.satpFlush;
                next_cur.replayInst = s1_out_bits.replayInst || cur.replayInst;
                next_cur.singleStep = s1_out_bits.singleStep || cur.singleStep;
                if (isVecUpdate) {
                    next_cur.trigger = s1_out_bits.trigger;
                    next_cur.vstart = s1_out_bits.vstart;
                    next_cur.vstartEn = s1_out_bits.vstartEn;
                    next_cur.isVecLoad = s1_out_bits.isVecLoad;
                    next_cur.isVlm = s1_out_bits.isVlm;
                    next_cur.isStrided = s1_out_bits.isStrided;
                    next_cur.isIndexed = s1_out_bits.isIndexed;
                    next_cur.isWhole = s1_out_bits.isWhole;
                    next_cur.nf = s1_out_bits.nf;
                    next_cur.vsew = s1_out_bits.vsew;
                    next_cur.veew = s1_out_bits.veew;
                    next_cur.vlmul = s1_out_bits.vlmul;
                }
                next_cur.isEnqExcp = false;
            }
        }
    } else if (s1_out_valid && !s1_flush) {
        next_curValid = true;
        next_cur = s1_out_bits;
        next_cur.isEnqExcp = false;
    } else if (enq_s1_valid && !(in_redirect.valid || in_flush)) {
        next_curValid = true;
        next_cur = enq_s1_bits;
        next_cur.isEnqExcp = true;
    }

    currentValid_reg.write(next_curValid);
    current_reg.write(next_cur);

    out_wb.valid = s1_out_valid || (enq_s1_valid && enq_s1_bits.can_writeback());
    out_wb.bits = s1_out_valid ? s1_out_bits : enq_s1_bits;
    out_state.valid = curValid;
    out_state.bits = cur;
}

void RobExceptionGen::posedge() {
    lastCycleFlush_reg.posedge();
    for (size_t g = 0; g < NumGroups; ++g) {
        s0_out_valid_reg[g].posedge();
        s0_out_bits_reg[g].posedge();
    }
    s1_out_valid_reg.posedge();
    s1_out_bits_reg.posedge();
    enq_s1_valid_reg.posedge();
    enq_s1_bits_reg.posedge();
    currentValid_reg.posedge();
    current_reg.posedge();
}

// =========================================================================
// ROB (RobImp)
// =========================================================================

ROB::ROB() {
    reset(true);
}

void ROB::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        rab.reset();
        vtypeBuffer.reset();
        exceptionGen.reset();
        snapshots_gen.reset();

        robEntries_reg.reset();
        robEntries_dirty_mask_.fill(false);
        robEntries_dirty_count_ = 0;

        std::array<RobPtr, RenameWidth> init_enq{};
        for (size_t i = 0; i < RenameWidth; ++i) init_enq[i] = RobPtr(false, static_cast<uint32_t>(i));
        enqPtrVec_reg.init_val = init_enq;
        enqPtrVec_reg.reset();

        std::array<RobPtr, CommitWidth> init_deq{};
        for (size_t i = 0; i < CommitWidth; ++i) init_deq[i] = RobPtr(false, static_cast<uint32_t>(i));
        deqPtrVec_reg.init_val = init_deq;
        deqPtrVec_reg.reset();

        walkPtrVec_reg.reset();
        walkingPtrVec_reg.reset();
        walkPtrTrue_reg.reset();
        lastWalkPtr_reg.reset();
        walkPtrLowBits_reg.reset();

        robBanksRaddrThisLine_reg.reset();
        robDeqGroup_reg.reset();
        hasCommitted_reg.reset();
        donotNeedWalk_reg.reset();

        state_reg.reset();
        allowEnqueue_reg.reset();
        allowEnqueueForDispatch_reg.reset();
        hasBlockBackward_reg.reset();
        hasWaitForward_reg.reset();
        hasWFI_reg.reset();
        wfi_cycles_reg.reset();
        hasWFI_d1_reg.reset();
        wfiEvent_d1_reg.reset();
        wfiEvent_d2_reg.reset();

        isEmpty_reg.reset();
        intrBitSetReg.reset();
        deqHasFlushed_reg.reset();
        lastCycleFlush_reg.reset();
        isVsetFlushPipeReg.reset();
        misPredBlockCounter_reg.reset();
        deqFlushBlockCounter_reg.reset();
        deqHitRedirect_d1_reg.reset();
        deqHitRedirect_d2_reg.reset();
        deqCommitW_d1_reg.reset();
        deqCommitW_d2_reg.reset();
        redirectValid_d1_reg.reset();
        redirectBegin_reg.reset();
        redirectEnd_reg.reset();
        redirectAll_reg.reset();

        deqIsVlsExcpAndW_d1_reg.reset();
        deqIsVlsExcpAndW_d2_reg.reset();
        deqVlsCanCommit_reg.reset();
        deqVlsExcpLock_reg.reset();
        deqVlsExceptionNeedCommit_reg.reset();
        deqVlsExceptionCommitSize_reg.reset();
        rabVecLoadExcpValid_reg.reset();
        rabVecLoadExcpStrided_reg.reset();
        rabVecLoadExcpVlm_reg.reset();

        RabCommitIO init_rab_cmt{};
        init_rab_cmt.isCommit = true;
        rabCommits_reg.init_val = init_rab_cmt;
        rabCommits_reg.reset();

        VlCommitIO init_vl_cmt{};
        init_vl_cmt.isCommit = true;
        vlCommits_reg.init_val = init_vl_cmt;
        vlCommits_reg.reset();
        lsq_lcommit_reg.reset();
        lsq_scommit_reg.reset();
        lsq_commit_reg.reset();
        lsq_pendingPtr_reg.reset();
        lsq_pendingPtrNext_reg.reset();

        csr_fflags_reg.reset();
        csr_dirty_fs_reg.reset();
        csr_dirty_vs_reg.reset();
        csr_vxsat_reg.reset();
        csr_vstart_reg.reset();
        isCommitReg_reg.reset();
        trueCommitCnt_reg.reset();
        instrCntReg_reg.reset();

        excp_out_valid_reg.reset();
        excp_out_bits_reg.reset();

        io_redirect = Valid<RtlRedirect>{};
        io_enq_needAlloc.fill(false);
        io_enq_req.fill(Valid<EnqRobUop>{});
        io_writeback.fill(WriteBackRobPort{});
        io_exuWriteback.fill(WriteBackRobPort{});
        io_writebackNums.fill(Valid<uint8_t>{});
        io_writebackNeedFlush.fill(false);
        io_snpt = SnapshotPort{};
        io_trace_blockCommit = false;
        io_csr_intrBitSet = false;
        io_csr_wfiEvent = false;
        io_csr_criticalErrorState = false;
        io_lsq_mmioBusy = false;
        io_wfi_safeFromMem = false;
        io_wfi_safeFromFrontend = false;
        io_wfi_enable = false;
        io_fromVecExcpMod_busy = false;
        io_vstartIsZero = true;
        io_readGPAMemData_gpaddr = 0;
        io_readGPAMemData_isForVSnonLeafPTE = false;

        has_block_backward = false;
        wrongpath_block_backward = false;
        unblock_delay = 0;
        mispred_block_counter = 0;
        enq_count = 0;
        commit_count = 0;
        redirect_valid = false;
        redirect_target_count = 0;
        legacy_pulse_redirect = false;
        legacy_old_pdest.fill(0);
        snapshots.fill(Snapshot{});
        snpt_enq_ptr = 0;
        snpt_count = 0;
    }
    evalComb();
}

void ROB::evalComb() {
    const State state = state_reg.read();
    const auto& enqPtrVec = enqPtrVec_reg.read();
    const auto& deqPtrVec = deqPtrVec_reg.read();
    const auto& walkPtrVec = walkPtrVec_reg.read();
    const auto& walkingPtrVec = walkingPtrVec_reg.read();
    const RobPtr enqPtr = enqPtrVec[0];
    const RobPtr deqPtr = deqPtrVec[0];
    const RobPtr walkPtrTrue = walkPtrTrue_reg.read();
    const RobPtr lastWalkPtr = lastWalkPtr_reg.read();
    const auto& robEntries = robEntries_reg.read();
    const auto& robDeqGroup = robDeqGroup_reg.read();
    const auto& hasCommitted = hasCommitted_reg.read();
    const auto& donotNeedWalk = donotNeedWalk_reg.read();

    const bool isEmptyNow = (enqPtr == deqPtr);
    io_robDeqPtr = deqPtr;

    // Pre-read rab/vtypeBuffer combinational canEnq from their current registers
    bool rab_canEnq = rab.allowEnqueue_reg.read() && (rab.state_reg.read() == RenameBuffer::S_IDLE);
    bool rab_canEnqForDispatch = rab.allowEnqueueForDispatch_reg.read() && (rab.state_reg.read() == RenameBuffer::S_IDLE);
    bool vtb_canEnq = vtypeBuffer.allowEnqueue_reg.read() && (vtypeBuffer.state_reg.read() == VTypeBuffer::S_IDLE);
    bool vtb_canEnqForDispatch = vtypeBuffer.allowEnqueueForDispatch_reg.read() && (vtypeBuffer.state_reg.read() == VTypeBuffer::S_IDLE);

    const bool allowEnqueue = allowEnqueue_reg.read();
    const bool allowEnqueueForDispatch = allowEnqueueForDispatch_reg.read();
    const bool hasBlockBackward = hasBlockBackward_reg.read();
    const bool hasWaitForward = hasWaitForward_reg.read();
    const bool hasWFI = hasWFI_reg.read();

    io_enq_canAccept = allowEnqueue && !hasBlockBackward && rab_canEnq && vtb_canEnq && !io_fromVecExcpMod_busy;
    io_enq_canAcceptForDispatch = allowEnqueueForDispatch && !hasBlockBackward && rab_canEnqForDispatch &&
                                  vtb_canEnqForDispatch && !io_fromVecExcpMod_busy;
    io_enq_isEmpty = isEmpty_reg.read();
    io_robFull = !allowEnqueue;

    std::array<RobPtr, RenameWidth> allocatePtrVec{};
    uint32_t firstUopPrefix = 0;
    for (size_t i = 0; i < RenameWidth; ++i) {
        allocatePtrVec[i] = enqPtrVec[firstUopPrefix];
        if (io_enq_req[i].valid && io_enq_req[i].bits.firstUop) {
            ++firstUopPrefix;
        }
    }
    io_enq_resp = allocatePtrVec;

    std::array<bool, RenameWidth> canEnqueue{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        canEnqueue[i] = io_enq_req[i].valid && io_enq_req[i].bits.firstUop && io_enq_canAccept;
    }

    // Snapshots inside ROB
    bool snptEnq = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_enq_canAccept && io_enq_req[i].valid && io_enq_req[i].bits.snapshot) {
            snptEnq = true;
        }
    }
    std::array<RobPtr, CommitWidth> snapshotPtrVec{};
    snapshotPtrVec[0] = io_enq_req[0].bits.robIdx;
    for (size_t i = 1; i < CommitWidth; ++i) {
        snapshotPtrVec[i] = snapshotPtrVec[0] + static_cast<uint32_t>(i);
    }
    snapshots_gen.evalComb(snptEnq, snapshotPtrVec, io_snpt.snptDeq, io_redirect.valid, io_snpt.flushVec);

    // Raw / Commit / Walk info from robDeqGroup
    std::array<RobCommitEntryBundle, CommitWidth> rawInfo{};
    std::array<RobCommitEntryBundle, CommitWidth> commitInfo{};
    std::array<RobCommitEntryBundle, CommitWidth> walkInfo{};
    std::array<uint8_t, CommitWidth> instrSizeCommit{};
    std::array<uint8_t, CommitWidth> iretireCommit{};

    for (size_t i = 0; i < CommitWidth; ++i) {
        rawInfo[i] = robDeqGroup[deqPtrVec[i].value & 7u];
        commitInfo[i] = rawInfo[i];
        commitInfo[i].ftqOffset = 0;
        commitInfo[i].ftqIdx = rawInfo[i].ftqIdx - 1;
        walkInfo[i] = robDeqGroup[walkPtrVec[i].value & 7u];

        auto [isz, iret] = decodeIretire(rawInfo[i].traceBlockInPipe.iretire);
        instrSizeCommit[i] = isz;
        iretireCommit[i] = iret;
    }

    // ExceptionGen state read (from current registers)
    Valid<RobExceptionGen::ExcpInfo> exceptionDataRead{};
    exceptionDataRead.valid = exceptionGen.currentValid_reg.read();
    exceptionDataRead.bits = exceptionGen.current_reg.read();

    const RobCommitEntryBundle& deqPtrEntry = rawInfo[0];
    const bool deqPtrEntryValid = deqPtrEntry.commit_v;
    const bool deqHasFlushed = deqHasFlushed_reg.read();
    const bool intrBit = intrBitSetReg.read();
    const bool lastCycleFlush = lastCycleFlush_reg.read();

    bool intrEnable = intrBit && !hasWaitForward && deqPtrEntry.interrupt_safe && !deqHasFlushed;
    bool deqNeedFlush = deqPtrEntry.needFlush && deqPtrEntry.commit_v && deqPtrEntry.commit_w;
    bool deqHitExceptionGenState = exceptionDataRead.valid && (exceptionDataRead.bits.robIdx == deqPtr);
    bool deqNeedFlushAndHit = deqNeedFlush && deqHitExceptionGenState;
    bool excpStateIsException = (exceptionDataRead.bits.exceptionVec != 0) ||
                                exceptionDataRead.bits.singleStep ||
                                RtlTriggerAction::isDmode(exceptionDataRead.bits.trigger);
    bool deqCommitW_d2 = deqCommitW_d2_reg.read();
    bool deqHasException = deqNeedFlushAndHit && excpStateIsException && deqCommitW_d2;
    bool deqHasFlushPipe = deqNeedFlushAndHit && exceptionDataRead.bits.flushPipe && !deqHasException && deqCommitW_d2;
    bool deqHasReplayInst = deqNeedFlushAndHit && exceptionDataRead.bits.replayInst;
    bool deqIsVlsException = deqHasException && deqPtrEntry.isVls && !exceptionDataRead.bits.isEnqExcp;
    bool deqVlsCanCommit = deqVlsCanCommit_reg.read();

    bool isFlushPipe = deqPtrEntry.commit_w && (deqHasFlushPipe || deqHasReplayInst);
    bool isVsetFlushPipe = deqPtrEntry.commit_w && deqHasFlushed && exceptionDataRead.bits.isVset;
    io_isVsetFlushPipe = isVsetFlushPipe;
    isVsetFlushPipeReg.write(isVsetFlushPipe);

    bool flushOutValid = (state == S_IDLE) && deqPtrEntryValid &&
                         (intrEnable || (deqHasException && (!deqIsVlsException || deqVlsCanCommit)) || isFlushPipe) &&
                         !lastCycleFlush;
    io_flushOut = Valid<RtlRedirect>{};
    io_flushOut.valid = flushOutValid;
    io_flushOut.bits.isRVC = deqPtrEntry.isRVC;
    io_flushOut.bits.robIdx = deqPtr;
    io_flushOut.bits.ftqIdx = deqPtrEntry.ftqIdx;
    io_flushOut.bits.ftqOffset = deqPtrEntry.ftqOffset;
    io_flushOut.bits.level = (deqHasReplayInst || intrEnable || deqHasException) ? 1 : 0;
    io_flushOut.bits.interrupt = !isFlushPipe;
    io_flushOut.bits.satpFlush = isFlushPipe && exceptionDataRead.bits.satpFlush;
    lastCycleFlush_reg.write(flushOutValid);

    bool exceptionHappen = (state == S_IDLE) && deqPtrEntryValid &&
                           (intrEnable || (deqHasException && (!deqIsVlsException || deqVlsCanCommit))) &&
                           !lastCycleFlush;

    ExceptionOut next_excp{};
    next_excp.pc = robEntries[deqPtr.value].debug_pc;
    next_excp.instr = robEntries[deqPtr.value].debug_instr;
    next_excp.commitType = deqPtrEntry.commitType;
    next_excp.exceptionVec = exceptionDataRead.bits.exceptionVec;
    next_excp.satpFlushFirstFetchFault = exceptionDataRead.bits.satpFlushFirstFetchFault && deqHasException;
    bool hasExBp = ((exceptionDataRead.bits.exceptionVec >> 3) & 1u) != 0;
    next_excp.isPcBkpt = hasExBp && (exceptionDataRead.bits.isEnqExcp ||
                                     RtlTriggerAction::isNone(exceptionDataRead.bits.trigger));
    next_excp.isFetchMalAddr = exceptionDataRead.bits.isFetchMalAddr && deqHasException;
    next_excp.singleStep = exceptionDataRead.bits.singleStep;
    next_excp.crossPageIPFFix = exceptionDataRead.bits.crossPageIPFFix;
    next_excp.isInterrupt = intrEnable;
    next_excp.isHls = deqPtrEntry.isHls;
    next_excp.vls = deqPtrEntry.vls;
    next_excp.trigger = exceptionDataRead.bits.trigger;

    excp_out_valid_reg.write(exceptionHappen);
    excp_out_bits_reg.update(next_excp, exceptionHappen);

    io_exception = excp_out_bits_reg.read();
    io_exception.valid = excp_out_valid_reg.read();
    io_exception.gpaddr = io_readGPAMemData_gpaddr;
    io_exception.isForVSnonLeafPTE = io_readGPAMemData_isForVSnonLeafPTE;

    io_readGPAMemAddr.valid = exceptionHappen;
    io_readGPAMemAddr.ftqPtr = exceptionDataRead.bits.ftqPtr;
    io_readGPAMemAddr.ftqOffset = exceptionDataRead.bits.ftqOffset;

    // Mispredict & flush block counters
    static constexpr std::array<size_t, 4> redirectWbIdxs = {0, 1, 3, 5};
    bool misPredWb = false;
    for (size_t idx : redirectWbIdxs) {
        if (io_writeback[idx].valid && io_writeback[idx].redirect.valid && io_writeback[idx].redirect.bits.isMisPred) {
            misPredWb = true;
        }
    }
    uint8_t cur_misPredCnt = misPredBlockCounter_reg.read();
    misPredBlockCounter_reg.write(misPredWb ? 0b111u : static_cast<uint8_t>(cur_misPredCnt >> 1));
    bool misPredBlock = (cur_misPredCnt & 1u) != 0;
    mispred_block_counter = cur_misPredCnt;

    bool deqHitRedirectNow = io_redirect.valid && (io_redirect.bits.robIdx == deqPtr);
    bool deqHitRedirectReg = deqHitRedirect_d1_reg.read() || deqHitRedirect_d2_reg.read();
    deqHitRedirect_d1_reg.write(deqHitRedirectNow);
    deqHitRedirect_d2_reg.write(deqHitRedirect_d1_reg.read());

    uint8_t cur_deqFlushCnt = deqFlushBlockCounter_reg.read();
    deqFlushBlockCounter_reg.write((deqNeedFlush && deqHitRedirectReg) ? 0b111u : static_cast<uint8_t>(cur_deqFlushCnt >> 1));
    bool deqFlushBlock = (cur_deqFlushCnt & 1u) != 0;

    bool blockCommit = misPredBlock || lastCycleFlush || hasWFI || io_redirect.valid ||
                       (deqNeedFlush && !deqHasFlushed) || deqFlushBlock ||
                       io_csr_criticalErrorState || io_trace_blockCommit;

    io_commits.isWalk = (state == S_WALK);
    io_commits.isCommit = (state == S_IDLE) && !blockCommit;

    // Walk vector (T+2)
    std::array<bool, CommitWidth> shouldWalkVec{};
    if (!io_redirect.valid && !redirectValid_d1_reg.read() && state == S_WALK) {
        for (size_t i = 0; i < CommitWidth; ++i) {
            shouldWalkVec[i] = (walkingPtrVec[i] <= lastWalkPtr) && !donotNeedWalk[i];
        }
    }
    bool walkFinished = (walkPtrTrue > lastWalkPtr);

    // Commit valid calculation for current 8-entry line
    std::array<bool, CommitWidth> commit_vDeqGroup{};
    std::array<bool, CommitWidth> commit_wDeqGroup{};
    std::array<bool, CommitWidth> commit_block{};
    bool allowOnlyOneCommit = intrBit;
    for (size_t i = 0; i < CommitWidth; ++i) {
        commit_vDeqGroup[i] = robDeqGroup[i].commit_v;
        commit_wDeqGroup[i] = robDeqGroup[i].commit_w;
        commit_block[i] = !commit_wDeqGroup[i] && !hasCommitted[i];
        if (robDeqGroup[i].commit_v && robDeqGroup[i].needFlush) {
            allowOnlyOneCommit = true;
        }
    }

    std::array<bool, CommitWidth> commitValidThisLine{};
    bool isBlocked = intrEnable || (deqNeedFlush && !deqHasFlushed);
    for (size_t i = 0; i < CommitWidth; ++i) {
        bool isBlockedByOlder = false;
        if (i != 0) {
            bool anyBlock = false;
            for (size_t j = 0; j <= i; ++j) {
                if (commit_block[j]) anyBlock = true;
            }
            bool allOlderCommitted = true;
            for (size_t j = 0; j < i; ++j) {
                if (!hasCommitted[j]) allOlderCommitted = false;
            }
            isBlockedByOlder = anyBlock || (allowOnlyOneCommit && !allOlderCommitted);
        }
        commitValidThisLine[i] = commit_vDeqGroup[i] && commit_wDeqGroup[i] &&
                                 !isBlocked && !isBlockedByOlder && !hasCommitted[i];
    }

    uint8_t cvMask = 0;
    for (size_t i = 0; i < CommitWidth; ++i) {
        if (commitValidThisLine[i]) cvMask |= static_cast<uint8_t>(1u << i);
    }
    uint8_t shiftedMask = 0;
    for (size_t i = 0; i < CommitWidth; ++i) {
        if (commitValidThisLine[i]) {
            shiftedMask = static_cast<uint8_t>(cvMask >> i);
            break;
        }
    }
    for (size_t i = 0; i < CommitWidth; ++i) {
        io_commits.commitValid[i] = ((shiftedMask >> i) & 1u) != 0;
        io_commits.walkValid[i] = shouldWalkVec[i];
        io_commits.info[i] = commitInfo[i];
        io_commits.robIdx[i] = deqPtrVec[i];
    }

    bool deqHasCommitted = io_commits.isCommit && io_commits.commitValid[0];
    bool next_deqHasFlushed = deqHasFlushed;
    if (deqHasCommitted) {
        next_deqHasFlushed = false;
    } else if (deqNeedFlush && flushOutValid && !io_flushOut.bits.flushItself()) {
        next_deqHasFlushed = true;
    }
    deqHasFlushed_reg.write(next_deqHasFlushed);

    deqCommitW_d1_reg.write(deqPtrEntry.commit_w);
    deqCommitW_d2_reg.write(deqCommitW_d1_reg.read());

    // hasCommitted update
    bool allCommitted = io_commits.isCommit && commitValidThisLine[CommitWidth - 1];
    std::array<bool, CommitWidth> next_hasCommitted = hasCommitted;
    if (allCommitted) {
        next_hasCommitted.fill(false);
    } else if (io_commits.isCommit) {
        for (size_t i = 0; i < CommitWidth; ++i) {
            next_hasCommitted[i] = commitValidThisLine[i] || hasCommitted[i];
        }
    }
    hasCommitted_reg.write(next_hasCommitted);

    // NewRobDeqPtrWrapper
    uint32_t deqPosition = deqPtr.value & 7u;
    bool intrEnableDeq = intrBit && !hasWaitForward && robDeqGroup[deqPosition].interrupt_safe;
    bool excpEnableDeq = commit_wDeqGroup[deqPosition] && exceptionDataRead.valid &&
                         exceptionDataRead.bits.not_commit() && (exceptionDataRead.bits.robIdx == deqPtr);
    bool redirectOutValid = (state == S_IDLE) && commit_vDeqGroup[deqPosition] && (intrEnableDeq || excpEnableDeq);

    std::array<bool, CommitWidth> canCommitDeq{};
    for (size_t i = 0; i < CommitWidth; ++i) {
        canCommitDeq[i] = (commit_vDeqGroup[i] && commit_wDeqGroup[i]) || hasCommitted[i];
    }
    std::array<bool, CommitWidth + 1> canCommitPriorityCond{};
    if (allowOnlyOneCommit) {
        canCommitPriorityCond[0] = false;
        for (size_t i = 1; i <= CommitWidth; ++i) {
            canCommitPriorityCond[i] = ((i - 1) == deqPosition) ? canCommitDeq[deqPosition] : false;
        }
    } else {
        for (size_t i = 0; i < CommitWidth; ++i) {
            canCommitPriorityCond[i] = !canCommitDeq[i];
        }
        canCommitPriorityCond[CommitWidth] = true;
    }

    RobPtr lhead = lineHeadPtr(deqPtr);
    std::array<RobPtr, 2 * CommitWidth> commitDeqPtrAll{};
    for (size_t i = 0; i < 2 * CommitWidth; ++i) {
        commitDeqPtrAll[i] = lhead + static_cast<uint32_t>(i);
    }
    std::array<RobPtr, CommitWidth> commitDeqPtrVec{};
    for (size_t i = 0; i < CommitWidth; ++i) {
        commitDeqPtrVec[i] = deqPtrVec[i];
        for (size_t k = 0; k <= CommitWidth; ++k) {
            if (canCommitPriorityCond[k]) {
                commitDeqPtrVec[i] = commitDeqPtrAll[i + k];
                break;
            }
        }
    }
    std::array<RobPtr, CommitWidth> deqPtrVec_next =
        (state == S_IDLE && !redirectOutValid && !blockCommit) ? commitDeqPtrVec : deqPtrVec;
    deqPtrVec_reg.write(deqPtrVec_next);

    // RobEnqPtrWrapper
    bool enqWrapperCanAccept = (allowEnqueue && rab_canEnq && !io_fromVecExcpMod_busy) && !hasBlockBackward;
    uint32_t enqWrapperNum = enqWrapperCanAccept ? firstUopPrefix : 0;
    std::array<RobPtr, RenameWidth> next_enqPtrVec{};
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_redirect.valid) {
            uint32_t off = io_redirect.bits.flushItself() ? static_cast<uint32_t>(i) : static_cast<uint32_t>(i + 1);
            next_enqPtrVec[i] = io_redirect.bits.robIdx + off;
        } else {
            next_enqPtrVec[i] = enqPtrVec[i] + enqWrapperNum;
        }
    }
    enqPtrVec_reg.write(next_enqPtrVec);

    // RAB and VTypeBuffer evaluation
    uint16_t commitSizeSum = 0;
    uint16_t walkSizeSum = 0;
    uint16_t runCommit = 0;
    uint16_t runWalk = 0;
    for (size_t i = 0; i < CommitWidth; ++i) {
        runCommit += hasCommitted[i] ? 0 : robDeqGroup[i].realDestSize;
        runWalk += donotNeedWalk[i] ? 0 : robDeqGroup[i].realDestSize;
        if ((commitValidThisLine[i] || hasCommitted[i]) && io_commits.isCommit) {
            commitSizeSum = runCommit;
        }
        if ((io_commits.walkValid[i] || donotNeedWalk[i]) && io_commits.isWalk) {
            walkSizeSum = runWalk;
        }
    }

    // VLS exception commit lock
    deqIsVlsExcpAndW_d1_reg.write(deqIsVlsException && deqPtrEntry.commit_w);
    deqIsVlsExcpAndW_d2_reg.write(deqIsVlsExcpAndW_d1_reg.read());

    SnapshotPort subSnpt = io_snpt;
    subSnpt.snptEnq = snptEnq;

    rab.in_redirect_valid = io_redirect.valid;
    for (size_t i = 0; i < RenameWidth; ++i) {
        rab.in_req[i].valid = io_enq_req[i].valid && io_enq_canAccept;
        rab.in_req[i].bits = io_enq_req[i].bits;
    }
    rab.in_commitSize = deqVlsExceptionNeedCommit_reg.read() ? deqVlsExceptionCommitSize_reg.read() : commitSizeSum;
    rab.in_walkSize = walkSizeSum;
    rab.in_walkEnd = (state == S_WALK) && walkFinished;
    rabVecLoadExcpValid_reg.write(exceptionDataRead.valid && exceptionDataRead.bits.isVecLoad);
    rabVecLoadExcpStrided_reg.update(exceptionDataRead.bits.isStrided, exceptionDataRead.valid);
    rabVecLoadExcpVlm_reg.update(exceptionDataRead.bits.isVlm, exceptionDataRead.valid);
    rab.in_vecLoadExcp_valid = rabVecLoadExcpValid_reg.read();
    rab.in_vecLoadExcp_isStrided = rabVecLoadExcpStrided_reg.read();
    rab.in_vecLoadExcp_isVlm = rabVecLoadExcpVlm_reg.read();
    rab.in_snpt = subSnpt;
    rab.evalComb();

    deqVlsCanCommit_reg.write(deqIsVlsExcpAndW_d2_reg.read() && rab.out_commitEnd);
    bool handleVlsExcp = deqIsVlsException && deqVlsCanCommit && !deqVlsExcpLock_reg.read() && (state == S_IDLE);
    bool next_vlsLock = deqVlsExcpLock_reg.read();
    if (handleVlsExcp) next_vlsLock = true;
    else if (deqPtrVec[0] != deqPtrVec_next[0]) next_vlsLock = false;
    deqVlsExcpLock_reg.write(next_vlsLock);

    if (deqVlsExceptionNeedCommit_reg.read()) {
        deqVlsExceptionNeedCommit_reg.write(false);
    } else if (handleVlsExcp) {
        deqVlsExceptionCommitSize_reg.write(deqPtrEntry.realDestSize);
        deqVlsExceptionNeedCommit_reg.write(true);
    }

    vtypeBuffer.in_redirect_valid = io_redirect.valid;
    for (size_t i = 0; i < RenameWidth; ++i) {
        vtypeBuffer.in_req[i].valid = io_enq_req[i].valid && io_enq_canAccept;
        vtypeBuffer.in_req[i].bits = io_enq_req[i].bits;
    }
    uint8_t cmtVtbCnt = 0;
    uint8_t walkVtbCnt = 0;
    for (size_t i = 0; i < CommitWidth; ++i) {
        if (io_commits.isCommit && io_commits.commitValid[i] && io_commits.info[i].needVTB) ++cmtVtbCnt;
        if (io_commits.isWalk && io_commits.walkValid[i] && walkInfo[i].needVTB) ++walkVtbCnt;
    }
    vtypeBuffer.in_commitSize = cmtVtbCnt;
    vtypeBuffer.in_walkSize = walkVtbCnt;
    vtypeBuffer.in_walkEnd = (state == S_WALK) && walkFinished;
    vtypeBuffer.in_snpt = subSnpt;
    vtypeBuffer.evalComb();

    rabCommits_reg.write(rab.out_commits);
    vlCommits_reg.write(vtypeBuffer.out_commits);
    io_rabCommits = rabCommits_reg.read();
    io_vlCommits = vlCommits_reg.read();

    io_toDecode.isResumeVType = vtypeBuffer.out_isResumeVType || isVsetFlushPipeReg.read();
    io_toDecode.walkToArchVType = vtypeBuffer.out_walkToArchVType;
    io_toDecode.walkVType = vtypeBuffer.out_walkVType;
    io_toDecode.commitVType = vtypeBuffer.out_commitVType;
    io_toDecode.commitHasVsetvl = vtypeBuffer.out_commitHasVsetvl;

    // ROB FSM state_next
    State state_next = state;
    if (io_redirect.valid || redirectValid_d1_reg.read()) {
        state_next = S_WALK;
    } else if (state == S_WALK && walkFinished && rab.out_walkEnd && vtypeBuffer.out_walkEnd) {
        state_next = S_IDLE;
    }
    state_reg.write(state_next);

    // Walk pointers & donotNeedWalk
    RobPtr deqPtrReadBank = lineHeadPtr(deqPtrVec_next[0]);
    uint8_t snptSel = io_snpt.snptSelect & 0x3u;
    RobPtr snapHead = snapshots_gen.snapshots()[snptSel][0];
    RobPtr snapPtrReadBank = lineHeadPtr(snapHead);

    std::array<RobPtr, CommitWidth> walkPtrVec_next = walkPtrVec;
    if (io_redirect.valid) {
        RobPtr base = io_snpt.useSnpt ? snapPtrReadBank : deqPtrReadBank;
        for (size_t i = 0; i < CommitWidth; ++i) {
            walkPtrVec_next[i] = base + static_cast<uint32_t>(i);
        }
    } else if (state == S_WALK && !walkFinished) {
        for (size_t i = 0; i < CommitWidth; ++i) {
            walkPtrVec_next[i] = walkPtrVec[i] + static_cast<uint32_t>(CommitWidth);
        }
    }
    walkPtrVec_reg.write(walkPtrVec_next);
    walkingPtrVec_reg.write(walkPtrVec);

    RobPtr walkPtrTrue_next = walkPtrTrue;
    if (io_redirect.valid) {
        walkPtrTrue_next = io_snpt.useSnpt ? snapHead : deqPtrVec_next[0];
    } else if (state == S_WALK && !walkFinished) {
        walkPtrTrue_next = walkPtrVec_next[0];
    }
    walkPtrTrue_reg.write(walkPtrTrue_next);

    if (io_redirect.valid) {
        uint8_t low = static_cast<uint8_t>((io_snpt.useSnpt ? snapHead.value : deqPtrVec_next[0].value) & 7u);
        walkPtrLowBits_reg.write(low);
    }
    std::array<bool, CommitWidth> next_donotNeedWalk{};
    if (io_redirect.valid) {
        next_donotNeedWalk.fill(true);
    } else if (redirectValid_d1_reg.read()) {
        uint8_t low = walkPtrLowBits_reg.read();
        for (size_t i = 0; i < CommitWidth; ++i) {
            next_donotNeedWalk[i] = (i < low);
        }
    } else {
        next_donotNeedWalk.fill(false);
    }
    donotNeedWalk_reg.write(next_donotNeedWalk);

    if (io_redirect.valid) {
        lastWalkPtr_reg.write(io_redirect.bits.flushItself() ? (io_redirect.bits.robIdx - 1) : io_redirect.bits.robIdx);
    }

    // Bank read row address
    uint8_t curRow = robBanksRaddrThisLine_reg.read();
    uint8_t nextRow = curRow;
    bool changeBankAddrToDeqPtr = ((walkPtrVec[0] + static_cast<uint32_t>(CommitWidth)) > lastWalkPtr);
    if (io_redirect.valid) {
        nextRow = static_cast<uint8_t>(walkPtrVec_next[0].value >> 3);
    } else if (allCommitted || (io_commits.isWalk && !changeBankAddrToDeqPtr)) {
        nextRow = (curRow == static_cast<uint8_t>(BankEntries - 1)) ? 0 : static_cast<uint8_t>(curRow + 1);
    } else if (io_commits.isWalk && changeBankAddrToDeqPtr) {
        nextRow = static_cast<uint8_t>(deqPtr.value >> 3);
    }
    robBanksRaddrThisLine_reg.write(nextRow);

    // Capacity registers
    uint32_t dispatchNum = io_enq_canAccept ? firstUopPrefix : 0;
    uint32_t numValidEntries = RobPtr::distanceBetween(enqPtr, deqPtr);
    allowEnqueue_reg.write(numValidEntries + dispatchNum <= (RobSize - RenameWidth));
    allowEnqueueForDispatch_reg.write(numValidEntries + dispatchNum <= (RobSize - 2 * RenameWidth));

    bool anyEnqValid = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_enq_req[i].valid) anyEnqValid = true;
    }
    isEmpty_reg.write(isEmptyNow && !anyEnqValid);

    // Redirect range registers for robEntries.valid flush on T+1
    redirectValid_d1_reg.write(io_redirect.valid);
    if (io_redirect.valid) {
        uint16_t rbeg = io_redirect.bits.flushItself()
            ? static_cast<uint16_t>((io_redirect.bits.robIdx.value - 1u) & 0x1FFu)
            : static_cast<uint16_t>(io_redirect.bits.robIdx.value);
        redirectBegin_reg.write(rbeg);
        redirectEnd_reg.write(static_cast<uint16_t>(enqPtr.value));
        redirectAll_reg.write(io_redirect.bits.flushItself() &&
                              (io_redirect.bits.robIdx.value == enqPtr.value) &&
                              (io_redirect.bits.robIdx.flag != enqPtr.flag));
    }

    // Update robEntries & robDeqGroup
    static constexpr std::array<size_t, NumWbExcpPorts> excpWbPortIdxs = {0, 9, 10, 11, 12, 13, 20, 21, 22, 23};
    static constexpr std::array<size_t, 7> fflagsPortIdxs = {4, 16, 17, 18, 19, 20, 21};
    static constexpr std::array<size_t, 2> vxsatPortIdxs = {20, 21};
    static constexpr std::array<size_t, 3> branchPortIdxs = {1, 3, 5};

    const bool redValReg = redirectValid_d1_reg.read();
    const uint16_t redBeg = redirectBegin_reg.read();
    const uint16_t redEnd = redirectEnd_reg.read();
    const bool redAll = redirectAll_reg.read();

    for (uint16_t k = 0; k < robEntries_dirty_count_; ++k) {
        uint16_t idx = robEntries_dirty_list_[k];
        robEntries_reg.d[idx] = robEntries_reg.q[idx];
        robEntries_dirty_mask_[idx] = false;
    }
    robEntries_dirty_count_ = 0;

    auto markDirty = [&](uint32_t idx) noexcept {
        if (idx < RobSize && !robEntries_dirty_mask_[idx]) {
            robEntries_dirty_mask_[idx] = true;
            robEntries_dirty_list_[robEntries_dirty_count_++] = static_cast<uint16_t>(idx);
        }
    };
    for (size_t k = 0; k < RenameWidth; ++k) {
        if (canEnqueue[k] && !io_redirect.valid) markDirty(allocatePtrVec[k].value);
        if (io_enq_canAccept && io_enq_req[k].valid) markDirty(io_enq_req[k].bits.robIdx.value);
    }
    if (io_commits.isCommit) {
        for (size_t c = 0; c < CommitWidth; ++c) {
            if (io_commits.commitValid[c]) markDirty(deqPtrVec[c].value);
        }
    }
    if (redValReg) {
        if (redAll) {
            for (uint32_t i = 0; i < RobSize; ++i) {
                if (robEntries[i].valid) markDirty(i);
            }
        } else if (redEnd > redBeg) {
            for (uint32_t i = static_cast<uint32_t>(redBeg) + 1u; i < redEnd && i < RobSize; ++i) {
                if (robEntries[i].valid) markDirty(i);
            }
        } else {
            for (uint32_t i = static_cast<uint32_t>(redBeg) + 1u; i < RobSize; ++i) {
                if (robEntries[i].valid) markDirty(i);
            }
            for (uint32_t i = 0; i < redEnd && i < RobSize; ++i) {
                if (robEntries[i].valid) markDirty(i);
            }
        }
    }
    for (size_t p = 0; p < NumExuWbPorts; ++p) {
        if (io_exuWriteback[p].valid) markDirty(io_exuWriteback[p].robIdx.value);
    }
    for (size_t e = 0; e < NumWbExcpPorts; ++e) {
        size_t p = excpWbPortIdxs[e];
        if (io_writeback[p].valid && io_writebackNeedFlush[e]) markDirty(io_writeback[p].robIdx.value);
    }

    HwRobEntry* next_entries = robEntries_reg.d.data();
    for (uint16_t dirtyIdx = 0; dirtyIdx < robEntries_dirty_count_; ++dirtyIdx) {
        const size_t i = robEntries_dirty_list_[dirtyIdx];
        bool enqHitFirst = false;
        size_t firstSlot = 0;
        bool uopCanEnqAny = false;
        uint8_t realDestEnqNum = 0;
        for (size_t k = 0; k < RenameWidth; ++k) {
            if (canEnqueue[k] && allocatePtrVec[k].value == i && !io_redirect.valid) {
                const EnqRobUop& eu = io_enq_req[k].bits;
                HwRobEntry& dst = next_entries[i];
                dst.wflags = eu.wfflags;
                dst.commitType = eu.commitType;
                dst.ftqIdx = eu.ftqPtr;
                dst.ftqOffset = eu.ftqOffset;
                dst.isRVC = eu.isRVC;
                dst.needVTB = eu.isVset || eu.vpu.isVleff;
                dst.isHls = eu.isHls();
                dst.rfWen = eu.rfWen;
                dst.fpWen = eu.dirtyFs;
                dst.dirtyVs = eu.dirtyVs;
                dst.needFlush = eu.hasException || eu.flushPipe;
                dst.traceBlockInPipe = eu.traceBlockInPipe;
                dst.debug_ldest = eu.ldest;
                dst.debug_pdest = eu.pdest;
                dst.debug_pc = eu.pc;
                dst.debug_instr = eu.instr;
                dst.debug_fuType = eu.fuType;
                dst.debug_fusionNum = eu.fusionNum;
                dst.mmio = false;
                dst.vls = eu.vlsInstr;
                dst.interrupt_safe = !RtlCommitType::isLoadStore(eu.commitType) &&
                                     !FuTypeOH::isFence(eu.fuType) &&
                                     !FuTypeOH::isCsr(eu.fuType) &&
                                     !FuTypeOH::isVset(eu.fuType) &&
                                     !FuTypeOH::isAMO(eu.fuType);
            }
            if (io_enq_canAccept && io_enq_req[k].valid && io_enq_req[k].bits.robIdx.value == i) {
                uopCanEnqAny = true;
                if (io_enq_req[k].bits.needEnqRab()) ++realDestEnqNum;
                if (io_enq_req[k].bits.firstUop && !enqHitFirst) {
                    enqHitFirst = true;
                    firstSlot = k;
                }
            }
        }

        bool commitCond = false;
        if (io_commits.isCommit) {
            for (size_t c = 0; c < CommitWidth; ++c) {
                if (io_commits.commitValid[c] && deqPtrVec[c].value == i) {
                    commitCond = true;
                }
            }
        }
        bool enqValidSet = false;
        for (size_t k = 0; k < RenameWidth; ++k) {
            if (canEnqueue[k] && allocatePtrVec[k].value == i) enqValidSet = true;
        }
        bool inFlushRange = (redEnd > redBeg) ? (i > redBeg && i < redEnd) : (i > redBeg || i < redEnd);
        bool needFlushValid = redValReg && (inFlushRange || redAll);

        if (commitCond) {
            next_entries[i].valid = false;
        } else if (enqValidSet && !io_redirect.valid) {
            next_entries[i].valid = true;
        } else if (needFlushValid) {
            next_entries[i].valid = false;
        }

        bool isFirstEnq = !robEntries[i].valid && enqHitFirst;
        if (isFirstEnq) {
            next_entries[i].realDestSize = realDestEnqNum;
        } else if (robEntries[i].valid && uopCanEnqAny) {
            next_entries[i].realDestSize = static_cast<uint8_t>(robEntries[i].realDestSize + realDestEnqNum);
        }

        uint8_t wbCnt = 0;
        for (size_t p = 0; p < NumExuWbPorts; ++p) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == i) {
                wbCnt |= io_writebackNums[p].bits;
                next_entries[i].debug_exuData = io_exuWriteback[p].data;
            }
        }

        bool needFlushWb = false;
        for (size_t e = 0; e < NumWbExcpPorts; ++e) {
            size_t p = excpWbPortIdxs[e];
            if (io_writeback[p].valid && io_writeback[p].robIdx.value == i) {
                if (io_writebackNeedFlush[e]) needFlushWb = true;
            }
        }
        if (robEntries[i].valid && !(enqValidSet && !io_redirect.valid)) {
            next_entries[i].needFlush = robEntries[i].needFlush || needFlushWb;
        }

        if (robEntries[i].valid && (robEntries[i].needFlush || needFlushWb)) {
            next_entries[i].uopNum = static_cast<uint8_t>(robEntries[i].uopNum - wbCnt);
        } else if (!robEntries[i].valid && enqHitFirst) {
            next_entries[i].uopNum = io_enq_req[firstSlot].bits.numWB;
        } else if (robEntries[i].valid) {
            next_entries[i].uopNum = static_cast<uint8_t>(robEntries[i].uopNum - wbCnt);
        }

        uint8_t fflagsRes = 0;
        for (size_t p : fflagsPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == i && io_exuWriteback[p].wflags) {
                fflagsRes |= (io_exuWriteback[p].fflags & 0x1Fu);
            }
        }
        if (isFirstEnq) next_entries[i].fflags = 0;
        else if (fflagsRes != 0) next_entries[i].fflags = robEntries[i].fflags | fflagsRes;

        bool vxsatRes = false;
        for (size_t p : vxsatPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == i && io_exuWriteback[p].vxsat) {
                vxsatRes = true;
            }
        }
        if (isFirstEnq) next_entries[i].vxsat = false;
        else if (vxsatRes) next_entries[i].vxsat = true;

        bool brTaken = false;
        for (size_t p : branchPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == i &&
                io_exuWriteback[p].redirect.bits.taken) {
                brTaken = true;
            }
        }
        if (robEntries[i].valid && RtlItype::isNonTaken(robEntries[i].traceBlockInPipe.itype) && brTaken) {
            next_entries[i].traceBlockInPipe.itype = RtlItype::TAKEN;
        }
    }

    // Update 16-entry bank read bypass (ThisLine + NextLine) -> robDeqGroup
    uint32_t highDeqThis = deqPtr.value >> 3;
    uint32_t highDeqNext = (highDeqThis == BankEntries - 1) ? 0 : (highDeqThis + 1);
    uint32_t nextRowRead = (curRow == BankEntries - 1) ? 0 : (curRow + 1);

    std::array<HwRobEntry, 2 * BankNum> needUpdate{};
    std::array<uint32_t, 2 * BankNum> needUpdateRobIdx{};
    for (size_t b = 0; b < BankNum; ++b) {
        needUpdate[b] = robEntries[curRow * BankNum + b];
        needUpdate[BankNum + b] = robEntries[nextRowRead * BankNum + b];
        needUpdateRobIdx[b] = static_cast<uint32_t>(highDeqThis * BankNum + b);
        needUpdateRobIdx[BankNum + b] = static_cast<uint32_t>(highDeqNext * BankNum + b);
    }

    for (size_t idx = 0; idx < 2 * BankNum; ++idx) {
        uint32_t rIdx = needUpdateRobIdx[idx];
        const HwRobEntry orig = needUpdate[idx];
        bool instCanEnqFlag = false;
        size_t firstSlot = 0;
        uint8_t realDestEnqNum = 0;
        for (size_t k = 0; k < RenameWidth; ++k) {
            if (io_enq_canAccept && io_enq_req[k].valid && io_enq_req[k].bits.robIdx.value == rIdx) {
                if (io_enq_req[k].bits.needEnqRab()) ++realDestEnqNum;
                if (io_enq_req[k].bits.firstUop && !instCanEnqFlag) {
                    instCanEnqFlag = true;
                    firstSlot = k;
                }
            }
        }
        // Notice Rob.scala:1098 connects connectEnq into robEntries, while robBanksRdataThisLineUpdate
        // starts from robBanksRdata (before connectEnq!) and only updates realDestSize/needFlush/uopNum/fflags/vxsat/itype!
        // Wait: let's verify if connectEnq affects robBanksRdata in Rob.scala!
        // In Rob.scala, robBanks is VecInit(robEntries...), which reads the Reg `robEntries` BEFORE posedge!
        // And `needUpdate` does NOT set `valid = true` on `instCanEnqFlag`! Wait: let's check Rob.scala!
        if (!orig.valid && instCanEnqFlag) {
            needUpdate[idx].realDestSize = realDestEnqNum;
        } else if (orig.valid && instCanEnqFlag) {
            needUpdate[idx].realDestSize = static_cast<uint8_t>(orig.realDestSize + realDestEnqNum);
        }

        uint8_t wbCnt = 0;
        for (size_t p = 0; p < NumExuWbPorts; ++p) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == rIdx) {
                wbCnt |= io_writebackNums[p].bits;
            }
        }
        bool needFlushWb = false;
        for (size_t e = 0; e < NumWbExcpPorts; ++e) {
            size_t p = excpWbPortIdxs[e];
            if (io_writeback[p].valid && io_writeback[p].robIdx.value == rIdx && io_writebackNeedFlush[e]) {
                needFlushWb = true;
            }
        }
        if (orig.valid) {
            needUpdate[idx].needFlush = orig.needFlush || needFlushWb;
        }
        if (orig.valid && (orig.needFlush || needFlushWb)) {
            needUpdate[idx].uopNum = static_cast<uint8_t>(orig.uopNum - wbCnt);
        } else if (!orig.valid && instCanEnqFlag) {
            needUpdate[idx].uopNum = io_enq_req[firstSlot].bits.numWB;
        } else if (orig.valid) {
            needUpdate[idx].uopNum = static_cast<uint8_t>(orig.uopNum - wbCnt);
        }

        uint8_t fflagsRes = 0;
        for (size_t p : fflagsPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == rIdx && io_exuWriteback[p].wflags) {
                fflagsRes |= (io_exuWriteback[p].fflags & 0x1Fu);
            }
        }
        needUpdate[idx].fflags = (!orig.valid && instCanEnqFlag) ? 0 : static_cast<uint8_t>(orig.fflags | fflagsRes);

        bool vxsatRes = false;
        for (size_t p : vxsatPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == rIdx && io_exuWriteback[p].vxsat) {
                vxsatRes = true;
            }
        }
        needUpdate[idx].vxsat = (!orig.valid && instCanEnqFlag) ? false : (orig.vxsat || vxsatRes);

        bool brTaken = false;
        for (size_t p : branchPortIdxs) {
            if (io_exuWriteback[p].valid && io_exuWriteback[p].robIdx.value == rIdx &&
                io_exuWriteback[p].redirect.bits.taken) {
                brTaken = true;
            }
        }
        if (orig.valid && RtlItype::isNonTaken(orig.traceBlockInPipe.itype) && brTaken) {
            needUpdate[idx].traceBlockInPipe.itype = RtlItype::TAKEN;
        }
    }

    std::array<RobCommitEntryBundle, BankNum> next_deqGroup{};
    for (size_t b = 0; b < BankNum; ++b) {
        next_deqGroup[b] = makeCommitEntry(allCommitted ? needUpdate[BankNum + b] : needUpdate[b]);
    }
    robDeqGroup_reg.write(next_deqGroup);

    // hasBlockBackward, hasWaitForward, hasWFI
    bool next_blockBack = hasBlockBackward;
    if (isEmptyNow) next_blockBack = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (io_enq_req[i].valid && io_enq_req[i].bits.blockBackward && io_enq_canAccept) {
            next_blockBack = true;
        }
    }
    hasBlockBackward_reg.write(next_blockBack);
    has_block_backward = next_blockBack;

    bool hasWalkInstr = io_commits.isWalk && std::any_of(io_commits.walkValid.begin(), io_commits.walkValid.end(), [](bool v) { return v; });
    bool hasCommitInstr = io_commits.isCommit && std::any_of(io_commits.commitValid.begin(), io_commits.commitValid.end(), [](bool v) { return v; });
    bool next_waitFwd = hasWaitForward;
    if (hasWalkInstr || hasCommitInstr) next_waitFwd = false;
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (canEnqueue[i] && io_enq_req[i].bits.waitForward) {
            next_waitFwd = true;
        }
    }
    hasWaitForward_reg.write(next_waitFwd);

    // WFI
    hasWFI_d1_reg.write(hasWFI);
    wfiEvent_d1_reg.write(io_csr_wfiEvent);
    wfiEvent_d2_reg.write(wfiEvent_d1_reg.read());
    uint32_t cur_wfi_cycles = wfi_cycles_reg.read();
    uint32_t next_wfi_cycles = cur_wfi_cycles;
    if (hasWFI) next_wfi_cycles = (cur_wfi_cycles + 1u) & 0xFFFFFu;
    else if (!hasWFI && hasWFI_d1_reg.read()) next_wfi_cycles = 0;
    wfi_cycles_reg.write(next_wfi_cycles);

    bool wfi_timeout = (cur_wfi_cycles == 0xFFFFFu);
    bool next_hasWFI = hasWFI;
    if (wfiEvent_d2_reg.read() || flushOutValid || wfi_timeout) {
        next_hasWFI = false;
    }
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (canEnqueue[i]) {
            const EnqRobUop& eu = io_enq_req[i].bits;
            if (eu.isWFI() && (eu.exceptionVec == 0) && !RtlTriggerAction::isDmode(eu.trigger)) {
                next_hasWFI = true;
            }
        }
    }
    if (!io_wfi_enable) next_hasWFI = false;
    hasWFI_reg.write(next_hasWFI);

    io_wfi_wfiReq = hasWFI;
    io_cpu_wfi = hasWFI && io_wfi_safeFromMem && io_wfi_safeFromFrontend;

    // ExceptionGen inputs & evalComb
    exceptionGen.in_redirect = io_redirect;
    exceptionGen.in_flush = flushOutValid;
    for (size_t i = 0; i < RenameWidth; ++i) {
        exceptionGen.in_enq[i].valid = io_enq_req[i].valid && io_enq_canAccept;
        auto& dst = exceptionGen.in_enq[i].bits;
        const auto& src = io_enq_req[i].bits;
        dst = RobExceptionGen::ExcpInfo{};
        dst.robIdx = src.robIdx;
        dst.ftqPtr = src.ftqPtr;
        dst.ftqOffset = src.ftqOffset;
        dst.exceptionVec = src.exceptionVec;
        dst.satpFlushFirstFetchFault = src.satpFlushFirstFetchFault;
        dst.hasException = src.hasException;
        dst.isEnqExcp = src.hasException;
        dst.isFetchMalAddr = src.isFetchMalAddr;
        dst.flushPipe = src.flushPipe;
        dst.isVset = src.isVset;
        dst.singleStep = src.singleStep;
        dst.crossPageIPFFix = src.crossPageIPFFix;
        dst.trigger = src.trigger;
    }
    for (size_t e = 0; e < NumWbExcpPorts; ++e) {
        size_t p = excpWbPortIdxs[e];
        const auto& wb = io_writeback[p];
        exceptionGen.in_wb[e].valid = wb.valid;
        auto& dst = exceptionGen.in_wb[e].bits;
        dst = RobExceptionGen::ExcpInfo{};
        dst.robIdx = wb.robIdx;
        dst.exceptionVec = wb.exceptionVec;
        dst.hasException = (wb.exceptionVec != 0);
        dst.flushPipe = wb.flushPipe;
        dst.satpFlush = wb.satpFlush;
        dst.replayInst = wb.replay;
        dst.trigger = wb.trigger;
        dst.vstartEn = (wb.exceptionVec != 0 || RtlTriggerAction::isDmode(wb.trigger)) && (p >= 20);
        dst.vstart = wb.vls_vstart;
        dst.vuopIdx = wb.vls_vuopIdx;
        dst.isVecLoad = wb.vls_isVecLoad;
        dst.isVlm = wb.vls_isVlm;
        dst.isStrided = wb.vls_isStrided;
        dst.isIndexed = wb.vls_isIndexed;
        dst.isWhole = wb.vls_isWhole;
        dst.nf = wb.vls_vpu_nf;
        dst.vsew = wb.vls_vpu_vsew;
        dst.veew = wb.vls_vpu_veew;
        dst.vlmul = wb.vls_vpu_vlmul;
    }
    exceptionGen.evalComb();

    // CSR & LSQ outputs
    intrBitSetReg.write(io_csr_intrBitSet);

    bool any_wflags = false;
    uint8_t fflags_or = 0;
    bool any_dirtyFs = false;
    bool any_dirtyVs = false;
    bool any_vxsat = false;
    uint8_t ldCommitCnt = 0;
    uint8_t stCommitCnt = 0;
    uint8_t instrCommitSum = 0;

    for (size_t i = 0; i < CommitWidth; ++i) {
        bool v = io_commits.commitValid[i];
        const auto& inf = io_commits.info[i];
        uint32_t dval = deqPtrVec[i].value;
        if (v && inf.wflags) {
            any_wflags = true;
            fflags_or |= (robEntries[dval].fflags & 0x1Fu);
        }
        if (v && inf.dirtyFs) any_dirtyFs = true;
        if (v && inf.dirtyVs) any_dirtyVs = true;
        if (v && robEntries[dval].vxsat) any_vxsat = true;
        if (v && inf.commitType == RtlCommitType::LOAD) ++ldCommitCnt;
        if (v && inf.commitType == RtlCommitType::STORE && !robEntries[dval].vls) ++stCommitCnt;
        if (v) instrCommitSum = static_cast<uint8_t>(instrCommitSum + instrSizeCommit[i]);
    }

    Valid<uint8_t> next_fflags{};
    next_fflags.valid = io_commits.isCommit && any_wflags;
    next_fflags.bits = next_fflags.valid ? fflags_or : csr_fflags_reg.read().bits;
    csr_fflags_reg.write(next_fflags);

    bool dirty_fs = io_commits.isCommit && any_dirtyFs;
    bool dirty_vs = io_commits.isCommit && any_dirtyVs;
    csr_dirty_fs_reg.write(dirty_fs);
    csr_dirty_vs_reg.write(dirty_vs);

    Valid<bool> next_vxsat{};
    next_vxsat.valid = io_commits.isCommit && any_vxsat;
    next_vxsat.bits = next_vxsat.valid ? any_vxsat : csr_vxsat_reg.read().bits;
    csr_vxsat_reg.write(next_vxsat);

    bool resetVstart = dirty_vs && !io_vstartIsZero;
    Valid<uint64_t> next_vstart{};
    next_vstart.valid = (exceptionHappen && deqHasException) ? exceptionDataRead.bits.vstartEn : resetVstart;
    next_vstart.bits = (exceptionHappen && deqHasException) ? exceptionDataRead.bits.vstart : 0;
    csr_vstart_reg.write(next_vstart);

    isCommitReg_reg.write(io_commits.isCommit);
    trueCommitCnt_reg.update(instrCommitSum, io_commits.isCommit);
    uint8_t retireCounter = isCommitReg_reg.read() ? trueCommitCnt_reg.read() : 0;
    if (isCommitReg_reg.read()) {
        instrCntReg_reg.write(instrCntReg_reg.read() + retireCounter);
    } else {
        instrCntReg_reg.write(instrCntReg_reg.read());
    }

    io_csr.fflags = csr_fflags_reg.read();
    io_csr.dirty_fs = csr_dirty_fs_reg.read();
    io_csr.dirty_vs = csr_dirty_vs_reg.read();
    io_csr.vxsat = csr_vxsat_reg.read();
    io_csr.vstart = csr_vstart_reg.read();
    io_csr.retiredInstr = retireCounter;

    lsq_lcommit_reg.write(io_commits.isCommit ? ldCommitCnt : 0);
    lsq_scommit_reg.write(io_commits.isCommit ? stCommitCnt : 0);
    lsq_commit_reg.write(io_commits.isCommit && io_commits.commitValid[0]);
    lsq_pendingPtr_reg.write(deqPtr);
    lsq_pendingPtrNext_reg.write(deqPtrVec_next[0]);

    io_lsq.lcommit = lsq_lcommit_reg.read();
    io_lsq.scommit = lsq_scommit_reg.read();
    io_lsq.commit = lsq_commit_reg.read();
    io_lsq.pendingPtr = lsq_pendingPtr_reg.read();
    io_lsq.pendingPtrNext = lsq_pendingPtrNext_reg.read();

    // Trace blocks output (Rob.scala:1281-1303)
    for (size_t i = 0; i < CommitWidth; ++i) {
        io_traceCommitFtqIdx[i] = rawInfo[i].ftqIdx;
        io_traceCommitFtqOffset[i] = rawInfo[i].ftqOffset;
        io_traceCommitBlocks[i].itype = rawInfo[i].traceBlockInPipe.itype;
        io_traceCommitBlocks[i].iretire = iretireCommit[i];
        io_traceCommitBlocks[i].ilastsize = rawInfo[i].traceBlockInPipe.ilastsize;
        io_traceCommitValid[i] = io_commits.isCommit && io_commits.commitValid[i];
        if (i == 0 && io_exception.valid) {
            io_traceCommitBlocks[0].itype = io_exception.isInterrupt
                ? RtlItype::INTERRUPT
                : RtlItype::EXCEPTION;
            io_traceCommitValid[0] = true;
            io_traceCommitBlocks[0].iretire = 0;
        }
    }
}

void ROB::posedge() {
    if (in_reset) return;

    rab.posedge();
    vtypeBuffer.posedge();
    exceptionGen.posedge();
    snapshots_gen.posedge();

    for (uint16_t k = 0; k < robEntries_dirty_count_; ++k) {
        uint16_t idx = robEntries_dirty_list_[k];
        robEntries_reg.q[idx] = robEntries_reg.d[idx];
        robEntries_dirty_mask_[idx] = false;
    }
    robEntries_dirty_count_ = 0;
    enqPtrVec_reg.posedge();
    deqPtrVec_reg.posedge();
    walkPtrVec_reg.posedge();
    walkingPtrVec_reg.posedge();
    walkPtrTrue_reg.posedge();
    lastWalkPtr_reg.posedge();
    walkPtrLowBits_reg.posedge();

    robBanksRaddrThisLine_reg.posedge();
    robDeqGroup_reg.posedge();
    hasCommitted_reg.posedge();
    donotNeedWalk_reg.posedge();

    state_reg.posedge();
    allowEnqueue_reg.posedge();
    allowEnqueueForDispatch_reg.posedge();
    hasBlockBackward_reg.posedge();
    hasWaitForward_reg.posedge();
    hasWFI_reg.posedge();
    wfi_cycles_reg.posedge();
    hasWFI_d1_reg.posedge();
    wfiEvent_d1_reg.posedge();
    wfiEvent_d2_reg.posedge();

    isEmpty_reg.posedge();
    intrBitSetReg.posedge();
    deqHasFlushed_reg.posedge();
    lastCycleFlush_reg.posedge();
    isVsetFlushPipeReg.posedge();
    misPredBlockCounter_reg.posedge();
    deqFlushBlockCounter_reg.posedge();
    deqHitRedirect_d1_reg.posedge();
    deqHitRedirect_d2_reg.posedge();
    deqCommitW_d1_reg.posedge();
    deqCommitW_d2_reg.posedge();
    redirectValid_d1_reg.posedge();
    redirectBegin_reg.posedge();
    redirectEnd_reg.posedge();
    redirectAll_reg.posedge();

    deqIsVlsExcpAndW_d1_reg.posedge();
    deqIsVlsExcpAndW_d2_reg.posedge();
    deqVlsCanCommit_reg.posedge();
    deqVlsExcpLock_reg.posedge();
    deqVlsExceptionNeedCommit_reg.posedge();
    deqVlsExceptionCommitSize_reg.posedge();
    rabVecLoadExcpValid_reg.posedge();
    rabVecLoadExcpStrided_reg.posedge();
    rabVecLoadExcpVlm_reg.posedge();

    rabCommits_reg.posedge();
    vlCommits_reg.posedge();
    lsq_lcommit_reg.posedge();
    lsq_scommit_reg.posedge();
    lsq_commit_reg.posedge();
    lsq_pendingPtr_reg.posedge();
    lsq_pendingPtrNext_reg.posedge();

    csr_fflags_reg.posedge();
    csr_dirty_fs_reg.posedge();
    csr_dirty_vs_reg.posedge();
    csr_vxsat_reg.posedge();
    csr_vstart_reg.posedge();
    isCommitReg_reg.posedge();
    trueCommitCnt_reg.posedge();
    instrCntReg_reg.posedge();

    excp_out_valid_reg.posedge();
    excp_out_bits_reg.posedge();

    if (legacy_pulse_redirect) {
        legacy_pulse_redirect = false;
        redirect_valid = false;
        io_redirect.valid = false;
    }

    if (legacy_mode) {
        evalComb();
    }
}

// =========================================================================
// Legacy Standalone Unit-Test Helpers (backward compatibility)
// =========================================================================

bool ROB::enqueueUop(const Decode::MicroOp& uop, uint16_t& assigned_idx) {
    if (in_reset || !io_enq_canAccept) return false;
    io_enq_req.fill(Valid<EnqRobUop>{});
    io_enq_req[0].valid = true;
    EnqRobUop& req = io_enq_req[0].bits;
    req = EnqRobUop{};
    req.pc = uop.pc;
    req.instr = uop.raw_inst;
    req.ldest = uop.ldest;
    req.pdest = uop.pdest;
    req.rfWen = uop.rf_wen;
    req.fpWen = uop.fp_wen;
    req.vecWen = uop.vec_wen;
    req.firstUop = true;
    req.lastUop = true;
    req.numUops = 1;
    req.numWB = 1;
    req.commitType = uop.is_store ? RtlCommitType::STORE
                   : (uop.is_load ? RtlCommitType::LOAD
                   : (uop.is_branch ? RtlCommitType::BRANCH : RtlCommitType::NORMAL));
    req.robIdx = enqPtrVec_reg.read()[0];
    assigned_idx = static_cast<uint16_t>(req.robIdx.value);
    legacy_old_pdest[assigned_idx] = uop.old_pdest;
    bool prev_block = io_trace_blockCommit;
    io_trace_blockCommit = true;
    evalComb();
    posedge();
    io_enq_req[0].valid = false;
    io_trace_blockCommit = prev_block;
    evalComb();
    return true;
}

void ROB::setCompleted(uint16_t rob_idx, uint64_t data) {
    if (in_reset || rob_idx >= RobSize) return;
    io_exuWriteback.fill(WriteBackRobPort{});
    io_writebackNums.fill(Valid<uint8_t>{});
    io_exuWriteback[0].valid = true;
    io_exuWriteback[0].robIdx = RobPtr(false, rob_idx);
    io_exuWriteback[0].data = data;
    io_writebackNums[0].valid = true;
    io_writebackNums[0].bits = 1;
    bool prev_block = io_trace_blockCommit;
    io_trace_blockCommit = true;
    evalComb();
    posedge();
    io_exuWriteback[0].valid = false;
    io_writebackNums[0].valid = false;
    io_trace_blockCommit = prev_block;
    evalComb();
}

size_t ROB::commitBatch(std::array<RobEntry, CommitWidth>& committed, size_t max_commit) {
    if (in_reset || isEmpty()) return 0;
    evalComb();
    // If robDeqGroup has not yet refreshed after standalone enqueueUop, tick 1 cycle
    if (io_commits.isCommit && !io_commits.commitValid[0]) {
        const auto& ents = robEntries_reg.read();
        uint32_t h = deqPtrVec_reg.read()[0].value;
        if (ents[h].valid && ents[h].uopNum == 0) {
            bool prev_block = io_trace_blockCommit;
            io_trace_blockCommit = true;
            evalComb();
            posedge();
            io_trace_blockCommit = prev_block;
            evalComb();
        }
    }
    if (!io_commits.isCommit) return 0;
    size_t n = 0;
    const auto& ents = robEntries_reg.read();
    for (size_t i = 0; i < CommitWidth && i < max_commit; ++i) {
        if (!io_commits.commitValid[i]) break;
        uint32_t idx = io_commits.robIdx[i].value;
        RobEntry e{};
        e.pc = ents[idx].debug_pc;
        e.raw_inst = ents[idx].debug_instr;
        e.ldest = ents[idx].debug_ldest;
        e.pdest = ents[idx].debug_pdest;
        e.old_pdest = legacy_old_pdest[idx];
        e.commit_data = ents[idx].debug_exuData;
        e.rob_idx = static_cast<uint16_t>(idx);
        e.rf_wen = ents[idx].rfWen;
        e.fp_wen = ents[idx].fpWen;
        e.is_load = (ents[idx].commitType == RtlCommitType::LOAD);
        e.is_store = (ents[idx].commitType == RtlCommitType::STORE);
        e.need_flush = ents[idx].needFlush;
        e.completed = true;
        e.valid = true;
        committed[n++] = e;
    }
    if (n > 0) {
        posedge();
    }
    return n;
}

void ROB::redirect(uint16_t target_rob_idx) {
    redirect_valid = true;
    legacy_pulse_redirect = true;
    RobPtr head = deqPtrVec_reg.read()[0];
    uint32_t dist = (target_rob_idx >= head.value)
        ? (target_rob_idx - head.value)
        : (RobSize - head.value + target_rob_idx);
    redirect_target_count = static_cast<int>(dist);
    io_redirect.valid = true;
    io_redirect.bits = RtlRedirect{};
    if (dist == 0) {
        io_redirect.bits.robIdx = head;
        io_redirect.bits.level = 1;
    } else {
        io_redirect.bits.robIdx = head + (dist - 1u);
        io_redirect.bits.level = 0;
    }
    flushSnapshots(target_rob_idx);
    evalComb();
}

void ROB::recordSnapshot(uint16_t rob_idx) {
    if (snpt_count > 0) {
        int last_idx = (snpt_enq_ptr + static_cast<int>(SnptSize) - 1) % static_cast<int>(SnptSize);
        if (snapshots[last_idx].valid) {
            uint32_t dist = (rob_idx >= snapshots[last_idx].rob_idx)
                ? (rob_idx - snapshots[last_idx].rob_idx)
                : (static_cast<uint32_t>(RobSize) + rob_idx - snapshots[last_idx].rob_idx);
            if (dist < 32) return;
        }
    }
    snapshots[snpt_enq_ptr] = {rob_idx, true};
    snpt_enq_ptr = (snpt_enq_ptr + 1) % static_cast<int>(SnptSize);
    if (snpt_count < static_cast<int>(SnptSize)) snpt_count++;
}

void ROB::flushSnapshots(uint16_t target_rob_idx) {
    uint32_t h = deqPtrVec_reg.read()[0].value;
    uint32_t target_from_head = (target_rob_idx >= h) ? (target_rob_idx - h) : (static_cast<uint32_t>(RobSize) + target_rob_idx - h);
    int c = 0;
    for (size_t i = 0; i < SnptSize; ++i) {
        if (snapshots[i].valid) {
            uint32_t snpt_from_head = (snapshots[i].rob_idx >= h)
                ? (snapshots[i].rob_idx - h)
                : (static_cast<uint32_t>(RobSize) + snapshots[i].rob_idx - h);
            if (snpt_from_head > target_from_head) {
                snapshots[i].valid = false;
            }
        }
        if (snapshots[i].valid) c++;
    }
    snpt_count = c;
}

void ROB::triggerMispredBlock(uint32_t wrongpath_rob_uops, uint16_t rob_idx) {
    uint32_t h = deqPtrVec_reg.read()[0].value;
    uint32_t dist_from_head = (rob_idx >= h) ? (rob_idx - h) : (static_cast<uint32_t>(RobSize) + rob_idx - h);
    uint32_t min_snpt_dist = ~0U;
    for (size_t i = 0; i < SnptSize; ++i) {
        if (snapshots[i].valid) {
            uint32_t snpt_from_head = (snapshots[i].rob_idx >= h)
                ? (snapshots[i].rob_idx - h)
                : (static_cast<uint32_t>(RobSize) + snapshots[i].rob_idx - h);
            if (snpt_from_head <= dist_from_head) {
                uint32_t dist_to_rob = dist_from_head - snpt_from_head;
                if (dist_to_rob < min_snpt_dist) min_snpt_dist = dist_to_rob;
            }
        }
    }
    uint32_t walk_dist = (min_snpt_dist != ~0U) ? min_snpt_dist : dist_from_head;
    if (walk_dist > 32 && wrongpath_rob_uops > 8) {
        mispred_block_counter = 6;
    } else {
        mispred_block_counter = (wrongpath_rob_uops > 8) ? 4 : 3;
    }
}

} // namespace gem5::kmhv3
