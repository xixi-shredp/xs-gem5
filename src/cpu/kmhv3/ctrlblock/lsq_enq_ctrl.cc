#include "cpu/kmhv3/ctrlblock/lsq_enq_ctrl.hh"

namespace gem5::kmhv3 {

LsqEnqCtrl::LsqEnqCtrl() {
    reset(true);
}

void LsqEnqCtrl::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        allocated_loads = 0;
        allocated_stores = 0;

        lqHeadPtr_reg.reset();
        sqHeadPtr_reg.reset();
        lqTailPtr_reg.reset();
        sqTailPtr_reg.reset();
        state_reg.reset();
        redirectValid_d1_reg.reset();

        fromDispatch_canAccept_reg.reset();
        fromDispatch_recoverStall_reg.reset();

        enqLsq_needAlloc_reg.reset();
        enqLsq_iqAccept_reg.reset();
        for (size_t i = 0; i < RenameWidth; ++i) {
            enqLsq_valid_reg[i].reset();
            enqLsq_bits_reg[i].reset();
        }

        io_redirect = Valid<RtlRedirect>{};
        io_fromRename_req.fill(Valid<LsqPreCalcReq>{});
        io_fromRename_respStartPtr.fill(LSIdx{});
        io_fromRename_respEndPtr.fill(LSIdx{});
        io_fromRename_canAccept = true;

        io_fromDispatch_needAlloc.fill(0);
        io_fromDispatch_req.fill(Valid<LsqEnqReqBits>{});
        io_fromDispatch_iqAccept.fill(false);
        io_fromDispatch_resp.fill(LSIdx{});
        io_fromDispatch_canAccept = true;
        io_fromDispatch_recoverStall = false;

        io_lqDeq = Valid<uint8_t>{};
        io_sqDeq = Valid<uint8_t>{};
        io_lqRedirectPtr = Valid<LqPtr>{};
        io_sqRedirectPtr = Valid<SqPtr>{};
        io_lqRecoverStall = false;
        io_sqRecoverStall = false;

        io_toDispatch = LSIdx{};
        io_enqLsq_needAlloc.fill(0);
        io_enqLsq_iqAccept.fill(false);
        io_enqLsq_req.fill(Valid<LsqEnqReqBits>{});
    }
}

void LsqEnqCtrl::evalComb() {
    LqPtr lqHeadPtr = lqHeadPtr_reg.read();
    SqPtr sqHeadPtr = sqHeadPtr_reg.read();
    LqPtr lqTailPtr = lqTailPtr_reg.read();
    SqPtr sqTailPtr = sqTailPtr_reg.read();
    State state = state_reg.read();
    bool redValidD1 = redirectValid_d1_reg.read();

    State stateNext = state;
    if (state == S_IDLE) {
        if (redValidD1) {
            stateNext = S_WAIT_LSQ_RECOVER;
        }
    } else {
        if (redValidD1) {
            stateNext = S_WAIT_LSQ_RECOVER;
        } else if (!io_lqRecoverStall && !io_sqRecoverStall) {
            stateNext = S_IDLE;
        }
    }
    state_reg.write(stateNext);
    redirectValid_d1_reg.write(io_redirect.valid);

    // Rename pre-calculate lqPtr & sqPtr
    std::array<uint32_t, RenameWidth> loadElem{};
    std::array<uint32_t, RenameWidth> storeElem{};
    std::array<uint32_t, RenameWidth + 1> loadPop{0};
    std::array<uint32_t, RenameWidth + 1> storePop{0};
    uint32_t lqAllocNum = 0;
    uint32_t sqAllocNum = 0;

    for (size_t i = 0; i < RenameWidth; ++i) {
        bool v = io_fromRename_req[i].valid;
        uint64_t ft = io_fromRename_req[i].bits.fuType;
        uint32_t num = io_fromRename_req[i].bits.num & 0x1Fu;
        bool needLq = v && (FuTypeOH::isLoad(ft) || FuTypeOH::isVNonsegLoad(ft));
        bool needSq = v && (FuTypeOH::isStore(ft) || FuTypeOH::isVNonsegStore(ft));
        loadElem[i] = needLq ? num : 0u;
        storeElem[i] = needSq ? num : 0u;
        lqAllocNum += loadElem[i];
        sqAllocNum += storeElem[i];
        loadPop[i + 1] = lqAllocNum & 0x1Fu;
        storePop[i + 1] = sqAllocNum & 0x1Fu;
    }

    io_toDispatch.lqIdx = lqHeadPtr;
    io_toDispatch.sqIdx = sqHeadPtr;

    for (size_t i = 0; i < RenameWidth; ++i) {
        io_fromRename_respStartPtr[i].lqIdx = lqTailPtr + loadPop[i];
        io_fromRename_respStartPtr[i].sqIdx = sqTailPtr + storePop[i];
    }
    for (size_t i = 0; i < RenameWidth; ++i) {
        if (i + 1 < RenameWidth) {
            io_fromRename_respEndPtr[i] = io_fromRename_respStartPtr[i + 1];
        } else {
            io_fromRename_respEndPtr[i].lqIdx = lqTailPtr + (loadPop[i] + loadElem[i]);
            io_fromRename_respEndPtr[i].sqIdx = sqTailPtr + (storePop[i] + storeElem[i]);
        }
    }
    io_fromRename_canAccept = (state == S_IDLE);

    // Tail / head pointer updates
    LqPtr lqTailNext = io_lqRedirectPtr.valid
        ? io_lqRedirectPtr.bits
        : (io_redirect.valid ? lqTailPtr : (lqTailPtr + lqAllocNum));
    SqPtr sqTailNext = io_sqRedirectPtr.valid
        ? io_sqRedirectPtr.bits
        : (io_redirect.valid ? sqTailPtr : (sqTailPtr + sqAllocNum));

    uint32_t lqDeqCnt = io_lqDeq.valid ? (io_lqDeq.bits & 0xFu) : 0u;
    uint32_t sqDeqCnt = io_sqDeq.valid ? (io_sqDeq.bits & 0x3u) : 0u;

    lqTailPtr_reg.write(lqTailNext);
    sqTailPtr_reg.write(sqTailNext);
    lqHeadPtr_reg.write(lqHeadPtr + lqDeqCnt);
    sqHeadPtr_reg.write(sqHeadPtr + sqDeqCnt);

    // Dispatch interface
    io_fromDispatch_canAccept = fromDispatch_canAccept_reg.read();
    io_fromDispatch_recoverStall = fromDispatch_recoverStall_reg.read();

    bool lqCanAccept = (lqTailPtr >= lqHeadPtr) && (state == S_IDLE);
    bool sqCanAccept = (sqTailPtr >= sqHeadPtr) && (state == S_IDLE);
    bool redirectUpdate = io_lqRedirectPtr.valid || io_sqRedirectPtr.valid;
    fromDispatch_canAccept_reg.write(lqCanAccept && sqCanAccept && !redirectUpdate);
    fromDispatch_recoverStall_reg.write((state != S_IDLE) || redirectUpdate);

    for (size_t i = 0; i < RenameWidth; ++i) {
        io_fromDispatch_resp[i] = io_fromDispatch_req[i].bits.reqStartPtr;
    }

    // Registered enqLsq outputs
    io_enqLsq_needAlloc = enqLsq_needAlloc_reg.read();
    io_enqLsq_iqAccept = enqLsq_iqAccept_reg.read();
    for (size_t i = 0; i < RenameWidth; ++i) {
        io_enqLsq_req[i].valid = enqLsq_valid_reg[i].read();
        io_enqLsq_req[i].bits = enqLsq_bits_reg[i].read();
    }

    enqLsq_needAlloc_reg.write(io_fromDispatch_needAlloc);
    enqLsq_iqAccept_reg.write(io_fromDispatch_iqAccept);
    for (size_t i = 0; i < RenameWidth; ++i) {
        bool do_enq = io_fromDispatch_req[i].valid &&
                      !io_redirect.valid &&
                      !io_fromDispatch_recoverStall &&
                      io_fromDispatch_iqAccept[i] &&
                      ((io_fromDispatch_needAlloc[i] & 0x3u) != 0);
        enqLsq_valid_reg[i].write(do_enq);
        enqLsq_bits_reg[i].update(io_fromDispatch_req[i].bits, do_enq);
    }
}

void LsqEnqCtrl::posedge() {
    if (in_reset) return;
    lqHeadPtr_reg.posedge();
    sqHeadPtr_reg.posedge();
    lqTailPtr_reg.posedge();
    sqTailPtr_reg.posedge();
    state_reg.posedge();
    redirectValid_d1_reg.posedge();

    fromDispatch_canAccept_reg.posedge();
    fromDispatch_recoverStall_reg.posedge();

    enqLsq_needAlloc_reg.posedge();
    enqLsq_iqAccept_reg.posedge();
    for (size_t i = 0; i < RenameWidth; ++i) {
        enqLsq_valid_reg[i].posedge();
        enqLsq_bits_reg[i].posedge();
    }
}

bool LsqEnqCtrl::allocate(bool is_load, bool is_store) {
    if (in_reset) return false;
    if (is_load && allocated_loads < VlqSize) {
        allocated_loads++;
    } else if (is_load) {
        return false;
    }
    if (is_store && allocated_stores < SqSize) {
        allocated_stores++;
    } else if (is_store) {
        return false;
    }
    return true;
}

void LsqEnqCtrl::deallocate(bool is_load, bool is_store) {
    if (in_reset) return;
    if (is_load && allocated_loads > 0) allocated_loads--;
    if (is_store && allocated_stores > 0) allocated_stores--;
}

void LsqEnqCtrl::flush() {
    allocated_loads = 0;
    allocated_stores = 0;
}

} // namespace gem5::kmhv3
