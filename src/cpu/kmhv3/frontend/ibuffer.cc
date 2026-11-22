#include "cpu/kmhv3/frontend/ibuffer.hh"
#include <algorithm>
#include <bit>

namespace gem5::kmhv3 {

IBuffer::IBufOutEntry IBuffer::toIBufOutEntry(
    const IBufEntry& e, const IBufExceptionEntry& exc) noexcept {
    IBufOutEntry out{};
    out.inst               = e.inst;
    out.pc                 = e.pc;
    out.foldpc             = e.foldpc;
    out.isRvc              = e.isRvc;
    out.predTaken          = e.predTaken;
    out.fixedTaken         = e.fixedTaken;
    out.ftqPtr             = e.ftqPtr;
    out.exceptionType      = exc.exceptionType;
    out.exceptionCrossPage = exc.exceptionCrossPage;
    out.isBackendException = exc.isBackendException;
    out.hasSatpFlush       = exc.hasSatpFlush;
    out.triggered          = e.triggered;
    out.isLastInFtqEntry   = e.isLastInFtqEntry;
    out.instrEndOffset     = e.instrEndOffset;
    return out;
}

bool IBuffer::isVsetInstr(uint32_t inst) noexcept {
    if ((inst & 0x707fu) != 0x7057u) return false;
    bool is_vsetvli  = ((inst >> 31) == 0u);
    bool is_vsetivli = (((inst >> 30) & 0x3u) == 0x3u);
    bool is_vsetvl   = (((inst >> 25) & 0x7fu) == 0x40u);
    return is_vsetvli || is_vsetivli || is_vsetvl;
}

VTypeVal IBuffer::evalVsetModule(uint32_t inst, bool is_vsetvli) noexcept {
    uint8_t reserved = is_vsetvli
        ? static_cast<uint8_t>((inst >> 28) & 0x7u)
        : static_cast<uint8_t>((inst >> 28) & 0x3u);
    bool vma      = ((inst >> 27) & 1u) != 0u;
    bool vta      = ((inst >> 26) & 1u) != 0u;
    uint8_t vsew  = static_cast<uint8_t>((inst >> 23) & 0x7u);
    uint8_t vlmul = static_cast<uint8_t>((inst >> 20) & 0x7u);

    uint8_t log2Vsew = static_cast<uint8_t>((vsew + 3u) & 0x7u);
    uint8_t maxLog2  = ((vlmul & 0x4u) != 0u) ? static_cast<uint8_t>((vlmul - 2u) & 0x7u) : 6u;
    bool illegal     = (reserved != 0u) || (vlmul == 4u) || ((vsew & 0x4u) != 0u) || (log2Vsew > maxLog2);

    VTypeVal res{};
    res.illegal = illegal;
    res.vma     = !illegal && vma;
    res.vta     = !illegal && vta;
    res.vsew    = illegal ? 0u : vsew;
    res.vlmul   = illegal ? 0u : vlmul;
    return res;
}

IBuffer::IBuffer() {
    reset(true);
}

void IBuffer::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        head = Ptr{};
        tail = Ptr{};
        for (auto& inst : buffer) inst = Instruction{};

        for (auto& e : ibuf_q) e = IBufEntry{};
        for (auto& e : outputEntries_q) e = Valid<IBufOutEntry>{};

        for (size_t i = 0; i < MaxDecodeWidth; ++i) {
            deqBankPtrVec_q[i] = BankPtr{false, static_cast<uint32_t>(i)};
            deqPtrVec_q[i]     = Ptr{false, static_cast<uint32_t>(i)};
        }
        for (size_t i = 0; i < NumReadBank; ++i) {
            deqInBankPtr_q[i] = InBankPtr{false, 0u};
        }
        for (size_t i = 0; i < EnqueueWidth; ++i) {
            enqPtrVec_q[i]         = Ptr{false, static_cast<uint32_t>(i)};
            ifuAlignedEnqPtrVec_q[i] = Ptr{false, static_cast<uint32_t>(i)};
        }
        for (size_t i = 0; i < EnqPtrDupNum; ++i) {
            enqPtrDup_q[i] = Ptr{false, 0u};
        }

        allowEnq_q          = true;
        firstExceptionIdx_q = Ptr{false, 0u};
        firstException_q    = Valid<IBufExceptionEntry>{};

        vtypeSpec_q = VTypeVal{true, false, false, 0, 0};
        vtypeArch_q = VTypeVal{true, false, false, 0, 0};
        topdownStages_q = {};

        ibuf_d                = ibuf_q;
        outputEntries_d       = outputEntries_q;
        deqBankPtrVec_d       = deqBankPtrVec_q;
        deqInBankPtr_d        = deqInBankPtr_q;
        deqPtrVec_d           = deqPtrVec_q;
        enqPtrVec_d           = enqPtrVec_q;
        enqPtrDup_d           = enqPtrDup_q;
        ifuAlignedEnqPtrVec_d = ifuAlignedEnqPtrVec_q;
        allowEnq_d            = allowEnq_q;
        firstExceptionIdx_d   = firstExceptionIdx_q;
        firstException_d      = firstException_q;
        vtypeSpec_d           = vtypeSpec_q;
        vtypeArch_d           = vtypeArch_q;
        topdownStages_d       = topdownStages_q;

        cur_in_ready = true;
        cur_full     = false;
        cur_empty    = true;
    }
}

void IBuffer::evalComb() {}

void IBuffer::evalOutputs(FrontendPortIO& io) noexcept {
    cur_in_ready = allowEnq_q;
    cur_full     = !allowEnq_q;
    cur_empty    = (enqPtrDup_q[0] == deqPtrVec_q[0]) && !outputEntries_q[0].valid;

    uint32_t valid_cnt = 0;
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        const auto& reg = outputEntries_q[i];
        auto& cf = io.cfVec[i];
        cf.valid                    = reg.valid;
        cf.instr                    = reg.bits.inst;
        cf.pc                       = maskPc(reg.bits.pc);
        cf.foldpc                   = static_cast<uint16_t>(reg.bits.foldpc & 0x3ffu);
        cf.exceptionVec_12          = reg.bits.exceptionType.isPf();
        cf.exceptionVec_20          = reg.bits.exceptionType.isGpf();
        cf.exceptionVec_1           = reg.bits.exceptionType.isAf();
        cf.exceptionVec_2           = reg.bits.exceptionType.isIll();
        cf.exceptionVec_19          = reg.bits.exceptionType.isHwe();
        cf.backendException         = reg.bits.isBackendException;
        cf.satpFlushFirstFetchFault = reg.bits.hasSatpFlush && reg.bits.exceptionType.hasException();
        cf.trigger                  = reg.bits.triggered & 0xfu;
        cf.isRvc                    = reg.bits.isRvc;
        cf.fixedTaken               = reg.bits.fixedTaken;
        cf.predTaken                = reg.bits.predTaken;
        cf.crossPageIPFFix          = reg.bits.exceptionCrossPage;
        cf.ftqPtr_flag              = reg.bits.ftqPtr.flag;
        cf.ftqPtr_value             = reg.bits.ftqPtr.value;
        cf.ftqOffset                = reg.bits.instrEndOffset & 0x1fu;
        cf.isLastInFtqEntry         = reg.bits.isLastInFtqEntry;
        cf.vtype                    = reg.bits.vtype;
        cf.specvtype                = reg.bits.specvtype;
        if (reg.valid) ++valid_cnt;
    }

    uint32_t waste_cnt = static_cast<uint32_t>(MaxDecodeWidth) - valid_cnt;
    uint32_t reasons   = topdownStages_q[1].reasons;
    uint8_t match_bubble = 0;
    if (reasons != 0u) {
        match_bubble = static_cast<uint8_t>(31u - std::countl_zero(reasons));
    } else if (waste_cnt < MaxDecodeWidth) {
        match_bubble = static_cast<uint8_t>(TopDownReason::FetchFragBubble);
    } else {
        match_bubble = 0u;
    }

    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        io.stallReason[MaxDecodeWidth - 1 - i] = (i < waste_cnt) ? match_bubble : 0u;
    }
}

void IBuffer::evalEnqDeq(const FrontendPortIO& io,
                         bool in_valid,
                         const FetchToIBufferBundle& in_bits,
                         bool io_flush,
                         const BackendRedirectTopdown& backend_topdown) noexcept {
    // Default hold
    ibuf_d                = ibuf_q;
    outputEntries_d       = outputEntries_q;
    deqBankPtrVec_d       = deqBankPtrVec_q;
    deqInBankPtr_d        = deqInBankPtr_q;
    deqPtrVec_d           = deqPtrVec_q;
    enqPtrVec_d           = enqPtrVec_q;
    enqPtrDup_d           = enqPtrDup_q;
    ifuAlignedEnqPtrVec_d = ifuAlignedEnqPtrVec_q;
    allowEnq_d            = allowEnq_q;
    firstExceptionIdx_d   = firstExceptionIdx_q;
    firstException_d      = firstException_q;
    vtypeSpec_d           = vtypeSpec_q;
    vtypeArch_d           = vtypeArch_q;

    const bool decodeCanAccept = io.toIBuf_decodeCanAccept;
    const bool resumingVType   = io.toIBuf_resumingVType;
    const Ptr enqPtr           = enqPtrDup_q[0];
    const Ptr deqPtr           = deqPtrVec_q[0];

    // outputEntriesValidNum = PriorityMuxDefault(outputEntries(0..6).valid zip (1..7) reverse, 0)
    uint32_t outputEntriesValidNum = 0;
    for (int k = static_cast<int>(MaxDecodeWidth) - 2; k >= 0; --k) {
        if (outputEntries_q[static_cast<size_t>(k)].valid) {
            outputEntriesValidNum = static_cast<uint32_t>(k + 1);
            break;
        }
    }

    // enqData[0..35] & enqHasVSet
    std::array<IBufEntry, EnqueueWidth> enqData{};
    bool enqHasVSet = false;
    for (size_t i = 0; i < EnqueueWidth; ++i) {
        IBufEntry e{};
        e.inst             = in_bits.instrs[i];
        e.pc               = maskPc(in_bits.pc[i]);
        e.foldpc           = static_cast<uint16_t>(in_bits.foldpc[i] & 0x3ffu);
        e.isRvc            = ((in_bits.isRvc >> i) & 1ULL) != 0ULL;
        e.predTaken        = ((in_bits.predTakenMask >> i) & 1ULL) != 0ULL;
        e.fixedTaken       = ((in_bits.fixedTakenMask >> i) & 1ULL) != 0ULL;
        e.ftqPtr           = in_bits.ftqPtr[i];
        e.instrEndOffset   = in_bits.endOffset[i] & 0x1fu;
        e.triggered        = in_bits.triggered[i] & 0xfu;
        e.isLastInFtqEntry = ((in_bits.isLastInFtqEntry >> i) & 1ULL) != 0ULL;
        enqData[i]         = e;

        bool lane_v   = ((in_bits.valid >> i) & 1ULL) != 0ULL;
        bool lane_enq = ((in_bits.enqEnable >> i) & 1ULL) != 0ULL;
        if (in_valid && lane_v && lane_enq && isVsetInstr(e.inst)) {
            enqHasVSet = true;
        }
    }

    const uint64_t mask36 = (1ULL << EnqueueWidth) - 1ULL;
    const uint32_t numFromFetch = in_valid
        ? static_cast<uint32_t>(std::popcount(in_bits.enqEnable & mask36))
        : 0u;
    const uint32_t numTryEnq = numFromFetch;
    const bool in_fire       = in_valid && allowEnq_q;
    const uint32_t numEnq    = in_fire ? numTryEnq : 0u;

    const bool useBypass = (enqPtr == deqPtr) && decodeCanAccept && !resumingVType && !enqHasVSet;

    const uint32_t numValid = Ptr::distanceBetween(enqPtr, deqPtr);
    const bool outputEntriesIsNotFull = !outputEntries_q[MaxDecodeWidth - 1].valid;

    const uint64_t maskBypass = (1ULL << MaxBypassNum) - 1ULL;
    const uint32_t maybeBypassNum = in_valid
        ? static_cast<uint32_t>(std::popcount(in_bits.enqEnable & maskBypass))
        : 0u;
    const uint32_t numBypass = useBypass
        ? std::min<uint32_t>(static_cast<uint32_t>(MaxDecodeWidth), maybeBypassNum)
        : 0u;

    uint32_t numOut = 0;
    if (resumingVType) {
        numOut = 0;
    } else if (decodeCanAccept) {
        numOut = useBypass
            ? numBypass
            : std::min<uint32_t>(static_cast<uint32_t>(MaxDecodeWidth), numValid);
    } else if (outputEntriesIsNotFull) {
        uint32_t room = static_cast<uint32_t>(MaxDecodeWidth) - outputEntriesValidNum;
        numOut = std::min<uint32_t>(room, numValid);
    } else {
        numOut = 0;
    }
    const uint32_t numDeq = numOut;

    const uint32_t nextNumValid   = numValid + numEnq - numDeq;
    const uint32_t nextNumInvalid = static_cast<uint32_t>(IBufferSize) - nextNumValid;
    allowEnq_d = (in_bits.prevInstrCount < nextNumInvalid);

    // Current exception wire
    IBufExceptionEntry currentException{};
    currentException.exceptionType      = in_bits.exceptionType;
    currentException.exceptionCrossPage = in_bits.exceptionCrossPage;
    currentException.isBackendException = in_bits.isBackendException;
    currentException.hasSatpFlush       = in_bits.hasSatpFlush;

    uint64_t exc_mask36 = in_bits.exceptionMask & mask36;
    size_t enqExceptionIndex = (exc_mask36 != 0ULL)
        ? static_cast<size_t>(std::countr_zero(exc_mask36))
        : (EnqueueWidth - 1);

    // Dequeue read stage
    std::array<IBufEntry, NumReadBank> readStage1{};
    for (size_t b = 0; b < NumReadBank; ++b) {
        size_t in_idx = deqInBankPtr_q[b].value;
        readStage1[b] = ibuf_q[b + in_idx * NumReadBank];
    }

    std::array<Valid<IBufEntry>, MaxDecodeWidth> deqEntries{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        deqEntries[i].valid = (i < numDeq) && !useBypass;
        deqEntries[i].bits  = readStage1[deqBankPtrVec_q[i].value];
    }

    // Dequeue exception match
    uint32_t deqHasExceptionOH = 0;
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (i < numDeq && firstException_q.valid && (deqPtrVec_q[i] == firstExceptionIdx_q)) {
            deqHasExceptionOH |= (1u << i);
        }
    }
    const bool deqHasException = (deqHasExceptionOH != 0u);
    const uint32_t deqExceptionOffset = deqHasException
        ? static_cast<uint32_t>(std::countr_zero(deqHasExceptionOH))
        : 0u;

    // Bypass entries
    std::array<Valid<IBufEntry>, MaxDecodeWidth> bypassEntries{};
    std::array<bool, MaxDecodeWidth> bypassExceptionMask{};
    const size_t bankOffset = static_cast<size_t>(enqPtrDup_q[2].value & (NumWriteBank - 1));
    for (size_t idx = 0; idx < MaxDecodeWidth; ++idx) {
        size_t lane = idx + bankOffset;
        bool selValid = (((in_bits.valid >> lane) & 1ULL) != 0ULL) &&
                        (((in_bits.enqEnable >> lane) & 1ULL) != 0ULL);
        bypassEntries[idx].valid = selValid && in_fire && !io_flush;
        bypassEntries[idx].bits  = enqData[lane];
        bypassExceptionMask[idx] = (((in_bits.exceptionMask >> lane) & 1ULL) != 0ULL) && selValid;
    }

    // Non-bypass path: outputEntriesFromDeqNext
    const IBufExceptionEntry zeroExc{};
    std::array<Valid<IBufOutEntry>, MaxDecodeWidth> outFromDeq{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (decodeCanAccept && !resumingVType) {
            outFromDeq[i].valid = deqEntries[i].valid;
            const auto& exc = (deqHasException && i == deqExceptionOffset) ? firstException_q.bits : zeroExc;
            outFromDeq[i].bits = toIBufOutEntry(deqEntries[i].bits, exc);
        } else if (outputEntriesIsNotFull && !resumingVType) {
            if (i < outputEntriesValidNum) {
                outFromDeq[i] = outputEntries_q[i];
            } else {
                uint32_t k = static_cast<uint32_t>(i) - outputEntriesValidNum;
                outFromDeq[i].valid = (k < numDeq);
                const auto& exc = (deqHasException && k == deqExceptionOffset) ? firstException_q.bits : zeroExc;
                outFromDeq[i].bits = toIBufOutEntry(deqEntries[k].bits, exc);
            }
        } else {
            outFromDeq[i] = outputEntries_q[i];
        }
    }

    // Final outputEntriesNext before VTypeGen
    std::array<Valid<IBufOutEntry>, MaxDecodeWidth> outNext{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (decodeCanAccept && !resumingVType && useBypass && in_valid) {
            outNext[i].valid = bypassEntries[i].valid;
            const auto& exc  = bypassExceptionMask[i] ? currentException : zeroExc;
            outNext[i].bits  = toIBufOutEntry(bypassEntries[i].bits, exc);
        } else {
            outNext[i] = outFromDeq[i];
        }
    }

    // VTypeGen combinational & state update
    const bool canUpdateVType = !resumingVType && (decodeCanAccept || outputEntriesIsNotFull);
    std::array<bool, MaxDecodeWidth> vt_in_valid{};
    std::array<uint32_t, MaxDecodeWidth> vt_in_bits{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (resumingVType) {
            vt_in_valid[i] = false;
        } else if (decodeCanAccept) {
            vt_in_valid[i] = outFromDeq[i].valid;
        } else if (outputEntriesIsNotFull) {
            vt_in_valid[i] = (i < outputEntriesValidNum) ? false : ((i - outputEntriesValidNum) < numDeq);
        } else {
            vt_in_valid[i] = false;
        }
        vt_in_bits[i] = outFromDeq[i].bits.inst;
    }

    std::array<bool, MaxDecodeWidth> isVsetiVec{};
    std::array<VTypeVal, MaxDecodeWidth> vtypeNewVec{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        uint32_t inst = vt_in_bits[i];
        bool op_vset = ((inst & 0x7fu) == 0x57u) && (((inst >> 12) & 0x7u) == 0x7u);
        bool is_vseti = vt_in_valid[i] && op_vset &&
                        (((inst >> 31) == 0u) || (((inst >> 30) & 0x3u) == 0x3u));
        bool is_vsetvli = vt_in_valid[i] && op_vset && ((inst >> 31) == 0u);
        isVsetiVec[i]   = is_vseti;
        vtypeNewVec[i]  = evalVsetModule(inst, is_vsetvli);
    }

    std::array<VTypeVal, MaxDecodeWidth> vt_out_vtype{};
    std::array<VTypeVal, MaxDecodeWidth> vt_out_specvtype{};
    VTypeVal running_vt = vtypeSpec_q;
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        vt_out_specvtype[i] = running_vt;
        if (isVsetiVec[i]) {
            running_vt = vtypeNewVec[i];
        }
        vt_out_vtype[i] = running_vt;
    }

    if (io.toIBuf_commitVType_hasVsetvl) {
        vtypeArch_d = io.toIBuf_vsetvlVType;
    } else if (io.toIBuf_commitVType_valid) {
        vtypeArch_d = io.toIBuf_commitVType_bits;
    }

    if (io.toIBuf_commitVType_hasVsetvl) {
        vtypeSpec_d = io.toIBuf_vsetvlVType;
    } else if (io.toIBuf_walkVType_valid) {
        vtypeSpec_d = io.toIBuf_walkVType_bits;
    } else if (io.toIBuf_walkToArchVType) {
        vtypeSpec_d = vtypeArch_q;
    } else if (canUpdateVType) {
        vtypeSpec_d = vt_out_vtype[MaxDecodeWidth - 1];
    }

    // Apply vtype/specvtype onto outNext
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (decodeCanAccept && !resumingVType) {
            outNext[i].bits.vtype     = vt_out_vtype[i];
            outNext[i].bits.specvtype = vt_out_specvtype[i];
        } else if (outputEntriesIsNotFull && !resumingVType) {
            if (i < outputEntriesValidNum) {
                outNext[i].bits.vtype     = outputEntries_q[i].bits.vtype;
                outNext[i].bits.specvtype = outputEntries_q[i].bits.specvtype;
            } else {
                outNext[i].bits.vtype     = vt_out_vtype[i];
                outNext[i].bits.specvtype = vt_out_specvtype[i];
            }
        }
    }
    outputEntries_d = outNext;

    // Enqueue write to banked ibuf
    if (in_fire && !io_flush) {
        for (size_t bank = 0; bank < NumWriteBank; ++bank) {
            for (size_t idx = 0; idx < WriteBankSize; ++idx) {
                size_t pos = bank + idx * NumWriteBank;
                bool matched = false;
                IBufEntry writeEntry{};
                for (size_t j = 0; j < EnqueueWidth / NumWriteBank; ++j) {
                    size_t lane = bank + NumWriteBank * j;
                    bool lv = (((in_bits.valid >> lane) & 1ULL) != 0ULL) &&
                              (((in_bits.enqEnable >> lane) & 1ULL) != 0ULL);
                    if (lv && ifuAlignedEnqPtrVec_q[lane].value == pos) {
                        matched    = true;
                        writeEntry = enqData[lane];
                    }
                }
                bool bypassMatch = false;
                for (size_t k = 0; k < MaxDecodeWidth; ++k) {
                    if (enqPtrVec_q[k].value == pos) {
                        bypassMatch = true;
                        break;
                    }
                }
                bool wen = matched && !(bypassMatch && useBypass);
                if (wen) {
                    ibuf_d[pos] = writeEntry;
                }
            }
        }

        // Enqueue pointer advance
        for (size_t i = 0; i < EnqueueWidth; ++i) {
            enqPtrVec_d[i] = enqPtrVec_q[i] + numTryEnq;
        }
        Ptr nextEnq = enqPtrDup_q[1] + numTryEnq;
        for (size_t i = 0; i < EnqPtrDupNum; ++i) {
            enqPtrDup_d[i] = nextEnq;
        }
        Ptr baseAligned = nextEnq;
        baseAligned.value &= ~static_cast<uint32_t>(NumWriteBank - 1);
        for (size_t i = 0; i < EnqueueWidth; ++i) {
            ifuAlignedEnqPtrVec_d[i] = baseAligned + static_cast<uint32_t>(i);
        }
    }

    // Dequeue pointer next
    std::array<BankPtr, MaxDecodeWidth> deqBankPtrVecNext{};
    std::array<Ptr, MaxDecodeWidth> deqPtrVecNext{};
    std::array<InBankPtr, NumReadBank> deqInBankPtrNext{};
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        deqBankPtrVecNext[i] = deqBankPtrVec_q[i] + numDeq;
        deqPtrVecNext[i]     = deqPtrVec_q[i] + numDeq;
    }
    const uint32_t curDeqBank = deqBankPtrVec_q[0].value;
    for (size_t idx = 0; idx < NumReadBank; ++idx) {
        uint32_t validIdx = (idx >= curDeqBank)
            ? static_cast<uint32_t>(idx - curDeqBank)
            : static_cast<uint32_t>((idx + NumReadBank - curDeqBank) & 0xfu);
        deqInBankPtrNext[idx] = (numOut > validIdx) ? (deqInBankPtr_q[idx] + 1) : deqInBankPtr_q[idx];
    }

    // Exception state update
    bool anyBypassExc = false;
    for (size_t i = 0; i < MaxDecodeWidth; ++i) {
        if (bypassExceptionMask[i]) anyBypassExc = true;
    }
    bool receiveExceptionFire  = in_fire && !io_flush && !firstException_q.valid;
    bool nextFirstHasException = currentException.exceptionType.hasException() &&
                                 (!useBypass || !anyBypassExc);
    if (receiveExceptionFire && nextFirstHasException && (numEnq != 0u)) {
        firstException_d.valid = true;
    }
    if (!firstException_q.valid) {
        firstException_d.bits = currentException;
        firstExceptionIdx_d   = ifuAlignedEnqPtrVec_q[enqExceptionIndex];
    }
    if (deqHasException && !resumingVType && (decodeCanAccept || outputEntriesIsNotFull)) {
        firstException_d.valid = false;
    }

    // Flush vs normal pointer commit
    if (io_flush) {
        allowEnq_d = true;
        for (size_t i = 0; i < EnqueueWidth; ++i) {
            enqPtrVec_d[i]           = Ptr{false, static_cast<uint32_t>(i)};
            ifuAlignedEnqPtrVec_d[i] = Ptr{false, static_cast<uint32_t>(i)};
        }
        for (size_t i = 0; i < EnqPtrDupNum; ++i) {
            enqPtrDup_d[i] = Ptr{false, 0u};
        }
        for (size_t i = 0; i < MaxDecodeWidth; ++i) {
            deqBankPtrVec_d[i] = BankPtr{false, static_cast<uint32_t>(i)};
            deqPtrVec_d[i]     = Ptr{false, static_cast<uint32_t>(i)};
            outputEntries_d[i].valid = false;
        }
        for (size_t i = 0; i < NumReadBank; ++i) {
            deqInBankPtr_d[i] = InBankPtr{false, 0u};
        }
        firstException_d.valid = false;
    } else {
        deqPtrVec_d     = deqPtrVecNext;
        deqInBankPtr_d  = deqInBankPtrNext;
        deqBankPtrVec_d = deqBankPtrVecNext;
    }

    // TopDown 2-stage pipeline
    topdownStages_d[0] = in_bits.topdownInfo;
    topdownStages_d[1] = topdownStages_q[0];
    topdownStages_d[0].backendRedirectOverride(backend_topdown);
    topdownStages_d[1].backendRedirectOverride(backend_topdown);
}

void IBuffer::posedge() {
    if (in_reset) return;
    ibuf_q                = ibuf_d;
    outputEntries_q       = outputEntries_d;
    deqBankPtrVec_q       = deqBankPtrVec_d;
    deqInBankPtr_q        = deqInBankPtr_d;
    deqPtrVec_q           = deqPtrVec_d;
    enqPtrVec_q           = enqPtrVec_d;
    enqPtrDup_q           = enqPtrDup_d;
    ifuAlignedEnqPtrVec_q = ifuAlignedEnqPtrVec_d;
    allowEnq_q            = allowEnq_d;
    firstExceptionIdx_q   = firstExceptionIdx_d;
    firstException_q      = firstException_d;
    vtypeSpec_q           = vtypeSpec_d;
    vtypeArch_q           = vtypeArch_d;
    topdownStages_q       = topdownStages_d;
}

bool IBuffer::push(const Instruction& inst) {
    if (in_reset || !canAccept(1)) return false;
    buffer[head.value] = inst;
    buffer[head.value].valid = true;
    head = head + 1;
    return true;
}

size_t IBuffer::pop(std::array<Instruction, MaxDecodeWidth>& out_insts, size_t max_count) {
    if (in_reset || isEmpty()) return 0;
    size_t popped = 0;
    while (popped < max_count && !isEmpty()) {
        out_insts[popped] = buffer[tail.value];
        buffer[tail.value].valid = false;
        tail = tail + 1;
        popped++;
    }
    return popped;
}

void IBuffer::flush() {
    head = Ptr{};
    tail = Ptr{};
    for (auto& inst : buffer) {
        inst.valid = false;
    }
}

} // namespace gem5::kmhv3
