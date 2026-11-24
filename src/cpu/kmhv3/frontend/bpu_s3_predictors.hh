#ifndef __CPU_KMHV3_FRONTEND_BPU_S3_PREDICTORS_HH__
#define __CPU_KMHV3_FRONTEND_BPU_S3_PREDICTORS_HH__

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/bpu_s1_predictors.hh"

namespace gem5::kmhv3 {

// Small Chisel Queue(entries=4, pipe=true, flow=true, optional flush)
template <typename T, size_t Cap = 4>
struct PipeFlowQueue {
    std::array<T, Cap> ram_q{}, ram_d{};
    CircularQueuePtr<Cap> enq_q{}, enq_d{}, deq_q{}, deq_d{};

    void reset() noexcept { ram_q = ram_d = {}; enq_q = enq_d = deq_q = deq_d = {}; }

    [[nodiscard]] bool empty() const noexcept { return CircularQueuePtr<Cap>::isEmpty(enq_q, deq_q); }
    [[nodiscard]] bool full() const noexcept  { return CircularQueuePtr<Cap>::isFull(enq_q, deq_q); }

    [[nodiscard]] Valid<T> peekDeq(bool enq_valid, const T& enq_bits) const noexcept {
        if (!empty()) return {true, ram_q[deq_q.value]};
        if (enq_valid) return {true, enq_bits}; // flow = true
        return {false, T{}};
    }

    void eval(bool enq_valid, const T& enq_bits, bool deq_ready, bool flush = false) noexcept {
        ram_d = ram_q; enq_d = enq_q; deq_d = deq_q;
        bool is_empty = empty();
        bool deq_valid = !is_empty || enq_valid;
        bool do_deq = !is_empty && deq_ready;
        bool enq_ready = !full() || deq_ready; // pipe = true
        bool flow_bypass = is_empty && enq_valid && deq_ready;
        bool do_enq = enq_valid && enq_ready && !flow_bypass;
        (void)deq_valid;
        if (do_enq) {
            ram_d[enq_q.value] = enq_bits;
            enq_d = enq_q + 1u;
        }
        if (do_deq) {
            deq_d = deq_q + 1u;
        }
        if (flush) {
            enq_d = deq_d = {};
        }
    }

    void posedge() noexcept { ram_q = ram_d; enq_q = enq_d; deq_q = deq_d; }
};

// =============================================================================
// 9. MainBtbPredictor (MainBtb.scala + AlignBank + InternalBank + Replacer)
// =============================================================================
class MainBtbPredictor {
public:
    static constexpr size_t NumAlignBanks    = 2;
    static constexpr size_t NumInternalBanks = 4;
    static constexpr size_t NumSets          = 256;
    static constexpr size_t NumWay           = 4;
    static constexpr size_t TagW             = 16;
    static constexpr size_t TargetW          = 20;

    struct Entry {
        uint16_t tag = 0;
        BranchAttribute attribute{};
        uint8_t position = 0; // 4 bits
        uint8_t targetCarry = 0;
        uint32_t targetLowerBits = 0;
        [[nodiscard]] bool valid() const noexcept { return !attribute.isNone(); }
        constexpr bool operator==(const Entry& o) const noexcept {
            return tag == o.tag && attribute == o.attribute && position == o.position &&
                   targetCarry == o.targetCarry && targetLowerBits == o.targetLowerBits;
        }
    };

    struct EntryWriteReq {
        uint8_t setIdx = 0;
        Entry entry{};
        constexpr bool operator==(const EntryWriteReq& o) const noexcept {
            return setIdx == o.setIdx && entry == o.entry;
        }
    };

    struct CtrWriteReq {
        uint8_t setIdx = 0;
        uint8_t wayMask = 0;
        std::array<uint8_t, NumWay> counters{};
    };

    struct InternalBank {
        std::array<std::array<Entry, NumSets>, NumWay> entrySram{};
        std::array<Entry, NumWay> entryHold_q{}, entryHold_d{};
        std::array<std::array<uint8_t, NumWay>, NumSets> ctrSram{};
        std::array<uint8_t, NumWay> ctrHold_q{}, ctrHold_d{};

        BpuSimpleWriteBuffer<EntryWriteReq, 4, NumWay> entryWBuf{};
        PipeFlowQueue<CtrWriteReq, 4> ctrWBuf{};

        std::array<bool, NumWay> bufWriteValid_q{}, bufWriteValid_d{};
        std::array<EntryWriteReq, NumWay> bufWriteBits_q{}, bufWriteBits_d{};

        std::array<bool, NumWay> entryWen{};
        std::array<uint8_t, NumWay> entryWSet{};
        std::array<Entry, NumWay> entryWData{};

        bool ctrWen = false;
        uint8_t ctrWSet = 0, ctrWWayMask = 0;
        std::array<uint8_t, NumWay> ctrWData{};
    };

    struct AlignBank {
        std::array<InternalBank, NumInternalBanks> ibanks{};
        std::array<uint8_t, NumSets> lruState_q{}, lruState_d{};
        uint8_t trainStateReg_q = 0, trainStateReg_d = 0;

        uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
        uint8_t s1_posHigh_q = 0, s1_posHigh_d = 0;
        bool s1_crossPage_q = false, s1_crossPage_d = false;
        uint8_t s1_ibankMask_q = 0, s1_ibankMask_d = 0;

        uint64_t s2_startPc_q = 0, s2_startPc_d = 0;
        uint8_t s2_posHigh_q = 0, s2_posHigh_d = 0;
        bool s2_crossPage_q = false, s2_crossPage_d = false;
        uint8_t s2_ibankMask_q = 0, s2_ibankMask_d = 0;
        std::array<Entry, NumWay> s2_rawEntries_q{}, s2_rawEntries_d{};
        std::array<uint8_t, NumWay> s2_rawCtrs_q{}, s2_rawCtrs_d{};

        uint8_t t1_victimMask_q = 0, t1_victimMask_d = 0;
    };

private:
    std::array<AlignBank, NumAlignBanks> abanks{};
    bool t1_fire_q = false, t1_fire_d = false;
    BpuTrainBundle t1_train_q{}, t1_train_d{};
    uint8_t t1_rotator_q = 0, t1_rotator_d = 0;
    std::array<uint64_t, NumAlignBanks> t1_startPcVec_q{}, t1_startPcVec_d{};

    std::array<Valid<BpuPred>, 8> cur_result{};
    std::array<std::array<MainBtbMetaEntry, 4>, 2> cur_meta{};
    std::array<uint8_t, 8> cur_s1_positions{};

    // AddrField: alignOffset[4:0], alignBankIdx[5], internalBankIdx[7:6], setIdx[15:8], tag[31:16]
    // replacerSetIdx: [13:6]
    static inline uint8_t getSetIdx(uint64_t pc) noexcept      { return static_cast<uint8_t>((pc >> 8) & 0xffu); }
    static inline uint8_t getReplSetIdx(uint64_t pc) noexcept  { return static_cast<uint8_t>((pc >> 6) & 0xffu); }
    static inline uint8_t getIBankIdx(uint64_t pc) noexcept    { return static_cast<uint8_t>((pc >> 6) & 0x3u); }
    static inline uint16_t getTag(uint64_t pc) noexcept        { return static_cast<uint16_t>((pc >> 16) & 0xffffu); }
    static inline uint32_t getTgtLow(uint64_t tgt) noexcept    { return static_cast<uint32_t>((tgt >> 1) & maskBits(TargetW)); }

public:
    void reset() noexcept {
        for (auto& ab : abanks) {
            ab = AlignBank{};
            for (auto& ib : ab.ibanks) {
                ib.entryWBuf.reset();
                ib.ctrWBuf.reset();
            }
        }
        t1_fire_q = t1_fire_d = false;
        t1_train_q = t1_train_d = {};
        t1_rotator_q = t1_rotator_d = 0;
        t1_startPcVec_q = t1_startPcVec_d = {};
        cur_result = {}; cur_meta = {}; cur_s1_positions = {};
    }

    // Phase A: S1 positions & S2 predictions/metas (purely from _q registers!)
    void evalOutputs() noexcept {
        for (size_t a = 0; a < NumAlignBanks; ++a) {
            const auto& ab = abanks[a];
            std::array<Entry, NumWay> s1_rawE{};
            for (size_t b = 0; b < NumInternalBanks; ++b) {
                if ((ab.s1_ibankMask_q >> b) & 1u) s1_rawE = ab.ibanks[b].entryHold_q;
            }
            for (size_t w = 0; w < NumWay; ++w) {
                cur_s1_positions[a * NumWay + w] =
                    static_cast<uint8_t>(((ab.s1_posHigh_q & 1u) << 4) | (s1_rawE[w].position & 0xfu));
            }

            uint16_t s2_tag   = getTag(ab.s2_startPc_q);
            uint8_t s2_alOff  = getAlignedInstOffset(ab.s2_startPc_q) & 0xfu;
            for (size_t w = 0; w < NumWay; ++w) {
                const Entry& e  = ab.s2_rawEntries_q[w];
                uint8_t c       = ab.s2_rawCtrs_q[w] & 0x3u;
                bool rawHit     = e.valid() && (e.tag == s2_tag);
                bool hit        = rawHit && (e.position >= s2_alOff) && !ab.s2_crossPage_q;
                uint8_t fullPos = static_cast<uint8_t>(((ab.s2_posHigh_q & 1u) << 4) | (e.position & 0xfu));

                auto& pr = cur_result[a * NumWay + w];
                pr.valid            = hit;
                pr.bits.cfiPosition = fullPos;
                pr.bits.target      = TargetCarryHelper::getFullTarget(
                    ab.s2_startPc_q, e.targetLowerBits, TargetW, true, e.targetCarry);
                pr.bits.attribute   = e.attribute;
                pr.bits.taken       = BpuCtr::isPos(c, 2);

                auto& me = cur_meta[a][w];
                me.rawHit    = rawHit;
                me.position  = fullPos;
                me.attribute = e.attribute;
                me.counter   = c;
            }
        }
    }

    [[nodiscard]] const std::array<Valid<BpuPred>, 8>& result() const noexcept { return cur_result; }
    [[nodiscard]] const std::array<std::array<MainBtbMetaEntry, 4>, 2>& meta() const noexcept { return cur_meta; }
    [[nodiscard]] const std::array<uint8_t, 8>& s1Positions() const noexcept { return cur_s1_positions; }

    // Phase B: S0/S1/S2 + T0/T1 + SRAM & WriteBuffers
    void evalFull(bool enable, bool sramResetDone, uint64_t s0_startPc, const BpuStageCtrl& sc,
                  const BpuTrainBundle& train, const Valid<BranchInfoBundle>& mispredBr) noexcept {
        bool m_s0_fire = sc.s0_fire && enable;
        bool m_s1_fire = sc.s1_fire && enable;
        bool m_s2_fire = sc.s2_fire && enable;
        bool m_t0_fire = sc.t0_fire && enable;
        bool m_t1_fire = t1_fire_q && enable;

        uint8_t s0_rot = getAlignBankIndex(s0_startPc);
        std::array<uint64_t, 2> rawS0Pc{
            maskGuardedPc(s0_startPc),
            maskGuardedPc(getAlignedPc(s0_startPc + FrontendParams::FetchBlockAlignSize))
        };
        std::array<uint64_t, 2> s0_pcVec = s0_rot ? std::array<uint64_t, 2>{rawS0Pc[1], rawS0Pc[0]} : rawS0Pc;
        std::array<uint8_t, 2> s0_posHigh = s0_rot ? std::array<uint8_t, 2>{1u, 0u} : std::array<uint8_t, 2>{0u, 1u};

        uint8_t t0_rot = getAlignBankIndex(train.startPc);
        std::array<uint64_t, 2> rawT0Pc{
            maskPc(train.startPc),
            maskPc(getAlignedPc(train.startPc + FrontendParams::FetchBlockAlignSize))
        };
        std::array<uint64_t, 2> t0_pcVec = t0_rot ? std::array<uint64_t, 2>{rawT0Pc[1], rawT0Pc[0]} : rawT0Pc;

        t1_fire_d = m_t0_fire;
        if (m_t0_fire) {
            t1_train_d      = train;
            t1_rotator_d    = t0_rot;
            t1_startPcVec_d = t0_pcVec;
        } else {
            t1_train_d      = t1_train_q;
            t1_rotator_d    = t1_rotator_q;
            t1_startPcVec_d = t1_startPcVec_q;
        }

        // t1_mispredictInfo in t1_train_q
        Valid<BranchInfoBundle> t1_misInfo{};
        for (size_t i = 0; i < 8; ++i) {
            if (t1_train_q.branches[i].valid && t1_train_q.branches[i].bits.mispredict) {
                t1_misInfo.valid = true;
                t1_misInfo.bits  = t1_train_q.branches[i].bits;
                break;
            }
        }
        (void)mispredBr;
        uint8_t t1_wAlignIdx = (t1_misInfo.bits.cfiPosition >> 4) & 1u;
        std::array<bool, 2> rawWMask{t1_wAlignIdx == 0u, t1_wAlignIdx == 1u};
        std::array<bool, 2> t1_wAlignMask = t1_rotator_q
            ? std::array<bool, 2>{rawWMask[1], rawWMask[0]}
            : rawWMask;

        for (size_t a = 0; a < NumAlignBanks; ++a) {
            auto& ab = abanks[a];
            ab.lruState_d      = ab.lruState_q;
            ab.trainStateReg_d = ab.trainStateReg_q;
            ab.s1_startPc_d    = ab.s1_startPc_q;
            ab.s1_posHigh_d    = ab.s1_posHigh_q;
            ab.s1_crossPage_d  = ab.s1_crossPage_q;
            ab.s1_ibankMask_d  = ab.s1_ibankMask_q;
            ab.s2_startPc_d    = ab.s2_startPc_q;
            ab.s2_posHigh_d    = ab.s2_posHigh_q;
            ab.s2_crossPage_d  = ab.s2_crossPage_q;
            ab.s2_ibankMask_d  = ab.s2_ibankMask_q;
            ab.s2_rawEntries_d = ab.s2_rawEntries_q;
            ab.s2_rawCtrs_d    = ab.s2_rawCtrs_q;
            ab.t1_victimMask_d = ab.t1_victimMask_q;

            uint64_t a_s0_pc   = s0_pcVec[a];
            bool a_s0_cross    = (((a_s0_pc >> FrontendParams::PageOffsetWidth) ^
                                   (s0_startPc >> FrontendParams::PageOffsetWidth)) & 1ULL) != 0ULL;
            uint8_t a_s0_set   = getSetIdx(a_s0_pc);
            uint8_t a_s0_ibIdx = getIBankIdx(a_s0_pc);
            uint8_t a_s0_ibMask = static_cast<uint8_t>(1u << a_s0_ibIdx);

            if (m_s0_fire) {
                ab.s1_startPc_d   = a_s0_pc;
                ab.s1_posHigh_d   = s0_posHigh[a];
                ab.s1_crossPage_d = a_s0_cross;
                ab.s1_ibankMask_d = a_s0_ibMask;
            }

            std::array<Entry, NumWay> s1_rawE{};
            std::array<uint8_t, NumWay> s1_rawC{};
            for (size_t b = 0; b < NumInternalBanks; ++b) {
                if ((ab.s1_ibankMask_q >> b) & 1u) {
                    s1_rawE = ab.ibanks[b].entryHold_q;
                    s1_rawC = ab.ibanks[b].ctrHold_q;
                }
            }
            if (m_s1_fire) {
                ab.s2_startPc_d    = ab.s1_startPc_q;
                ab.s2_posHigh_d    = ab.s1_posHigh_q;
                ab.s2_crossPage_d  = ab.s1_crossPage_q;
                ab.s2_ibankMask_d  = ab.s1_ibankMask_q;
                ab.s2_rawEntries_d = s1_rawE;
                ab.s2_rawCtrs_d    = s1_rawC;
            }

            // S2 multi-hit mask
            uint8_t s2_mhMask = 0;
            for (size_t i = 0; i < NumWay; ++i) {
                for (size_t j = i + 1; j < NumWay; ++j) {
                    if (cur_result[a * NumWay + i].valid && cur_result[a * NumWay + j].valid &&
                        (ab.s2_rawEntries_q[i].position == ab.s2_rawEntries_q[j].position)) {
                        s2_mhMask |= static_cast<uint8_t>(1u << j);
                    }
                }
            }
            if (s2_mhMask != 0u) s2_mhMask = static_cast<uint8_t>(1u << std::countr_zero(s2_mhMask));
            uint8_t s2_setIdx = getSetIdx(ab.s2_startPc_q);

            // T1 write computation
            uint64_t t1_pc      = t1_startPcVec_q[a];
            uint8_t t1_setIdx   = getSetIdx(t1_pc);
            uint8_t t1_ibIdx    = getIBankIdx(t1_pc);
            uint8_t t1_ibMask   = static_cast<uint8_t>(1u << t1_ibIdx);
            const auto& t1_meta = t1_train_q.meta.mbtb[a];

            uint8_t t1_hitMask = 0;
            BranchAttribute hitAttr{};
            for (size_t w = 0; w < NumWay; ++w) {
                if (t1_meta[w].hit(t1_misInfo.bits.cfiPosition) && t1_hitMask == 0u) {
                    t1_hitMask = static_cast<uint8_t>(1u << w);
                    hitAttr    = t1_meta[w].attribute;
                }
            }
            bool t1_hit = (t1_hitMask != 0u);
            bool t1_entryNeedWrite = t1_wAlignMask[a] && t1_misInfo.valid &&
                (!t1_hit || t1_misInfo.bits.attribute.needIttage() || !(t1_misInfo.bits.attribute == hitAttr));
            uint8_t t1_entryWayMask = t1_hit ? t1_hitMask : ab.t1_victimMask_q;

            Entry t1_entry{};
            t1_entry.tag             = getTag(t1_pc);
            t1_entry.attribute       = t1_misInfo.bits.attribute;
            t1_entry.position        = t1_misInfo.bits.cfiPosition & 0xfu;
            t1_entry.targetLowerBits = getTgtLow(t1_misInfo.bits.target);
            t1_entry.targetCarry     = TargetCarryHelper::getCarry(t1_pc, t1_misInfo.bits.target, TargetW);

            std::array<uint8_t, NumWay> t1_newCtrs{};
            uint8_t t1_ctrWayMask = 0;
            uint8_t t1_actualTakenMask = 0;
            for (size_t w = 0; w < NumWay; ++w) {
                bool condHit = false, actualTk = false, rawTkHit = false;
                for (size_t k = 0; k < 8; ++k) {
                    const auto& br = t1_train_q.branches[k];
                    if (br.valid && br.bits.attribute.isConditional() && t1_meta[w].position == br.bits.cfiPosition) {
                        condHit  = true;
                        actualTk |= br.bits.taken;
                    }
                    if (br.valid && t1_meta[w].position == br.bits.cfiPosition && t1_meta[w].rawHit && br.bits.taken) {
                        rawTkHit = true;
                    }
                }
                bool overridden = t1_entryNeedWrite && (((t1_entryWayMask >> w) & 1u) != 0u);
                if (overridden || condHit) t1_ctrWayMask |= static_cast<uint8_t>(1u << w);
                t1_newCtrs[w] = overridden ? 2u : static_cast<uint8_t>(BpuCtr::update(t1_meta[w].counter, 2, actualTk));
                if (rawTkHit) t1_actualTakenMask |= static_cast<uint8_t>(1u << w);
            }
            uint8_t t1_actualTakenOH = (t1_actualTakenMask != 0u)
                ? static_cast<uint8_t>(1u << std::countr_zero(t1_actualTakenMask)) : 0u;

            // MainBtbReplacer (TrueLRU4)
            uint8_t t1_replSet   = getReplSetIdx(t1_pc);
            bool t1_touchValid   = m_t1_fire && (t1_entryNeedWrite || (t1_actualTakenMask != 0u));
            uint8_t t1_touchMask = t1_entryNeedWrite ? t1_entryWayMask : t1_actualTakenOH;
            uint8_t t1_touchWay  = (t1_touchMask != 0u) ? static_cast<uint8_t>(std::countr_zero(t1_touchMask)) : 0u;
            uint8_t trainNextSt  = t1_touchValid
                ? TrueLRU4::getNextState(ab.trainStateReg_q, t1_touchWay)
                : ab.trainStateReg_q;
            if (t1_touchValid) ab.lruState_d[t1_replSet] = trainNextSt;

            uint8_t t0_replSet = getReplSetIdx(t0_pcVec[a]);
            uint8_t trainSt    = (t1_touchValid && (t1_replSet == t0_replSet)) ? trainNextSt : ab.lruState_q[t0_replSet];
            uint8_t t0_victim  = static_cast<uint8_t>(1u << TrueLRU4::getVictim(trainSt));
            if (m_t0_fire) {
                ab.trainStateReg_d = trainSt;
                ab.t1_victimMask_d = t0_victim;
            }

            // InternalBanks
            for (size_t b = 0; b < NumInternalBanks; ++b) {
                auto& ib = ab.ibanks[b];
                ib.entryHold_d     = ib.entryHold_q;
                ib.ctrHold_d       = ib.ctrHold_q;
                ib.bufWriteValid_d = ib.bufWriteValid_q;
                ib.bufWriteBits_d  = ib.bufWriteBits_q;
                ib.entryWen.fill(false);
                ib.ctrWen = false;

                bool rValid = m_s0_fire && (((a_s0_ibMask >> b) & 1u) != 0u);
                if (sramResetDone && rValid) {
                    for (size_t w = 0; w < NumWay; ++w) ib.entryHold_d[w] = ib.entrySram[w][a_s0_set];
                    ib.ctrHold_d = ib.ctrSram[a_s0_set];
                }

                bool weReqValid = m_t1_fire && t1_entryNeedWrite && (((t1_ibMask >> b) & 1u) != 0u);
                bool flReqValid = m_s2_fire && (s2_mhMask != 0u) && (((ab.s2_ibankMask_q >> b) & 1u) != 0u);
                bool conflict   = weReqValid && (t1_setIdx == s2_setIdx) && (t1_entry.tag == 0u);

                std::array<Valid<EntryWriteReq>, NumWay> wbIn{};
                std::array<bool, NumWay> wbReady{};
                for (size_t w = 0; w < NumWay; ++w) {
                    wbIn[w].valid = ib.bufWriteValid_q[w];
                    wbIn[w].bits  = ib.bufWriteBits_q[w];

                    Valid<EntryWriteReq> rd = ib.entryWBuf.peekRead(w);
                    wbReady[w] = sramResetDone && !rValid;
                    if (rd.valid && wbReady[w]) {
                        ib.entryWen[w]   = true;
                        ib.entryWSet[w]  = rd.bits.setIdx;
                        ib.entryWData[w] = rd.bits.entry;
                    }

                    bool wv = weReqValid && (((t1_entryWayMask >> w) & 1u) != 0u);
                    bool fv = flReqValid && (((s2_mhMask >> w) & 1u) != 0u) && !conflict;
                    bool v  = wv || fv;
                    ib.bufWriteValid_d[w] = v;
                    if (v) {
                        ib.bufWriteBits_d[w].setIdx = wv ? t1_setIdx : s2_setIdx;
                        ib.bufWriteBits_d[w].entry  = wv ? t1_entry  : Entry{};
                    }
                }
                ib.entryWBuf.eval(wbIn, wbReady, false,
                    [](const EntryWriteReq& x, const EntryWriteReq& y) {
                        return x.setIdx == y.setIdx && x.entry.tag == y.entry.tag && x.entry.position == y.entry.position;
                    },
                    [](const EntryWriteReq&, const EntryWriteReq& y, size_t) { return y; });

                bool wcValid = m_t1_fire && (t1_ctrWayMask != 0u) && (((t1_ibMask >> b) & 1u) != 0u);
                CtrWriteReq wcBits{t1_setIdx, t1_ctrWayMask, t1_newCtrs};
                Valid<CtrWriteReq> ctrDeq = ib.ctrWBuf.peekDeq(wcValid, wcBits);
                bool ctrDeqReady = sramResetDone && !rValid;
                if (ctrDeq.valid && ctrDeqReady) {
                    ib.ctrWen      = true;
                    ib.ctrWSet     = ctrDeq.bits.setIdx;
                    ib.ctrWWayMask = ctrDeq.bits.wayMask;
                    ib.ctrWData    = ctrDeq.bits.counters;
                }
                ib.ctrWBuf.eval(wcValid, wcBits, ctrDeqReady, false);
            }
        }
    }

    void posedge() noexcept {
        for (auto& ab : abanks) {
            ab.lruState_q      = ab.lruState_d;
            ab.trainStateReg_q = ab.trainStateReg_d;
            ab.s1_startPc_q    = ab.s1_startPc_d;
            ab.s1_posHigh_q    = ab.s1_posHigh_d;
            ab.s1_crossPage_q  = ab.s1_crossPage_d;
            ab.s1_ibankMask_q  = ab.s1_ibankMask_d;
            ab.s2_startPc_q    = ab.s2_startPc_d;
            ab.s2_posHigh_q    = ab.s2_posHigh_d;
            ab.s2_crossPage_q  = ab.s2_crossPage_d;
            ab.s2_ibankMask_q  = ab.s2_ibankMask_d;
            ab.s2_rawEntries_q = ab.s2_rawEntries_d;
            ab.s2_rawCtrs_q    = ab.s2_rawCtrs_d;
            ab.t1_victimMask_q = ab.t1_victimMask_d;
            for (auto& ib : ab.ibanks) {
                for (size_t w = 0; w < NumWay; ++w) {
                    if (ib.entryWen[w]) ib.entrySram[w][ib.entryWSet[w]] = ib.entryWData[w];
                }
                if (ib.ctrWen) {
                    for (size_t w = 0; w < NumWay; ++w) {
                        if ((ib.ctrWWayMask >> w) & 1u) ib.ctrSram[ib.ctrWSet][w] = ib.ctrWData[w];
                    }
                }
                ib.entryHold_q     = ib.entryHold_d;
                ib.ctrHold_q       = ib.ctrHold_d;
                ib.bufWriteValid_q = ib.bufWriteValid_d;
                ib.bufWriteBits_q  = ib.bufWriteBits_d;
                ib.entryWBuf.posedge();
                ib.ctrWBuf.posedge();
            }
        }
        t1_fire_q       = t1_fire_d;
        t1_train_q      = t1_train_d;
        t1_rotator_q    = t1_rotator_d;
        t1_startPcVec_q = t1_startPcVec_d;
    }
};


// =============================================================================
// 10. TagePredictor (Tage.scala + TageTable.scala: 8 tables x 4 banks x 512 x 2)
// =============================================================================
class TagePredictor {
public:
    static constexpr size_t NumTables = 8;
    static constexpr size_t NumBanks  = 4;
    static constexpr size_t NumSets   = 512;
    static constexpr size_t NumWays   = 2;
    static constexpr size_t TagW      = 13;
    static constexpr std::array<size_t, NumTables> HistLens{4, 9, 17, 29, 56, 109, 211, 397};

    struct Entry {
        bool valid = false;
        uint16_t tag = 0;     // 13 bits
        uint8_t takenCtr = 0; // 3 bits (0..7)
        constexpr bool operator==(const Entry& o) const noexcept {
            return valid == o.valid && tag == o.tag && takenCtr == o.takenCtr;
        }
    };

    struct EntryWReq {
        uint16_t setIdx = 0;
        Entry entry{};
        constexpr bool operator==(const EntryWReq& o) const noexcept {
            return setIdx == o.setIdx && entry == o.entry;
        }
    };

    struct UsefulWReq {
        uint16_t setIdx = 0;
        uint8_t usefulCtr = 0;
    };

    struct ReadResp {
        std::array<Entry, NumWays> entries{};
        std::array<uint8_t, NumWays> usefulCtrs{};
    };

    struct FoldedHist {
        uint16_t forIdx = 0;
        uint16_t forTag0 = 0;
        uint16_t forTag1 = 0;
    };

    struct TrainInfo {
        bool valid = false;
        bool hasProvider = false;
        bool useProvider = false;
        uint8_t providerTableOH = 0;
        uint8_t providerWayOH = 0;
        Entry providerEntry{};
        uint8_t providerOldUsefulCtr = 0;
        uint8_t providerNewUsefulCtr = 0;

        bool hasAlt = false;
        bool useAlt = false;
        uint8_t altTableOH = 0;
        uint8_t altWayOH = 0;
        Entry altEntry{};
        uint8_t altOldUsefulCtr = 0;

        bool needAllocate = false;
        bool needUpdateProviderCtr = false;
        bool needUpdateProviderUseful = false;
        bool needUpdateAltCtr = false;

        bool incUseAltOnNa = false;
        bool decUseAltOnNa = false;
        uint8_t useAltOnNaIdx = 0;

        bool finalPred = false;
        bool actualTaken = false;
    };

    struct TableState {
        std::array<std::array<std::array<Entry, NumSets>, NumWays>, NumBanks> entrySram{};
        std::array<std::array<std::array<uint8_t, NumSets>, NumWays>, NumBanks> usefulSram{};

        std::array<std::array<Entry, NumWays>, NumBanks> entryRData_q{}, entryRData_d{};
        std::array<std::array<uint8_t, NumWays>, NumBanks> usefulRData_q{}, usefulRData_d{};

        std::array<BpuSimpleWriteBuffer<EntryWReq, 4, NumWays>, NumBanks> entryWBuf{};
        std::array<std::array<PipeFlowQueue<UsefulWReq, 4>, NumWays>, NumBanks> usefulWBuf{};

        std::array<uint16_t, NumBanks> usefulResetSet_q{}, usefulResetSet_d{};
        std::array<bool, NumBanks> usefulResetInFlight_q{}, usefulResetInFlight_d{};

        bool wReqValid_q = false, wReqValid_d = false;
        uint16_t wReqSet_q = 0, wReqSet_d = 0;
        uint8_t wReqBankMask_q = 0, wReqBankMask_d = 0;
        uint8_t wReqWayMask_q = 0, wReqWayMask_d = 0;
        std::array<bool, NumWays> wReqEntryEn_q{}, wReqEntryEn_d{};
        std::array<bool, NumWays> wReqUsefulEn_q{}, wReqUsefulEn_d{};
        std::array<bool, NumWays> wReqTakenMask_q{}, wReqTakenMask_d{};
        std::array<Entry, NumWays> wReqEntries_q{}, wReqEntries_d{};
        std::array<uint8_t, NumWays> wReqUsefuls_q{}, wReqUsefuls_d{};

        std::array<uint8_t, 2> readBankMaskNext_q{}, readBankMaskNext_d{};
        std::array<bool, 2> readDuringResetNext_q{}, readDuringResetNext_d{};

        std::array<std::array<bool, NumWays>, NumBanks> entryWen{};
        std::array<std::array<uint16_t, NumWays>, NumBanks> entryWSet{};
        std::array<std::array<Entry, NumWays>, NumBanks> entryWData{};

        std::array<std::array<bool, NumWays>, NumBanks> usefulWen{};
        std::array<std::array<uint16_t, NumWays>, NumBanks> usefulWSet{};
        std::array<std::array<uint8_t, NumWays>, NumBanks> usefulWData{};
    };

private:
    std::array<TableState, NumTables> tables{};
    std::array<uint8_t, 16> useAltOnNa_q{}, useAltOnNa_d{};
    uint8_t usefulResetCtr_q = 0, usefulResetCtr_d = 0;
    bool usefulResetInFlight_q = false, usefulResetInFlight_d = false;
    MaxPeriodLfsr15 lfsr{};

    // Predict pipeline regs
    bool s0_fireReg_q = false, s0_fireReg_d = false;
    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
    std::array<FoldedHist, NumTables> s1_fh_q{}, s1_fh_d{};
    std::array<ReadResp, NumTables> s1_holdResp_q{}, s1_holdResp_d{};

    uint64_t s2_startPc_q = 0, s2_startPc_d = 0;
    std::array<std::array<uint16_t, NumTables>, 8> s2_tag_q{}, s2_tag_d{};
    std::array<ReadResp, NumTables> s2_readResp_q{}, s2_readResp_d{};

    // Train pipeline regs (t1, t2, t3)
    bool t1_fire_q = false, t1_fire_d = false;
    uint64_t t1_startPc_q = 0, t1_startPc_d = 0;
    std::array<Valid<BranchInfoBundle>, 8> t1_branches_q{}, t1_branches_d{};
    std::array<uint16_t, NumTables> t1_setIdx_q{}, t1_setIdx_d{};
    uint8_t t1_bankMask_q = 0, t1_bankMask_d = 0;
    bool t1_useMeta_q = false, t1_useMeta_d = false;
    std::array<TageMetaEntry, 8> t1_meta_q{}, t1_meta_d{};
    std::array<uint8_t, 8> t1_baseCtr_q{}, t1_baseCtr_d{};
    std::array<bool, 8> t1_mbtbHit_q{}, t1_mbtbHit_d{};
    std::array<FoldedHist, NumTables> t1_fh_q{}, t1_fh_d{};

    bool t2_fire_q = false, t2_fire_d = false;
    uint64_t t2_startPc_q = 0, t2_startPc_d = 0;
    std::array<Valid<BranchInfoBundle>, 8> t2_branches_q{}, t2_branches_d{};
    std::array<uint16_t, NumTables> t2_setIdx_q{}, t2_setIdx_d{};
    uint8_t t2_bankMask_q = 0, t2_bankMask_d = 0;
    std::array<uint16_t, NumTables> t2_rawTag_q{}, t2_rawTag_d{};
    std::array<ReadResp, NumTables> t2_readResp_q{}, t2_readResp_d{};
    bool t2_useMeta_q = false, t2_useMeta_d = false;
    std::array<TageMetaEntry, 8> t2_meta_q{}, t2_meta_d{};
    std::array<uint8_t, 8> t2_baseCtr_q{}, t2_baseCtr_d{};
    std::array<bool, 8> t2_mbtbHit_q{}, t2_mbtbHit_d{};

    bool t3_fire_q = false, t3_fire_d = false;
    uint64_t t3_startPc_q = 0, t3_startPc_d = 0;
    std::array<Valid<BranchInfoBundle>, 8> t3_branches_q{}, t3_branches_d{};
    std::array<uint16_t, NumTables> t3_setIdx_q{}, t3_setIdx_d{};
    uint8_t t3_bankMask_q = 0, t3_bankMask_d = 0;
    std::array<uint16_t, NumTables> t3_rawTag_q{}, t3_rawTag_d{};
    std::array<ReadResp, NumTables> t3_readResp_q{}, t3_readResp_d{};
    bool t3_useMeta_q = false, t3_useMeta_d = false;
    std::array<bool, 8> t3_mbtbHit_q{}, t3_mbtbHit_d{};
    std::array<TrainInfo, 8> t3_trainInfo_q{}, t3_trainInfo_d{};

    std::array<Valid<bool>, 8> cur_predTaken{};
    std::array<Valid<uint8_t>, 8> cur_toScCtr{};
    std::array<TageMetaEntry, 8> cur_meta{};
    bool cur_trainReady = true;

    static inline uint8_t getBankIdx(uint64_t pc) noexcept   { return static_cast<uint8_t>((pc >> 1) & 0x3u); }
    static inline uint16_t getSetBase(uint64_t pc) noexcept  { return static_cast<uint16_t>((pc >> 3) & 0x1ffu); }
    static inline uint16_t getTagBase(uint64_t pc) noexcept  { return static_cast<uint16_t>((pc >> 12) & 0x1fffu); }

    static inline std::array<FoldedHist, NumTables> computeFolded(const PhrBits& phr) noexcept {
        std::array<FoldedHist, NumTables> out{};
        for (size_t t = 0; t < NumTables; ++t) {
            size_t h = HistLens[t];
            out[t].forIdx  = static_cast<uint16_t>(phr.foldHist(std::min<size_t>(h, 9), h) & 0x1ffu);
            out[t].forTag0 = static_cast<uint16_t>(phr.foldHist(std::min<size_t>(h, 13), h) & 0x1fffu);
            out[t].forTag1 = static_cast<uint16_t>((phr.foldHist(std::min<size_t>(h, 12), h) << 1) & 0x1fffu);
        }
        return out;
    }

    [[nodiscard]] ReadResp getTableReadResp(size_t t, size_t port) const noexcept {
        const auto& tb = tables[t];
        ReadResp r{};
        uint8_t bm = tb.readBankMaskNext_q[port];
        for (size_t b = 0; b < NumBanks; ++b) {
            if ((bm >> b) & 1u) {
                r.entries = tb.entryRData_q[b];
                if (!tb.readDuringResetNext_q[port]) r.usefulCtrs = tb.usefulRData_q[b];
            }
        }
        if (tb.readDuringResetNext_q[port]) r.usefulCtrs = {0u, 0u};
        return r;
    }

public:
    void reset() noexcept {
        for (auto& tb : tables) {
            tb = TableState{};
            for (size_t b = 0; b < NumBanks; ++b) {
                tb.entryWBuf[b].reset();
                for (size_t w = 0; w < NumWays; ++w) tb.usefulWBuf[b][w].reset();
            }
        }
        useAltOnNa_q.fill(16u); // WeakPositive for 5-bit counter
        useAltOnNa_d = useAltOnNa_q;
        usefulResetCtr_q = usefulResetCtr_d = 0;
        usefulResetInFlight_q = usefulResetInFlight_d = false;
        lfsr.reset();

        s0_fireReg_q = s0_fireReg_d = false;
        s1_startPc_q = s1_startPc_d = 0;
        s1_fh_q = s1_fh_d = {};
        s1_holdResp_q = s1_holdResp_d = {};
        s2_startPc_q = s2_startPc_d = 0;
        s2_tag_q = s2_tag_d = {};
        s2_readResp_q = s2_readResp_d = {};

        t1_fire_q = t1_fire_d = false;
        t1_startPc_q = t1_startPc_d = 0;
        t1_branches_q = t1_branches_d = {};
        t1_setIdx_q = t1_setIdx_d = {};
        t1_bankMask_q = t1_bankMask_d = 0;
        t1_useMeta_q = t1_useMeta_d = false;
        t1_meta_q = t1_meta_d = {};
        t1_baseCtr_q = t1_baseCtr_d = {};
        t1_mbtbHit_q = t1_mbtbHit_d = {};
        t1_fh_q = t1_fh_d = {};

        t2_fire_q = t2_fire_d = false;
        t2_startPc_q = t2_startPc_d = 0;
        t2_branches_q = t2_branches_d = {};
        t2_setIdx_q = t2_setIdx_d = {};
        t2_bankMask_q = t2_bankMask_d = 0;
        t2_rawTag_q = t2_rawTag_d = {};
        t2_readResp_q = t2_readResp_d = {};
        t2_useMeta_q = t2_useMeta_d = false;
        t2_meta_q = t2_meta_d = {};
        t2_baseCtr_q = t2_baseCtr_d = {};
        t2_mbtbHit_q = t2_mbtbHit_d = {};

        t3_fire_q = t3_fire_d = false;
        t3_startPc_q = t3_startPc_d = 0;
        t3_branches_q = t3_branches_d = {};
        t3_setIdx_q = t3_setIdx_d = {};
        t3_bankMask_q = t3_bankMask_d = 0;
        t3_rawTag_q = t3_rawTag_d = {};
        t3_readResp_q = t3_readResp_d = {};
        t3_useMeta_q = t3_useMeta_d = false;
        t3_mbtbHit_q = t3_mbtbHit_d = {};
        t3_trainInfo_q = t3_trainInfo_d = {};

        cur_predTaken = {}; cur_toScCtr = {}; cur_meta = {}; cur_trainReady = true;
    }

    // S2 combinational outputs (depends on MainBtb S2 result & meta)
    void evalOutputs(const std::array<Valid<BpuPred>, 8>& mbtbRes,
                     const std::array<std::array<MainBtbMetaEntry, 4>, 2>& mbtbMeta) noexcept {
        for (size_t i = 0; i < 8; ++i) {
            const auto& br = mbtbRes[i];
            bool baseConf = BpuCtr::isSat(mbtbMeta[i / 4][i % 4].counter, 2);

            std::array<bool, NumTables> hitT{};
            std::array<uint8_t, NumTables> hitWayOH{};
            std::array<uint8_t, NumTables> tkCtr{};
            std::array<uint8_t, NumTables> usCtr{};

            for (size_t t = 0; t < NumTables; ++t) {
                uint16_t tag = s2_tag_q[i][t];
                bool w0 = s2_readResp_q[t].entries[0].valid && (s2_readResp_q[t].entries[0].tag == tag);
                bool w1 = s2_readResp_q[t].entries[1].valid && (s2_readResp_q[t].entries[1].tag == tag);
                hitT[t]     = w0 || w1;
                hitWayOH[t] = w0 ? 1u : (w1 ? 2u : 0u);
                tkCtr[t]    = w0 ? s2_readResp_q[t].entries[0].takenCtr : (w1 ? s2_readResp_q[t].entries[1].takenCtr : 0u);
                usCtr[t]    = w0 ? s2_readResp_q[t].usefulCtrs[0]       : (w1 ? s2_readResp_q[t].usefulCtrs[1]       : 0u);
            }

            bool hasProv = false; uint8_t provIdx = 0;
            for (int t = static_cast<int>(NumTables) - 1; t >= 0; --t) {
                if (hitT[t]) { hasProv = true; provIdx = static_cast<uint8_t>(t); break; }
            }
            bool hasAlt = false; uint8_t altIdx = 0;
            if (hasProv) {
                for (int t = static_cast<int>(provIdx) - 1; t >= 0; --t) {
                    if (hitT[t]) { hasAlt = true; altIdx = static_cast<uint8_t>(t); break; }
                }
            }

            uint8_t provWayIdx = (hasProv && hitWayOH[provIdx] == 2u) ? 1u : 0u;
            uint8_t provTk     = hasProv ? tkCtr[provIdx] : 0u;
            uint8_t provUs     = hasProv ? usCtr[provIdx] : 0u;
            uint8_t altTk      = hasAlt  ? tkCtr[altIdx]  : 0u;

            bool altConf      = hasAlt ? (!BpuCtr::isWeak(altTk, 3)) : baseConf;
            uint8_t uaIdx     = static_cast<uint8_t>((provIdx << 1) | (altConf ? 1u : 0u));
            bool useAltOnNa   = BpuCtr::isPos(useAltOnNa_q[uaIdx], 5);
            bool useProvider  = hasProv && !(useAltOnNa && BpuCtr::isWeak(provTk, 3));

            cur_predTaken[i].valid = useProvider || hasAlt;
            cur_predTaken[i].bits  = useProvider ? BpuCtr::isPos(provTk, 3) : BpuCtr::isPos(altTk, 3);

            cur_toScCtr[i].valid = hasProv && br.valid;
            cur_toScCtr[i].bits  = provTk;

            auto& m = cur_meta[i];
            m.useProvider       = useProvider;
            m.hasProvider       = hasProv;
            m.hasAlt            = hasAlt;
            m.providerTableIdx  = provIdx;
            m.providerWayIdx    = provWayIdx;
            m.providerTakenCtr  = provTk;
            m.providerUsefulCtr = provUs;
            m.altOrBasePred     = hasAlt ? BpuCtr::isPos(altTk, 3) : br.bits.taken;
            m.altConf           = altConf;
        }
    }

    [[nodiscard]] const std::array<Valid<bool>, 8>& predTaken() const noexcept   { return cur_predTaken; }
    [[nodiscard]] const std::array<Valid<uint8_t>, 8>& toScCtrs() const noexcept { return cur_toScCtr; }
    [[nodiscard]] const std::array<TageMetaEntry, 8>& meta() const noexcept      { return cur_meta; }

    [[nodiscard]] bool evalTrainReady(bool enable, bool raw_s0_fire, uint64_t s0_startPc,
                                      const BpuTrainBundle& train) noexcept {
        bool m_s0_fire = raw_s0_fire && enable;
        uint8_t s0_bIdx = getBankIdx(s0_startPc);
        uint8_t t0_bIdx = getBankIdx(train.startPc);

        bool t0_hasCond = false;
        bool t0_needRead = false;
        for (size_t i = 0; i < 8; ++i) {
            const auto& br = train.branches[i];
            bool isCond = br.valid && br.bits.attribute.isConditional();
            t0_hasCond |= isCond;

            bool mbtbHit = false;
            TageMetaEntry tm{};
            for (size_t m = 0; m < 8; ++m) {
                if (train.meta.mbtb[m / 4][m % 4].hit(br.bits.cfiPosition) && !mbtbHit) {
                    mbtbHit = true;
                    tm      = train.meta.tage[m];
                }
            }
            if (mbtbHit && isCond && (br.bits.mispredict || (!tm.useProvider && tm.hasAlt))) {
                t0_needRead = true;
            }
        }
        cur_trainReady = !(t0_hasCond && t0_needRead && m_s0_fire && (t0_bIdx == s0_bIdx));
        return cur_trainReady;
    }

    void evalFull(bool enable, bool sramResetDone, const BpuStageCtrl& sc, uint64_t s0_startPc,
                  const std::array<uint8_t, 8>& mbtbS1Positions,
                  const PhrBits& s0Phr, const PhrBits& trainPhr,
                  const BpuTrainBundle& train) noexcept {
        lfsr.eval();
        useAltOnNa_d          = useAltOnNa_q;
        usefulResetCtr_d      = usefulResetCtr_q;
        usefulResetInFlight_d = usefulResetInFlight_q;

        bool m_s0_fire = sc.s0_fire && enable;
        uint64_t s0_pc = maskPc(s0_startPc);
        auto s0_fh     = computeFolded(s0Phr);
        uint8_t s0_bIdx  = getBankIdx(s0_pc);
        uint8_t s0_bMask = static_cast<uint8_t>(1u << s0_bIdx);
        std::array<uint16_t, NumTables> s0_setIdx{};
        for (size_t t = 0; t < NumTables; ++t) {
            s0_setIdx[t] = static_cast<uint16_t>(getSetBase(s0_pc) ^ s0_fh[t].forIdx);
        }

        // S1 DataHoldBypass(readResp(0), RegNext(s0_fire))
        std::array<ReadResp, NumTables> s1_resp{};
        for (size_t t = 0; t < NumTables; ++t) {
            s1_resp[t] = s0_fireReg_q ? getTableReadResp(t, 0) : s1_holdResp_q[t];
            s1_holdResp_d[t] = s1_resp[t];
        }
        s0_fireReg_d = m_s0_fire;

        if (m_s0_fire) {
            s1_startPc_d = s0_pc;
            s1_fh_d      = s0_fh;
        } else {
            s1_startPc_d = s1_startPc_q;
            s1_fh_d      = s1_fh_q;
        }

        std::array<std::array<uint16_t, NumTables>, 8> s1_tag{};
        uint16_t s1_tagBase = getTagBase(s1_startPc_q);
        for (size_t i = 0; i < 8; ++i) {
            uint16_t pos = mbtbS1Positions[i] & 0x1fu;
            for (size_t t = 0; t < NumTables; ++t) {
                s1_tag[i][t] = static_cast<uint16_t>((s1_tagBase ^ s1_fh_q[t].forTag0 ^ s1_fh_q[t].forTag1 ^ pos) & 0x1fffu);
            }
        }

        if (sc.s1_fire) {
            s2_startPc_d  = s1_startPc_q;
            s2_tag_d      = s1_tag;
            s2_readResp_d = s1_resp;
        } else {
            s2_startPc_d  = s2_startPc_q;
            s2_tag_d      = s2_tag_q;
            s2_readResp_d = s2_readResp_q;
        }

        // Train T0
        uint64_t t0_pc   = maskPc(train.startPc);
        uint8_t t0_bIdx  = getBankIdx(t0_pc);
        uint8_t t0_bMask = static_cast<uint8_t>(1u << t0_bIdx);
        auto t0_fh       = computeFolded(trainPhr);
        std::array<uint16_t, NumTables> t0_setIdx{};
        for (size_t t = 0; t < NumTables; ++t) {
            t0_setIdx[t] = static_cast<uint16_t>(getSetBase(t0_pc) ^ t0_fh[t].forIdx);
        }

        std::array<bool, 8> t0_condMask{};
        std::array<bool, 8> t0_mbtbHit{};
        std::array<uint8_t, 8> t0_baseCtr{};
        std::array<TageMetaEntry, 8> t0_meta{};
        bool t0_hasCond  = false;
        bool t0_needRead = false;
        for (size_t i = 0; i < 8; ++i) {
            const auto& br = train.branches[i];
            t0_condMask[i] = br.valid && br.bits.attribute.isConditional();
            t0_hasCond |= t0_condMask[i];
            for (size_t m = 0; m < 8; ++m) {
                if (train.meta.mbtb[m / 4][m % 4].hit(br.bits.cfiPosition) && !t0_mbtbHit[i]) {
                    t0_mbtbHit[i] = true;
                    t0_baseCtr[i] = train.meta.mbtb[m / 4][m % 4].counter;
                    t0_meta[i]    = train.meta.tage[m];
                }
            }
            if (t0_mbtbHit[i] && t0_condMask[i] &&
                (br.bits.mispredict || (!t0_meta[i].useProvider && t0_meta[i].hasAlt))) {
                t0_needRead = true;
            }
        }
        bool m_t0_fire  = sc.t0_fire && t0_hasCond && enable;
        bool t0_useMeta = !t0_needRead;

        // Train T1
        t1_fire_d = m_t0_fire;
        if (m_t0_fire) {
            t1_startPc_d  = t0_pc;
            t1_branches_d = train.branches;
            t1_setIdx_d   = t0_setIdx;
            t1_bankMask_d = t0_bMask;
            t1_useMeta_d  = t0_useMeta;
            t1_meta_d     = t0_meta;
            t1_baseCtr_d  = t0_baseCtr;
            t1_mbtbHit_d  = t0_mbtbHit;
            t1_fh_d       = t0_fh;
        } else {
            t1_startPc_d  = t1_startPc_q;
            t1_branches_d = t1_branches_q;
            t1_setIdx_d   = t1_setIdx_q;
            t1_bankMask_d = t1_bankMask_q;
            t1_useMeta_d  = t1_useMeta_q;
            t1_meta_d     = t1_meta_q;
            t1_baseCtr_d  = t1_baseCtr_q;
            t1_mbtbHit_d  = t1_mbtbHit_q;
            t1_fh_d       = t1_fh_q;
        }

        std::array<uint16_t, NumTables> t1_rawTag{};
        uint16_t t1_tagBase = getTagBase(t1_startPc_q);
        std::array<ReadResp, NumTables> t1_resp{};
        for (size_t t = 0; t < NumTables; ++t) {
            t1_rawTag[t] = static_cast<uint16_t>((t1_tagBase ^ t1_fh_q[t].forTag0 ^ t1_fh_q[t].forTag1) & 0x1fffu);
            t1_resp[t]   = getTableReadResp(t, 1);
        }

        // Train T2
        t2_fire_d = t1_fire_q;
        if (t1_fire_q) {
            t2_startPc_d  = t1_startPc_q;
            t2_branches_d = t1_branches_q;
            t2_setIdx_d   = t1_setIdx_q;
            t2_bankMask_d = t1_bankMask_q;
            t2_rawTag_d   = t1_rawTag;
            t2_readResp_d = t1_resp;
            t2_useMeta_d  = t1_useMeta_q;
            t2_meta_d     = t1_meta_q;
            t2_baseCtr_d  = t1_baseCtr_q;
            t2_mbtbHit_d  = t1_mbtbHit_q;
        } else {
            t2_startPc_d  = t2_startPc_q;
            t2_branches_d = t2_branches_q;
            t2_setIdx_d   = t2_setIdx_q;
            t2_bankMask_d = t2_bankMask_q;
            t2_rawTag_d   = t2_rawTag_q;
            t2_readResp_d = t2_readResp_q;
            t2_useMeta_d  = t2_useMeta_q;
            t2_meta_d     = t2_meta_q;
            t2_baseCtr_d  = t2_baseCtr_q;
            t2_mbtbHit_d  = t2_mbtbHit_q;
        }

        std::array<TrainInfo, 8> t2_info{};
        for (size_t i = 0; i < 8; ++i) {
            const auto& br = t2_branches_q[i];
            bool isCond    = br.valid && br.bits.attribute.isConditional();
            bool mbtbHit   = t2_mbtbHit_q[i];
            const auto& me = t2_meta_q[i];
            uint16_t pos   = br.bits.cfiPosition & 0x1fu;
            bool actualTk  = br.bits.taken;

            std::array<bool, NumTables> hitT{};
            std::array<uint8_t, NumTables> hitWayOH{};
            std::array<uint16_t, NumTables> tblTag{};
            std::array<uint8_t, NumTables> tkCtr{};
            std::array<uint8_t, NumTables> usCtr{};
            for (size_t t = 0; t < NumTables; ++t) {
                uint16_t tg = static_cast<uint16_t>((t2_rawTag_q[t] ^ pos) & 0x1fffu);
                bool w0 = t2_readResp_q[t].entries[0].valid && (t2_readResp_q[t].entries[0].tag == tg);
                bool w1 = t2_readResp_q[t].entries[1].valid && (t2_readResp_q[t].entries[1].tag == tg);
                hitT[t]     = w0 || w1;
                hitWayOH[t] = w0 ? 1u : (w1 ? 2u : 0u);
                tblTag[t]   = tg;
                tkCtr[t]    = w0 ? t2_readResp_q[t].entries[0].takenCtr : (w1 ? t2_readResp_q[t].entries[1].takenCtr : 0u);
                usCtr[t]    = w0 ? t2_readResp_q[t].usefulCtrs[0]       : (w1 ? t2_readResp_q[t].usefulCtrs[1]       : 0u);
            }

            bool hasProv = false; uint8_t provOH = 0, provWayOH = 0, provTk = 0, provUs = 0; uint16_t provTag = 0;
            bool hasAlt  = false; uint8_t altOH  = 0, altWayOH  = 0, altTk  = 0, altUs  = 0; uint16_t altTag  = 0;
            bool altOrBasePred = false;

            if (t2_useMeta_q) {
                hasProv       = me.hasProvider;
                provOH        = me.hasProvider ? static_cast<uint8_t>(1u << me.providerTableIdx) : 0u;
                provWayOH     = me.hasProvider ? static_cast<uint8_t>(1u << me.providerWayIdx)   : 0u;
                provTag       = static_cast<uint16_t>((t2_rawTag_q[me.providerTableIdx & 7u] ^ pos) & 0x1fffu);
                provTk        = me.providerTakenCtr;
                provUs        = me.providerUsefulCtr;
                altOrBasePred = me.altOrBasePred;
            } else {
                int pIdx = -1;
                for (int t = static_cast<int>(NumTables) - 1; t >= 0; --t) {
                    if (hitT[t]) { pIdx = t; break; }
                }
                if (pIdx >= 0) {
                    hasProv   = true;
                    provOH    = static_cast<uint8_t>(1u << pIdx);
                    provWayOH = hitWayOH[pIdx];
                    provTag   = tblTag[pIdx];
                    provTk    = tkCtr[pIdx];
                    provUs    = usCtr[pIdx];
                    for (int t = pIdx - 1; t >= 0; --t) {
                        if (hitT[t]) {
                            hasAlt   = true;
                            altOH    = static_cast<uint8_t>(1u << t);
                            altWayOH = hitWayOH[t];
                            altTag   = tblTag[t];
                            altTk    = tkCtr[t];
                            altUs    = usCtr[t];
                            break;
                        }
                    }
                }
                altOrBasePred = hasAlt ? BpuCtr::isPos(altTk, 3) : BpuCtr::isPos(t2_baseCtr_q[i], 2);
            }

            uint8_t provIdx = (provOH != 0u) ? static_cast<uint8_t>(std::countr_zero(provOH)) : 0u;
            bool altConf    = t2_useMeta_q ? me.altConf : (hasAlt ? !BpuCtr::isWeak(altTk, 3) : BpuCtr::isSat(t2_baseCtr_q[i], 2));
            uint8_t uaIdx   = static_cast<uint8_t>((provIdx << 1) | (altConf ? 1u : 0u));
            bool useAltOnNa = BpuCtr::isPos(useAltOnNa_q[uaIdx], 5);
            bool useProv    = t2_useMeta_q ? me.useProvider : (hasProv && !(useAltOnNa && BpuCtr::isWeak(provTk, 3)));
            bool useAlt     = !t2_useMeta_q && !useProv && hasAlt;

            bool provPred  = BpuCtr::isPos(provTk, 3);
            bool finalPred = useProv ? provPred : altOrBasePred;

            uint8_t provNewTk = static_cast<uint8_t>(BpuCtr::update(provTk, 3, actualTk));
            uint8_t altNewTk  = static_cast<uint8_t>(BpuCtr::update(altTk, 3, actualTk));
            bool incProvUs    = hasProv && (provPred == actualTk) && (provPred != altOrBasePred);
            uint8_t provNewUs = static_cast<uint8_t>(BpuCtr::incStep(provUs, 2, 1u, incProvUs));

            bool needAlloc = br.bits.mispredict && (finalPred != actualTk) &&
                !(hasProv && (((provOH >> (NumTables - 1)) & 1u) != 0u)) &&
                !(hasProv && !useProv && (provPred == actualTk) && BpuCtr::isWeak(provTk, 3));

            bool trainUa = hasProv && BpuCtr::isWeak(provTk, 3) && (provPred != altOrBasePred);

            auto& info = t2_info[i];
            info.valid                    = isCond && mbtbHit;
            info.hasProvider              = hasProv;
            info.useProvider              = useProv;
            info.providerTableOH          = provOH;
            info.providerWayOH            = provWayOH;
            info.providerEntry            = {true, provTag, provNewTk};
            info.providerOldUsefulCtr     = provUs;
            info.providerNewUsefulCtr     = provNewUs;
            info.hasAlt                   = hasAlt;
            info.useAlt                   = useAlt;
            info.altTableOH               = altOH;
            info.altWayOH                 = altWayOH;
            info.altEntry                 = {true, altTag, altNewTk};
            info.altOldUsefulCtr          = altUs;
            info.needAllocate             = needAlloc;
            info.needUpdateProviderCtr    = !BpuCtr::shouldHold(provTk, 3, actualTk) && hasProv;
            info.needUpdateProviderUseful = !BpuCtr::isSatPos(provUs, 2) && incProvUs && hasProv;
            info.needUpdateAltCtr         = !BpuCtr::shouldHold(altTk, 3, actualTk) && useAlt;
            info.incUseAltOnNa            = trainUa && (altOrBasePred == actualTk);
            info.decUseAltOnNa            = trainUa && (provPred == actualTk);
            info.useAltOnNaIdx            = uaIdx;
            info.finalPred                = finalPred;
            info.actualTaken              = actualTk;
        }

        // Train T3
        t3_fire_d = t2_fire_q;
        if (t2_fire_q) {
            t3_startPc_d   = t2_startPc_q;
            t3_branches_d  = t2_branches_q;
            t3_setIdx_d    = t2_setIdx_q;
            t3_bankMask_d  = t2_bankMask_q;
            t3_rawTag_d    = t2_rawTag_q;
            t3_readResp_d  = t2_readResp_q;
            t3_useMeta_d   = t2_useMeta_q;
            t3_mbtbHit_d   = t2_mbtbHit_q;
            t3_trainInfo_d = t2_info;
        } else {
            t3_startPc_d   = t3_startPc_q;
            t3_branches_d  = t3_branches_q;
            t3_setIdx_d    = t3_setIdx_q;
            t3_bankMask_d  = t3_bankMask_q;
            t3_rawTag_d    = t3_rawTag_q;
            t3_readResp_d  = t3_readResp_q;
            t3_useMeta_d   = t3_useMeta_q;
            t3_mbtbHit_d   = t3_mbtbHit_q;
            t3_trainInfo_d = t3_trainInfo_q;
        }

        bool t3_needAlloc = false;
        Valid<BranchInfoBundle> t3_allocBr{};
        TrainInfo t3_allocInfo{};
        for (size_t i = 0; i < 8; ++i) {
            if (t3_trainInfo_q[i].valid && t3_trainInfo_q[i].needAllocate && !t3_needAlloc) {
                t3_needAlloc = true;
                t3_allocBr   = t3_branches_q[i];
                t3_allocInfo = t3_trainInfo_q[i];
            }
        }

        uint8_t t3_longerMask = t3_allocInfo.hasProvider
            ? static_cast<uint8_t>(~((t3_allocInfo.providerTableOH - 1u) | t3_allocInfo.providerTableOH))
            : 0xffu;

        std::array<uint8_t, NumTables> t3_canAllocWayMask{};
        uint8_t t3_canAllocTableMask = 0;
        for (size_t t = 0; t < NumTables; ++t) {
            uint8_t notValid = 0, notUseful = 0, weakNotUseful = 0;
            for (size_t w = 0; w < NumWays; ++w) {
                const auto& e = t3_readResp_q[t].entries[w];
                uint8_t u     = t3_readResp_q[t].usefulCtrs[w];
                if (!e.valid) notValid |= static_cast<uint8_t>(1u << w);
                if (BpuCtr::isSatNeg(u, 2)) notUseful |= static_cast<uint8_t>(1u << w);
                if (BpuCtr::isWeak(e.takenCtr, 3) && BpuCtr::isSatNeg(u, 2)) weakNotUseful |= static_cast<uint8_t>(1u << w);
            }
            uint8_t wm = (notValid != 0u) ? notValid : ((weakNotUseful != 0u) ? weakNotUseful : notUseful);
            t3_canAllocWayMask[t] = wm;
            if (wm != 0u) t3_canAllocTableMask |= static_cast<uint8_t>(1u << t);
        }
        t3_canAllocTableMask &= t3_longerMask;
        bool t3_canAlloc = (t3_canAllocTableMask != 0u);
        bool t3_allocate = t3_needAlloc && t3_canAlloc;

        uint8_t rndMask   = static_cast<uint8_t>(lfsr.out() & 0xffu);
        uint8_t rndCand   = t3_canAllocTableMask & rndMask;
        uint8_t prefCand  = (rndCand != 0u) ? rndCand : t3_canAllocTableMask;
        uint8_t allocTblOH = (prefCand != 0u) ? static_cast<uint8_t>(1u << std::countr_zero(prefCand)) : 0u;
        uint8_t allocTblIdx = (allocTblOH != 0u) ? static_cast<uint8_t>(std::countr_zero(allocTblOH)) : 0u;
        uint8_t allocWMask  = (allocTblOH != 0u) ? t3_canAllocWayMask[allocTblIdx] : 0u;
        uint8_t allocWayOH  = (allocWMask != 0u) ? static_cast<uint8_t>(1u << std::countr_zero(allocWMask)) : 0u;

        Entry t3_allocEntry{};
        t3_allocEntry.valid    = true;
        t3_allocEntry.tag      = static_cast<uint16_t>(((allocTblOH != 0u ? t3_rawTag_q[allocTblIdx] : 0u) ^
                                                        (t3_allocBr.bits.cfiPosition & 0x1fu)) & 0x1fffu);
        t3_allocEntry.takenCtr = t3_allocBr.bits.taken ? 4u : 3u;

        bool t3_usefulResetStart = t3_fire_q && BpuCtr::isSatPos(usefulResetCtr_q, 8) && !usefulResetInFlight_q;

        bool anyTableResetInFlight = false;
        for (size_t t = 0; t < NumTables; ++t) {
            for (size_t b = 0; b < NumBanks; ++b) anyTableResetInFlight |= tables[t].usefulResetInFlight_q[b];
        }
        if (t3_usefulResetStart) usefulResetInFlight_d = true;
        else if (usefulResetInFlight_q && !anyTableResetInFlight) usefulResetInFlight_d = false;

        if (t3_usefulResetStart) {
            usefulResetCtr_d = 0;
        } else if (t3_fire_q && t3_needAlloc && !t3_canAlloc && !usefulResetInFlight_q) {
            usefulResetCtr_d = static_cast<uint8_t>(BpuCtr::incStep(usefulResetCtr_q, 8, 1u, true));
        }

        if (t3_fire_q) {
            for (size_t k = 0; k < 16; ++k) {
                uint32_t inc = 0, dec = 0;
                for (size_t i = 0; i < 8; ++i) {
                    const auto& inf = t3_trainInfo_q[i];
                    if (inf.valid && inf.useAltOnNaIdx == k) {
                        if (inf.incUseAltOnNa) ++inc;
                        if (inf.decUseAltOnNa) ++dec;
                    }
                }
                if (inc >= dec) {
                    uint32_t step = inc - dec;
                    useAltOnNa_d[k] = static_cast<uint8_t>(BpuCtr::incStep(useAltOnNa_q[k], 5, step, step != 0u));
                } else {
                    uint32_t step = dec - inc;
                    useAltOnNa_d[k] = static_cast<uint8_t>(BpuCtr::decStep(useAltOnNa_q[k], 5, step, step != 0u));
                }
            }
        }

        // Per-table SRAMs & WriteBuffers
        for (size_t t = 0; t < NumTables; ++t) {
            auto& tb = tables[t];
            tb.entryRData_d          = tb.entryRData_q;
            tb.usefulRData_d         = tb.usefulRData_q;
            tb.usefulResetSet_d      = tb.usefulResetSet_q;
            tb.usefulResetInFlight_d = tb.usefulResetInFlight_q;
            tb.readBankMaskNext_d    = tb.readBankMaskNext_q;
            tb.readDuringResetNext_d = tb.readDuringResetNext_q;
            tb.entryWen              = {};
            tb.usefulWen             = {};

            // T3 writeReq inputs to table t
            uint8_t wWayMask = 0;
            std::array<bool, NumWays> wEntryEn{}, wUsefulEn{}, wTakenMask{};
            std::array<Entry, NumWays> wEntries{};
            std::array<uint8_t, NumWays> wUsefuls{};

            for (size_t w = 0; w < NumWays; ++w) {
                bool provWCtr = false, provWUs = false, hitAlt = false;
                TrainInfo provInf{}, altInf{};
                for (size_t i = 0; i < 8; ++i) {
                    const auto& inf = t3_trainInfo_q[i];
                    bool pMatch = inf.valid && (((inf.providerTableOH >> t) & 1u) != 0u) && (((inf.providerWayOH >> w) & 1u) != 0u);
                    bool pc = pMatch && inf.needUpdateProviderCtr;
                    bool pu = pMatch && inf.needUpdateProviderUseful;
                    if (pc || pu) { provInf = inf; provWCtr |= pc; provWUs |= pu; }
                    bool ac = inf.valid && inf.needUpdateAltCtr &&
                              (((inf.altTableOH >> t) & 1u) != 0u) && (((inf.altWayOH >> w) & 1u) != 0u);
                    if (ac) { hitAlt = true; altInf = inf; }
                }
                bool hitProv = provWCtr || provWUs;
                bool updEn   = hitProv || hitAlt;
                bool allocEn = t3_allocate && (((allocTblOH >> t) & 1u) != 0u) && (((allocWayOH >> w) & 1u) != 0u);

                if (updEn || allocEn) wWayMask |= static_cast<uint8_t>(1u << w);
                wEntryEn[w]   = provWCtr || hitAlt || allocEn;
                wUsefulEn[w]  = provWUs || allocEn;
                wEntries[w]   = allocEn ? t3_allocEntry : (hitProv ? provInf.providerEntry        : altInf.altEntry);
                wUsefuls[w]   = allocEn ? 0u            : (hitProv ? provInf.providerNewUsefulCtr : altInf.altOldUsefulCtr);
                wTakenMask[w] = allocEn ? t3_allocBr.bits.taken : (hitProv ? provInf.actualTaken  : altInf.actualTaken);
            }

            bool wValid = t3_fire_q && (wWayMask != 0u);
            tb.wReqValid_d = wValid;
            if (wValid) {
                tb.wReqSet_d       = t3_setIdx_q[t];
                tb.wReqBankMask_d  = t3_bankMask_q;
                tb.wReqWayMask_d   = wWayMask;
                tb.wReqEntryEn_d   = wEntryEn;
                tb.wReqUsefulEn_d  = wUsefulEn;
                tb.wReqTakenMask_d = wTakenMask;
                tb.wReqEntries_d   = wEntries;
                tb.wReqUsefuls_d   = wUsefuls;
            } else {
                tb.wReqSet_d       = tb.wReqSet_q;
                tb.wReqBankMask_d  = tb.wReqBankMask_q;
                tb.wReqWayMask_d   = tb.wReqWayMask_q;
                tb.wReqEntryEn_d   = tb.wReqEntryEn_q;
                tb.wReqUsefulEn_d  = tb.wReqUsefulEn_q;
                tb.wReqTakenMask_d = tb.wReqTakenMask_q;
                tb.wReqEntries_d   = tb.wReqEntries_q;
                tb.wReqUsefuls_d   = tb.wReqUsefuls_q;
            }

            bool r0Valid = m_s0_fire;
            bool r1Valid = m_t0_fire && t0_needRead;
            bool r0DurReset = false, r1DurReset = false;
            for (size_t b = 0; b < NumBanks; ++b) {
                if (r0Valid && (((s0_bMask >> b) & 1u) != 0u) && tb.usefulResetInFlight_q[b]) r0DurReset = true;
                if (r1Valid && (((t0_bMask >> b) & 1u) != 0u) && tb.usefulResetInFlight_q[b]) r1DurReset = true;
            }
            if (r0Valid) {
                tb.readBankMaskNext_d[0]    = s0_bMask;
                tb.readDuringResetNext_d[0] = r0DurReset;
            }
            if (r1Valid) {
                tb.readBankMaskNext_d[1]    = t0_bMask;
                tb.readDuringResetNext_d[1] = r1DurReset;
            }

            for (size_t b = 0; b < NumBanks; ++b) {
                bool bR0 = r0Valid && (((s0_bMask >> b) & 1u) != 0u);
                bool bR1 = r1Valid && (((t0_bMask >> b) & 1u) != 0u);
                bool entryRReq  = bR0 || bR1;
                bool usefulRReq = entryRReq && !tb.usefulResetInFlight_q[b];
                uint16_t rSet   = bR0 ? s0_setIdx[t] : t0_setIdx[t];

                // Entry WriteBuffer -> Entry SRAM
                std::array<Valid<EntryWReq>, NumWays> ewIn{};
                std::array<bool, NumWays> ewReady{};
                for (size_t w = 0; w < NumWays; ++w) {
                    bool wv = tb.wReqValid_q && (((tb.wReqBankMask_q >> b) & 1u) != 0u) &&
                              (((tb.wReqWayMask_q >> w) & 1u) != 0u) && tb.wReqEntryEn_q[w];
                    ewIn[w].valid = wv;
                    ewIn[w].bits  = {tb.wReqSet_q, tb.wReqEntries_q[w]};

                    Valid<EntryWReq> rd = tb.entryWBuf[b].peekRead(w);
                    bool doWrite = rd.valid && !entryRReq && sramResetDone;
                    ewReady[w] = sramResetDone && !entryRReq;
                    if (doWrite) {
                        tb.entryWen[b][w]   = true;
                        tb.entryWSet[b][w]  = rd.bits.setIdx;
                        tb.entryWData[b][w] = rd.bits.entry;
                    }
                    bool rFire = entryRReq && sramResetDone && !(rd.valid && !entryRReq);
                    tb.entryRData_d[b][w] = rFire ? tb.entrySram[b][w][rSet] : Entry{};
                }
                const auto& tkMask = tb.wReqTakenMask_q;
                tb.entryWBuf[b].eval(ewIn, ewReady, false,
                    [](const EntryWReq& x, const EntryWReq& y) {
                        return x.setIdx == y.setIdx && x.entry.tag == y.entry.tag;
                    },
                    [&tkMask](const EntryWReq& oldReq, const EntryWReq& newReq, size_t port) {
                        EntryWReq m = newReq;
                        m.entry.takenCtr = static_cast<uint8_t>(BpuCtr::update(oldReq.entry.takenCtr, 3, tkMask[port]));
                        return m;
                    },
                    true);

                // Useful WriteBuffer & UsefulReset -> Useful SRAM
                bool headWFire = false;
                for (size_t w = 0; w < NumWays; ++w) {
                    bool wv = tb.wReqValid_q && (((tb.wReqBankMask_q >> b) & 1u) != 0u) &&
                              (((tb.wReqWayMask_q >> w) & 1u) != 0u) && tb.wReqUsefulEn_q[w];
                    bool enqValid = wv && !t3_usefulResetStart && !tb.usefulResetInFlight_q[b];
                    UsefulWReq enqBits{tb.wReqSet_q, tb.wReqUsefuls_q[w]};
                    Valid<UsefulWReq> deq = tb.usefulWBuf[b][w].peekDeq(enqValid, enqBits);

                    bool uResetValid = t3_usefulResetStart || tb.usefulResetInFlight_q[b];
                    bool uWriteValid = deq.valid && !usefulRReq && !uResetValid;
                    bool uReqValid   = uResetValid || uWriteValid;
                    bool uWFire      = uReqValid && sramResetDone;
                    if (w == 0) headWFire = uWFire;

                    if (uWFire) {
                        tb.usefulWen[b][w]   = true;
                        tb.usefulWSet[b][w]  = uResetValid ? tb.usefulResetSet_q[b] : deq.bits.setIdx;
                        tb.usefulWData[b][w] = uResetValid ? 0u : deq.bits.usefulCtr;
                    }
                    bool deqReady = sramResetDone && !usefulRReq && !uResetValid;
                    tb.usefulWBuf[b][w].eval(enqValid, enqBits, deqReady, t3_usefulResetStart);

                    bool rFire = usefulRReq && sramResetDone && !uReqValid;
                    tb.usefulRData_d[b][w] = rFire ? tb.usefulSram[b][w][rSet] : 0u;
                }

                if (t3_usefulResetStart) {
                    tb.usefulResetInFlight_d[b] = true;
                    tb.usefulResetSet_d[b]      = 0;
                } else if (tb.usefulResetInFlight_q[b] && headWFire) {
                    if (tb.usefulResetSet_q[b] == (NumSets - 1)) {
                        tb.usefulResetInFlight_d[b] = false;
                        tb.usefulResetSet_d[b]      = 0;
                    } else {
                        tb.usefulResetSet_d[b] = static_cast<uint16_t>(tb.usefulResetSet_q[b] + 1u);
                    }
                }
            }
        }
    }

    void posedge() noexcept {
        lfsr.posedge();
        useAltOnNa_q          = useAltOnNa_d;
        usefulResetCtr_q      = usefulResetCtr_d;
        usefulResetInFlight_q = usefulResetInFlight_d;

        s0_fireReg_q  = s0_fireReg_d;
        s1_startPc_q  = s1_startPc_d;
        s1_fh_q       = s1_fh_d;
        s1_holdResp_q = s1_holdResp_d;
        s2_startPc_q  = s2_startPc_d;
        s2_tag_q      = s2_tag_d;
        s2_readResp_q = s2_readResp_d;

        t1_fire_q     = t1_fire_d;
        t1_startPc_q  = t1_startPc_d;
        t1_branches_q = t1_branches_d;
        t1_setIdx_q   = t1_setIdx_d;
        t1_bankMask_q = t1_bankMask_d;
        t1_useMeta_q  = t1_useMeta_d;
        t1_meta_q     = t1_meta_d;
        t1_baseCtr_q  = t1_baseCtr_d;
        t1_mbtbHit_q  = t1_mbtbHit_d;
        t1_fh_q       = t1_fh_d;

        t2_fire_q     = t2_fire_d;
        t2_startPc_q  = t2_startPc_d;
        t2_branches_q = t2_branches_d;
        t2_setIdx_q   = t2_setIdx_d;
        t2_bankMask_q = t2_bankMask_d;
        t2_rawTag_q   = t2_rawTag_d;
        t2_readResp_q = t2_readResp_d;
        t2_useMeta_q  = t2_useMeta_d;
        t2_meta_q     = t2_meta_d;
        t2_baseCtr_q  = t2_baseCtr_d;
        t2_mbtbHit_q  = t2_mbtbHit_d;

        t3_fire_q      = t3_fire_d;
        t3_startPc_q   = t3_startPc_d;
        t3_branches_q  = t3_branches_d;
        t3_setIdx_q    = t3_setIdx_d;
        t3_bankMask_q  = t3_bankMask_d;
        t3_rawTag_q    = t3_rawTag_d;
        t3_readResp_q  = t3_readResp_d;
        t3_useMeta_q   = t3_useMeta_d;
        t3_mbtbHit_q   = t3_mbtbHit_d;
        t3_trainInfo_q = t3_trainInfo_d;

        for (auto& tb : tables) {
            for (size_t b = 0; b < NumBanks; ++b) {
                for (size_t w = 0; w < NumWays; ++w) {
                    if (tb.entryWen[b][w]) tb.entrySram[b][w][tb.entryWSet[b][w]] = tb.entryWData[b][w];
                    if (tb.usefulWen[b][w]) tb.usefulSram[b][w][tb.usefulWSet[b][w]] = tb.usefulWData[b][w];
                    tb.usefulWBuf[b][w].posedge();
                }
                tb.entryWBuf[b].posedge();
            }
            tb.entryRData_q          = tb.entryRData_d;
            tb.usefulRData_q         = tb.usefulRData_d;
            tb.usefulResetSet_q      = tb.usefulResetSet_d;
            tb.usefulResetInFlight_q = tb.usefulResetInFlight_d;
            tb.wReqValid_q           = tb.wReqValid_d;
            tb.wReqSet_q             = tb.wReqSet_d;
            tb.wReqBankMask_q        = tb.wReqBankMask_d;
            tb.wReqWayMask_q         = tb.wReqWayMask_d;
            tb.wReqEntryEn_q         = tb.wReqEntryEn_d;
            tb.wReqUsefulEn_q        = tb.wReqUsefulEn_d;
            tb.wReqTakenMask_q       = tb.wReqTakenMask_d;
            tb.wReqEntries_q         = tb.wReqEntries_d;
            tb.wReqUsefuls_q         = tb.wReqUsefuls_d;
            tb.readBankMaskNext_q    = tb.readBankMaskNext_d;
            tb.readDuringResetNext_q = tb.readDuringResetNext_d;
        }
    }
};

// =============================================================================
// 11. ScPredictor (Sc.scala + ScTable.scala)
// =============================================================================
class ScPredictor {
public:
    static constexpr size_t NumBanks     = 2;
    static constexpr size_t NumSets      = 128;
    static constexpr size_t NumWays      = 8;
    static constexpr size_t BiasWays     = 32;
    static constexpr uint16_t MinThres   = (8 + 5) << 6; // 832
    static constexpr uint16_t MaxThres   = 4032;         // min((8 * 63) << 4 = 8064, 8191) -> wait check ThresholdWidth!
    static constexpr uint16_t RealMaxThres = (8 * 63) << 4; // 8064 (< 8191 = (1 << 13) - 1)
    static constexpr uint16_t InitThres  = 1130;

    template <size_t NWays>
    struct ScWriteReq {
        uint8_t setIdx = 0;
        uint32_t wayMask = 0;
        std::array<int8_t, NWays> wayData{};
        constexpr bool operator==(const ScWriteReq& o) const noexcept {
            return setIdx == o.setIdx && wayMask == o.wayMask && wayData == o.wayData;
        }
    };

    template <size_t NWays>
    struct ScTableState {
        std::array<std::array<std::array<int8_t, NWays>, NumSets>, NumBanks> sram{};
        std::array<std::array<int8_t, NWays>, NumBanks> hold_q{}, hold_d{};
        std::array<BpuSimpleWriteBuffer<ScWriteReq<NWays>, 4, 1>, NumBanks> wbuf{};
        uint8_t predBankMaskNext_q = 0, predBankMaskNext_d = 0;
        uint8_t trainBankMaskNext_q = 0, trainBankMaskNext_d = 0;

        std::array<bool, NumBanks> wen{};
        std::array<uint8_t, NumBanks> wSet{};
        std::array<uint32_t, NumBanks> wWayMask{};
        std::array<std::array<int8_t, NWays>, NumBanks> wData{};

        void reset() noexcept {
            sram = {}; hold_q = hold_d = {};
            for (auto& wb : wbuf) wb.reset();
            predBankMaskNext_q = predBankMaskNext_d = 0;
            trainBankMaskNext_q = trainBankMaskNext_d = 0;
            wen = {}; wSet = {}; wWayMask = {}; wData = {};
        }

        [[nodiscard]] std::array<int8_t, NWays> predResp() const noexcept {
            std::array<int8_t, NWays> r{};
            for (size_t b = 0; b < NumBanks; ++b) {
                if ((predBankMaskNext_q >> b) & 1u) r = hold_q[b];
            }
            return r;
        }

        [[nodiscard]] std::array<int8_t, NWays> trainResp() const noexcept {
            std::array<int8_t, NWays> r{};
            for (size_t b = 0; b < NumBanks; ++b) {
                if ((trainBankMaskNext_q >> b) & 1u) r = hold_q[b];
            }
            return r;
        }

        void eval(bool sramResetDone, bool pValid, uint8_t pSet, uint8_t pBankMask,
                  bool trValid, uint8_t trSet, uint8_t trBankMask,
                  bool uValid, uint8_t uSet, uint8_t uBankMask, uint32_t uWayMask,
                  const std::array<int8_t, NWays>& uData) noexcept {
            hold_d = hold_q;
            predBankMaskNext_d  = pValid  ? pBankMask  : predBankMaskNext_q;
            trainBankMaskNext_d = trValid ? trBankMask : trainBankMaskNext_q;
            wen = {};

            bool realUValid = uValid && (uWayMask != 0u);
            for (size_t b = 0; b < NumBanks; ++b) {
                bool pR = pValid  && (((pBankMask  >> b) & 1u) != 0u);
                bool tR = trValid && (((trBankMask >> b) & 1u) != 0u);
                bool rValid = pR || tR;
                uint8_t rSet = pR ? pSet : trSet;

                Valid<ScWriteReq<NWays>> rd = wbuf[b].peekRead(0);
                bool doWrite = rd.valid && !rValid && sramResetDone;
                if (doWrite) {
                    wen[b]      = true;
                    wSet[b]     = rd.bits.setIdx;
                    wWayMask[b] = rd.bits.wayMask;
                    wData[b]    = rd.bits.wayData;
                }
                if (rValid && sramResetDone) {
                    hold_d[b] = sram[b][rSet];
                }

                bool wEn = realUValid && (((uBankMask >> b) & 1u) != 0u);
                std::array<Valid<ScWriteReq<NWays>>, 1> wbIn{};
                wbIn[0].valid = wEn;
                if (wEn) {
                    wbIn[0].bits.setIdx  = uSet;
                    wbIn[0].bits.wayMask = uWayMask;
                    wbIn[0].bits.wayData = uData;
                }
                std::array<bool, 1> wbReady{sramResetDone && !rValid};
                wbuf[b].eval(wbIn, wbReady, false,
                    [](const ScWriteReq<NWays>& x, const ScWriteReq<NWays>& y) { return x.setIdx == y.setIdx; },
                    [](const ScWriteReq<NWays>& oldE, const ScWriteReq<NWays>& newE, size_t) {
                        ScWriteReq<NWays> m = oldE;
                        m.wayMask = oldE.wayMask | newE.wayMask;
                        for (size_t w = 0; w < NWays; ++w) {
                            if ((newE.wayMask >> w) & 1u) m.wayData[w] = newE.wayData[w];
                        }
                        return m;
                    });
            }
        }

        void posedge() noexcept {
            for (size_t b = 0; b < NumBanks; ++b) {
                if (wen[b]) {
                    for (size_t w = 0; w < NWays; ++w) {
                        if ((wWayMask[b] >> w) & 1u) sram[b][wSet[b]][w] = wData[b][w];
                    }
                }
                hold_q[b] = hold_d[b];
                wbuf[b].posedge();
            }
            predBankMaskNext_q  = predBankMaskNext_d;
            trainBankMaskNext_q = trainBankMaskNext_d;
        }
    };

private:
    std::array<ScTableState<NumWays>, 2> pathTables{};
    std::array<ScTableState<NumWays>, 2> globalTables{};
    std::array<ScTableState<NumWays>, 2> bwTables{};
    ScTableState<NumWays> imliTable{};
    ScTableState<BiasWays> biasTable{};

    std::array<uint16_t, NumWays> scThreshold_q{}, scThreshold_d{};

    // Predict pipeline regs
    bool s1_chrValid_q = false, s1_chrValid_d = false;
    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;

    uint64_t s2_startPc_q = 0, s2_startPc_d = 0;
    std::array<int32_t, NumWays> s2_pathSum_q{}, s2_pathSum_d{};
    std::array<int32_t, NumWays> s2_globSum_q{}, s2_globSum_d{};
    std::array<int32_t, NumWays> s2_bwSum_q{}, s2_bwSum_d{};
    std::array<int32_t, NumWays> s2_imliSum_q{}, s2_imliSum_d{};
    std::array<int32_t, BiasWays> s2_biasSum_q{}, s2_biasSum_d{};

    ScMetaBundle meta_q{}, meta_d{};

    // Train T1 regs
    bool t1_fire_q = false, t1_fire_d = false;
    std::array<Valid<BranchInfoBundle>, 8> t1_branches_q{}, t1_branches_d{};
    ScMetaBundle t1_meta_q{}, t1_meta_d{};
    CommonHRResolveMeta t1_chr_q{}, t1_chr_d{};
    uint64_t t1_startPc_q = 0, t1_startPc_d = 0;
    uint8_t t1_bankMask_q = 0, t1_bankMask_d = 0;
    std::array<uint8_t, 2> t1_pathSet_q{}, t1_pathSet_d{};
    std::array<uint8_t, 2> t1_globSet_q{}, t1_globSet_d{};
    std::array<uint8_t, 2> t1_bwSet_q{}, t1_bwSet_d{};
    uint8_t t1_imliSet_q = 0, t1_imliSet_d = 0;
    uint8_t t1_biasSet_q = 0, t1_biasSet_d = 0;
    std::array<uint8_t, 8> t1_oldBiasLow_q{}, t1_oldBiasLow_d{};
    std::array<bool, 8> t1_scIdxHit_q{}, t1_scIdxHit_d{};
    std::array<uint8_t, 8> t1_scIdx_q{}, t1_scIdx_d{};
    std::array<bool, 8> t1_wTaken_q{}, t1_wTaken_d{};
    std::array<bool, 8> t1_wValidReg_q{}, t1_wValidReg_d{};

    // Train T2 regs
    bool t2_writeValid_q = false, t2_writeValid_d = false;
    uint8_t t2_bankMask_q = 0, t2_bankMask_d = 0;
    std::array<uint8_t, 2> t2_pathSet_q{}, t2_pathSet_d{};
    std::array<uint8_t, 2> t2_globSet_q{}, t2_globSet_d{};
    std::array<uint8_t, 2> t2_bwSet_q{}, t2_bwSet_d{};
    uint8_t t2_imliSet_q = 0, t2_imliSet_d = 0;
    uint8_t t2_biasSet_q = 0, t2_biasSet_d = 0;
    CommonHRResolveMeta t2_chr_q{}, t2_chr_d{};
    std::array<std::array<int8_t, NumWays>, 2> t2_oldPath_q{}, t2_oldPath_d{}, t2_newPath_q{}, t2_newPath_d{};
    std::array<std::array<int8_t, NumWays>, 2> t2_oldGlob_q{}, t2_oldGlob_d{}, t2_newGlob_q{}, t2_newGlob_d{};
    std::array<std::array<int8_t, NumWays>, 2> t2_oldBw_q{}, t2_oldBw_d{}, t2_newBw_q{}, t2_newBw_d{};
    std::array<int8_t, NumWays> t2_oldImli_q{}, t2_oldImli_d{}, t2_newImli_q{}, t2_newImli_d{};
    std::array<int8_t, BiasWays> t2_oldBias_q{}, t2_oldBias_d{}, t2_newBias_q{}, t2_newBias_d{};

    std::array<bool, 8> cur_scTaken{};
    std::array<bool, 8> cur_scUsed{};
    std::array<bool, 8> cur_sumAboveThres{};
    std::array<uint8_t, 8> cur_biasLowBits{};

    static inline uint8_t getBankMask(uint64_t pc) noexcept {
        return static_cast<uint8_t>(1u << ((pc >> 1) & 1u));
    }
    static inline uint8_t getSetBase(uint64_t pc) noexcept {
        return static_cast<uint8_t>((pc >> 5) & 0x7fu);
    }
    static inline uint8_t getWayIdx(uint8_t pos) noexcept {
        return static_cast<uint8_t>((pos & 0x7u) ^ ((pos >> 3) & 0x3u));
    }
    static inline int32_t getPercsum(int8_t ctr) noexcept {
        return (static_cast<int32_t>(ctr) << 1) | 1;
    }
    static inline bool aboveThres(int32_t sum, uint16_t th) noexcept {
        int32_t sth = static_cast<int32_t>(th);
        return (sum >= 0 && sum > sth) || (sum < 0 && sum < -sth);
    }
    static inline uint8_t foldUInt7(uint64_t hist, size_t histLen) noexcept {
        uint64_t r = 0;
        size_t chunks = (histLen + 6) / 7;
        for (size_t i = 0; i < chunks; ++i) {
            size_t lo = i * 7;
            size_t hi = std::min(lo + 7, histLen);
            r ^= (hist >> lo) & maskBits(hi - lo);
        }
        return static_cast<uint8_t>(r & 0x7fu);
    }

    static inline std::array<int8_t, NumWays> updateWayEntries(
        const std::array<int8_t, NumWays>& oldE,
        const std::array<bool, 8>& wValid,
        const std::array<bool, 8>& wTaken,
        const std::array<uint8_t, 8>& wayIdxVec,
        const std::array<uint8_t, 8>& scIdxVec,
        const ScMetaBundle& meta) noexcept {
        std::array<int8_t, NumWays> out{};
        for (size_t w = 0; w < NumWays; ++w) {
            int32_t inc = 0, dec = 0;
            for (size_t i = 0; i < 8; ++i) {
                uint8_t oldIdx = scIdxVec[i] & 7u;
                bool needUpd = wValid[i] && (((meta.tagePredValid >> (oldIdx)) & 1u) != 0u) &&
                               (((((meta.scPred >> (oldIdx)) & 1u) != 0u) != wTaken[i]) || !(((meta.sumAboveThres >> (oldIdx)) & 1u) != 0u));
                if (needUpd && wayIdxVec[i] == w) {
                    if (wTaken[i]) ++inc; else ++dec;
                }
            }
            out[w] = (inc >= dec)
                ? BpuCtr::signedIncStep(oldE[w], 6, inc - dec)
                : BpuCtr::signedDecStep(oldE[w], 6, dec - inc);
        }
        return out;
    }

    template <size_t NW>
    static inline uint32_t diffMask(const std::array<int8_t, NW>& a, const std::array<int8_t, NW>& b) noexcept {
        uint32_t m = 0;
        for (size_t w = 0; w < NW; ++w) {
            if (a[w] != b[w]) m |= (1u << w);
        }
        return m;
    }

public:
    void reset() noexcept {
        for (auto& t : pathTables) t.reset();
        for (auto& t : globalTables) t.reset();
        for (auto& t : bwTables) t.reset();
        imliTable.reset();
        biasTable.reset();

        scThreshold_q.fill(InitThres);
        scThreshold_d = scThreshold_q;
        s1_chrValid_q = s1_chrValid_d = false;
        s1_startPc_q = s1_startPc_d = 0;
        s2_startPc_q = s2_startPc_d = 0;
        s2_pathSum_q = s2_pathSum_d = {};
        s2_globSum_q = s2_globSum_d = {};
        s2_bwSum_q = s2_bwSum_d = {};
        s2_imliSum_q = s2_imliSum_d = {};
        s2_biasSum_q = s2_biasSum_d = {};
        meta_q = meta_d = {};

        t1_fire_q = t1_fire_d = false;
        t1_branches_q = t1_branches_d = {};
        t1_meta_q = t1_meta_d = {};
        t1_chr_q = t1_chr_d = {};
        t1_startPc_q = t1_startPc_d = 0;
        t1_bankMask_q = t1_bankMask_d = 0;
        t1_pathSet_q = t1_pathSet_d = {};
        t1_globSet_q = t1_globSet_d = {};
        t1_bwSet_q = t1_bwSet_d = {};
        t1_imliSet_q = t1_imliSet_d = 0;
        t1_biasSet_q = t1_biasSet_d = 0;
        t1_oldBiasLow_q = t1_oldBiasLow_d = {};
        t1_scIdxHit_q = t1_scIdxHit_d = {};
        t1_scIdx_q = t1_scIdx_d = {};
        t1_wTaken_q = t1_wTaken_d = {};
        t1_wValidReg_q = t1_wValidReg_d = {};

        t2_writeValid_q = t2_writeValid_d = false;
        t2_bankMask_q = t2_bankMask_d = 0;
        t2_pathSet_q = t2_pathSet_d = {};
        t2_globSet_q = t2_globSet_d = {};
        t2_bwSet_q = t2_bwSet_d = {};
        t2_imliSet_q = t2_imliSet_d = 0;
        t2_biasSet_q = t2_biasSet_d = 0;
        t2_chr_q = t2_chr_d = {};
        t2_oldPath_q = t2_oldPath_d = t2_newPath_q = t2_newPath_d = {};
        t2_oldGlob_q = t2_oldGlob_d = t2_newGlob_q = t2_newGlob_d = {};
        t2_oldBw_q = t2_oldBw_d = t2_newBw_q = t2_newBw_d = {};
        t2_oldImli_q = t2_oldImli_d = t2_newImli_q = t2_newImli_d = {};
        t2_oldBias_q = t2_oldBias_d = t2_newBias_q = t2_newBias_d = {};

        cur_scTaken = {}; cur_scUsed = {}; cur_sumAboveThres = {}; cur_biasLowBits = {};
    }

    // S2 combinational outputs (depends on MainBtb S2 result & Tage S2 providerTakenCtrVec)
    void evalOutputs(const std::array<Valid<BpuPred>, 8>& mbtbRes,
                     const std::array<Valid<uint8_t>, 8>& provCtrs) noexcept {
        std::array<int32_t, NumWays> sumPerc{};
        for (size_t w = 0; w < NumWays; ++w) {
            sumPerc[w] = s2_pathSum_q[w] + s2_globSum_q[w] + s2_bwSum_q[w] + s2_imliSum_q[w];
        }

        for (size_t i = 0; i < 8; ++i) {
            bool hit    = mbtbRes[i].valid && mbtbRes[i].bits.attribute.isConditional();
            bool pValid = provCtrs[i].valid;
            uint8_t ctr = provCtrs[i].bits & 7u;
            bool pTaken = BpuCtr::isPos(ctr, 3);

            uint8_t wayIdx  = getWayIdx(mbtbRes[i].bits.cfiPosition);
            uint8_t lowBits = static_cast<uint8_t>(((pValid && BpuCtr::isWeak(ctr, 3)) ? 2u : 0u) |
                                                   ((pValid && pTaken) ? 1u : 0u));
            uint8_t biasIdx = static_cast<uint8_t>((wayIdx << 2) | lowBits);

            int32_t totalSum = s2_biasSum_q[biasIdx] + sumPerc[wayIdx];
            bool scPred      = (totalSum >= 0);

            bool predValid   = hit && pValid;
            bool confHigh    = BpuCtr::isSat(ctr, 3);
            bool confMid     = BpuCtr::isMid(ctr, 3);
            bool confLow     = BpuCtr::isWeak(ctr, 3);

            bool conf = false;
            if (predValid && confHigh)     conf = aboveThres(totalSum, scThreshold_q[wayIdx] >> 4);
            else if (predValid && confMid) conf = aboveThres(totalSum, scThreshold_q[wayIdx] >> 5);
            else if (predValid && confLow) conf = aboveThres(totalSum, scThreshold_q[wayIdx] >> 6);

            cur_scTaken[i]       = scPred;
            cur_scUsed[i]        = conf;
            cur_sumAboveThres[i] = predValid ? conf : true;
            cur_biasLowBits[i]   = lowBits;
        }
    }

    [[nodiscard]] const std::array<bool, 8>& scTakenMask() const noexcept { return cur_scTaken; }
    [[nodiscard]] const std::array<bool, 8>& scUsed() const noexcept      { return cur_scUsed; }
    [[nodiscard]] const ScMetaBundle& meta() const noexcept               { return meta_q; }

    [[nodiscard]] bool evalTrainReady(bool enable, bool raw_s0_fire, uint64_t s0_startPc,
                                      const BpuTrainBundle& train) const noexcept {
        bool m_s0_fire = raw_s0_fire && enable;
        uint8_t s0_bMask = getBankMask(s0_startPc);
        uint8_t t0_bMask = getBankMask(train.startPc);

        bool needWrite = false;
        const auto& tm = train.meta.sc;
        for (size_t b = 0; b < 8; ++b) {
            const auto& br = train.branches[b];
            bool hit = false; uint8_t predIdx = 0;
            for (int i = 7; i >= 0; --i) {
                if (br.valid && train.meta.mbtb[i / 4][i % 4].hit(br.bits.cfiPosition)) {
                    hit = true; predIdx = static_cast<uint8_t>(i);
                }
            }
            bool tk = br.valid && br.bits.taken && br.bits.attribute.isConditional();
            if (br.valid && br.bits.attribute.isConditional() && hit && (((tm.tagePredValid >> (predIdx)) & 1u) != 0u) &&
                (!((((tm.useScPred >> (predIdx)) & 1u) != 0u) && ((((tm.scPred >> (predIdx)) & 1u) != 0u) == tk)) ||
                 !((((tm.useScPred >> (predIdx)) & 1u) != 0u) && (((tm.tagePredValid >> (predIdx)) & 1u) != 0u) && ((((tm.scPred >> (predIdx)) & 1u) != 0u) == (((tm.tagePred >> (predIdx)) & 1u) != 0u))))) {
                needWrite = true;
            }
        }
        return !(needWrite && m_s0_fire && (t0_bMask == s0_bMask));
    }

    void evalFull(bool enable, bool sramResetDone, const BpuStageCtrl& sc, uint64_t s0_startPc,
                  const std::array<Valid<uint8_t>, 8>& provCtrs,
                  const PhrBits& s0Phr, uint16_t s0Imli, const CommonHRResolveMeta& s0Chr,
                  const PhrBits& trainPhr, const BpuTrainBundle& train) noexcept {
        scThreshold_d = scThreshold_q;
        meta_d        = meta_q;

        bool m_s0_fire = sc.s0_fire && enable;
        bool m_s1_fire = sc.s1_fire && enable;
        bool m_s2_fire = sc.s2_fire && enable;
        bool m_t0_fire = sc.t0_fire && enable;

        // S0 indices
        uint64_t s0_pc = maskPc(s0_startPc);
        uint8_t s0_bMask = getBankMask(s0_pc);
        uint8_t s0_base  = getSetBase(s0_pc);
        std::array<uint8_t, 2> s0_pathIdx{
            static_cast<uint8_t>(s0_base ^ (s0Phr.foldHist(7, 8)  & 0x7fu)),
            static_cast<uint8_t>(s0_base ^ (s0Phr.foldHist(7, 16) & 0x7fu))
        };
        std::array<uint8_t, 2> s0_globIdx{
            static_cast<uint8_t>(s0_base ^ foldUInt7(s0Chr.ghr & 0xffULL, 8)),
            static_cast<uint8_t>(s0_base ^ foldUInt7(s0Chr.ghr & 0xffffULL, 16))
        };
        std::array<uint8_t, 2> s0_bwIdx{
            static_cast<uint8_t>(s0_base ^ foldUInt7(s0Chr.bw & 0xfULL, 4)),
            static_cast<uint8_t>(s0_base ^ foldUInt7(s0Chr.bw & 0xffULL, 8))
        };
        uint8_t s0_imliIdx = static_cast<uint8_t>(s0_base ^ foldUInt7(s0Imli & 0xffULL, 8));
        uint8_t s0_biasIdx = s0_base;

        if (m_s0_fire) {
            s1_chrValid_d = s0Chr.valid;
            s1_startPc_d  = s0_pc;
        } else {
            s1_chrValid_d = s1_chrValid_q;
            s1_startPc_d  = s1_startPc_q;
        }

        // S1 percsums
        auto pResp0 = pathTables[0].predResp();
        auto pResp1 = pathTables[1].predResp();
        auto gResp0 = s1_chrValid_q ? globalTables[0].predResp() : std::array<int8_t, NumWays>{};
        auto gResp1 = s1_chrValid_q ? globalTables[1].predResp() : std::array<int8_t, NumWays>{};
        auto bResp0 = s1_chrValid_q ? bwTables[0].predResp()     : std::array<int8_t, NumWays>{};
        auto bResp1 = s1_chrValid_q ? bwTables[1].predResp()     : std::array<int8_t, NumWays>{};
        auto iResp  = imliTable.predResp();
        auto biResp = biasTable.predResp();

        std::array<int32_t, NumWays> s1_pSum{}, s1_gSum{}, s1_bwSum{}, s1_iSum{};
        for (size_t w = 0; w < NumWays; ++w) {
            s1_pSum[w]  = getPercsum(pResp0[w]) + getPercsum(pResp1[w]);
            s1_gSum[w]  = getPercsum(gResp0[w]) + getPercsum(gResp1[w]);
            s1_bwSum[w] = getPercsum(bResp0[w]) + getPercsum(bResp1[w]);
            s1_iSum[w]  = getPercsum(iResp[w]);
        }
        std::array<int32_t, BiasWays> s1_biSum{};
        for (size_t w = 0; w < BiasWays; ++w) s1_biSum[w] = getPercsum(biResp[w]);

        if (m_s1_fire) {
            s2_startPc_d = s1_startPc_q;
            s2_pathSum_d = s1_pSum;
            s2_globSum_d = s1_gSum;
            s2_bwSum_d   = s1_bwSum;
            s2_imliSum_d = s1_iSum;
            s2_biasSum_d = s1_biSum;
        } else {
            s2_startPc_d = s2_startPc_q;
            s2_pathSum_d = s2_pathSum_q;
            s2_globSum_d = s2_globSum_q;
            s2_bwSum_d   = s2_bwSum_q;
            s2_imliSum_d = s2_imliSum_q;
            s2_biasSum_d = s2_biasSum_q;
        }

        if (m_s2_fire) {
            meta_d.scBiasLowerBits = cur_biasLowBits;
            uint8_t mScPred = 0, mTagePred = 0, mTageValid = 0, mUseSc = 0, mAbove = 0;
            for (size_t i = 0; i < 8; ++i) {
                uint8_t bit = static_cast<uint8_t>(1u << i);
                if (cur_scTaken[i]) mScPred |= bit;
                if (BpuCtr::isPos(provCtrs[i].bits, 3)) mTagePred |= bit;
                if (provCtrs[i].valid) mTageValid |= bit;
                if (cur_scUsed[i]) mUseSc |= bit;
                if (cur_sumAboveThres[i]) mAbove |= bit;
                meta_d.tageCtr[i] = provCtrs[i].bits & 7u;
            }
            meta_d.scPred        = mScPred;
            meta_d.tagePred      = mTagePred;
            meta_d.tagePredValid = mTageValid;
            meta_d.useScPred     = mUseSc;
            meta_d.sumAboveThres = mAbove;
        }

        // Train T0
        uint64_t t0_pc   = maskPc(train.startPc);
        uint8_t t0_bMask = getBankMask(t0_pc);
        uint8_t t0_base  = getSetBase(t0_pc);
        const auto& t0_chr = train.meta.commonHR;
        const auto& t0_tm  = train.meta.sc;

        std::array<uint8_t, 2> t0_pathIdx{
            static_cast<uint8_t>(t0_base ^ (trainPhr.foldHist(7, 8)  & 0x7fu)),
            static_cast<uint8_t>(t0_base ^ (trainPhr.foldHist(7, 16) & 0x7fu))
        };
        std::array<uint8_t, 2> t0_globIdx{
            static_cast<uint8_t>(t0_base ^ foldUInt7(t0_chr.ghr & 0xffULL, 8)),
            static_cast<uint8_t>(t0_base ^ foldUInt7(t0_chr.ghr & 0xffffULL, 16))
        };
        std::array<uint8_t, 2> t0_bwIdx{
            static_cast<uint8_t>(t0_base ^ foldUInt7(t0_chr.bw & 0xfULL, 4)),
            static_cast<uint8_t>(t0_base ^ foldUInt7(t0_chr.bw & 0xffULL, 8))
        };
        uint8_t t0_imliIdx = static_cast<uint8_t>(t0_base ^ foldUInt7(t0_chr.imli & 0xffULL, 8));
        uint8_t t0_biasIdx = t0_base;

        std::array<bool, 8> t0_scHit{};
        std::array<uint8_t, 8> t0_scIdx{};
        std::array<bool, 8> t0_wTaken{};
        std::array<bool, 8> t0_wValid{};
        bool t0_needWrite = false;
        for (size_t b = 0; b < 8; ++b) {
            const auto& br = train.branches[b];
            for (int i = 7; i >= 0; --i) {
                if (br.valid && train.meta.mbtb[i / 4][i % 4].hit(br.bits.cfiPosition)) {
                    t0_scHit[b] = true;
                    t0_scIdx[b] = static_cast<uint8_t>(i);
                }
            }
            t0_wTaken[b] = br.valid && br.bits.taken && br.bits.attribute.isConditional();
            uint8_t pIdx = t0_scIdx[b];
            t0_wValid[b] = br.valid && br.bits.attribute.isConditional() && t0_scHit[b] && (((t0_tm.tagePredValid >> (pIdx)) & 1u) != 0u) &&
                           (!((((t0_tm.useScPred >> (pIdx)) & 1u) != 0u) && ((((t0_tm.scPred >> (pIdx)) & 1u) != 0u) == t0_wTaken[b])) ||
                            !((((t0_tm.useScPred >> (pIdx)) & 1u) != 0u) && (((t0_tm.tagePredValid >> (pIdx)) & 1u) != 0u) && ((((t0_tm.scPred >> (pIdx)) & 1u) != 0u) == (((t0_tm.tagePred >> (pIdx)) & 1u) != 0u))));
            t0_needWrite |= t0_wValid[b];
        }

        // Train T1
        t1_fire_d = m_t0_fire;
        if (m_t0_fire) {
            t1_branches_d   = train.branches;
            t1_meta_d       = t0_tm;
            t1_chr_d        = t0_chr;
            t1_startPc_d    = t0_pc;
            t1_bankMask_d   = t0_bMask;
            t1_pathSet_d    = t0_pathIdx;
            t1_globSet_d    = t0_globIdx;
            t1_bwSet_d      = t0_bwIdx;
            t1_imliSet_d    = t0_imliIdx;
            t1_biasSet_d    = t0_biasIdx;
            t1_oldBiasLow_d = t0_tm.scBiasLowerBits;
            t1_scIdxHit_d   = t0_scHit;
            t1_scIdx_d      = t0_scIdx;
            t1_wTaken_d     = t0_wTaken;
            t1_wValidReg_d  = t0_wValid;
        } else {
            t1_branches_d   = t1_branches_q;
            t1_meta_d       = t1_meta_q;
            t1_chr_d        = t1_chr_q;
            t1_startPc_d    = t1_startPc_q;
            t1_bankMask_d   = t1_bankMask_q;
            t1_pathSet_d    = t1_pathSet_q;
            t1_globSet_d    = t1_globSet_q;
            t1_bwSet_d      = t1_bwSet_q;
            t1_imliSet_d    = t1_imliSet_q;
            t1_biasSet_d    = t1_biasSet_q;
            t1_oldBiasLow_d = t1_oldBiasLow_q;
            t1_scIdxHit_d   = t1_scIdxHit_q;
            t1_scIdx_d      = t1_scIdx_q;
            t1_wTaken_d     = t1_wTaken_q;
            t1_wValidReg_d  = t1_wValidReg_q;
        }

        std::array<std::array<int8_t, NumWays>, 2> t1_oldPath{pathTables[0].trainResp(), pathTables[1].trainResp()};
        std::array<std::array<int8_t, NumWays>, 2> t1_oldGlob = t1_chr_q.valid
            ? std::array<std::array<int8_t, NumWays>, 2>{globalTables[0].trainResp(), globalTables[1].trainResp()}
            : std::array<std::array<int8_t, NumWays>, 2>{};
        std::array<std::array<int8_t, NumWays>, 2> t1_oldBw = t1_chr_q.valid
            ? std::array<std::array<int8_t, NumWays>, 2>{bwTables[0].trainResp(), bwTables[1].trainResp()}
            : std::array<std::array<int8_t, NumWays>, 2>{};
        std::array<int8_t, NumWays> t1_oldImli  = imliTable.trainResp();
        std::array<int8_t, BiasWays> t1_oldBias = biasTable.trainResp();

        std::array<uint8_t, 8> t1_wayIdx{};
        std::array<bool, 8> t1_wValid{};
        bool t1_writeValid = false;
        for (size_t i = 0; i < 8; ++i) {
            t1_wayIdx[i] = getWayIdx(t1_branches_q[i].bits.cfiPosition);
            t1_wValid[i] = t1_wValidReg_q[i] && t1_fire_q;
            t1_writeValid |= t1_wValid[i];
        }

        if (t1_writeValid) {
            for (size_t w = 0; w < NumWays; ++w) {
                uint32_t inc = 0, dec = 0;
                for (size_t i = 0; i < 8; ++i) {
                    uint8_t oldIdx = t1_scIdx_q[i] & 7u;
                    bool scWrong   = (t1_wTaken_q[i] != (((t1_meta_q.scPred >> (oldIdx)) & 1u) != 0u));
                    bool needUpd   = t1_wValid[i] && (((t1_meta_q.tagePredValid >> (oldIdx)) & 1u) != 0u) &&
                                     (scWrong || !(((t1_meta_q.sumAboveThres >> (oldIdx)) & 1u) != 0u));
                    if (needUpd && t1_wayIdx[i] == w) {
                        if (scWrong) ++inc; else ++dec;
                    }
                }
                uint16_t upd = (inc >= dec)
                    ? static_cast<uint16_t>(BpuCtr::incStep(scThreshold_q[w], 13, inc - dec, true))
                    : static_cast<uint16_t>(BpuCtr::decStep(scThreshold_q[w], 13, dec - inc, true));
                if (upd >= MinThres && upd <= RealMaxThres) {
                    scThreshold_d[w] = upd;
                }
            }
        }

        std::array<std::array<int8_t, NumWays>, 2> t1_newPath{
            updateWayEntries(t1_oldPath[0], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q),
            updateWayEntries(t1_oldPath[1], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q)
        };
        std::array<std::array<int8_t, NumWays>, 2> t1_newGlob{
            updateWayEntries(t1_oldGlob[0], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q),
            updateWayEntries(t1_oldGlob[1], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q)
        };
        std::array<std::array<int8_t, NumWays>, 2> t1_newBw{
            updateWayEntries(t1_oldBw[0], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q),
            updateWayEntries(t1_oldBw[1], t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q)
        };
        std::array<int8_t, NumWays> t1_newImli =
            updateWayEntries(t1_oldImli, t1_wValid, t1_wTaken_q, t1_wayIdx, t1_scIdx_q, t1_meta_q);

        std::array<int8_t, BiasWays> t1_newBias{};
        for (size_t w = 0; w < BiasWays; ++w) {
            int32_t inc = 0, dec = 0;
            for (size_t i = 0; i < 8; ++i) {
                uint8_t oldIdx  = t1_scIdx_q[i] & 7u;
                uint8_t biasWay = static_cast<uint8_t>((t1_wayIdx[i] << 2) | (t1_oldBiasLow_q[oldIdx] & 3u));
                bool needUpd    = t1_wValid[i] && (((t1_meta_q.tagePredValid >> (oldIdx)) & 1u) != 0u) &&
                                  (((((t1_meta_q.scPred >> (oldIdx)) & 1u) != 0u) != t1_wTaken_q[i]) || !(((t1_meta_q.sumAboveThres >> (oldIdx)) & 1u) != 0u));
                if (needUpd && biasWay == w) {
                    if (t1_wTaken_q[i]) ++inc; else ++dec;
                }
            }
            t1_newBias[w] = (inc >= dec)
                ? BpuCtr::signedIncStep(t1_oldBias[w], 6, inc - dec)
                : BpuCtr::signedDecStep(t1_oldBias[w], 6, dec - inc);
        }

        // Train T2
        t2_writeValid_d = t1_writeValid;
        if (t1_fire_q) {
            t2_bankMask_d = t1_bankMask_q;
            t2_pathSet_d  = t1_pathSet_q;
            t2_globSet_d  = t1_globSet_q;
            t2_bwSet_d    = t1_bwSet_q;
            t2_imliSet_d  = t1_imliSet_q;
            t2_biasSet_d  = t1_biasSet_q;
            t2_chr_d      = t1_chr_q;
            t2_oldPath_d  = t1_oldPath;
            t2_newPath_d  = t1_newPath;
            t2_oldGlob_d  = t1_oldGlob;
            t2_newGlob_d  = t1_newGlob;
            t2_oldBw_d    = t1_oldBw;
            t2_newBw_d    = t1_newBw;
            t2_oldImli_d  = t1_oldImli;
            t2_newImli_d  = t1_newImli;
            t2_oldBias_d  = t1_oldBias;
            t2_newBias_d  = t1_newBias;
        } else {
            t2_bankMask_d = t2_bankMask_q;
            t2_pathSet_d  = t2_pathSet_q;
            t2_globSet_d  = t2_globSet_q;
            t2_bwSet_d    = t2_bwSet_q;
            t2_imliSet_d  = t2_imliSet_q;
            t2_biasSet_d  = t2_biasSet_q;
            t2_chr_d      = t2_chr_q;
            t2_oldPath_d  = t2_oldPath_q;
            t2_newPath_d  = t2_newPath_q;
            t2_oldGlob_d  = t2_oldGlob_q;
            t2_newGlob_d  = t2_newGlob_q;
            t2_oldBw_d    = t2_oldBw_q;
            t2_newBw_d    = t2_newBw_q;
            t2_oldImli_d  = t2_oldImli_q;
            t2_newImli_d  = t2_newImli_q;
            t2_oldBias_d  = t2_oldBias_q;
            t2_newBias_d  = t2_newBias_q;
        }

        // Evaluate all 8 ScTables
        bool trBase = m_t0_fire && t0_needWrite;
        for (size_t i = 0; i < 2; ++i) {
            pathTables[i].eval(sramResetDone,
                m_s0_fire, s0_pathIdx[i], s0_bMask,
                trBase, t0_pathIdx[i], t0_bMask,
                t2_writeValid_q, t2_pathSet_q[i], t2_bankMask_q,
                diffMask(t2_oldPath_q[i], t2_newPath_q[i]), t2_newPath_q[i]);

            globalTables[i].eval(sramResetDone,
                m_s0_fire && s0Chr.valid, s0_globIdx[i], s0_bMask,
                trBase && t0_chr.valid, t0_globIdx[i], t0_bMask,
                t2_writeValid_q && t2_chr_q.valid, t2_globSet_q[i], t2_bankMask_q,
                diffMask(t2_oldGlob_q[i], t2_newGlob_q[i]), t2_newGlob_q[i]);

            bwTables[i].eval(sramResetDone,
                m_s0_fire && s0Chr.valid, s0_bwIdx[i], s0_bMask,
                trBase && t0_chr.valid, t0_bwIdx[i], t0_bMask,
                t2_writeValid_q && t2_chr_q.valid, t2_bwSet_q[i], t2_bankMask_q,
                diffMask(t2_oldBw_q[i], t2_newBw_q[i]), t2_newBw_q[i]);
        }
        imliTable.eval(sramResetDone,
            m_s0_fire, s0_imliIdx, s0_bMask,
            trBase, t0_imliIdx, t0_bMask,
            t2_writeValid_q, t2_imliSet_q, t2_bankMask_q,
            diffMask(t2_oldImli_q, t2_newImli_q), t2_newImli_q);

        biasTable.eval(sramResetDone,
            m_s0_fire, s0_biasIdx, s0_bMask,
            trBase, t0_biasIdx, t0_bMask,
            t2_writeValid_q, t2_biasSet_q, t2_bankMask_q,
            diffMask(t2_oldBias_q, t2_newBias_q), t2_newBias_q);
    }

    void posedge() noexcept {
        for (auto& t : pathTables) t.posedge();
        for (auto& t : globalTables) t.posedge();
        for (auto& t : bwTables) t.posedge();
        imliTable.posedge();
        biasTable.posedge();

        scThreshold_q = scThreshold_d;
        s1_chrValid_q = s1_chrValid_d;
        s1_startPc_q  = s1_startPc_d;
        s2_startPc_q  = s2_startPc_d;
        s2_pathSum_q  = s2_pathSum_d;
        s2_globSum_q  = s2_globSum_d;
        s2_bwSum_q    = s2_bwSum_d;
        s2_imliSum_q  = s2_imliSum_d;
        s2_biasSum_q  = s2_biasSum_d;
        meta_q        = meta_d;

        t1_fire_q       = t1_fire_d;
        t1_branches_q   = t1_branches_d;
        t1_meta_q       = t1_meta_d;
        t1_chr_q        = t1_chr_d;
        t1_startPc_q    = t1_startPc_d;
        t1_bankMask_q   = t1_bankMask_d;
        t1_pathSet_q    = t1_pathSet_d;
        t1_globSet_q    = t1_globSet_d;
        t1_bwSet_q      = t1_bwSet_d;
        t1_imliSet_q    = t1_imliSet_d;
        t1_biasSet_q    = t1_biasSet_d;
        t1_oldBiasLow_q = t1_oldBiasLow_d;
        t1_scIdxHit_q   = t1_scIdxHit_d;
        t1_scIdx_q      = t1_scIdx_d;
        t1_wTaken_q     = t1_wTaken_d;
        t1_wValidReg_q  = t1_wValidReg_d;

        t2_writeValid_q = t2_writeValid_d;
        t2_bankMask_q   = t2_bankMask_d;
        t2_pathSet_q    = t2_pathSet_d;
        t2_globSet_q    = t2_globSet_d;
        t2_bwSet_q      = t2_bwSet_d;
        t2_imliSet_q    = t2_imliSet_d;
        t2_biasSet_q    = t2_biasSet_d;
        t2_chr_q        = t2_chr_d;
        t2_oldPath_q    = t2_oldPath_d;
        t2_newPath_q    = t2_newPath_d;
        t2_oldGlob_q    = t2_oldGlob_d;
        t2_newGlob_q    = t2_newGlob_d;
        t2_oldBw_q      = t2_oldBw_d;
        t2_newBw_q      = t2_newBw_d;
        t2_oldImli_q    = t2_oldImli_d;
        t2_newImli_q    = t2_newImli_d;
        t2_oldBias_q    = t2_oldBias_d;
        t2_newBias_q    = t2_newBias_d;
    }
};

// =============================================================================
// 12. IttagePredictor (Ittage.scala + IttageTable.scala + RegionWays.scala)
// =============================================================================
class IttagePredictor {
public:
    static constexpr size_t NumTables  = 5;
    static constexpr size_t NumBanks   = 2;
    static constexpr size_t MaxSets    = 256;
    static constexpr size_t RegionNums = 16;
    static constexpr std::array<size_t, NumTables> SetsPerBank{128, 128, 256, 256, 256};
    static constexpr std::array<size_t, NumTables> SetIdxW{7, 7, 8, 8, 8};
    static constexpr std::array<size_t, NumTables> HistLens{4, 8, 13, 16, 32};

    // Exact 38-bit packed IttageEntry matching SplittedSRAMTemplate_70.sv:
    // [37]=valid, [36:28]=tag(9), [27:26]=confCnt(2), [25:7]=offset_addr(19),
    // [6:3]=pointer(4), [2]=usePcRegion(1), [1]=usefulCnt(1), [0]=paddingBit(1)
    static constexpr uint64_t AllBitmask38  = (1ULL << 38) - 1ULL;
    static constexpr uint64_t NoUsBitmask38 = AllBitmask38 & ~1ULL; // bits [37:1]
    static constexpr uint64_t UsBitmask38   = 1ULL;                 // bit [0]

    struct OffsetBundle {
        uint32_t offsetAddr = 0; // 19 bits: (byte_target >> 1) & 0x7ffff
        uint8_t pointer = 0;     // 4 bits
        bool usePcRegion = false;
    };

    struct IttageWReq {
        uint16_t setIdx = 0;
        uint64_t rawEntry = 0;
        uint64_t bitmask = 0;
        constexpr bool operator==(const IttageWReq& o) const noexcept {
            return setIdx == o.setIdx && rawEntry == o.rawEntry && bitmask == o.bitmask;
        }
    };

    struct TableUpdateIn {
        bool valid = false;
        bool resetUsefulCnt = false;
        bool correct = false;
        bool alloc = false;
        uint8_t oldCnt = 0;
        bool usefulCntValid = false;
        uint8_t usefulCnt = 0;
        OffsetBundle targetOffset{};
        OffsetBundle oldTargetOffset{};
        uint64_t startPc = 0;
        PhrBits foldedHist{};
    };

    struct TableResp {
        bool valid = false;
        uint8_t cnt = 0;
        uint8_t usefulCnt = 0;
        OffsetBundle targetOffset{};
    };

    struct TableState {
        std::array<std::array<uint64_t, MaxSets>, NumBanks> sram{};
        std::array<uint64_t, NumBanks> hold_q{}, hold_d{};
        std::array<BpuSimpleWriteBuffer<IttageWReq, 4, 1>, NumBanks> wbuf{};

        uint16_t s1_setIdx_q = 0, s1_setIdx_d = 0;
        uint16_t s1_tag_q = 0, s1_tag_d = 0;
        uint8_t s1_bankMask_q = 0, s1_bankMask_d = 0;
        bool s1_valid_q = false, s1_valid_d = false;

        bool needReset_q = false, needReset_d = false;
        uint16_t resetSet_q = 0, resetSet_d = 0;

        TableUpdateIn upd_q{}, upd_d{};

        std::array<bool, NumBanks> wen{};
        std::array<uint16_t, NumBanks> wSet{};
        std::array<uint64_t, NumBanks> wRaw{};
        std::array<uint64_t, NumBanks> wMask{};
    };

private:
    std::array<TableState, NumTables> tables{};

    // RegionWays (16 entries + 16-way PLRU)
    std::array<bool, RegionNums> regValid_q{}, regValid_d{};
    std::array<uint64_t, RegionNums> regVal_q{}, regVal_d{};
    uint64_t regPlru_q = 0, regPlru_d = 0;

    uint8_t tickCnt_q = 0, tickCnt_d = 0;
    MaxPeriodLfsr15 lfsr{};

    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
    uint64_t s2_startPc_q = 0, s2_startPc_d = 0;

    uint64_t s3_ittageTarget_q = 0, s3_ittageTarget_d = 0;
    uint64_t s3_provTarget_q = 0, s3_provTarget_d = 0;
    uint64_t s3_altTarget_q = 0, s3_altTarget_d = 0;
    bool s3_provided_q = false, s3_provided_d = false;
    uint8_t s3_provider_q = 0, s3_provider_d = 0;
    bool s3_altProvided_q = false, s3_altProvided_d = false;
    uint8_t s3_altProvider_q = 0, s3_altProvider_d = 0;
    uint8_t s3_provUseful_q = 0, s3_provUseful_d = 0;
    uint8_t s3_provCnt_q = 0, s3_provCnt_d = 0;
    uint8_t s3_altCnt_q = 0, s3_altCnt_d = 0;
    bool s3_allocValid_q = false, s3_allocValid_d = false;
    uint8_t s3_allocBits_q = 0, s3_allocBits_d = 0;

    // T1 regs
    bool t1_fire_q = false, t1_fire_d = false;
    BpuTrainBundle t1_train_q{}, t1_train_d{};
    IttageMetaBundle t1_meta_q{}, t1_meta_d{};
    PhrBits t1_trainPhr_q{}, t1_trainPhr_d{};

    bool cur_predHit = false;
    uint64_t cur_predTarget = 0;
    IttageMetaBundle cur_meta{};

    static inline uint64_t packEntry(bool valid, uint16_t tag, uint8_t conf,
                                     const OffsetBundle& off, uint8_t u) noexcept {
        return ((valid ? 1ULL : 0ULL) << 37) |
               ((static_cast<uint64_t>(tag) & 0x1ffULL) << 28) |
               ((static_cast<uint64_t>(conf) & 0x3ULL) << 26) |
               ((static_cast<uint64_t>(off.offsetAddr) & 0x7ffffULL) << 7) |
               ((static_cast<uint64_t>(off.pointer) & 0xfULL) << 3) |
               ((off.usePcRegion ? 1ULL : 0ULL) << 2) |
               ((static_cast<uint64_t>(u) & 0x1ULL) << 1);
    }

    static inline void unpackEntry(uint64_t raw, bool& valid, uint16_t& tag, uint8_t& conf,
                                   OffsetBundle& off, uint8_t& u) noexcept {
        valid           = ((raw >> 37) & 1ULL) != 0ULL;
        tag             = static_cast<uint16_t>((raw >> 28) & 0x1ffULL);
        conf            = static_cast<uint8_t>((raw >> 26) & 0x3ULL);
        off.offsetAddr  = static_cast<uint32_t>((raw >> 7) & 0x7ffffULL);
        off.pointer     = static_cast<uint8_t>((raw >> 3) & 0xfULL);
        off.usePcRegion = ((raw >> 2) & 1ULL) != 0ULL;
        u               = static_cast<uint8_t>((raw >> 1) & 0x1ULL);
    }

    static inline void computeHash(size_t t, uint64_t pc, const PhrBits& phr,
                                   uint8_t& bankIdx, uint16_t& setIdx, uint16_t& tag) noexcept {
        uint64_t unh = maskPc(pc) >> 1;
        size_t sw    = SetIdxW[t];
        size_t h     = HistLens[t];
        bankIdx      = static_cast<uint8_t>(unh & 1ULL);
        uint16_t sb  = static_cast<uint16_t>((unh >> 1) & maskBits(sw));
        uint16_t ifh = static_cast<uint16_t>(phr.foldHist(std::min<size_t>(h, sw), h) & maskBits(sw));
        setIdx       = static_cast<uint16_t>((sb ^ ifh) & maskBits(sw));
        uint16_t tb  = static_cast<uint16_t>((unh >> (sw + 1)) & 0x1ffULL);
        uint16_t tfh = static_cast<uint16_t>(phr.foldHist(std::min<size_t>(h, 9), h) & 0x1ffULL);
        uint16_t afh = static_cast<uint16_t>(phr.foldHist(std::min<size_t>(h, 8), h) & 0xffULL);
        tag          = static_cast<uint16_t>((tb ^ tfh ^ (afh << 1)) & 0x1ffULL);
    }

    // Match Ittage.sv:2725-2730 & 2785-2789: 5-bit PriorityEncoder returns 3'h7 when all 5 bits are 0,
    // so (allocSlots >> s2_maskedEntry)[0] is 0 when (allocSlots & allocLfsr) == 0 instead of falsely hitting table 4.
    static inline uint8_t chiselPrioEnc5(uint8_t x) noexcept {
        return (x & 1u) ? 0u : ((x & 2u) ? 1u : ((x & 4u) ? 2u : ((x & 8u) ? 3u : ((x & 16u) ? 4u : 7u))));
    }

    [[nodiscard]] TableResp getTableResp(size_t t) const noexcept {
        const auto& tb = tables[t];
        uint64_t raw = 0;
        for (size_t b = 0; b < NumBanks; ++b) {
            if ((tb.s1_bankMask_q >> b) & 1u) raw = tb.hold_q[b];
        }
        bool v = false; uint16_t tg = 0; uint8_t conf = 0, u = 0; OffsetBundle off{};
        unpackEntry(raw, v, tg, conf, off, u);
        TableResp r{};
        r.valid        = v && (tg == tb.s1_tag_q) && tb.s1_valid_q;
        r.cnt          = conf;
        r.usefulCnt    = u;
        r.targetOffset = off;
        return r;
    }

public:
    void reset() noexcept {
        for (auto& tb : tables) {
            tb = TableState{};
            for (auto& wb : tb.wbuf) wb.reset();
        }
        regValid_q = regValid_d = {};
        regVal_q = regVal_d = {};
        regPlru_q = regPlru_d = 0;
        tickCnt_q = tickCnt_d = 0;
        lfsr.reset();

        s1_startPc_q = s1_startPc_d = 0;
        s2_startPc_q = s2_startPc_d = 0;

        s3_ittageTarget_q = s3_ittageTarget_d = 0;
        s3_provTarget_q = s3_provTarget_d = 0;
        s3_altTarget_q = s3_altTarget_d = 0;
        s3_provided_q = s3_provided_d = false;
        s3_provider_q = s3_provider_d = 0;
        s3_altProvided_q = s3_altProvided_d = false;
        s3_altProvider_q = s3_altProvider_d = 0;
        s3_provUseful_q = s3_provUseful_d = 0;
        s3_provCnt_q = s3_provCnt_d = 0;
        s3_altCnt_q = s3_altCnt_d = 0;
        s3_allocValid_q = s3_allocValid_d = false;
        s3_allocBits_q = s3_allocBits_d = 0;

        t1_fire_q = t1_fire_d = false;
        t1_train_q = t1_train_d = {};
        t1_meta_q = t1_meta_d = {};
        t1_trainPhr_q = t1_trainPhr_d = {};

        cur_predHit = false; cur_predTarget = 0; cur_meta = {};
    }

    // S3 combinational outputs (depends on enable & raw s3_fire)
    void evalOutputs(bool enable, bool raw_s3_fire) noexcept {
        bool m_s3_fire = raw_s3_fire && enable;
        cur_predHit    = m_s3_fire && s3_provided_q;
        cur_predTarget = s3_ittageTarget_q;

        cur_meta.valid             = m_s3_fire;
        cur_meta.providerValid     = s3_provided_q;
        cur_meta.providerBits      = s3_provider_q;
        cur_meta.altProviderValid  = s3_altProvided_q;
        cur_meta.altProviderBits   = s3_altProvider_q;
        cur_meta.altDiffers        = s3_altProvided_q && (s3_provTarget_q != s3_altTarget_q);
        cur_meta.providerUsefulCnt = s3_provUseful_q;
        cur_meta.providerCnt       = s3_provCnt_q;
        cur_meta.altProviderCnt    = s3_altCnt_q;
        cur_meta.allocateValid     = s3_allocValid_q;
        cur_meta.allocateBits      = s3_allocBits_q;
        cur_meta.providerTarget    = maskPc(s3_provTarget_q);
        cur_meta.altProviderTarget = maskPc(s3_altTarget_q);
    }

    [[nodiscard]] bool predHit() const noexcept               { return cur_predHit; }
    [[nodiscard]] uint64_t predTarget() const noexcept        { return cur_predTarget; }
    [[nodiscard]] const IttageMetaBundle& meta() const noexcept { return cur_meta; }

    void evalFull(bool enable, bool sramResetDone, const BpuStageCtrl& sc, uint64_t s0_startPc,
                  const PhrBits& s1Phr, const PhrBits& trainPhr, const BpuTrainBundle& train) noexcept {
        lfsr.eval();
        regValid_d = regValid_q;
        regVal_d   = regVal_q;
        regPlru_d  = regPlru_q;
        tickCnt_d  = tickCnt_q;

        bool m_s0_fire = sc.s0_fire && enable;
        bool m_s1_fire = sc.s1_fire && enable;
        bool m_s2_fire = sc.s2_fire && enable;
        bool m_t0_fire = sc.t0_fire && enable;

        s1_startPc_d = m_s0_fire ? maskGuardedPc(s0_startPc) : s1_startPc_q;
        s2_startPc_d = m_s1_fire ? s1_startPc_q              : s2_startPc_q;

        // S2 selection from table responses
        std::array<TableResp, NumTables> s2_resps{};
        std::array<uint64_t, NumTables> regTargets{};
        for (size_t t = 0; t < NumTables; ++t) {
            s2_resps[t] = getTableResp(t);
            const auto& off = s2_resps[t].targetOffset;
            uint64_t low20  = (static_cast<uint64_t>(off.offsetAddr) & 0x7ffffULL) << 1;
            uint8_t ptr     = off.pointer & 0xfu;
            if (regValid_q[ptr] && !off.usePcRegion) {
                uint64_t guardBit = (s2_startPc_q >> 50) & 1ULL;
                regTargets[t] = maskGuardedPc((guardBit << 50) | ((regVal_q[ptr] & maskBits(30)) << 20) | low20);
            } else {
                uint64_t pcReg31 = (s2_startPc_q >> 20) & maskBits(31);
                regTargets[t] = maskGuardedPc((pcReg31 << 20) | low20);
            }
        }

        // ParallelSelectTwo(inputRes.reverse): highest table index first
        bool provided = false, altProvided = false;
        size_t provIdx = 0, altIdx = 0;
        for (int t = static_cast<int>(NumTables) - 1; t >= 0; --t) {
            if (s2_resps[t].valid) {
                if (!provided) { provided = true; provIdx = static_cast<size_t>(t); }
                else if (!altProvided) { altProvided = true; altIdx = static_cast<size_t>(t); break; }
            }
        }
        uint8_t provCnt  = provided    ? s2_resps[provIdx].cnt       : 0u;
        uint8_t provUs   = provided    ? s2_resps[provIdx].usefulCnt : 0u;
        uint8_t altCnt   = altProvided ? s2_resps[altIdx].cnt        : 0u;
        uint64_t provTgt = provided    ? regTargets[provIdx]         : 0ULL;
        uint64_t altTgt  = altProvided ? regTargets[altIdx]          : 0ULL;
        bool provNull    = (provCnt == 0u);

        uint64_t s2_tgt = 0ULL;
        if (provided && !(provNull && altProvided)) s2_tgt = provTgt;
        else if (provNull && altProvided)           s2_tgt = altTgt;

        uint8_t rawSlots = 0;
        for (size_t t = 0; t < NumTables; ++t) {
            if (!s2_resps[t].valid && (s2_resps[t].usefulCnt == 0u)) rawSlots |= static_cast<uint8_t>(1u << t);
        }
        uint8_t lowerMask = provided ? static_cast<uint8_t>((1u << (provIdx + 1)) - 1u) : 0u;
        uint8_t allocSlots = static_cast<uint8_t>(rawSlots & (~lowerMask) & 0x1fu);
        uint8_t allocLfsr  = static_cast<uint8_t>(lfsr.out() & 0x1fu);
        uint8_t firstE     = chiselPrioEnc5(allocSlots);
        uint8_t maskedE    = chiselPrioEnc5(static_cast<uint8_t>(allocSlots & allocLfsr));
        uint8_t allocE     = (((allocSlots >> maskedE) & 1u) != 0u) ? maskedE : firstE;

        if (m_s2_fire) {
            s3_ittageTarget_d = s2_tgt;
            s3_provTarget_d   = provTgt;
            s3_altTarget_d    = altTgt;
            s3_provided_d     = provided;
            s3_provider_d     = static_cast<uint8_t>(provIdx);
            s3_altProvided_d  = altProvided;
            s3_altProvider_d  = static_cast<uint8_t>(altIdx);
            s3_provUseful_d   = provUs;
            s3_provCnt_d      = provCnt;
            s3_altCnt_d       = altCnt;
            s3_allocValid_d   = (allocSlots != 0u);
            s3_allocBits_d    = allocE;
        } else {
            s3_ittageTarget_d = s3_ittageTarget_q;
            s3_provTarget_d   = s3_provTarget_q;
            s3_altTarget_d    = s3_altTarget_q;
            s3_provided_d     = s3_provided_q;
            s3_provider_d     = s3_provider_q;
            s3_altProvided_d  = s3_altProvided_q;
            s3_altProvider_d  = s3_altProvider_q;
            s3_provUseful_d   = s3_provUseful_q;
            s3_provCnt_d      = s3_provCnt_q;
            s3_altCnt_d       = s3_altCnt_q;
            s3_allocValid_d   = s3_allocValid_q;
            s3_allocBits_d    = s3_allocBits_q;
        }

        // Train T0 -> T1
        t1_fire_d = m_t0_fire;
        if (m_t0_fire) {
            t1_train_d    = train;
            t1_trainPhr_d = trainPhr;
            const auto& m0 = train.meta.ittage;
            t1_meta_d      = m0;
            if (!m0.providerValid) {
                t1_meta_d.providerBits   = t1_meta_q.providerBits;
                t1_meta_d.providerTarget = t1_meta_q.providerTarget;
            }
            if (!m0.allocateValid) {
                t1_meta_d.allocateBits = t1_meta_q.allocateBits;
            }
            if (!m0.altProviderValid) {
                t1_meta_d.altProviderBits = t1_meta_q.altProviderBits;
            }
            if (!(m0.providerValid && m0.altProviderValid && (m0.providerCnt == 0u))) {
                t1_meta_d.altProviderTarget = t1_meta_q.altProviderTarget;
            }
        } else {
            t1_train_d    = t1_train_q;
            t1_meta_d     = t1_meta_q;
            t1_trainPhr_d = t1_trainPhr_q;
        }

        // Train T1 logic
        bool hasTrBr = false; size_t trBrIdx = 0;
        for (size_t i = 0; i < 8; ++i) {
            const auto& br = t1_train_q.branches[i];
            if (br.valid && br.bits.attribute.needIttage() && br.bits.taken && !hasTrBr) {
                hasTrBr = true; trBrIdx = i;
            }
        }
        bool updateValid   = hasTrBr && t1_fire_q;
        bool updateMisPred = hasTrBr && t1_train_q.branches[trBrIdx].bits.mispredict;
        uint64_t realTgt   = maskPc(t1_train_q.branches[trBrIdx].bits.target);
        uint64_t updPc     = maskPc(t1_train_q.startPc);

        bool provCorrect = t1_meta_q.providerValid && (maskPc(t1_meta_q.providerTarget) == realTgt);
        bool provUnconf  = (t1_meta_q.providerCnt == 0u);
        bool doAllocCond = updateValid && updateMisPred && !(provCorrect && provUnconf);
        bool anyAlloc    = doAllocCond && t1_meta_q.allocateValid && (t1_meta_q.allocateBits < NumTables);

        if (doAllocCond) {
            tickCnt_d = static_cast<uint8_t>(BpuCtr::update(tickCnt_q, 8, !t1_meta_q.allocateValid, true));
        }
        bool updateResetUseful = false;
        if (tickCnt_q == 255u) {
            // Note: in Chisel when(tickCnt.isSaturatePositive) runs after tickCnt.selfUpdate, checking old tickCnt_q!
            tickCnt_d         = 0;
            updateResetUseful = true;
        }

        // RegionWays update & write
        uint64_t pcRegion      = (updPc   >> 20) & maskBits(30);
        uint64_t realTgtRegion = (realTgt >> 20) & maskBits(30);
        bool realUsePcRegion   = (realTgtRegion == pcRegion);
        bool rWriteValid       = !realUsePcRegion && anyAlloc;

        bool rWriteHit = false; uint8_t rWriteHitIdx = 0;
        bool rAnyInvalid = false; uint8_t rFirstInvalid = 0;
        for (size_t w = 0; w < RegionNums; ++w) {
            if (regValid_q[w] && regVal_q[w] == realTgtRegion && !rWriteHit) {
                rWriteHit = true; rWriteHitIdx = static_cast<uint8_t>(w);
            }
            if (!regValid_q[w] && !rAnyInvalid) {
                rAnyInvalid = true; rFirstInvalid = static_cast<uint8_t>(w);
            }
        }
        uint8_t rReplWay = static_cast<uint8_t>(PseudoLRU::getReplaceWay(regPlru_q, RegionNums) & 0xfu);
        uint8_t rWritePtr = rWriteHit ? rWriteHitIdx : (rAnyInvalid ? rFirstInvalid : rReplWay);

        if (rWriteValid) {
            regValid_d[rWritePtr] = true;
            regVal_d[rWritePtr]   = realTgtRegion;
            regPlru_d             = PseudoLRU::getNextState(regPlru_q, rWritePtr, RegionNums);
        }

        auto lookupRegion = [&](uint64_t tgt) -> OffsetBundle {
            OffsetBundle ob{};
            ob.offsetAddr = static_cast<uint32_t>((tgt >> 1) & 0x7ffffULL);
            uint64_t reg  = (tgt >> 20) & maskBits(30);
            bool bypass   = rWriteValid && (reg == realTgtRegion);
            bool hit      = false; uint8_t ptr = 0;
            for (size_t w = 0; w < RegionNums; ++w) {
                if (regValid_q[w] && regVal_q[w] == reg && !hit) {
                    hit = true; ptr = static_cast<uint8_t>(w);
                }
            }
            ob.pointer     = bypass ? rWritePtr : ptr;
            ob.usePcRegion = !(hit || bypass);
            return ob;
        };

        OffsetBundle realOff{};
        realOff.offsetAddr  = static_cast<uint32_t>((realTgt >> 1) & 0x7ffffULL);
        realOff.pointer     = rWritePtr;
        realOff.usePcRegion = realUsePcRegion || !anyAlloc;

        OffsetBundle metaProvOff = lookupRegion(maskPc(t1_meta_q.providerTarget));
        OffsetBundle metaAltOff  = lookupRegion(maskPc(t1_meta_q.altProviderTarget));

        std::array<bool, NumTables> uMask{};
        std::array<bool, NumTables> uUsMask{};
        std::array<bool, NumTables> uCorr{};
        std::array<bool, NumTables> uAlloc{};
        std::array<uint8_t, NumTables> uOldCnt{};
        std::array<uint8_t, NumTables> uUsCnt{};
        std::array<OffsetBundle, NumTables> uTgtOff{}, uOldTgtOff{};

        bool usedAltPred = t1_meta_q.altProviderValid && provUnconf;
        uint8_t provUsVal = !t1_meta_q.altDiffers ? t1_meta_q.providerUsefulCnt : (provCorrect ? 1u : 0u);
        if (updateValid && t1_meta_q.providerValid) {
            if (usedAltPred && updateMisPred && t1_meta_q.altProviderBits < NumTables) {
                size_t ap = t1_meta_q.altProviderBits;
                uMask[ap]      = true;
                uUsMask[ap]    = false;
                uUsCnt[ap]     = provUsVal;
                uCorr[ap]      = false;
                uOldCnt[ap]    = t1_meta_q.altProviderCnt;
                uAlloc[ap]     = false;
                uTgtOff[ap]    = realOff;
                uOldTgtOff[ap] = metaAltOff;
            }
            if (t1_meta_q.providerBits < NumTables) {
                size_t p = t1_meta_q.providerBits;
                uMask[p]      = true;
                uUsMask[p]    = true;
                uUsCnt[p]     = provUsVal;
                uCorr[p]      = provCorrect;
                uOldCnt[p]    = t1_meta_q.providerCnt;
                uAlloc[p]     = false;
                uTgtOff[p]    = realOff;
                uOldTgtOff[p] = metaProvOff;
            }
        }
        if (anyAlloc) {
            size_t al = t1_meta_q.allocateBits;
            uMask[al]   = true;
            uCorr[al]   = false;
            uAlloc[al]  = true;
            uUsMask[al] = true;
            uUsCnt[al]  = 0u;
            uTgtOff[al] = realOff;
        }

        // Evaluate all 5 IttageTables
        uint64_t reqStartPc = maskPc(s1_startPc_q);
        bool reqFire        = m_s1_fire && sramResetDone; // powerOnResetState clears at cycle 129 << 513

        for (size_t t = 0; t < NumTables; ++t) {
            auto& tb = tables[t];
            tb.hold_d        = tb.hold_q;
            tb.s1_setIdx_d   = tb.s1_setIdx_q;
            tb.s1_tag_d      = tb.s1_tag_q;
            tb.s1_bankMask_d = tb.s1_bankMask_q;
            tb.s1_valid_d    = m_s1_fire;
            tb.needReset_d   = tb.needReset_q;
            tb.resetSet_d    = tb.resetSet_q;
            tb.wen           = {};

            // Register T1 -> T2 update inputs
            tb.upd_d               = tb.upd_q;
            tb.upd_d.valid          = uMask[t];
            tb.upd_d.resetUsefulCnt = updateResetUseful;
            if (uMask[t]) {
                tb.upd_d.correct         = uCorr[t];
                tb.upd_d.alloc           = uAlloc[t];
                tb.upd_d.oldCnt          = uOldCnt[t];
                tb.upd_d.usefulCntValid  = uUsMask[t];
                tb.upd_d.usefulCnt       = uUsCnt[t];
                tb.upd_d.targetOffset    = uTgtOff[t];
                tb.upd_d.oldTargetOffset = uOldTgtOff[t];
                tb.upd_d.startPc         = updPc;
                tb.upd_d.foldedHist      = t1_trainPhr_q;
            }

            // Table S0 read (driven by Ittage S1!)
            uint8_t rBankIdx = 0; uint16_t rSet = 0, rTag = 0;
            computeHash(t, reqStartPc, s1Phr, rBankIdx, rSet, rTag);
            uint8_t rBankMask = static_cast<uint8_t>(1u << rBankIdx);
            if (reqFire) {
                tb.s1_setIdx_d   = rSet;
                tb.s1_tag_d      = rTag;
                tb.s1_bankMask_d = rBankMask;
            }

            // Table update (T2)
            const auto& u = tb.upd_q;
            uint8_t uBankIdx = 0; uint16_t uSet = 0, uTag = 0;
            computeHash(t, u.startPc, u.foldedHist, uBankIdx, uSet, uTag);
            uint8_t uBankMask = static_cast<uint8_t>(1u << uBankIdx);

            bool usefulCanReset = !(reqFire || u.valid) && tb.needReset_q;
            bool resetFinish    = usefulCanReset && (tb.resetSet_q == (SetsPerBank[t] - 1));
            if (usefulCanReset) {
                tb.resetSet_d = resetFinish ? 0u : static_cast<uint16_t>(tb.resetSet_q + 1u);
            }
            if (u.resetUsefulCnt) tb.needReset_d = true;
            else if (resetFinish) tb.needReset_d = false;

            uint64_t bmask = 0ULL;
            if (u.usefulCntValid && u.valid) bmask = AllBitmask38;
            else if (u.valid)                bmask = NoUsBitmask38;
            else if (usefulCanReset)         bmask = UsBitmask38;

            uint8_t newConf  = u.alloc ? 2u : static_cast<uint8_t>(BpuCtr::update(u.oldCnt, 2, u.correct, true));
            uint8_t newUs    = usefulCanReset ? 0u : u.usefulCnt;
            OffsetBundle newOff = (u.alloc || (u.oldCnt == 0u)) ? u.targetOffset : u.oldTargetOffset;
            uint64_t wRaw    = packEntry(true, uTag, newConf, newOff, newUs);
            uint16_t wSetIn  = usefulCanReset ? tb.resetSet_q : uSet;

            for (size_t b = 0; b < NumBanks; ++b) {
                bool bRValid = reqFire && (((rBankMask >> b) & 1u) != 0u);
                Valid<IttageWReq> rd = tb.wbuf[b].peekRead(0);
                bool doWrite = rd.valid && !bRValid && sramResetDone;
                if (doWrite) {
                    tb.wen[b]   = true;
                    tb.wSet[b]  = rd.bits.setIdx;
                    tb.wRaw[b]  = rd.bits.rawEntry;
                    tb.wMask[b] = rd.bits.bitmask;
                }
                if (bRValid && sramResetDone) {
                    tb.hold_d[b] = tb.sram[b][rSet];
                }

                bool wbWValid = (u.valid && (((uBankMask >> b) & 1u) != 0u)) || usefulCanReset;
                std::array<Valid<IttageWReq>, 1> wbIn{};
                wbIn[0].valid = wbWValid;
                wbIn[0].bits  = {wSetIn, wRaw, bmask};
                std::array<bool, 1> wbReady{sramResetDone && !bRValid};
                tb.wbuf[b].eval(wbIn, wbReady, false,
                    [](const IttageWReq& x, const IttageWReq& y) { return x.setIdx == y.setIdx; },
                    [](const IttageWReq&, const IttageWReq& y, size_t) { return y; });
            }
        }
    }

    void posedge() noexcept {
        lfsr.posedge();
        regValid_q = regValid_d;
        regVal_q   = regVal_d;
        regPlru_q  = regPlru_d;
        tickCnt_q  = tickCnt_d;

        s1_startPc_q = s1_startPc_d;
        s2_startPc_q = s2_startPc_d;

        s3_ittageTarget_q = s3_ittageTarget_d;
        s3_provTarget_q   = s3_provTarget_d;
        s3_altTarget_q    = s3_altTarget_d;
        s3_provided_q     = s3_provided_d;
        s3_provider_q     = s3_provider_d;
        s3_altProvided_q  = s3_altProvided_d;
        s3_altProvider_q  = s3_altProvider_d;
        s3_provUseful_q   = s3_provUseful_d;
        s3_provCnt_q      = s3_provCnt_d;
        s3_altCnt_q       = s3_altCnt_d;
        s3_allocValid_q   = s3_allocValid_d;
        s3_allocBits_q    = s3_allocBits_d;

        t1_fire_q     = t1_fire_d;
        t1_train_q    = t1_train_d;
        t1_meta_q     = t1_meta_d;
        t1_trainPhr_q = t1_trainPhr_d;

        for (auto& tb : tables) {
            for (size_t b = 0; b < NumBanks; ++b) {
                if (tb.wen[b]) {
                    uint64_t oldV = tb.sram[b][tb.wSet[b]];
                    tb.sram[b][tb.wSet[b]] = (oldV & ~tb.wMask[b]) | (tb.wRaw[b] & tb.wMask[b]);
                }
                tb.hold_q[b] = tb.hold_d[b];
                tb.wbuf[b].posedge();
            }
            tb.s1_setIdx_q   = tb.s1_setIdx_d;
            tb.s1_tag_q      = tb.s1_tag_d;
            tb.s1_bankMask_q = tb.s1_bankMask_d;
            tb.s1_valid_q    = tb.s1_valid_d;
            tb.needReset_q   = tb.needReset_d;
            tb.resetSet_q    = tb.resetSet_d;
            tb.upd_q         = tb.upd_d;
        }
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_FRONTEND_BPU_S3_PREDICTORS_HH__
