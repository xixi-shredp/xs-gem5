// 1:1 Cycle-Exact Chisel-to-C++ IssueQueue, AgeDetector, FuBusyTable, & MultiWakeupQueue
// Mirrors rtl/src/main/scala/xiangshan/backend/issue/{IssueQueue,Entries,EnqEntry,OthersEntry,AgeDetector,MultiWakeupQueue,FuBusyTableWrite,FuBusyTableRead}.scala
#ifndef __CPU_KMHV3_BACKEND_ISSUE_QUEUE_HH__
#define __CPU_KMHV3_BACKEND_ISSUE_QUEUE_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct IQWakeupBundle {
    bool valid = false;
    RobPtr robIdx{};
    uint8_t exuIdx = 0;      // 0..23 in allExuParams
    uint8_t wakeupSlot = 0;  // 1-based slot index for ExuSource encoding
    uint8_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t rcIdx = 0;
    bool useRegCache = false;
    bool is0Lat = false;
    std::array<uint8_t, 3> loadDependency{0, 0, 0};
};

struct WBWakeupBundle {
    bool valid = false;
    uint16_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
};

struct IQRespBundle {
    bool failed = false;
    bool finalSuccess = false;
    uint64_t fuType = 0;
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
};

// ============================================================================
// 1. IssueAgeDetector (issue/AgeDetector.scala)
// Upper-triangular age matrix Reg<bool> age[i][j]: entry i entered before entry j
// ============================================================================
template <size_t NumEntries, size_t NumEnq, size_t NumDeq>
class IssueAgeDetector {
private:
    std::array<std::array<ZeroReg<bool>, NumEntries>, NumEntries> age{};

    [[nodiscard]] bool getAge(size_t row, size_t col) const noexcept {
        if (row < col) return age[row][col].read();
        if (row == col) return true;
        return !age[col][row].read();
    }

public:
    std::array<uint32_t, NumEnq> enqOH{};
    std::array<uint32_t, NumDeq> canIssueMask{};
    std::array<Valid<uint32_t>, NumDeq> oldestOH{};

    IssueAgeDetector() {
        for (size_t i = 0; i < NumEntries; ++i)
            for (size_t j = 0; j < NumEntries; ++j)
                age[i][j] = ZeroReg<bool>{};
    }

    void reset() {
        for (size_t i = 0; i < NumEntries; ++i)
            for (size_t j = 0; j < NumEntries; ++j)
                age[i][j].reset();
    }

    void evalComb() {
        auto isEnq = [&](size_t idx) -> bool {
            for (size_t p = 0; p < NumEnq; ++p) {
                if ((enqOH[p] >> idx) & 1u) return true;
            }
            return false;
        };
        auto enqPortOf = [&](size_t idx) -> size_t {
            for (size_t p = 0; p < NumEnq; ++p) {
                if ((enqOH[p] >> idx) & 1u) return p;
            }
            return NumEnq;
        };

        for (size_t i = 0; i < NumEntries; ++i) {
            for (size_t j = i + 1; j < NumEntries; ++j) {
                bool ei = isEnq(i);
                bool ej = isEnq(j);
                bool nxt = getAge(i, j);
                if (ei && ej) {
                    nxt = !(enqPortOf(j) < enqPortOf(i));
                } else if (ei) {
                    nxt = false;
                } else if (ej) {
                    nxt = true;
                }
                age[i][j].write(nxt);
            }
        }

        uint32_t fullMask = (NumEntries == 32) ? ~0u : ((1u << NumEntries) - 1u);
        for (size_t d = 0; d < NumDeq; ++d) {
            uint32_t ci = canIssueMask[d] & fullMask;
            uint32_t resOH = 0u;
            for (size_t i = 0; i < NumEntries; ++i) {
                if (!((ci >> i) & 1u)) continue;
                bool olderThanAll = true;
                for (size_t j = 0; j < NumEntries; ++j) {
                    if (((ci >> j) & 1u) && !getAge(i, j)) {
                        olderThanAll = false;
                        break;
                    }
                }
                if (olderThanAll) {
                    resOH |= (1u << i);
                }
            }
            oldestOH[d].valid = (ci != 0u);
            oldestOH[d].bits  = resOH;
        }
    }

    void posedge(bool rst) {
        if (rst) {
            reset();
        } else {
            for (size_t i = 0; i < NumEntries; ++i)
                for (size_t j = i + 1; j < NumEntries; ++j)
                    age[i][j].posedge();
        }
    }
};

// ============================================================================
// 2. FuBusyTable (FuBusyTableWrite.scala & FuBusyTableRead.scala)
// ============================================================================
class FuBusyTable {
public:
    static constexpr size_t MaxLatency = 8;

    struct LatEntry {
        uint8_t fuBit = 0;
        uint8_t latency = 0;
    };

private:
    Reg<uint8_t> table_reg{0};
    std::array<LatEntry, 8> entries{};
    size_t numEntries = 0;

public:
    FuBusyTable() = default;

    void configure(const LatEntry* list, size_t count) {
        numEntries = (count <= 8) ? count : 8;
        for (size_t i = 0; i < numEntries; ++i) entries[i] = list[i];
    }

    void reset() { table_reg.reset(); }

    [[nodiscard]] bool isBlockedWithMask(uint64_t fuTypeOH, uint8_t busyMask) const noexcept {
        for (size_t i = 0; i < numEntries; ++i) {
            if ((fuTypeOH >> entries[i].fuBit) & 1ULL) {
                if ((busyMask >> entries[i].latency) & 1u) return true;
            }
        }
        return false;
    }

    [[nodiscard]] bool isBlocked(uint64_t fuTypeOH) const noexcept {
        return isBlockedWithMask(fuTypeOH, table_reg.read());
    }

    // 1:1 FuBusyTableWrite.scala:52-55:
    //   fuBusyTableNext := (fuBusyTable >> 1) & ~(og0Match >> 2) & ~(og1Match >> 3) | (deqMatch >> 1)
    void evalComb(bool deqFire, uint64_t deqFuTypeOH,
                  const IQRespBundle& og0Resp, const IQRespBundle& og1Resp) {
        uint8_t cur = table_reg.read();
        uint8_t deqMatch = 0, og0Match = 0, og1Match = 0;
        for (size_t i = 0; i < numEntries; ++i) {
            if (entries[i].latency >= 8) continue;
            uint8_t bit = static_cast<uint8_t>(1u << entries[i].latency);
            if (deqFire && ((deqFuTypeOH >> entries[i].fuBit) & 1ULL)) deqMatch |= bit;
            if (og0Resp.failed && ((og0Resp.fuType >> entries[i].fuBit) & 1ULL)) og0Match |= bit;
            if (og1Resp.failed && ((og1Resp.fuType >> entries[i].fuBit) & 1ULL)) og1Match |= bit;
        }
        uint8_t shifted  = static_cast<uint8_t>(cur >> 1);
        uint8_t setShift = static_cast<uint8_t>(deqMatch >> 1);
        uint8_t og0Clear = static_cast<uint8_t>(og0Match >> 2);
        uint8_t og1Clear = static_cast<uint8_t>(og1Match >> 3);
        table_reg.write(static_cast<uint8_t>((shifted & ~og0Clear & ~og1Clear) | setShift));
    }

    void posedge(bool rst) {
        if (rst) reset();
        else table_reg.posedge();
    }

    [[nodiscard]] uint8_t rawTable() const noexcept { return table_reg.read(); }
};

// ============================================================================
// 3. MultiWakeupQueue (MultiWakeupQueue.scala + PipeWithFlush.scala + IssueQueue.scala:117-155)
// ============================================================================
class MultiWakeupQueue : public XSModule {
public:
    static constexpr size_t MaxStages = 4; // Latency 0..3

    struct PipeSlot {
        bool valid = false;
        RobPtr robIdx{};
        IQWakeupBundle uop{};
    };

private:
    bool in_reset = true;
    // Exact 1:1 PipeWithFlush(lat=1..3) stages + lastConnect Reg (MultiWakeupQueue.scala:45-73)
    Reg<PipeSlot> p1_s1{};
    Reg<PipeSlot> p2_s1{}, p2_s2{};
    Reg<PipeSlot> p3_s1{}, p3_s2{}, p3_s3{};
    Reg<PipeSlot> lastConnect{};

    [[nodiscard]] bool flushStage(const PipeSlot& st, int stage) const noexcept {
        if (!st.valid) return true;
        if (io_flush.valid && robNeedFlush(st.robIdx, io_flush.bits)) return true;
        if (loadShouldCancel(st.uop.loadDependency, io_ldCancel)) return true;
        if (stage == 1 && io_og0Fail) return true;
        if (stage == 2 && io_og1Fail) return true;
        return false;
    }

    [[nodiscard]] static PipeSlot shiftDep(PipeSlot s) noexcept {
        for (size_t k = 0; k < 3; ++k) {
            s.uop.loadDependency[k] = static_cast<uint8_t>((s.uop.loadDependency[k] << 1) & 0x3u);
        }
        return s;
    }

public:
    Valid<RedirectBundle> io_flush{};
    struct EnqIn {
        bool valid = false;
        uint8_t lat = 0; // 0..3
        RobPtr robIdx{};
        IQWakeupBundle uop{};
    } io_enq{}, io_enqAppend{};
    std::array<bool, 24> io_og0Cancel{};
    std::array<bool, 24> io_og1Cancel{};
    bool io_og0Fail = false;
    bool io_og1Fail = false;
    std::array<LoadCancelBundle, 3> io_ldCancel{};
    uint8_t io_replaceRCIdx = 0;
    bool io_writesRegCache = false;

    bool io_enqAppend_ready = true;
    IQWakeupBundle io_deq{};

    MultiWakeupQueue() { reset(true); }

    [[nodiscard]] bool isIdle() const noexcept {
        return !in_reset &&
               !p1_s1.read().valid &&
               !p2_s1.read().valid && !p2_s2.read().valid &&
               !p3_s1.read().valid && !p3_s2.read().valid && !p3_s3.read().valid &&
               !lastConnect.read().valid;
    }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            p1_s1.reset();
            p2_s1.reset(); p2_s2.reset();
            p3_s1.reset(); p3_s2.reset(); p3_s3.reset();
            lastConnect.reset();
        }
        evalComb();
    }

    void presentDeq() {
        // MultiWakeupQueue.scala:72-73: io.deq := lastConnect (no shift & no kill on lastConnect!)
        const PipeSlot& lc = lastConnect.read();
        io_deq = IQWakeupBundle{};
        if (lc.valid) {
            io_deq = lc.uop;
            io_deq.valid = true;
            io_deq.is0Lat = lc.uop.is0Lat;
            if (io_writesRegCache) {
                io_deq.rcIdx = io_replaceRCIdx;
                io_deq.useRegCache = io_deq.rfWen && (io_deq.pdest != 0);
            }
        }
    }

    void evalComb() override {
        presentDeq();

        PipeSlot enqSlot{};
        if (io_enq.valid && io_enq.lat < MaxStages) {
            enqSlot.valid = true;
            enqSlot.robIdx = io_enq.robIdx;
            enqSlot.uop = io_enq.uop;
            enqSlot.uop.valid = true;
            enqSlot.uop.is0Lat = (io_enq.lat == 0);
        }

        // lat == 0: combinational PipeWithFlush(0), no flushFunc, no modificationFunc (<< 1)!
        PipeSlot d0 = (io_enq.valid && io_enq.lat == 0) ? enqSlot : PipeSlot{};

        // lat == 1: PipeWithFlush(1) -> stage 1 checks og0Fail & shifts loadDep << 1
        const PipeSlot& s1_1 = p1_s1.read();
        p1_s1.write((io_enq.valid && io_enq.lat == 1) ? enqSlot : PipeSlot{});
        PipeSlot d1 = !flushStage(s1_1, 1) ? shiftDep(s1_1) : PipeSlot{};

        // lat == 2: PipeWithFlush(2) -> stage 1 (og0Fail, <<1) -> stage 2 (og1Fail, <<1)
        const PipeSlot& s2_1 = p2_s1.read();
        const PipeSlot& s2_2 = p2_s2.read();
        p2_s1.write((io_enq.valid && io_enq.lat == 2) ? enqSlot : PipeSlot{});
        p2_s2.write(!flushStage(s2_1, 1) ? shiftDep(s2_1) : PipeSlot{});
        PipeSlot d2 = !flushStage(s2_2, 2) ? shiftDep(s2_2) : PipeSlot{};

        // lat == 3: PipeWithFlush(3) -> stage 1 (og0Fail, <<1) -> stage 2 (og1Fail, <<1) -> stage 3 (<<1)
        const PipeSlot& s3_1 = p3_s1.read();
        const PipeSlot& s3_2 = p3_s2.read();
        const PipeSlot& s3_3 = p3_s3.read();
        p3_s1.write((io_enq.valid && io_enq.lat == 3) ? enqSlot : PipeSlot{});
        p3_s2.write(!flushStage(s3_1, 1) ? shiftDep(s3_1) : PipeSlot{});
        p3_s3.write(!flushStage(s3_2, 2) ? shiftDep(s3_2) : PipeSlot{});
        PipeSlot d3 = !flushStage(s3_3, 3) ? shiftDep(s3_3) : PipeSlot{};

        // MultiWakeupQueue.scala:62: io.enqAppend.ready := Mux(io.enqAppend.valid, !pipesValidVec.asUInt.orR, true.B)
        const bool pipesAnyValid = d0.valid || d1.valid || d2.valid || d3.valid;
        io_enqAppend_ready = io_enqAppend.valid ? (!pipesAnyValid) : true;

        PipeSlot pipesOut{};
        if (d0.valid)      pipesOut = d0;
        else if (d1.valid) pipesOut = d1;
        else if (d2.valid) pipesOut = d2;
        else if (d3.valid) pipesOut = d3;
        else if (io_enqAppend.valid) {
            pipesOut.valid = true;
            pipesOut.robIdx = io_enqAppend.robIdx;
            pipesOut.uop = io_enqAppend.uop;
            pipesOut.uop.valid = true;
            pipesOut.uop.is0Lat = false;
        }
        lastConnect.write(pipesOut);
    }

    void posedge() override {
        if (in_reset) {
            p1_s1.reset();
            p2_s1.reset(); p2_s2.reset();
            p3_s1.reset(); p3_s2.reset(); p3_s3.reset();
            lastConnect.reset();
        } else {
            p1_s1.posedge();
            p2_s1.posedge(); p2_s2.posedge();
            p3_s1.posedge(); p3_s2.posedge(); p3_s3.posedge();
            lastConnect.posedge();
        }
    }
};

// ============================================================================
// 4. IssueQueue<NumEntries, NumEnq, NumSimp, NumComp, NumDeq>
// Full 1:1 EnqEntry + SimpEntry + CompEntry + AgeDetector + Wakeup + Cancel/Replay
// ============================================================================
template <size_t NumEntries, size_t NumEnq, size_t NumSimp, size_t NumComp, size_t NumDeq>
class IssueQueue : public XSModule {
    static_assert(NumEnq + NumSimp + NumComp == NumEntries, "Enq + Simp + Comp must equal NumEntries");
    static_assert(NumEnq >= 1 && NumEnq <= 2, "NumEnq in [1,2]");
    static_assert(NumDeq >= 1 && NumDeq <= 2, "NumDeq in [1,2]");
    static constexpr size_t NumOthers = NumSimp + NumComp;

public:
    static constexpr size_t MaxWakeupIQ = 16;
    static constexpr size_t MaxWakeupWB = 16;

    enum class MemIQKind : uint8_t { None = 0, Ldu = 1, Sta = 2, Std = 3, VecMem = 4 };

    struct EnqReq {
        DynInstUop uop{};
        uint64_t fuTypeOH = 0; // optional explicit 36-bit FuTypeOH
        std::array<bool, 4> srcReady{true, true, true, true};
        std::array<bool, 4> srcUseRegCache{false, false, false, false};
        std::array<uint8_t, 4> srcRCIdx{0, 0, 0, 0};
        std::array<std::array<uint8_t, 3>, 4> srcLoadDependency{};
        bool srcVlReady = true;
        uint8_t psrcVl = 0;

        bool hasDispatchUop = false;
        BackendDispatchUop disp{};
    };

    struct SrcTrack {
        SrcType srcType = SrcType::No;
        uint16_t psrc = 0;
        bool ready = true;
        uint8_t dataSource = DataSourceEnc::Imm;
        uint8_t exuSource = 0;
        uint8_t wokenByExuIdx = 0xFF;
        bool useRegCache = false;
        uint8_t rcIdx = 0;
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    struct EntryPayload {
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuTypeOH = 0;
        std::array<SrcTrack, 4> src{};
        bool vlNeed = false;
        bool vlReady = true;
        uint8_t psrcVl = 0;
        bool blocked = false;
        bool issued = false;
        bool firstIssue = true;
        uint8_t issueTimer = 0;
        uint8_t deqPortIdx = 0;
    };
    static_assert(std::is_trivially_copyable_v<EntryPayload>, "EntryPayload must be trivially copyable");
    static_assert(std::is_trivially_destructible_v<EntryPayload>, "EntryPayload must be trivially destructible");

    struct DeqExtraBundle {
        std::array<uint8_t, 4> dataSources{0, 0, 0, 0};
        std::array<uint8_t, 4> exuSources{0, 0, 0, 0};
        std::array<uint8_t, 4> psrc{0, 0, 0, 0};
        std::array<bool, 4> fpRen{false, false, false, false};
        std::array<bool, 4> vecRen{false, false, false, false};
        bool v0Ren = false;
        bool vlRen = false;
        uint8_t psrcVl = 0;
        BackendDispatchUop disp{};
        bool hasDisp = false;
    };

private:
    bool in_reset = true;

    std::array<uint64_t, NumDeq> portFuMask{};
    std::array<uint8_t, NumDeq>  portExuIdx{};
    std::array<bool, NumDeq>     portWritesRC{};
    bool isMemIQ = false;
    bool isVecIQ = false;
    bool og1RespIsFinal = true;
    bool exuWakeupBlocksDeq0 = false;
    MemIQKind memKind = MemIQKind::None;
    bool aluDeqNeedPickJump = false;
    bool waitForFeedback = false;

    std::array<Reg<bool>, NumEntries> validRegs{};
    std::array<Reg<EntryPayload>, NumEntries> entryRegs{};
    std::array<Reg<bool>, NumEnq> enqDelayValidRegs{};
    using EnqSrcLoadDepArr = std::array<std::array<uint8_t, 3>, 4>;
    std::array<Reg<EnqSrcLoadDepArr>, NumEnq> enqDelaySrcLoadDep_regs{};
    std::array<Reg<IQWakeupBundle>, MaxWakeupIQ> wakeupFromIQDelayed_regs{};
    std::array<Reg<WBWakeupBundle>, MaxWakeupWB> wakeupFromWBDelayed_regs{};
    std::array<Reg<bool>, 24> og0CancelDelayed_regs{};
    std::array<Reg<LoadCancelBundle>, 3> ldCancelDelayed_regs{};
    Reg<bool> enqReady_reg{false};
    bool sawResetPosedge = false;

    static constexpr size_t CompAgeDim = (NumComp > 0) ? NumComp : 1;
    static constexpr size_t SimpAgeDim = (NumSimp > 0) ? NumSimp : 1;
    IssueAgeDetector<NumEnq, NumEnq, NumDeq> enqAgeDet{};
    IssueAgeDetector<SimpAgeDim, NumEnq, NumDeq> simpAgeDet{};
    IssueAgeDetector<CompAgeDim, NumEnq, NumDeq> compAgeDet{};
    std::array<FuBusyTable, NumDeq> fuBusyTables{};
    std::array<FuBusyTable, NumDeq> intWbBusyTables{};
    std::array<FuBusyTable, NumDeq> fpWbBusyTables{};
    std::array<MultiWakeupQueue, NumDeq> wakeupQueues{};

    // Registered OG0 dequeue outputs (IssueQueue.scala:939 deqDelay & deqOg1Payload)
    std::array<Reg<bool>, NumDeq> deqValidRegs{};
    std::array<Reg<DataPath::IntIQIssueIn>, NumDeq> deqIssueRegs{};
    std::array<Reg<DataPath::IntIQOg1PayloadIn>, NumDeq> deqOg1Regs{};
    std::array<Reg<DynInstUop>, NumDeq> deqUopRegs{};
    std::array<Reg<DeqExtraBundle>, NumDeq> deqExtraRegs{};

    // LRQ wakeup pipeline registers for STA (og1) and STD (og0) (IssueQueue.scala:979-1009)
    Reg<bool> lrqStaValid_reg{false};
    Reg<BackendLRQWakeup> lrqStaBits_reg{};
    Reg<bool> lrqStaOg1Fire_reg{false};
    RegEnable<std::array<uint8_t, 3>> lrqStaLoadDep_reg{};
    Reg<bool> lrqStaOg1Cancel_reg{false};

    Reg<bool> lrqStdOg0Fire_reg{false};
    Reg<bool> lrqStdOg1Fire_reg{false};
    Reg<bool> lrqStdOg0Cancel_reg{false};
    Reg<bool> lrqStdOg1Cancel_reg{false};
    Reg<IQWakeupBundle> loadWakeup_reg{};

    static SrcType mapRtlSrcType(uint8_t rtlSt, bool isImmSel) noexcept {
        if (rtlSt & 0x1u) return SrcType::Xp;
        if (rtlSt & 0x2u) return SrcType::Fp;
        if (rtlSt & 0x4u) return SrcType::Vp;
        if (rtlSt & 0x8u) return SrcType::V0;
        return isImmSel ? SrcType::Imm : SrcType::No;
    }

public:
    Valid<RedirectBundle> io_flush{};
    std::array<Decoupled<EnqReq>, NumEnq> io_enq{};

    std::array<IQWakeupBundle, MaxWakeupIQ> io_wakeupFromIQ{};
    std::array<WBWakeupBundle, MaxWakeupWB> io_wakeupFromWB{};
    Valid<IQWakeupBundle> io_wakeupFromExu{}; // Uncertain wakeup from CSR/Div/Fdiv
    bool io_wakeupFromExu_ready = true;
    Valid<IQWakeupBundle> io_loadWakeUpIn{};  // External LoadUnit S0 fast wakeup (IssueQueue.scala:1020)
    bool io_useExternalLoadWakeup = false;

    std::array<bool, 24> io_og0Cancel{};
    std::array<bool, 24> io_og1Cancel{};
    std::array<LoadCancelBundle, 3> io_ldCancel{};

    std::array<IQRespBundle, NumDeq> io_og0Resp{};
    std::array<IQRespBundle, NumDeq> io_og1Resp{};
    std::array<IQRespBundle, NumDeq> io_og2Resp{};
    std::array<Valid<IQRespBundle>, NumDeq> io_s0Resp{};
    std::array<Valid<IQRespBundle>, NumDeq> io_s2Resp{};
    std::array<Valid<IQRespBundle>, NumDeq> io_snVecResp{};
    LqPtr io_lqDeqPtr{};
    bool io_vlFromIntIsZero = false;
    bool io_vlFromIntIsVlmax = false;
    bool io_vlFromVfIsZero = false;
    bool io_vlFromVfIsVlmax = false;

    std::array<uint8_t, NumDeq> io_replaceRCIdx{};
    std::array<bool, NumDeq> io_deqReady{};
    std::array<bool, NumDeq> io_wbBusyConflict{};
    std::array<uint8_t, NumDeq> io_intWbBusyIn{};
    std::array<uint8_t, NumDeq> io_fpWbBusyIn{};
    std::array<uint8_t, NumDeq> io_intWbBusyOut{};
    std::array<uint8_t, NumDeq> io_fpWbBusyOut{};

    // Outputs
    std::array<DataPath::IntIQIssueIn, NumDeq> io_deqIssue{};
    std::array<DataPath::IntIQOg1PayloadIn, NumDeq> io_deqOg1Payload{};
    std::array<DynInstUop, NumDeq> io_deqUop{};
    std::array<DeqExtraBundle, NumDeq> io_deqExtra{};
    std::array<IQWakeupBundle, NumDeq> io_wakeupToIQ{};
    uint8_t io_validCnt = 0;
    std::array<uint8_t, NumDeq> io_validCntDeqVec{};

    BackendLRQWakeup io_wakeupToLRQ{};
    BackendLRQWakeupCancel io_wakeupToLRQCancel{};

    IssueQueue() {
        portFuMask.fill(~0ULL);
        io_deqReady.fill(true);
        for (size_t i = 0; i < NumEntries; ++i) {
            validRegs[i] = Reg<bool>(false);
            entryRegs[i] = Reg<EntryPayload>{};
        }
        for (size_t e = 0; e < NumEnq; ++e) {
            enqDelayValidRegs[e] = Reg<bool>(false);
        }
        for (size_t d = 0; d < NumDeq; ++d) {
            deqValidRegs[d] = Reg<bool>(false);
            deqIssueRegs[d] = Reg<DataPath::IntIQIssueIn>{};
            deqOg1Regs[d]   = Reg<DataPath::IntIQOg1PayloadIn>{};
            deqUopRegs[d]   = Reg<DynInstUop>{};
            deqExtraRegs[d] = Reg<DeqExtraBundle>{};
        }
        reset(true);
    }

    [[nodiscard]] bool isIdleForGate() const noexcept {
        if (in_reset || !enqReady_reg.read()) return false;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (validRegs[i].read()) return false;
        }
        for (size_t e = 0; e < NumEnq; ++e) {
            if (enqDelayValidRegs[e].read()) return false;
        }
        for (size_t d = 0; d < NumDeq; ++d) {
            if (deqValidRegs[d].read()) return false;
            if (!wakeupQueues[d].isIdle()) return false;
            if (fuBusyTables[d].rawTable() != 0u ||
                intWbBusyTables[d].rawTable() != 0u ||
                fpWbBusyTables[d].rawTable() != 0u) {
                return false;
            }
        }
        if (lrqStaValid_reg.read() || lrqStaOg1Fire_reg.read() || lrqStaOg1Cancel_reg.read() ||
            lrqStdOg0Fire_reg.read() || lrqStdOg1Fire_reg.read() ||
            lrqStdOg0Cancel_reg.read() || lrqStdOg1Cancel_reg.read() ||
            loadWakeup_reg.read().valid) {
            return false;
        }
        return true;
    }

    void configurePort(size_t deqIdx, uint64_t fuMask, uint8_t exuIdx, bool writesRC,
                       const FuBusyTable::LatEntry* latEntries = nullptr, size_t latCount = 0,
                       bool memIQ = false) {
        if (deqIdx >= NumDeq) return;
        portFuMask[deqIdx] = fuMask;
        portExuIdx[deqIdx] = exuIdx;
        portWritesRC[deqIdx] = writesRC;
        isMemIQ = memIQ;
        if (memIQ) og1RespIsFinal = false;
        if (latEntries && latCount > 0) {
            fuBusyTables[deqIdx].configure(latEntries, latCount);
            intWbBusyTables[deqIdx].configure(latEntries, latCount);
            fpWbBusyTables[deqIdx].configure(latEntries, latCount);
        }
    }

    void setAluDeqNeedPickJump(bool en) noexcept { aluDeqNeedPickJump = en; }
    void setOg1RespIsFinal(bool en) noexcept { og1RespIsFinal = en; }
    void setVecIQ(bool en) noexcept {
        isVecIQ = en;
        if (en) og1RespIsFinal = false;
    }
    void setExuWakeupBlocksDeq0(bool en) noexcept { exuWakeupBlocksDeq0 = en; }
    void setMemIQKind(MemIQKind k, bool requireFeedback = false) noexcept {
        memKind = k;
        isMemIQ = (k != MemIQKind::None);
        if (isMemIQ) og1RespIsFinal = false;
        waitForFeedback = requireFeedback;
    }

    void reset(bool rst) override {
        in_reset = rst;
        for (size_t d = 0; d < NumDeq; ++d) {
            wakeupQueues[d].reset(rst);
        }
        if (rst) {
            for (auto& v : validRegs) v.reset();
            for (auto& ev : enqDelayValidRegs) ev.reset();
            for (auto& eld : enqDelaySrcLoadDep_regs) eld.reset();
            for (auto& w : wakeupFromIQDelayed_regs) w.reset();
            for (auto& w : wakeupFromWBDelayed_regs) w.reset();
            for (auto& oc : og0CancelDelayed_regs) oc.reset();
            for (auto& lc : ldCancelDelayed_regs) lc.reset();
            enqAgeDet.reset();
            simpAgeDet.reset();
            compAgeDet.reset();
            for (auto& bt : fuBusyTables) bt.reset();
            for (auto& bt : intWbBusyTables) bt.reset();
            for (auto& bt : fpWbBusyTables) bt.reset();
            for (auto& dv : deqValidRegs) dv.reset();
            for (auto& di : deqIssueRegs) di.reset();
            for (auto& do1 : deqOg1Regs) do1.reset();
            for (auto& du : deqUopRegs) du.reset();
            for (auto& de : deqExtraRegs) de.reset();
            lrqStaValid_reg.reset();
            lrqStaBits_reg.reset();
            lrqStaOg1Fire_reg.reset();
            lrqStaLoadDep_reg.reset();
            lrqStaOg1Cancel_reg.reset();
            lrqStdOg0Fire_reg.reset();
            lrqStdOg1Fire_reg.reset();
            lrqStdOg0Cancel_reg.reset();
            lrqStdOg1Cancel_reg.reset();
            loadWakeup_reg.reset();
            enqReady_reg.reset();
            sawResetPosedge = false;
        } else if (!sawResetPosedge) {
            // Standalone unit tests calling reset(true); reset(false); with 0 reset posedges start ready immediately;
            // full-core / Verilator runs clock posedges during reset so enqReady_last_REG stays 0 on cycle 0 after reset!
            enqReady_reg.write(true);
            enqReady_reg.posedge();
        }
        evalComb();
    }

    void presentDeqOutputs() noexcept {
        for (size_t d = 0; d < NumDeq; ++d) {
            bool dv = deqValidRegs[d].read();
            io_deqIssue[d] = deqIssueRegs[d].read();
            io_deqIssue[d].valid = dv;
            io_deqOg1Payload[d] = deqOg1Regs[d].read();
            io_deqUop[d] = deqUopRegs[d].read();
            io_deqExtra[d] = deqExtraRegs[d].read();
            io_intWbBusyOut[d] = intWbBusyTables[d].rawTable();
            io_fpWbBusyOut[d]  = fpWbBusyTables[d].rawTable();
        }
    }

    void presentWakeupOutputs() {
        for (size_t d = 0; d < NumDeq; ++d) {
            wakeupQueues[d].io_flush = io_flush;
            wakeupQueues[d].io_og0Cancel = io_og0Cancel;
            wakeupQueues[d].io_og1Cancel = io_og1Cancel;
            wakeupQueues[d].io_og0Fail = io_og0Resp[d].failed;
            wakeupQueues[d].io_og1Fail = io_og1Resp[d].failed;
            wakeupQueues[d].io_ldCancel = io_ldCancel;
            wakeupQueues[d].io_replaceRCIdx = io_replaceRCIdx[d];
            wakeupQueues[d].io_writesRegCache = portWritesRC[d];
            wakeupQueues[d].presentDeq();

            if (memKind == MemIQKind::Ldu && io_useExternalLoadWakeup) {
                IQWakeupBundle lw = loadWakeup_reg.read();
                if (lw.valid) {
                    lw.exuIdx = portExuIdx[d];
                    lw.wakeupSlot = (portExuIdx[d] >= 9 && portExuIdx[d] <= 11)
                        ? static_cast<uint8_t>(7 + (portExuIdx[d] - 9))
                        : 0u;
                    lw.rcIdx = io_replaceRCIdx[d];
                    lw.useRegCache = lw.rfWen && (lw.pdest != 0);
                    lw.is0Lat = false;
                    lw.loadDependency = {0, 0, 0};
                    io_wakeupToIQ[d] = lw;
                } else {
                    io_wakeupToIQ[d] = IQWakeupBundle{};
                }
            } else {
                io_wakeupToIQ[d] = wakeupQueues[d].io_deq;
            }
        }
    }

    void evalComb() override {
        // --------------------------------------------------------------------
        // 1. Present registered deqDelay (OG0) outputs & check ready
        // --------------------------------------------------------------------
        std::array<bool, NumDeq> canAcceptNewDeq{};
        for (size_t d = 0; d < NumDeq; ++d) {
            bool dv = deqValidRegs[d].read();
            io_deqIssue[d] = deqIssueRegs[d].read();
            io_deqIssue[d].valid = dv;
            io_deqOg1Payload[d] = deqOg1Regs[d].read();
            io_deqUop[d] = deqUopRegs[d].read();
            io_deqExtra[d] = deqExtraRegs[d].read();
            // IssueQueue.scala:952-958: only IntScheduler Div/Csr IQs gate deq.ready on io_wakeupFromExu
            canAcceptNewDeq[d] = !(d == 0 && exuWakeupBlocksDeq0 && io_wakeupFromExu.valid);
        }

        // --------------------------------------------------------------------
        // 2. Per-entry combinational wakeup, cancellation, & canIssue evaluation
        //    Note: CompEntry (and EnqEntry when NumComp > 0) uses combinational
        //    canIssueBypass (EntryBundles.scala:466); SimpEntry registers wakeup
        //    for the following cycle!
        // --------------------------------------------------------------------
        alignas(EntryPayload) unsigned char updatedEntriesBuf[sizeof(EntryPayload) * NumEntries];
        alignas(EntryPayload) unsigned char issueViewEntriesBuf[sizeof(EntryPayload) * NumEntries];
        auto* updatedEntries   = reinterpret_cast<EntryPayload*>(updatedEntriesBuf);
        auto* issueViewEntries = reinterpret_cast<EntryPayload*>(issueViewEntriesBuf); // view used if issued THIS cycle
        std::array<bool, NumEntries> entryAlive{};
        std::array<bool, NumEntries> entryFlushed{};
        std::array<bool, NumEntries> entryCanTrans{};
        std::array<bool, NumEntries> entryCancelBypass{};
        std::array<uint32_t, NumDeq> canIssueCompMask{};
        std::array<uint32_t, NumDeq> canIssueSimpMask{};
        std::array<uint32_t, NumDeq> canIssueEnqMask{};
        canIssueCompMask.fill(0u);
        canIssueSimpMask.fill(0u);
        canIssueEnqMask.fill(0u);

        std::array<bool, 24> og0Dly{};
        for (size_t k = 0; k < 24; ++k) og0Dly[k] = og0CancelDelayed_regs[k].read();
        std::array<LoadCancelBundle, 3> ldCancelDly{};
        for (size_t k = 0; k < 3; ++k) ldCancelDly[k] = ldCancelDelayed_regs[k].read();

        auto matchSrcTypeWk = [](SrcType st, uint16_t psrc, const auto& w) noexcept -> bool {
            return (st == SrcType::Xp && w.rfWen && psrc != 0) ||
                   (st == SrcType::Fp && w.fpWen) ||
                   (st == SrcType::Vp && w.vecWen) ||
                   (st == SrcType::V0 && w.v0Wen) ||
                   (st == SrcType::Vl && w.vlWen);
        };
        auto shiftWkLoadDep = [](const IQWakeupBundle& wk) noexcept -> std::array<uint8_t, 3> {
            std::array<uint8_t, 3> out{0, 0, 0};
            for (size_t ld = 0; ld < 3; ++ld) {
                if (wk.exuIdx >= 9 && wk.exuIdx <= 11 && ld == static_cast<size_t>(wk.exuIdx - 9)) {
                    out[ld] = 1u;
                } else {
                    out[ld] = static_cast<uint8_t>((wk.loadDependency[ld] << 1) & 0x3u);
                }
            }
            return out;
        };

        uint8_t validCount = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            bool v = validRegs[i].read();
            if (!v) {
                entryFlushed[i] = false;
                entryAlive[i] = false;
                entryCanTrans[i] = false;
                entryCancelBypass[i] = false;
                continue;
            }
            validCount++;
            EntryPayload entryReg = entryRegs[i].read();
            const bool wasIssued = entryReg.issued; // Pre-update .q state (EntryBundles.scala:38, Entries.scala:76)

            // Entries.scala:46-48: EnqEntry(isComp=true), SimpEntry(isComp=false), CompEntry(isComp=true)
            const bool isEnqSlot  = (i < NumEnq);
            const bool isCompSlot = isEnqSlot || (i >= NumEnq + NumSimp);
            bool flushed = v && io_flush.valid && robNeedFlush(entryReg.uop.robIdx, io_flush.bits);
            entryFlushed[i] = flushed;

            // Step 2a: Form currentStatus (EnqEntry.scala:74-143 enqDelayIn1 override on T+1 after enqueue)
            EntryPayload status = entryReg;
            if (isEnqSlot && v && enqDelayValidRegs[i].read()) {
                const auto enqSrcLdDep = enqDelaySrcLoadDep_regs[i].read();
                for (size_t s = 0; s < 4; ++s) {
                    auto& st = status.src[s];
                    if (st.srcType == SrcType::No || st.srcType == SrcType::Imm ||
                        (st.srcType == SrcType::Xp && st.psrc == 0) ||
                        (isVecIQ && s < 3 && st.srcType == SrcType::Vp && st.psrc == 0)) {
                        st.ready = true;
                        continue;
                    }
                    bool dlyWakeWB = false;
                    for (size_t w = 0; w < MaxWakeupWB; ++w) {
                        const auto wb = wakeupFromWBDelayed_regs[w].read();
                        if (wb.valid && wb.pdest == st.psrc && matchSrcTypeWk(st.srcType, st.psrc, wb)) {
                            dlyWakeWB = true;
                            break;
                        }
                    }
                    bool dlyWakeIQValid = false;
                    IQWakeupBundle dlyMatchedWk{};
                    for (size_t w = 0; w < MaxWakeupIQ; ++w) {
                        const auto wk = wakeupFromIQDelayed_regs[w].read();
                        if (!wk.valid || wk.pdest != st.psrc || !matchSrcTypeWk(st.srcType, st.psrc, wk)) continue;
                        bool og0Kill = (wk.exuIdx < 24 && wk.is0Lat && og0Dly[wk.exuIdx]);
                        if (!og0Kill) {
                            dlyWakeIQValid = true;
                            dlyMatchedWk = wk;
                        }
                    }
                    bool dlyLdTransCancel = dlyWakeIQValid && loadShouldCancel(dlyMatchedWk.loadDependency, ldCancelDly);
                    bool dlyWakeIQ = dlyWakeIQValid && !dlyLdTransCancel;
                    bool dlySrcCancelByLoad = loadShouldCancel(enqSrcLdDep[s], ldCancelDly);

                    bool dlyWakeupRC = dlyWakeIQValid && dlyMatchedWk.useRegCache && (st.srcType == SrcType::Xp);
                    bool dlyReplaceRC = false;
                    for (size_t w = 0; w < MaxWakeupIQ; ++w) {
                        const auto wk = wakeupFromIQDelayed_regs[w].read();
                        if (wk.valid && wk.rfWen && wk.useRegCache && wk.rcIdx == st.rcIdx) {
                            dlyReplaceRC = true;
                            break;
                        }
                    }

                    st.ready = (!dlySrcCancelByLoad && st.ready) || dlyWakeWB || dlyWakeIQ;
                    if (dlyWakeIQ) {
                        st.dataSource = DataSourceEnc::Bypass;
                    }
                    if (dlyWakeIQValid) {
                        st.exuSource = dlyMatchedWk.wakeupSlot;
                        st.loadDependency = shiftWkLoadDep(dlyMatchedWk);
                    }
                    st.useRegCache = (st.useRegCache && !(dlySrcCancelByLoad || dlyReplaceRC)) || dlyWakeupRC;
                    if (dlyWakeupRC) {
                        st.rcIdx = dlyMatchedWk.rcIdx;
                    }
                }
                if (status.vlNeed && !status.vlReady) {
                    for (size_t w = 0; w < MaxWakeupWB; ++w) {
                        const auto wb = wakeupFromWBDelayed_regs[w].read();
                        if (wb.valid && wb.vlWen && wb.pdest == status.psrcVl) {
                            status.vlReady = true;
                            break;
                        }
                    }
                }
            }

            // Step 2b: CommonWireConnect + CommonIQWakeupConnect + EntryRegCommonConnect + CommonOutConnect
            bool anySrcLoadCancel = false;
            bool cancelBypass = false;
            bool commonCanIssueSrc = (!status.vlNeed || status.vlReady);
            bool canIssueBypassSrc = (!status.vlNeed || status.vlReady);
            EntryPayload nextCur = status;
            EntryPayload deqView = status;

            if (v && !flushed) {
                if (status.blocked) {
                    LqPtr entryLq = status.hasDisp ? status.disp.lqIdx : status.uop.lqIdx;
                    bool lqAfterDeq = (entryLq.flag ^ io_lqDeqPtr.flag) ^ (entryLq.value > io_lqDeqPtr.value);
                    nextCur.blocked = lqAfterDeq;
                }
                for (size_t s = 0; s < 4; ++s) {
                    const auto& st = status.src[s];
                    if (st.srcType == SrcType::No || st.srcType == SrcType::Imm ||
                        (st.srcType == SrcType::Xp && st.psrc == 0) ||
                        (isVecIQ && s < 3 && st.srcType == SrcType::Vp && st.psrc == 0)) {
                        nextCur.src[s].ready = true;
                        deqView.src[s].ready = true;
                        continue;
                    }

                    bool srcLoadCancel = loadShouldCancel(st.loadDependency, io_ldCancel);
                    if (srcLoadCancel) {
                        anySrcLoadCancel = true;
                    }

                    bool wakeupWithoutCancel = false;
                    IQWakeupBundle rawWk{};
                    bool wakeupNotOg0Cancel = false;
                    IQWakeupBundle validWk{};
                    for (size_t w = 0; w < MaxWakeupIQ; ++w) {
                        const auto& wk = io_wakeupFromIQ[w];
                        if (!wk.valid || wk.pdest != st.psrc || !matchSrcTypeWk(st.srcType, st.psrc, wk)) continue;
                        wakeupWithoutCancel = true;
                        rawWk = wk;
                        bool og0Kill = (wk.exuIdx < 24 && wk.is0Lat && io_og0Cancel[wk.exuIdx]);
                        if (!og0Kill) {
                            wakeupNotOg0Cancel = true;
                            validWk = wk;
                        }
                    }

                    bool srcLoadTransCancel = wakeupWithoutCancel && loadShouldCancel(rawWk.loadDependency, io_ldCancel);
                    bool wakeupByIQ = wakeupNotOg0Cancel && !srcLoadTransCancel;

                    bool wakeupByWB = false;
                    for (size_t w = 0; w < MaxWakeupWB; ++w) {
                        const auto& wb = io_wakeupFromWB[w];
                        if (wb.valid && wb.pdest == st.psrc && matchSrcTypeWk(st.srcType, st.psrc, wb)) {
                            wakeupByWB = true;
                            break;
                        }
                    }

                    if (!st.ready) commonCanIssueSrc = false;
                    if (!(st.ready || wakeupWithoutCancel)) canIssueBypassSrc = false;

                    bool cb = isCompSlot ? (wakeupWithoutCancel ? srcLoadTransCancel : srcLoadCancel) : srcLoadCancel;
                    if (cb) cancelBypass = true;

                    std::array<uint8_t, 3> shiftedStatusLd{};
                    for (size_t ld = 0; ld < 3; ++ld) {
                        shiftedStatusLd[ld] = static_cast<uint8_t>((st.loadDependency[ld] << 1) & 0x3u);
                    }

                    // CommonOutConnect (EntryBundles.scala:482-546) -> deqView if issued THIS cycle
                    bool outUseRC = st.useRegCache && DataSourceEnc::readReg(st.dataSource);
                    if (isCompSlot) {
                        deqView.src[s].dataSource = wakeupWithoutCancel
                            ? DataSourceEnc::Forward
                            : (outUseRC ? DataSourceEnc::RegCache : st.dataSource);
                        deqView.src[s].exuSource = wakeupWithoutCancel ? rawWk.wakeupSlot : st.exuSource;
                        deqView.src[s].loadDependency = wakeupWithoutCancel ? shiftWkLoadDep(rawWk) : shiftedStatusLd;
                    } else {
                        deqView.src[s].dataSource = outUseRC ? DataSourceEnc::RegCache : st.dataSource;
                        deqView.src[s].exuSource = st.exuSource;
                        deqView.src[s].loadDependency = shiftedStatusLd;
                    }
                    deqView.src[s].rcIdx = st.rcIdx;
                    deqView.src[s].ready = isCompSlot ? (st.ready || wakeupWithoutCancel) : st.ready;

                    // EntryRegCommonConnect (EntryBundles.scala:391-428) -> nextCur written for T+1
                    nextCur.src[s].ready = (st.ready && !srcLoadCancel) || wakeupByWB || wakeupByIQ;
                    if (wakeupByIQ) {
                        nextCur.src[s].dataSource = DataSourceEnc::Bypass;
                    } else if (DataSourceEnc::readBypass(st.dataSource)) {
                        nextCur.src[s].dataSource = DataSourceEnc::Reg;
                    } else {
                        nextCur.src[s].dataSource = st.dataSource;
                    }
                    if (wakeupNotOg0Cancel) {
                        nextCur.src[s].exuSource = validWk.wakeupSlot;
                    }
                    nextCur.src[s].loadDependency = wakeupByIQ ? shiftWkLoadDep(validWk) : shiftedStatusLd;

                    bool wakeupRC = wakeupNotOg0Cancel && validWk.useRegCache && (st.srcType == SrcType::Xp);
                    bool replaceRC = false;
                    for (size_t w = 0; w < MaxWakeupIQ; ++w) {
                        const auto& wk = io_wakeupFromIQ[w];
                        if (wk.valid && wk.rfWen && wk.useRegCache && wk.rcIdx == st.rcIdx) {
                            replaceRC = true;
                            break;
                        }
                    }
                    nextCur.src[s].useRegCache = (st.useRegCache && !(srcLoadCancel || replaceRC)) || wakeupRC;
                    if (wakeupRC) {
                        nextCur.src[s].rcIdx = validWk.rcIdx;
                    }
                }

                if (nextCur.vlNeed && !nextCur.vlReady) {
                    for (size_t w = 0; w < MaxWakeupWB; ++w) {
                        const auto& wb = io_wakeupFromWB[w];
                        if (wb.valid && wb.vlWen && wb.pdest == nextCur.psrcVl) {
                            nextCur.vlReady = true;
                        }
                    }
                }
                if (isVecIQ && status.src[2].srcType == SrcType::Vp && status.hasDisp) {
                    bool wkVl0 = (10 < MaxWakeupWB) && io_wakeupFromWB[10].valid &&
                                 io_wakeupFromWB[10].vlWen && (io_wakeupFromWB[10].pdest == status.psrcVl);
                    bool wkVl1 = (11 < MaxWakeupWB) && io_wakeupFromWB[11].valid &&
                                 io_wakeupFromWB[11].vlWen && (io_wakeupFromWB[11].pdest == status.psrcVl);
                    const auto& d = status.disp;
                    bool ignoreOldVd = ((!io_vlFromIntIsZero && wkVl0) || (!io_vlFromVfIsZero && wkVl1)) &&
                                       !d.vpu_isDependOldVd &&
                                       ((((io_vlFromIntIsVlmax && wkVl0) || (io_vlFromVfIsVlmax && wkVl1)) &&
                                         (d.vpu_vm || d.vpu_vma) && !d.vpu_isWritePartVd) ||
                                        ((d.vpu_vm || d.vpu_vma) && d.vpu_vta));
                    if (ignoreOldVd) {
                        nextCur.src[2].ready = true;
                        nextCur.src[2].srcType = SrcType::No;
                        nextCur.src[2].dataSource = DataSourceEnc::Imm;
                    }
                }
            }

            // Issue status & OG0 / OG1 / S0 / S2 response feedback (EntryBundles.scala:217, 336-346, 443-450)
            bool dealloc = false;
            if (v && !flushed && status.issued) {
                uint8_t dp = (status.deqPortIdx < NumDeq) ? status.deqPortIdx : 0;
                if (anySrcLoadCancel) {
                    nextCur.issued = false;
                    nextCur.issueTimer = 0;
                } else if (status.issueTimer == 0) {
                    if (io_og0Resp[dp].failed) {
                        nextCur.issued = false;
                        nextCur.issueTimer = 0;
                    } else {
                        nextCur.issueTimer = 1;
                    }
                } else if (status.issueTimer == 1) {
                    if (io_og1Resp[dp].failed) {
                        nextCur.issued = false;
                        nextCur.issueTimer = 0;
                        if (!isMemIQ && !isVecIQ) nextCur.firstIssue = false;
                    } else if (!isMemIQ && !isVecIQ) {
                        dealloc = true;
                    } else {
                        nextCur.issueTimer = 2;
                    }
                } else if (isVecIQ && memKind == MemIQKind::None) {
                    if (io_og2Resp[dp].failed) {
                        nextCur.issued = false;
                        nextCur.issueTimer = 0;
                        nextCur.firstIssue = false;
                    } else {
                        dealloc = true;
                    }
                } else if (memKind == MemIQKind::VecMem) {
                    if (status.issueTimer == 2) {
                        if (io_og2Resp[dp].failed) {
                            nextCur.issued = false;
                            nextCur.issueTimer = 0;
                        } else {
                            nextCur.issueTimer = 3;
                        }
                    } else if (status.issueTimer == 3) {
                        if (io_s0Resp[dp].valid) {
                            if (io_s0Resp[dp].bits.failed) {
                                nextCur.issued = false;
                                nextCur.issueTimer = 0;
                            } else if (io_s0Resp[dp].bits.finalSuccess || !waitForFeedback) {
                                dealloc = true;
                            } else {
                                nextCur.issueTimer = 4;
                            }
                        } else if (!waitForFeedback) {
                            dealloc = true;
                        } else {
                            nextCur.issueTimer = 4;
                        }
                    } else {
                        bool sqF1 = status.hasDisp ? status.disp.sqIdx_first_flag : false;
                        bool sqF2 = status.hasDisp ? status.disp.sqIdx_second_flag : status.uop.sqIdx.flag;
                        uint8_t sqV = status.hasDisp ? status.disp.sqIdx_value : status.uop.sqIdx.value;
                        bool sqHit = io_snVecResp[dp].valid &&
                                     (sqF1 == io_snVecResp[dp].bits.sqIdx_first_flag) &&
                                     (sqF2 == io_snVecResp[dp].bits.sqIdx_second_flag) &&
                                     (sqV  == io_snVecResp[dp].bits.sqIdx_value);
                        if (sqHit) {
                            if (io_snVecResp[dp].bits.failed) {
                                nextCur.issued = false;
                                nextCur.issueTimer = 0;
                                nextCur.firstIssue = false;
                            } else if (io_snVecResp[dp].bits.finalSuccess) {
                                dealloc = true;
                            }
                        } else if (!waitForFeedback) {
                            dealloc = true;
                        }
                        if (nextCur.issued && !dealloc) nextCur.issueTimer = 4;
                    }
                } else {
                    if (memKind == MemIQKind::Ldu) {
                        nextCur.issueTimer = 2;
                        LqPtr entryLqIdx = status.hasDisp ? status.disp.lqIdx : status.uop.lqIdx;
                        if (io_s0Resp[dp].valid && io_s0Resp[dp].bits.finalSuccess &&
                            entryLqIdx == io_s0Resp[dp].bits.lqIdx) {
                            dealloc = true;
                        }
                    } else if (status.issueTimer == 2 && io_s0Resp[dp].valid) {
                        if (io_s0Resp[dp].bits.failed) {
                            nextCur.issued = false;
                            nextCur.issueTimer = 0;
                        } else {
                            nextCur.issueTimer = 3;
                        }
                    } else if (memKind == MemIQKind::Std) {
                        if (status.issueTimer >= 3) {
                            if (io_s2Resp[dp].valid) {
                                if (io_s2Resp[dp].bits.failed) {
                                    nextCur.issued = false;
                                    nextCur.issueTimer = 0;
                                    nextCur.firstIssue = false;
                                } else if (io_s2Resp[dp].bits.finalSuccess) {
                                    dealloc = true;
                                }
                            } else if (!waitForFeedback) {
                                dealloc = true;
                            }
                            if (nextCur.issued && !dealloc) nextCur.issueTimer = 3;
                        } else {
                            nextCur.issueTimer++;
                        }
                    } else if (memKind == MemIQKind::Sta) {
                        if (status.issueTimer == 3) {
                            if (!waitForFeedback && !io_s2Resp[dp].valid) {
                                dealloc = true;
                            } else {
                                nextCur.issueTimer = 4;
                            }
                        } else if (status.issueTimer >= 4) {
                            if (io_s2Resp[dp].valid) {
                                if (io_s2Resp[dp].bits.failed) {
                                    nextCur.issued = false;
                                    nextCur.issueTimer = 0;
                                    nextCur.firstIssue = false;
                                } else if (io_s2Resp[dp].bits.finalSuccess) {
                                    dealloc = true;
                                }
                            } else if (!waitForFeedback) {
                                dealloc = true;
                            }
                            if (nextCur.issued && !dealloc) nextCur.issueTimer = 4;
                        } else {
                            nextCur.issueTimer++;
                        }
                    } else if (!waitForFeedback && status.issueTimer >= 3) {
                        dealloc = true;
                    } else if (status.issueTimer < 7) {
                        nextCur.issueTimer++;
                    }
                }
            }

            bool alive = v && !flushed && !dealloc;
            entryAlive[i] = alive;
            new (&updatedEntries[i]) EntryPayload(nextCur);
            new (&issueViewEntries[i]) EntryPayload(deqView);
            entryCanTrans[i] = alive && !wasIssued;
            entryCancelBypass[i] = cancelBypass;

            // EntryBundles.scala:465-466: commonOut.canIssue ignores cancelBypass (checked AFTER AgeDetector!)
            bool entryRawCanIssue = v && !flushed && !wasIssued && !status.blocked &&
                                    (isCompSlot ? (commonCanIssueSrc || canIssueBypassSrc) : commonCanIssueSrc);
            if (entryRawCanIssue) {
                const auto& view = issueViewEntries[i];
                for (size_t d = 0; d < NumDeq; ++d) {
                    if (io_wbBusyConflict[d]) continue;
                    bool fuMatch = false;
                    if (aluDeqNeedPickJump && NumDeq == 2) {
                        bool bjuCanAccept =
                            ((view.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Brh)) != 0) ||
                            (((view.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Jmp)) != 0) && !view.uop.rfWen);
                        fuMatch = (d == 0) ? !bjuCanAccept : bjuCanAccept;
                    } else {
                        fuMatch = ((view.fuTypeOH & portFuMask[d]) != 0);
                    }
                    if (!fuMatch) continue;
                    if (fuBusyTables[d].isBlocked(view.fuTypeOH)) continue;
                    if (view.uop.rfWen && intWbBusyTables[d].isBlockedWithMask(view.fuTypeOH, io_intWbBusyIn[d])) continue;
                    if (view.uop.fpWen && fpWbBusyTables[d].isBlockedWithMask(view.fuTypeOH, io_fpWbBusyIn[d])) continue;
                    if (i < NumEnq) {
                        canIssueEnqMask[d] |= (1u << i);
                    } else if (i < NumEnq + NumSimp) {
                        canIssueSimpMask[d] |= (1u << (i - NumEnq));
                    } else {
                        canIssueCompMask[d] |= (1u << (i - NumEnq - NumSimp));
                    }
                }
            }
        }
        io_validCnt = validCount;

        // --------------------------------------------------------------------
        // 3. AgeDetector oldest-first selection (Comp -> Simp -> Enq) + cancelDeqVec
        //    IssueQueue.scala:565-625, 883-888 & Entries.scala:359-386
        // --------------------------------------------------------------------
        compAgeDet.canIssueMask = canIssueCompMask;
        compAgeDet.enqOH.fill(0u);
        simpAgeDet.canIssueMask = canIssueSimpMask;
        simpAgeDet.enqOH.fill(0u);
        enqAgeDet.canIssueMask = canIssueEnqMask;
        enqAgeDet.enqOH.fill(0u);

        compAgeDet.evalComb();
        simpAgeDet.evalComb();
        enqAgeDet.evalComb();

        std::array<int, NumDeq> selIdx{};
        selIdx.fill(-1);

        for (size_t d = 0; d < NumDeq; ++d) {
            if constexpr (NumComp > 0) {
                if (compAgeDet.oldestOH[d].valid && compAgeDet.oldestOH[d].bits != 0u) {
                    int sub = std::countr_zero(compAgeDet.oldestOH[d].bits);
                    int full = static_cast<int>(NumEnq + NumSimp) + sub;
                    if (d == 0 || full != selIdx[0]) {
                        selIdx[d] = full;
                    } else {
                        uint32_t rem = canIssueCompMask[d] & ~(1u << sub);
                        if (rem != 0u) {
                            compAgeDet.canIssueMask[d] = rem;
                            compAgeDet.evalComb();
                            if (compAgeDet.oldestOH[d].valid && compAgeDet.oldestOH[d].bits != 0u) {
                                selIdx[d] = static_cast<int>(NumEnq + NumSimp) +
                                            std::countr_zero(compAgeDet.oldestOH[d].bits);
                            }
                        }
                    }
                }
            }
            if constexpr (NumSimp > 0) {
                if (selIdx[d] < 0 && simpAgeDet.oldestOH[d].valid && simpAgeDet.oldestOH[d].bits != 0u) {
                    int sub = std::countr_zero(simpAgeDet.oldestOH[d].bits);
                    int full = static_cast<int>(NumEnq) + sub;
                    if (d == 0 || full != selIdx[0]) {
                        selIdx[d] = full;
                    } else {
                        uint32_t rem = canIssueSimpMask[d] & ~(1u << sub);
                        if (rem != 0u) {
                            simpAgeDet.canIssueMask[d] = rem;
                            simpAgeDet.evalComb();
                            if (simpAgeDet.oldestOH[d].valid && simpAgeDet.oldestOH[d].bits != 0u) {
                                selIdx[d] = static_cast<int>(NumEnq) +
                                            std::countr_zero(simpAgeDet.oldestOH[d].bits);
                            }
                        }
                    }
                }
            }
            if (selIdx[d] < 0 && enqAgeDet.oldestOH[d].valid && enqAgeDet.oldestOH[d].bits != 0u) {
                int sub = std::countr_zero(enqAgeDet.oldestOH[d].bits);
                if (d == 0 || sub != selIdx[0]) {
                    selIdx[d] = sub;
                } else {
                    uint32_t rem = canIssueEnqMask[d] & ~(1u << sub);
                    if (rem != 0u) selIdx[d] = std::countr_zero(rem);
                }
            }
        }

        // Entries.scala:369 & IssueQueue.scala:884-888:
        // aluDeqSelectJump is evaluated on selIdx[0] BEFORE cancelDeqVec; cancelDeqVec then gates finalResp!
        bool pickedDualJump = false;
        if (selIdx[0] >= 0 && aluDeqNeedPickJump && NumDeq == 2) {
            const auto& w0 = issueViewEntries[selIdx[0]];
            if (w0.uop.rfWen && ((w0.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Jmp)) != 0)) {
                pickedDualJump = true;
            }
        }

        std::array<int, NumDeq> rawChosenIdx{};
        rawChosenIdx.fill(-1);
        for (size_t d = 0; d < NumDeq; ++d) {
            if (d == 1 && pickedDualJump) {
                rawChosenIdx[1] = rawChosenIdx[0];
            } else if (selIdx[d] >= 0 && !entryCancelBypass[selIdx[d]]) {
                rawChosenIdx[d] = selIdx[d];
            }
        }

        // IssueQueue.scala:1058-1082: io_validCntDeqVec = (entryValidCntDeq - issuedCnt - finalResp) & 0x1F
        for (size_t d = 0; d < NumDeq; ++d) {
            uint8_t portValidCnt = 0;
            uint8_t portIssuedCnt = 0;
            for (size_t i = 0; i < NumEntries; ++i) {
                if (!validRegs[i].read()) continue;
                const auto& e = entryRegs[i].read();
                bool canAccept = false;
                if (aluDeqNeedPickJump && NumDeq == 2) {
                    bool bjuCanAccept =
                        ((e.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Brh)) != 0) ||
                        (((e.fuTypeOH & BackendFuTypeOH::mask(BackendFuTypeOH::Jmp)) != 0) && !e.uop.rfWen);
                    canAccept = (d == 0) ? !bjuCanAccept : bjuCanAccept;
                } else {
                    canAccept = ((e.fuTypeOH & portFuMask[d]) != 0);
                }
                if (canAccept) {
                    ++portValidCnt;
                    if (e.issued) ++portIssuedCnt;
                }
            }
            uint8_t issuedCnt = (portIssuedCnt > 3u) ? 3u : portIssuedCnt;
            uint8_t finalResp = (og1RespIsFinal && rawChosenIdx[d] >= 0) ? 1u : 0u;
            io_validCntDeqVec[d] = static_cast<uint8_t>((portValidCnt - issuedCnt - finalResp) & 0x1Fu);
        }

        // IssueQueue.scala:952-959 & IssueQueueAluDivBrhJmp.sv:2259,2348:
        // Gate deqDelay.valid & entry issued update when io_wakeupFromExu blocks port 0!
        std::array<int, NumDeq> chosenIdx = rawChosenIdx;
        if (!canAcceptNewDeq[0]) {
            chosenIdx[0] = -1;
            if (pickedDualJump && NumDeq > 1) {
                chosenIdx[1] = -1;
            }
        }

        // Helper to build OG0 Issue + Og1Payload + Extra from chosen entry
        for (size_t d = 0; d < NumDeq; ++d) {
            int cidx = chosenIdx[d];
            if (cidx >= 0) {
                auto& winStore = updatedEntries[cidx];
                const auto& win = issueViewEntries[cidx];
                winStore.issued = true;
                winStore.issueTimer = 0;
                if (!(d == 1 && pickedDualJump)) {
                    winStore.deqPortIdx = static_cast<uint8_t>(d);
                }

                bool dualJmpAluPort = (d == 0 && pickedDualJump);
                bool dualJmpBjuPort = (d == 1 && pickedDualJump);

                DataPath::IntIQIssueIn iss{};
                iss.valid        = true;
                iss.fuType       = dualJmpAluPort ? BackendFuTypeOH::mask(BackendFuTypeOH::Alu) : win.fuTypeOH;
                iss.robIdx       = win.uop.robIdx;
                iss.isFirstIssue = win.firstIssue;
                iss.rfWen        = dualJmpBjuPort ? false : win.uop.rfWen;
                iss.fpWen        = win.uop.fpWen;
                iss.vecWen       = win.uop.vecWen;
                iss.v0Wen        = win.uop.v0Wen;
                iss.vlWen        = win.uop.vlWen;
                iss.pdest        = static_cast<uint8_t>(win.uop.pdest & 0xFFu);
                iss.pdestVl      = win.hasDisp ? (win.disp.pdestVl & 0x1Fu)
                                               : static_cast<uint8_t>(win.uop.pdest & 0x1Fu);
                iss.flushPipe    = win.uop.flushPipe;
                iss.ftqIdx       = win.uop.ftqPtr;
                iss.ftqOffset    = win.uop.ftqOffset;

                DeqExtraBundle ext{};
                ext.disp = win.disp;
                ext.hasDisp = win.hasDisp;
                ext.vlRen = win.vlNeed;
                ext.psrcVl = win.psrcVl;

                for (size_t s = 0; s < 4; ++s) {
                    const auto& st = win.src[s];
                    uint8_t ds = st.dataSource;
                    if (st.srcType == SrcType::Imm) {
                        ds = DataSourceEnc::Imm;
                    } else if (st.srcType == SrcType::No) {
                        ds = DataSourceEnc::Zero;
                    } else if (st.srcType == SrcType::Xp && st.psrc == 0) {
                        ds = DataSourceEnc::Zero;
                    }
                    ext.dataSources[s] = ds;
                    ext.exuSources[s]  = st.exuSource;
                    ext.psrc[s]        = static_cast<uint8_t>(st.psrc & 0xFFu);
                    ext.fpRen[s]       = DataSourceEnc::readReg(ds) && (st.srcType == SrcType::Fp);
                    ext.vecRen[s]      = DataSourceEnc::readReg(ds) && (st.srcType == SrcType::Vp);
                    if (s == 3 && DataSourceEnc::readReg(ds) && (st.srcType == SrcType::V0)) {
                        ext.v0Ren = true;
                    }
                    if (s < 2) {
                        iss.dataSources[s] = ds;
                        iss.exuSources[s]  = st.exuSource;
                        iss.rcIdx[s]       = st.rcIdx;
                        if (!dualJmpAluPort && DataSourceEnc::readReg(ds) &&
                            st.srcType == SrcType::Xp && st.psrc != 0) {
                            iss.rfBankRen[s][st.psrc & 0x3u] = true;
                        }
                        if (s == 0 && DataSourceEnc::readReg(ds) && st.srcType == SrcType::Fp) {
                            iss.fpRen0 = true;
                        }
                    }
                }
                if (dualJmpAluPort) {
                    iss.dataSources[0] = DataSourceEnc::Zero;
                    iss.dataSources[1] = DataSourceEnc::Imm;
                }

                for (size_t ld = 0; ld < 3; ++ld) {
                    iss.loadDependency[ld] =
                        win.src[0].loadDependency[ld] |
                        win.src[1].loadDependency[ld] |
                        win.src[2].loadDependency[ld] |
                        win.src[3].loadDependency[ld];
                }

                DataPath::IntIQOg1PayloadIn og1{};
                og1.psrc[0]  = static_cast<uint8_t>(win.src[0].psrc & 0xFFu);
                og1.psrc[1]  = static_cast<uint8_t>(win.src[1].psrc & 0xFFu);
                og1.fuOpType = win.uop.fuOpType;
                og1.imm      = win.hasDisp ? win.disp.imm : static_cast<uint32_t>(win.uop.imm);
                og1.selImm   = win.hasDisp ? win.disp.selImm : 0u;
                og1.isRVC    = win.hasDisp ? win.disp.isRVC : win.uop.pd.isRVC;
                og1.fixedTaken = win.hasDisp ? win.disp.fixedTaken : win.uop.pred_taken;
                og1.predTaken  = win.hasDisp ? win.disp.predTaken  : win.uop.pred_taken;
                og1.rasAction  = win.hasDisp ? win.disp.rasAction  : 0u;
                og1.fpu_wflags = win.hasDisp ? win.disp.fpu_wflags : false;
                og1.fpu_fmt    = win.hasDisp ? win.disp.fpu_fmt    : 0u;
                og1.fpu_rm     = win.hasDisp ? win.disp.fpu_rm     : 0u;
                og1.storeSetHit    = win.hasDisp ? win.disp.storeSetHit    : false;
                og1.waitForRobIdx  = win.hasDisp ? win.disp.waitForRobIdx  : RobPtr{};
                og1.loadWaitBit    = win.hasDisp ? win.disp.loadWaitBit    : false;
                og1.loadWaitStrict = win.hasDisp ? win.disp.loadWaitStrict : false;
                og1.ssid           = win.hasDisp ? win.disp.ssid           : 0u;
                og1.lqIdx          = win.hasDisp ? win.disp.lqIdx          : win.uop.lqIdx;
                og1.sqIdx_first_flag  = win.hasDisp ? win.disp.sqIdx_first_flag  : win.uop.sqIdx.flag;
                og1.sqIdx_second_flag = win.hasDisp ? win.disp.sqIdx_second_flag : (((win.uop.sqIdx.value >> 6) & 1u) != 0);
                og1.sqIdx_value       = win.hasDisp ? (win.disp.sqIdx_value & 0x3Fu)
                                                    : static_cast<uint8_t>(win.uop.sqIdx.value & 0x3Fu);


                deqValidRegs[d].write(true);
                deqIssueRegs[d].write(iss);
                deqOg1Regs[d].write(og1);
                deqUopRegs[d].write(win.uop);
                deqExtraRegs[d].write(ext);

                fuBusyTables[d].evalComb(true, iss.fuType, io_og0Resp[d], io_og1Resp[d]);
                intWbBusyTables[d].evalComb(iss.rfWen, iss.fuType, io_og0Resp[d], io_og1Resp[d]);
                fpWbBusyTables[d].evalComb(iss.fpWen, iss.fuType, io_og0Resp[d], io_og1Resp[d]);
                io_intWbBusyOut[d] = intWbBusyTables[d].rawTable();
                io_fpWbBusyOut[d]  = fpWbBusyTables[d].rawTable();

                // IssueQueue.scala:845-865: Int I2F wakes up from FpRegion (suppress fpWen here);
                // Fp F2I (Fcvt/Fcmp rfWen) wakes up from IntRegion (suppress rfWen here).
                bool isCrossI2F = (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::I2f)) != 0;
                bool isCrossF2I = (iss.fuType & (BackendFuTypeOH::mask(BackendFuTypeOH::Fcvt) |
                                                 BackendFuTypeOH::mask(BackendFuTypeOH::Fcmp))) != 0;
                bool effRfWen = isCrossF2I ? false : iss.rfWen;
                bool effFpWen = isCrossI2F ? false : iss.fpWen;

                wakeupQueues[d].io_enq.valid =
                    !BackendFuTypeOH::isUncertain(iss.fuType) &&
                    (effRfWen || effFpWen || iss.vecWen || iss.v0Wen || iss.vlWen);
                uint8_t lat = BackendFuTypeOH::is0latency(iss.fuType) ? 0u : 2u;
                if ((iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Falu)) ||
                    (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::VialuF)) ||
                    (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Vfalu))) {
                    lat = 1u;
                } else if ((iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::I2f)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::I2v)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::F2v)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Fmac)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Fcvt)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Vfma)) ||
                           (iss.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Ldu))) {
                    lat = 3u;
                }
                wakeupQueues[d].io_enq.lat = lat;
                wakeupQueues[d].io_enq.robIdx = iss.robIdx;
                IQWakeupBundle wup{};
                wup.valid = true;
                wup.exuIdx = portExuIdx[d];
                wup.pdest = iss.pdest;
                wup.rfWen = effRfWen;
                wup.fpWen = effFpWen;
                wup.vecWen = iss.vecWen;
                wup.v0Wen = iss.v0Wen;
                wup.vlWen = iss.vlWen;
                wup.loadDependency = iss.loadDependency;
                wakeupQueues[d].io_enq.uop = wup;
            } else {
                deqValidRegs[d].write(false);
                // IssueQueue.scala:945-949: rfBankRen/fpRen/vecRen/v0Ren/vlRen register 0 every idle cycle
                // so OldestArbiter never sees phantom RF read requests from an idle IQ port!
                DataPath::IntIQIssueIn idleIss = deqIssueRegs[d].read();
                idleIss.valid = false;
                idleIss.rfBankRen = {};
                idleIss.fpRen0 = false;
                deqIssueRegs[d].write(idleIss);

                DeqExtraBundle idleExt = deqExtraRegs[d].read();
                idleExt.fpRen = {false, false, false, false};
                idleExt.vecRen = {false, false, false, false};
                idleExt.v0Ren = false;
                idleExt.vlRen = false;
                deqExtraRegs[d].write(idleExt);

                fuBusyTables[d].evalComb(false, 0ULL, io_og0Resp[d], io_og1Resp[d]);
                intWbBusyTables[d].evalComb(false, 0ULL, io_og0Resp[d], io_og1Resp[d]);
                fpWbBusyTables[d].evalComb(false, 0ULL, io_og0Resp[d], io_og1Resp[d]);
                io_intWbBusyOut[d] = intWbBusyTables[d].rawTable();
                io_fpWbBusyOut[d]  = fpWbBusyTables[d].rawTable();
                wakeupQueues[d].io_enq.valid = false;
            }

            // enqAppend from CSR/Div/Fdiv/I2F/F2I enters MultiWakeupQueue lastConnect (MultiWakeupQueue.scala:60,72)
            wakeupQueues[d].io_enqAppend = {};
            if (d == 0 && io_wakeupFromExu.valid) {
                wakeupQueues[0].io_enqAppend.valid = true;
                wakeupQueues[0].io_enqAppend.lat = 0;
                wakeupQueues[0].io_enqAppend.robIdx = io_wakeupFromExu.bits.robIdx;
                wakeupQueues[0].io_enqAppend.uop = io_wakeupFromExu.bits;
                wakeupQueues[0].io_enqAppend.uop.valid = true;
                wakeupQueues[0].io_enqAppend.uop.is0Lat = false;
            }

            wakeupQueues[d].io_flush = io_flush;
            wakeupQueues[d].io_og0Cancel = io_og0Cancel;
            wakeupQueues[d].io_og1Cancel = io_og1Cancel;
            wakeupQueues[d].io_og0Fail = io_og0Resp[d].failed;
            wakeupQueues[d].io_og1Fail = io_og1Resp[d].failed;
            wakeupQueues[d].io_ldCancel = io_ldCancel;
            wakeupQueues[d].io_replaceRCIdx = io_replaceRCIdx[d];
            wakeupQueues[d].io_writesRegCache = portWritesRC[d];
            wakeupQueues[d].evalComb();
            if (d == 0) {
                io_wakeupFromExu_ready = wakeupQueues[0].io_enqAppend_ready;
            }

            if (memKind == MemIQKind::Ldu && io_useExternalLoadWakeup) {
                IQWakeupBundle lw = loadWakeup_reg.read();
                if (lw.valid) {
                    lw.exuIdx = portExuIdx[d];
                    lw.wakeupSlot = (portExuIdx[d] >= 9 && portExuIdx[d] <= 11)
                        ? static_cast<uint8_t>(7 + (portExuIdx[d] - 9))
                        : 0u;
                    lw.rcIdx = io_replaceRCIdx[d];
                    lw.useRegCache = lw.rfWen && (lw.pdest != 0);
                    lw.is0Lat = false;
                    lw.loadDependency = {0, 0, 0};
                    io_wakeupToIQ[d] = lw;
                } else {
                    io_wakeupToIQ[d] = IQWakeupBundle{};
                }
                IQWakeupBundle nxtLw = io_loadWakeUpIn.bits;
                nxtLw.valid = io_loadWakeUpIn.valid;
                nxtLw.rfWen = io_loadWakeUpIn.valid && io_loadWakeUpIn.bits.rfWen;
                nxtLw.fpWen = io_loadWakeUpIn.valid && io_loadWakeUpIn.bits.fpWen;
                loadWakeup_reg.write(nxtLw);
            } else {
                io_wakeupToIQ[d] = wakeupQueues[d].io_deq;
            }
        }

        // --------------------------------------------------------------------
        // 3b. STA / STD wakeupToLRQ & wakeupToLRQCancel (IssueQueue.scala:979-1009)
        // --------------------------------------------------------------------
        io_wakeupToLRQ = BackendLRQWakeup{};
        io_wakeupToLRQCancel = BackendLRQWakeupCancel{};
        if (memKind == MemIQKind::Sta) {
            bool og0Fire = io_deqIssue[0].valid && io_deqReady[0];
            io_wakeupToLRQ = lrqStaBits_reg.read();
            io_wakeupToLRQ.valid = lrqStaValid_reg.read();
            io_wakeupToLRQCancel.og0Cancel = false;
            io_wakeupToLRQCancel.og1Cancel = lrqStaOg1Cancel_reg.read();

            BackendLRQWakeup nxtBits{};
            nxtBits.valid = og0Fire;
            nxtBits.sqIdx_first_flag  = io_deqOg1Payload[0].sqIdx_first_flag;
            nxtBits.sqIdx_second_flag = io_deqOg1Payload[0].sqIdx_second_flag;
            nxtBits.sqIdx_value       = io_deqOg1Payload[0].sqIdx_value;
            lrqStaValid_reg.write(og0Fire);
            lrqStaBits_reg.write(nxtBits);

            lrqStaOg1Fire_reg.write(og0Fire);
            lrqStaLoadDep_reg.update(io_deqIssue[0].loadDependency, og0Fire);
            bool og1Fire = lrqStaOg1Fire_reg.read();
            bool og1LdCancel = loadShouldCancel(lrqStaLoadDep_reg.read(), io_ldCancel);
            uint8_t exuId = portExuIdx[0];
            bool og1ExuCancel = (exuId < 24) ? io_og1Cancel[exuId] : false;
            lrqStaOg1Cancel_reg.write(og1Fire && (og1ExuCancel || og1LdCancel));
        } else if (memKind == MemIQKind::Std) {
            bool s0SelFire = (chosenIdx[0] >= 0);
            io_wakeupToLRQ.valid = lrqStdOg0Fire_reg.read();
            io_wakeupToLRQ.sqIdx_first_flag  = io_deqOg1Payload[0].sqIdx_first_flag;
            io_wakeupToLRQ.sqIdx_second_flag = io_deqOg1Payload[0].sqIdx_second_flag;
            io_wakeupToLRQ.sqIdx_value       = io_deqOg1Payload[0].sqIdx_value;
            io_wakeupToLRQCancel.og0Cancel   = lrqStdOg0Cancel_reg.read();
            io_wakeupToLRQCancel.og1Cancel   = lrqStdOg1Cancel_reg.read();

            uint8_t exuId = portExuIdx[0];
            bool og0Fire = lrqStdOg0Fire_reg.read();
            bool og1Fire = lrqStdOg1Fire_reg.read();
            lrqStdOg0Fire_reg.write(s0SelFire);
            lrqStdOg1Fire_reg.write(og0Fire);
            lrqStdOg0Cancel_reg.write(og0Fire && (exuId < 24 ? io_og0Cancel[exuId] : false));
            lrqStdOg1Cancel_reg.write(og1Fire && (exuId < 24 ? io_og1Cancel[exuId] : false));
        }

        // --------------------------------------------------------------------
        // 4. 1:1 RTL Entry Transfer Pipeline (Entries.scala:119-247, EnqPolicy.sv, EntryBundles.scala:228,549)
        //    CRITICAL: validVec, issuedVec, validForTrans, and enqReady read .q (validRegs / entryRegs.issued)
        //    BEFORE cycle-T deqSuccess/flushed, and EnqPolicy uses CircSelectOne (lowest on 0, highest on 1)!
        // --------------------------------------------------------------------
        std::array<bool, NumEntries> regValid{};
        std::array<bool, NumEntries> regIssued{};
        std::array<bool, NumEntries> validForTrans{};
        std::array<bool, NumEntries> transEntryValid{};
        for (size_t i = 0; i < NumEntries; ++i) {
            regValid[i]        = validRegs[i].read();
            regIssued[i]       = regValid[i] ? entryRegs[i].read().issued : false;
            validForTrans[i]   = regValid[i] && !regIssued[i];
            transEntryValid[i] = regValid[i] && !entryFlushed[i] && !regIssued[i];
        }

        // EnqPolicy.sv: SelectOne("circ", canEnqVec, 2) -> slot 0 = lowest set bit, slot 1 = highest set bit
        auto runEnqPolicy = [](uint32_t mask) {
            struct SelPair { Valid<uint32_t> s0{}; Valid<uint32_t> s1{}; } out;
            if (mask != 0u) {
                out.s0.valid = true;
                out.s0.bits  = (1u << std::countr_zero(mask));
                if (std::popcount(mask) >= 2) {
                    out.s1.valid = true;
                    out.s1.bits  = (1u << (31 - std::countl_zero(mask)));
                }
            }
            return out;
        };

        std::array<bool, NumEntries> nextValid = entryAlive;
        alignas(EntryPayload) unsigned char nextPayloadBuf[sizeof(EntryPayload) * NumEntries];
        auto* nextPayload = reinterpret_cast<EntryPayload*>(nextPayloadBuf);
        for (size_t i = 0; i < NumEntries; ++i) {
            if (entryAlive[i]) {
                new (&nextPayload[i]) EntryPayload(updatedEntries[i]);
            }
        }
        std::array<bool, NumEnq> enqTransSel{};
        enqTransSel.fill(false);
        uint32_t compNewEnqOH_0 = 0u, compNewEnqOH_1 = 0u;
        uint32_t simpNewEnqOH_0 = 0u, simpNewEnqOH_1 = 0u;

        size_t enqRegValidCnt = 0;
        for (size_t e = 0; e < NumEnq; ++e) {
            if (regValid[e]) enqRegValidCnt++;
        }

        if constexpr (NumSimp == 0 && NumComp > 0) {
            uint32_t canEnqMask = 0u;
            for (size_t k = 0; k < NumComp; ++k) {
                if (!regValid[NumEnq + k]) canEnqMask |= (1u << k);
            }
            bool enqCanTrans = (enqRegValidCnt <= static_cast<size_t>(std::popcount(canEnqMask)));
            auto pol = runEnqPolicy(canEnqMask);
            Valid<uint32_t> sel0{pol.s0.valid && validForTrans[0], pol.s0.bits};
            Valid<uint32_t> sel1{};
            if constexpr (NumEnq > 1) {
                sel1.valid = (!validForTrans[0] ? pol.s0.valid : pol.s1.valid) && validForTrans[1];
                sel1.bits  = !validForTrans[0] ? pol.s0.bits : pol.s1.bits;
            }
            enqTransSel[0] = enqCanTrans && sel0.valid;
            if constexpr (NumEnq > 1) enqTransSel[1] = enqCanTrans && sel1.valid;

            uint32_t finalOH0 = enqTransSel[0] ? sel0.bits : 0u;
            uint32_t finalOH1 = (NumEnq > 1 && enqTransSel[1]) ? sel1.bits : 0u;

            if (enqTransSel[0]) nextValid[0] = false;
            if constexpr (NumEnq > 1) { if (enqTransSel[1]) nextValid[1] = false; }

            for (size_t k = 0; k < NumComp; ++k) {
                bool from0 = ((finalOH0 >> k) & 1u) != 0u;
                bool from1 = ((finalOH1 >> k) & 1u) != 0u;
                if (from0 && transEntryValid[0]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[0]);
                } else if (from1 && NumEnq > 1 && transEntryValid[1]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[1]);
                }
            }
            compNewEnqOH_0 = transEntryValid[0] ? finalOH0 : 0u;
            if constexpr (NumEnq > 1) compNewEnqOH_1 = transEntryValid[1] ? finalOH1 : 0u;
        } else if constexpr (NumComp == 0 && NumSimp > 0) {
            uint32_t canEnqMask = 0u;
            for (size_t k = 0; k < NumSimp; ++k) {
                if (!regValid[NumEnq + k]) canEnqMask |= (1u << k);
            }
            bool enqCanTrans = (enqRegValidCnt <= static_cast<size_t>(std::popcount(canEnqMask)));
            auto pol = runEnqPolicy(canEnqMask);
            Valid<uint32_t> sel0{pol.s0.valid && validForTrans[0], pol.s0.bits};
            Valid<uint32_t> sel1{};
            if constexpr (NumEnq > 1) {
                sel1.valid = (!validForTrans[0] ? pol.s0.valid : pol.s1.valid) && validForTrans[1];
                sel1.bits  = !validForTrans[0] ? pol.s0.bits : pol.s1.bits;
            }
            enqTransSel[0] = enqCanTrans && sel0.valid;
            if constexpr (NumEnq > 1) enqTransSel[1] = enqCanTrans && sel1.valid;

            uint32_t finalOH0 = enqTransSel[0] ? sel0.bits : 0u;
            uint32_t finalOH1 = (NumEnq > 1 && enqTransSel[1]) ? sel1.bits : 0u;

            if (enqTransSel[0]) nextValid[0] = false;
            if constexpr (NumEnq > 1) { if (enqTransSel[1]) nextValid[1] = false; }

            for (size_t k = 0; k < NumSimp; ++k) {
                bool from0 = ((finalOH0 >> k) & 1u) != 0u;
                bool from1 = ((finalOH1 >> k) & 1u) != 0u;
                if (from0 && transEntryValid[0]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[0]);
                } else if (from1 && NumEnq > 1 && transEntryValid[1]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[1]);
                }
            }
            simpNewEnqOH_0 = transEntryValid[0] ? finalOH0 : 0u;
            if constexpr (NumEnq > 1) simpNewEnqOH_1 = transEntryValid[1] ? finalOH1 : 0u;
        } else if constexpr (NumSimp > 0 && NumComp > 0) {
            // Entries.scala:189-198
            uint32_t compCanEnqMask = 0u;
            for (size_t k = 0; k < NumComp; ++k) {
                if (!regValid[NumEnq + NumSimp + k]) compCanEnqMask |= (1u << k);
            }
            size_t freeCompRegCnt = static_cast<size_t>(std::popcount(compCanEnqMask));

            bool simpAnyRegValid = false;
            uint32_t simpReqMask = 0u;
            for (size_t k = 0; k < NumSimp; ++k) {
                if (regValid[NumEnq + k]) simpAnyRegValid = true;
                if (validForTrans[NumEnq + k]) simpReqMask |= (1u << k);
            }

            bool enqCanTrans2Comp = (enqRegValidCnt <= freeCompRegCnt) && !simpAnyRegValid;
            bool simpCanTrans0 = !enqCanTrans2Comp && (freeCompRegCnt >= 1);
            bool simpCanTrans1 = !enqCanTrans2Comp && (freeCompRegCnt >= 2);

            // IssueQueue.scala:592-600: simpEntryDeqSelVec(0..1) via simpAgeDet
            uint32_t simpDeqOH0 = 0u, simpDeqOH1 = 0u;
            if (simpReqMask != 0u) {
                simpAgeDet.canIssueMask[0] = simpReqMask;
                simpAgeDet.enqOH.fill(0u);
                simpAgeDet.evalComb();
                simpDeqOH0 = simpAgeDet.oldestOH[0].bits;
                uint32_t remMask = simpReqMask & ~simpDeqOH0;
                if (NumEnq > 1 && remMask != 0u) {
                    simpAgeDet.canIssueMask[0] = remMask;
                    simpAgeDet.evalComb();
                    simpDeqOH1 = simpAgeDet.oldestOH[0].bits;
                }
            }

            // Entries.scala:139 & EntryBundles.scala:228: simpTransSel & simpEntryEnqReadyVec
            uint32_t simpCanEnqMask = 0u;
            std::array<bool, NumSimp> simpTransSel{};
            for (size_t k = 0; k < NumSimp; ++k) {
                bool ts = (((simpDeqOH0 >> k) & 1u) != 0u && simpCanTrans0) ||
                          (((simpDeqOH1 >> k) & 1u) != 0u && simpCanTrans1);
                simpTransSel[k] = ts;
                if (!regValid[NumEnq + k] || ts) {
                    simpCanEnqMask |= (1u << k);
                }
            }

            bool enqCanTrans2Simp = !enqCanTrans2Comp &&
                                    (enqRegValidCnt <= static_cast<size_t>(std::popcount(simpCanEnqMask)));

            auto simpPol = runEnqPolicy(simpCanEnqMask);
            auto compPol = runEnqPolicy(compCanEnqMask);

            Valid<uint32_t> simpSel0{simpPol.s0.valid && validForTrans[0], simpPol.s0.bits};
            Valid<uint32_t> compSel0{compPol.s0.valid && validForTrans[0], compPol.s0.bits};
            Valid<uint32_t> simpSel1{}, compSel1{};
            if constexpr (NumEnq > 1) {
                simpSel1.valid = (!validForTrans[0] ? simpPol.s0.valid : simpPol.s1.valid) && validForTrans[1];
                simpSel1.bits  = !validForTrans[0] ? simpPol.s0.bits : simpPol.s1.bits;
                compSel1.valid = (!validForTrans[0] ? compPol.s0.valid : compPol.s1.valid) && validForTrans[1];
                compSel1.bits  = !validForTrans[0] ? compPol.s0.bits : compPol.s1.bits;
            }

            enqTransSel[0] = (enqCanTrans2Simp && simpSel0.valid) || (enqCanTrans2Comp && compSel0.valid);
            if constexpr (NumEnq > 1) {
                enqTransSel[1] = (enqCanTrans2Simp && simpSel1.valid) || (enqCanTrans2Comp && compSel1.valid);
            }

            uint32_t finalSimpOH0 = (enqCanTrans2Simp && simpSel0.valid) ? simpSel0.bits : 0u;
            uint32_t finalSimpOH1 = (NumEnq > 1 && enqCanTrans2Simp && simpSel1.valid) ? simpSel1.bits : 0u;

            uint32_t finalCompOH0 = enqCanTrans2Comp
                ? (compSel0.valid ? compSel0.bits : 0u)
                : (compPol.s0.valid ? compPol.s0.bits : 0u);
            uint32_t finalCompOH1 = 0u;
            if constexpr (NumEnq > 1) {
                finalCompOH1 = enqCanTrans2Comp
                    ? (compSel1.valid ? compSel1.bits : 0u)
                    : (compPol.s1.valid ? compPol.s1.bits : 0u);
            }

            // Clear EnqEntries & SimpEntries whose transSel fired (EntryBundles.scala:229,239-242)
            if (enqTransSel[0]) nextValid[0] = false;
            if constexpr (NumEnq > 1) { if (enqTransSel[1]) nextValid[1] = false; }
            for (size_t k = 0; k < NumSimp; ++k) {
                if (simpTransSel[k]) nextValid[NumEnq + k] = false;
            }

            // Build compEnqVec(0..1) = Mux(enqCanTrans2Comp, enqEntryTransVec, Mux1H(simpDeqOH, simpEntryTransVec))
            bool compEnq0Valid = false, compEnq1Valid = false;
            const EntryPayload* compEnq0Ptr = nullptr;
            const EntryPayload* compEnq1Ptr = nullptr;
            if (enqCanTrans2Comp) {
                compEnq0Valid = transEntryValid[0];
                if (compEnq0Valid) compEnq0Ptr = &updatedEntries[0];
                if constexpr (NumEnq > 1) {
                    compEnq1Valid = transEntryValid[1];
                    if (compEnq1Valid) compEnq1Ptr = &updatedEntries[1];
                }
            } else {
                if (simpDeqOH0 != 0u) {
                    size_t sk0 = static_cast<size_t>(std::countr_zero(simpDeqOH0));
                    compEnq0Valid = transEntryValid[NumEnq + sk0];
                    if (compEnq0Valid) compEnq0Ptr = &updatedEntries[NumEnq + sk0];
                }
                if (NumEnq > 1 && simpDeqOH1 != 0u) {
                    size_t sk1 = static_cast<size_t>(std::countr_zero(simpDeqOH1));
                    compEnq1Valid = transEntryValid[NumEnq + sk1];
                    if (compEnq1Valid) compEnq1Ptr = &updatedEntries[NumEnq + sk1];
                }
            }

            // Write CompEntries (Entries.scala:236-243)
            for (size_t k = 0; k < NumComp; ++k) {
                bool sel0 = ((finalCompOH0 >> k) & 1u) != 0u;
                bool sel1 = ((finalCompOH1 >> k) & 1u) != 0u;
                if (sel0 && compEnq0Valid) {
                    nextValid[NumEnq + NumSimp + k] = true;
                    new (&nextPayload[NumEnq + NumSimp + k]) EntryPayload(*compEnq0Ptr);
                } else if (sel1 && compEnq1Valid) {
                    nextValid[NumEnq + NumSimp + k] = true;
                    new (&nextPayload[NumEnq + NumSimp + k]) EntryPayload(*compEnq1Ptr);
                }
            }

            // Write SimpEntries (Entries.scala:224-231; overwrites cleared SimpEntry when simultaneous trans+enq!)
            for (size_t k = 0; k < NumSimp; ++k) {
                bool sel0 = ((finalSimpOH0 >> k) & 1u) != 0u;
                bool sel1 = ((finalSimpOH1 >> k) & 1u) != 0u;
                if (sel0 && transEntryValid[0]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[0]);
                } else if (sel1 && NumEnq > 1 && transEntryValid[1]) {
                    nextValid[NumEnq + k] = true;
                    new (&nextPayload[NumEnq + k]) EntryPayload(updatedEntries[1]);
                }
            }

            // Entries.scala:418-419: simpEntryEnqSelVec & compEntryEnqSelVec
            simpNewEnqOH_0 = transEntryValid[0] ? finalSimpOH0 : 0u;
            if constexpr (NumEnq > 1) simpNewEnqOH_1 = transEntryValid[1] ? finalSimpOH1 : 0u;
            compNewEnqOH_0 = compEnq0Valid ? finalCompOH0 : 0u;
            if constexpr (NumEnq > 1) compNewEnqOH_1 = compEnq1Valid ? finalCompOH1 : 0u;
        }

        compAgeDet.enqOH[0] = compNewEnqOH_0;
        if constexpr (NumEnq > 1) compAgeDet.enqOH[1] = compNewEnqOH_1;
        compAgeDet.evalComb();

        simpAgeDet.enqOH[0] = simpNewEnqOH_0;
        if constexpr (NumEnq > 1) simpAgeDet.enqOH[1] = simpNewEnqOH_1;
        simpAgeDet.evalComb();

        // --------------------------------------------------------------------
        // 5. Accept new dispatches into EnqEntries [0..NumEnq-1]
        //    IssueQueue.scala:208-210, 1091-1105:
        //    io.enq(e).ready := enqReady_reg; s0_doEnqSelValidVec := valid && ready && !io.flush.valid
        // --------------------------------------------------------------------
        enqAgeDet.enqOH.fill(0u);
        const bool curEnqReady = !in_reset && enqReady_reg.read();
        for (size_t e = 0; e < NumEnq; ++e) {
            io_enq[e].ready = curEnqReady;
            bool enqEntryCanAccept = !regValid[e] || enqTransSel[e];
            bool fire = io_enq[e].valid && curEnqReady && !io_flush.valid && enqEntryCanAccept;
            if (fire) {
                EntryPayload np{};
                if (io_enq[e].bits.hasDispatchUop) {
                    const auto& d = io_enq[e].bits.disp;
                    np.disp = d;
                    np.hasDisp = true;
                    np.fuTypeOH = d.fuType;
                    np.uop.robIdx    = d.robIdx;
                    np.uop.ftqPtr    = d.ftqPtr;
                    np.uop.ftqOffset = d.ftqOffset;
                    np.uop.fuOpType  = d.fuOpType;
                    np.uop.rfWen     = d.rfWen;
                    np.uop.fpWen     = d.fpWen;
                    np.uop.vecWen    = d.vecWen;
                    np.uop.v0Wen     = d.v0Wen;
                    np.uop.vlWen     = d.vlWen;
                    np.uop.pdest     = d.pdest;
                    np.uop.flushPipe  = d.flushPipe;
                    np.uop.fpu_wflags = d.fpu_wflags;
                    np.uop.imm       = d.imm;
                    np.uop.pd.isRVC  = d.isRVC;
                    np.uop.pred_taken = d.predTaken;
                    np.uop.lqIdx     = d.lqIdx;
                    np.uop.sqIdx     = SqPtr{
                        d.sqIdx_first_flag,
                        ((d.sqIdx_second_flag ? 1u : 0u) << 6) | static_cast<uint32_t>(d.sqIdx_value & 0x3Fu)
                    };
                    np.uop.pc        = d.debug_pc;
                    np.uop.instr     = d.debug_instr;

                    bool hasImmSel = (d.selImm != BackendImmExtractor::SEL_X &&
                                      d.selImm != BackendImmExtractor::SEL_IMM_X);
                    for (size_t s = 0; s < 4; ++s) {
                        bool immHere = hasImmSel && (s == 1 || (memKind == MemIQKind::Ldu && s == 0 && d.srcType[0] == 0));
                        SrcType st = mapRtlSrcType(d.srcType[s], immHere);
                        np.src[s].srcType = st;
                        np.src[s].psrc    = d.psrc[s];
                        if (st == SrcType::Imm) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::Imm;
                        } else if (st == SrcType::No || (st == SrcType::Xp && d.psrc[s] == 0)) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::Zero;
                        } else if (isVecIQ && s < 3 && st == SrcType::Vp && d.psrc[s] == 0) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::V0;
                            np.src[s].loadDependency = d.srcLoadDependency[s];
                        } else {
                            bool useRC = (s < 2) && (st == SrcType::Xp) && d.useRegCache[s];
                            np.src[s].ready = d.srcState[s];
                            np.src[s].useRegCache = useRC;
                            np.src[s].rcIdx = (s < 2) ? d.regCacheIdx[s] : 0u;
                            np.src[s].dataSource = useRC ? DataSourceEnc::RegCache : DataSourceEnc::Reg;
                            np.src[s].loadDependency = d.srcLoadDependency[s];
                        }
                    }
                    bool isVsetNeedVl = isVecIQ ||
                                        ((d.fuType & (BackendFuTypeOH::mask(BackendFuTypeOH::Vsetfwf) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::VialuF) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vimac) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vppu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vipu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vfalu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vfma) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vfdiv) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vfcvt) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vldu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vstu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vsegldu) |
                                                      BackendFuTypeOH::mask(BackendFuTypeOH::Vsegstu))) != 0);
                    np.vlNeed  = isVsetNeedVl;
                    np.vlReady = !isVsetNeedVl || d.srcStateVl;
                    np.psrcVl  = d.psrcVl;
                    if (memKind == MemIQKind::VecMem && d.vpu_isVleff) {
                        bool lqAfterDeq = (d.lqIdx.flag ^ io_lqDeqPtr.flag) ^ (d.lqIdx.value > io_lqDeqPtr.value);
                        np.blocked = lqAfterDeq;
                    }
                } else {
                    np.uop = io_enq[e].bits.uop;
                    np.fuTypeOH = (io_enq[e].bits.fuTypeOH != 0)
                        ? io_enq[e].bits.fuTypeOH
                        : BackendFuTypeOH::fromCommonFuType(np.uop.fuType);
                    for (size_t s = 0; s < 3; ++s) {
                        np.src[s].srcType = np.uop.srcType[s];
                        np.src[s].psrc    = np.uop.psrc[s];
                        if (np.uop.srcType[s] == SrcType::Imm) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::Imm;
                        } else if (np.uop.srcType[s] == SrcType::No ||
                                   (np.uop.srcType[s] == SrcType::Xp && np.uop.psrc[s] == 0)) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::Zero;
                        } else if (isVecIQ && np.uop.srcType[s] == SrcType::Vp && np.uop.psrc[s] == 0) {
                            np.src[s].ready = true;
                            np.src[s].dataSource = DataSourceEnc::V0;
                            np.src[s].loadDependency = io_enq[e].bits.srcLoadDependency[s];
                        } else {
                            np.src[s].ready = io_enq[e].bits.srcReady[s];
                            np.src[s].useRegCache = io_enq[e].bits.srcUseRegCache[s];
                            np.src[s].rcIdx = io_enq[e].bits.srcRCIdx[s];
                            np.src[s].dataSource = io_enq[e].bits.srcUseRegCache[s]
                                ? DataSourceEnc::RegCache
                                : DataSourceEnc::Reg;
                            np.src[s].loadDependency = io_enq[e].bits.srcLoadDependency[s];
                        }
                    }
                    np.src[3].srcType = SrcType::No;
                    np.src[3].ready = true;
                    np.src[3].dataSource = DataSourceEnc::Zero;
                    np.vlNeed  = !io_enq[e].bits.srcVlReady;
                    np.vlReady = io_enq[e].bits.srcVlReady;
                    np.psrcVl  = io_enq[e].bits.psrcVl;
                }
                // IssueQueue.scala:326-340 & Entries.scala:124:
                // Latch unshifted srcLoadDependency for enqDelayIn1, and shift entryReg.srcLoadDependency << 1!
                EnqSrcLoadDepArr rawLdDep{};
                for (size_t s = 0; s < 4; ++s) {
                    auto& st = np.src[s];
                    rawLdDep[s] = st.loadDependency;
                    if (st.srcType == SrcType::No || st.srcType == SrcType::Imm ||
                        (st.srcType == SrcType::Xp && st.psrc == 0) ||
                        (isVecIQ && s < 3 && st.srcType == SrcType::Vp && st.psrc == 0)) {
                        for (size_t ld = 0; ld < 3; ++ld) {
                            st.loadDependency[ld] = static_cast<uint8_t>((st.loadDependency[ld] << 1) & 0x3u);
                        }
                        continue;
                    }
                    st.dataSource = DataSourceEnc::Reg;
                    for (size_t ld = 0; ld < 3; ++ld) {
                        st.loadDependency[ld] = static_cast<uint8_t>((st.loadDependency[ld] << 1) & 0x3u);
                    }
                }
                enqDelaySrcLoadDep_regs[e].write(rawLdDep);

                np.issued = false;
                np.firstIssue = true;
                np.issueTimer = 0;

                nextValid[e] = true;
                new (&nextPayload[e]) EntryPayload(np);
                enqDelayValidRegs[e].write(true);
                enqAgeDet.enqOH[e] = (1u << e);
            } else {
                enqDelayValidRegs[e].write(false);
                enqDelaySrcLoadDep_regs[e].write(enqDelaySrcLoadDep_regs[e].read());
            }
        }
        enqAgeDet.evalComb();

        for (size_t i = 0; i < NumEntries; ++i) {
            validRegs[i].write(nextValid[i]);
            if (nextValid[i]) entryRegs[i].write(nextPayload[i]);
        }

        // IssueQueue.scala:1091-1104: GatedValidRegNext((!othersCanotIn || !enqHasValidRegNext) && !enqHasIssuedRegNext)
        bool enqHasValidRegNext = false;
        bool enqHasIssuedRegNext = false;
        for (size_t e = 0; e < NumEnq; ++e) {
            if (nextValid[e]) {
                enqHasValidRegNext = true;
                if (nextPayload[e].issued) enqHasIssuedRegNext = true;
            }
        }
        size_t freeBufNext = 0;
        if constexpr (NumSimp > 0) {
            for (size_t k = 0; k < NumSimp; ++k) {
                if (!nextValid[NumEnq + k]) freeBufNext++;
            }
        } else {
            for (size_t k = NumEnq; k < NumEntries; ++k) {
                if (!nextValid[k]) freeBufNext++;
            }
        }
        bool othersCanotIn = (freeBufNext < NumEnq);
        enqReady_reg.write((!othersCanotIn || !enqHasValidRegNext) && !enqHasIssuedRegNext);

        for (size_t w = 0; w < MaxWakeupIQ; ++w) wakeupFromIQDelayed_regs[w].write(io_wakeupFromIQ[w]);
        for (size_t w = 0; w < MaxWakeupWB; ++w) wakeupFromWBDelayed_regs[w].write(io_wakeupFromWB[w]);
        for (size_t k = 0; k < 24; ++k) og0CancelDelayed_regs[k].write(io_og0Cancel[k]);
        for (size_t k = 0; k < 3; ++k) ldCancelDelayed_regs[k].write(io_ldCancel[k]);
    }

    void posedge() override {
        for (size_t d = 0; d < NumDeq; ++d) {
            wakeupQueues[d].posedge();
            fuBusyTables[d].posedge(in_reset);
            intWbBusyTables[d].posedge(in_reset);
            fpWbBusyTables[d].posedge(in_reset);
            if (in_reset) {
                deqValidRegs[d].reset();
            } else {
                deqValidRegs[d].posedge();
            }
            deqIssueRegs[d].posedge();
            deqOg1Regs[d].posedge();
            deqUopRegs[d].posedge();
            deqExtraRegs[d].posedge();
        }
        enqAgeDet.posedge(in_reset);
        simpAgeDet.posedge(in_reset);
        compAgeDet.posedge(in_reset);
        for (size_t e = 0; e < NumEnq; ++e) {
            if (in_reset) {
                enqDelayValidRegs[e].reset();
                enqDelaySrcLoadDep_regs[e].reset();
            } else {
                enqDelayValidRegs[e].posedge();
                enqDelaySrcLoadDep_regs[e].posedge();
            }
        }
        for (size_t w = 0; w < MaxWakeupIQ; ++w) {
            if (in_reset) wakeupFromIQDelayed_regs[w].reset();
            else wakeupFromIQDelayed_regs[w].posedge();
        }
        for (size_t w = 0; w < MaxWakeupWB; ++w) {
            if (in_reset) wakeupFromWBDelayed_regs[w].reset();
            else wakeupFromWBDelayed_regs[w].posedge();
        }
        for (size_t k = 0; k < 24; ++k) {
            if (in_reset) og0CancelDelayed_regs[k].reset();
            else og0CancelDelayed_regs[k].posedge();
        }
        for (size_t k = 0; k < 3; ++k) {
            if (in_reset) ldCancelDelayed_regs[k].reset();
            else ldCancelDelayed_regs[k].posedge();
        }
        for (size_t i = 0; i < NumEntries; ++i) {
            if (in_reset) {
                validRegs[i].reset();
            } else {
                validRegs[i].posedge();
                if (validRegs[i].q) {
                    entryRegs[i].posedge();
                }
            }
        }
        if (in_reset) {
            lrqStaValid_reg.reset();
            lrqStaBits_reg.reset();
            lrqStaOg1Fire_reg.reset();
            lrqStaLoadDep_reg.reset();
            lrqStaOg1Cancel_reg.reset();
            lrqStdOg0Fire_reg.reset();
            lrqStdOg1Fire_reg.reset();
            lrqStdOg0Cancel_reg.reset();
            lrqStdOg1Cancel_reg.reset();
            loadWakeup_reg.reset();
            enqReady_reg.reset();
            sawResetPosedge = true;
        } else {
            lrqStaValid_reg.posedge();
            lrqStaBits_reg.posedge();
            lrqStaOg1Fire_reg.posedge();
            lrqStaLoadDep_reg.posedge();
            lrqStaOg1Cancel_reg.posedge();
            lrqStdOg0Fire_reg.posedge();
            lrqStdOg1Fire_reg.posedge();
            lrqStdOg0Cancel_reg.posedge();
            lrqStdOg1Cancel_reg.posedge();
            loadWakeup_reg.posedge();
            enqReady_reg.posedge();
        }
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_BACKEND_ISSUE_QUEUE_HH__
