// 1:1 Cycle-Exact Chisel-to-C++ DataPath, PregFiles, Arbiters, WbFuBusyTable, & BypassNetwork
// Mirrors rtl/src/main/scala/xiangshan/backend/{datapath/*,regfile/*}
#ifndef __CPU_KMHV3_BACKEND_DATAPATH_HH__
#define __CPU_KMHV3_BACKEND_DATAPATH_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct Vec128 {
    uint64_t lo = 0;
    uint64_t hi = 0;
    constexpr bool operator==(const Vec128& o) const noexcept { return lo == o.lo && hi == o.hi; }
};

// ============================================================================
// 1. Physical Register Files (Regfile.scala)
// ============================================================================

// 4-bank 224-entry Integer Physical Register File (56 entries/bank, 12 banked RD, 9 WR, x0=0)
class IntPregFile {
public:
    static constexpr size_t NumEntries   = DefaultConfigParams::IntPhyRegs;   // 224
    static constexpr size_t NumBanks     = DefaultConfigParams::IntPregBanks; // 4
    static constexpr size_t BankEntries  = NumEntries / NumBanks;             // 56
    static constexpr size_t NumReadPorts = 12;
    static constexpr size_t NumWritePorts = 9;

    struct WritePort {
        bool wen = false;
        uint8_t addr = 0;
        uint64_t data = 0;
    };

private:
    std::array<ZeroReg<uint64_t>, NumEntries> mem{};
    std::array<std::array<Reg<uint8_t>, NumBanks>, NumReadPorts> raddr_regs{};

public:
    std::array<std::array<uint8_t, NumBanks>, NumReadPorts> raddr{};
    std::array<std::array<uint64_t, NumBanks>, NumReadPorts> rdata{};
    std::array<WritePort, NumWritePorts> writePorts{};

    IntPregFile() {
        for (auto& m : mem) m = ZeroReg<uint64_t>{};
        for (auto& rp : raddr_regs)
            for (auto& b : rp) b = Reg<uint8_t>(0);
    }

    void evalComb() {
        // Read data from registered bank addresses
        for (size_t p = 0; p < NumReadPorts; ++p) {
            for (size_t b = 0; b < NumBanks; ++b) {
                uint8_t entry = raddr_regs[p][b].read() & 0x3Fu;
                size_t idx = static_cast<size_t>(entry) * NumBanks + b;
                if (idx == 0 || idx >= NumEntries) {
                    rdata[p][b] = 0ULL;
                } else {
                    rdata[p][b] = mem[idx].read();
                }
                raddr_regs[p][b].write(raddr[p][b] & 0x3Fu);
            }
        }
        // Write mux per register (entry 0 hardwired to 0)
        mem[0].write(0ULL);
        for (size_t i = 1; i < NumEntries; ++i) {
            bool hit = false;
            uint64_t wval = 0ULL;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (writePorts[w].wen && writePorts[w].addr == i) {
                    hit = true;
                    wval |= writePorts[w].data;
                }
            }
            mem[i].write(hit ? wval : mem[i].read());
        }
    }

    void posedge() {
        for (auto& m : mem) m.posedge();
        for (auto& rp : raddr_regs)
            for (auto& b : rp) b.posedge();
    }

    [[nodiscard]] uint64_t directRead(uint8_t preg) const noexcept {
        if (preg == 0 || preg >= NumEntries) return 0ULL;
        return mem[preg].read();
    }
    void directWrite(uint8_t preg, uint64_t val) noexcept {
        if (preg == 0 || preg >= NumEntries) return;
        mem[preg].q = val;
        mem[preg].d = val;
    }
};

// Generic 1-bank synchronous-read Physical Register File (Fp: 256x64, Vf: 128x128, V0: 22x128, Vl: 32x8)
template <typename TData, size_t NumEntries, size_t NumReadPorts, size_t NumWritePorts, bool ResetEntry0 = false>
class SimplePregFile {
public:
    struct WritePort {
        bool wen = false;
        uint8_t addr = 0;
        TData data{};
    };

private:
    std::array<ZeroReg<TData>, NumEntries> mem{};
    std::array<Reg<uint8_t>, NumReadPorts> raddr_regs{};

public:
    std::array<uint8_t, NumReadPorts> raddr{};
    std::array<TData, NumReadPorts> rdata{};
    std::array<WritePort, NumWritePorts> writePorts{};

    SimplePregFile() {
        for (auto& m : mem) m = ZeroReg<TData>{};
        for (auto& r : raddr_regs) r = Reg<uint8_t>(0);
    }

    void asyncReset() {
        if constexpr (ResetEntry0) {
            mem[0].reset();
        }
    }

    void evalComb() {
        for (size_t p = 0; p < NumReadPorts; ++p) {
            uint8_t idx = raddr_regs[p].read();
            rdata[p] = (idx < NumEntries) ? mem[idx].read() : TData{};
            raddr_regs[p].write(raddr[p]);
        }
        for (size_t i = 0; i < NumEntries; ++i) {
            bool hit = false;
            TData wval{};
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (writePorts[w].wen && writePorts[w].addr == i) {
                    hit = true;
                    wval = writePorts[w].data;
                }
            }
            mem[i].write(hit ? wval : mem[i].read());
        }
    }

    [[nodiscard]] const TData& evalReadPortOnly(size_t p, uint8_t addr) noexcept {
        uint8_t idx = raddr_regs[p].read();
        rdata[p] = (idx < NumEntries) ? mem[idx].read() : TData{};
        raddr[p] = addr;
        raddr_regs[p].write(addr);
        return rdata[p];
    }

    void posedgeReadPortOnly(size_t p) noexcept {
        raddr_regs[p].posedge();
    }

    void posedge(bool rst = false) {
        if (rst && ResetEntry0) {
            mem[0].reset();
            for (size_t i = 1; i < NumEntries; ++i) mem[i].posedge();
        } else {
            for (auto& m : mem) m.posedge();
        }
        for (auto& r : raddr_regs) r.posedge();
    }

    [[nodiscard]] const TData& directRead(size_t preg) const noexcept {
        static const TData zero{};
        return (preg < NumEntries) ? mem[preg].read() : zero;
    }
    void directWrite(size_t preg, const TData& val) noexcept {
        if (preg >= NumEntries) return;
        mem[preg].q = val;
        mem[preg].d = val;
    }
};

using FpPregFile = SimplePregFile<uint64_t, DefaultConfigParams::FpPhyRegs, 14, 8, false>;
using VfPregFile = SimplePregFile<Vec128,   DefaultConfigParams::VfPhyRegs, 12, 6, false>;
using V0PregFile = SimplePregFile<Vec128,   DefaultConfigParams::V0PhyRegs, 4,  4, false>;
using VlPregFile = SimplePregFile<uint8_t,  DefaultConfigParams::VlPhyRegs, 4,  4, true>;

// ============================================================================
// 2. OldestArbiter & IntRFBankReadArbiter (RFReadArbiter.scala)
// ============================================================================
template <size_t N>
class OldestArbiter {
    static_assert(N >= 1 && N <= 4);
public:
    struct Req {
        bool valid = false;
        uint8_t addr = 0;
        RobPtr robIdx{};
        bool issueValid = false;
    };

private:
    std::array<Reg<bool>, N> validVecReg{};
    std::array<Reg<RobPtr>, N> robIdxVecReg{};
    std::array<Reg<uint8_t>, N> priorityVecReg{};

public:
    std::array<Req, N> in{};
    std::array<bool, N> in_ready{};
    bool out_valid = false;
    uint8_t out_addr = 0;

    OldestArbiter() {
        for (size_t i = 0; i < N; ++i) {
            validVecReg[i] = Reg<bool>(false);
            robIdxVecReg[i] = Reg<RobPtr>(RobPtr{});
            priorityVecReg[i] = Reg<uint8_t>(static_cast<uint8_t>(1u << i));
        }
    }

    void asyncReset() {
        if constexpr (N > 1) {
            for (size_t i = 0; i < N; ++i) {
                validVecReg[i].reset();
                priorityVecReg[i].reset();
            }
        }
    }

    void evalComb() {
        if constexpr (N == 1) {
            in_ready[0] = true;
            out_valid = in[0].valid;
            out_addr = in[0].addr;
            return;
        }
        uint8_t mergePriority = 0;
        for (size_t i = 0; i < N; ++i) {
            if (in[i].valid) {
                mergePriority |= priorityVecReg[i].read();
            }
        }
        // LZD(Reverse(x)) -> index of lowest set bit, or N if 0
        uint8_t lzdMerge = (mergePriority == 0)
            ? static_cast<uint8_t>(N)
            : static_cast<uint8_t>(std::countr_zero(mergePriority));

        out_valid = false;
        out_addr = 0;

        for (size_t i = 0; i < N; ++i) {
            if (in[i].valid) out_valid = true;

            uint8_t p_cur = priorityVecReg[i].read();
            uint8_t lzdPrio = (p_cur == 0)
                ? static_cast<uint8_t>(N)
                : static_cast<uint8_t>(std::countr_zero(p_cur));
            bool hit = (lzdPrio == lzdMerge);
            in_ready[i] = !in[i].valid || hit;
            if (hit) {
                out_addr |= in[i].addr;
            }

            // Priority update from registered T0 validVecReg & robIdxVecReg
            uint8_t otherValidNum = 0;
            uint8_t olderThanOtherNum = 0;
            uint8_t indexLowerInvalidNum = 0;
            for (size_t j = 0; j < N; ++j) {
                if (j == i) continue;
                bool vj = validVecReg[j].read();
                if (vj) otherValidNum++;
                if ((robIdxVecReg[i].read() < robIdxVecReg[j].read()) || !vj) {
                    olderThanOtherNum++;
                }
                if (j < i && !vj) {
                    indexLowerInvalidNum++;
                }
            }
            uint8_t next_prio = 0;
            if (validVecReg[i].read() && (otherValidNum > 0)) {
                next_prio = static_cast<uint8_t>((1u << (N - 1)) >> olderThanOtherNum);
            } else {
                uint8_t sh = (otherValidNum > 1)
                    ? static_cast<uint8_t>(otherValidNum + indexLowerInvalidNum)
                    : static_cast<uint8_t>(i);
                next_prio = static_cast<uint8_t>((1u << sh) & ((1u << N) - 1u));
            }
            priorityVecReg[i].write(next_prio);
            validVecReg[i].write(in[i].valid);
            robIdxVecReg[i].write(in[i].robIdx);
        }
    }

    void posedge(bool rst) {
        if constexpr (N > 1) {
            for (size_t i = 0; i < N; ++i) {
                // robIdxVecReg has no reset in RTL
                robIdxVecReg[i].posedge();
                if (rst) {
                    validVecReg[i].reset();
                    priorityVecReg[i].reset();
                } else {
                    validVecReg[i].posedge();
                    priorityVecReg[i].posedge();
                }
            }
        }
    }
};

// ============================================================================
// 3. WBArbiter (RFWBCollideChecker.scala)
// ============================================================================
template <size_t N>
class WBArbiter {
    static_assert(N >= 1 && N <= 4);
private:
    static constexpr uint8_t Threshold = 7;
    std::array<Reg<uint8_t>, N> cancelCounter{};
    std::array<Reg<bool>, N> isFull{};
    Reg<bool> hasFull{false};

public:
    std::array<bool, N> in_valid{};
    std::array<bool, N> in_ready{};
    bool out_valid = false;

    WBArbiter() {
        for (size_t i = 0; i < N; ++i) {
            cancelCounter[i] = Reg<uint8_t>(0);
            isFull[i] = Reg<bool>(false);
        }
    }

    void asyncReset() {
        if constexpr (N > 1) {
            for (size_t i = 0; i < N; ++i) {
                cancelCounter[i].reset();
                isFull[i].reset();
            }
            hasFull.reset();
        }
    }

    void evalComb() {
        if constexpr (N == 1) {
            in_ready[0] = true;
            out_valid = in_valid[0];
            return;
        }
        bool hasFullReq = false;
        for (size_t i = 0; i < N; ++i) {
            if (in_valid[i] && isFull[i].read()) {
                hasFullReq = true;
            }
        }
        bool allowAll = !hasFull.read() || !hasFullReq;
        std::array<bool, N> finalValid{};
        for (size_t i = 0; i < N; ++i) {
            finalValid[i] = in_valid[i] && (allowAll || isFull[i].read());
        }

        bool prevAny = false;
        out_valid = false;
        for (size_t i = 0; i < N; ++i) {
            bool grant = !prevAny;
            in_ready[i] = (grant && finalValid[i]) || !in_valid[i];
            if (finalValid[i]) {
                prevAny = true;
                out_valid = true;
            }
        }

        bool anyFullNext = false;
        for (size_t i = 0; i < N; ++i) {
            uint8_t cnt = cancelCounter[i].read() & 0x7u;
            uint8_t cntNext = cnt;
            if (in_valid[i] && !in_ready[i]) {
                cntNext = (cnt >= 6u) ? 7u : static_cast<uint8_t>(cnt + 2u);
            } else if (in_valid[i] && in_ready[i]) {
                cntNext = (cnt == 0u) ? 0u : static_cast<uint8_t>(cnt - 1u);
            }
            bool fullNext = (cnt == 7u) || (cnt == 6u);
            if (fullNext) anyFullNext = true;
            cancelCounter[i].write(cntNext);
            isFull[i].write(fullNext);
        }
        hasFull.write(anyFullNext);
    }

    void posedge(bool rst) {
        if constexpr (N > 1) {
            if (rst) {
                asyncReset();
            } else {
                for (size_t i = 0; i < N; ++i) {
                    cancelCounter[i].posedge();
                    isFull[i].posedge();
                }
                hasFull.posedge();
            }
        }
    }
};

// ============================================================================
// 4. WbFuBusyTable (WbFuBusyTable.scala)
// ============================================================================
class WbFuBusyTable : public XSModule {
public:
    static constexpr size_t NumIntWbPorts = 9;
    static constexpr size_t NumFpWbPorts  = 8;

private:
    bool in_reset = true;
    std::array<Reg<uint8_t>, NumIntWbPorts> intConflictRegs{};
    std::array<Reg<uint8_t>, NumFpWbPorts> fpConflictRegs{};

public:
    std::array<uint32_t, NumIntWbPorts> intBusyInA{};
    std::array<uint32_t, NumIntWbPorts> intBusyInB{};
    std::array<uint32_t, NumIntWbPorts> intDeqRespA{};
    std::array<uint32_t, NumIntWbPorts> intDeqRespB{};
    std::array<uint32_t, NumIntWbPorts> intBusyOut{};
    std::array<bool, NumIntWbPorts> intConflictOut{};

    std::array<uint32_t, NumFpWbPorts> fpBusyInA{};
    std::array<uint32_t, NumFpWbPorts> fpBusyInB{};
    std::array<uint32_t, NumFpWbPorts> fpDeqRespA{};
    std::array<uint32_t, NumFpWbPorts> fpDeqRespB{};
    std::array<uint32_t, NumFpWbPorts> fpBusyOut{};
    std::array<bool, NumFpWbPorts> fpConflictOut{};

    WbFuBusyTable() { reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            for (auto& r : intConflictRegs) r.reset();
            for (auto& r : fpConflictRegs) r.reset();
        }
        evalComb();
    }

    void evalComb() override {
        for (size_t p = 0; p < NumIntWbPorts; ++p) {
            intBusyOut[p] = intBusyInA[p] | intBusyInB[p];
            bool conf = (intDeqRespA[p] & intDeqRespB[p]) != 0;
            intConflictRegs[p].write(conf ? 1u : 0u);
            intConflictOut[p] = intConflictRegs[p].read() != 0;
        }
        for (size_t p = 0; p < NumFpWbPorts; ++p) {
            fpBusyOut[p] = fpBusyInA[p] | fpBusyInB[p];
            bool conf = (fpDeqRespA[p] & fpDeqRespB[p]) != 0;
            fpConflictRegs[p].write(conf ? 1u : 0u);
            fpConflictOut[p] = fpConflictRegs[p].read() != 0;
        }
    }

    void posedge() override {
        for (auto& r : intConflictRegs) r.posedge();
        for (auto& r : fpConflictRegs) r.posedge();
    }
};

// ============================================================================
// 5. DataPath (DataPath.scala - 1:1 with VDataPath)
// Covers all 16 Int/Mem Exu channels (13 IQs) + 4 FpIQ channels + RegCache + IntPregFile
// ============================================================================
class DataPath : public XSModule {
public:
    // Flat channel indices for the 16 Int/Mem Exu issue ports in DefaultConfig:
    //  0: IQ0_0 (ALU0)   1: IQ0_1 (BJU0)
    //  2: IQ1_0 (ALU1)   3: IQ1_1 (BJU1)
    //  4: IQ2_0 (ALU2)   5: IQ2_1 (BJU2)
    //  6: IQ3_0 (ALU3)   7: IQ4_0 (ALU4)   8: IQ5_0 (ALU5)
    //  9: IQ6_0 (LDU0)  10: IQ7_0 (LDU1)  11: IQ8_0 (LDU2)
    // 12: IQ9_0 (STA0)  13: IQ10_0(STA1)
    // 14: IQ11_0(STD0)  15: IQ12_0(STD1)
    static constexpr size_t NumIntExuCh = 16;
    static constexpr size_t NumFpIQCh   = 4;
    static constexpr size_t NumNoLoad   = 21; // 24 Exus minus 3 LDUs

    struct IntIQIssueIn {
        bool valid = false;
        std::array<uint8_t, 2> rcIdx{0, 0};
        uint64_t fuType = 0; // 36-bit OH
        RobPtr robIdx{};
        bool isFirstIssue = false;
        std::array<std::array<bool, 4>, 2> rfBankRen{};
        bool fpRen0 = false;
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        bool vlWen = false;
        uint8_t pdest = 0;
        uint8_t pdestVl = 0;
        bool flushPipe = false;
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        std::array<uint8_t, 2> dataSources{0, 0};
        std::array<uint8_t, 2> exuSources{0, 0};
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    struct IntIQOg1PayloadIn {
        std::array<uint8_t, 2> psrc{0, 0};
        uint16_t fuOpType = 0; // 9-bit
        uint32_t imm = 0;      // 32b / 20b / 12b depending on channel
        uint8_t selImm = 0;    // 4-bit
        bool isRVC = false;
        bool fixedTaken = false;
        bool predTaken = false;
        uint8_t rasAction = 0; // 2-bit
        bool fpu_wflags = false;
        uint8_t fpu_fmt = 0;   // 2-bit
        uint8_t fpu_rm = 0;    // 3-bit
        bool storeSetHit = false;
        RobPtr waitForRobIdx{};
        bool loadWaitBit = false;
        bool loadWaitStrict = false;
        uint8_t ssid = 0;      // 6-bit
        LqPtr lqIdx{};
        bool sqIdx_first_flag = false;
        bool sqIdx_second_flag = false;
        uint8_t sqIdx_value = 0; // 6-bit
    };

    struct FpIQIssueIn {
        bool valid = false;
        uint64_t fuType = 0;
        RobPtr robIdx{};
        std::array<bool, 3> fpRen{false, false, false};
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        std::array<uint8_t, 3> dataSources{0, 0, 0};
        std::array<uint8_t, 3> exuSources{0, 0, 0};
        std::array<uint8_t, 3> psrc{0, 0, 0};
    };

    struct OGRespOut {
        bool og0_failed = false;
        uint64_t og0_fuType = 0;
        bool og1_failed = false;
        bool og1_finalSuccess = false;
        uint64_t og1_fuType = 0;
    };

    struct IntExuOut {
        bool valid = false;
        bool ready = true; // driven by consumer
        uint64_t fuType = 0;
        RobPtr robIdx{};
        bool isFirstIssue = false;
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        bool vlWen = false;
        uint8_t pdest = 0;
        uint8_t pdestVl = 0;
        bool flushPipe = false;
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        std::array<uint8_t, 2> dataSources{0, 0};
        std::array<uint8_t, 2> exuSources{0, 0};
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
        uint16_t fuOpType = 0;
        uint32_t imm = 0;
        uint8_t selImm = 0;
        bool isRVC = false;
        bool fixedTaken = false;
        bool predTaken = false;
        uint8_t rasAction = 0;
        bool fpu_wflags = false;
        uint8_t fpu_fmt = 0;
        uint8_t fpu_rm = 0;
        bool storeSetHit = false;
        RobPtr waitForRobIdx{};
        bool loadWaitBit = false;
        bool loadWaitStrict = false;
        uint8_t ssid = 0;
        LqPtr lqIdx{};
        bool sqIdx_first_flag = false;
        bool sqIdx_second_flag = false;
        uint8_t sqIdx_value = 0;
        std::array<uint64_t, 2> src{0, 0};
        uint64_t pc = 0;           // 50-bit
        uint64_t predTarget = 0;   // 50-bit
        uint64_t imm64 = 0;        // 64-bit extracted/offset-adjusted imm from BypassNetwork
        uint8_t nextPcOffset = 0;  // (ftqOffset << 1) + 2 from BypassNetwork
    };

    struct IntWbIn {
        bool wen = false;
        uint8_t pdest = 0;
        uint64_t data = 0;
    };

    struct BypassRCWriteIn {
        bool wen = false;
        uint64_t data = 0;
        uint8_t tag = 0;
    };

    struct PcTargetMemIO {
        std::array<bool, 6> fromDataPathValid{};
        std::array<uint8_t, 6> fromDataPathFtqPtr{};
        std::array<FtqPtr, 6> fromDataPathFtqPtrFull{};
        std::array<uint8_t, 6> fromDataPathFtqOffset{};
        std::array<uint64_t, 3> toDataPathTargetPC{};
        std::array<uint64_t, 6> toDataPathPC{};
    };

    struct TopDownOut {
        bool uopsIssued = false;
        uint8_t uopsIssuedCnt = 0;
        bool noStoreIssued = true;
    };

private:
    bool in_reset = true;

    // Internal hardware submodules
    IntPregFile intRegFile{};
    RegCache regCache{};

    // IntRFBankReadArbiter: 12 ports x 4 banks
    // Ports 0,1,2,3,5,6,8 have 2 contenders; ports 7,9,11 have 3 contenders; ports 4,10 have 1 contender
    std::array<OldestArbiter<2>, 4> rdArb_p0{}, rdArb_p1{}, rdArb_p2{}, rdArb_p3{};
    OldestArbiter<1> rdArb_p4_b0{}, rdArb_p4_b1{}, rdArb_p4_b2{}, rdArb_p4_b3{};
    std::array<OldestArbiter<2>, 4> rdArb_p5{}, rdArb_p6{}, rdArb_p8{};
    std::array<OldestArbiter<3>, 4> rdArb_p7{}, rdArb_p9{}, rdArb_p11{};
    OldestArbiter<1> rdArb_p10_b0{}, rdArb_p10_b1{}, rdArb_p10_b2{}, rdArb_p10_b3{};

    // WBCollideCheckers with >1 contenders in IntRegion DataPath
    WBArbiter<2> intWbArb_p3{}; // ALU3(0) vs FEX0(1)
    WBArbiter<2> intWbArb_p4{}; // ALU4(0) vs VFEX0(1, tied 0)
    WBArbiter<2> fpWbArb_p0{};  // FEX0(0) vs ALU2(1)
    WBArbiter<2> fpWbArb_p6{};  // LDU2(0) vs VFEX0(1, tied 0)
    WBArbiter<2> v0WbArb_p2{};  // ALU2(0) vs VLSU0(1, tied 0)
    WBArbiter<2> v0WbArb_p3{};  // FEX0(0) vs VLSU1(1, tied 0)

    // Writeback input pipeline regs -> IntRegFile
    std::array<Reg<bool>, 9> intRfWenRegs{};
    std::array<RegEnable<uint8_t>, 9> intRfWaddrRegs{};
    std::array<RegEnable<uint64_t>, 9> intRfWdataRegs{};

    // S0 -> S1 pipeline registers (plain Reg in RTL, no reset)
    struct S1LatchedData {
        uint64_t fuType = 0;
        RobPtr robIdx{};
        bool isFirstIssue = false;
        std::array<bool, 2> rfRen{false, false};
        bool fpRen0 = false;
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        bool vlWen = false;
        uint8_t pdest = 0;
        uint8_t pdestVl = 0;
        bool flushPipe = false;
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        std::array<uint8_t, 2> dataSources{0, 0};
        std::array<uint8_t, 2> exuSources{0, 0};
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
        IntIQOg1PayloadIn og1{};
    };
    std::array<Reg<bool>, NumIntExuCh> s1_toExuValid{};
    std::array<Reg<S1LatchedData>, NumIntExuCh> s1_toExuData{};
    std::array<std::array<Reg<uint8_t>, 2>, NumIntExuCh> s1_intRfBankRaddr{}; // 4-bit bank mask

    // Speculative 0-lat og0_cancel_delay (plain Reg, 21 entries)
    std::array<Reg<bool>, NumNoLoad> og0_cancel_delay{};

    // RegNextWithEnable(io.flush): valid is RegInit(false) (async reset), bits is RegEnable (no reset)
    Reg<bool> flushRegValid{false};
    RegEnable<RedirectBundle> flushRegBits{};

    // Uncertain latency back-to-back bubble prevention for ALU0 (ch 0) & ALU1 (ch 2)
    Reg<bool> lastUncertainFire_0{false};
    Reg<bool> lastUncertainFire_2{false};

    // Top-Down fire delay registers (plain Reg in RTL)
    std::array<Reg<bool>, 20> iqsFireDelay{};

public:
    // Top-level IO Bundle matching VDataPath
    uint8_t io_hartId = 0;
    Valid<RedirectBundle> io_flush{};

    std::array<IntIQIssueIn, NumIntExuCh> io_fromIntIQ{};
    std::array<bool, NumIntExuCh> io_fromIntIQ_ready{};
    std::array<IntIQOg1PayloadIn, NumIntExuCh> io_fromIntIQDeqOg1Payload{};

    std::array<FpIQIssueIn, NumFpIQCh> io_fromFpIQ{};
    std::array<bool, NumFpIQCh> io_fromFpIQ_ready{}; // internal in DataPath.sv

    uint64_t io_fpRfRdataIn_12 = 0;
    uint64_t io_fpRfRdataIn_13 = 0;

    std::array<LoadCancelBundle, 3> io_ldCancel{};
    std::array<OGRespOut, NumIntExuCh> io_toIntIQ{};
    std::array<bool, 24> io_og0Cancel{};
    std::array<bool, 24> io_og1Cancel{};

    std::array<IntExuOut, NumIntExuCh> io_toIntExu{};
    std::array<IntWbIn, 9> io_fromIntWb{};
    PcTargetMemIO io_fromPcTargetMem{};
    std::array<BypassRCWriteIn, 9> io_fromBypassNetwork{};
    std::array<std::array<uint64_t, 2>, NumIntExuCh> io_toBypassNetworkRCData{};
    std::array<uint8_t, 9> io_toWakeupQueueRCIdx{};
    TopDownOut io_uopTopDown{};

    DataPath();
    ~DataPath() override = default;

    void reset(bool rst) override;
    void evalComb() override;
    void posedge() override;

    [[nodiscard]] IntPregFile& getIntPregFile() noexcept { return intRegFile; }
    [[nodiscard]] const IntPregFile& getIntPregFile() const noexcept { return intRegFile; }
    [[nodiscard]] RegCache& getRegCache() noexcept { return regCache; }
    [[nodiscard]] std::array<uint8_t, 3> getS1LoadDependency(size_t ch) const noexcept {
        return (ch < NumIntExuCh) ? s1_toExuData[ch].read().loadDependency : std::array<uint8_t, 3>{0, 0, 0};
    }
    [[nodiscard]] const RegCache& getRegCache() const noexcept { return regCache; }

    // DataPath_1.sv:2253-2270: FpRegion DataPath RFWBCollideCheckers for FEX0 (fp 0)
    bool evalFp0WbNotBlock(bool alu2FpWenValid, bool alu3RfWenValid,
                           bool fex0RfWenValid, bool fex0FpWenValid, bool fex0V0WenValid) {
        intWbArb_p3.in_valid[0] = alu3RfWenValid;
        intWbArb_p3.in_valid[1] = fex0RfWenValid;
        intWbArb_p3.evalComb();

        fpWbArb_p0.in_valid[0] = fex0FpWenValid;
        fpWbArb_p0.in_valid[1] = alu2FpWenValid;
        fpWbArb_p0.evalComb();

        v0WbArb_p3.in_valid[0] = fex0V0WenValid;
        v0WbArb_p3.in_valid[1] = false;
        v0WbArb_p3.evalComb();

        return intWbArb_p3.in_ready[1] && fpWbArb_p0.in_ready[0] && v0WbArb_p3.in_ready[0];
    }
};

// ============================================================================
// 6. BypassNetwork (BypassNetwork.scala)
// Resolves S1 (OG1) source operands across Forward / Bypass / RegCache / RegFile / Imm / Zero
// and feeds RegCache write ports
// ============================================================================
class BypassNetwork : public XSModule {
public:
    static constexpr size_t NumIntExuCh = DataPath::NumIntExuCh; // 16
    static constexpr size_t NumBypassSources = 9; // ALU0..5 (0..5) + LDU0..2 (6..8)

    struct ExuBypassIn {
        bool valid = false;
        bool intWen = false;
        uint8_t pdest = 0;
        uint64_t data = 0;
    };

private:
    bool in_reset = true;
    // 1:1 BypassNetwork.scala:103-117, 301-326 registered bypass data & RegCache write ports
    std::array<RegEnable<uint64_t>, NumBypassSources> bypassDataRegs{};
    std::array<RegEnable<uint64_t>, 4> fpBypassDataRegs{};
    std::array<Reg<bool>, NumBypassSources> bypassIntWenRegs{};
    std::array<RegEnable<uint8_t>, NumBypassSources> bypassTagRegs{};

public:
    std::array<DataPath::IntExuOut, NumIntExuCh> fromDataPath{};
    std::array<std::array<uint64_t, 2>, NumIntExuCh> fromDataPathRCData{};
    std::array<ExuBypassIn, NumBypassSources> fromExus{};
    std::array<ExuBypassIn, 4> fromFpExus{};

    std::array<DataPath::IntExuOut, NumIntExuCh> toExus{};
    std::array<DataPath::BypassRCWriteIn, NumBypassSources> toDataPathRCWrite{};

    BypassNetwork() { reset(true); }

    void reset(bool rst) override;
    void evalComb() override;
    void posedge() override;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_BACKEND_DATAPATH_HH__
