// 1:1 Cycle-Exact Chisel-to-C++ RegCache & RegCacheTagTable
// Mirrors rtl/src/main/scala/xiangshan/backend/regcache/{RegCache,RegCacheDataModule,RegCacheAgeTimer,AgeDetector,RegCacheTagModule,RegCacheTagTable}.scala
#ifndef __CPU_KMHV3_BACKEND_REG_CACHE_HH__
#define __CPU_KMHV3_BACKEND_REG_CACHE_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

// Mirrors DataSource.scala
struct DataSourceEnc {
    static constexpr uint8_t Zero     = 0b0000;
    static constexpr uint8_t Forward  = 0b0001;
    static constexpr uint8_t Bypass   = 0b0010;
    static constexpr uint8_t Bypass2  = 0b0011;
    static constexpr uint8_t Imm      = 0b0100;
    static constexpr uint8_t V0       = 0b0101;
    static constexpr uint8_t RegCache = 0b0110;
    static constexpr uint8_t Reg      = 0b1000;

    static constexpr bool readReg(uint8_t v) noexcept { return (v & 0x8u) != 0; }
    static constexpr bool readRegOH(uint8_t v) noexcept { return (v & 0xFu) == Reg; }
    static constexpr bool readRegCache(uint8_t v) noexcept { return (v & 0xFu) == RegCache; }
    static constexpr bool readV0(uint8_t v) noexcept { return (v & 0xFu) == V0; }
    static constexpr bool readZero(uint8_t v) noexcept { return (v & 0xFu) == Zero; }
    static constexpr bool readForward(uint8_t v) noexcept { return (v & 0xFu) == Forward; }
    static constexpr bool readBypass(uint8_t v) noexcept { return (v & 0xFu) == Bypass; }
    static constexpr bool readBypass2(uint8_t v) noexcept { return (v & 0xFu) == Bypass2; }
    static constexpr bool readImm(uint8_t v) noexcept { return (v & 0xFu) == Imm; }
};

// Mirrors FuType.scala one-hot bit positions (36-bit vector)
struct BackendFuTypeOH {
    static constexpr uint8_t Jmp      = 0;
    static constexpr uint8_t Brh      = 1;
    static constexpr uint8_t I2f      = 2;
    static constexpr uint8_t I2v      = 3;
    static constexpr uint8_t F2v      = 4;
    static constexpr uint8_t Csr      = 5;
    static constexpr uint8_t Alu      = 6;
    static constexpr uint8_t Mul      = 7;
    static constexpr uint8_t Div      = 8;
    static constexpr uint8_t Fence    = 9;
    static constexpr uint8_t Bku      = 10;
    static constexpr uint8_t Falu     = 11;
    static constexpr uint8_t Fmac     = 12;
    static constexpr uint8_t Fcvt     = 13;
    static constexpr uint8_t FDivSqrt = 14;
    static constexpr uint8_t Fcmp     = 15;
    static constexpr uint8_t Ldu      = 16;
    static constexpr uint8_t Stu      = 17;
    static constexpr uint8_t Mou      = 18;
    static constexpr uint8_t Vipu     = 19;
    static constexpr uint8_t VialuF   = 20;
    static constexpr uint8_t Vppu     = 21;
    static constexpr uint8_t Vimac    = 22;
    static constexpr uint8_t Vidiv    = 23;
    static constexpr uint8_t Vfalu    = 24;
    static constexpr uint8_t Vmove    = 25;
    static constexpr uint8_t Vfma     = 26;
    static constexpr uint8_t Vfdiv    = 27;
    static constexpr uint8_t Vfcvt    = 28;
    static constexpr uint8_t Vsetiwi  = 29;
    static constexpr uint8_t Vsetiwf  = 30;
    static constexpr uint8_t Vsetfwf  = 31;
    static constexpr uint8_t Vldu     = 32;
    static constexpr uint8_t Vstu     = 33;
    static constexpr uint8_t Vsegldu  = 34;
    static constexpr uint8_t Vsegstu  = 35;

    static constexpr uint64_t mask(uint8_t id) noexcept { return 1ULL << id; }

    // Mirrors FuType.is0latency in DataPath.sv: bits {0, 1, 6, 17, 18, 29, 30, 31}
    static constexpr uint64_t ZeroLatMask =
        (1ULL << Jmp) | (1ULL << Brh) | (1ULL << Alu) | (1ULL << Stu) | (1ULL << Mou) |
        (1ULL << Vsetiwi) | (1ULL << Vsetiwf) | (1ULL << Vsetfwf);

    // Mirrors FuType.isUncertain: bits {5, 8, 14, 23, 27}
    static constexpr uint64_t UncertainMask =
        (1ULL << Csr) | (1ULL << Div) | (1ULL << FDivSqrt) | (1ULL << Vidiv) | (1ULL << Vfdiv);

    static constexpr bool is0latency(uint64_t ft) noexcept { return (ft & ZeroLatMask) != 0; }
    static constexpr bool isUncertain(uint64_t ft) noexcept { return (ft & UncertainMask) != 0; }

    static constexpr uint64_t fromCommonFuType(FuType ft) noexcept {
        switch (ft) {
        case FuType::ALU:   return mask(Alu);
        case FuType::BJU:   return mask(Brh);
        case FuType::MUL:   return mask(Mul);
        case FuType::DIV:   return mask(Div);
        case FuType::BKU:   return mask(Bku);
        case FuType::CSR:   return mask(Csr);
        case FuType::FENCE: return mask(Fence);
        case FuType::LDU:   return mask(Ldu);
        case FuType::STA:   return mask(Stu);
        case FuType::STD:   return mask(Stu);
        case FuType::MOU:   return mask(Mou);
        case FuType::FALU:  return mask(Falu);
        case FuType::FMAC:  return mask(Fmac);
        case FuType::FDIV:  return mask(FDivSqrt);
        case FuType::I2F:   return mask(I2f);
        case FuType::F2I:   return mask(Fcvt);
        case FuType::VALU:  return mask(VialuF);
        case FuType::VSET:  return mask(Vsetiwi);
        case FuType::VLD:   return mask(Vldu);
        case FuType::VST:   return mask(Vstu);
        default:            return mask(Alu);
        }
    }
};

// Exact 1:1 Chisel RobPtr.needFlush (Bundles.scala):
// flushItself = (level == Flush) && (ptr == redirect.robIdx); needFlush = flushItself || (ptr > redirect.robIdx)
inline bool robNeedFlush(const RobPtr& ptr, const RedirectBundle& r) noexcept {
    bool flushItself = (r.level == RedirectLevel::Flush) && (ptr == r.robIdx);
    return flushItself || (ptr > r.robIdx);
}

struct LoadCancelBundle {
    bool ld1Cancel = false;
    bool ld2Cancel = false;
};

inline bool loadShouldCancel(const std::array<uint8_t, 3>& deps,
                             const std::array<LoadCancelBundle, 3>& ldCancel) noexcept {
    for (size_t i = 0; i < 3; ++i) {
        if ((ldCancel[i].ld1Cancel && (deps[i] & 0x1u)) ||
            (ldCancel[i].ld2Cancel && (deps[i] & 0x2u))) {
            return true;
        }
    }
    return false;
}

// ============================================================================
// RegCacheDataModule (RegCacheDataModule.scala)
// ============================================================================
template <size_t NumEntries, size_t NumReadPorts, size_t NumWritePorts>
class RegCacheDataModule {
public:
    struct ReadPort {
        bool ren = false;
        uint8_t addr = 0;
        uint64_t data = 0;
    };
    struct WritePort {
        bool wen = false;
        uint8_t addr = 0;
        uint64_t data = 0;
        uint8_t tag = 0;
    };

private:
    std::array<Reg<bool>, NumEntries> v_regs{};
    std::array<Reg<uint64_t>, NumEntries> mem_regs{};
    std::array<Reg<uint8_t>, NumEntries> tag_regs{};

public:
    std::array<ReadPort, NumReadPorts> readPorts{};
    std::array<WritePort, NumWritePorts> writePorts{};
    std::array<bool, NumEntries> validInfo{};

    RegCacheDataModule() {
        for (size_t i = 0; i < NumEntries; ++i) {
            v_regs[i] = Reg<bool>(false);
            mem_regs[i] = Reg<uint64_t>(0);
            tag_regs[i] = Reg<uint8_t>(0);
        }
    }

    // Async reset clears valid bits (v_regs is RegInit(false)); mem_regs is plain Reg
    void asyncReset() {
        for (auto& v : v_regs) {
            v.reset();
        }
    }

    void evalComb() {
        for (size_t i = 0; i < NumEntries; ++i) {
            validInfo[i] = v_regs[i].read();
        }
        for (size_t r = 0; r < NumReadPorts; ++r) {
            uint8_t a = readPorts[r].addr;
            readPorts[r].data = (a < NumEntries) ? mem_regs[a].read() : 0ULL;
        }
        for (size_t i = 0; i < NumEntries; ++i) {
            bool any_wen = false;
            uint64_t wdata_mux = 0;
            uint8_t wtag_mux = 0;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (writePorts[w].wen && writePorts[w].addr == i) {
                    any_wen = true;
                    wdata_mux |= writePorts[w].data;
                    wtag_mux |= writePorts[w].tag;
                }
            }
            if (any_wen) {
                v_regs[i].write(true);
                mem_regs[i].write(wdata_mux);
                tag_regs[i].write(wtag_mux);
            } else {
                v_regs[i].write(v_regs[i].read());
                mem_regs[i].write(mem_regs[i].read());
                tag_regs[i].write(tag_regs[i].read());
            }
        }
    }

    void posedge(bool rst) {
        for (size_t i = 0; i < NumEntries; ++i) {
            mem_regs[i].posedge();
            tag_regs[i].posedge();
            if (rst) {
                v_regs[i].reset();
            } else {
                v_regs[i].posedge();
            }
        }
    }

    [[nodiscard]] bool isEntryValid(size_t idx) const noexcept {
        return idx < NumEntries ? v_regs[idx].read() : false;
    }
    [[nodiscard]] uint64_t directRead(size_t idx) const noexcept {
        return idx < NumEntries ? mem_regs[idx].read() : 0ULL;
    }
};

// ============================================================================
// RegCacheAgeTimer (RegCacheAgeTimer.scala)
// ============================================================================
template <size_t NumEntries, size_t NumReadPorts, size_t NumWritePorts>
class RegCacheAgeTimer {
    static_assert(NumEntries % 4 == 0, "NumEntries must be a multiple of 4");
    static constexpr size_t Quarter = NumEntries / 4;

public:
    struct ReadPort {
        bool ren = false;
        uint8_t addr = 0;
    };
    struct WritePort {
        bool wen = false;
        uint8_t addr = 0;
    };

private:
    std::array<Reg<uint8_t>, NumEntries> ageTimer{};
    std::array<Reg<uint8_t>, 4> ageTimerExtra{};
    std::array<uint8_t, NumEntries> ageTimerNext{};

public:
    std::array<ReadPort, NumReadPorts> readPorts{};
    std::array<WritePort, NumWritePorts> writePorts{};
    std::array<bool, NumEntries> validInfo{};
    std::array<std::array<bool, NumEntries>, NumEntries> ageInfo{};

    RegCacheAgeTimer() {
        for (size_t i = 0; i < NumEntries; ++i) {
            ageTimer[i] = Reg<uint8_t>(static_cast<uint8_t>((i / Quarter) & 0x3u));
        }
        for (size_t i = 0; i < 4; ++i) {
            ageTimerExtra[i] = Reg<uint8_t>(static_cast<uint8_t>(i & 0x3u));
        }
    }

    void asyncReset() {
        for (auto& r : ageTimer) r.reset();
        for (auto& r : ageTimerExtra) r.reset();
    }

    void evalComb() {
        for (size_t i = 0; i < 4; ++i) {
            ageTimerExtra[i].write(static_cast<uint8_t>((ageTimerExtra[i].read() + 1u) & 0x3u));
        }
        for (size_t i = 0; i < NumEntries; ++i) {
            bool hasRead = false;
            for (size_t r = 0; r < NumReadPorts; ++r) {
                if (readPorts[r].ren && readPorts[r].addr == i) {
                    hasRead = true;
                    break;
                }
            }
            bool hasWrite = false;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (writePorts[w].wen && writePorts[w].addr == i) {
                    hasWrite = true;
                    break;
                }
            }
            uint8_t cur = ageTimer[i].read() & 0x3u;
            uint8_t nxt = 0;
            if (hasWrite) {
                nxt = 0;
            } else if (hasRead) {
                nxt = cur;
            } else if (cur == 3u && validInfo[i]) {
                nxt = 3u;
            } else {
                nxt = static_cast<uint8_t>((cur + 1u) & 0x3u);
            }
            ageTimerNext[i] = nxt;
            ageTimer[i].write(nxt);
        }

        for (size_t row = 0; row < NumEntries; ++row) {
            ageInfo[row][row] = true;
            for (size_t col = row + 1; col < NumEntries; ++col) {
                bool res = false;
                if (validInfo[row] && !validInfo[col]) {
                    res = false;
                } else if (!validInfo[row] && validInfo[col]) {
                    res = true;
                } else {
                    uint8_t lhs = static_cast<uint8_t>((ageTimerNext[row] << 2) |
                                                       (ageTimerExtra[row / Quarter].read() & 0x3u));
                    uint8_t rhs = static_cast<uint8_t>((ageTimerNext[col] << 2) |
                                                       (ageTimerExtra[col / Quarter].read() & 0x3u));
                    res = (lhs >= rhs);
                }
                ageInfo[row][col] = res;
                ageInfo[col][row] = !res;
            }
        }
    }

    void posedge(bool rst) {
        if (rst) {
            asyncReset();
        } else {
            for (auto& r : ageTimer) r.posedge();
            for (auto& r : ageTimerExtra) r.posedge();
        }
    }
};

// ============================================================================
// RegCacheAgeDetector (regcache/AgeDetector.scala)
// ============================================================================
template <size_t NumEntries, size_t NumReplace>
class RegCacheAgeDetector {
private:
    std::array<std::array<Reg<bool>, NumEntries>, NumEntries> age{};

    [[nodiscard]] bool getAge(size_t row, size_t col) const noexcept {
        if (row < col) return age[row][col].read();
        if (row == col) return true;
        return !age[col][row].read();
    }

public:
    std::array<uint8_t, NumReplace> out{};

    RegCacheAgeDetector() {
        for (size_t i = 0; i < NumEntries; ++i) {
            for (size_t j = 0; j < NumEntries; ++j) {
                age[i][j] = Reg<bool>(true);
            }
        }
    }

    void asyncReset() {
        for (size_t i = 0; i < NumEntries; ++i) {
            for (size_t j = 0; j < NumEntries; ++j) {
                age[i][j].reset();
            }
        }
    }

    void evalComb(const std::array<std::array<bool, NumEntries>, NumEntries>& ageInfo) {
        for (size_t i = 0; i < NumEntries; ++i) {
            for (size_t j = i + 1; j < NumEntries; ++j) {
                age[i][j].write(ageInfo[i][j]);
            }
        }
        std::array<uint8_t, NumEntries> rowOnesSum{};
        for (size_t i = 0; i < NumEntries; ++i) {
            uint8_t sum = 0;
            for (size_t j = 0; j < NumEntries; ++j) {
                if (getAge(i, j)) sum++;
            }
            rowOnesSum[i] = sum;
        }
        for (size_t idx = 0; idx < NumReplace; ++idx) {
            uint8_t target = static_cast<uint8_t>(NumEntries - idx);
            uint8_t chosen = static_cast<uint8_t>(NumEntries - 1);
            for (size_t e = 0; e < NumEntries; ++e) {
                if (rowOnesSum[e] == target) {
                    chosen = static_cast<uint8_t>(e);
                    break;
                }
            }
            out[idx] = chosen;
        }
    }

    void posedge(bool rst) {
        if (rst) {
            asyncReset();
        } else {
            for (size_t i = 0; i < NumEntries; ++i) {
                for (size_t j = i + 1; j < NumEntries; ++j) {
                    age[i][j].posedge();
                }
            }
        }
    }
};

// ============================================================================
// RegCache (RegCache.scala)
// DefaultConfig: IntRegCache(24 entries, 25R, 6W) + MemRegCache(12 entries, 25R, 3W)
// RegCacheIdxWidth = 6 (MSB=0 -> IntRegCache[4:0], MSB=1 -> MemRegCache[4:0])
// ============================================================================
class RegCache : public XSModule {
public:
    static constexpr size_t IntRCSize      = DefaultConfigParams::IntRegCacheSize; // 24
    static constexpr size_t MemRCSize      = DefaultConfigParams::MemRegCacheSize; // 12
    static constexpr size_t NumReadPorts   = 25; // 18 IntExu + 7 MemExu
    static constexpr size_t IntWritePorts  = 6;  // ALU0..5
    static constexpr size_t MemWritePorts  = 3;  // LDU0..2
    static constexpr size_t NumWritePorts  = IntWritePorts + MemWritePorts; // 9
    static constexpr size_t RCIdxWidth     = 6;

    struct ReadReq {
        bool ren = false;
        uint8_t addr = 0; // 6-bit
    };
    struct WriteReq {
        bool wen = false;
        uint64_t data = 0;
        uint8_t tag = 0;
    };

private:
    bool in_reset = true;

    RegCacheDataModule<IntRCSize, NumReadPorts, IntWritePorts> intDataMod{};
    RegCacheDataModule<MemRCSize, NumReadPorts, MemWritePorts> memDataMod{};
    RegCacheAgeTimer<IntRCSize, NumReadPorts, IntWritePorts> intAgeTimer{};
    RegCacheAgeTimer<MemRCSize, NumReadPorts, MemWritePorts> memAgeTimer{};
    RegCacheAgeDetector<IntRCSize, IntWritePorts> intAgeDet{};
    RegCacheAgeDetector<MemRCSize, MemWritePorts> memAgeDet{};

    // Input read stage registers (RegEnable(r_in.addr, r_in.ren) & GatedValidRegNext)
    std::array<RegEnable<uint8_t>, NumReadPorts> inAddrRegs{};
    std::array<Reg<bool>, NumReadPorts> intRenRegs{};
    std::array<Reg<bool>, NumReadPorts> memRenRegs{};

    // RegNextN(io.toWakeupQueueRCIdx, 3) -> plain Reg without reset
    DelayN<std::array<uint8_t, NumWritePorts>, 3> delayToWakeupQueueRCIdx{};

public:
    std::array<ReadReq, NumReadPorts> readPortsIn{};
    std::array<uint64_t, NumReadPorts> readDataOut{};
    std::array<WriteReq, NumWritePorts> writePortsIn{};
    std::array<uint8_t, NumWritePorts> toWakeupQueueRCIdx{};

    RegCache() {
        for (size_t i = 0; i < NumReadPorts; ++i) {
            inAddrRegs[i] = RegEnable<uint8_t>(0);
            intRenRegs[i] = Reg<bool>(false);
            memRenRegs[i] = Reg<bool>(false);
        }
        reset(true);
    }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            intDataMod.asyncReset();
            memDataMod.asyncReset();
            intAgeTimer.asyncReset();
            memAgeTimer.asyncReset();
            intAgeDet.asyncReset();
            memAgeDet.asyncReset();
            for (size_t i = 0; i < NumReadPorts; ++i) {
                intRenRegs[i].reset();
                memRenRegs[i].reset();
            }
        }
        evalComb();
    }

    void evalComb() override {
        // 1. Replacement RCIdx from AgeDetectors (uses current registered age matrix)
        // Wait: DataMod validInfo is registered v_regs, evaluate validInfo first
        for (size_t i = 0; i < NumReadPorts; ++i) {
            uint8_t latched_addr = inAddrRegs[i].read();
            uint8_t sub_addr = latched_addr & 0x1Fu;
            bool i_ren = intRenRegs[i].read();
            bool m_ren = memRenRegs[i].read();

            intDataMod.readPorts[i].ren = i_ren;
            intDataMod.readPorts[i].addr = sub_addr;
            memDataMod.readPorts[i].ren = m_ren;
            memDataMod.readPorts[i].addr = sub_addr;

            intAgeTimer.readPorts[i].ren = i_ren;
            intAgeTimer.readPorts[i].addr = sub_addr;
            memAgeTimer.readPorts[i].ren = m_ren;
            memAgeTimer.readPorts[i].addr = sub_addr;
        }

        // Current cycle delayed RCIdx (3 cycles ago) drives write addresses
        const auto& delayedRCIdx = delayToWakeupQueueRCIdx.read();
        for (size_t w = 0; w < IntWritePorts; ++w) {
            uint8_t sub_waddr = delayedRCIdx[w] & 0x1Fu;
            intDataMod.writePorts[w].wen  = writePortsIn[w].wen;
            intDataMod.writePorts[w].addr = sub_waddr;
            intDataMod.writePorts[w].data = writePortsIn[w].data;
            intDataMod.writePorts[w].tag  = writePortsIn[w].tag;

            intAgeTimer.writePorts[w].wen  = writePortsIn[w].wen;
            intAgeTimer.writePorts[w].addr = sub_waddr;
        }
        for (size_t w = 0; w < MemWritePorts; ++w) {
            size_t idx = IntWritePorts + w;
            uint8_t sub_waddr = delayedRCIdx[idx] & 0x1Fu;
            memDataMod.writePorts[w].wen  = writePortsIn[idx].wen;
            memDataMod.writePorts[w].addr = sub_waddr;
            memDataMod.writePorts[w].data = writePortsIn[idx].data;
            memDataMod.writePorts[w].tag  = writePortsIn[idx].tag;

            memAgeTimer.writePorts[w].wen  = writePortsIn[idx].wen;
            memAgeTimer.writePorts[w].addr = sub_waddr;
        }

        intDataMod.evalComb();
        memDataMod.evalComb();

        intAgeTimer.validInfo = intDataMod.validInfo;
        memAgeTimer.validInfo = memDataMod.validInfo;
        intAgeTimer.evalComb();
        memAgeTimer.evalComb();

        intAgeDet.evalComb(intAgeTimer.ageInfo);
        memAgeDet.evalComb(memAgeTimer.ageInfo);

        for (size_t w = 0; w < IntWritePorts; ++w) {
            toWakeupQueueRCIdx[w] = intAgeDet.out[w] & 0x1Fu; // Cat(0, repIdx[4:0])
        }
        for (size_t w = 0; w < MemWritePorts; ++w) {
            toWakeupQueueRCIdx[IntWritePorts + w] = static_cast<uint8_t>(0x20u | (memAgeDet.out[w] & 0x1Fu));
        }

        // Shift next toWakeupQueueRCIdx into 3-stage pipeline
        delayToWakeupQueueRCIdx.evalComb(toWakeupQueueRCIdx);

        // Read data mux & latch next read requests
        for (size_t i = 0; i < NumReadPorts; ++i) {
            uint8_t latched_addr = inAddrRegs[i].read();
            bool is_mem = ((latched_addr >> 5) & 0x1u) != 0;
            readDataOut[i] = is_mem ? memDataMod.readPorts[i].data : intDataMod.readPorts[i].data;

            uint8_t req_addr = readPortsIn[i].addr & 0x3Fu;
            bool req_ren = readPortsIn[i].ren;
            inAddrRegs[i].update(req_addr, req_ren);
            bool req_is_mem = ((req_addr >> 5) & 0x1u) != 0;
            intRenRegs[i].write(req_ren && !req_is_mem);
            memRenRegs[i].write(req_ren && req_is_mem);
        }
    }

    void posedge() override {
        intDataMod.posedge(in_reset);
        memDataMod.posedge(in_reset);
        intAgeTimer.posedge(in_reset);
        memAgeTimer.posedge(in_reset);
        intAgeDet.posedge(in_reset);
        memAgeDet.posedge(in_reset);

        for (size_t i = 0; i < NumReadPorts; ++i) {
            inAddrRegs[i].posedge();
            if (in_reset) {
                intRenRegs[i].reset();
                memRenRegs[i].reset();
            } else {
                intRenRegs[i].posedge();
                memRenRegs[i].posedge();
            }
        }
        // RegNextN has no reset in RTL
        delayToWakeupQueueRCIdx.posedge();
    }

    [[nodiscard]] const std::array<uint8_t, NumWritePorts>& getDelayedRCIdx() const noexcept {
        return delayToWakeupQueueRCIdx.read();
    }
    [[nodiscard]] bool isRCIdxValid(uint8_t rcIdx) const noexcept {
        bool is_mem = ((rcIdx >> 5) & 0x1u) != 0;
        uint8_t sub = rcIdx & 0x1Fu;
        return is_mem ? memDataMod.isEntryValid(sub) : intDataMod.isEntryValid(sub);
    }
};

// ============================================================================
// RegCacheTagModule & RegCacheTagTable (RegCacheTagModule.scala / RegCacheTagTable.scala)
// Tracks psrc -> rcIdx mapping in Scheduler for IssueQueue enqueue/wakeup
// ============================================================================
template <size_t NumEntries, size_t NumReadPorts, size_t NumWritePorts>
class RegCacheTagModule {
public:
    struct ReadPort {
        bool ren = false;
        uint8_t tag = 0;
        bool valid = false;
        uint8_t addr = 0;
    };
    struct WritePort {
        bool wen = false;
        uint8_t addr = 0;
        uint8_t tag = 0;
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

private:
    std::array<Reg<bool>, NumEntries> v_regs{};
    std::array<Reg<uint8_t>, NumEntries> tag_regs{};
    std::array<Reg<std::array<uint8_t, 3>>, NumEntries> ldDep_regs{};

public:
    std::array<ReadPort, NumReadPorts> readPorts{};
    std::array<WritePort, NumWritePorts> writePorts{};
    std::array<bool, NumEntries> cancelVec{};

    RegCacheTagModule() {
        for (size_t i = 0; i < NumEntries; ++i) {
            v_regs[i] = Reg<bool>(false);
            tag_regs[i] = Reg<uint8_t>(0);
            ldDep_regs[i] = Reg<std::array<uint8_t, 3>>({0, 0, 0});
        }
    }

    void reset() {
        for (size_t i = 0; i < NumEntries; ++i) {
            v_regs[i].reset();
            tag_regs[i].reset();
            ldDep_regs[i].reset();
        }
    }

    void evalComb() {
        for (size_t r = 0; r < NumReadPorts; ++r) {
            bool hit = false;
            uint8_t hit_addr = 0;
            for (size_t i = 0; i < NumEntries; ++i) {
                if (v_regs[i].read() && tag_regs[i].read() == readPorts[r].tag) {
                    hit = true;
                    hit_addr |= static_cast<uint8_t>(i);
                }
            }
            readPorts[r].valid = readPorts[r].ren ? hit : false;
            readPorts[r].addr  = hit_addr;
        }

        for (size_t i = 0; i < NumEntries; ++i) {
            bool any_wen = false;
            uint8_t wtag = 0;
            std::array<uint8_t, 3> wdep{0, 0, 0};
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (writePorts[w].wen && writePorts[w].addr == i) {
                    any_wen = true;
                    wtag |= writePorts[w].tag;
                    for (size_t k = 0; k < 3; ++k) wdep[k] |= writePorts[w].loadDependency[k];
                }
            }
            const auto& cur_dep = ldDep_regs[i].read();
            bool has_dep = (cur_dep[0] | cur_dep[1] | cur_dep[2]) != 0;
            if (any_wen) {
                v_regs[i].write(true);
                tag_regs[i].write(wtag);
                ldDep_regs[i].write(wdep);
            } else if (cancelVec[i]) {
                v_regs[i].write(false);
                tag_regs[i].write(tag_regs[i].read());
                ldDep_regs[i].write(cur_dep);
            } else if (has_dep) {
                v_regs[i].write(v_regs[i].read());
                tag_regs[i].write(tag_regs[i].read());
                std::array<uint8_t, 3> shifted{
                    static_cast<uint8_t>((cur_dep[0] << 1) & 0x3u),
                    static_cast<uint8_t>((cur_dep[1] << 1) & 0x3u),
                    static_cast<uint8_t>((cur_dep[2] << 1) & 0x3u)
                };
                ldDep_regs[i].write(shifted);
            } else {
                v_regs[i].write(v_regs[i].read());
                tag_regs[i].write(tag_regs[i].read());
                ldDep_regs[i].write(cur_dep);
            }
        }
    }

    void posedge(bool rst) {
        if (rst) {
            for (auto& v : v_regs) v.reset();
        } else {
            for (size_t i = 0; i < NumEntries; ++i) {
                v_regs[i].posedge();
                tag_regs[i].posedge();
                ldDep_regs[i].posedge();
            }
        }
    }

    [[nodiscard]] bool isValid(size_t i) const noexcept { return v_regs[i].read(); }
    [[nodiscard]] uint8_t getTag(size_t i) const noexcept { return tag_regs[i].read(); }
    [[nodiscard]] const std::array<uint8_t, 3>& getLdDep(size_t i) const noexcept { return ldDep_regs[i].read(); }
};

class RegCacheTagTable : public XSModule {
public:
    static constexpr size_t IntRCSize     = DefaultConfigParams::IntRegCacheSize; // 24
    static constexpr size_t MemRCSize     = DefaultConfigParams::MemRegCacheSize; // 12
    static constexpr size_t NumReadPorts  = 16; // 8-wide dispatch * 2 int srcs
    static constexpr size_t IntWritePorts = 6;
    static constexpr size_t MemWritePorts = 3;
    static constexpr size_t NumWritePorts = 9;

    struct WakeupIn {
        bool valid = false;
        bool rfWen = false;
        uint8_t pdest = 0;
        uint8_t rcIdx = 0;
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
        bool is0Lat = true;
    };

private:
    bool in_reset = true;
    RegCacheTagModule<IntRCSize, NumReadPorts, IntWritePorts> intTagMod{};
    RegCacheTagModule<MemRCSize, NumReadPorts, MemWritePorts> memTagMod{};

public:
    struct TagLookup {
        bool ren = false;
        uint8_t tag = 0;
        bool valid = false;
        uint8_t rcIdx = 0;
    };
    std::array<TagLookup, NumReadPorts> readPorts{};
    std::array<WakeupIn, NumWritePorts> wakeupFromIQ{};
    std::array<Valid<uint8_t>, DefaultConfigParams::RenameWidth> allocPregs{};
    std::array<bool, NumWritePorts> og0CancelForWrite{}; // ALU0..5 -> 0..5, LDU0..2 -> false
    std::array<LoadCancelBundle, 3> ldCancel{};

    RegCacheTagTable() { reset(true); }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            intTagMod.reset();
            memTagMod.reset();
        }
        evalComb();
    }

    void evalComb() override {
        for (size_t r = 0; r < NumReadPorts; ++r) {
            intTagMod.readPorts[r].ren = readPorts[r].ren;
            intTagMod.readPorts[r].tag = readPorts[r].tag;
            memTagMod.readPorts[r].ren = readPorts[r].ren;
            memTagMod.readPorts[r].tag = readPorts[r].tag;
        }

        // Write ports from IQ wakeup (RegCacheTagTable.scala:69-85)
        for (size_t w = 0; w < IntWritePorts; ++w) {
            bool og0Kill = wakeupFromIQ[w].is0Lat && og0CancelForWrite[w];
            bool cancel = og0Kill || loadShouldCancel(wakeupFromIQ[w].loadDependency, ldCancel);
            bool wen = wakeupFromIQ[w].valid && wakeupFromIQ[w].rfWen && (wakeupFromIQ[w].pdest != 0) && !cancel;
            intTagMod.writePorts[w].wen  = wen;
            intTagMod.writePorts[w].addr = wakeupFromIQ[w].rcIdx & 0x1Fu;
            intTagMod.writePorts[w].tag  = wakeupFromIQ[w].pdest;
            for (size_t k = 0; k < 3; ++k) {
                intTagMod.writePorts[w].loadDependency[k] =
                    static_cast<uint8_t>((wakeupFromIQ[w].loadDependency[k] << 1) & 0x3u);
            }
        }
        for (size_t w = 0; w < MemWritePorts; ++w) {
            size_t idx = IntWritePorts + w;
            bool og0Kill = wakeupFromIQ[idx].is0Lat && og0CancelForWrite[idx];
            bool cancel = og0Kill || loadShouldCancel(wakeupFromIQ[idx].loadDependency, ldCancel);
            bool wen = wakeupFromIQ[idx].valid && wakeupFromIQ[idx].rfWen && (wakeupFromIQ[idx].pdest != 0) && !cancel;
            memTagMod.writePorts[w].wen  = wen;
            memTagMod.writePorts[w].addr = wakeupFromIQ[idx].rcIdx & 0x1Fu;
            memTagMod.writePorts[w].tag  = wakeupFromIQ[idx].pdest;
            for (size_t k = 0; k < 3; ++k) {
                memTagMod.writePorts[w].loadDependency[k] = (k == w)
                    ? 1u
                    : static_cast<uint8_t>((wakeupFromIQ[idx].loadDependency[k] << 1) & 0x3u);
            }
        }

        // Cancel existing entries on rename re-allocation, same-tag replacement, or ldCancel
        for (size_t i = 0; i < IntRCSize; ++i) {
            bool v = intTagMod.isValid(i);
            uint8_t t = intTagMod.getTag(i);
            bool alloc_hit = false;
            for (const auto& ap : allocPregs) {
                if (ap.valid && ap.bits == t) alloc_hit = true;
            }
            bool rep_hit = false;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                bool w_valid = wakeupFromIQ[w].valid && wakeupFromIQ[w].rfWen;
                if (w_valid && wakeupFromIQ[w].pdest == t) rep_hit = true;
            }
            bool ld_hit = loadShouldCancel(intTagMod.getLdDep(i), ldCancel);
            intTagMod.cancelVec[i] = v && (alloc_hit || rep_hit || ld_hit);
        }
        for (size_t i = 0; i < MemRCSize; ++i) {
            bool v = memTagMod.isValid(i);
            uint8_t t = memTagMod.getTag(i);
            bool alloc_hit = false;
            for (const auto& ap : allocPregs) {
                if (ap.valid && ap.bits == t) alloc_hit = true;
            }
            bool rep_hit = false;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                bool w_valid = wakeupFromIQ[w].valid && wakeupFromIQ[w].rfWen;
                if (w_valid && wakeupFromIQ[w].pdest == t) rep_hit = true;
            }
            bool ld_hit = loadShouldCancel(memTagMod.getLdDep(i), ldCancel);
            memTagMod.cancelVec[i] = v && (alloc_hit || rep_hit || ld_hit);
        }

        intTagMod.evalComb();
        memTagMod.evalComb();

        for (size_t r = 0; r < NumReadPorts; ++r) {
            bool ihit = intTagMod.readPorts[r].valid;
            bool mhit = memTagMod.readPorts[r].valid;
            readPorts[r].valid = ihit || mhit;
            readPorts[r].rcIdx = mhit
                ? static_cast<uint8_t>(0x20u | (memTagMod.readPorts[r].addr & 0x1Fu))
                : static_cast<uint8_t>(intTagMod.readPorts[r].addr & 0x1Fu);
        }
    }

    void posedge() override {
        intTagMod.posedge(in_reset);
        memTagMod.posedge(in_reset);
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_BACKEND_REG_CACHE_HH__
