#ifndef __CPU_KMHV3_CTRLBLOCK_DISPATCH_HH__
#define __CPU_KMHV3_CTRLBLOCK_DISPATCH_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/decode.hh"
#include "cpu/kmhv3/ctrlblock/lsq_enq_ctrl.hh"
#include "cpu/kmhv3/ctrlblock/mem_ctrl.hh"

namespace gem5::kmhv3 {

struct DispatchWakeUpPort {
    bool valid = false;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t pdest = 0;
    uint8_t rcDest = 0; // 6b
    bool is0Lat = false;
    std::array<uint8_t, 3> loadDependency{0, 0, 0};
};

struct VlWriteBackInfo {
    bool vlFromIntIsZero = false;
    bool vlFromIntIsVlmax = false;
    bool vlFromVfIsZero = false;
    bool vlFromVfIsVlmax = false;
};

inline bool rtlLoadShouldCancel(const std::array<uint8_t, 3>& dep,
                                const std::array<bool, 3>& ld2Cancel) noexcept {
    return (((dep[0] & 0x2u) != 0) && ld2Cancel[0]) ||
           (((dep[1] & 0x2u) != 0) && ld2Cancel[1]) ||
           (((dep[2] & 0x2u) != 0) && ld2Cancel[2]);
}

/**
 * 1:1 Chisel RegCacheTagModule matching
 * rtl/src/main/scala/xiangshan/backend/regcache/RegCacheTagModule.scala
 */
template <size_t NumEntries, size_t NumReadPorts, size_t NumWritePorts>
class RtlRegCacheTagModule {
public:
    struct WritePort {
        bool wen = false;
        uint8_t addr = 0; // 5b
        uint8_t tag = 0;  // 8b
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    Reg<std::array<bool, NumEntries>> v_reg{};
    Reg<std::array<uint8_t, NumEntries>> tag_reg{};
    Reg<std::array<std::array<uint8_t, 3>, NumEntries>> loadDep_reg{};

    void reset() {
        v_reg.reset();
        // tag_reg and loadDep_reg are non-reset Reg() in RTL; zero-init is clean since v_reg=0
        tag_reg.reset();
        loadDep_reg.reset();
    }

    void readPort(bool ren, uint8_t tag, bool& out_valid, uint8_t& out_addr) const noexcept {
        const auto& v = v_reg.read();
        const auto& t = tag_reg.read();
        bool any = false;
        uint8_t addr_or = 0;
        for (size_t i = 0; i < NumEntries; ++i) {
            if (v[i] && t[i] == tag) {
                any = true;
                addr_or |= static_cast<uint8_t>(i);
            }
        }
        out_valid = ren ? any : false;
        out_addr = addr_or;
    }

    void evalUpdates(const std::array<WritePort, NumWritePorts>& wports,
                     const std::array<Valid<uint8_t>, 8>& allocPregs,
                     const std::array<bool, 3>& ld2Cancel) {
        auto next_v = v_reg.read();
        auto next_tag = tag_reg.read();
        auto next_dep = loadDep_reg.read();
        const auto& cur_v = v_reg.read();
        const auto& cur_tag = tag_reg.read();
        const auto& cur_dep = loadDep_reg.read();

        for (size_t i = 0; i < NumEntries; ++i) {
            bool allocHit = false;
            for (size_t a = 0; a < 8; ++a) {
                if (allocPregs[a].valid && allocPregs[a].bits == cur_tag[i]) {
                    allocHit = true;
                    break;
                }
            }
            bool replaceHit = false;
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (wports[w].wen && wports[w].tag == cur_tag[i]) {
                    replaceHit = true;
                    break;
                }
            }
            bool ldCancelHit = rtlLoadShouldCancel(cur_dep[i], ld2Cancel);
            bool cancel = (allocHit || replaceHit || ldCancelHit) && cur_v[i];

            bool anyWen = false;
            uint8_t wTag = 0;
            std::array<uint8_t, 3> wDep{0, 0, 0};
            for (size_t w = 0; w < NumWritePorts; ++w) {
                if (wports[w].wen && wports[w].addr == static_cast<uint8_t>(i)) {
                    anyWen = true;
                    wTag |= wports[w].tag;
                    wDep[0] |= wports[w].loadDependency[0];
                    wDep[1] |= wports[w].loadDependency[1];
                    wDep[2] |= wports[w].loadDependency[2];
                }
            }

            if (anyWen) {
                next_v[i] = true;
                next_tag[i] = wTag;
                next_dep[i] = wDep;
            } else if (cancel) {
                next_v[i] = false;
            } else if ((cur_dep[i][0] | cur_dep[i][1] | cur_dep[i][2]) != 0) {
                next_dep[i][0] = static_cast<uint8_t>((cur_dep[i][0] << 1) & 0x3u);
                next_dep[i][1] = static_cast<uint8_t>((cur_dep[i][1] << 1) & 0x3u);
                next_dep[i][2] = static_cast<uint8_t>((cur_dep[i][2] << 1) & 0x3u);
            }
        }

        v_reg.write(next_v);
        tag_reg.write(next_tag);
        loadDep_reg.write(next_dep);
    }

    void posedge(bool rst) {
        if (rst) {
            v_reg.reset();
        } else {
            v_reg.posedge();
            tag_reg.posedge();
            loadDep_reg.posedge();
        }
    }
};

/**
 * 1:1 Chisel RegCacheTagTable matching
 * rtl/src/main/scala/xiangshan/backend/regcache/RegCacheTagTable.scala
 */
class RtlRegCacheTagTable {
public:
    static constexpr size_t NumReadPorts = 16;
    static constexpr std::array<uint8_t, 6> kIntOg0Idx = {0, 2, 4, 6, 7, 8};

    RtlRegCacheTagModule<24, NumReadPorts, 6> intTable{};
    RtlRegCacheTagModule<12, NumReadPorts, 3> memTable{};

    std::array<bool, NumReadPorts> out_valid{};
    std::array<uint8_t, NumReadPorts> out_addr{};

    void reset() {
        intTable.reset();
        memTable.reset();
        out_valid.fill(false);
        out_addr.fill(0);
    }

    void evalComb(const std::array<bool, NumReadPorts>& ren,
                  const std::array<uint8_t, NumReadPorts>& tag,
                  const std::array<DispatchWakeUpPort, 9>& wakeUpInt,
                  const std::array<Valid<uint8_t>, 8>& allocPregs,
                  const std::array<bool, 9>& og0Cancel,
                  const std::array<bool, 3>& ld2Cancel) {
        for (size_t r = 0; r < NumReadPorts; ++r) {
            bool iv = false, mv = false;
            uint8_t ia = 0, ma = 0;
            intTable.readPort(ren[r], tag[r], iv, ia);
            memTable.readPort(ren[r], tag[r], mv, ma);
            bool matchAlloc = false;
            for (size_t a = 0; a < 8; ++a) {
                if (allocPregs[a].valid && allocPregs[a].bits == tag[r]) {
                    matchAlloc = true;
                    break;
                }
            }
            out_valid[r] = (iv || mv) && !matchAlloc;
            out_addr[r] = iv ? static_cast<uint8_t>(ia & 0x1Fu)
                             : static_cast<uint8_t>(0x20u | (ma & 0x1Fu));
        }

        std::array<RtlRegCacheTagModule<24, NumReadPorts, 6>::WritePort, 6> intW{};
        for (size_t w = 0; w < 6; ++w) {
            const auto& wk = wakeUpInt[w];
            bool cancel0 = wk.is0Lat && og0Cancel[kIntOg0Idx[w]];
            intW[w].wen = wk.valid && wk.rfWen &&
                          !rtlLoadShouldCancel(wk.loadDependency, ld2Cancel) && !cancel0;
            intW[w].addr = static_cast<uint8_t>(wk.rcDest & 0x1Fu);
            intW[w].tag = wk.pdest;
            intW[w].loadDependency = {
                static_cast<uint8_t>((wk.loadDependency[0] << 1) & 0x3u),
                static_cast<uint8_t>((wk.loadDependency[1] << 1) & 0x3u),
                static_cast<uint8_t>((wk.loadDependency[2] << 1) & 0x3u),
            };
        }

        std::array<RtlRegCacheTagModule<12, NumReadPorts, 3>::WritePort, 3> memW{};
        for (size_t w = 0; w < 3; ++w) {
            const auto& wk = wakeUpInt[6 + w];
            memW[w].wen = wk.valid && wk.rfWen;
            memW[w].addr = static_cast<uint8_t>(wk.rcDest & 0x1Fu);
            memW[w].tag = wk.pdest;
            memW[w].loadDependency = {0, 0, 0};
            memW[w].loadDependency[w] = 1u;
        }

        intTable.evalUpdates(intW, allocPregs, ld2Cancel);
        memTable.evalUpdates(memW, allocPregs, ld2Cancel);
    }

    void posedge(bool rst) {
        intTable.posedge(rst);
        memTable.posedge(rst);
    }
};

/**
 * 1:1 Chisel BusyTable matching rtl/src/main/scala/xiangshan/backend/rename/BusyTable.scala
 */
template <size_t NumPhyPregs, size_t NumReadPorts, size_t NumWbPorts,
          bool IsInt, bool NeedLoadCancel>
class RtlBusyTable {
public:
    struct FilteredWakeUp {
        bool active = false; // valid && wen && !ldCancel && !og0Cancel
        uint8_t pdest = 0;
        std::array<uint8_t, 3> shiftDep{0, 0, 0};
    };

    Reg<std::array<bool, NumPhyPregs>> table_reg{};
    Reg<std::array<std::array<uint8_t, 3>, NumPhyPregs>> loadDep_reg{};

    std::array<bool, NumReadPorts> out_resp{};
    std::array<std::array<uint8_t, 3>, NumReadPorts> out_loadDep{};

    void reset() {
        table_reg.reset();
        loadDep_reg.reset();
        out_resp.fill(true);
        for (auto& d : out_loadDep) d = {0, 0, 0};
    }

    template <size_t NumWake>
    void evalComb(const std::array<uint8_t, NumReadPorts>& readReq,
                  const std::array<Valid<uint8_t>, 8>& allocPregs,
                  const std::array<Valid<uint8_t>, NumWbPorts>& wbPregs,
                  const std::array<FilteredWakeUp, NumWake>& wakeUps,
                  const std::array<bool, 3>& ld2Cancel) {
        const auto& cur_table = table_reg.read();
        const auto& cur_dep = loadDep_reg.read();

        for (size_t r = 0; r < NumReadPorts; ++r) {
            uint8_t req = readReq[r];
            bool tableBusy = (req < NumPhyPregs) ? cur_table[req] : false;
            bool bypass = false;
            for (size_t a = 0; a < 8; ++a) {
                if (allocPregs[a].valid && allocPregs[a].bits == req) {
                    bypass = true;
                    break;
                }
            }
            out_resp[r] = !(tableBusy || bypass);
            if constexpr (NeedLoadCancel) {
                out_loadDep[r] = (req < NumPhyPregs) ? cur_dep[req] : std::array<uint8_t, 3>{0, 0, 0};
            } else {
                out_loadDep[r] = {0, 0, 0};
            }
        }

        auto next_table = cur_table;
        auto next_dep = cur_dep;

        std::array<bool, NumPhyPregs> wbMask{};
        std::array<bool, NumPhyPregs> allocMask{};
        std::array<bool, NumPhyPregs> wakeMask{};
        std::array<std::array<uint8_t, 3>, NumPhyPregs> wakeDep{};

        for (size_t w = 0; w < NumWbPorts; ++w) {
            if (wbPregs[w].valid && wbPregs[w].bits < NumPhyPregs) {
                wbMask[wbPregs[w].bits] = true;
            }
        }
        for (size_t a = 0; a < 8; ++a) {
            if (allocPregs[a].valid && allocPregs[a].bits < NumPhyPregs) {
                allocMask[allocPregs[a].bits] = true;
            }
        }
        for (size_t k = 0; k < NumWake; ++k) {
            if (wakeUps[k].active && wakeUps[k].pdest < NumPhyPregs) {
                uint8_t p = wakeUps[k].pdest;
                wakeMask[p] = true;
                if constexpr (NeedLoadCancel) {
                    wakeDep[p][0] |= wakeUps[k].shiftDep[0];
                    wakeDep[p][1] |= wakeUps[k].shiftDep[1];
                    wakeDep[p][2] |= wakeUps[k].shiftDep[2];
                }
            }
        }

        for (size_t idx = 0; idx < NumPhyPregs; ++idx) {
            bool ldCancelHit = false;
            if constexpr (NeedLoadCancel) {
                ldCancelHit = rtlLoadShouldCancel(cur_dep[idx], ld2Cancel);
                if (wakeMask[idx]) {
                    next_dep[idx] = wakeDep[idx];
                } else if ((cur_dep[idx][0] | cur_dep[idx][1] | cur_dep[idx][2]) != 0) {
                    next_dep[idx][0] = static_cast<uint8_t>((cur_dep[idx][0] << 1) & 0x3u);
                    next_dep[idx][1] = static_cast<uint8_t>((cur_dep[idx][1] << 1) & 0x3u);
                    next_dep[idx][2] = static_cast<uint8_t>((cur_dep[idx][2] << 1) & 0x3u);
                }
            }

            if (wakeMask[idx] || wbMask[idx]) {
                next_table[idx] = false;
            } else if (allocMask[idx] || ldCancelHit) {
                if constexpr (IsInt) {
                    next_table[idx] = (idx == 0) ? false : true;
                } else {
                    next_table[idx] = true;
                }
            }
        }

        table_reg.write(next_table);
        loadDep_reg.write(next_dep);
    }

    void posedge(bool rst) {
        if (rst) {
            table_reg.reset();
            loadDep_reg.reset();
        } else {
            table_reg.posedge();
            loadDep_reg.posedge();
        }
    }
};

/**
 * 1:1 Chisel VlBusyTable matching BusyTable.scala:192
 */
class RtlVlBusyTable {
public:
    static constexpr size_t NumPhyPregs = 32;
    static constexpr size_t NumReadPorts = 8;
    static constexpr size_t NumWbPorts = 4;

    Reg<std::array<bool, NumPhyPregs>> table_reg{};
    Reg<std::array<bool, NumPhyPregs>> nonzero_reg{};
    Reg<std::array<bool, NumPhyPregs>> vlmax_reg{};

    std::array<bool, NumReadPorts> out_resp{};
    std::array<bool, NumReadPorts> out_is_nonzero{};
    std::array<bool, NumReadPorts> out_is_vlmax{};

    void reset() {
        table_reg.reset();
        nonzero_reg.reset();
        vlmax_reg.reset();
        out_resp.fill(true);
        out_is_nonzero.fill(true);
        out_is_vlmax.fill(true);
    }

    void evalComb(const std::array<uint8_t, NumReadPorts>& readReq,
                  const std::array<Valid<uint8_t>, 8>& allocPregs,
                  const std::array<Valid<uint8_t>, NumWbPorts>& wbPregs,
                  const VlWriteBackInfo& vlWbInfo) {
        const auto& cur_table = table_reg.read();
        const auto& cur_nz = nonzero_reg.read();
        const auto& cur_vm = vlmax_reg.read();

        for (size_t r = 0; r < NumReadPorts; ++r) {
            uint8_t req = static_cast<uint8_t>(readReq[r] & 0x1Fu);
            bool bypass = false;
            for (size_t a = 0; a < 8; ++a) {
                if (allocPregs[a].valid && (allocPregs[a].bits & 0x1Fu) == req) {
                    bypass = true;
                    break;
                }
            }
            out_resp[r] = !(cur_table[req] || bypass);
            out_is_nonzero[r] = !cur_nz[req];
            out_is_vlmax[r] = !cur_vm[req];
        }

        auto next_table = cur_table;
        auto next_nz = cur_nz;
        auto next_vm = cur_vm;

        std::array<bool, NumPhyPregs> allocMask{};
        std::array<bool, NumPhyPregs> wbMask{};
        std::array<bool, NumPhyPregs> intVlWb{};
        std::array<bool, NumPhyPregs> vfVlWb{};
        std::array<bool, NumPhyPregs> otherWb{};

        for (size_t a = 0; a < 8; ++a) {
            if (allocPregs[a].valid) allocMask[allocPregs[a].bits & 0x1Fu] = true;
        }
        for (size_t w = 0; w < NumWbPorts; ++w) {
            if (wbPregs[w].valid) {
                uint8_t p = static_cast<uint8_t>(wbPregs[w].bits & 0x1Fu);
                wbMask[p] = true;
                if (w == 0) intVlWb[p] = true;
                else if (w == 1) vfVlWb[p] = true;
                else otherWb[p] = true;
            }
        }

        for (size_t idx = 0; idx < NumPhyPregs; ++idx) {
            if (wbMask[idx]) {
                next_table[idx] = false;
            } else if (allocMask[idx]) {
                next_table[idx] = true;
            }

            if (intVlWb[idx]) {
                next_nz[idx] = vlWbInfo.vlFromIntIsZero;
                next_vm[idx] = !vlWbInfo.vlFromIntIsVlmax;
            } else if (vfVlWb[idx]) {
                next_nz[idx] = vlWbInfo.vlFromVfIsZero;
                next_vm[idx] = !vlWbInfo.vlFromVfIsVlmax;
            } else if (otherWb[idx] || allocMask[idx]) {
                next_nz[idx] = true;
                next_vm[idx] = true;
            }
        }

        table_reg.write(next_table);
        nonzero_reg.write(next_nz);
        vlmax_reg.write(next_vm);
    }

    void posedge(bool rst) {
        if (rst) {
            table_reg.reset();
            nonzero_reg.reset();
            vlmax_reg.reset();
        } else {
            table_reg.posedge();
            nonzero_reg.posedge();
            vlmax_reg.posedge();
        }
    }
};

/**
 * 1:1 Chisel IQ Balance Sorting Group matching Dispatch.scala:440-496
 */
template <size_t IqNum>
class RtlIQBalanceGroup {
public:
    RegInit<std::array<std::array<bool, IqNum>, IqNum>> iqSort_reg{};
    Reg<std::array<uint8_t, IqNum>> iqSortValidCnt_reg{};

    void resetInit() {
        std::array<std::array<bool, IqNum>, IqNum> initSort{};
        for (size_t i = 0; i < IqNum; ++i) {
            initSort[i][IqNum - 1 - i] = true;
        }
        iqSort_reg = RegInit<std::array<std::array<bool, IqNum>, IqNum>>(initSort);
        iqSortValidCnt_reg.reset();
    }

    void evalComb(const std::array<uint8_t, IqNum>& exuIdxList,
                  const std::array<uint8_t, IqNum>& iqIdxList,
                  const std::array<uint8_t, 22>& issueQueueCountAddEnq,
                  const std::array<uint8_t, 22>& needAppendVec,
                  std::array<std::array<bool, 19>, 8>& out_minIQSel) {
        const auto& curSort = iqSort_reg.read();
        const auto& curSortCnt = iqSortValidCnt_reg.read();

        std::array<std::array<bool, IqNum>, IqNum> cmpMat{};
        for (size_t i = 0; i < IqNum; ++i) {
            for (size_t j = 0; j < IqNum; ++j) {
                if (i == j) cmpMat[i][j] = false;
                else if (i < j) cmpMat[i][j] = issueQueueCountAddEnq[exuIdxList[i]] < issueQueueCountAddEnq[exuIdxList[j]];
                else cmpMat[i][j] = !cmpMat[j][i];
            }
        }

        std::array<std::array<bool, IqNum>, IqNum> sortWire{};
        std::array<uint8_t, IqNum> nextSortCnt{};
        std::array<uint8_t, IqNum> sortCntAddEnq{};

        for (size_t i = 0; i < IqNum; ++i) {
            for (size_t k = 0; k < IqNum; ++k) {
                uint8_t pc = 0;
                for (size_t j = 0; j < IqNum; ++j) {
                    if (cmpMat[k][j]) ++pc;
                }
                sortWire[i][k] = (pc == static_cast<uint8_t>(IqNum - 1 - i));
            }
            uint8_t cnt1h = 0;
            uint8_t add1h = 0;
            for (size_t k = 0; k < IqNum; ++k) {
                if (sortWire[i][k]) cnt1h |= issueQueueCountAddEnq[exuIdxList[k]];
                if (curSort[i][k]) add1h |= needAppendVec[exuIdxList[k]];
            }
            nextSortCnt[i] = static_cast<uint8_t>(cnt1h & 0x1Fu);
            sortCntAddEnq[i] = static_cast<uint8_t>(add1h & 0x1Fu);
        }

        iqSort_reg.write(sortWire);
        iqSortValidCnt_reg.write(nextSortCnt);

        std::array<std::array<bool, IqNum>, IqNum> sortUpdate{};
        constexpr size_t kUpdateInterval = 3;
        constexpr size_t kSegNum = (IqNum - 1) / kUpdateInterval + 1;
        for (size_t seg = 0; seg < kSegNum; ++seg) {
            size_t startNum = seg * kUpdateInterval;
            size_t rem = IqNum - startNum;
            size_t realNum = (rem < kUpdateInterval) ? rem : kUpdateInterval;

            std::array<std::array<bool, 3>, 3> cmpNew{};
            for (size_t i = 0; i < realNum; ++i) {
                for (size_t j = 0; j < realNum; ++j) {
                    if (i == j) {
                        cmpNew[i][j] = false;
                    } else if (i < j) {
                        uint8_t lhs = static_cast<uint8_t>((curSortCnt[startNum + i] + sortCntAddEnq[startNum + i]) & 0x1Fu);
                        uint8_t rhs = static_cast<uint8_t>((curSortCnt[startNum + j] + sortCntAddEnq[startNum + j]) & 0x1Fu);
                        cmpNew[i][j] = lhs < rhs;
                    } else {
                        cmpNew[i][j] = !cmpNew[j][i];
                    }
                }
            }
            for (size_t i = 0; i < realNum; ++i) {
                std::array<bool, 3> newSortRow{};
                for (size_t k = 0; k < realNum; ++k) {
                    uint8_t pc = 0;
                    for (size_t j = 0; j < realNum; ++j) {
                        if (cmpNew[k][j]) ++pc;
                    }
                    newSortRow[k] = (pc == static_cast<uint8_t>(realNum - 1 - i));
                }
                for (size_t col = 0; col < IqNum; ++col) {
                    bool bit = false;
                    for (size_t k = 0; k < realNum; ++k) {
                        if (newSortRow[k] && curSort[startNum + k][col]) bit = true;
                    }
                    sortUpdate[startNum + i][col] = bit;
                }
            }
        }

        for (size_t u = 0; u < 8; ++u) {
            out_minIQSel[u].fill(false);
            const auto& selRow = sortUpdate[u % IqNum];
            for (size_t k = 0; k < IqNum; ++k) {
                out_minIQSel[u][iqIdxList[k]] = selRow[k];
            }
        }
    }

    // Non-reset Reg() in RTL: updates on every posedge (even during reset)
    void posedge() {
        iqSort_reg.posedge();
        iqSortValidCnt_reg.posedge();
    }
};

/**
 * 1:1 Chisel Dispatch matching rtl/src/main/scala/xiangshan/backend/dispatch/Dispatch.scala
 */
class Dispatch {
public:
    static constexpr size_t DispatchWidth = DefaultConfigParams::RenameWidth; // 8
    static constexpr size_t BufferSize = 16;
    static constexpr size_t IssueQueueNum = 19;
    static constexpr size_t ExuNum = 22;
    static constexpr size_t IQEnqSum = 38;

    // 1:1 Hardware IO ports
    std::array<Valid<DecodeOutUop>, DispatchWidth> io_renameIn{};
    std::array<bool, DispatchWidth> io_fromRename_valid{};
    std::array<bool, DispatchWidth> io_fromRename_ready{};
    std::array<RenameOutUop, DispatchWidth> io_fromRename_bits{};
    bool io_toRenameAllFire = true;

    // enqRob
    bool io_enqRob_canAccept = true;
    bool io_enqRob_isEmpty = true;
    std::array<bool, DispatchWidth> io_enqRob_needAlloc{};
    std::array<Valid<EnqRobUop>, DispatchWidth> io_enqRob_req{};

    // IssueQueues
    std::array<uint8_t, ExuNum> io_IQValidNumVec{};
    std::array<bool, IQEnqSum> io_toIssueQueues_valid{};
    std::array<bool, IQEnqSum> io_toIssueQueues_ready{};
    std::array<DispatchOutUop, IQEnqSum> io_toIssueQueues_bits{};

    // BusyTable / RegCache writebacks & wakeups
    std::array<Valid<uint8_t>, 9> io_wbPregsInt{};
    std::array<Valid<uint8_t>, 8> io_wbPregsFp{};
    std::array<Valid<uint8_t>, 6> io_wbPregsVec{};
    std::array<Valid<uint8_t>, 4> io_wbPregsV0{};
    std::array<Valid<uint8_t>, 4> io_wbPregsVl{};

    std::array<DispatchWakeUpPort, 9> io_wakeUpInt{};
    std::array<DispatchWakeUpPort, 4> io_wakeUpFp{};
    std::array<bool, 9> io_og0Cancel{}; // indices 0, 2, 4, 6, 7, 8 active
    std::array<bool, 3> io_ldCancel{};  // ld2Cancel[0..2]
    VlWriteBackInfo io_vlWriteBackInfo{};

    // LsqEnqCtrl
    LSIdx io_fromLsqEnqCtrl_lsqHeadPtr{};
    bool io_toLsqEnqCtrl_canAccept = true;
    bool io_toLsqEnqCtrl_recoverStall = false;
    std::array<uint8_t, DispatchWidth> io_toLsqEnqCtrl_needAlloc{};
    std::array<bool, DispatchWidth> io_toLsqEnqCtrl_iqAccept{};
    std::array<Valid<LsqEnqReqBits>, DispatchWidth> io_toLsqEnqCtrl_req{};

    // Redirect, SingleStep, LFST
    Valid<RtlRedirect> io_redirect{};
    bool io_singleStep = false;
    std::array<Valid<LFSTReq>, DispatchWidth> io_lfst_req{};
    std::array<Valid<LFSTResp>, DispatchWidth> io_lfst_resp{};

    // 1:1 Submodules & Sequential State
    RtlRegCacheTagTable rcTagTable{};
    RtlBusyTable<224, 16, 9, true, true> intBusyTable{};
    RtlBusyTable<256, 24, 8, false, true> fpBusyTable{};
    RtlBusyTable<128, 24, 6, false, false> vecBusyTable{};
    RtlBusyTable<22, 8, 4, false, false> v0BusyTable{};
    RtlVlBusyTable vlBusyTable{};

    // Single-step FSM: 0 = s_holdRobidx, 1 = s_updateRobidx (reset = 1)
    Reg<uint8_t> singleStepState_reg{1};
    Reg<RobPtr> robidxStepReg_reg{RobPtr(false, 0)};

    // Non-reset IQ selection & balance registers
    Reg<std::array<std::array<bool, IssueQueueNum>, DispatchWidth>> uopSelIQ_reg{};
    Reg<std::array<uint8_t, ExuNum>> issueQueueCount_reg{};

    RtlIQBalanceGroup<3> iqBal_jmp_brh{};
    RtlIQBalanceGroup<6> iqBal_alu{};
    RtlIQBalanceGroup<2> iqBal_mul{};
    RtlIQBalanceGroup<4> iqBal_falu_fmac{};
    RtlIQBalanceGroup<2> iqBal_fdiv{};
    RtlIQBalanceGroup<3> iqBal_ldu{};
    RtlIQBalanceGroup<2> iqBal_sta_mou{};
    RtlIQBalanceGroup<2> iqBal_vialu_vfalu_vfma{};
    RtlIQBalanceGroup<2> iqBal_vldu_vstu{};

private:
    bool in_reset = true;
    std::array<Decode::MicroOp, BufferSize> buffer{};
    size_t head = 0;
    size_t tail = 0;
    size_t count = 0;

public:
    Dispatch();
    ~Dispatch() = default;

    void reset(bool rst);
    void evalComb();
    void applyLfstResp();
    void posedge();

    std::array<uint8_t, IQEnqSum> last_iq_sel_uop_idx{};

    // Legacy standalone helper API
    [[nodiscard]] bool canAccept(size_t n = 1) const noexcept {
        return (BufferSize - count) >= n;
    }

    [[nodiscard]] size_t getCount() const noexcept { return count; }

    bool push(const Decode::MicroOp& uop);
    size_t dispatchToQueues(std::array<Decode::MicroOp, DispatchWidth>& out_uops, size_t max_count = DispatchWidth);
    void flush();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::Dispatch;
}

#endif // __CPU_KMHV3_CTRLBLOCK_DISPATCH_HH__
