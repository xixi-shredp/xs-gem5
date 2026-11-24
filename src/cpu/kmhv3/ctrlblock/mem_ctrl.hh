#ifndef __CPU_KMHV3_CTRLBLOCK_MEM_CTRL_HH__
#define __CPU_KMHV3_CTRLBLOCK_MEM_CTRL_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 Chisel SyncDataModuleTemplate matching
 * rtl/utility/src/main/scala/utility/DataModuleTemplate.scala
 */
template <typename T, size_t NumEntries, size_t NumRead, size_t NumWrite, bool HasRen = false>
class RtlSyncDataModule {
public:
    std::array<bool, NumRead> io_ren{};
    std::array<uint32_t, NumRead> io_raddr{};
    std::array<T, NumRead> io_rdata{};

    std::array<bool, NumWrite> io_wen{};
    std::array<uint32_t, NumWrite> io_waddr{};
    std::array<T, NumWrite> io_wdata{};

    std::array<bool, NumRead> bypass_enable{};

    std::array<RegEnable<uint32_t>, NumRead> raddr_dup_reg{};
    std::array<Reg<bool>, NumWrite> wen_dup_reg{};
    std::array<RegEnable<uint32_t>, NumWrite> waddr_dup_reg{};
    std::array<RegEnable<T>, NumWrite> wdata_dup_reg{};
    Reg<std::array<T, NumEntries>> data_reg{};

    RtlSyncDataModule() {
        bypass_enable.fill(true);
        reset();
    }

    void warmReset() {
        io_ren.fill(false);
        io_wen.fill(false);
        for (size_t w = 0; w < NumWrite; ++w) {
            wen_dup_reg[w].reset();
            waddr_dup_reg[w].en = false;
            wdata_dup_reg[w].en = false;
        }
        for (size_t i = 0; i < NumRead; ++i) {
            raddr_dup_reg[i].en = false;
        }
    }

    void reset() {
        io_ren.fill(false);
        io_raddr.fill(0);
        io_rdata.fill(T{});
        io_wen.fill(false);
        io_waddr.fill(0);
        io_wdata.fill(T{});
        for (size_t i = 0; i < NumRead; ++i) raddr_dup_reg[i].reset();
        for (size_t w = 0; w < NumWrite; ++w) {
            wen_dup_reg[w].reset();
            waddr_dup_reg[w].reset();
            wdata_dup_reg[w].reset();
        }
        data_reg.reset();
    }

    void evalComb() {
        const auto& mem = data_reg.read();

        // Read outputs from duplicated raddr + duplicated write bypass
        for (size_t i = 0; i < NumRead; ++i) {
            uint32_t ra = raddr_dup_reg[i].read() % NumEntries;
            bool bypassed = false;
            T val = mem[ra];
            if (bypass_enable[i]) {
                for (size_t w = 0; w < NumWrite; ++w) {
                    if (wen_dup_reg[w].read() && (waddr_dup_reg[w].read() % NumEntries) == ra) {
                        // Mux1H: caller guarantees disjoint write addresses across ports
                        if (!bypassed) {
                            val = wdata_dup_reg[w].read();
                            bypassed = true;
                        }
                    }
                }
            }
            io_rdata[i] = val;
        }

        // Next state for DataModule storage from wen_dup / waddr_dup / wdata_dup
        auto next_mem = mem;
        for (size_t w = 0; w < NumWrite; ++w) {
            if (wen_dup_reg[w].read()) {
                next_mem[waddr_dup_reg[w].read() % NumEntries] = wdata_dup_reg[w].read();
            }
        }
        data_reg.write(next_mem);

        // Input pipeline registers
        for (size_t i = 0; i < NumRead; ++i) {
            bool en = HasRen ? io_ren[i] : true;
            raddr_dup_reg[i].update(io_raddr[i] % NumEntries, en);
        }
        for (size_t w = 0; w < NumWrite; ++w) {
            wen_dup_reg[w].write(io_wen[w]);
            waddr_dup_reg[w].update(io_waddr[w] % NumEntries, io_wen[w]);
            wdata_dup_reg[w].update(io_wdata[w], io_wen[w]);
        }
    }

    void posedge() {
        for (size_t i = 0; i < NumRead; ++i) raddr_dup_reg[i].posedge();
        for (size_t w = 0; w < NumWrite; ++w) {
            wen_dup_reg[w].posedge();
            waddr_dup_reg[w].posedge();
            wdata_dup_reg[w].posedge();
        }
        data_reg.posedge();
    }
};

struct SSITEntry {
    bool valid = false;
    uint8_t ssid = 0;
    bool strict = false;
};

struct MemPredUpdateReq {
    bool valid = false;
    bool wait_table = false;
    uint16_t waddr = 0; // 10-bit
    uint16_t ldpc = 0;  // 10-bit
    uint16_t stpc = 0;  // 10-bit
};

struct CustomCSRCtrl {
    uint8_t lvpred_timeout = 0; // 5-bit
    bool lvpred_disable = false;
    bool no_spec_load = false;
    bool storeset_wait_store = false;
    bool distribute_csr_w_valid = false;
    uint16_t distribute_csr_w_bits_addr = 0;
    uint64_t distribute_csr_w_bits_data = 0;
    bool singlestep = false;
    bool frontend_trigger_tUpdate_valid = false;
    bool mem_trigger_tUpdate_valid = false;
    bool fsIsOff = false;
    bool vsIsOff = false;
    bool fusion_enable = false;
    bool wfi_enable = false;
};

struct StoreUnitToLFST {
    RobPtr robIdx{};
    uint8_t ssid = 0;
    bool storeSetHit = false;
};

struct LFSTReq {
    bool isstore = false;
    uint8_t ssid = 0;
    RobPtr robIdx{};
};

struct LFSTResp {
    bool shouldWait = false;
    bool strictShouldWait = false;
    RobPtr robIdx{};
};

/**
 * 1:1 SSIT matching rtl/src/main/scala/xiangshan/mem/mdp/StoreSet.scala
 * Parameters.scala: SSITSize=1024, MemPredPCWidth=10, SSIDWidth=6,
 * ResetTimeMax2Pow=20, ResetTimeMin2Pow=14, strictResetPeriod=8192
 */
class SSIT {
public:
    static constexpr size_t SSITSize = 1024;
    static constexpr size_t DecodeWidth = DefaultConfigParams::DecodeWidth;
    static constexpr size_t SSIDWidth = 6;
    static constexpr uint32_t StrictResetPeriod = 8192;

    enum State : uint8_t { S_IDLE = 0, S_FLUSH = 1 };

    std::array<bool, DecodeWidth> io_ren{};
    std::array<uint16_t, DecodeWidth> io_raddr{};
    std::array<SSITEntry, DecodeWidth> io_rdata{};
    MemPredUpdateReq io_update{};
    CustomCSRCtrl io_csrCtrl{};

    RtlSyncDataModule<bool, SSITSize, DecodeWidth, 2, true> valid_array{};
    RtlSyncDataModule<uint8_t, SSITSize, DecodeWidth, 2, true> data_array{};
    Reg<std::array<bool, SSITSize>> strictArray_reg{};
    std::array<RegEnable<bool>, DecodeWidth> strictReadData_reg{};

    Reg<uint32_t> resetCounter_reg{0};
    Reg<uint16_t> resetStepCounter_reg{0};
    Reg<State> state_reg{S_FLUSH};
    Reg<uint8_t> lvpred_timeout_d1_reg{0};

    Reg<bool> s1_valid_reg{false};
    RegEnable<MemPredUpdateReq> s1_req_reg{};

    Reg<bool> s2_valid_reg{false};
    RegEnable<MemPredUpdateReq> s2_req_reg{};
    RegEnable<bool> s2_loadAssigned_reg{};
    RegEnable<bool> s2_storeAssigned_reg{};
    RegEnable<uint8_t> s2_loadOldSSID_reg{};
    RegEnable<uint8_t> s2_storeOldSSID_reg{};
    RegEnable<bool> s2_loadStrict_reg{};

    Reg<uint16_t> strictResetCounter_reg{0};
    std::array<Reg<bool>, 2> strictWriteEn_reg{Reg<bool>{false}, Reg<bool>{false}};
    std::array<RegEnable<uint16_t>, 2> strictWriteAddr_reg{};
    std::array<RegEnable<bool>, 2> strictWriteData_reg{};

    static constexpr uint16_t xorFoldPc(uint64_t pc50) noexcept {
        uint64_t x = (pc50 >> 1) & ((1ULL << 49) - 1ULL);
        return static_cast<uint16_t>((x ^ (x >> 10) ^ (x >> 20) ^ (x >> 30) ^ (x >> 40)) & 0x3FFu);
    }

    static constexpr uint8_t xorFold10To6(uint16_t v) noexcept {
        uint16_t x = v & 0x3FFu;
        return static_cast<uint8_t>((x & 0x3Fu) ^ ((x >> 6) & 0x3Fu));
    }

    void reset() {
        valid_array.reset();
        data_array.reset();
        strictArray_reg.reset();
        for (auto& r : strictReadData_reg) r.reset();
        resetCounter_reg.reset();
        resetStepCounter_reg.reset();
        state_reg.reset();
        lvpred_timeout_d1_reg.reset();
        s1_valid_reg.reset();
        s1_req_reg.reset();
        s2_valid_reg.reset();
        s2_req_reg.reset();
        s2_loadAssigned_reg.reset();
        s2_storeAssigned_reg.reset();
        s2_loadOldSSID_reg.reset();
        s2_storeOldSSID_reg.reset();
        s2_loadStrict_reg.reset();
        strictResetCounter_reg.reset();
        for (size_t i = 0; i < 2; ++i) {
            strictWriteEn_reg[i].reset();
            strictWriteAddr_reg[i].reset();
            strictWriteData_reg[i].reset();
        }
        io_ren.fill(false);
        io_raddr.fill(0);
        io_rdata.fill(SSITEntry{});
        io_update = MemPredUpdateReq{};
        io_csrCtrl = CustomCSRCtrl{};
    }

    void evalComb() {
        // First prepare read addresses / enables for valid_array, data_array, strictArray
        std::array<uint16_t, DecodeWidth> sReadAddr{};
        std::array<bool, DecodeWidth> sReadEn{};
        for (size_t i = 0; i < DecodeWidth; ++i) {
            uint16_t a = io_raddr[i] & 0x3FFu;
            valid_array.io_ren[i] = io_ren[i];
            data_array.io_ren[i] = io_ren[i];
            valid_array.io_raddr[i] = a;
            data_array.io_raddr[i] = a;
            sReadAddr[i] = a;
            sReadEn[i] = io_ren[i];
        }
        if (io_update.valid) {
            uint16_t ldpc = io_update.ldpc & 0x3FFu;
            uint16_t stpc = io_update.stpc & 0x3FFu;
            valid_array.io_raddr[0] = ldpc;
            valid_array.io_raddr[1] = stpc;
            data_array.io_raddr[0] = ldpc;
            data_array.io_raddr[1] = stpc;
            valid_array.io_ren[0] = true;
            valid_array.io_ren[1] = true;
            data_array.io_ren[0] = true;
            data_array.io_ren[1] = true;
            sReadAddr[0] = ldpc;
            sReadAddr[1] = stpc;
            sReadEn[0] = true;
            sReadEn[1] = true;
        }

        // Default write ports off
        for (size_t w = 0; w < 2; ++w) {
            valid_array.io_wen[w] = false;
            valid_array.io_waddr[w] = 0;
            valid_array.io_wdata[w] = false;
            data_array.io_wen[w] = false;
            data_array.io_waddr[w] = 0;
            data_array.io_wdata[w] = 0;
        }

        // State machine for periodic / initial SSIT flush
        State state = state_reg.read();
        uint32_t rcnt = resetCounter_reg.read() & 0xFFFFFu;
        uint16_t step = resetStepCounter_reg.read();
        uint32_t next_rcnt = (rcnt + 1u) & 0xFFFFFu;
        uint16_t next_step = step;
        State next_state = state;

        lvpred_timeout_d1_reg.write(io_csrCtrl.lvpred_timeout & 0x1Fu);
        uint8_t timeout_sel = lvpred_timeout_d1_reg.read() & 0x1Fu;
        uint32_t timeout_bits = (rcnt >> 14) & 0x3Fu; // resetCounter(19, 14)

        if (state == S_IDLE) {
            if (((timeout_bits >> (timeout_sel & 0x7u)) & 1u) != 0 && timeout_sel < 6) {
                next_state = S_FLUSH;
                next_rcnt = 0;
            }
        } else {
            if (step == (SSITSize - 1)) {
                next_state = S_IDLE;
                next_step = 0;
            } else {
                next_step = static_cast<uint16_t>(step + 1);
            }
            valid_array.io_wen[0] = true;
            valid_array.io_waddr[0] = step & 0x3FFu;
            valid_array.io_wdata[0] = false;
        }
        state_reg.write(next_state);
        resetCounter_reg.write(next_rcnt);
        resetStepCounter_reg.write(next_step);

        // Evaluate valid_array / data_array read outputs first (combinational from their dup regs)
        // Note: we will call valid_array.evalComb() and data_array.evalComb() AFTER setting io_wen/waddr/wdata!
        // Because SyncDataModuleTemplate io_rdata ONLY depends on raddr_dup_reg / wen_dup_reg (registered!),
        // we can read current io_rdata right after a preliminary read or by computing writes before evalComb:
        // Wait: in SSIT, s1_loadAssigned = valid_array.io.rdata(0)! And valid_array.io.rdata(0) ONLY depends on
        // valid_array's CURRENT registers (raddr_dup_reg, wen_dup_reg, data_reg), NOT this cycle's io_wen!
        // Let's read current rdata helper via valid_array.evalComb() once, or compute rdata first!
        valid_array.evalComb();
        data_array.evalComb();

        for (size_t i = 0; i < DecodeWidth; ++i) {
            io_rdata[i].valid = valid_array.io_rdata[i];
            io_rdata[i].ssid = data_array.io_rdata[i] & 0x3Fu;
            io_rdata[i].strict = strictReadData_reg[i].read();
        }

        // Update Stage 0 -> Stage 1
        bool s1_valid = s1_valid_reg.read();
        const auto& s1_req = s1_req_reg.read();
        s1_valid_reg.write(io_update.valid);
        s1_req_reg.update(io_update, io_update.valid);

        bool s1_loadAssigned = valid_array.io_rdata[0];
        uint8_t s1_loadOldSSID = data_array.io_rdata[0] & 0x3Fu;
        bool s1_loadStrict = strictReadData_reg[0].read();
        bool s1_storeAssigned = valid_array.io_rdata[1];
        uint8_t s1_storeOldSSID = data_array.io_rdata[1] & 0x3Fu;

        // Update Stage 1 -> Stage 2
        bool s2_valid = s2_valid_reg.read();
        const auto& s2_req = s2_req_reg.read();
        bool s2_loadAssigned = s2_loadAssigned_reg.read();
        bool s2_storeAssigned = s2_storeAssigned_reg.read();
        uint8_t s2_loadOldSSID = s2_loadOldSSID_reg.read();
        uint8_t s2_storeOldSSID = s2_storeOldSSID_reg.read();

        s2_valid_reg.write(s1_valid);
        s2_req_reg.update(s1_req, s1_valid);
        s2_loadAssigned_reg.update(s1_loadAssigned, s1_valid);
        s2_storeAssigned_reg.update(s1_storeAssigned, s1_valid);
        s2_loadOldSSID_reg.update(s1_loadOldSSID, s1_valid);
        s2_storeOldSSID_reg.update(s1_storeOldSSID, s1_valid);
        s2_loadStrict_reg.update(s1_loadStrict, s1_valid);

        bool s2_ssidIsSame = (s2_loadOldSSID == s2_storeOldSSID);
        uint8_t s2_ldAlloc = xorFold10To6(s2_req.ldpc);
        uint8_t s2_stAlloc = xorFold10To6(s2_req.stpc);
        uint8_t s2_allocSsid = (s2_ldAlloc < s2_stAlloc) ? s2_ldAlloc : s2_stAlloc;
        uint8_t s2_winnerSSID = (s2_loadOldSSID < s2_storeOldSSID) ? s2_loadOldSSID : s2_storeOldSSID;

        bool strictTrain = s2_valid && s2_loadAssigned && s2_storeAssigned && s2_ssidIsSame;
        uint16_t scnt = strictResetCounter_reg.read();
        bool strictClearTrigger = (scnt == StrictResetPeriod);
        uint16_t next_scnt = scnt;
        if (strictClearTrigger) {
            next_scnt = strictTrain ? 1 : 0;
        } else if (scnt != 0) {
            next_scnt = static_cast<uint16_t>(scnt + 1);
        } else if (strictTrain) {
            next_scnt = 1;
        }
        strictResetCounter_reg.write(next_scnt);

        std::array<bool, 2> strictWriteData{false, false};
        auto setLdWrite = [&](uint16_t pc, bool v, uint8_t ssid, bool st) {
            valid_array.io_wen[0] = true;
            valid_array.io_waddr[0] = pc & 0x3FFu;
            valid_array.io_wdata[0] = v;
            data_array.io_wen[0] = true;
            data_array.io_waddr[0] = pc & 0x3FFu;
            data_array.io_wdata[0] = ssid & 0x3Fu;
            strictWriteData[0] = st;
        };
        auto setStWrite = [&](uint16_t pc, bool v, uint8_t ssid, bool st) {
            valid_array.io_wen[1] = true;
            valid_array.io_waddr[1] = pc & 0x3FFu;
            valid_array.io_wdata[1] = v;
            data_array.io_wen[1] = true;
            data_array.io_waddr[1] = pc & 0x3FFu;
            data_array.io_wdata[1] = ssid & 0x3Fu;
            strictWriteData[1] = st;
        };

        if (s2_valid) {
            uint8_t sel = static_cast<uint8_t>((s2_loadAssigned ? 2u : 0u) | (s2_storeAssigned ? 1u : 0u));
            if (sel == 0b00u) {
                setLdWrite(s2_req.ldpc, true, s2_allocSsid, false);
                setStWrite(s2_req.stpc, true, s2_allocSsid, false);
            } else if (sel == 0b10u) {
                setStWrite(s2_req.stpc, true, s2_loadOldSSID, false);
            } else if (sel == 0b01u) {
                setLdWrite(s2_req.ldpc, true, s2_storeOldSSID, false);
            } else {
                setLdWrite(s2_req.ldpc, true, s2_winnerSSID, false);
                setStWrite(s2_req.stpc, true, s2_winnerSSID, false);
                if (s2_ssidIsSame) {
                    strictWriteData[0] = true;
                }
            }
        }

        if (valid_array.io_waddr[0] == valid_array.io_waddr[1]) {
            valid_array.io_wen[1] = false;
        }
        if (data_array.io_waddr[0] == data_array.io_waddr[1]) {
            data_array.io_wen[1] = false;
        }

        // Re-latch final write signals into valid_array / data_array dup regs
        valid_array.evalComb();
        data_array.evalComb();

        const auto& curStrict = strictArray_reg.read();
        for (size_t i = 0; i < DecodeWidth; ++i) {
            strictReadData_reg[i].update(curStrict[sReadAddr[i] & 0x3FFu], sReadEn[i]);
        }

        auto nextStrict = curStrict;
        if (strictClearTrigger) {
            nextStrict.fill(false);
        } else {
            for (size_t w = 0; w < 2; ++w) {
                if (strictWriteEn_reg[w].read()) {
                    nextStrict[strictWriteAddr_reg[w].read() & 0x3FFu] = strictWriteData_reg[w].read();
                }
            }
        }
        strictArray_reg.write(nextStrict);

        for (size_t w = 0; w < 2; ++w) {
            strictWriteEn_reg[w].write(data_array.io_wen[w]);
            strictWriteAddr_reg[w].update(static_cast<uint16_t>(data_array.io_waddr[w] & 0x3FFu), data_array.io_wen[w]);
            strictWriteData_reg[w].update(strictWriteData[w], data_array.io_wen[w]);
        }
    }

    void posedge() {
        valid_array.posedge();
        data_array.posedge();
        strictArray_reg.posedge();
        for (auto& r : strictReadData_reg) r.posedge();
        resetCounter_reg.posedge();
        resetStepCounter_reg.posedge();
        state_reg.posedge();
        lvpred_timeout_d1_reg.posedge();
        s1_valid_reg.posedge();
        s1_req_reg.posedge();
        s2_valid_reg.posedge();
        s2_req_reg.posedge();
        s2_loadAssigned_reg.posedge();
        s2_storeAssigned_reg.posedge();
        s2_loadOldSSID_reg.posedge();
        s2_storeOldSSID_reg.posedge();
        s2_loadStrict_reg.posedge();
        strictResetCounter_reg.posedge();
        for (size_t w = 0; w < 2; ++w) {
            strictWriteEn_reg[w].posedge();
            strictWriteAddr_reg[w].posedge();
            strictWriteData_reg[w].posedge();
        }
    }
};

/**
 * 1:1 LFST matching rtl/src/main/scala/xiangshan/mem/mdp/StoreSet.scala
 * Parameters.scala: LFSTSize=64, LFSTWidth=2, StaExuCnt=2
 */
class LFST {
public:
    static constexpr size_t LFSTSize = 64;
    static constexpr size_t LFSTWidth = 2;
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t StaExuCnt = 2;

    Valid<RtlRedirect> io_redirect{};
    std::array<Valid<LFSTReq>, RenameWidth> io_req{};
    std::array<Valid<LFSTResp>, RenameWidth> io_resp{};
    std::array<Valid<StoreUnitToLFST>, StaExuCnt> io_storeIssue{};
    CustomCSRCtrl io_csrCtrl{};

    Reg<std::array<std::array<bool, LFSTWidth>, LFSTSize>> validVec_reg{};
    Reg<std::array<std::array<RobPtr, LFSTWidth>, LFSTSize>> robIdxVec_reg{};
    Reg<std::array<uint8_t, LFSTSize>> allocPtr_reg{};
    Reg<bool> redirectFire_d1_reg{false};

    void reset() {
        validVec_reg.reset();
        robIdxVec_reg.reset();
        allocPtr_reg.reset();
        redirectFire_d1_reg.reset();
        io_redirect = Valid<RtlRedirect>{};
        io_req.fill(Valid<LFSTReq>{});
        io_resp.fill(Valid<LFSTResp>{});
        io_storeIssue.fill(Valid<StoreUnitToLFST>{});
        io_csrCtrl = CustomCSRCtrl{};
    }

    void evalComb() {
        const auto& validVec = validVec_reg.read();
        const auto& robIdxVec = robIdxVec_reg.read();
        const auto& allocPtr = allocPtr_reg.read();

        std::array<bool, LFSTSize> setValid{};
        for (size_t s = 0; s < LFSTSize; ++s) {
            bool v = false;
            for (size_t w = 0; w < LFSTWidth; ++w) v = v || validVec[s][w];
            setValid[s] = v;
        }

        // Combinational lookup for Dispatch
        for (size_t i = 0; i < RenameWidth; ++i) {
            const auto& rq = io_req[i];
            uint8_t ssid = rq.bits.ssid & 0x3Fu;
            io_resp[i].valid = rq.valid;

            bool hitInBundle = false;
            uint32_t bundleHitCnt = 0;
            RobPtr bundleRobIdx{};
            for (size_t j = 0; j < i; ++j) {
                bool hit = io_req[j].valid && io_req[j].bits.isstore &&
                           ((io_req[j].bits.ssid & 0x3Fu) == ssid);
                if (hit) {
                    hitInBundle = true;
                    bundleRobIdx = io_req[j].bits.robIdx; // last matching j wins per Chisel when()
                    ++bundleHitCnt;
                }
            }

            io_resp[i].bits.shouldWait =
                (((setValid[ssid] || hitInBundle) &&
                  rq.valid &&
                  (!rq.bits.isstore || io_csrCtrl.storeset_wait_store)) &&
                 !io_csrCtrl.lvpred_disable) ||
                io_csrCtrl.no_spec_load;

            uint8_t lastSlot = static_cast<uint8_t>((allocPtr[ssid] - 1u) & (LFSTWidth - 1));
            io_resp[i].bits.robIdx = hitInBundle ? bundleRobIdx : robIdxVec[ssid][lastSlot];

            uint32_t tblCnt = 0;
            for (size_t w = 0; w < LFSTWidth; ++w) {
                if (validVec[ssid][w]) ++tblCnt;
            }
            uint32_t cntMask = (i < 4u) ? 0x3u : 0x7u;
            bool gt1 = ((tblCnt + bundleHitCnt) & cntMask) > 1u;
            io_resp[i].bits.strictShouldWait = rq.valid && !rq.bits.isstore && gt1;
        }

        // Sequential updates matching Chisel last-assignment order in StoreSet.scala
        auto nextValid = validVec;
        auto nextRobIdx = robIdxVec;
        auto nextAllocPtr = allocPtr;

        // 1. Store issue clears matching robIdx.value
        for (size_t p = 0; p < StaExuCnt; ++p) {
            if (io_storeIssue[p].valid && io_storeIssue[p].bits.storeSetHit) {
                uint8_t ssid = io_storeIssue[p].bits.ssid & 0x3Fu;
                for (size_t w = 0; w < LFSTWidth; ++w) {
                    if (io_storeIssue[p].bits.robIdx.value == robIdxVec[ssid][w].value) {
                        nextValid[ssid][w] = false;
                    }
                }
            }
        }

        // 2. Dispatched stores allocate at current allocPtr(waddr) (Chisel Reg semantics!)
        for (size_t i = 0; i < RenameWidth; ++i) {
            if (io_req[i].valid && io_req[i].bits.isstore) {
                uint8_t waddr = io_req[i].bits.ssid & 0x3Fu;
                uint8_t wptr = allocPtr[waddr] & (LFSTWidth - 1);
                nextAllocPtr[waddr] = static_cast<uint8_t>((allocPtr[waddr] + 1u) & (LFSTWidth - 1));
                nextValid[waddr][wptr] = true;
                nextRobIdx[waddr][wptr] = io_req[i].bits.robIdx;
            }
        }

        // 3. Redirect squashes flushed stores (reads current validVec & robIdxVec)
        if (io_redirect.valid) {
            for (size_t s = 0; s < LFSTSize; ++s) {
                for (size_t w = 0; w < LFSTWidth; ++w) {
                    if (validVec[s][w] && io_redirect.bits.needFlush(robIdxVec[s][w])) {
                        nextValid[s][w] = false;
                    }
                }
            }
        }

        // 4. RegNext(io.redirect.fire) recovers allocPtr
        if (redirectFire_d1_reg.read()) {
            for (size_t s = 0; s < LFSTSize; ++s) {
                for (size_t w = 0; w < LFSTWidth; ++w) {
                    uint8_t chk = static_cast<uint8_t>((allocPtr[s] + w + 1u) & (LFSTWidth - 1));
                    if (!validVec[s][chk]) {
                        nextAllocPtr[s] = chk;
                    }
                }
            }
        }

        validVec_reg.write(nextValid);
        robIdxVec_reg.write(nextRobIdx);
        allocPtr_reg.write(nextAllocPtr);
        redirectFire_d1_reg.write(io_redirect.valid);
    }

    void posedge() {
        validVec_reg.posedge();
        robIdxVec_reg.posedge();
        allocPtr_reg.posedge();
        redirectFire_d1_reg.posedge();
    }
};

/**
 * 1:1 MemCtrl matching rtl/src/main/scala/xiangshan/backend/ctrlblock/MemCtrl.scala
 */
class MemCtrl {
public:
    static constexpr size_t DecodeWidth = DefaultConfigParams::DecodeWidth;
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t StaExuCnt = 2;

    Valid<RtlRedirect> io_redirect{};
    CustomCSRCtrl io_csrCtrl{};
    std::array<Valid<StoreUnitToLFST>, StaExuCnt> io_stIn{};
    MemPredUpdateReq io_memPredUpdate{};
    std::array<bool, DecodeWidth> io_mdpFoldPcVecVld{};
    std::array<uint16_t, DecodeWidth> io_mdpFlodPcVec{};

    std::array<Valid<LFSTReq>, RenameWidth> io_lfstReq{};
    std::array<Valid<LFSTResp>, RenameWidth> io_lfstResp{};
    std::array<SSITEntry, RenameWidth> io_ssit2Rename{};

    SSIT ssit{};
    LFST lfst{};

    Reg<MemPredUpdateReq> update_d1_reg{};
    Reg<CustomCSRCtrl> csrCtrl_ssit_d1_reg{};
    Reg<CustomCSRCtrl> csrCtrl_lfst_d1_reg{};
    Reg<Valid<RtlRedirect>> redirect_d1_reg{};
    std::array<Reg<Valid<StoreUnitToLFST>>, StaExuCnt> stIn_d1_reg{};

    void reset() {
        ssit.reset();
        lfst.reset();
        update_d1_reg.reset();
        csrCtrl_ssit_d1_reg.reset();
        csrCtrl_lfst_d1_reg.reset();
        redirect_d1_reg.reset();
        for (auto& r : stIn_d1_reg) r.reset();

        io_redirect = Valid<RtlRedirect>{};
        io_csrCtrl = CustomCSRCtrl{};
        io_stIn.fill(Valid<StoreUnitToLFST>{});
        io_memPredUpdate = MemPredUpdateReq{};
        io_mdpFoldPcVecVld.fill(false);
        io_mdpFlodPcVec.fill(0);
        io_lfstReq.fill(Valid<LFSTReq>{});
        io_lfstResp.fill(Valid<LFSTResp>{});
        io_ssit2Rename.fill(SSITEntry{});
    }

    void evalComb() {
        ssit.io_update = update_d1_reg.read();
        ssit.io_csrCtrl = csrCtrl_ssit_d1_reg.read();
        ssit.io_ren = io_mdpFoldPcVecVld;
        ssit.io_raddr = io_mdpFlodPcVec;
        ssit.evalComb();
        io_ssit2Rename = ssit.io_rdata;

        lfst.io_redirect = redirect_d1_reg.read();
        for (size_t i = 0; i < StaExuCnt; ++i) {
            lfst.io_storeIssue[i] = stIn_d1_reg[i].read();
        }
        lfst.io_csrCtrl = csrCtrl_lfst_d1_reg.read();
        lfst.io_req = io_lfstReq;
        lfst.evalComb();
        io_lfstResp = lfst.io_resp;

        update_d1_reg.write(io_memPredUpdate);
        csrCtrl_ssit_d1_reg.write(io_csrCtrl);
        csrCtrl_lfst_d1_reg.write(io_csrCtrl);
        redirect_d1_reg.write(io_redirect);
        for (size_t i = 0; i < StaExuCnt; ++i) {
            stIn_d1_reg[i].write(io_stIn[i]);
        }
    }

    void posedge() {
        ssit.posedge();
        lfst.posedge();
        update_d1_reg.posedge();
        csrCtrl_ssit_d1_reg.posedge();
        csrCtrl_lfst_d1_reg.posedge();
        redirect_d1_reg.posedge();
        for (auto& r : stIn_d1_reg) r.posedge();
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_CTRLBLOCK_MEM_CTRL_HH__
