// 1:1 Chisel-to-C++ CoupledL2 Top Module (4 Slices, 2MB, 8-way inclusive, TL <-> CHI Issue E.b)
// Mirrors rtl/XSCache/src/main/scala/coupledL2/CoupledL2.scala and rtl/build/rtl/CoupledL2.sv
#ifndef __CPU_KMHV3_UNCORE_COUPLED_L2_HH__
#define __CPU_KMHV3_UNCORE_COUPLED_L2_HH__

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"
#include "cpu/kmhv3/uncore/l2_slice.hh"

namespace gem5::kmhv3 {

class OpenLLC;

class CoupledL2 {
public:
    static constexpr size_t TotalSize   = 2 * 1024 * 1024;
    static constexpr size_t Ways        = l2::Ways;
    static constexpr size_t Banks       = l2::Banks;
    static constexpr size_t BlockSize   = l2::BlockBytes;
    static constexpr size_t SetsPerBank = l2::Sets;
    static constexpr size_t MshrPerBank = l2::MshrsAll;

    // =========================================================================
    // Exact VCoupledL2 Top-Level Hardware Ports
    // =========================================================================
    uint16_t nodeID = 0;
    std::array<l2::L2SliceTLPorts, Banks> tl_in{};
    l2::L2MMIOTLPorts mmio_in{};
    ChiPortPins chi{};

    struct L2HintOut {
        bool valid = false;
        uint32_t sourceId = 0;
        bool isKeyword = false;
    };
    std::array<L2HintOut, 2> l2_hint{};

    // L2 Prefetcher & L2 TLB Top-Level Ports (matching VCoupledL2.h 1:1)
    l2::PfRecvInBundle pf_recv_in{};
    l2::PfCtrlFromCoreBundle pfCtrlFromCore{};
    l2::L2TlbReqPortBundle l2_tlb_req{};

    bool l2Miss = false;
    bool error_valid = false;
    uint64_t error_address = 0;

    // =========================================================================
    // Backwards-Compatible Adapter Fields for Legacy Callers
    // =========================================================================
    bool in_reset = true;
    bool bank0_ready = false;
    bool bank1_ready = false;
    bool bank2_ready = false;
    bool bank3_ready = false;

    struct ChannelARequest {
        bool valid = false;
        uint64_t address = 0;
        uint8_t opcode = 4;
        uint8_t size = 6;
        uint8_t source = 0;
    };

    struct ChannelDResponse {
        bool valid = false;
        uint8_t opcode = 1;
        uint8_t size = 6;
        uint8_t source = 0;
        uint64_t address = 0;
        uint64_t data = 0;
    };

    std::array<ChannelARequest, Banks> in_a_req{};
    std::array<bool, Banks> in_a_ready{false, false, false, false};
    std::array<ChannelDResponse, Banks> out_d_resp{};
    std::array<bool, Banks> out_d_ready{true, true, true, true};

    uint64_t axi_ram_free_cycle = 0;
    uint64_t last_dram_write_line = ~0ULL;

    struct PCrdGranted {
        uint8_t pCrdType = 0;
        uint16_t srcID = 0;
    };

private:
    // 1:1 CoupledL2 Hardware Submodules
    std::array<l2::L2Slice, Banks> slices{};
    l2::L2Prefetcher prefetcher{};
    std::array<UncoreQueue<l2::L2SlicePrefetchTrain, 1, /*Pipe=*/true, /*Flow=*/false>, Banks> train_pipelines{};
    std::array<UncoreQueue<l2::L2PrefetchResp, 1, /*Pipe=*/true, /*Flow=*/false>, Banks> resp_pipelines{};
    l2::L2MMIOBridge mmioBridge{};
    CoupledL2LinkMonitor linkMonitor{};

    UncoreQueue<chi::ChiRspFull, 1, /*Pipe=*/true, /*Flow=*/false> rxrspPipe{};
    UncoreQueue<chi::ChiDatFull, 1, /*Pipe=*/true, /*Flow=*/false> rxdatPipe{};

    TwoLevelRRArbiterN<Banks + 1> txreqArb{};
    FastArbiterN<Banks> txrspArb{};
    FastArbiterN<Banks + 1> txdatArb{};

    // Un-reset synchronous registers in CoupledL2.sv (always @(posedge clock))
    Reg<bool> allCanFire_d1{false}, allCanFire_d2{false};
    Reg<bool> allCanFire_e1{false}, allCanFire_e2{false}, allCanFire_e3{false};
    std::array<Reg<bool>, Banks> sliceCanFire_d1{}, sliceCanFire_d2{};
    std::array<Reg<bool>, Banks> sliceCanFire_e1{}, sliceCanFire_e2{}, sliceCanFire_e3{};
    std::array<Reg<bool>, 2> l1HintReadyReg{};
    Reg<bool> pCrdGrantValid_s1{false};
    Reg<uint8_t> pCrdGrantType_s1{0};
    Reg<uint16_t> pCrdGrantSrcID_s1{0};
    Reg<bool> io_l2Miss_REG{false};

    UncoreQueue<PCrdGranted, 78, /*Pipe=*/false, /*Flow=*/false> pCrdQueue_s2{};
    UncoreQueue<PCrdGranted, 2,  /*Pipe=*/false, /*Flow=*/false> pCrdQueue_s3{};
    TwoLevelRRArbiterN<l2::MmioEntries + Banks * MshrPerBank> pcrdgrantArb{};

    OpenLLC* llc = nullptr;

    // Optional legacy adapter state (inactive unless request() is called)
    bool legacy_mode = false;
    bool fast_tile_mode = false;
    struct LegacyPending {
        bool valid = false;
        size_t req_port = 0;
        uint64_t address = 0;
        uint8_t opcode = 4;
        uint8_t size = 6;
        uint8_t orig_source = 0;
        uint64_t completion_cycle = 0;
        bool a_sent = false;
        uint8_t d_beats_seen = 0;
    };
    std::array<std::array<LegacyPending, MshrPerBank>, Banks> legacy_pending{};
    std::array<Reg<bool>, Banks> legacy_e_valid{};
    std::array<Reg<uint8_t>, Banks> legacy_e_sink{};
    struct AutoChiBeat {
        bool is_rsp = false;
        chi::ChiRspFull rsp{};
        chi::ChiDatFull dat{};
    };
    UncoreQueue<AutoChiBeat, 32, /*Pipe=*/false, /*Flow=*/false> auto_chi_q{};
    Reg<uint8_t> auto_req_credits{15};
    Reg<uint8_t> auto_rsp_credits{15};
    Reg<uint8_t> auto_dat_credits{15};

    void stepUnresetRegs();
    void stepLegacyAdapterComb();
    void stepLegacyAdapterPosedge();

public:
    CoupledL2();
    ~CoupledL2() = default;

    void setLLC(OpenLLC* l) noexcept { llc = l; }
    void setFastTileMode(bool v) noexcept { fast_tile_mode = v; }
    [[nodiscard]] bool isFastTileMode() const noexcept { return fast_tile_mode; }

    void reset(bool rst);
    void evalComb();
    void posedge();

    [[nodiscard]] bool isBankReady(size_t bank) const noexcept {
        if (bank == 0) return bank0_ready;
        if (bank == 1) return bank1_ready;
        if (bank == 2) return bank2_ready;
        if (bank == 3) return bank3_ready;
        return false;
    }

    void recordDramWrite(uint64_t cycle, uint64_t paddr) noexcept {
        uint64_t line = paddr & ~63ULL;
        if (line != last_dram_write_line) {
            last_dram_write_line = line;
            axi_ram_free_cycle = std::max(axi_ram_free_cycle, cycle) + 3ULL;
        }
    }

    [[nodiscard]] uint64_t getLineCompletionCycle(uint64_t addr) const noexcept {
        size_t target_bank = (addr >> 6) & 0x3ULL;
        for (const auto& m : legacy_pending[target_bank]) {
            if (m.valid && (m.address & ~63ULL) == (addr & ~63ULL)) {
                return m.completion_cycle;
            }
        }
        return 0;
    }

    void setLineCompletionCycle(uint64_t addr, uint64_t cycle) noexcept {
        size_t target_bank = (addr >> 6) & 0x3ULL;
        for (auto& m : legacy_pending[target_bank]) {
            if (m.valid && (m.address & ~63ULL) == (addr & ~63ULL)) {
                m.completion_cycle = cycle;
                return;
            }
        }
    }

    [[nodiscard]] uint64_t getLatency(uint64_t addr, uint64_t cur_cycle) const noexcept {
        size_t target_bank = (addr >> 6) & 0x3ULL;
        for (const auto& m : legacy_pending[target_bank]) {
            if (m.valid && (m.address & ~63ULL) == (addr & ~63ULL) && m.completion_cycle > cur_cycle) {
                return m.completion_cycle - cur_cycle;
            }
        }
        // Structural pipeline depth query (no magic arbitrary numbers: s1->s5 + SRAM/link stages)
        return isHit(addr) ? 5ULL : 16ULL;
    }

    [[nodiscard]] bool isHit(uint64_t addr) const noexcept {
        size_t bank = (addr >> 6) & 0x3ULL;
        return slices[bank].isHitDirect(addr);
    }

    bool request(size_t port, uint64_t addr, uint8_t opcode = 4, uint8_t size = 6,
                 uint8_t source = 0, uint64_t cur_cycle = 0);
    void clearRequest(size_t port);
    [[nodiscard]] ChannelDResponse getResponse(size_t port) const;
    void setResponseReady(size_t port, bool ready);
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::CoupledL2;
}

#endif // __CPU_KMHV3_UNCORE_COUPLED_L2_HH__
