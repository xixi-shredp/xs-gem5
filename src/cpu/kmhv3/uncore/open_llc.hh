// 1:1 Chisel-to-C++ OpenLLC + XSTop TargetBinder Module (4 Slices, 16MB, 16-way, CHI Issue E.b)
// Mirrors rtl/XSCache/src/main/scala/openLLC/{OpenLLC.scala,utils/CHIXbar.scala,utils/TargetBinder.scala}
#ifndef __CPU_KMHV3_UNCORE_OPEN_LLC_HH__
#define __CPU_KMHV3_UNCORE_OPEN_LLC_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"
#include "cpu/kmhv3/uncore/llc_slice.hh"

namespace gem5::kmhv3 {

class OpenLLC {
public:
    static constexpr size_t TotalSize   = 16 * 1024 * 1024;
    static constexpr size_t Ways        = llc::Ways;
    static constexpr size_t Banks       = llc::Banks;
    static constexpr size_t BlockSize   = 64;
    static constexpr size_t SetsPerBank = llc::Sets;

    uint16_t nodeID = 2; // NumCores * 2 in XSTop.sv
    ChiPortPins rn{};    // Faces CoupledL2 (XSTile.chi)
    ChiPortPins sn{};    // Faces OpenNCB (DDR) + sn.mmio_* (OpenNCB_1 MMIO)
    bool l3Miss = false;

private:
    bool in_reset = true;
    bool chi_ready = false;
    size_t reset_scan_idx = 0;

    // XSTop.sv TargetBinder: ReceiverLinkMonitor (4 credits) + SAM + 2x TransmitterLinkMonitor (15 credits)
    llc::ReceiverLinkMonitor tb_rx_mon;
    llc::TransmitterLinkMonitor tb_llc_tx_mon;  // Port 0 -> OpenLLC (tgtID = 2, addr >= 0x80000000)
    llc::TransmitterLinkMonitor tb_mmio_tx_mon; // Port 1 -> OpenNCB_1 (tgtID = 1, addr < 0x80000000)
    FastArbiterN<2> tb_snp_arb;
    FastArbiterN<2> tb_rsp_arb;
    FastArbiterN<2> tb_dat_arb;

    ChiPortPins llc_rn_pins{};
    ChiPortPins mmio_out_pins{};

    // OpenLLC core (OpenLLC.scala)
    llc::RNLinkMonitor rnLinkMonitor;
    llc::SNLinkMonitor snLinkMonitor;
    std::array<llc::OpenLLCSlice, Banks> slices{};

    // RNXbar & SNXbar FastArbiters
    FastArbiterN<Banks> rnRxRspArb;
    FastArbiterN<Banks> rnRxDatArb;
    FastArbiterN<Banks> rnRxSnpArb;
    std::array<Reg<uint8_t>, Banks> xbar_snp_masks{};
    std::array<Reg<bool>, Banks> xbar_snp_valid{};
    std::array<Reg<chi::ChiSnpFull>, Banks> xbar_snp_bits{};
    FastArbiterN<Banks> snTxReqArb;
    FastArbiterN<Banks> snTxDatArb;

    Reg<bool> l3Miss_reg{false};

    void syncMmioFromSn() noexcept;
    void syncMmioToSn() noexcept;
    void syncInternalLlcLink() noexcept;

public:
    OpenLLC();
    ~OpenLLC() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    [[nodiscard]] bool isReady() const noexcept { return !in_reset; }
    [[nodiscard]] bool isChiReady() const noexcept { return chi_ready; }
    [[nodiscard]] size_t getScanIdx() const noexcept { return reset_scan_idx; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::OpenLLC;
}

#endif // __CPU_KMHV3_UNCORE_OPEN_LLC_HH__
