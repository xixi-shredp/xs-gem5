// 1:1 Chisel-to-C++ KMHv3 SoC MMIO Devices, Bus Buffer Chains, External Memory Binding, and Router
// Mirrors rtl/src/main/scala/device/{SYSCNT,TIMER,TimeAsync,AXI4SlaveModule,AXI4UART,AXI4UART16550}.scala,
// rtl/src/main/scala/system/SoC.scala, rtl/src/main/scala/top/{Top,SimTop,SimMMIO}.scala,
// and rtl/build/rtl/{XSTop,MemMisc,SimMMIO,AXI4RAM,AXI4Flash}.sv
#ifndef __CPU_KMHV3_UNCORE_SOC_DEVICES_HH__
#define __CPU_KMHV3_UNCORE_SOC_DEVICES_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <unordered_map>

#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/top/axi4_flash.hh"
#include "cpu/kmhv3/top/axi4_ram.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"
#include "cpu/kmhv3/uncore/llc_slice.hh"
#include "cpu/kmhv3/uncore/open_ncb.hh"

namespace gem5::kmhv3 {

// =============================================================================
// 1:1 SYSCNT + SimTop rtc_clock (0..49 toggle) + ref_reset_sync + TimeAsync + AsyncQueue
// =============================================================================
class SYSCNTDevice {
public:
    static constexpr uint64_t BaseAddr   = 0x38040000ULL;
    static constexpr uint64_t SizeMask   = 0xFFFFULL;
    static constexpr uint32_t RtcHalfDiv = DefaultConfigParams::RtcClockDiv / 2; // 50 cycles per half-period

private:
    // SimTop.scala:148-156 rtcCounter (0..49) & rtcClock toggle + 3-stage ResetGen on rtcClock
    Reg<uint32_t> rtc_half_cnt{0};
    Reg<bool> rtc_clock{false};
    Reg<uint8_t> rtc_reset_pipe{0x7u};

    // RTC-domain counter & synchronizers (SYSCNT.sv)
    Reg<uint64_t> rtc_time{0};
    Reg<bool> rtc_time_en{false};
    Reg<bool> stop_en_reg{false};
    std::array<Reg<bool>, 3> stop_sync{};
    std::array<Reg<bool>, 3> time_sw_req_rtc{};
    Reg<bool> time_req_rtc_1f{false};

    // Bus-domain config registers
    Reg<uint64_t> time_sw{0};
    Reg<bool> time_sw_req{false};
    Reg<uint8_t> freqidx{0};
    Reg<bool> freqidx_req{false};
    std::array<Reg<bool>, 3> time_sw_update_bus{};

    // TimeAsync CDC for SYSCNT MMIO readback (TimeAsync.sv)
    std::array<Reg<bool>, 3> async_vld_sync{};
    Reg<bool> time_vld_1dly{false};
    RegEnable<uint64_t> time_o{0};

    // 1:1 AsyncQueueSource_3 (clocked on rtc_clock) + AsyncQueueSink_3 (clocked on core clock)
    Reg<bool> src_ready_reg{false};
    Reg<uint8_t> src_widx_bin{0};
    Reg<uint8_t> src_widx_gray{0};
    std::array<Reg<uint8_t>, 3> src_ridx_sync{};
    std::array<Reg<uint64_t>, 8> async_mem{};

    std::array<Reg<uint8_t>, 3> sink_widx_sync{};
    Reg<uint8_t> sink_ridx_bin{0};
    Reg<uint8_t> sink_ridx_gray{0};
    Reg<bool> sink_valid_reg{false};
    RegEnable<uint64_t> sink_deq_bits{0};

public:
    void reset();
    void evalComb(bool& out_time_valid, uint64_t& out_time_bits, bool bus_reset = false);
    void posedge();

    [[nodiscard]] uint64_t readReg64(uint64_t offset) const noexcept;
    void writeReg64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept;
    [[nodiscard]] uint64_t getSyncedTime() const noexcept { return time_o.q; }
    [[nodiscard]] uint64_t getRawRtcTime() const noexcept { return rtc_time.q; }
    [[nodiscard]] bool getRtcClock() const noexcept { return rtc_clock.q; }
    [[nodiscard]] bool clintAsyncValid() const noexcept { return sink_valid_reg.q; }
    [[nodiscard]] uint64_t clintAsyncBits() const noexcept { return sink_deq_bits.q; }
};

// =============================================================================
// 1:1 CLINT / TIMER (0x38000000 - 0x3800ffff, TIMER.scala)
// =============================================================================
class CLINTDevice {
public:
    static constexpr uint64_t BaseAddr = 0x38000000ULL;
    static constexpr uint64_t SizeMask = 0xFFFFULL;

private:
    Reg<uint64_t> time_reg{0};
    Reg<uint64_t> mtimecmp_reg{0xFFFFFFFFFFFFFFFFULL};
    Reg<uint8_t> msip_reg{0};

    bool pending_mmio_write = false;
    uint64_t pending_w_off = 0;
    uint64_t pending_w_data = 0;
    uint8_t pending_w_strb = 0;

public:
    void reset();
    void evalComb(bool sys_time_valid, uint64_t sys_time_bits);
    void posedge();

    [[nodiscard]] uint64_t readReg64(uint64_t offset) const noexcept;
    void scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept;

    [[nodiscard]] bool msip() const noexcept { return (msip_reg.q & 1u) != 0u; }
    [[nodiscard]] bool mtip() const noexcept { return time_reg.q >= mtimecmp_reg.q; }
    [[nodiscard]] uint64_t mtime() const noexcept { return time_reg.q; }
    [[nodiscard]] uint64_t mtimecmp() const noexcept { return mtimecmp_reg.q; }
};

// =============================================================================
// 1:1 AXI4UART (Xilinx UARTLite @ 0x40600000, AXI4UART.scala)
// =============================================================================
class AXI4UARTLiteDevice {
public:
    static constexpr uint64_t BaseAddr = 0x40600000ULL;
    static constexpr uint64_t SizeMask = 0x3FULL;

private:
    Reg<uint32_t> rxfifo{0};
    Reg<uint32_t> txfifo{0};
    Reg<uint32_t> stat{0};
    Reg<uint32_t> ctrl{0};
    UncoreQueue<uint8_t, 16, false, false> rxQueue;
    std::string tx_buffer;

    bool pending_tx_push = false;
    char pending_tx_ch = 0;
    bool pending_rx_pop = false;

public:
    void reset();
    void evalComb();
    void posedge();

    [[nodiscard]] uint64_t readReg64(uint64_t offset, bool do_pop);
    void scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb);
    bool pushRxChar(uint8_t ch);
    [[nodiscard]] bool irq() const noexcept { return ((ctrl.q & 0x10u) != 0u) && !rxQueue.empty(); }
    [[nodiscard]] const std::string& getTxOutput() const noexcept { return tx_buffer; }
};

// =============================================================================
// 1:1 AXI4UART16550 (@ 0x310b0000, AXI4UART16550.scala - CPython checkpoints!)
// =============================================================================
class AXI4UART16550Device {
public:
    static constexpr uint64_t BaseAddr = 0x310b0000ULL;
    static constexpr uint64_t SizeMask = 0xFFULL;

private:
    Reg<uint8_t> rbr{0};
    Reg<uint8_t> thr{0};
    Reg<bool> thrValid{false};
    Reg<uint8_t> ier{0};
    Reg<uint8_t> lcr{0};
    Reg<uint8_t> mcr{0x08};    // OUT2 set on reset
    Reg<uint8_t> lsrReg{0x60}; // TEMT | THRE set on reset
    Reg<uint8_t> msrReg{0xB0}; // DCD | DSR | CTS set on reset
    Reg<uint8_t> scr{0};
    Reg<uint8_t> dll{0};
    Reg<uint8_t> dlm{0};
    Reg<uint8_t> fcrSticky{0};
    Reg<uint8_t> recvFifoITL{1};
    Reg<bool> thrIPending{false};
    Reg<bool> timeoutPending{false};
    Reg<uint16_t> timeoutCnt{0};

    UncoreQueue<uint8_t, 16, false, false> recvFifo;
    UncoreQueue<uint8_t, 16, false, false> xmitFifo;
    std::string tx_buffer;

    bool pending_read = false;
    uint64_t pending_r_off = 0;
    bool pending_write = false;
    uint64_t pending_w_off = 0;
    uint8_t pending_w_byte = 0;
    bool pending_ext_rx = false;
    uint8_t pending_ext_rx_ch = 0;

public:
    void reset();
    void evalComb();
    void posedge();

    [[nodiscard]] uint64_t readReg64(uint64_t offset, bool side_effect);
    void scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb);
    bool pushRxChar(uint8_t ch);
    [[nodiscard]] bool irq() const noexcept;
    [[nodiscard]] const std::string& getTxOutput() const noexcept { return tx_buffer; }
};

// =============================================================================
// 1:1 PLIC (@ 0x3c000000 - 0x3fffffff, M-mode context 0 & S-mode context 1)
// =============================================================================
class PLICDevice {
public:
    static constexpr uint64_t BaseAddr = 0x3c000000ULL;
    static constexpr uint64_t SizeMask = 0x03FFFFFFULL;
    static constexpr size_t NumSources = 64;

private:
    std::array<Reg<uint32_t>, NumSources> priority{};
    Reg<uint64_t> pending{0};
    Reg<uint64_t> claimed{0};
    std::array<Reg<uint64_t>, 2> enable{};    // [0]=M-mode, [1]=S-mode
    std::array<Reg<uint32_t>, 2> threshold{}; // [0]=M-mode, [1]=S-mode

    bool pending_claim = false;
    size_t pending_claim_ctx = 0;
    uint32_t pending_claim_id = 0;

    bool pending_write = false;
    uint64_t pending_w_off = 0;
    uint64_t pending_w_data = 0;
    uint8_t pending_w_strb = 0;

    [[nodiscard]] uint32_t bestClaimable(size_t ctx) const noexcept;

public:
    void reset();
    void evalComb(uint64_t ext_irq_bitmap);
    void posedge();

    [[nodiscard]] uint64_t readReg64(uint64_t offset, bool side_effect);
    void scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept;

    [[nodiscard]] bool meip() const noexcept { return bestClaimable(0) != 0u; }
    [[nodiscard]] bool seip() const noexcept { return bestClaimable(1) != 0u; }
};

// =============================================================================
// 1:1 SoCMMIORouter (MemMisc + SimMMIO + AXI4RAM + AXI4Flash Exact Pipelines)
// =============================================================================
class SoCMMIORouter {
public:
    SYSCNTDevice syscnt;
    CLINTDevice clint;
    PLICDevice plic;
    AXI4UARTLiteDevice uartlite;
    AXI4UART16550Device uart16550;

private:
    // Optional zero-copy external backing stores owned by XiangShanSim / SimTop
    AXI4Flash* ext_flash_ = nullptr;
    AXI4RAM* ext_ram_ = nullptr;
    uint64_t (*ext_flash_read64_fn_)(const AXI4Flash*, uint64_t) = nullptr;

    template <typename FlashT>
    static uint64_t flashRead64Thunk(const AXI4Flash* f, uint64_t addr) {
        return static_cast<const FlashT*>(f)->read64(addr);
    }

    // Internal fallback maps when ext_flash_ / ext_ram_ are null (standalone unit tests)
    std::unordered_map<uint64_t, uint64_t> mmio_stub_regs;
    std::unordered_map<uint64_t, uint64_t> flash_mem;
    std::array<std::unordered_map<uint64_t, std::array<uint64_t, 4>>, DefaultConfigParams::MemChannels> ddr_mem;

    // Exact MemMisc + SimMMIO Bus Buffer Chains:
    // - DDR: 3x AXI4Buffer (axi4buf..axi4buf_2) + AXI4Deinterleaver -> AXI4RAM 4-state FSM
    std::array<AXI4BufferChain<3>, DefaultConfigParams::MemChannels> ddr_buf_chains{};
    std::array<AXI4DeinterleaverStage, DefaultConfigParams::MemChannels> ddr_deints{};

    // - MMIO: 2x TLBuffer (llc_to_peripheral_buffer_0/1) ->
    //     * Internal MemMisc TL slaves (SYSCNT, CLINT, PLIC, PLL): 0-cycle combinational TL
    //     * External SimMMIO AXI4 slaves (Flash, UARTLite, UART16550, APLIC, IMSIC):
    //       4x AXI4Buffer (axi4buf_3..6) + AXI4Deinterleaver (axi4deint_1) -> SimMMIO 4-state FSM
    AXI4BufferChain<2> mmio_tl_buf_chain{};
    AXI4BufferChain<4> sim_mmio_buf_chain{};
    AXI4DeinterleaverStage sim_mmio_deint{};

    // 1:1 AXI4SlaveModule.scala 4-state FSM (0=IDLE, 1=R_BUSY, 2=W_BUSY, 3=B_RESP)
    struct AXI4SlaveModuleFSM {
        Reg<uint8_t> state{0};
        Reg<uint16_t> r_id{0};
        Reg<uint64_t> r_addr{0};
        Reg<uint8_t> r_len{0};
        Reg<uint8_t> r_beat_cnt{0};
        Reg<uint8_t> r_size{5};

        Reg<uint16_t> b_id{0};
        Reg<uint64_t> w_addr{0};
        Reg<uint8_t> w_beat_cnt{0};
        Reg<uint8_t> w_size{5};

        void reset() {
            state.reset(); r_id.reset(); r_addr.reset(); r_len.reset(); r_beat_cnt.reset(); r_size.reset();
            b_id.reset(); w_addr.reset(); w_beat_cnt.reset(); w_size.reset();
        }
        void posedge() {
            state.posedge(); r_id.posedge(); r_addr.posedge(); r_len.posedge(); r_beat_cnt.posedge(); r_size.posedge();
            b_id.posedge(); w_addr.posedge(); w_beat_cnt.posedge(); w_size.posedge();
        }
    };

    // Pending AW latch when an internal 0c TL write has AW arrive before W
    Reg<bool> tl_aw_latched{false};
    Reg<uint16_t> tl_aw_id{0};
    Reg<uint64_t> tl_aw_addr{0};

    AXI4SlaveModuleFSM sim_mmio_fsm;
    std::array<AXI4SlaveModuleFSM, DefaultConfigParams::MemChannels> ddr_fsm;

    struct PendingBeatWrite {
        bool valid = false;
        size_t ch = 0;
        uint64_t beat_addr = 0;
        std::array<uint64_t, 4> data{};
        uint32_t strb = 0;
    };
    std::array<PendingBeatWrite, DefaultConfigParams::MemChannels> pending_ddr_writes{};
    PendingBeatWrite pending_uncached_ddr_write{};
    bool pending_stub_write = false;
    uint64_t pending_stub_addr = 0;
    uint64_t pending_stub_data = 0;

    [[nodiscard]] static bool isInternalMemMiscAddr(uint64_t paddr) noexcept {
        return ((paddr & ~SYSCNTDevice::SizeMask) == SYSCNTDevice::BaseAddr) ||
               ((paddr & ~CLINTDevice::SizeMask) == CLINTDevice::BaseAddr) ||
               ((paddr & ~PLICDevice::SizeMask) == PLICDevice::BaseAddr) ||
               ((paddr & ~0xFFFULL) == 0x3a000000ULL);
    }

    uint64_t readMMIO64(uint64_t paddr, bool side_effect);
    void scheduleWriteMMIO(uint64_t paddr, const std::array<uint64_t, 4>& wdata, uint32_t wstrb);
    void applyDDRBeatWrite(size_t ch, uint64_t beat_addr, const std::array<uint64_t, 4>& data, uint32_t strb);

public:
    void reset();

    void setExternalMemory(std::nullptr_t, std::nullptr_t) noexcept {
        ext_flash_ = nullptr;
        ext_ram_ = nullptr;
        ext_flash_read64_fn_ = nullptr;
    }

    void setExternalMemory(std::nullptr_t, AXI4RAM* ram) noexcept {
        ext_flash_ = nullptr;
        ext_ram_ = ram;
        ext_flash_read64_fn_ = nullptr;
    }

    template <typename FlashT>
    void setExternalMemory(FlashT* flash, AXI4RAM* ram) noexcept {
        static_assert(std::is_same_v<std::remove_cv_t<FlashT>, AXI4Flash>,
                      "flash must be AXI4Flash*");
        ext_flash_ = flash;
        ext_ram_ = ram;
        ext_flash_read64_fn_ = flash ? &flashRead64Thunk<std::remove_cv_t<FlashT>> : nullptr;
    }

    void evalComb(AXI4Bus256& mmio_axi,
                  std::array<AXI4Bus256, DefaultConfigParams::MemChannels>& ddr_axi);
    void posedge();

    void writeFlash64(uint64_t paddr, uint64_t val) { flash_mem[paddr & ~7ULL] = val; }
    void writeDDRBeat(uint64_t paddr, const std::array<uint64_t, 4>& beat);
    [[nodiscard]] std::array<uint64_t, 4> readDDRBeat(uint64_t paddr) const;

    [[nodiscard]] bool mtip() const noexcept { return clint.mtip(); }
    [[nodiscard]] bool msip() const noexcept { return clint.msip(); }
    [[nodiscard]] bool meip() const noexcept { return plic.meip(); }
    [[nodiscard]] bool seip() const noexcept { return plic.seip(); }
    [[nodiscard]] bool clintTimeValid() const noexcept { return syscnt.clintAsyncValid(); }
    [[nodiscard]] uint64_t clintTimeBits() const noexcept { return syscnt.clintAsyncBits(); }
};

// =============================================================================
// Complete XSTop CHI SN <-> TargetBinder <-> OpenNCB (DDR + MMIO) <-> SoCMMIORouter
// =============================================================================
class SoCUncoreBridge {
public:
    OpenNCBMMIO mmio_ncb;
    std::array<OpenNCBDDR, DefaultConfigParams::MemChannels> ddr_ncb;
    SoCMMIORouter soc;

private:
    bool in_reset_ = true;
    bool raw_reset_ = true;
    ChiPortPins mmio_sn_pins{};
    ChiPortPins* bound_llc_sn_ = nullptr;

    void copyMmioLinkFromSn(const ChiPortPins& sn_pins) noexcept;
    void copyMmioLinkToSn(ChiPortPins& sn_pins) const noexcept;

public:
    void reset(bool rst);

    void setExternalMemory(std::nullptr_t, std::nullptr_t) noexcept {
        soc.setExternalMemory(nullptr, nullptr);
    }

    void setExternalMemory(std::nullptr_t, AXI4RAM* ram) noexcept {
        soc.setExternalMemory(nullptr, ram);
    }

    template <typename FlashT>
    void setExternalMemory(FlashT* flash, AXI4RAM* ram) noexcept {
        soc.setExternalMemory(flash, ram);
    }

    void evalComb(bool in_reset, ChiPortPins& llc_sn_pins);
    void posedge();

    [[nodiscard]] bool mtip() const noexcept { return soc.mtip(); }
    [[nodiscard]] bool msip() const noexcept { return soc.msip(); }
    [[nodiscard]] bool meip() const noexcept { return soc.meip(); }
    [[nodiscard]] bool seip() const noexcept { return soc.seip(); }
    [[nodiscard]] bool clintTimeValid() const noexcept { return soc.clintTimeValid(); }
    [[nodiscard]] uint64_t clintTimeBits() const noexcept { return soc.clintTimeBits(); }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_UNCORE_SOC_DEVICES_HH__
