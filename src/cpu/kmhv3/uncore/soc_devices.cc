// 1:1 Chisel-to-C++ KMHv3 SoC MMIO Devices, Bus Buffer Chains, External Memory Binding, and Router
#include "cpu/kmhv3/uncore/soc_devices.hh"

namespace gem5::kmhv3 {

// =============================================================================
// SYSCNTDevice (SYSCNT.scala + SimTop rtc_clock + ref_reset_sync + TimeAsync + AsyncQueue)
// =============================================================================
void SYSCNTDevice::reset() {
    rtc_half_cnt.reset();
    rtc_clock.reset();
    rtc_reset_pipe.reset();
    rtc_time.reset();
    rtc_time_en.reset();
    stop_en_reg.reset();
    for (auto& r : stop_sync) r.reset();
    for (auto& r : time_sw_req_rtc) r.reset();
    time_req_rtc_1f.reset();
    time_sw.reset();
    time_sw_req.reset();
    freqidx.reset();
    freqidx_req.reset();
    for (auto& r : time_sw_update_bus) r.reset();
    for (auto& r : async_vld_sync) r.reset();
    time_vld_1dly.reset();
    time_o.reset();
    src_ready_reg.reset();
    src_widx_bin.reset();
    src_widx_gray.reset();
    for (auto& r : src_ridx_sync) r.reset();
    for (auto& m : async_mem) m.reset();
    for (auto& r : sink_widx_sync) r.reset();
    sink_ridx_bin.reset();
    sink_ridx_gray.reset();
    sink_valid_reg.reset();
    sink_deq_bits.reset();
}

void SYSCNTDevice::evalComb(bool& out_time_valid, uint64_t& out_time_bits, bool bus_reset) {
    // MemMisc.sv:4467 -> TIMER.sv:1365: io_time_valid = _syscnt_io_time_valid, io_time_bits = _syscnt_io_time_bits
    out_time_valid = rtc_time_en.q;
    out_time_bits  = rtc_time.q;

    // XiangShanSim.sv:302-303: rtcCounter 0..49, toggling rtcClock when rtcCounter == 0
    bool toggle_now = (rtc_half_cnt.q == 0u);
    rtc_half_cnt.d = (rtc_half_cnt.q + 1u >= RtcHalfDiv) ? 0u : (rtc_half_cnt.q + 1u);
    rtc_clock.d = toggle_now ? !rtc_clock.q : rtc_clock.q;

    bool rtc_rising = toggle_now && !rtc_clock.q;
    bool rtc_in_reset = (rtc_reset_pipe.q & 0x4u) != 0u;

    // Default hold on async_mem
    for (size_t i = 0; i < 8; ++i) async_mem[i].d = async_mem[i].q;

    if (rtc_rising) {
        rtc_reset_pipe.d = static_cast<uint8_t>((rtc_reset_pipe.q << 1) & 0x7u);
        if (rtc_in_reset) {
            for (size_t i = 0; i < 3; ++i) {
                stop_sync[i].d = false;
                time_sw_req_rtc[i].d = false;
                src_ridx_sync[i].d = 0u;
            }
            time_req_rtc_1f.d = false;
            rtc_time.d = 0;
            rtc_time_en.d = false;
            src_ready_reg.d = false;
            src_widx_bin.d = 0u;
            src_widx_gray.d = 0u;
        } else {
            // AsyncQueueSource_3.sv (samples current SYSCNT io_time_valid = rtc_time_en.q, io_time_bits = rtc_time.q)
            src_ridx_sync[0].d = sink_ridx_gray.q;
            src_ridx_sync[1].d = src_ridx_sync[0].q;
            src_ridx_sync[2].d = src_ridx_sync[1].q;

            bool enq_fire = src_ready_reg.q && rtc_time_en.q;
            uint8_t wr_idx = static_cast<uint8_t>((src_widx_gray.q & 0x7u) ^ (((src_widx_gray.q >> 3) & 1u) << 2));
            if (enq_fire) {
                async_mem[wr_idx].d = rtc_time.q;
            }
            uint8_t widx_inc = static_cast<uint8_t>((src_widx_bin.q + (enq_fire ? 1u : 0u)) & 0xFu);
            uint8_t widx_g = static_cast<uint8_t>(((widx_inc & 0x8u)) | ((widx_inc & 0x7u) ^ ((widx_inc >> 1) & 0x7u)));
            src_widx_bin.d = widx_inc;
            src_widx_gray.d = widx_g;
            src_ready_reg.d = (widx_g != static_cast<uint8_t>(src_ridx_sync[2].q ^ 0xCu));

            // SYSCNT.sv RTC domain
            stop_sync[0].d = stop_en_reg.q;
            stop_sync[1].d = stop_sync[0].q;
            stop_sync[2].d = stop_sync[1].q;

            time_sw_req_rtc[0].d = time_sw_req.q;
            time_sw_req_rtc[1].d = time_sw_req_rtc[0].q;
            time_sw_req_rtc[2].d = time_sw_req_rtc[1].q;
            time_req_rtc_1f.d = time_sw_req_rtc[2].q;

            bool sw_ris = time_sw_req_rtc[2].q && !time_req_rtc_1f.q;
            if (sw_ris) {
                rtc_time.d = time_sw.q;
            } else if (!stop_sync[2].q) {
                rtc_time.d = rtc_time.q + (1ULL << (freqidx.q & 3u));
            } else {
                rtc_time.d = rtc_time.q;
            }
            rtc_time_en.d = !stop_sync[2].q;
        }
    } else {
        rtc_reset_pipe.d = rtc_reset_pipe.q;
        for (size_t i = 0; i < 3; ++i) {
            stop_sync[i].d = stop_sync[i].q;
            time_sw_req_rtc[i].d = time_sw_req_rtc[i].q;
            src_ridx_sync[i].d = src_ridx_sync[i].q;
        }
        time_req_rtc_1f.d = time_req_rtc_1f.q;
        rtc_time.d = rtc_time.q;
        rtc_time_en.d = rtc_time_en.q;
        src_ready_reg.d = src_ready_reg.q;
        src_widx_bin.d = src_widx_bin.q;
        src_widx_gray.d = src_widx_gray.q;
    }

    if (bus_reset) {
        for (size_t i = 0; i < 3; ++i) {
            time_sw_update_bus[i].d = false;
            async_vld_sync[i].d = false;
            sink_widx_sync[i].d = 0u;
        }
        time_sw.d = 0;
        time_sw_req.d = false;
        freqidx.d = 0;
        freqidx_req.d = false;
        stop_en_reg.d = false;
        time_vld_1dly.d = false;
        time_o.update(0, true);
        sink_ridx_bin.d = 0u;
        sink_ridx_gray.d = 0u;
        sink_valid_reg.d = false;
        sink_deq_bits.update(0, false);
        return;
    }

    bool sw_ris_cur = time_sw_req_rtc[2].q && !time_req_rtc_1f.q;
    time_sw_update_bus[0].d = sw_ris_cur;
    time_sw_update_bus[1].d = time_sw_update_bus[0].q;
    time_sw_update_bus[2].d = time_sw_update_bus[1].q;

    time_sw.d = time_sw.q;
    time_sw_req.d = time_sw_update_bus[2].q ? false : time_sw_req.q;
    freqidx.d = freqidx.q;
    freqidx_req.d = false;
    stop_en_reg.d = stop_en_reg.q;

    // TimeAsync.sv for SYSCNT MMIO readback
    async_vld_sync[0].d = rtc_time_en.q;
    async_vld_sync[1].d = async_vld_sync[0].q;
    async_vld_sync[2].d = async_vld_sync[1].q;
    bool time_vld = async_vld_sync[2].q;
    time_vld_1dly.d = time_vld;
    bool time_vld_xor = time_vld != time_vld_1dly.q;
    time_o.update(rtc_time.q, time_vld_xor);

    // AsyncQueueSink_3.sv (core clock domain)
    sink_widx_sync[0].d = src_widx_gray.q;
    sink_widx_sync[1].d = sink_widx_sync[0].q;
    sink_widx_sync[2].d = sink_widx_sync[1].q;

    uint8_t ridx_inc = static_cast<uint8_t>((sink_ridx_bin.q + (sink_valid_reg.q ? 1u : 0u)) & 0xFu);
    uint8_t idx_t = static_cast<uint8_t>((ridx_inc & 0x7u) ^ ((ridx_inc >> 1) & 0x7u));
    uint8_t ridx_g = static_cast<uint8_t>((ridx_inc & 0x8u) | idx_t);
    bool sink_v = (ridx_g != sink_widx_sync[2].q);
    uint8_t rd_idx = static_cast<uint8_t>(idx_t ^ (((ridx_inc >> 3) & 1u) << 2));

    sink_ridx_bin.d = ridx_inc;
    sink_ridx_gray.d = ridx_g;
    sink_valid_reg.d = sink_v;
    sink_deq_bits.update(async_mem[rd_idx].q, sink_v);
}

void SYSCNTDevice::posedge() {
    rtc_half_cnt.posedge();
    rtc_clock.posedge();
    rtc_reset_pipe.posedge();
    rtc_time.posedge();
    rtc_time_en.posedge();
    stop_en_reg.posedge();
    for (auto& r : stop_sync) r.posedge();
    for (auto& r : time_sw_req_rtc) r.posedge();
    time_req_rtc_1f.posedge();
    time_sw.posedge();
    time_sw_req.posedge();
    freqidx.posedge();
    freqidx_req.posedge();
    for (auto& r : time_sw_update_bus) r.posedge();
    for (auto& r : async_vld_sync) r.posedge();
    time_vld_1dly.posedge();
    time_o.posedge();
    src_ready_reg.posedge();
    src_widx_bin.posedge();
    src_widx_gray.posedge();
    for (auto& r : src_ridx_sync) r.posedge();
    for (auto& m : async_mem) m.posedge();
    for (auto& r : sink_widx_sync) r.posedge();
    sink_ridx_bin.posedge();
    sink_ridx_gray.posedge();
    sink_valid_reg.posedge();
    sink_deq_bits.posedge();
}

uint64_t SYSCNTDevice::readReg64(uint64_t offset) const noexcept {
    uint64_t aligned = offset & ~7ULL;
    if (aligned == 0xbff8ULL) return time_o.q;
    if (aligned == 0xc000ULL) return freqidx.q;
    if (aligned == 0xc008ULL) return freqidx_req.q ? 1ULL : 0ULL;
    if (aligned == 0xc010ULL) return time_sw_req.q ? 1ULL : 0ULL;
    return 0;
}

void SYSCNTDevice::writeReg64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept {
    if (strb == 0) return;
    uint64_t aligned = offset & ~7ULL;
    if (aligned == 0xbff8ULL) {
        time_sw.d = wdata;
        time_sw_req.d = true;
    } else if (aligned == 0xc000ULL) {
        freqidx.d = static_cast<uint8_t>(wdata & 7ULL);
        freqidx_req.d = true;
    }
}

// =============================================================================
// CLINTDevice (TIMER.scala)
// =============================================================================
void CLINTDevice::reset() {
    time_reg.reset();
    mtimecmp_reg.reset();
    msip_reg.reset();
    pending_mmio_write = false;
}

void CLINTDevice::evalComb(bool sys_time_valid, uint64_t sys_time_bits) {
    time_reg.d = sys_time_valid ? sys_time_bits : time_reg.q;
    mtimecmp_reg.d = mtimecmp_reg.q;
    msip_reg.d = msip_reg.q;

    if (pending_mmio_write) {
        uint64_t aligned = pending_w_off & ~7ULL;
        uint64_t bmask = 0;
        for (size_t b = 0; b < 8; ++b) {
            if ((pending_w_strb >> b) & 1u) bmask |= (0xFFULL << (b * 8u));
        }
        if (aligned == 0x0000ULL) {
            if (pending_w_strb & 1u) msip_reg.d = static_cast<uint8_t>(pending_w_data & 1ULL);
        } else if (aligned == 0x4000ULL) {
            mtimecmp_reg.d = (mtimecmp_reg.q & ~bmask) | (pending_w_data & bmask);
        }
    }
}

void CLINTDevice::posedge() {
    time_reg.posedge();
    mtimecmp_reg.posedge();
    msip_reg.posedge();
    pending_mmio_write = false;
}

uint64_t CLINTDevice::readReg64(uint64_t offset) const noexcept {
    uint64_t aligned = offset & ~7ULL;
    if (aligned == 0x0000ULL) return msip_reg.q & 1ULL;
    if (aligned == 0x4000ULL) return mtimecmp_reg.q;
    if (aligned == 0xbff8ULL) return time_reg.q;
    return 0;
}

void CLINTDevice::scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept {
    pending_mmio_write = true;
    pending_w_off = offset;
    pending_w_data = wdata;
    pending_w_strb = strb;
}

// =============================================================================
// AXI4UARTLiteDevice (AXI4UART.scala @ 0x40600000)
// =============================================================================
void AXI4UARTLiteDevice::reset() {
    rxfifo.reset();
    txfifo.reset();
    stat.reset();
    ctrl.reset();
    rxQueue.reset();
    tx_buffer.clear();
    pending_tx_push = false;
    pending_rx_pop = false;
}

void AXI4UARTLiteDevice::evalComb() {
    rxfifo.d = rxQueue.empty() ? 0u : rxQueue.peekFront();
    txfifo.d = txfifo.q;
    uint32_t st = stat.q & ~1u;
    if (!rxQueue.empty()) st |= 1u;
    stat.d = st;
    ctrl.d = ctrl.q;

    bool er = false, dv = false;
    uint8_t db = 0;
    rxQueue.evalComb(false, 0, pending_rx_pop, er, dv, db);
}

void AXI4UARTLiteDevice::posedge() {
    if (pending_tx_push) {
        tx_buffer.push_back(pending_tx_ch);
        pending_tx_push = false;
    }
    pending_rx_pop = false;
    rxfifo.posedge();
    txfifo.posedge();
    stat.posedge();
    ctrl.posedge();
    rxQueue.posedge();
}

uint64_t AXI4UARTLiteDevice::readReg64(uint64_t offset, bool do_pop) {
    uint64_t aligned8 = offset & 0x8ULL;
    uint32_t lo = 0, hi = 0;
    if (aligned8 == 0x0ULL) {
        lo = rxQueue.empty() ? 0u : rxQueue.peekFront();
        hi = txfifo.q;
        if (do_pop && (offset & 0xFULL) == 0x0ULL && !rxQueue.empty()) {
            pending_rx_pop = true;
        }
    } else {
        lo = stat.q | (rxQueue.empty() ? 0u : 1u);
        hi = ctrl.q;
    }
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

void AXI4UARTLiteDevice::scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) {
    uint64_t aligned8 = offset & 0x8ULL;
    if (aligned8 == 0x0ULL) {
        if ((strb & 0xF0u) != 0u) {
            uint8_t ch = static_cast<uint8_t>((wdata >> 32) & 0xFFULL);
            txfifo.d = ch;
            pending_tx_push = true;
            pending_tx_ch = static_cast<char>(ch);
        }
    } else {
        if ((strb & 0xF0u) != 0u) {
            uint32_t c = static_cast<uint32_t>((wdata >> 32) & 0xFFFFFFFFULL);
            if (c & 0x2u) rxQueue.reset();
            ctrl.d = c & ~0x3u;
        }
    }
}

bool AXI4UARTLiteDevice::pushRxChar(uint8_t ch) {
    if (rxQueue.full()) return false;
    bool er = false, dv = false;
    uint8_t db = 0;
    rxQueue.evalComb(true, ch, false, er, dv, db);
    rxQueue.posedge();
    return er;
}

// =============================================================================
// AXI4UART16550Device (AXI4UART16550.scala @ 0x310b0000)
// =============================================================================
void AXI4UART16550Device::reset() {
    rbr.reset(); thr.reset(); thrValid.reset();
    ier.reset(); lcr.reset(); mcr.reset();
    lsrReg.reset(); msrReg.reset(); scr.reset();
    dll.reset(); dlm.reset(); fcrSticky.reset();
    recvFifoITL.reset(); thrIPending.reset();
    timeoutPending.reset(); timeoutCnt.reset();
    recvFifo.reset();
    xmitFifo.reset();
    tx_buffer.clear();
    pending_read = false;
    pending_write = false;
    pending_ext_rx = false;
}

bool AXI4UART16550Device::irq() const noexcept {
    bool fifoEnabled = (fcrSticky.q & 1u) != 0u;
    bool lsrIntAny = (lsrReg.q & 0x1Eu) != 0u;
    bool rdiHit = ((lsrReg.q & 1u) != 0u) && (!fifoEnabled || recvFifo.count() >= recvFifoITL.q);
    bool msiHit = (msrReg.q & 0x0Fu) != 0u;
    return ((ier.q & 0x4u) && lsrIntAny) ||
           ((ier.q & 0x1u) && (timeoutPending.q || rdiHit)) ||
           ((ier.q & 0x2u) && thrIPending.q) ||
           ((ier.q & 0x8u) && msiHit);
}

uint64_t AXI4UART16550Device::readReg64(uint64_t offset, bool side_effect) {
    uint64_t reg_off = offset & 0x7CULL;
    bool dlab = (lcr.q & 0x80u) != 0u;
    bool fifoEnabled = (fcrSticky.q & 1u) != 0u;
    uint8_t val = 0;

    if (reg_off == 0x00ULL) {
        if (dlab) val = dll.q;
        else val = (fifoEnabled && !recvFifo.empty()) ? recvFifo.peekFront() : rbr.q;
    } else if (reg_off == 0x04ULL) {
        val = dlab ? dlm.q : ier.q;
    } else if (reg_off == 0x08ULL) {
        bool lsrIntAny = (lsrReg.q & 0x1Eu) != 0u;
        bool rdiHit = ((lsrReg.q & 1u) != 0u) && (!fifoEnabled || recvFifo.count() >= recvFifoITL.q);
        bool msiHit = (msrReg.q & 0x0Fu) != 0u;
        uint8_t irqSel = 0x01u;
        if ((ier.q & 0x4u) && lsrIntAny) irqSel = 0x06u;
        else if ((ier.q & 0x1u) && timeoutPending.q) irqSel = 0x0Cu;
        else if ((ier.q & 0x1u) && rdiHit) irqSel = 0x04u;
        else if ((ier.q & 0x2u) && thrIPending.q) irqSel = 0x02u;
        else if ((ier.q & 0x8u) && msiHit) irqSel = 0x00u;
        val = (fifoEnabled ? 0xC0u : 0x00u) | irqSel;
    } else if (reg_off == 0x0CULL) {
        val = lcr.q;
    } else if (reg_off == 0x10ULL) {
        val = mcr.q;
    } else if (reg_off == 0x14ULL) {
        val = lsrReg.q;
    } else if (reg_off == 0x18ULL) {
        val = msrReg.q;
    } else if (reg_off == 0x1CULL) {
        val = scr.q;
    } else if (reg_off == 0x7CULL) {
        val = 0x00u;
    }

    if (side_effect) {
        pending_read = true;
        pending_r_off = reg_off;
    }

    uint64_t shift = (reg_off & 0x4ULL) ? 32ULL : 0ULL;
    return static_cast<uint64_t>(val) << shift;
}

void AXI4UART16550Device::scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) {
    for (size_t b = 0; b < 8; ++b) {
        if ((strb >> b) & 1u) {
            uint64_t byte_addr = (offset & ~7ULL) + b;
            if ((byte_addr & 3ULL) == 0ULL) {
                pending_write = true;
                pending_w_off = byte_addr & 0x7CULL;
                pending_w_byte = static_cast<uint8_t>((wdata >> (b * 8u)) & 0xFFULL);
                break;
            }
        }
    }
}

void AXI4UART16550Device::evalComb() {
    uint8_t n_rbr = rbr.q;
    uint8_t n_thr = thr.q;
    bool n_thrValid = thrValid.q;
    uint8_t n_ier = ier.q;
    uint8_t n_lcr = lcr.q;
    uint8_t n_mcr = mcr.q;
    uint8_t n_lsr = lsrReg.q;
    uint8_t n_msr = msrReg.q;
    uint8_t n_scr = scr.q;
    uint8_t n_dll = dll.q;
    uint8_t n_dlm = dlm.q;
    uint8_t n_fcr = fcrSticky.q;
    uint8_t n_itl = recvFifoITL.q;
    bool n_thri = thrIPending.q;
    bool n_toPend = timeoutPending.q;
    uint16_t n_toCnt = timeoutCnt.q;

    bool fifoEnabled = (fcrSticky.q & 1u) != 0u;
    bool dlab = (lcr.q & 0x80u) != 0u;
    bool recv_pop = false;
    bool xmit_push = false;
    uint8_t xmit_push_ch = 0;
    bool rx_flush = false, tx_flush = false;

    if (n_toCnt != 0u) {
        n_toCnt--;
        if (n_toCnt == 0u && !recvFifo.empty()) n_toPend = true;
    }

    if (pending_read) {
        if (pending_r_off == 0x00ULL && !dlab) {
            if (fifoEnabled && !recvFifo.empty()) {
                recv_pop = true;
                if (recvFifo.count() == 1u) n_lsr &= static_cast<uint8_t>(~0x01u);
                n_toPend = false;
            } else {
                n_lsr &= static_cast<uint8_t>(~0x01u);
                n_toPend = false;
            }
        } else if (pending_r_off == 0x08ULL) {
            if ((n_ier & 0x2u) && n_thri) n_thri = false;
        } else if (pending_r_off == 0x14ULL) {
            n_lsr &= static_cast<uint8_t>(~(0x10u | 0x02u));
        } else if (pending_r_off == 0x18ULL) {
            if (((n_mcr & 0x10u) == 0u) && ((n_msr & 0x0Fu) != 0u)) {
                n_msr &= 0xF0u;
            }
        }
    }

    if (pending_write) {
        uint8_t d = pending_w_byte;
        if (pending_w_off == 0x00ULL) {
            if (dlab) {
                n_dll = d;
            } else {
                xmit_push = true;
                xmit_push_ch = d;
                n_thri = false;
            }
        } else if (pending_w_off == 0x04ULL) {
            if (dlab) {
                n_dlm = d;
            } else {
                uint8_t changed = (n_ier ^ d) & 0x0Fu;
                n_ier = d & 0x0Fu;
                if (changed & 0x2u) {
                    n_thri = ((d & 0x2u) != 0u) && ((lsrReg.q & 0x20u) != 0u);
                }
            }
        } else if (pending_w_off == 0x08ULL) {
            if (((d ^ n_fcr) & 1u) != 0u) { rx_flush = true; tx_flush = true; }
            if (d & 0x2u) {
                rx_flush = true;
                n_lsr &= static_cast<uint8_t>(~(0x01u | 0x10u));
                n_toPend = false;
                n_toCnt = 0;
            }
            if (d & 0x4u) {
                tx_flush = true;
                n_lsr |= 0x20u;
                n_thri = true;
            }
            n_fcr = d & 0xC9u;
            static constexpr std::array<uint8_t, 4> trig = {1, 4, 8, 14};
            n_itl = trig[(d >> 6) & 3u];
        } else if (pending_w_off == 0x0CULL) {
            n_lcr = d;
        } else if (pending_w_off == 0x10ULL) {
            n_mcr = d;
        } else if (pending_w_off == 0x1CULL) {
            n_scr = d;
        }
    }

    bool loopback = (n_mcr & 0x10u) != 0u;
    if (loopback) {
        n_msr = static_cast<uint8_t>(
            (((n_mcr >> 3) & 1u) << 7) |
            (((n_mcr >> 2) & 1u) << 6) |
            (((n_mcr >> 0) & 1u) << 5) |
            (((n_mcr >> 1) & 1u) << 4));
    }

    bool rx_enq = pending_ext_rx || (xmit_push && loopback);
    uint8_t rx_enq_ch = pending_ext_rx ? pending_ext_rx_ch : xmit_push_ch;
    if (rx_enq) {
        n_rbr = rx_enq_ch;
        n_lsr |= 0x01u;
    }

    n_lsr |= 0x60u;
    if (!thrIPending.q && ((lsrReg.q & 0x20u) == 0u) && ((n_lsr & 0x20u) != 0u)) {
        n_thri = true;
    }

    bool r_er = false, r_dv = false; uint8_t r_db = 0;
    recvFifo.evalComb(rx_enq && !rx_flush, rx_enq_ch, recv_pop, r_er, r_dv, r_db);

    bool x_er = false, x_dv = false; uint8_t x_db = 0;
    xmitFifo.evalComb(xmit_push && !loopback && !tx_flush, xmit_push_ch, /*deq_ready=*/true, x_er, x_dv, x_db);
    if (x_dv && !tx_flush) {
        n_thr = x_db;
    }

    rbr.d = n_rbr; thr.d = n_thr; thrValid.d = n_thrValid;
    ier.d = n_ier; lcr.d = n_lcr; mcr.d = n_mcr;
    lsrReg.d = n_lsr; msrReg.d = n_msr; scr.d = n_scr;
    dll.d = n_dll; dlm.d = n_dlm; fcrSticky.d = n_fcr;
    recvFifoITL.d = n_itl; thrIPending.d = n_thri;
    timeoutPending.d = n_toPend; timeoutCnt.d = n_toCnt;
}

void AXI4UART16550Device::posedge() {
    bool loopback = (mcr.d & 0x10u) != 0u;
    if (pending_write && pending_w_off == 0x00ULL && ((lcr.q & 0x80u) == 0u) && !loopback) {
        tx_buffer.push_back(static_cast<char>(pending_w_byte));
    }
    pending_read = false;
    pending_write = false;
    pending_ext_rx = false;

    rbr.posedge(); thr.posedge(); thrValid.posedge();
    ier.posedge(); lcr.posedge(); mcr.posedge();
    lsrReg.posedge(); msrReg.posedge(); scr.posedge();
    dll.posedge(); dlm.posedge(); fcrSticky.posedge();
    recvFifoITL.posedge(); thrIPending.posedge();
    timeoutPending.posedge(); timeoutCnt.posedge();
    recvFifo.posedge();
    xmitFifo.posedge();
}

bool AXI4UART16550Device::pushRxChar(uint8_t ch) {
    if (recvFifo.full()) return false;
    pending_ext_rx = true;
    pending_ext_rx_ch = ch;
    return true;
}

// =============================================================================
// PLICDevice (0x3c000000)
// =============================================================================
void PLICDevice::reset() {
    for (auto& p : priority) p.reset();
    pending.reset();
    claimed.reset();
    for (auto& e : enable) e.reset();
    for (auto& t : threshold) t.reset();
    pending_claim = false;
    pending_write = false;
}

uint32_t PLICDevice::bestClaimable(size_t ctx) const noexcept {
    if (ctx >= 2) return 0u;
    uint64_t active = pending.q & ~claimed.q & enable[ctx].q;
    uint32_t best_prio = threshold[ctx].q;
    uint32_t best_id = 0u;
    for (uint32_t id = 1; id < NumSources; ++id) {
        if (((active >> id) & 1ULL) != 0ULL && priority[id].q > best_prio) {
            best_prio = priority[id].q;
            best_id = id;
        }
    }
    return best_id;
}

void PLICDevice::evalComb(uint64_t ext_irq_bitmap) {
    for (size_t i = 0; i < NumSources; ++i) priority[i].d = priority[i].q;
    enable[0].d = enable[0].q;
    enable[1].d = enable[1].q;
    threshold[0].d = threshold[0].q;
    threshold[1].d = threshold[1].q;

    uint64_t next_pend = pending.q | (ext_irq_bitmap & ~1ULL);
    uint64_t next_claimed = claimed.q;

    if (pending_claim && pending_claim_id != 0u && pending_claim_id < NumSources) {
        next_claimed |= (1ULL << pending_claim_id);
        next_pend &= ~(1ULL << pending_claim_id);
    }

    if (pending_write) {
        uint64_t aligned = pending_w_off & ~7ULL;
        uint32_t lo32 = static_cast<uint32_t>(pending_w_data & 0xFFFFFFFFULL);
        uint32_t hi32 = static_cast<uint32_t>((pending_w_data >> 32) & 0xFFFFFFFFULL);
        bool has_lo = (pending_w_strb & 0x0Fu) != 0u;
        bool has_hi = (pending_w_strb & 0xF0u) != 0u;

        if (aligned < 0x1000ULL) {
            size_t idx0 = static_cast<size_t>(aligned >> 2);
            if (has_lo && idx0 > 0 && idx0 < NumSources) priority[idx0].d = lo32 & 0x7u;
            if (has_hi && (idx0 + 1) < NumSources)       priority[idx0 + 1].d = hi32 & 0x7u;
        } else if (aligned == 0x2000ULL) {
            uint64_t v = enable[0].q;
            if (has_lo) v = (v & 0xFFFFFFFF00000000ULL) | lo32;
            if (has_hi) v = (v & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(hi32) << 32);
            enable[0].d = v & ~1ULL;
        } else if (aligned == 0x2080ULL) {
            uint64_t v = enable[1].q;
            if (has_lo) v = (v & 0xFFFFFFFF00000000ULL) | lo32;
            if (has_hi) v = (v & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(hi32) << 32);
            enable[1].d = v & ~1ULL;
        } else if (aligned == 0x200000ULL || aligned == 0x201000ULL) {
            size_t ctx = (aligned == 0x201000ULL) ? 1u : 0u;
            if (has_lo) threshold[ctx].d = lo32 & 0x7u;
            if (has_hi && hi32 > 0u && hi32 < NumSources) {
                next_claimed &= ~(1ULL << hi32);
            }
        }
    }

    pending.d = next_pend;
    claimed.d = next_claimed;
}

void PLICDevice::posedge() {
    for (auto& p : priority) p.posedge();
    pending.posedge();
    claimed.posedge();
    for (auto& e : enable) e.posedge();
    for (auto& t : threshold) t.posedge();
    pending_claim = false;
    pending_write = false;
}

uint64_t PLICDevice::readReg64(uint64_t offset, bool side_effect) {
    uint64_t aligned = offset & ~7ULL;
    if (aligned < 0x1000ULL) {
        size_t idx0 = static_cast<size_t>(aligned >> 2);
        uint32_t lo = (idx0 < NumSources) ? priority[idx0].q : 0u;
        uint32_t hi = (idx0 + 1 < NumSources) ? priority[idx0 + 1].q : 0u;
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
    if (aligned == 0x1000ULL) return pending.q;
    if (aligned == 0x2000ULL) return enable[0].q;
    if (aligned == 0x2080ULL) return enable[1].q;
    if (aligned == 0x200000ULL || aligned == 0x201000ULL) {
        size_t ctx = (aligned == 0x201000ULL) ? 1u : 0u;
        uint32_t lo = threshold[ctx].q;
        uint32_t claim_id = bestClaimable(ctx);
        if (side_effect && ((offset & 0x4ULL) != 0ULL) && claim_id != 0u) {
            pending_claim = true;
            pending_claim_ctx = ctx;
            pending_claim_id = claim_id;
        }
        return (static_cast<uint64_t>(claim_id) << 32) | lo;
    }
    return 0;
}

void PLICDevice::scheduleWrite64(uint64_t offset, uint64_t wdata, uint8_t strb) noexcept {
    pending_write = true;
    pending_w_off = offset;
    pending_w_data = wdata;
    pending_w_strb = strb;
}

// =============================================================================
// SoCMMIORouter
// =============================================================================
void SoCMMIORouter::reset() {
    syscnt.reset();
    clint.reset();
    plic.reset();
    uartlite.reset();
    uart16550.reset();
    mmio_stub_regs.clear();
    for (auto& bc : ddr_buf_chains) bc.reset();
    for (auto& di : ddr_deints) di.reset();
    mmio_tl_buf_chain.reset();
    sim_mmio_buf_chain.reset();
    sim_mmio_deint.reset();
    tl_aw_latched.reset();
    tl_aw_id.reset();
    tl_aw_addr.reset();
    sim_mmio_fsm.reset();
    for (auto& f : ddr_fsm) f.reset();
    for (auto& pw : pending_ddr_writes) pw.valid = false;
    pending_uncached_ddr_write.valid = false;
    pending_stub_write = false;
}

void SoCMMIORouter::writeDDRBeat(uint64_t paddr, const std::array<uint64_t, 4>& beat) {
    uint64_t beat_addr = paddr & ~31ULL;
    if (ext_ram_ && ext_ram_->getRawPtr()) {
        uint64_t base = ext_ram_->getBaseAddr();
        if (beat_addr >= base && (beat_addr - base) + 32ULL <= ext_ram_->getCapacity()) {
            std::memcpy(ext_ram_->getRawPtr() + (beat_addr - base), beat.data(), 32);
            return;
        }
    }
    size_t ch = (paddr >> 6) % DefaultConfigParams::MemChannels;
    ddr_mem[ch][beat_addr] = beat;
}

std::array<uint64_t, 4> SoCMMIORouter::readDDRBeat(uint64_t paddr) const {
    uint64_t beat_addr = paddr & ~31ULL;
    if (ext_ram_ && ext_ram_->getRawPtr()) {
        uint64_t base = ext_ram_->getBaseAddr();
        if (beat_addr >= base && (beat_addr - base) + 32ULL <= ext_ram_->getCapacity()) {
            std::array<uint64_t, 4> out{};
            std::memcpy(out.data(), ext_ram_->getRawPtr() + (beat_addr - base), 32);
            return out;
        }
        return std::array<uint64_t, 4>{};
    }
    size_t ch = (paddr >> 6) % DefaultConfigParams::MemChannels;
    auto it = ddr_mem[ch].find(beat_addr);
    if (it != ddr_mem[ch].end()) return it->second;
    return std::array<uint64_t, 4>{};
}

void SoCMMIORouter::applyDDRBeatWrite(size_t ch, uint64_t beat_addr,
                                      const std::array<uint64_t, 4>& data, uint32_t strb) {
    uint64_t aligned = beat_addr & ~31ULL;
    if (ext_ram_ && ext_ram_->getRawPtr()) {
        uint64_t base = ext_ram_->getBaseAddr();
        if (aligned >= base && (aligned - base) + 32ULL <= ext_ram_->getCapacity()) {
            uint8_t* dst = ext_ram_->getRawPtr() + (aligned - base);
            if (strb == 0xFFFFFFFFu) {
                std::memcpy(dst, data.data(), 32);
            } else {
                const auto* src = reinterpret_cast<const uint8_t*>(data.data());
                for (size_t b = 0; b < 32; ++b) {
                    if ((strb >> b) & 1u) dst[b] = src[b];
                }
            }
            return;
        }
    }
    auto& cur = ddr_mem[ch][aligned];
    for (size_t k = 0; k < 4; ++k) {
        uint8_t s8 = static_cast<uint8_t>((strb >> (k * 8u)) & 0xFFu);
        if (s8 == 0xFFu) {
            cur[k] = data[k];
        } else if (s8 != 0u) {
            uint64_t bmask = 0;
            for (size_t b = 0; b < 8; ++b) {
                if ((s8 >> b) & 1u) bmask |= (0xFFULL << (b * 8u));
            }
            cur[k] = (cur[k] & ~bmask) | (data[k] & bmask);
        }
    }
}

uint64_t SoCMMIORouter::readMMIO64(uint64_t paddr, bool side_effect) {
    if (paddr >= 0x80000000ULL) {
        auto beat = readDDRBeat(paddr);
        return beat[(paddr >> 3) & 3ULL];
    }
    if (paddr >= 0x10000000ULL && paddr <= 0x1FFFFFFFULL) {
        if (ext_flash_ && ext_flash_read64_fn_) {
            // AXI4Flash.sv:235 indexes addr[15:3] (64KB wrap, 8B aligned)
            return ext_flash_read64_fn_(ext_flash_, 0x10000000ULL + (paddr & 0xFFF8ULL));
        }
        auto it = flash_mem.find(paddr & ~7ULL);
        return (it != flash_mem.end()) ? it->second : 0ULL;
    }
    if ((paddr & ~AXI4UART16550Device::SizeMask) == AXI4UART16550Device::BaseAddr) {
        return uart16550.readReg64(paddr & AXI4UART16550Device::SizeMask, side_effect);
    }
    if ((paddr & ~CLINTDevice::SizeMask) == CLINTDevice::BaseAddr) {
        return clint.readReg64(paddr & CLINTDevice::SizeMask);
    }
    if ((paddr & ~SYSCNTDevice::SizeMask) == SYSCNTDevice::BaseAddr) {
        return syscnt.readReg64(paddr & SYSCNTDevice::SizeMask);
    }
    if ((paddr & ~PLICDevice::SizeMask) == PLICDevice::BaseAddr) {
        return plic.readReg64(paddr & PLICDevice::SizeMask, side_effect);
    }
    if ((paddr & ~AXI4UARTLiteDevice::SizeMask) == AXI4UARTLiteDevice::BaseAddr) {
        return uartlite.readReg64(paddr & AXI4UARTLiteDevice::SizeMask, side_effect);
    }
    auto it = mmio_stub_regs.find(paddr & ~7ULL);
    return (it != mmio_stub_regs.end()) ? it->second : 0ULL;
}

void SoCMMIORouter::scheduleWriteMMIO(uint64_t paddr, const std::array<uint64_t, 4>& wdata, uint32_t wstrb) {
    if (paddr >= 0x80000000ULL) {
        size_t ch = (paddr >> 6) % DefaultConfigParams::MemChannels;
        pending_uncached_ddr_write = {true, ch, paddr & ~31ULL, wdata, wstrb};
        return;
    }
    size_t word_idx = static_cast<size_t>((paddr >> 3) & 3ULL);
    uint64_t w64 = wdata[word_idx];
    uint8_t s8 = static_cast<uint8_t>((wstrb >> (word_idx * 8u)) & 0xFFu);
    if (s8 == 0u) {
        for (size_t k = 0; k < 4; ++k) {
            uint8_t sk = static_cast<uint8_t>((wstrb >> (k * 8u)) & 0xFFu);
            if (sk != 0u) {
                w64 = wdata[k];
                s8 = sk;
                paddr = (paddr & ~31ULL) + k * 8u;
                break;
            }
        }
    }

    if ((paddr & ~AXI4UART16550Device::SizeMask) == AXI4UART16550Device::BaseAddr) {
        uart16550.scheduleWrite64(paddr & AXI4UART16550Device::SizeMask, w64, s8);
    } else if ((paddr & ~CLINTDevice::SizeMask) == CLINTDevice::BaseAddr) {
        clint.scheduleWrite64(paddr & CLINTDevice::SizeMask, w64, s8);
    } else if ((paddr & ~SYSCNTDevice::SizeMask) == SYSCNTDevice::BaseAddr) {
        syscnt.writeReg64(paddr & SYSCNTDevice::SizeMask, w64, s8);
    } else if ((paddr & ~PLICDevice::SizeMask) == PLICDevice::BaseAddr) {
        plic.scheduleWrite64(paddr & PLICDevice::SizeMask, w64, s8);
    } else if ((paddr & ~AXI4UARTLiteDevice::SizeMask) == AXI4UARTLiteDevice::BaseAddr) {
        uartlite.scheduleWrite64(paddr & AXI4UARTLiteDevice::SizeMask, w64, s8);
    } else {
        pending_stub_write = true;
        pending_stub_addr = paddr & ~7ULL;
        pending_stub_data = w64;
    }
}

void SoCMMIORouter::evalComb(AXI4Bus256& mmio_axi,
                             std::array<AXI4Bus256, DefaultConfigParams::MemChannels>& ddr_axi) {
    for (auto& pw : pending_ddr_writes) pw.valid = false;
    pending_uncached_ddr_write.valid = false;
    pending_stub_write = false;

    // =========================================================================
    // 1. MMIO Subsystem: 2x TLBuffer -> {0c Internal MemMisc TL | 4x AXI4Buffer + Deint + SimMMIO}
    // =========================================================================
    AXI4Bus256 tl_mid{};
    mmio_tl_buf_chain.peekDownstream(mmio_axi, tl_mid);

    AXI4Bus256 sim_up{}, sim_mid{}, sim_raw{};
    sim_mmio_buf_chain.peekDownstream(sim_up, sim_mid);
    sim_mmio_deint.peekOutputs(sim_mid, sim_raw);

    // Evaluate SimMMIO 4-state AXI4SlaveModule FSM (0=IDLE, 1=R_BUSY, 2=W_BUSY, 3=B_RESP)
    auto& sf = sim_mmio_fsm;
    sim_raw.ar_ready = (sf.state.q == 0u);
    sim_raw.aw_ready = (sf.state.q == 0u) && !sim_raw.ar_valid;
    sim_raw.w_ready  = (sf.state.q == 2u);
    sim_raw.r_valid  = (sf.state.q == 1u);
    sim_raw.r_id     = sf.r_id.q;
    sim_raw.r_resp   = 0;
    sim_raw.r_last   = (sf.r_beat_cnt.q == sf.r_len.q);
    sim_raw.r_data   = {};
    sim_raw.b_valid  = (sf.state.q == 3u);
    sim_raw.b_id     = sf.b_id.q;
    sim_raw.b_resp   = 0;

    bool sim_r_fire = sim_raw.r_valid && sim_raw.r_ready;
    if (sf.state.q == 1u) {
        uint64_t beat_addr = sf.r_addr.q + (static_cast<uint64_t>(sf.r_beat_cnt.q) << sf.r_size.q);
        if (beat_addr >= 0x80000000ULL) {
            sim_raw.r_data = readDDRBeat(beat_addr);
        } else {
            uint64_t val64 = readMMIO64(beat_addr, sim_r_fire);
            sim_raw.r_data = {val64, val64, val64, val64};
        }
    }

    sf.state.d = sf.state.q;
    sf.r_id.d = sf.r_id.q; sf.r_addr.d = sf.r_addr.q; sf.r_len.d = sf.r_len.q;
    sf.r_beat_cnt.d = sf.r_beat_cnt.q; sf.r_size.d = sf.r_size.q;
    sf.b_id.d = sf.b_id.q; sf.w_addr.d = sf.w_addr.q;
    sf.w_beat_cnt.d = sf.w_beat_cnt.q; sf.w_size.d = sf.w_size.q;

    if (sf.state.q == 0u) {
        if (sim_raw.ar_valid) {
            sf.state.d = 1u;
            sf.r_id.d = sim_raw.ar_id;
            sf.r_addr.d = sim_raw.ar_addr;
            sf.r_len.d = sim_raw.ar_len;
            sf.r_beat_cnt.d = 0u;
            sf.r_size.d = sim_raw.ar_size;
        } else if (sim_raw.aw_valid) {
            sf.state.d = 2u;
            sf.b_id.d = sim_raw.aw_id;
            sf.w_addr.d = sim_raw.aw_addr;
            sf.w_beat_cnt.d = 0u;
            sf.w_size.d = sim_raw.aw_size;
        }
    } else if (sf.state.q == 1u) {
        if (sim_r_fire) {
            if (sim_raw.r_last) {
                sf.state.d = 0u;
                sf.r_beat_cnt.d = 0u;
            } else {
                sf.r_beat_cnt.d = static_cast<uint8_t>(sf.r_beat_cnt.q + 1u);
            }
        }
    } else if (sf.state.q == 2u) {
        if (sim_raw.w_valid) {
            uint64_t beat_addr = sf.w_addr.q + (static_cast<uint64_t>(sf.w_beat_cnt.q) << sf.w_size.q);
            scheduleWriteMMIO(beat_addr, sim_raw.w_data, sim_raw.w_strb);
            if (sim_raw.w_last) {
                sf.state.d = 3u;
                sf.w_beat_cnt.d = 0u;
            } else {
                sf.w_beat_cnt.d = static_cast<uint8_t>(sf.w_beat_cnt.q + 1u);
            }
        }
    } else if (sf.state.q == 3u) {
        if (sim_raw.b_ready) {
            sf.state.d = 0u;
        }
    }

    // Route tl_mid between Internal 0c MemMisc TL slaves and SimMMIO 4x AXI4Buffer chain
    bool ar_is_internal = tl_mid.ar_valid && isInternalMemMiscAddr(tl_mid.ar_addr);
    bool aw_is_internal = tl_aw_latched.q || (tl_mid.aw_valid && isInternalMemMiscAddr(tl_mid.aw_addr));

    sim_up.ar_valid = tl_mid.ar_valid && !ar_is_internal;
    sim_up.ar_id = tl_mid.ar_id; sim_up.ar_addr = tl_mid.ar_addr;
    sim_up.ar_len = tl_mid.ar_len; sim_up.ar_size = tl_mid.ar_size; sim_up.ar_burst = tl_mid.ar_burst;

    sim_up.aw_valid = tl_mid.aw_valid && !aw_is_internal;
    sim_up.aw_id = tl_mid.aw_id; sim_up.aw_addr = tl_mid.aw_addr;
    sim_up.aw_len = tl_mid.aw_len; sim_up.aw_size = tl_mid.aw_size; sim_up.aw_burst = tl_mid.aw_burst;

    sim_up.w_valid = tl_mid.w_valid && !aw_is_internal;
    sim_up.w_data = tl_mid.w_data; sim_up.w_strb = tl_mid.w_strb; sim_up.w_last = tl_mid.w_last;

    sim_up.r_ready = tl_mid.r_ready;
    sim_up.b_ready = tl_mid.b_ready;

    sim_mmio_deint.evalComb(sim_mid, sim_raw);
    sim_mmio_buf_chain.evalComb(sim_up, sim_mid);

    // Multiplex Internal 0c TL responses with returning SimMMIO responses onto tl_mid
    tl_aw_latched.d = tl_aw_latched.q;
    tl_aw_id.d = tl_aw_id.q;
    tl_aw_addr.d = tl_aw_addr.q;

    if (sim_up.r_valid) {
        tl_mid.r_valid = true;
        tl_mid.r_id = sim_up.r_id;
        tl_mid.r_data = sim_up.r_data;
        tl_mid.r_resp = sim_up.r_resp;
        tl_mid.r_last = sim_up.r_last;
        tl_mid.ar_ready = ar_is_internal ? false : sim_up.ar_ready;
    } else if (ar_is_internal) {
        tl_mid.ar_ready = tl_mid.r_ready;
        tl_mid.r_valid = true;
        tl_mid.r_id = tl_mid.ar_id;
        uint64_t val64 = readMMIO64(tl_mid.ar_addr, tl_mid.r_ready);
        tl_mid.r_data = {val64, val64, val64, val64};
        tl_mid.r_resp = 0;
        tl_mid.r_last = true;
    } else {
        tl_mid.ar_ready = sim_up.ar_ready;
        tl_mid.r_valid = false;
    }

    if (sim_up.b_valid) {
        tl_mid.b_valid = true;
        tl_mid.b_id = sim_up.b_id;
        tl_mid.b_resp = sim_up.b_resp;
        tl_mid.aw_ready = aw_is_internal ? false : sim_up.aw_ready;
        tl_mid.w_ready  = aw_is_internal ? false : sim_up.w_ready;
    } else if (aw_is_internal) {
        bool have_aw = tl_aw_latched.q || tl_mid.aw_valid;
        uint16_t cur_id = tl_aw_latched.q ? tl_aw_id.q : tl_mid.aw_id;
        uint64_t cur_addr = tl_aw_latched.q ? tl_aw_addr.q : tl_mid.aw_addr;
        if (have_aw && tl_mid.w_valid && tl_mid.b_ready) {
            tl_mid.aw_ready = !tl_aw_latched.q;
            tl_mid.w_ready = true;
            tl_mid.b_valid = true;
            tl_mid.b_id = cur_id;
            tl_mid.b_resp = 0;
            scheduleWriteMMIO(cur_addr, tl_mid.w_data, tl_mid.w_strb);
            tl_aw_latched.d = false;
        } else if (!tl_aw_latched.q && tl_mid.aw_valid) {
            tl_mid.aw_ready = true;
            tl_mid.w_ready = false;
            tl_mid.b_valid = false;
            tl_aw_latched.d = true;
            tl_aw_id.d = tl_mid.aw_id;
            tl_aw_addr.d = tl_mid.aw_addr;
        } else {
            tl_mid.aw_ready = false;
            tl_mid.w_ready = false;
            tl_mid.b_valid = false;
        }
    } else {
        tl_mid.aw_ready = sim_up.aw_ready;
        tl_mid.w_ready  = sim_up.w_ready;
        tl_mid.b_valid  = false;
    }

    // MemMisc.sv AXI4ToTL (axi42tl): combines AW + W into a single TileLink Put beat
    AXI4Bus256 a2tl_in = mmio_axi;
    bool aw_w_sync = mmio_axi.aw_valid && mmio_axi.w_valid;
    a2tl_in.aw_valid = aw_w_sync;
    a2tl_in.w_valid  = aw_w_sync;
    mmio_tl_buf_chain.evalComb(a2tl_in, tl_mid);
    bool aw_w_rdy = a2tl_in.aw_ready && a2tl_in.w_ready;
    mmio_axi.ar_ready = a2tl_in.ar_ready;
    mmio_axi.aw_ready = aw_w_sync && aw_w_rdy;
    mmio_axi.w_ready  = aw_w_sync && aw_w_rdy;
    mmio_axi.r_valid  = a2tl_in.r_valid; mmio_axi.r_id = a2tl_in.r_id;
    mmio_axi.r_data   = a2tl_in.r_data;  mmio_axi.r_resp = a2tl_in.r_resp; mmio_axi.r_last = a2tl_in.r_last;
    mmio_axi.b_valid  = a2tl_in.b_valid; mmio_axi.b_id = a2tl_in.b_id;     mmio_axi.b_resp = a2tl_in.b_resp;

    // =========================================================================
    // 2. DDR Subsystem: 3x AXI4Buffer + AXI4Deinterleaver -> AXI4RAM 4-state FSM
    // =========================================================================
    for (size_t ch = 0; ch < DefaultConfigParams::MemChannels; ++ch) {
        AXI4Bus256 mid_bus{}, raw_bus{};
        ddr_buf_chains[ch].peekDownstream(ddr_axi[ch], mid_bus);
        ddr_deints[ch].peekOutputs(mid_bus, raw_bus);

        auto& f = ddr_fsm[ch];
        raw_bus.ar_ready = (f.state.q == 0u);
        raw_bus.aw_ready = (f.state.q == 0u) && !raw_bus.ar_valid;
        raw_bus.w_ready  = (f.state.q == 2u);
        raw_bus.r_valid  = (f.state.q == 1u);
        raw_bus.r_id     = f.r_id.q;
        raw_bus.r_resp   = 0;
        raw_bus.r_last   = (f.r_beat_cnt.q == f.r_len.q);
        raw_bus.r_data   = {};
        raw_bus.b_valid  = (f.state.q == 3u);
        raw_bus.b_id     = f.b_id.q;
        raw_bus.b_resp   = 0;

        bool r_fire = raw_bus.r_valid && raw_bus.r_ready;
        if (f.state.q == 1u) {
            uint64_t beat_addr = f.r_addr.q + (static_cast<uint64_t>(f.r_beat_cnt.q) << f.r_size.q);
            raw_bus.r_data = readDDRBeat(beat_addr);
        }

        f.state.d = f.state.q;
        f.r_id.d = f.r_id.q; f.r_addr.d = f.r_addr.q; f.r_len.d = f.r_len.q;
        f.r_beat_cnt.d = f.r_beat_cnt.q; f.r_size.d = f.r_size.q;
        f.b_id.d = f.b_id.q; f.w_addr.d = f.w_addr.q;
        f.w_beat_cnt.d = f.w_beat_cnt.q; f.w_size.d = f.w_size.q;

        if (f.state.q == 0u) {
            if (raw_bus.ar_valid) {
                f.state.d = 1u;
                f.r_id.d = raw_bus.ar_id;
                f.r_addr.d = raw_bus.ar_addr;
                f.r_len.d = raw_bus.ar_len;
                f.r_beat_cnt.d = 0u;
                f.r_size.d = raw_bus.ar_size;
            } else if (raw_bus.aw_valid) {
                f.state.d = 2u;
                f.b_id.d = raw_bus.aw_id;
                f.w_addr.d = raw_bus.aw_addr;
                f.w_beat_cnt.d = 0u;
                f.w_size.d = raw_bus.aw_size;
            }
        } else if (f.state.q == 1u) {
            if (r_fire) {
                if (raw_bus.r_last) {
                    f.state.d = 0u;
                    f.r_beat_cnt.d = 0u;
                } else {
                    f.r_beat_cnt.d = static_cast<uint8_t>(f.r_beat_cnt.q + 1u);
                }
            }
        } else if (f.state.q == 2u) {
            if (raw_bus.w_valid) {
                uint64_t beat_addr = f.w_addr.q + (static_cast<uint64_t>(f.w_beat_cnt.q) << f.w_size.q);
                pending_ddr_writes[ch] = {true, ch, beat_addr & ~31ULL, raw_bus.w_data, raw_bus.w_strb};
                if (raw_bus.w_last) {
                    f.state.d = 3u;
                    f.w_beat_cnt.d = 0u;
                } else {
                    f.w_beat_cnt.d = static_cast<uint8_t>(f.w_beat_cnt.q + 1u);
                }
            }
        } else if (f.state.q == 3u) {
            if (raw_bus.b_ready) {
                f.state.d = 0u;
            }
        }

        ddr_deints[ch].evalComb(mid_bus, raw_bus);
        ddr_buf_chains[ch].evalComb(ddr_axi[ch], mid_bus);
    }

    // =========================================================================
    // 3. Evaluate Peripheral Submodules & Interrupt Routing
    // =========================================================================
    bool sys_t_v = false;
    uint64_t sys_t_b = 0;
    syscnt.evalComb(sys_t_v, sys_t_b);
    clint.evalComb(sys_t_v, sys_t_b);
    uartlite.evalComb();
    uart16550.evalComb();

    // IRQ source 10 (0x0a) = UART16550 (standard XiangShan / QEMU virt DTS), source 11 = UARTLite
    uint64_t ext_irqs = 0;
    if (uart16550.irq()) ext_irqs |= (1ULL << 10);
    if (uartlite.irq())  ext_irqs |= (1ULL << 11);
    plic.evalComb(ext_irqs);
}

void SoCMMIORouter::posedge() {
    for (const auto& pw : pending_ddr_writes) {
        if (pw.valid) {
            applyDDRBeatWrite(pw.ch, pw.beat_addr, pw.data, pw.strb);
        }
    }
    if (pending_uncached_ddr_write.valid) {
        applyDDRBeatWrite(pending_uncached_ddr_write.ch, pending_uncached_ddr_write.beat_addr,
                          pending_uncached_ddr_write.data, pending_uncached_ddr_write.strb);
        pending_uncached_ddr_write.valid = false;
    }
    if (pending_stub_write) {
        mmio_stub_regs[pending_stub_addr] = pending_stub_data;
        pending_stub_write = false;
    }

    for (auto& bc : ddr_buf_chains) bc.posedge();
    for (auto& di : ddr_deints) di.posedge();
    mmio_tl_buf_chain.posedge();
    sim_mmio_buf_chain.posedge();
    sim_mmio_deint.posedge();
    tl_aw_latched.posedge();
    tl_aw_id.posedge();
    tl_aw_addr.posedge();
    sim_mmio_fsm.posedge();
    for (auto& f : ddr_fsm) f.posedge();

    syscnt.posedge();
    clint.posedge();
    plic.posedge();
    uartlite.posedge();
    uart16550.posedge();
}

// =============================================================================
// SoCUncoreBridge (TargetBinder + OpenNCB_MMIO + OpenNCB_DDR + SoCMMIORouter)
// =============================================================================
void SoCUncoreBridge::copyMmioLinkFromSn(const ChiPortPins& sn_pins) noexcept {
    mmio_sn_pins.txsactive        = sn_pins.mmio_txsactive;
    mmio_sn_pins.tx_linkactivereq = sn_pins.mmio_tx_linkactivereq;
    mmio_sn_pins.tx_req_flitpend  = sn_pins.mmio_tx_req_flitpend;
    mmio_sn_pins.tx_req_flitv     = sn_pins.mmio_tx_req_flitv;
    mmio_sn_pins.tx_req_flit      = sn_pins.mmio_tx_req_flit;
    mmio_sn_pins.tx_dat_flitpend  = sn_pins.mmio_tx_dat_flitpend;
    mmio_sn_pins.tx_dat_flitv     = sn_pins.mmio_tx_dat_flitv;
    mmio_sn_pins.tx_dat_flit      = sn_pins.mmio_tx_dat_flit;
    mmio_sn_pins.rx_linkactiveack = sn_pins.mmio_rx_linkactiveack;
    mmio_sn_pins.rx_rsp_lcrdv     = sn_pins.mmio_rx_rsp_lcrdv;
    mmio_sn_pins.rx_dat_lcrdv     = sn_pins.mmio_rx_dat_lcrdv;
}

void SoCUncoreBridge::copyMmioLinkToSn(ChiPortPins& sn_pins) const noexcept {
    sn_pins.mmio_rxsactive        = mmio_sn_pins.rxsactive;
    sn_pins.mmio_tx_linkactiveack = mmio_sn_pins.tx_linkactiveack;
    sn_pins.mmio_tx_req_lcrdv     = mmio_sn_pins.tx_req_lcrdv;
    sn_pins.mmio_tx_dat_lcrdv     = mmio_sn_pins.tx_dat_lcrdv;
    sn_pins.mmio_rx_linkactivereq = mmio_sn_pins.rx_linkactivereq;
    sn_pins.mmio_rx_rsp_flitpend  = mmio_sn_pins.rx_rsp_flitpend;
    sn_pins.mmio_rx_rsp_flitv     = mmio_sn_pins.rx_rsp_flitv;
    sn_pins.mmio_rx_rsp_flit      = mmio_sn_pins.rx_rsp_flit;
    sn_pins.mmio_rx_dat_flitpend  = mmio_sn_pins.rx_dat_flitpend;
    sn_pins.mmio_rx_dat_flitv     = mmio_sn_pins.rx_dat_flitv;
    sn_pins.mmio_rx_dat_flit      = mmio_sn_pins.rx_dat_flit;
}

void SoCUncoreBridge::reset(bool rst) {
    in_reset_ = rst;
    raw_reset_ = rst;
    if (rst) {
        mmio_ncb.reset();
        for (auto& d : ddr_ncb) d.reset();
        soc.reset();
        mmio_sn_pins = ChiPortPins{};
        bound_llc_sn_ = nullptr;
    }
}

void SoCUncoreBridge::evalComb(bool in_reset, ChiPortPins& llc_sn_pins) {
    in_reset_ = in_reset;
    raw_reset_ = llc_sn_pins.raw_reset;
    bound_llc_sn_ = &llc_sn_pins;
    if (in_reset) {
        if (raw_reset_) {
            soc.syscnt.reset();
        } else {
            bool dummy_v = false;
            uint64_t dummy_b = 0;
            soc.syscnt.evalComb(dummy_v, dummy_b, /*bus_reset=*/true);
        }
        ddr_ncb[0].syncOutputs(true, llc_sn_pins);
        mmio_ncb.syncOutputs(true, mmio_sn_pins);
        copyMmioLinkToSn(llc_sn_pins);
        return;
    }

    // 1:1 XSTop.sv direct CHI links:
    //   llc_sn_pins        <-> chi_llcBridge_opt (ddr_ncb[0], single unified DDR channel)
    //   llc_sn_pins.mmio_* <-> chi_mmioBridge_opt (mmio_ncb, device/flash MMIO channel)
    copyMmioLinkFromSn(llc_sn_pins);
    ddr_ncb[0].syncOutputs(false, llc_sn_pins);
    mmio_ncb.syncOutputs(false, mmio_sn_pins);

    AXI4Bus256 mmio_axi{};
    std::array<AXI4Bus256, DefaultConfigParams::MemChannels> ddr_axi{};
    mmio_ncb.peekAxiOutputs(mmio_axi);
    ddr_ncb[0].peekAxiOutputs(ddr_axi[0]);

    soc.evalComb(mmio_axi, ddr_axi);

    mmio_ncb.evalComb(false, /*nodeID=*/1, mmio_sn_pins, mmio_axi);
    ddr_ncb[0].evalComb(false, /*nodeID=*/2, llc_sn_pins, ddr_axi[0]);
    copyMmioLinkToSn(llc_sn_pins);
}

void SoCUncoreBridge::posedge() {
    if (in_reset_) {
        if (!raw_reset_) {
            soc.syscnt.posedge();
        }
        return;
    }

    mmio_ncb.posedge();
    ddr_ncb[0].posedge();
    soc.posedge();

    if (bound_llc_sn_) {
        ddr_ncb[0].syncOutputs(false, *bound_llc_sn_);
        mmio_ncb.syncOutputs(false, mmio_sn_pins);
        copyMmioLinkToSn(*bound_llc_sn_);
    }
}

} // namespace gem5::kmhv3
