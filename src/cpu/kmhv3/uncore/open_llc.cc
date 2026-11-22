// 1:1 Chisel-to-C++ OpenLLC + XSTop TargetBinder Implementation
#include "cpu/kmhv3/uncore/open_llc.hh"

namespace gem5::kmhv3 {

OpenLLC::OpenLLC() {
    reset(true);
}

void OpenLLC::syncMmioFromSn() noexcept {
    mmio_out_pins.rxsactive        = sn.mmio_rxsactive;
    mmio_out_pins.syscoack         = false;
    mmio_out_pins.tx_linkactiveack = sn.mmio_tx_linkactiveack;
    mmio_out_pins.tx_req_lcrdv     = sn.mmio_tx_req_lcrdv;
    mmio_out_pins.tx_rsp_lcrdv     = false;
    mmio_out_pins.tx_dat_lcrdv     = sn.mmio_tx_dat_lcrdv;
    mmio_out_pins.rx_linkactivereq = sn.mmio_rx_linkactivereq;
    mmio_out_pins.rx_rsp_flitpend  = sn.mmio_rx_rsp_flitpend;
    mmio_out_pins.rx_rsp_flitv     = sn.mmio_rx_rsp_flitv;
    mmio_out_pins.rx_rsp_flit      = sn.mmio_rx_rsp_flit;
    mmio_out_pins.rx_dat_flitpend  = sn.mmio_rx_dat_flitpend;
    mmio_out_pins.rx_dat_flitv     = sn.mmio_rx_dat_flitv;
    mmio_out_pins.rx_dat_flit      = sn.mmio_rx_dat_flit;
    mmio_out_pins.rx_snp_flitpend  = false;
    mmio_out_pins.rx_snp_flitv     = false;
    mmio_out_pins.rx_snp_flit      = {};
}

void OpenLLC::syncMmioToSn() noexcept {
    sn.raw_reset             = in_reset;
    sn.has_mmio              = true;
    sn.mmio_txsactive        = mmio_out_pins.txsactive;
    sn.mmio_tx_linkactivereq = mmio_out_pins.tx_linkactivereq;
    sn.mmio_tx_req_flitpend  = mmio_out_pins.tx_req_flitpend;
    sn.mmio_tx_req_flitv     = mmio_out_pins.tx_req_flitv;
    sn.mmio_tx_req_flit      = mmio_out_pins.tx_req_flit;
    sn.mmio_tx_dat_flitpend  = mmio_out_pins.tx_dat_flitpend;
    sn.mmio_tx_dat_flitv     = mmio_out_pins.tx_dat_flitv;
    sn.mmio_tx_dat_flit      = mmio_out_pins.tx_dat_flit;
    sn.mmio_rx_linkactiveack = mmio_out_pins.rx_linkactiveack;
    sn.mmio_rx_rsp_lcrdv     = mmio_out_pins.rx_rsp_lcrdv;
    sn.mmio_rx_dat_lcrdv     = mmio_out_pins.rx_dat_lcrdv;
}

void OpenLLC::syncInternalLlcLink() noexcept {
    tb_llc_tx_mon.syncOutputs(in_reset, llc_rn_pins);
    rnLinkMonitor.syncOutputs(in_reset, llc_rn_pins);
}

void OpenLLC::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        chi_ready = false;
        reset_scan_idx = 0;
        tb_rx_mon.reset();
        tb_llc_tx_mon.reset();
        tb_mmio_tx_mon.reset();
        tb_snp_arb.reset();
        tb_rsp_arb.reset();
        tb_dat_arb.reset();
        llc_rn_pins = {};
        mmio_out_pins = {};

        rnLinkMonitor.reset();
        snLinkMonitor.reset();
        for (auto& s : slices) s.reset();
        rnRxRspArb.reset();
        rnRxDatArb.reset();
        rnRxSnpArb.reset();
        for (auto& m : xbar_snp_masks) m.reset();
        for (auto& v : xbar_snp_valid) v.reset();
        for (auto& b : xbar_snp_bits) b.reset();
        snTxReqArb.reset();
        snTxDatArb.reset();
        l3Miss_reg.reset();
        l3Miss = false;

        tb_rx_mon.syncOutputs(true, rn);
        tb_mmio_tx_mon.syncOutputs(true, mmio_out_pins);
        syncMmioToSn();
        snLinkMonitor.syncOutputs(true, sn);
        syncInternalLlcLink();
    } else {
        evalComb();
    }
}

void OpenLLC::evalComb() {
    if (in_reset) {
        chi_ready = false;
        l3Miss = false;
        tb_rx_mon.syncOutputs(true, rn);
        tb_mmio_tx_mon.syncOutputs(true, mmio_out_pins);
        syncMmioToSn();
        snLinkMonitor.syncOutputs(true, sn);
        return;
    }

    bool all_slices_ready = true;
    for (const auto& s : slices) {
        if (!s.isResetDone()) all_slices_ready = false;
    }
    reset_scan_idx = all_slices_ready ? SetsPerBank : (SetsPerBank - 1u - slices[0].getResetIdx());
    chi_ready = all_slices_ready;

    // Sync Moore link wires before combinational evaluation
    syncInternalLlcLink();
    syncMmioFromSn();

    // =========================================================================
    // Part A: TargetBinder (XSTop.sv: ReceiverLinkMonitor + SAM + 2x TransmitterLinkMonitor)
    // =========================================================================
    if (false) {
        tb_rx_mon.reset();
        tb_llc_tx_mon.reset();
        tb_mmio_tx_mon.reset();
        tb_snp_arb.reset();
        tb_rsp_arb.reset();
        tb_dat_arb.reset();
        tb_rx_mon.syncOutputs(true, rn);
        tb_llc_tx_mon.syncOutputs(true, llc_rn_pins);
        tb_mmio_tx_mon.syncOutputs(true, mmio_out_pins);
        syncMmioToSn();
    } else {
        bool dummy = false;
        bool tb_rx_snp_rdy = tb_rx_mon.txsnpReady();
        bool tb_rx_rsp_rdy = tb_rx_mon.txrspReady();
        bool tb_rx_dat_rdy = tb_rx_mon.txdatReady();

        bool llc_tx_req_rdy = tb_llc_tx_mon.txreqReady();
        bool llc_tx_rsp_rdy = tb_llc_tx_mon.txrspReady();
        bool llc_tx_dat_rdy = tb_llc_tx_mon.txdatReady();

        bool mmio_tx_req_rdy = tb_mmio_tx_mon.txreqReady();
        bool mmio_tx_dat_rdy = tb_mmio_tx_mon.txdatReady();

        bool tb_req_v = false, tb_rsp_v = false, tb_dat_v = false;
        chi::ChiReqFull tb_req_b{};
        chi::ChiRspFull tb_rsp_b{};
        chi::ChiDatFull tb_dat_b{};
        tb_rx_mon.evalComb(false, 0, 0, rn,
                           false, chi::ChiSnpFull{}, dummy,
                           false, chi::ChiRspFull{}, dummy,
                           false, chi::ChiDatFull{}, dummy,
                           false, tb_req_v, tb_req_b,
                           false, tb_rsp_v, tb_rsp_b,
                           false, tb_dat_v, tb_dat_b,
                           /*preserve_srcid=*/true, /*preserve_rx_ids=*/true);

        std::array<bool, 2> out_snp_v{};
        std::array<chi::ChiSnpFull, 2> out_snp_b{};
        std::array<bool, 2> out_rsp_v{};
        std::array<chi::ChiRspFull, 2> out_rsp_b{};
        std::array<bool, 2> out_dat_v{};
        std::array<chi::ChiDatFull, 2> out_dat_b{};

        tb_llc_tx_mon.evalComb(false, llc_rn_pins,
                               false, chi::ChiReqFull{}, dummy,
                               false, chi::ChiRspFull{}, dummy,
                               false, chi::ChiDatFull{}, dummy,
                               false, out_snp_v[0], out_snp_b[0],
                               false, out_rsp_v[0], out_rsp_b[0],
                               false, out_dat_v[0], out_dat_b[0]);

        tb_mmio_tx_mon.evalComb(false, mmio_out_pins,
                                false, chi::ChiReqFull{}, dummy,
                                false, chi::ChiRspFull{}, dummy,
                                false, chi::ChiDatFull{}, dummy,
                                false, out_snp_v[1], out_snp_b[1],
                                false, out_rsp_v[1], out_rsp_b[1],
                                false, out_dat_v[1], out_dat_b[1]);

        // SAM lookup (XSTop.sv:975-993): < 0x80000000 -> tgtID = 1 (Port 1: MMIO), >= 0x80000000 -> tgtID = nodeID (2: OpenLLC)
        const uint16_t llc_tgt = (nodeID & 0x7FFu);
        chi::ChiReqFull routed_req = tb_req_b;
        bool req_to_mmio = (((tb_req_b.txnID >> 11) & 1u) != 0u) || (tb_req_b.addr < 0x80000000ULL);
        routed_req.tgtID = req_to_mmio ? 1u : llc_tgt;

        bool rsp_to_llc  = (tb_rsp_b.tgtID == llc_tgt);
        bool dat_to_mmio = (tb_dat_b.tgtID == 1u) || (((tb_dat_b.txnID >> 11) & 1u) != 0u);
        bool dat_to_llc  = !dat_to_mmio && (tb_dat_b.tgtID == llc_tgt);

        uint64_t snp_m = (out_snp_v[0] ? 1ULL : 0ULL) | (out_snp_v[1] ? 2ULL : 0ULL);
        uint64_t rsp_m = (out_rsp_v[0] ? 1ULL : 0ULL) | (out_rsp_v[1] ? 2ULL : 0ULL);
        uint64_t dat_m = (out_dat_v[0] ? 1ULL : 0ULL) | (out_dat_v[1] ? 2ULL : 0ULL);

        bool arb_snp_v = false, arb_rsp_v = false, arb_dat_v = false;
        size_t arb_snp_ch = 0, arb_rsp_ch = 0, arb_dat_ch = 0;
        uint64_t arb_snp_oh = 0, arb_rsp_oh = 0, arb_dat_oh = 0;
        tb_snp_arb.evalComb(snp_m, tb_rx_snp_rdy, arb_snp_v, arb_snp_ch, arb_snp_oh);
        tb_rsp_arb.evalComb(rsp_m, tb_rx_rsp_rdy, arb_rsp_v, arb_rsp_ch, arb_rsp_oh);
        tb_dat_arb.evalComb(dat_m, tb_rx_dat_rdy, arb_dat_v, arb_dat_ch, arb_dat_oh);

        bool req_rdy = req_to_mmio ? mmio_tx_req_rdy : llc_tx_req_rdy;
        bool rsp_rdy = rsp_to_llc && llc_tx_rsp_rdy;
        bool dat_rdy = (dat_to_llc && llc_tx_dat_rdy) || (dat_to_mmio && mmio_tx_dat_rdy);

        tb_rx_mon.evalComb(false, 0, 0, rn,
                           arb_snp_v, arb_snp_v ? out_snp_b[arb_snp_ch] : chi::ChiSnpFull{}, dummy,
                           arb_rsp_v, arb_rsp_v ? out_rsp_b[arb_rsp_ch] : chi::ChiRspFull{}, dummy,
                           arb_dat_v, arb_dat_v ? out_dat_b[arb_dat_ch] : chi::ChiDatFull{}, dummy,
                           req_rdy, tb_req_v, tb_req_b,
                           rsp_rdy, tb_rsp_v, tb_rsp_b,
                           dat_rdy, tb_dat_v, tb_dat_b,
                           /*preserve_srcid=*/true, /*preserve_rx_ids=*/true);

        tb_llc_tx_mon.evalComb(false, llc_rn_pins,
                               tb_req_v && !req_to_mmio, routed_req, dummy,
                               tb_rsp_v && rsp_to_llc, tb_rsp_b, dummy,
                               tb_dat_v && dat_to_llc, tb_dat_b, dummy,
                               tb_rx_snp_rdy && ((arb_snp_oh & 1ULL) != 0ULL), out_snp_v[0], out_snp_b[0],
                               tb_rx_rsp_rdy && ((arb_rsp_oh & 1ULL) != 0ULL), out_rsp_v[0], out_rsp_b[0],
                               tb_rx_dat_rdy && ((arb_dat_oh & 1ULL) != 0ULL), out_dat_v[0], out_dat_b[0]);

        tb_mmio_tx_mon.evalComb(false, mmio_out_pins,
                                tb_req_v && req_to_mmio, routed_req, dummy,
                                false, chi::ChiRspFull{}, dummy,
                                tb_dat_v && dat_to_mmio, tb_dat_b, dummy,
                                tb_rx_snp_rdy && ((arb_snp_oh & 2ULL) != 0ULL), out_snp_v[1], out_snp_b[1],
                                tb_rx_rsp_rdy && ((arb_rsp_oh & 2ULL) != 0ULL), out_rsp_v[1], out_rsp_b[1],
                                tb_rx_dat_rdy && ((arb_dat_oh & 2ULL) != 0ULL), out_dat_v[1], out_dat_b[1]);
        syncMmioToSn();
    }

    // =========================================================================
    // Part B: OpenLLC Core (RNLinkMonitor + RNXbar + 4x Slice + SNXbar + SNLinkMonitor)
    // =========================================================================
    bool lm_rn_snp_rdy = rnLinkMonitor.txsnpReady();
    bool lm_rn_rsp_rdy = rnLinkMonitor.txrspReady();
    bool lm_rn_dat_rdy = rnLinkMonitor.txdatReady();

    bool lm_sn_req_rdy = snLinkMonitor.txreqReady();
    bool lm_sn_dat_rdy = snLinkMonitor.txdatReady();

    bool dummy_rdy = false;
    bool rn_in_req_v = false, rn_in_rsp_v = false, rn_in_dat_v = false;
    chi::ChiReqFull rn_in_req_b{};
    chi::ChiRspFull rn_in_rsp_b{};
    chi::ChiDatFull rn_in_dat_b{};
    rnLinkMonitor.evalComb(false, /*entranceID=*/0, nodeID, llc_rn_pins,
                           false, chi::ChiSnpFull{}, dummy_rdy,
                           false, chi::ChiRspFull{}, dummy_rdy,
                           false, chi::ChiDatFull{}, dummy_rdy,
                           false, rn_in_req_v, rn_in_req_b,
                           false, rn_in_rsp_v, rn_in_rsp_b,
                           false, rn_in_dat_v, rn_in_dat_b);

    bool sn_in_rsp_v = false, sn_in_dat_v = false;
    chi::ChiRspFull sn_in_rsp_b{};
    chi::ChiDatFull sn_in_dat_b{};
    snLinkMonitor.evalComb(false, nodeID, sn,
                           false, chi::ChiReqFull{}, dummy_rdy,
                           false, chi::ChiDatFull{}, dummy_rdy,
                           false, sn_in_rsp_v, sn_in_rsp_b,
                           false, sn_in_dat_v, sn_in_dat_b);

    uint64_t dummy_tag = 0; uint16_t dummy_set = 0; uint8_t req_bank = 0;
    llc::parseLLCAddress(rn_in_req_b.addr, dummy_tag, dummy_set, req_bank);
    uint8_t rsp_bank = static_cast<uint8_t>((rn_in_rsp_b.txnID >> 9) & 0x3u);
    uint8_t dat_bank = static_cast<uint8_t>((rn_in_dat_b.txnID >> 9) & 0x3u);
    uint8_t sn_rsp_bank = static_cast<uint8_t>((sn_in_rsp_b.txnID >> 9) & 0x3u);
    uint8_t sn_dat_bank = static_cast<uint8_t>((sn_in_dat_b.txnID >> 9) & 0x3u);

    // First-pass Slice peek for Xbar arbitration masks
    std::array<bool, Banks> s_rn_req_rdy{}, s_rn_rsp_rdy{}, s_rn_dat_rdy{};
    std::array<bool, Banks> s_rn_rxrsp_v{}, s_rn_rxdat_v{}, s_rn_rxsnp_v{};
    std::array<chi::ChiRspFull, Banks> s_rn_rxrsp_b{};
    std::array<chi::ChiDatFull, Banks> s_rn_rxdat_b{};
    std::array<chi::ChiSnpFull, Banks> s_rn_rxsnp_b{};
    std::array<bool, Banks> s_sn_txreq_v{}, s_sn_txdat_v{};
    std::array<chi::ChiReqFull, Banks> s_sn_txreq_b{};
    std::array<chi::ChiDatFull, Banks> s_sn_txdat_b{};
    std::array<bool, Banks> s_sn_rxrsp_rdy{}, s_sn_rxdat_rdy{};

    for (size_t b = 0; b < Banks; ++b) {
        slices[b].evalComb(static_cast<uint8_t>(b),
                           false, rn_in_req_b, s_rn_req_rdy[b],
                           false, rn_in_rsp_b, s_rn_rsp_rdy[b],
                           false, rn_in_dat_b, s_rn_dat_rdy[b],
                           false, s_rn_rxrsp_v[b], s_rn_rxrsp_b[b],
                           false, s_rn_rxdat_v[b], s_rn_rxdat_b[b],
                           false, s_rn_rxsnp_v[b], s_rn_rxsnp_b[b],
                           false, s_sn_txreq_v[b], s_sn_txreq_b[b],
                           false, s_sn_txdat_v[b], s_sn_txdat_b[b],
                           false, sn_in_rsp_b, s_sn_rxrsp_rdy[b],
                           false, sn_in_dat_b, s_sn_rxdat_rdy[b]);
    }

    // CHIXbar.scala:45-95 registered snpReqs & snpMasks in RNXbar!
    uint64_t m_rn_rsp = 0, m_rn_dat = 0, m_rn_snp = 0;
    uint64_t m_sn_req = 0, m_sn_dat = 0;
    for (size_t b = 0; b < Banks; ++b) {
        if (s_rn_rxrsp_v[b]) m_rn_rsp |= (1ULL << b);
        if (s_rn_rxdat_v[b]) m_rn_dat |= (1ULL << b);
        if (xbar_snp_valid[b].q && (xbar_snp_masks[b].q & 1u) != 0u) m_rn_snp |= (1ULL << b);
        if (s_sn_txreq_v[b]) m_sn_req |= (1ULL << b);
        if (s_sn_txdat_v[b]) m_sn_dat |= (1ULL << b);
    }

    bool xbar_rn_rsp_v = false, xbar_rn_dat_v = false, xbar_rn_snp_v = false;
    size_t xbar_rn_rsp_ch = 0, xbar_rn_dat_ch = 0, xbar_rn_snp_ch = 0;
    uint64_t xbar_rn_rsp_oh = 0, xbar_rn_dat_oh = 0, xbar_rn_snp_oh = 0;
    rnRxRspArb.evalComb(m_rn_rsp, lm_rn_rsp_rdy, xbar_rn_rsp_v, xbar_rn_rsp_ch, xbar_rn_rsp_oh);
    rnRxDatArb.evalComb(m_rn_dat, lm_rn_dat_rdy, xbar_rn_dat_v, xbar_rn_dat_ch, xbar_rn_dat_oh);
    rnRxSnpArb.evalComb(m_rn_snp, lm_rn_snp_rdy, xbar_rn_snp_v, xbar_rn_snp_ch, xbar_rn_snp_oh);

    std::array<bool, Banks> slice_snp_rdy{};
    for (size_t b = 0; b < Banks; ++b) {
        bool snp_fired_b = xbar_rn_snp_v && lm_rn_snp_rdy && (((xbar_rn_snp_oh >> b) & 1ULL) != 0ULL);
        uint8_t new_mask = static_cast<uint8_t>(xbar_snp_masks[b].q & (snp_fired_b ? ~1u : 0xFFu));
        slice_snp_rdy[b] = (xbar_snp_valid[b].q && new_mask == 0u) || (xbar_snp_masks[b].q == 0u);
    }

    bool xbar_sn_req_v = false, xbar_sn_dat_v = false;
    size_t xbar_sn_req_ch = 0, xbar_sn_dat_ch = 0;
    uint64_t xbar_sn_req_oh = 0, xbar_sn_dat_oh = 0;
    snTxReqArb.evalComb(m_sn_req, lm_sn_req_rdy, xbar_sn_req_v, xbar_sn_req_ch, xbar_sn_req_oh);
    snTxDatArb.evalComb(m_sn_dat, lm_sn_dat_rdy, xbar_sn_dat_v, xbar_sn_dat_ch, xbar_sn_dat_oh);

    bool any_l3_miss = false;
    for (size_t b = 0; b < Banks; ++b) {
        slices[b].evalComb(static_cast<uint8_t>(b),
                           rn_in_req_v && (req_bank == b), rn_in_req_b, s_rn_req_rdy[b],
                           rn_in_rsp_v && (rsp_bank == b), rn_in_rsp_b, s_rn_rsp_rdy[b],
                           rn_in_dat_v && (dat_bank == b), rn_in_dat_b, s_rn_dat_rdy[b],
                           lm_rn_rsp_rdy && (((xbar_rn_rsp_oh >> b) & 1ULL) != 0ULL), s_rn_rxrsp_v[b], s_rn_rxrsp_b[b],
                           lm_rn_dat_rdy && (((xbar_rn_dat_oh >> b) & 1ULL) != 0ULL), s_rn_rxdat_v[b], s_rn_rxdat_b[b],
                           slice_snp_rdy[b], s_rn_rxsnp_v[b], s_rn_rxsnp_b[b],
                           lm_sn_req_rdy && (((xbar_sn_req_oh >> b) & 1ULL) != 0ULL), s_sn_txreq_v[b], s_sn_txreq_b[b],
                           lm_sn_dat_rdy && (((xbar_sn_dat_oh >> b) & 1ULL) != 0ULL), s_sn_txdat_v[b], s_sn_txdat_b[b],
                           sn_in_rsp_v && (sn_rsp_bank == b), sn_in_rsp_b, s_sn_rxrsp_rdy[b],
                           sn_in_dat_v && (sn_dat_bank == b), sn_in_dat_b, s_sn_rxdat_rdy[b]);
        if (slices[b].hasL3Miss()) any_l3_miss = true;

        bool snp_fired_b = xbar_rn_snp_v && lm_rn_snp_rdy && (((xbar_rn_snp_oh >> b) & 1ULL) != 0ULL);
        uint8_t new_mask = static_cast<uint8_t>(xbar_snp_masks[b].q & (snp_fired_b ? ~1u : 0xFFu));
        if (s_rn_rxsnp_v[b] && slice_snp_rdy[b]) {
            xbar_snp_valid[b].d = true;
            xbar_snp_bits[b].d = s_rn_rxsnp_b[b];
            xbar_snp_masks[b].d = slices[b].getSnpMask();
        } else {
            xbar_snp_valid[b].d = xbar_snp_valid[b].q;
            xbar_snp_bits[b].d = xbar_snp_bits[b].q;
            xbar_snp_masks[b].d = new_mask;
        }
    }

    chi::ChiRspFull final_rn_rsp_b = xbar_rn_rsp_v ? s_rn_rxrsp_b[xbar_rn_rsp_ch] : chi::ChiRspFull{};
    chi::ChiDatFull final_rn_dat_b = xbar_rn_dat_v ? s_rn_rxdat_b[xbar_rn_dat_ch] : chi::ChiDatFull{};
    chi::ChiSnpFull final_rn_snp_b = xbar_rn_snp_v ? xbar_snp_bits[xbar_rn_snp_ch].q : chi::ChiSnpFull{};

    bool lm_snp_rdy_out = false, lm_rsp_rdy_out = false, lm_dat_rdy_out = false;
    rnLinkMonitor.evalComb(false, /*entranceID=*/0, nodeID, llc_rn_pins,
                           xbar_rn_snp_v, final_rn_snp_b, lm_snp_rdy_out,
                           xbar_rn_rsp_v, final_rn_rsp_b, lm_rsp_rdy_out,
                           xbar_rn_dat_v, final_rn_dat_b, lm_dat_rdy_out,
                           s_rn_req_rdy[req_bank], rn_in_req_v, rn_in_req_b,
                           s_rn_rsp_rdy[rsp_bank], rn_in_rsp_v, rn_in_rsp_b,
                           s_rn_dat_rdy[dat_bank], rn_in_dat_v, rn_in_dat_b);

    chi::ChiReqFull final_sn_req_b = xbar_sn_req_v ? s_sn_txreq_b[xbar_sn_req_ch] : chi::ChiReqFull{};
    chi::ChiDatFull final_sn_dat_b = xbar_sn_dat_v ? s_sn_txdat_b[xbar_sn_dat_ch] : chi::ChiDatFull{};

    bool sn_req_rdy_out = false, sn_dat_rdy_out = false;
    snLinkMonitor.evalComb(false, nodeID, sn,
                           xbar_sn_req_v, final_sn_req_b, sn_req_rdy_out,
                           xbar_sn_dat_v, final_sn_dat_b, sn_dat_rdy_out,
                           s_sn_rxrsp_rdy[sn_rsp_bank], sn_in_rsp_v, sn_in_rsp_b,
                           s_sn_rxdat_rdy[sn_dat_bank], sn_in_dat_v, sn_in_dat_b);

    l3Miss_reg.d = any_l3_miss;
    l3Miss = l3Miss_reg.q;
}

void OpenLLC::posedge() {
    if (in_reset) return;

    {
        tb_rx_mon.posedge();
        tb_llc_tx_mon.posedge();
        tb_mmio_tx_mon.posedge();
        tb_snp_arb.posedge();
        tb_rsp_arb.posedge();
        tb_dat_arb.posedge();
    }

    rnLinkMonitor.posedge();
    snLinkMonitor.posedge();
    for (auto& s : slices) s.posedge();
    rnRxRspArb.posedge();
    rnRxDatArb.posedge();
    rnRxSnpArb.posedge();
    for (auto& m : xbar_snp_masks) m.posedge();
    for (auto& v : xbar_snp_valid) v.posedge();
    for (auto& b : xbar_snp_bits) b.posedge();
    snTxReqArb.posedge();
    snTxDatArb.posedge();
    l3Miss_reg.posedge();

    bool all_slices_ready = true;
    for (const auto& s : slices) {
        if (!s.isResetDone()) all_slices_ready = false;
    }
    reset_scan_idx = all_slices_ready ? SetsPerBank : (SetsPerBank - 1u - slices[0].getResetIdx());
    chi_ready = all_slices_ready;
    l3Miss = l3Miss_reg.q;

    tb_rx_mon.syncOutputs(false, rn);
    syncInternalLlcLink();
    tb_mmio_tx_mon.syncOutputs(false, mmio_out_pins);
    syncMmioToSn();
    snLinkMonitor.syncOutputs(false, sn);
}

} // namespace gem5::kmhv3
