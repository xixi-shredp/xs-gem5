// 1:1 Chisel-to-C++ CoupledL2 Top Implementation
#include "cpu/kmhv3/uncore/coupled_l2.hh"
#include "cpu/kmhv3/uncore/open_llc.hh"

namespace gem5::kmhv3 {

CoupledL2::CoupledL2() {
    reset(true);
}

void CoupledL2::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        for (auto& s : slices) s.reset();
        prefetcher.reset();
        for (auto& tp : train_pipelines) tp.reset();
        for (auto& rp : resp_pipelines) rp.reset();
        mmioBridge.reset();
        linkMonitor.reset();
        rxrspPipe.reset();
        rxdatPipe.reset();
        txreqArb.reset();
        txrspArb.reset();
        txdatArb.reset();
        pCrdQueue_s2.reset();
        pCrdQueue_s3.reset();
        pcrdgrantArb.reset();

        bank0_ready = false;
        bank1_ready = false;
        bank2_ready = false;
        bank3_ready = false;
        for (auto& r : in_a_ready) r = false;
        for (auto& req : in_a_req) req = ChannelARequest{};
        for (auto& resp : out_d_resp) resp = ChannelDResponse{};
        for (auto& r : out_d_ready) r = true;
        axi_ram_free_cycle = 0;
        last_dram_write_line = ~0ULL;

        legacy_mode = false;
        for (auto& b : legacy_pending) {
            for (auto& m : b) m = LegacyPending{};
        }
        for (auto& ev : legacy_e_valid) ev.reset();
        for (auto& es : legacy_e_sink) es.reset();
        auto_chi_q.reset();
        auto_req_credits.reset();
        auto_rsp_credits.reset();
        auto_dat_credits.reset();

        linkMonitor.syncOutputs(chi);
        l2_hint = {};
        l2_tlb_req.req_valid = false;
        l2_tlb_req.req_vaddr = 0;
        l2_tlb_req.req_isPrefetch = false;
        l2Miss = io_l2Miss_REG.q;
        error_valid = false;
        error_address = 0;
    } else {
        evalComb();
    }
}

void CoupledL2::stepUnresetRegs() {
    allCanFire_d1.posedge();
    allCanFire_d2.posedge();
    allCanFire_e1.posedge();
    allCanFire_e2.posedge();
    allCanFire_e3.posedge();
    for (size_t i = 0; i < Banks; ++i) {
        sliceCanFire_d1[i].posedge();
        sliceCanFire_d2[i].posedge();
        sliceCanFire_e1[i].posedge();
        sliceCanFire_e2[i].posedge();
        sliceCanFire_e3[i].posedge();
    }
    for (auto& r : l1HintReadyReg) r.posedge();
    pCrdGrantValid_s1.posedge();
    pCrdGrantType_s1.posedge();
    pCrdGrantSrcID_s1.posedge();
    io_l2Miss_REG.posedge();
    linkMonitor.stepUnresetRegs();
}

void CoupledL2::evalComb() {
    if (in_reset) {
        // During reset, compute un-reset register next states (no hints firing -> _allCanFire_T_1 = true)
        allCanFire_d1.d = true;
        allCanFire_d2.d = allCanFire_d1.q;
        allCanFire_e1.d = true;
        allCanFire_e2.d = allCanFire_e1.q;
        allCanFire_e3.d = allCanFire_e2.q;
        for (size_t i = 0; i < Banks; ++i) {
            sliceCanFire_d1[i].d = false;
            sliceCanFire_d2[i].d = sliceCanFire_d1[i].q;
            sliceCanFire_e1[i].d = false;
            sliceCanFire_e2[i].d = sliceCanFire_e1[i].q;
            sliceCanFire_e3[i].d = sliceCanFire_e2.at(i).q;
            tl_in[i].a_ready = false;
            tl_in[i].b_valid = false;
            tl_in[i].c_ready = false;
            tl_in[i].d_valid = false;
            tl_in[i].e_ready = true;
            in_a_ready[i] = false;
        }
        mmio_in.a_ready = false;
        mmio_in.d_valid = false;
        l1HintReadyReg[0].d = false;
        l1HintReadyReg[1].d = false;
        pCrdGrantValid_s1.d = false;
        pCrdGrantType_s1.d = 0;
        pCrdGrantSrcID_s1.d = 0;
        io_l2Miss_REG.d = false;
        bank0_ready = bank1_ready = bank2_ready = bank3_ready = false;
        linkMonitor.evalResetComb(chi);
        linkMonitor.syncOutputs(chi);
        l2_hint = {};
        l2_tlb_req.req_valid = false;
        l2_tlb_req.req_vaddr = 0;
        l2_tlb_req.req_isPrefetch = false;
        l2Miss = io_l2Miss_REG.q;
        error_valid = false;
        error_address = 0;
        return;
    }

    if (legacy_mode) {
        stepLegacyAdapterComb();
    }

    // 1. Peek rxrspPipe and rxdatPipe outputs (1-entry pipeline regs)
    bool rxrsp_pipe_valid = !rxrspPipe.empty();
    chi::ChiRspFull rxrsp_pipe_bits = rxrsp_pipe_valid ? rxrspPipe.peekFront() : chi::ChiRspFull{};
    bool isPCrdGrant = rxrsp_pipe_valid && (rxrsp_pipe_bits.opcode == chi::RspOp::PCrdGrant);
    bool rsp_is_mmio = ((rxrsp_pipe_bits.txnID >> 11) & 1u) != 0u;
    uint8_t rsp_slice = static_cast<uint8_t>((rxrsp_pipe_bits.txnID >> 9) & 3u);

    chi::ChiRspFull rxrsp_restored = rxrsp_pipe_bits;
    rxrsp_restored.txnID = rsp_is_mmio ? (rxrsp_pipe_bits.txnID & 0x7FFu) : (rxrsp_pipe_bits.txnID & 0x1FFu);

    bool rxdat_pipe_valid = !rxdatPipe.empty();
    chi::ChiDatFull rxdat_pipe_bits = rxdat_pipe_valid ? rxdatPipe.peekFront() : chi::ChiDatFull{};
    bool dat_is_mmio = ((rxdat_pipe_bits.txnID >> 11) & 1u) != 0u;
    uint8_t dat_slice = static_cast<uint8_t>((rxdat_pipe_bits.txnID >> 9) & 3u);

    chi::ChiDatFull rxdat_restored = rxdat_pipe_bits;
    rxdat_restored.txnID = dat_is_mmio ? (rxdat_pipe_bits.txnID & 0x7FFu) : (rxdat_pipe_bits.txnID & 0x1FFu);

    // 2. pCrdQueue_s2 -> pCrdQueue_s3 -> pcrdgrantArb (80 inputs: 0..15 MMIO, 16..79 Slices 0..3 x 16)
    bool pcrd_s3_valid = !pCrdQueue_s3.empty();
    PCrdGranted pcrd_s3_front = pcrd_s3_valid ? pCrdQueue_s3.peekFront() : PCrdGranted{};

    auto mmio_pcrd_q = mmioBridge.getPCrdQueries();
    std::array<std::array<l2::L2PCrdQuery, MshrPerBank>, Banks> slice_pcrd_q{};
    for (size_t s = 0; s < Banks; ++s) slice_pcrd_q[s] = slices[s].getPCrdQueries();

    std::array<bool, l2::MmioEntries + Banks * MshrPerBank> pcrd_hits{};
    for (size_t i = 0; i < l2::MmioEntries; ++i) {
        pcrd_hits[i] = pcrd_s3_valid && mmio_pcrd_q[i].valid &&
                       (mmio_pcrd_q[i].pCrdType == pcrd_s3_front.pCrdType) &&
                       (mmio_pcrd_q[i].srcID == pcrd_s3_front.srcID);
    }
    for (size_t s = 0; s < Banks; ++s) {
        for (size_t m = 0; m < MshrPerBank; ++m) {
            size_t idx = l2::MmioEntries + s * MshrPerBank + m;
            pcrd_hits[idx] = pcrd_s3_valid && slice_pcrd_q[s][m].valid &&
                             (slice_pcrd_q[s][m].pCrdType == pcrd_s3_front.pCrdType) &&
                             (slice_pcrd_q[s][m].srcID == pcrd_s3_front.srcID);
        }
    }

    bool pcrd_arb_valid = false;
    size_t pcrd_arb_chosen = 0;
    std::array<bool, l2::MmioEntries + Banks * MshrPerBank> pcrd_arb_oh{};
    pcrdgrantArb.evalComb(pcrd_hits, /*out_ready=*/true, pcrd_arb_valid, pcrd_arb_chosen, pcrd_arb_oh);

    std::array<bool, l2::MmioEntries> mmio_pcrd_grants{};
    for (size_t i = 0; i < l2::MmioEntries; ++i) mmio_pcrd_grants[i] = pcrd_arb_oh[i];

    std::array<std::array<bool, MshrPerBank>, Banks> slice_pcrd_grants{};
    for (size_t s = 0; s < Banks; ++s) {
        for (size_t m = 0; m < MshrPerBank; ++m) {
            slice_pcrd_grants[s][m] = pcrd_arb_oh[l2::MmioEntries + s * MshrPerBank + m];
        }
    }

    bool pcrd_s3_enq_rdy_peek = pCrdQueue_s3.enqReady(pcrd_arb_valid);
    bool s2_er = false, s2_dv = false;
    PCrdGranted s2_db{};
    PCrdGranted s1_enq{pCrdGrantType_s1.q, pCrdGrantSrcID_s1.q};
    pCrdQueue_s2.evalComb(pCrdGrantValid_s1.q, s1_enq, pcrd_s3_enq_rdy_peek, s2_er, s2_dv, s2_db);

    bool s3_er = false, s3_dv = false;
    PCrdGranted s3_db{};
    pCrdQueue_s3.evalComb(s2_dv, s2_db, pcrd_arb_valid, s3_er, s3_dv, s3_db);

    // 3. Peek LinkMonitor RXSNP output (blocking Queue4 inside LinkMonitor)
    bool lm_txreq_rdy_peek = linkMonitor.txreqReady();
    bool lm_txrsp_rdy_peek = linkMonitor.txrspReady();
    bool lm_txdat_rdy_peek = linkMonitor.txdatReady();

    // Evaluate LinkMonitor once with rxsnp_ready=false, rxrsp/rxdat_ready=false to obtain rxsnp_valid/bits
    bool lm_txreq_rdy = false, lm_txrsp_rdy = false, lm_txdat_rdy = false;
    bool lm_rxsnp_v = false, lm_rxrsp_v = false, lm_rxdat_v = false;
    chi::ChiSnpFull lm_rxsnp_b{};
    chi::ChiRspFull lm_rxrsp_b{};
    chi::ChiDatFull lm_rxdat_b{};
    linkMonitor.evalComb(nodeID, chi,
                         false, chi::ChiReqFull{}, lm_txreq_rdy,
                         false, chi::ChiRspFull{}, lm_txrsp_rdy,
                         false, chi::ChiDatFull{}, lm_txdat_rdy,
                         false, lm_rxsnp_v, lm_rxsnp_b,
                         false, lm_rxrsp_v, lm_rxrsp_b,
                         false, lm_rxdat_v, lm_rxdat_b);
    uint8_t snp_slice = static_cast<uint8_t>((lm_rxsnp_b.addr >> 3) & 3u);

    // 4. First-pass slice & MMIO evaluation to obtain raw d_valid, l1Hint, and TXREQ/TXRSP/TXDAT candidates
    bool allCanFire = allCanFire_d2.q && allCanFire_e3.q;
    std::array<bool, Banks> sliceCanFire{};
    for (size_t i = 0; i < Banks; ++i) {
        sliceCanFire[i] = sliceCanFire_d2[i].q || sliceCanFire_e3[i].q;
    }

    std::array<l2::L2SliceTLPorts, Banks> slice_tl = tl_in;
    std::array<bool, Banks + 1> txreq_v{};
    std::array<chi::ChiReqFull, Banks + 1> txreq_b{};
    std::array<bool, Banks> txrsp_v{};
    std::array<chi::ChiRspFull, Banks> txrsp_b{};
    std::array<bool, Banks + 1> txdat_v{};
    std::array<chi::ChiDatFull, Banks + 1> txdat_b{};
    std::array<l2::L2HintInside, Banks> slice_hints{};
    std::array<bool, Banks> slice_miss{};
    std::array<bool, Banks> slice_err_v{}, slice_err_bv{};
    std::array<uint64_t, Banks> slice_err_addr{};
    std::array<bool, Banks> slice_rxsnp_rdy{}, slice_rxrsp_rdy{}, slice_rxdat_rdy{};

    // Peek Prefetcher registered req outputs & resp_in_ready for resp_pipelines
    std::array<bool, Banks> pf_resp_pipe_out_v{};
    std::array<l2::L2PrefetchResp, Banks> pf_resp_pipe_out_b{};
    for (size_t i = 0; i < Banks; ++i) {
        pf_resp_pipe_out_v[i] = !resp_pipelines[i].empty();
        pf_resp_pipe_out_b[i] = resp_pipelines[i].peekFront();
    }
    std::array<bool, Banks> pf_req_v{};
    std::array<l2::L2PrefetchReq, Banks> pf_req_b{};
    std::array<bool, Banks> pf_resp_rdy_peek{};
    prefetcher.peekSliceInputs(pf_req_v, pf_req_b, pf_resp_pipe_out_v, pf_resp_rdy_peek);

    std::array<bool, Banks> slice_pft_resp_rdy{};
    for (size_t i = 0; i < Banks; ++i) {
        slice_pft_resp_rdy[i] = resp_pipelines[i].enqReady(pf_resp_rdy_peek[i]);
    }

    std::array<bool, Banks> slice_pft_req_rdy{};
    std::array<bool, Banks> slice_pft_train_v{};
    std::array<l2::L2SlicePrefetchTrain, Banks> slice_pft_train_b{};
    std::array<bool, Banks> slice_pft_resp_v{};
    std::array<typename l2::L2GrantBuffer::PftRespEntry, Banks> slice_pft_resp_b{};
    std::array<bool, Banks> slice_cdp_trig_v{};
    std::array<l2::L2CDPDetectTask512, Banks> slice_cdp_trig_b{};

    // Note: raw slice d_valid & l1Hint_out.valid & tx_*_valid do NOT depend on d_ready / l1Hint_ready / tx_*_ready!
    for (size_t i = 0; i < Banks; ++i) {
        bool s_snp_v = lm_rxsnp_v && (snp_slice == i);
        bool s_rsp_v = rxrsp_pipe_valid && !rsp_is_mmio && !isPCrdGrant && (rsp_slice == i);
        bool s_dat_v = rxdat_pipe_valid && !dat_is_mmio && (dat_slice == i);
        slice_tl[i].d_ready = false;
        slices[i].evalComb(static_cast<uint8_t>(i), slice_tl[i],
                           /*tx_req_ready=*/false, txreq_v[i], txreq_b[i],
                           /*tx_rsp_ready=*/false, txrsp_v[i], txrsp_b[i],
                           /*tx_dat_ready=*/false, txdat_v[i], txdat_b[i],
                           s_snp_v, lm_rxsnp_b, slice_rxsnp_rdy[i],
                           s_rsp_v, rxrsp_restored, slice_rxrsp_rdy[i],
                           s_dat_v, rxdat_restored, slice_rxdat_rdy[i],
                           slice_pcrd_grants[i],
                           /*l1Hint_ready=*/false, slice_hints[i],
                           pf_req_v[i], pf_req_b[i], slice_pft_req_rdy[i],
                           slice_pft_train_v[i], slice_pft_train_b[i],
                           slice_pft_resp_rdy[i], slice_pft_resp_v[i], slice_pft_resp_b[i],
                           slice_cdp_trig_v[i], slice_cdp_trig_b[i],
                           slice_miss[i], slice_err_v[i], slice_err_bv[i], slice_err_addr[i]);
    }

    l2::L2MMIOTLPorts mmio_bus = mmio_in;
    bool mmio_rxrsp_rdy = true, mmio_rxdat_rdy = false;
    mmioBridge.evalComb(mmio_bus,
                        /*tx_req_ready=*/false, txreq_v[Banks], txreq_b[Banks],
                        /*tx_dat_ready=*/false, txdat_v[Banks], txdat_b[Banks],
                        rxrsp_pipe_valid && rsp_is_mmio && !isPCrdGrant, rxrsp_restored, mmio_rxrsp_rdy,
                        rxdat_pipe_valid && dat_is_mmio, rxdat_restored, mmio_rxdat_rdy,
                        mmio_pcrd_grants);

    // 5. Compute exact D-channel gating (CoupledL2.sv:2250-2285) and L1Hint arbitration (CoupledL2.sv:27750-27790)
    bool any_releaseSourceD = false;
    for (size_t i = 0; i < Banks; ++i) {
        if (sliceCanFire[i] && !slice_tl[i].d_valid) any_releaseSourceD = true;
    }
    std::array<bool, Banks> canFireD{};
    for (size_t i = 0; i < Banks; ++i) {
        canFireD[i] = sliceCanFire[i] || allCanFire || any_releaseSourceD;
    }

    // L1Hint arbiters: ch 0 takes slice 0 & 2 (priority 0 > 2); ch 1 takes slice 1 & 3 (priority 1 > 3)
    // Ready to arbiter out is !l1HintReadyReg[ch].q
    std::array<bool, 2> arb_hint_valid{false, false};
    std::array<size_t, 2> arb_hint_chosen{0, 0};
    std::array<l2::L2HintInside, 2> arb_hint_bits{};
    std::array<bool, Banks> slice_l1Hint_ready{false, false, false, false};

    for (size_t ch = 0; ch < 2; ++ch) {
        bool out_rdy = !l1HintReadyReg[ch].q;
        size_t s_first = ch;      // 0 or 1
        size_t s_second = ch + 2; // 2 or 3
        bool v_first = slice_hints[s_first].valid && slice_hints[s_first].isDcache;
        bool v_second = slice_hints[s_second].valid && slice_hints[s_second].isDcache;

        arb_hint_valid[ch] = v_first || v_second;
        if (v_first) {
            arb_hint_chosen[ch] = s_first;
            arb_hint_bits[ch] = slice_hints[s_first];
        } else {
            arb_hint_chosen[ch] = s_second;
            arb_hint_bits[ch] = slice_hints[s_second];
        }
        // Notice in CoupledL2.sv:29600: slice l1Hint_ready = (arb_in_ready & isDcache) | ~isDcache!
        bool in_rdy_first = out_rdy;
        bool in_rdy_second = out_rdy && !v_first;
        slice_l1Hint_ready[s_first] = slice_hints[s_first].isDcache ? in_rdy_first : true;
        slice_l1Hint_ready[s_second] = slice_hints[s_second].isDcache ? in_rdy_second : true;
    }

    std::array<bool, 2> hintFire{};
    for (size_t ch = 0; ch < 2; ++ch) {
        hintFire[ch] = !l1HintReadyReg[ch].q && arb_hint_valid[ch] && arb_hint_bits[ch].hasData;
        l2_hint[ch].valid = hintFire[ch];
        l2_hint[ch].sourceId = arb_hint_bits[ch].sourceId;
        l2_hint[ch].isKeyword = arb_hint_bits[ch].isKeyword;
    }

    // 6. Arbitrate TXREQ (TwoLevelRRArbiter5), TXRSP (FastArbiter4), TXDAT (FastArbiter5)
    bool txreq_out_v = false;
    size_t txreq_ch = 0;
    std::array<bool, Banks + 1> txreq_oh{};
    txreqArb.evalComb(txreq_v, lm_txreq_rdy_peek, txreq_out_v, txreq_ch, txreq_oh);
    chi::ChiReqFull txreq_out_b = txreq_out_v ? txreq_b[txreq_ch] : chi::ChiReqFull{};
    if (txreq_oh[Banks] && txreq_v[Banks]) {
        txreq_out_b.txnID = static_cast<uint16_t>(0x800u | (txreq_out_b.txnID & 0x7FFu));
    } else {
        txreq_out_b.txnID = static_cast<uint16_t>(((txreq_ch & 3u) << 9) | (txreq_out_b.txnID & 0x1FFu));
    }

    uint64_t txrsp_mask = 0;
    for (size_t i = 0; i < Banks; ++i) if (txrsp_v[i]) txrsp_mask |= (1ULL << i);
    bool txrsp_out_v = false;
    size_t txrsp_ch = 0;
    uint64_t txrsp_oh = 0;
    txrspArb.evalComb(txrsp_mask, lm_txrsp_rdy_peek, txrsp_out_v, txrsp_ch, txrsp_oh);
    chi::ChiRspFull txrsp_out_b = txrsp_out_v ? txrsp_b[txrsp_ch] : chi::ChiRspFull{};

    uint64_t txdat_mask = 0;
    for (size_t i = 0; i < Banks + 1; ++i) if (txdat_v[i]) txdat_mask |= (1ULL << i);
    bool txdat_out_v = false;
    size_t txdat_ch = 0;
    uint64_t txdat_oh = 0;
    txdatArb.evalComb(txdat_mask, lm_txdat_rdy_peek, txdat_out_v, txdat_ch, txdat_oh);
    chi::ChiDatFull txdat_out_b = txdat_out_v ? txdat_b[txdat_ch] : chi::ChiDatFull{};

    // 7. Final second-pass evaluation of Slices & MMIOBridge with exact ready signals
    for (size_t i = 0; i < Banks; ++i) {
        slice_tl[i] = tl_in[i];
        slice_tl[i].d_ready = tl_in[i].d_ready && canFireD[i];
        bool s_snp_v = lm_rxsnp_v && (snp_slice == i);
        bool s_rsp_v = rxrsp_pipe_valid && !rsp_is_mmio && !isPCrdGrant && (rsp_slice == i);
        bool s_dat_v = rxdat_pipe_valid && !dat_is_mmio && (dat_slice == i);

        slices[i].evalComb(static_cast<uint8_t>(i), slice_tl[i],
                           lm_txreq_rdy_peek && txreq_oh[i], txreq_v[i], txreq_b[i],
                           lm_txrsp_rdy_peek && (((txrsp_oh >> i) & 1ULL) != 0ULL), txrsp_v[i], txrsp_b[i],
                           lm_txdat_rdy_peek && (((txdat_oh >> i) & 1ULL) != 0ULL), txdat_v[i], txdat_b[i],
                           s_snp_v, lm_rxsnp_b, slice_rxsnp_rdy[i],
                           s_rsp_v, rxrsp_restored, slice_rxrsp_rdy[i],
                           s_dat_v, rxdat_restored, slice_rxdat_rdy[i],
                           slice_pcrd_grants[i],
                           slice_l1Hint_ready[i], slice_hints[i],
                           pf_req_v[i], pf_req_b[i], slice_pft_req_rdy[i],
                           slice_pft_train_v[i], slice_pft_train_b[i],
                           slice_pft_resp_rdy[i], slice_pft_resp_v[i], slice_pft_resp_b[i],
                           slice_cdp_trig_v[i], slice_cdp_trig_b[i],
                           slice_miss[i], slice_err_v[i], slice_err_bv[i], slice_err_addr[i]);

        // Export TileLink outputs with address restoration on B & canFire gating on D
        tl_in[i].a_ready = slice_tl[i].a_ready;
        tl_in[i].b_valid = slice_tl[i].b_valid;
        tl_in[i].b_opcode = slice_tl[i].b_opcode;
        tl_in[i].b_param = slice_tl[i].b_param;
        tl_in[i].b_address = l2::restoreFullAddress(slice_tl[i].b_address, static_cast<uint8_t>(i));
        tl_in[i].b_data = slice_tl[i].b_data;
        tl_in[i].c_ready = slice_tl[i].c_ready;
        tl_in[i].d_valid = slice_tl[i].d_valid && canFireD[i];
        tl_in[i].d_opcode = slice_tl[i].d_opcode;
        tl_in[i].d_param = slice_tl[i].d_param;
        tl_in[i].d_size = slice_tl[i].d_size;
        tl_in[i].d_source = slice_tl[i].d_source;
        tl_in[i].d_sink = slice_tl[i].d_sink;
        tl_in[i].d_denied = slice_tl[i].d_denied;
        tl_in[i].d_echo_isKeyword = slice_tl[i].d_echo_isKeyword;
        tl_in[i].d_data = slice_tl[i].d_data;
        tl_in[i].d_corrupt = slice_tl[i].d_corrupt;
        tl_in[i].e_ready = slice_tl[i].e_ready;
        in_a_ready[i] = tl_in[i].a_ready;
    }

    mmioBridge.evalComb(mmio_in,
                        lm_txreq_rdy_peek && txreq_oh[Banks], txreq_v[Banks], txreq_b[Banks],
                        lm_txdat_rdy_peek && (((txdat_oh >> Banks) & 1ULL) != 0ULL), txdat_v[Banks], txdat_b[Banks],
                        rxrsp_pipe_valid && rsp_is_mmio && !isPCrdGrant, rxrsp_restored, mmio_rxrsp_rdy,
                        rxdat_pipe_valid && dat_is_mmio, rxdat_restored, mmio_rxdat_rdy,
                        mmio_pcrd_grants);

    // 7b. Evaluate Prefetcher, train_pipelines[0..3], and resp_pipelines[0..3] (CoupledL2.sv:29010-30005)
    std::array<bool, Banks> pf_train_in_v{};
    std::array<l2::L2PrefetchTrain, Banks> pf_train_in_b{};
    for (size_t i = 0; i < Banks; ++i) {
        pf_train_in_v[i] = !train_pipelines[i].empty();
        {
            const auto& st = train_pipelines[i].peekFront();
            auto& ft = pf_train_in_b[i];
            ft.tag = static_cast<uint32_t>(((st.tag & 0x3FFFFFFFULL) << 2) | ((st.set >> 8) & 0x3u));
            ft.set = static_cast<uint16_t>(((st.set & 0xFFu) << 2) | (i & 0x3u));
            ft.needT = st.needT;
            ft.source = st.source;
            ft.vaddr = st.vaddr & 0xFFFFFFFFFFFULL;
            ft.hit = st.hit;
            ft.prefetched = st.prefetched;
            ft.pfsource = st.pfsource & 0xFu;
            ft.reqsource = st.reqsource & 0x1Fu;
            ft.evict_tag = static_cast<uint32_t>(((st.evict_tag & 0x3FFFFFFFULL) << 2) | ((st.evict_set >> 8) & 0x3u));
            ft.evict_set = static_cast<uint16_t>(((st.evict_set & 0xFFu) << 2) | (i & 0x3u));
            ft.cdp_vpn_train_valid = st.cdp_vpn_train_valid;
            ft.cdp_filter_train_hit = st.cdp_filter_train_hit;
            ft.cdp_filter_train_evict = st.cdp_filter_train_evict;
            ft.is_cdp_train = st.is_cdp_train;
            ft.is_other_train = st.is_other_train;
        }
    }

    std::array<bool, Banks> pf_train_rdy{};
    std::array<bool, Banks> pf_resp_rdy{};
    std::array<bool, Banks> pf_req_v_out{};
    std::array<l2::L2PrefetchReq, Banks> pf_req_b_out{};
    prefetcher.evalComb(pfCtrlFromCore, pf_recv_in,
                        pf_train_in_v, pf_train_in_b, pf_train_rdy,
                        pf_resp_pipe_out_v, pf_resp_pipe_out_b, pf_resp_rdy,
                        slice_cdp_trig_v, slice_cdp_trig_b,
                        l2_tlb_req,
                        slice_pft_req_rdy, pf_req_v_out, pf_req_b_out);

    for (size_t i = 0; i < Banks; ++i) {
        bool tp_er = false, tp_dv = false;
        l2::L2SlicePrefetchTrain tp_db{};
        train_pipelines[i].evalComb(slice_pft_train_v[i], slice_pft_train_b[i], pf_train_rdy[i],
                                    tp_er, tp_dv, tp_db);

        l2::L2PrefetchResp rp_in{};
        rp_in.tag = static_cast<uint32_t>(((slice_pft_resp_b[i].tag & 0x3FFFFFFFULL) << 2) |
                                          ((slice_pft_resp_b[i].set >> 8) & 0x3u));
        rp_in.set = static_cast<uint16_t>(((slice_pft_resp_b[i].set & 0xFFu) << 2) | (i & 0x3u));
        rp_in.vaddr = slice_pft_resp_b[i].vaddr & 0xFFFFFFFFFFFULL;
        rp_in.pfSource = slice_pft_resp_b[i].pfSource & 0x1Fu;
        bool rp_er = false, rp_dv = false;
        l2::L2PrefetchResp rp_db{};
        resp_pipelines[i].evalComb(slice_pft_resp_v[i], rp_in, pf_resp_rdy[i],
                                   rp_er, rp_dv, rp_db);
    }

    // 8. Final rxrspPipe, rxdatPipe, and LinkMonitor evaluation
    bool rxrsp_deq_ready = isPCrdGrant ? true : (rsp_is_mmio ? mmio_rxrsp_rdy : slice_rxrsp_rdy[rsp_slice]);
    bool rxdat_deq_ready = dat_is_mmio ? mmio_rxdat_rdy : slice_rxdat_rdy[dat_slice];

    bool rxrsp_enq_rdy_peek = rxrspPipe.enqReady(rxrsp_deq_ready);
    bool rxdat_enq_rdy_peek = rxdatPipe.enqReady(rxdat_deq_ready);
    bool rxsnp_ready = slice_rxsnp_rdy[snp_slice];

    linkMonitor.evalComb(nodeID, chi,
                         txreq_out_v, txreq_out_b, lm_txreq_rdy,
                         txrsp_out_v, txrsp_out_b, lm_txrsp_rdy,
                         txdat_out_v, txdat_out_b, lm_txdat_rdy,
                         rxsnp_ready, lm_rxsnp_v, lm_rxsnp_b,
                         rxrsp_enq_rdy_peek, lm_rxrsp_v, lm_rxrsp_b,
                         rxdat_enq_rdy_peek, lm_rxdat_v, lm_rxdat_b);

    bool rsp_p_er = false, rsp_p_dv = false;
    chi::ChiRspFull rsp_p_db{};
    rxrspPipe.evalComb(lm_rxrsp_v, lm_rxrsp_b, rxrsp_deq_ready, rsp_p_er, rsp_p_dv, rsp_p_db);

    bool dat_p_er = false, dat_p_dv = false;
    chi::ChiDatFull dat_p_db{};
    rxdatPipe.evalComb(lm_rxdat_v, lm_rxdat_b, rxdat_deq_ready, dat_p_er, dat_p_dv, dat_p_db);

    // 9. Update top-level un-reset shift registers & outputs
    bool no_hint_fire = !hintFire[0] && !hintFire[1];
    allCanFire_d1.d = no_hint_fire;
    allCanFire_d2.d = allCanFire_d1.q;
    allCanFire_e1.d = no_hint_fire;
    allCanFire_e2.d = allCanFire_e1.q;
    allCanFire_e3.d = allCanFire_e2.q;

    for (size_t i = 0; i < Banks; ++i) {
        bool matched = (hintFire[0] && arb_hint_chosen[0] == i) ||
                       (hintFire[1] && arb_hint_chosen[1] == i);
        sliceCanFire_d1[i].d = matched;
        sliceCanFire_d2[i].d = sliceCanFire_d1[i].q;
        sliceCanFire_e1[i].d = matched;
        sliceCanFire_e2[i].d = sliceCanFire_e1[i].q;
        sliceCanFire_e3[i].d = sliceCanFire_e2[i].q;
    }

    l1HintReadyReg[0].d = hintFire[0];
    l1HintReadyReg[1].d = hintFire[1];

    pCrdGrantValid_s1.d = isPCrdGrant;
    pCrdGrantType_s1.d = rxrsp_pipe_bits.pCrdType;
    pCrdGrantSrcID_s1.d = rxrsp_pipe_bits.srcID;

    io_l2Miss_REG.d = slice_miss[0] || slice_miss[1] || slice_miss[2] || slice_miss[3];
    l2Miss = io_l2Miss_REG.q;

    error_valid = false;
    error_address = 0;
    for (size_t i = 0; i < Banks; ++i) {
        if (slice_err_v[i]) {
            error_valid = slice_err_bv[i];
            error_address = slice_err_addr[i];
            break;
        }
    }

    bank0_ready = tl_in[0].a_ready;
    bank1_ready = tl_in[1].a_ready;
    bank2_ready = tl_in[2].a_ready;
    bank3_ready = tl_in[3].a_ready;
}

void CoupledL2::posedge() {
    if (in_reset) {
        evalComb();
        stepUnresetRegs();
        evalComb();
        return;
    }
    if (!fast_tile_mode) {
        evalComb();
    }
    stepUnresetRegs();

    for (auto& s : slices) s.posedge();
    prefetcher.posedge();
    for (auto& tp : train_pipelines) tp.posedge();
    for (auto& rp : resp_pipelines) rp.posedge();
    mmioBridge.posedge();
    linkMonitor.posedge();
    rxrspPipe.posedge();
    rxdatPipe.posedge();
    txreqArb.posedge();
    txrspArb.posedge();
    txdatArb.posedge();
    pCrdQueue_s2.posedge();
    pCrdQueue_s3.posedge();
    pcrdgrantArb.posedge();

    if (legacy_mode) {
        stepLegacyAdapterPosedge();
    }

    // Refresh combinational output pins from newly updated .q registers
    if (fast_tile_mode) {
        linkMonitor.syncOutputs(chi);
        l2Miss = io_l2Miss_REG.q;
    } else {
        evalComb();
    }
}

// =============================================================================
// Legacy Standalone Adapter (only active when legacy request() is called)
// Drives real 2-phase L2Slice TileLink & CHI ports with zero magic formulas!
// =============================================================================
void CoupledL2::stepLegacyAdapterComb() {
    // Auto-activate CHI link and return 2-beat CompData for CHI requests
    chi.tx_linkactiveack = chi.tx_linkactivereq;
    chi.rx_linkactivereq = true;
    chi.rxsactive = true;
    chi.syscoack = chi.syscoreq;

    chi.tx_req_lcrdv = (auto_req_credits.q > 0u);
    chi.tx_rsp_lcrdv = (auto_rsp_credits.q > 0u);
    chi.tx_dat_lcrdv = (auto_dat_credits.q > 0u);

    bool q_dv = !auto_chi_q.empty() && chi.rx_linkactiveack;
    AutoChiBeat front = q_dv ? auto_chi_q.peekFront() : AutoChiBeat{};
    chi.rx_rsp_flitpend = q_dv && front.is_rsp;
    chi.rx_rsp_flitv    = q_dv && front.is_rsp;
    chi.rx_rsp_flit     = (q_dv && front.is_rsp) ? front.rsp.pack() : std::array<uint32_t, 3>{};
    chi.rx_dat_flitpend = q_dv && !front.is_rsp;
    chi.rx_dat_flitv    = q_dv && !front.is_rsp;
    chi.rx_dat_flit     = (q_dv && !front.is_rsp) ? front.dat.pack() : std::array<uint32_t, 14>{};

    for (size_t b = 0; b < Banks; ++b) {
        tl_in[b].a_valid = false;
        for (size_t m = 0; m < MshrPerBank; ++m) {
            const auto& lp = legacy_pending[b][m];
            if (lp.valid && !lp.a_sent) {
                tl_in[b].a_valid = true;
                tl_in[b].a_opcode = (lp.opcode == 0u || lp.opcode == 1u) ? l2::TLOp::AcquireBlock : lp.opcode;
                tl_in[b].a_param = (lp.opcode == 0u || lp.opcode == 1u) ? l2::TLPerm::NtoT : 0u;
                tl_in[b].a_size = 6u;
                tl_in[b].a_source = static_cast<uint8_t>(0x40u + m);
                tl_in[b].a_address = lp.address & ~63ULL;
                tl_in[b].a_user_reqSource = 2u;
                break;
            }
        }
        tl_in[b].b_ready = true;
        tl_in[b].d_ready = true;
        tl_in[b].e_valid = legacy_e_valid[b].q;
        tl_in[b].e_sink  = legacy_e_sink[b].q;
    }
}

void CoupledL2::stepLegacyAdapterPosedge() {
    for (size_t p = 0; p < Banks; ++p) {
        if (out_d_resp[p].valid && out_d_ready[p]) {
            out_d_resp[p].valid = false;
        }
    }

    for (size_t b = 0; b < Banks; ++b) {
        legacy_e_valid[b].d = false;
        legacy_e_sink[b].d = legacy_e_sink[b].q;

        if (tl_in[b].a_valid && tl_in[b].a_ready) {
            uint8_t idx = static_cast<uint8_t>((tl_in[b].a_source - 0x40u) & 0xFu);
            legacy_pending[b][idx].a_sent = true;
        }

        if (tl_in[b].d_valid && tl_in[b].d_ready) {
            uint8_t idx = static_cast<uint8_t>((tl_in[b].d_source - 0x40u) & 0xFu);
            auto& lp = legacy_pending[b][idx];
            bool has_data = (tl_in[b].d_opcode & 1u) != 0u;
            bool is_grant = (tl_in[b].d_opcode == l2::TLOp::Grant || tl_in[b].d_opcode == l2::TLOp::GrantData);
            lp.d_beats_seen++;
            if (!has_data || lp.d_beats_seen >= 2u) {
                if (is_grant) {
                    legacy_e_valid[b].d = true;
                    legacy_e_sink[b].d = tl_in[b].d_sink;
                }
                size_t p = lp.req_port & 3u;
                out_d_resp[p].valid = true;
                out_d_resp[p].source = lp.orig_source;
                out_d_resp[p].address = lp.address;
                out_d_resp[p].size = lp.size;
                out_d_resp[p].opcode = (lp.opcode == 4u) ? 1u : 0u;
                out_d_resp[p].data = tl_in[b].d_data.words[0];
                lp.valid = false;
            }
        }
        legacy_e_valid[b].posedge();
        legacy_e_sink[b].posedge();
    }

    // CHI auto-responder queue
    bool q_deq = !auto_chi_q.empty() && chi.rx_linkactiveack;
    bool q_enq = false;
    AutoChiBeat enq_beat{};
    static bool pending_second_beat = false;
    static chi::ChiDatFull second_beat_dat{};

    if (pending_second_beat && !auto_chi_q.full()) {
        q_enq = true;
        enq_beat.is_rsp = false;
        enq_beat.dat = second_beat_dat;
        pending_second_beat = false;
    } else if (chi.tx_req_flitv && !auto_chi_q.full()) {
        chi::ChiReqFull req = chi::ChiReqFull::unpack(chi.tx_req_flit);
        if (req.opcode == chi::ReqOp::MakeUnique || req.opcode == chi::ReqOp::Evict ||
            req.opcode == chi::ReqOp::WriteEvictOrEvict) {
            q_enq = true;
            enq_beat.is_rsp = true;
            enq_beat.rsp.tgtID = req.srcID;
            enq_beat.rsp.srcID = 0;
            enq_beat.rsp.txnID = req.txnID;
            enq_beat.rsp.opcode = chi::RspOp::Comp;
            enq_beat.rsp.resp = chi::CohState::UC;
        } else if (req.opcode == chi::ReqOp::WriteBackFull) {
            q_enq = true;
            enq_beat.is_rsp = true;
            enq_beat.rsp.tgtID = req.srcID;
            enq_beat.rsp.srcID = 0;
            enq_beat.rsp.txnID = req.txnID;
            enq_beat.rsp.opcode = chi::RspOp::CompDBIDResp;
        } else if (req.opcode != chi::ReqOp::ReqLCrdReturn) {
            q_enq = true;
            enq_beat.is_rsp = false;
            enq_beat.dat.tgtID = req.srcID;
            enq_beat.dat.srcID = 0;
            enq_beat.dat.homeNID = 0;
            enq_beat.dat.txnID = req.txnID;
            enq_beat.dat.opcode = chi::DatOp::CompData;
            enq_beat.dat.resp = (req.opcode == chi::ReqOp::ReadUnique) ? chi::CohState::UC : chi::CohState::SC;
            enq_beat.dat.dataID = 0x0u;
            enq_beat.dat.be = 0xFFFFFFFFu;
            enq_beat.dat.dataCheck = chi::computeOddParityCheck32(enq_beat.dat.data);
            second_beat_dat = enq_beat.dat;
            second_beat_dat.dataID = 0x2u;
            pending_second_beat = true;
        }
    }

    bool er = false, dv = false;
    AutoChiBeat db{};
    auto_chi_q.evalComb(q_enq, enq_beat, q_deq, er, dv, db);
    auto_chi_q.posedge();

    auto_req_credits.d = static_cast<uint8_t>(
        auto_req_credits.q - (chi.tx_req_lcrdv ? 1u : 0u) + (chi.tx_req_flitv ? 1u : 0u));
    auto_rsp_credits.d = static_cast<uint8_t>(
        auto_rsp_credits.q - (chi.tx_rsp_lcrdv ? 1u : 0u) + (chi.tx_rsp_flitv ? 1u : 0u));
    auto_dat_credits.d = static_cast<uint8_t>(
        auto_dat_credits.q - (chi.tx_dat_lcrdv ? 1u : 0u) + (chi.tx_dat_flitv ? 1u : 0u));
    auto_req_credits.posedge();
    auto_rsp_credits.posedge();
    auto_dat_credits.posedge();
}

bool CoupledL2::request(size_t port, uint64_t addr, uint8_t opcode, uint8_t size,
                        uint8_t source, uint64_t cur_cycle) {
    if (in_reset || port >= Banks) return false;
    legacy_mode = true;
    size_t target_bank = (addr >> 6) & 0x3ULL;

    for (auto& m : legacy_pending[target_bank]) {
        if (m.valid && (m.address & ~63ULL) == (addr & ~63ULL)) {
            if (source < m.orig_source) m.orig_source = source;
            return true;
        }
    }
    for (auto& m : legacy_pending[target_bank]) {
        if (!m.valid) {
            m.valid = true;
            m.req_port = port;
            m.address = addr;
            m.opcode = opcode;
            m.size = size;
            m.orig_source = source;
            m.a_sent = false;
            m.d_beats_seen = 0;
            m.completion_cycle = cur_cycle + (isHit(addr) ? 5ULL : 16ULL);
            evalComb();
            return true;
        }
    }
    return false;
}

void CoupledL2::clearRequest(size_t port) {
    if (port < Banks) {
        in_a_req[port].valid = false;
    }
}

CoupledL2::ChannelDResponse CoupledL2::getResponse(size_t port) const {
    if (port < Banks) return out_d_resp[port];
    return ChannelDResponse{};
}

void CoupledL2::setResponseReady(size_t port, bool ready) {
    if (port < Banks) {
        out_d_ready[port] = ready;
    }
}

} // namespace gem5::kmhv3
