// 1:1 Chisel-to-C++ OpenNCB (NCB200) CHI Issue E.b SN <-> AXI4 Master Bridge
// Mirrors rtl/XSCache/OpenNCB/src/main/scala/openncb/NCB200.scala,
// NCBUpstream{RXREQ,RXDAT,TXRSP,TXDAT}.scala, NCBDownstream{AR,R,AW,W,B}.scala,
// NCBTransactionQueue.scala, NCBTransactionAgeMatrix.scala, and NCBTransactionIndexFIFO.scala
#ifndef __CPU_KMHV3_UNCORE_OPEN_NCB_HH__
#define __CPU_KMHV3_UNCORE_OPEN_NCB_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"

namespace gem5::kmhv3 {

struct AXI4Bus256 {
    // AR
    bool ar_valid = false;
    bool ar_ready = false;
    uint16_t ar_id = 0;
    uint64_t ar_addr = 0;
    uint8_t ar_len = 0;   // beats - 1 (0 = 1 beat, 1 = 2 beats)
    uint8_t ar_size = 5;  // log2(bytes): 5 = 32B, 3 = 8B
    uint8_t ar_burst = 1; // INCR

    // R
    bool r_valid = false;
    bool r_ready = false;
    uint16_t r_id = 0;
    std::array<uint64_t, 4> r_data{};
    uint8_t r_resp = 0;
    bool r_last = false;

    // AW
    bool aw_valid = false;
    bool aw_ready = false;
    uint16_t aw_id = 0;
    uint64_t aw_addr = 0;
    uint8_t aw_len = 0;
    uint8_t aw_size = 5;
    uint8_t aw_burst = 1;

    // W
    bool w_valid = false;
    bool w_ready = false;
    std::array<uint64_t, 4> w_data{};
    uint32_t w_strb = 0;
    bool w_last = false;

    // B
    bool b_valid = false;
    bool b_ready = false;
    uint16_t b_id = 0;
    uint8_t b_resp = 0;
};

struct AXI4ARFlit {
    uint16_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 0;
    uint8_t size = 5;
    uint8_t burst = 1;
};

struct AXI4AWFlit {
    uint16_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 0;
    uint8_t size = 5;
    uint8_t burst = 1;
};

struct AXI4WFlit {
    std::array<uint64_t, 4> data{};
    uint32_t strb = 0;
    bool last = false;
};

struct AXI4RFlit {
    uint16_t id = 0;
    std::array<uint64_t, 4> data{};
    uint8_t resp = 0;
    bool last = false;
};

struct AXI4BFlit {
    uint16_t id = 0;
    uint8_t resp = 0;
};

// 1:1 AXI4Buffer stage (Queue2(flow=false, pipe=false) on AW, W, AR, R, B matching AXI4Buffer.sv)
class AXI4BufferStage {
private:
    UncoreQueue<AXI4ARFlit, 2, false, false> ar_q{};
    UncoreQueue<AXI4AWFlit, 2, false, false> aw_q{};
    UncoreQueue<AXI4WFlit,  2, false, false> w_q{};
    UncoreQueue<AXI4RFlit,  2, false, false> r_q{};
    UncoreQueue<AXI4BFlit,  2, false, false> b_q{};

public:
    void reset() {
        ar_q.reset();
        aw_q.reset();
        w_q.reset();
        r_q.reset();
        b_q.reset();
    }

    void peekOutputs(AXI4Bus256& up, AXI4Bus256& down) const noexcept {
        down.ar_valid = !ar_q.empty();
        const auto& ar = ar_q.peekFront();
        down.ar_id = ar.id; down.ar_addr = ar.addr; down.ar_len = ar.len; down.ar_size = ar.size; down.ar_burst = ar.burst;

        down.aw_valid = !aw_q.empty();
        const auto& aw = aw_q.peekFront();
        down.aw_id = aw.id; down.aw_addr = aw.addr; down.aw_len = aw.len; down.aw_size = aw.size; down.aw_burst = aw.burst;

        down.w_valid = !w_q.empty();
        const auto& w = w_q.peekFront();
        down.w_data = w.data; down.w_strb = w.strb; down.w_last = w.last;

        up.r_valid = !r_q.empty();
        const auto& r = r_q.peekFront();
        up.r_id = r.id; up.r_data = r.data; up.r_resp = r.resp; up.r_last = r.last;

        up.b_valid = !b_q.empty();
        const auto& b = b_q.peekFront();
        up.b_id = b.id; up.b_resp = b.resp;

        up.ar_ready = !ar_q.full();
        up.aw_ready = !aw_q.full();
        up.w_ready  = !w_q.full();
        down.r_ready = !r_q.full();
        down.b_ready = !b_q.full();
    }

    void evalComb(AXI4Bus256& up, AXI4Bus256& down) {
        AXI4ARFlit ar_in{up.ar_id, up.ar_addr, up.ar_len, up.ar_size, up.ar_burst}, ar_out{};
        ar_q.evalComb(up.ar_valid, ar_in, down.ar_ready, up.ar_ready, down.ar_valid, ar_out);
        down.ar_id = ar_out.id; down.ar_addr = ar_out.addr; down.ar_len = ar_out.len;
        down.ar_size = ar_out.size; down.ar_burst = ar_out.burst;

        AXI4AWFlit aw_in{up.aw_id, up.aw_addr, up.aw_len, up.aw_size, up.aw_burst}, aw_out{};
        aw_q.evalComb(up.aw_valid, aw_in, down.aw_ready, up.aw_ready, down.aw_valid, aw_out);
        up.ar_ready = !ar_q.full();
        up.aw_ready = !aw_q.full();
        down.aw_id = aw_out.id; down.aw_addr = aw_out.addr; down.aw_len = aw_out.len;
        down.aw_size = aw_out.size; down.aw_burst = aw_out.burst;

        AXI4WFlit w_in{up.w_data, up.w_strb, up.w_last}, w_out{};
        w_q.evalComb(up.w_valid, w_in, down.w_ready, up.w_ready, down.w_valid, w_out);
        down.w_data = w_out.data; down.w_strb = w_out.strb; down.w_last = w_out.last;

        AXI4RFlit r_in{down.r_id, down.r_data, down.r_resp, down.r_last}, r_out{};
        r_q.evalComb(down.r_valid, r_in, up.r_ready, down.r_ready, up.r_valid, r_out);
        up.r_id = r_out.id; up.r_data = r_out.data; up.r_resp = r_out.resp; up.r_last = r_out.last;

        AXI4BFlit b_in{down.b_id, down.b_resp}, b_out{};
        b_q.evalComb(down.b_valid, b_in, up.b_ready, down.b_ready, up.b_valid, b_out);
        up.b_id = b_out.id; up.b_resp = b_out.resp;
    }

    void posedge() {
        ar_q.posedge();
        aw_q.posedge();
        w_q.posedge();
        r_q.posedge();
        b_q.posedge();
    }
};

template <size_t N>
class AXI4BufferChain {
    static_assert(N >= 1);
private:
    std::array<AXI4BufferStage, N> stages{};

public:
    void reset() {
        for (auto& s : stages) s.reset();
    }

    void peekDownstream(AXI4Bus256& up, AXI4Bus256& down) const noexcept {
        std::array<AXI4Bus256, N + 1> buses{};
        buses[0] = up;
        buses[N] = down;
        for (size_t i = 0; i < N; ++i) {
            stages[i].peekOutputs(buses[i], buses[i + 1]);
        }
        up = buses[0];
        down = buses[N];
    }

    void evalComb(AXI4Bus256& up, AXI4Bus256& down) {
        std::array<AXI4Bus256, N + 1> buses{};
        buses[0] = up;
        buses[N] = down;
        for (size_t i = 0; i < N; ++i) {
            stages[i].peekOutputs(buses[i], buses[i + 1]);
        }
        buses[0].ar_valid = up.ar_valid; buses[0].ar_id = up.ar_id; buses[0].ar_addr = up.ar_addr;
        buses[0].ar_len = up.ar_len; buses[0].ar_size = up.ar_size; buses[0].ar_burst = up.ar_burst;
        buses[0].aw_valid = up.aw_valid; buses[0].aw_id = up.aw_id; buses[0].aw_addr = up.aw_addr;
        buses[0].aw_len = up.aw_len; buses[0].aw_size = up.aw_size; buses[0].aw_burst = up.aw_burst;
        buses[0].w_valid = up.w_valid; buses[0].w_data = up.w_data; buses[0].w_strb = up.w_strb; buses[0].w_last = up.w_last;
        buses[0].r_ready = up.r_ready;
        buses[0].b_ready = up.b_ready;

        buses[N].ar_ready = down.ar_ready;
        buses[N].aw_ready = down.aw_ready;
        buses[N].w_ready  = down.w_ready;
        buses[N].r_valid = down.r_valid; buses[N].r_id = down.r_id; buses[N].r_data = down.r_data;
        buses[N].r_resp = down.r_resp; buses[N].r_last = down.r_last;
        buses[N].b_valid = down.b_valid; buses[N].b_id = down.b_id; buses[N].b_resp = down.b_resp;

        for (size_t i = 0; i < N; ++i) {
            stages[i].evalComb(buses[i], buses[i + 1]);
        }
        up = buses[0];
        down = buses[N];
    }

    void posedge() {
        for (auto& s : stages) s.posedge();
    }
};

// 1:1 AXI4Deinterleaver R-channel burst buffer (AXI4Deinterleaver.sv:2520: assign auto_in_r_valid = locked;)
class AXI4DeinterleaverStage {
private:
    UncoreQueue<AXI4RFlit, 2, false, false> r_q{};
    Reg<uint8_t> burst_ready_cnt{0};

public:
    void reset() {
        r_q.reset();
        burst_ready_cnt.reset();
    }

    void peekOutputs(AXI4Bus256& up, AXI4Bus256& down) const noexcept {
        down.ar_valid = up.ar_valid; down.ar_id = up.ar_id; down.ar_addr = up.ar_addr;
        down.ar_len = up.ar_len; down.ar_size = up.ar_size; down.ar_burst = up.ar_burst;
        down.aw_valid = up.aw_valid; down.aw_id = up.aw_id; down.aw_addr = up.aw_addr;
        down.aw_len = up.aw_len; down.aw_size = up.aw_size; down.aw_burst = up.aw_burst;
        down.w_valid = up.w_valid; down.w_data = up.w_data; down.w_strb = up.w_strb; down.w_last = up.w_last;
        down.b_ready = up.b_ready;

        up.ar_ready = down.ar_ready;
        up.aw_ready = down.aw_ready;
        up.w_ready  = down.w_ready;
        up.b_valid = down.b_valid; up.b_id = down.b_id; up.b_resp = down.b_resp;

        bool can_deq = !r_q.empty() && (burst_ready_cnt.q != 0u);
        up.r_valid = can_deq;
        const auto& rf = r_q.peekFront();
        up.r_id = rf.id; up.r_data = rf.data; up.r_resp = rf.resp; up.r_last = rf.last;
        down.r_ready = !r_q.full();
    }

    void evalComb(AXI4Bus256& up, AXI4Bus256& down) {
        peekOutputs(up, down);
        bool can_deq = !r_q.empty() && (burst_ready_cnt.q != 0u);
        bool do_deq_ready = up.r_ready && can_deq;

        AXI4RFlit r_in{down.r_id, down.r_data, down.r_resp, down.r_last}, r_out{};
        bool raw_r_valid = false;
        r_q.evalComb(down.r_valid, r_in, do_deq_ready, down.r_ready, raw_r_valid, r_out);

        up.r_valid = can_deq;
        up.r_id = r_out.id; up.r_data = r_out.data; up.r_resp = r_out.resp; up.r_last = r_out.last;

        bool enq_last = down.r_valid && down.r_ready && down.r_last;
        bool deq_last = do_deq_ready && r_out.last;
        uint8_t next_cnt = burst_ready_cnt.q;
        if (enq_last && !deq_last) next_cnt = static_cast<uint8_t>(next_cnt + 1u);
        else if (!enq_last && deq_last && next_cnt > 0u) next_cnt = static_cast<uint8_t>(next_cnt - 1u);
        burst_ready_cnt.d = next_cnt;
        (void)raw_r_valid;
    }

    void posedge() {
        r_q.posedge();
        burst_ready_cnt.posedge();
    }
};

// =============================================================================
// 1:1 OpenNCB (NCB200) CHI SN-F <-> AXI4 Master Bridge
// Depth = 64 for chi_llcBridge (DDR, EmitReadReceipt=false, axiMasterOrder=WriteAddress),
// Depth = 32 for chi_mmioBridge (MMIO, EmitReadReceipt=true, axiMasterOrder=None)
// =============================================================================
template <size_t Depth = 64, bool EmitReadReceipt = false>
class OpenNCBBridge {
    static_assert(Depth > 0 && Depth <= 64);

public:
    struct Entry {
        bool valid = false;
        uint64_t age_seq = 0;
        chi::ChiReqFull req{};
        uint8_t num_beats = 1;
        uint8_t beats_rcvd = 0;
        uint8_t beats_sent = 0;
        uint8_t w_beats_done = 0;

        // NCBTransactionQueue independent operation valid + barrier bits
        bool op_ar_valid = false;
        bool op_r_valid = false;
        bool op_compdata_valid = false;
        bool op_rr_valid = false;
        bool rr_barrier_ar = false;

        bool op_compdbid_valid = false;
        bool op_dbid_valid = false;
        bool op_comp_valid = false;
        bool comp_barrier_b = false;

        bool op_aw_valid = false;
        bool aw_barrier_wdata = false;
        bool op_w_valid = false;
        bool op_b_valid = false;

        std::array<std::array<uint64_t, 4>, 2> data{};
        std::array<uint32_t, 2> strb{0xFFFFFFFFu, 0xFFFFFFFFu};
    };

private:
    Reg<uint8_t> txState{chi::LinkState::STOP};
    Reg<uint8_t> rxState{chi::LinkState::STOP};
    Reg<bool> rx_linkactivereq_d1{false};
    Reg<bool> rx_linkactiveack_reg{false};
    Reg<uint64_t> alloc_age_counter{1};

    // NCBUpstreamRXREQ.scala:231 & NCBUpstreamRXDAT.scala:99 1-cycle input registers
    Reg<bool> reg_rxreq_v{false};
    Reg<chi::ChiReqFull> reg_rxreq_b{};
    Reg<bool> reg_rxdat_v{false};
    Reg<chi::ChiDatFull> reg_rxdat_b{};

    // NCBUpstreamTXRSP/TXDAT: regTX*FlitPend -> regTX*
    UncoreQueue<chi::ChiRspFull, 1, /*Pipe=*/true, /*Flow=*/false> txrsp_pend_q{};
    UncoreQueue<chi::ChiDatFull, 1, /*Pipe=*/true, /*Flow=*/false> txdat_pend_q{};

    Decoupled2LCreditLink<3> txrsp_link;
    Decoupled2LCreditLink<14> txdat_link;
    LCredit2DecoupledLink<chi::ChiReqFull, 6, 15, false> rxreq_link;
    LCredit2DecoupledLink<chi::ChiDatFull, 14, 15, false> rxdat_link;

    // Downstream SpillRegisters on AR/AW/W, uWId FIFO, uSpillOpDone (AR), and input registers regR/regB
    UncoreQueue<AXI4ARFlit, 2, false, false> ar_spill{};
    UncoreQueue<AXI4AWFlit, 2, false, false> aw_spill{};
    UncoreQueue<AXI4WFlit,  2, false, false> w_spill{};
    UncoreQueue<uint8_t, Depth, false, false> wid_fifo{};

    Reg<bool> ar_fire_d1{false};
    Reg<uint8_t> ar_ch_d1{0};
    Reg<bool> ar_ready_d1{false};
    UncoreQueue<uint8_t, 2, false, false> ar_opdone_spill{};

    UncoreQueue<AXI4RFlit, 2, false, false> r_in_q{};
    UncoreQueue<AXI4BFlit, 2, false, false> b_in_q{};

    std::array<Reg<Entry>, Depth> entries{};

    static uint8_t decodeLinkState(bool req, bool ack) noexcept {
        if (req && !ack) return chi::LinkState::ACTIVATE;
        if (req && ack)  return chi::LinkState::RUN;
        if (!req && ack) return chi::LinkState::DEACTIVATE;
        return chi::LinkState::STOP;
    }

    bool selectOldest(uint64_t mask, size_t& chosen) const noexcept {
        bool found = false;
        uint64_t best_age = ~0ULL;
        size_t best_idx = 0;
        for (size_t i = 0; i < Depth; ++i) {
            if (((mask >> i) & 1ULL) == 0ULL) continue;
            uint64_t a = entries[i].q.age_seq;
            if (!found || a < best_age) {
                found = true;
                best_age = a;
                best_idx = i;
            }
        }
        chosen = best_idx;
        return found;
    }

public:
    void reset() {
        txState.reset();
        rxState.reset();
        rx_linkactivereq_d1.reset();
        rx_linkactiveack_reg.reset();
        alloc_age_counter.reset();
        reg_rxreq_v.reset();
        reg_rxreq_b.reset();
        reg_rxdat_v.reset();
        reg_rxdat_b.reset();
        txrsp_pend_q.reset();
        txdat_pend_q.reset();
        txrsp_link.reset();
        txdat_link.reset();
        rxreq_link.reset();
        rxdat_link.reset();
        ar_spill.reset();
        aw_spill.reset();
        w_spill.reset();
        wid_fifo.reset();
        ar_fire_d1.reset();
        ar_ch_d1.reset();
        ar_ready_d1.reset();
        ar_opdone_spill.reset();
        r_in_q.reset();
        b_in_q.reset();
        for (auto& e : entries) e.reset();
    }

    void syncOutputs(bool in_reset, ChiPortPins& sn_pins) const noexcept {
        sn_pins.rxsactive = true;
        sn_pins.rx_linkactivereq = !in_reset;
        bool rxDeact_w = rxreq_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        sn_pins.tx_linkactiveack = rx_linkactivereq_d1.q || !rxDeact_w;

        sn_pins.rx_rsp_flitpend = !txrsp_pend_q.empty() || txrsp_link.flitpend();
        sn_pins.rx_rsp_flitv = txrsp_link.flitv();
        sn_pins.rx_rsp_flit = txrsp_link.flit();

        sn_pins.rx_dat_flitpend = !txdat_pend_q.empty() || txdat_link.flitpend();
        sn_pins.rx_dat_flitv = txdat_link.flitv();
        sn_pins.rx_dat_flit = txdat_link.flit();

        sn_pins.tx_req_lcrdv = rxreq_link.lcrdv();
        sn_pins.tx_dat_lcrdv = rxdat_link.lcrdv();
    }

    void peekAxiOutputs(AXI4Bus256& axi) const noexcept {
        axi.ar_valid = !ar_spill.empty();
        const auto& ar = ar_spill.peekFront();
        axi.ar_id = ar.id; axi.ar_addr = ar.addr; axi.ar_len = ar.len; axi.ar_size = ar.size; axi.ar_burst = ar.burst;

        axi.aw_valid = !aw_spill.empty();
        const auto& aw = aw_spill.peekFront();
        axi.aw_id = aw.id; axi.aw_addr = aw.addr; axi.aw_len = aw.len; axi.aw_size = aw.size; axi.aw_burst = aw.burst;

        axi.w_valid = !w_spill.empty();
        const auto& w = w_spill.peekFront();
        axi.w_data = w.data; axi.w_strb = w.strb; axi.w_last = w.last;

        axi.r_ready = !r_in_q.full();
        axi.b_ready = !b_in_q.full();
    }

    void evalComb(bool in_reset, [[maybe_unused]] uint16_t nodeID, ChiPortPins& sn_pins, AXI4Bus256& axi) {
        if (in_reset) {
            syncOutputs(true, sn_pins);
            axi.ar_valid = false;
            axi.r_ready = false;
            axi.aw_valid = false;
            axi.w_valid = false;
            axi.b_ready = false;
            return;
        }
        syncOutputs(false, sn_pins);

        std::array<Entry, Depth> next_e{};
        for (size_t i = 0; i < Depth; ++i) next_e[i] = entries[i].q;

        bool free_avail = false;
        size_t free_idx = 0;
        for (size_t i = 0; i < Depth; ++i) {
            if (!entries[i].q.valid) { free_avail = true; free_idx = i; break; }
        }

        // Address order hazard check for chi_llcBridge (EnumAXIMasterOrder.WriteAddress):
        // Block younger Read/Write to same 64B line while an older write has op_aw_valid or op_b_valid.
        auto hasWriteAddrHazard = [&](size_t idx) -> bool {
            if constexpr (EmitReadReceipt) return false; // axiMasterOrder == None on MMIO
            uint64_t line_i = entries[idx].q.req.addr & ~63ULL;
            uint64_t age_i = entries[idx].q.age_seq;
            for (size_t j = 0; j < Depth; ++j) {
                if (j == idx || !entries[j].q.valid) continue;
                if (entries[j].q.age_seq < age_i &&
                    (entries[j].q.op_aw_valid || entries[j].q.op_b_valid) &&
                    ((entries[j].q.req.addr & ~63ULL) == line_i)) {
                    return true;
                }
            }
            return false;
        };

        uint64_t ar_mask = 0, aw_mask = 0, rsp_mask = 0, dat_mask = 0;
        for (size_t i = 0; i < Depth; ++i) {
            const auto& e = entries[i].q;
            if (!e.valid) continue;
            bool addr_haz = hasWriteAddrHazard(i);
            if (e.op_ar_valid && !addr_haz) ar_mask |= (1ULL << i);
            if (e.op_aw_valid && !e.aw_barrier_wdata && !addr_haz) aw_mask |= (1ULL << i);
            if (e.op_compdbid_valid || e.op_dbid_valid ||
                (e.op_comp_valid && !e.comp_barrier_b) ||
                (e.op_rr_valid && !e.rr_barrier_ar)) {
                rsp_mask |= (1ULL << i);
            }
            if (e.op_compdata_valid && (e.beats_rcvd > e.beats_sent)) dat_mask |= (1ULL << i);
        }

        bool ar_spill_rdy = !ar_spill.full();
        bool aw_spill_rdy = !aw_spill.full() && !wid_fifo.full();
        bool w_spill_rdy  = !w_spill.full();

        bool txrsp_link_rdy = txrsp_link.inReady(txState.q);
        bool txdat_link_rdy = txdat_link.inReady(txState.q);
        bool txrsp_pend_rdy = txrsp_pend_q.enqReady(txrsp_link_rdy);
        bool txdat_pend_rdy = txdat_pend_q.enqReady(txdat_link_rdy);

        size_t ar_ch = 0, aw_ch = 0, rsp_ch = 0, dat_ch = 0;
        bool ar_v  = selectOldest(ar_mask, ar_ch);
        bool aw_v  = selectOldest(aw_mask, aw_ch);
        bool rsp_v = selectOldest(rsp_mask, rsp_ch);
        bool dat_v = selectOldest(dat_mask, dat_ch);

        // 1. AR -> ar_spill & uSpillOpDone (ReadReceipt barrier clear)
        AXI4ARFlit ar_enq{};
        bool ar_spill_fire = false;
        if (ar_v) {
            const auto& e = entries[ar_ch].q;
            ar_enq.id = static_cast<uint16_t>(ar_ch);
            ar_enq.addr = (e.num_beats == 2u) ? (e.req.addr & ~63ULL) : e.req.addr;
            ar_enq.len = static_cast<uint8_t>(e.num_beats - 1u);
            ar_enq.size = (e.num_beats == 2u) ? 5u : e.req.size;
            ar_enq.burst = 1u;
            if (ar_spill_rdy) {
                ar_spill_fire = true;
                next_e[ar_ch].op_ar_valid = false;
            }
        }
        bool ar_er = false; AXI4ARFlit ar_out{};
        ar_spill.evalComb(ar_v, ar_enq, axi.ar_ready, ar_er, axi.ar_valid, ar_out);
        axi.ar_id = ar_out.id; axi.ar_addr = ar_out.addr; axi.ar_len = ar_out.len;
        axi.ar_size = ar_out.size; axi.ar_burst = ar_out.burst;

        ar_fire_d1.d = ar_spill_fire;
        ar_ch_d1.d = ar_spill_fire ? static_cast<uint8_t>(ar_ch) : ar_ch_d1.q;
        ar_ready_d1.d = axi.ar_ready;

        bool opdone_er = false, opdone_dv = false;
        uint8_t opdone_ch = 0;
        ar_opdone_spill.evalComb(ar_fire_d1.q, ar_ch_d1.q, ar_ready_d1.q, opdone_er, opdone_dv, opdone_ch);
        if (opdone_dv && ar_ready_d1.q) {
            size_t ch = opdone_ch % Depth;
            if (entries[ch].q.valid && entries[ch].q.op_rr_valid) {
                next_e[ch].rr_barrier_ar = false;
            }
        }

        // 2. regR -> entries[rid]
        AXI4RFlit r_in{axi.r_id, axi.r_data, axi.r_resp, axi.r_last}, r_deq{};
        bool r_dv = false;
        r_in_q.evalComb(axi.r_valid, r_in, /*deq_ready=*/true, axi.r_ready, r_dv, r_deq);
        if (r_dv) {
            size_t rid = r_deq.id % Depth;
            if (entries[rid].q.valid && entries[rid].q.op_r_valid) {
                uint8_t b = entries[rid].q.beats_rcvd & 1u;
                next_e[rid].data[b] = r_deq.data;
                uint8_t next_rcvd = static_cast<uint8_t>(entries[rid].q.beats_rcvd + 1u);
                next_e[rid].beats_rcvd = next_rcvd;
                if (r_deq.last || next_rcvd >= entries[rid].q.num_beats) {
                    next_e[rid].beats_sent = 0;
                    next_e[rid].op_r_valid = false;
                }
            }
        }

        // 3. AW -> aw_spill + wid_fifo; wid_fifo -> w_spill (1-cycle registered uWId!)
        AXI4AWFlit aw_enq{};
        bool wid_enq_v = false;
        uint8_t wid_enq_idx = 0;
        if (aw_v) {
            const auto& e = entries[aw_ch].q;
            aw_enq.id = static_cast<uint16_t>(aw_ch);
            aw_enq.addr = (e.num_beats == 2u) ? (e.req.addr & ~63ULL) : e.req.addr;
            aw_enq.len = static_cast<uint8_t>(e.num_beats - 1u);
            aw_enq.size = (e.num_beats == 2u) ? 5u : e.req.size;
            aw_enq.burst = 1u;
            if (aw_spill_rdy) {
                next_e[aw_ch].op_aw_valid = false;
                wid_enq_v = true;
                wid_enq_idx = static_cast<uint8_t>(aw_ch);
            }
        }
        bool aw_er = false; AXI4AWFlit aw_out{};
        aw_spill.evalComb(aw_v && aw_spill_rdy, aw_enq, axi.aw_ready, aw_er, axi.aw_valid, aw_out);
        axi.aw_id = aw_out.id; axi.aw_addr = aw_out.addr; axi.aw_len = aw_out.len;
        axi.aw_size = aw_out.size; axi.aw_burst = aw_out.burst;

        bool w_enq_v = false;
        bool wid_pop = false;
        AXI4WFlit w_enq{};
        if (!wid_fifo.empty()) {
            size_t w_ch = wid_fifo.peekFront() % Depth;
            const auto& e = entries[w_ch].q;
            if (e.valid && e.op_w_valid && (e.beats_rcvd > e.w_beats_done)) {
                uint8_t wb = e.w_beats_done & 1u;
                w_enq_v = true;
                w_enq.data = e.data[wb];
                w_enq.strb = e.strb[wb];
                w_enq.last = (wb + 1u >= e.num_beats);
                if (w_spill_rdy) {
                    uint8_t next_wb = static_cast<uint8_t>(e.w_beats_done + 1u);
                    next_e[w_ch].w_beats_done = next_wb;
                    if (next_wb >= e.num_beats) {
                        next_e[w_ch].op_w_valid = false;
                        wid_pop = true;
                    }
                }
            }
        }
        bool wid_er = false, wid_dv = false;
        uint8_t wid_db = 0;
        wid_fifo.evalComb(wid_enq_v, wid_enq_idx, wid_pop, wid_er, wid_dv, wid_db);

        bool w_er = false; AXI4WFlit w_out{};
        w_spill.evalComb(w_enq_v, w_enq, axi.w_ready, w_er, axi.w_valid, w_out);
        axi.w_data = w_out.data; axi.w_strb = w_out.strb; axi.w_last = w_out.last;

        // 4. regB -> entries[bid]
        AXI4BFlit b_in{axi.b_id, axi.b_resp}, b_deq{};
        bool b_dv = false;
        b_in_q.evalComb(axi.b_valid, b_in, /*deq_ready=*/true, axi.b_ready, b_dv, b_deq);
        if (b_dv) {
            size_t bid = b_deq.id % Depth;
            if (entries[bid].q.valid && entries[bid].q.op_b_valid) {
                next_e[bid].op_b_valid = false;
                next_e[bid].comp_barrier_b = false;
            }
        }

        // 5. CHI TXRSP -> regTXRSPFlitPend -> regTXRSP (NCBUpstreamTXRSP.scala:145 priority)
        chi::ChiRspFull rsp_bits{};
        if (rsp_v) {
            const auto& e = entries[rsp_ch].q;
            rsp_bits.qos = e.req.qos;
            rsp_bits.srcID = e.req.tgtID & 0x7FFu;
            rsp_bits.tgtID = e.req.srcID;
            rsp_bits.txnID = e.req.txnID;
            rsp_bits.dbID = static_cast<uint16_t>(rsp_ch & 0x3Fu);
            if (e.op_compdbid_valid) {
                rsp_bits.opcode = chi::RspOp::CompDBIDResp;
                if (txrsp_pend_rdy) next_e[rsp_ch].op_compdbid_valid = false;
            } else if (e.op_dbid_valid) {
                rsp_bits.opcode = chi::RspOp::DBIDResp;
                if (txrsp_pend_rdy) next_e[rsp_ch].op_dbid_valid = false;
            } else if (e.op_comp_valid && !e.comp_barrier_b) {
                rsp_bits.opcode = chi::RspOp::Comp;
                rsp_bits.dbID = static_cast<uint16_t>(rsp_ch & 0x3Fu);
                if (txrsp_pend_rdy) next_e[rsp_ch].op_comp_valid = false;
            } else if (e.op_rr_valid && !e.rr_barrier_ar) {
                rsp_bits.opcode = chi::RspOp::ReadReceipt;
                rsp_bits.dbID = 0;
                if (txrsp_pend_rdy) next_e[rsp_ch].op_rr_valid = false;
            }
        }

        // 6. CHI TXDAT -> regTXDATFlitPend -> regTXDAT
        chi::ChiDatFull dat_bits{};
        if (dat_v) {
            const auto& e = entries[dat_ch].q;
            uint8_t b = e.beats_sent & 1u;
            dat_bits.qos = e.req.qos;
            dat_bits.srcID = e.req.tgtID & 0x7FFu;
            dat_bits.tgtID = e.req.srcID;
            dat_bits.homeNID = e.req.srcID;
            dat_bits.txnID = e.req.txnID;
            dat_bits.dbID = 0;
            dat_bits.opcode = chi::DatOp::CompData;
            dat_bits.resp = chi::CohState::I; // OpenNCB.sv zero-extends Resp/DataSource
            dat_bits.ccID = static_cast<uint8_t>((e.req.addr >> 4) & 0x3u);
            if (e.num_beats == 2u) {
                dat_bits.dataID = (b == 0u) ? 0x0u : 0x2u;
            } else {
                dat_bits.dataID = static_cast<uint8_t>(((e.req.addr >> 5) & 1ULL) << 1);
            }
            dat_bits.be = 0u; // OpenNCB.sv ties BE to 0
            dat_bits.data = e.data[b];
            dat_bits.dataCheck = chi::computeOddParityCheck32(dat_bits.data);
            if (txdat_pend_rdy) {
                uint8_t ns = static_cast<uint8_t>(e.beats_sent + 1u);
                next_e[dat_ch].beats_sent = ns;
                if (ns >= e.num_beats) {
                    next_e[dat_ch].op_compdata_valid = false;
                }
            }
        }

        bool pend_rsp_er = false, pend_rsp_dv = false;
        chi::ChiRspFull pend_rsp_db{};
        txrsp_pend_q.evalComb(rsp_v, rsp_bits, txrsp_link_rdy, pend_rsp_er, pend_rsp_dv, pend_rsp_db);

        bool pend_dat_er = false, pend_dat_dv = false;
        chi::ChiDatFull pend_dat_db{};
        txdat_pend_q.evalComb(dat_v, dat_bits, txdat_link_rdy, pend_dat_er, pend_dat_dv, pend_dat_db);

        bool txrsp_rdy_out = false, txdat_rdy_out = false;
        txrsp_link.evalComb(pend_rsp_dv, pend_rsp_db.pack(), sn_pins.rx_rsp_lcrdv, txState.q, txrsp_rdy_out);
        txdat_link.evalComb(pend_dat_dv, pend_dat_db.pack(), sn_pins.rx_dat_lcrdv, txState.q, txdat_rdy_out);

        // 7. CHI RXREQ (regRXREQ +1c -> regQueue) & RXDAT (regRXDAT +1c -> payload/queue)
        bool wire_rxreq_v = false, wire_rxdat_v = false;
        chi::ChiReqFull wire_rxreq_b{};
        chi::ChiDatFull wire_rxdat_b{};
        rxreq_link.evalComb(sn_pins.tx_req_flitv, sn_pins.tx_req_flit, /*out_ready=*/true, rxState.q, wire_rxreq_v, wire_rxreq_b);
        rxdat_link.evalComb(sn_pins.tx_dat_flitv, sn_pins.tx_dat_flit, /*out_ready=*/true, rxState.q, wire_rxdat_v, wire_rxdat_b);

        reg_rxreq_v.d = wire_rxreq_v;
        reg_rxreq_b.d = wire_rxreq_v ? wire_rxreq_b : reg_rxreq_b.q;
        reg_rxdat_v.d = wire_rxdat_v;
        reg_rxdat_b.d = wire_rxdat_v ? wire_rxdat_b : reg_rxdat_b.q;

        uint64_t next_age = alloc_age_counter.q;
        if (reg_rxreq_v.q && reg_rxreq_b.q.opcode != 0u && free_avail) {
            const auto& rq = reg_rxreq_b.q;
            Entry ne{};
            ne.valid = true;
            ne.age_seq = next_age++;
            ne.req = rq;
            ne.num_beats = (rq.size >= 6u) ? 2u : 1u;
            bool is_rd = (rq.opcode == chi::ReqOp::ReadNoSnp || rq.opcode == chi::ReqOp::ReadOnce);
            if (is_rd) {
                ne.op_ar_valid = true;
                ne.op_r_valid = true;
                ne.op_compdata_valid = true;
                if (EmitReadReceipt && (rq.order != 0u)) {
                    ne.op_rr_valid = true;
                    ne.rr_barrier_ar = true;
                }
            } else {
                // MemAttr bit 1 or 2 = EWA; for !EmitReadReceipt (DDR), axiMasterOrder != None -> CompDBIDResp
                bool ewa = rq.memAttr.ewa;
                bool use_comp_dbid = (!EmitReadReceipt) || ewa;
                ne.op_compdbid_valid = use_comp_dbid;
                ne.op_dbid_valid = !use_comp_dbid;
                ne.op_comp_valid = !use_comp_dbid;
                ne.comp_barrier_b = !use_comp_dbid;
                ne.op_aw_valid = true;
                ne.aw_barrier_wdata = (rq.opcode != chi::ReqOp::WriteNoSnpFull);
                ne.op_w_valid = true;
                ne.op_b_valid = true;
            }
            next_e[free_idx] = ne;
        }
        alloc_age_counter.d = next_age;

        if (reg_rxdat_v.q && reg_rxdat_b.q.opcode == chi::DatOp::NonCopyBackWrData) {
            const auto& rd = reg_rxdat_b.q;
            size_t did = (rd.txnID & 0x3Fu) % Depth;
            if (entries[did].q.valid) {
                uint8_t b = (entries[did].q.num_beats == 2u) ? ((rd.dataID == 0x2u) ? 1u : 0u) : 0u;
                next_e[did].data[b] = rd.data;
                next_e[did].strb[b] = rd.be;
                uint8_t rcv = static_cast<uint8_t>(entries[did].q.beats_rcvd + 1u);
                next_e[did].beats_rcvd = rcv;
                if (rcv >= entries[did].q.num_beats) {
                    next_e[did].aw_barrier_wdata = false;
                }
            }
        }

        // Free completed entries
        for (size_t i = 0; i < Depth; ++i) {
            auto& e = next_e[i];
            if (e.valid && !e.op_ar_valid && !e.op_r_valid && !e.op_compdata_valid &&
                !e.op_rr_valid && !e.op_compdbid_valid && !e.op_dbid_valid &&
                !e.op_comp_valid && !e.op_aw_valid && !e.op_w_valid && !e.op_b_valid) {
                e.valid = false;
            }
            entries[i].d = e;
        }

        bool rxDeact = rxreq_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        txState.d = decodeLinkState(true, sn_pins.rx_linkactiveack);
        rxState.d = decodeLinkState(sn_pins.tx_linkactivereq, rx_linkactivereq_d1.q || !rxDeact);
        rx_linkactivereq_d1.d = sn_pins.tx_linkactivereq;
        rx_linkactiveack_reg.d = rx_linkactivereq_d1.q || !rxDeact;
    }

    void posedge() {
        txState.posedge();
        rxState.posedge();
        rx_linkactivereq_d1.posedge();
        rx_linkactiveack_reg.posedge();
        alloc_age_counter.posedge();
        reg_rxreq_v.posedge();
        reg_rxreq_b.posedge();
        reg_rxdat_v.posedge();
        reg_rxdat_b.posedge();
        txrsp_pend_q.posedge();
        txdat_pend_q.posedge();
        txrsp_link.posedge();
        txdat_link.posedge();
        rxreq_link.posedge();
        rxdat_link.posedge();
        ar_spill.posedge();
        aw_spill.posedge();
        w_spill.posedge();
        wid_fifo.posedge();
        ar_fire_d1.posedge();
        ar_ch_d1.posedge();
        ar_ready_d1.posedge();
        ar_opdone_spill.posedge();
        r_in_q.posedge();
        b_in_q.posedge();
        for (auto& e : entries) e.posedge();
    }
};

using OpenNCBDDR  = OpenNCBBridge<64, false>;
using OpenNCBMMIO = OpenNCBBridge<32, true>;

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_UNCORE_OPEN_NCB_HH__
