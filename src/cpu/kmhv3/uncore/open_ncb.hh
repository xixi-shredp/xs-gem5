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
// 1:1 SpillRegister (SpillRegister.scala)
// =============================================================================
template <typename T>
struct NCBSpillRegister {
    Reg<bool> reg1stValid{false};
    Reg<T>    reg1stData{};
    Reg<bool> reg2ndValid{false};
    Reg<T>    reg2ndData{};

    void reset() {
        reg1stValid.reset();
        reg1stData.reset();
        reg2ndValid.reset();
        reg2ndData.reset();
    }

    [[nodiscard]] bool inReady() const noexcept { return !reg2ndValid.q; }
    [[nodiscard]] bool outValid() const noexcept { return reg1stValid.q || reg2ndValid.q; }
    [[nodiscard]] const T& outBits() const noexcept { return reg2ndValid.q ? reg2ndData.q : reg1stData.q; }

    void evalComb(bool in_valid, const T& in_bits, bool out_ready,
                  bool& in_ready_out, bool& out_valid_out, T& out_bits_out) {
        in_ready_out  = inReady();
        out_valid_out = outValid();
        out_bits_out  = outBits();

        bool n1v = reg1stValid.q;
        T    n1d = reg1stData.q;
        bool n2v = reg2ndValid.q;
        T    n2d = reg2ndData.q;

        if (out_ready) {
            if (!reg2ndValid.q) {
                n1v = false;
            }
            n2v = false;
        }
        if (in_valid && in_ready_out) {
            n1v = true;
            n1d = in_bits;
            if (!out_ready) {
                n2v = reg1stValid.q;
                n2d = reg1stData.q;
            }
        }
        reg1stValid.d = n1v;
        reg1stData.d  = n1d;
        reg2ndValid.d = n2v;
        reg2ndData.d  = n2d;
    }

    void posedge() {
        reg1stValid.posedge();
        reg1stData.posedge();
        reg2ndValid.posedge();
        reg2ndData.posedge();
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

        // Order hazard relation (NCBTransactionQueue.scala:644-669)
        bool order_valid = false;
        uint8_t order_idx = 0;

        // CHI & AXI beat progress (NCBUpstreamRXREQ.scala:600-850)
        uint8_t chi_crit = 0;
        uint8_t chi_count = 0;
        uint64_t axi_addr = 0;
        uint8_t axi_len = 0;
        uint8_t axi_size = 5;
        uint8_t axi_crit = 0;
        uint8_t axi_count = 0;

        // NCBTransactionPayload valid flags (regDownstreamValid / regUpstreamValid)
        std::array<bool, 2> down_valid{false, false}; // AXI R -> CHI TXDAT
        std::array<bool, 2> up_valid{false, false};   // CHI RXDAT -> AXI W

        // NCBTransactionQueue independent operation valid + barrier bits
        bool op_ar_valid = false;
        bool op_r_valid = false;
        bool op_compdata_valid = false;
        bool op_compdata_sep = false;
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
    struct OrderCAMEntry {
        bool valid = false;
        uint8_t mask = 0;
        uint64_t addr = 0;
    };

    // CHILinkActiveManagerRX & CHILinkActiveManagerTX
    Reg<bool> rx_la_req{false};
    Reg<bool> rx_la_ack{false};
    Reg<bool> tx_la_req{false};
    Reg<bool> tx_la_ack{false};

    Reg<uint64_t> alloc_age_counter{1};

    // NCBUpstreamRXREQ: regRXREQ + CHILinkCreditManagerRX (paramInitialCount = 0)
    Reg<bool> reg_rxreq_v{false};
    Reg<chi::ChiReqFull> reg_rxreq_b{};
    Reg<bool> reg_rxreq_lcrdv{false};
    Reg<bool> rxreq_u_lcrdv{false};
    Reg<uint8_t> rxreq_mon_cnt{0};
    Reg<uint8_t> rxreq_free_popcnt{static_cast<uint8_t>(Depth)};

    // NCBUpstreamRXDAT: regRXDAT + CHILinkCreditManagerRX (paramInitialCount = 15) + ProvideBuffer
    Reg<bool> reg_rxdat_v{false};
    Reg<chi::ChiDatFull> reg_rxdat_b{};
    Reg<bool> reg_rxdat_lcrdv{false};
    Reg<bool> rxdat_u_lcrdv{false};
    Reg<uint8_t> rxdat_init_cnt{0};
    Reg<uint8_t> rxdat_mon_cnt{0};
    Reg<uint8_t> rxdat_buf_cnt{0};

    // NCBUpstreamTXRSP: regTXRSPFlitPend -> regTXRSP + CHILinkCreditManagerTX
    Reg<bool> reg_txrsp_pend_v{false};
    Reg<std::array<uint32_t, 3>> reg_txrsp_pend_flit{};
    Reg<bool> reg_txrsp_v{false};
    Reg<std::array<uint32_t, 3>> reg_txrsp_flit{};
    Reg<bool> reg_txrsp_lcrdv{false};
    Reg<bool> txrsp_u_lcrdv{false};
    Reg<uint8_t> txrsp_crd_cnt{0};

    // NCBUpstreamTXDAT: regTXDATFlitPend -> regTXDAT + CHILinkCreditManagerTX
    Reg<bool> reg_txdat_pend_v{false};
    Reg<std::array<uint32_t, 14>> reg_txdat_pend_flit{};
    Reg<bool> reg_txdat_v{false};
    Reg<std::array<uint32_t, 14>> reg_txdat_flit{};
    Reg<bool> reg_txdat_lcrdv{false};
    Reg<bool> txdat_u_lcrdv{false};
    Reg<uint8_t> txdat_crd_cnt{0};

    // Downstream AR: wireSpillAR, uSpillOpDone, uRId
    NCBSpillRegister<AXI4ARFlit> ar_spill{};
    Reg<bool> ar_fire_d1{false};
    Reg<uint8_t> ar_ch_d1{0};
    Reg<bool> ar_ready_d1{false};
    NCBSpillRegister<uint8_t> ar_opdone_spill{};
    UncoreQueue<uint8_t, Depth, false, false> rid_fifo{};

    // Downstream R: regR (1-cycle input register, r.ready = true)
    Reg<bool> reg_r_v{false};
    Reg<AXI4RFlit> reg_r_b{};

    // Downstream AW / W / B: wireSpillAW, wireSpillW, uWId, uBId, regB (b.ready = true)
    NCBSpillRegister<AXI4AWFlit> aw_spill{};
    NCBSpillRegister<AXI4WFlit>  w_spill{};
    UncoreQueue<uint8_t, Depth, false, false> wid_fifo{};
    UncoreQueue<uint8_t, Depth, false, false> bid_fifo{};
    Reg<bool> reg_b_v{false};
    Reg<AXI4BFlit> reg_b_b{};

    // NCBTransactionFreeList, NCBOrderAddressCAM, NCBTransactionQueue
    std::array<Reg<bool>, Depth> reg_free{};
    std::array<Reg<OrderCAMEntry>, Depth> reg_cam{};
    std::array<Reg<Entry>, Depth> entries{};

    static uint8_t getOrderMask(uint8_t size) noexcept {
        switch (size) {
            case 0: return 0x3Fu; // 1B
            case 1: return 0x3Eu; // 2B
            case 2: return 0x3Cu; // 4B
            case 3: return 0x38u; // 8B
            case 4: return 0x30u; // 16B
            case 5: return 0x20u; // 32B
            default: return 0x00u; // 64B
        }
    }

    static bool camCompare(uint64_t a, uint64_t b, uint8_t mask) noexcept {
        if ((a >> 6) != (b >> 6)) return false;
        return ((a & 0x3FULL) & mask) == ((b & 0x3FULL) & mask);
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
    OpenNCBBridge() { reset(); }

    void reset() {
        rx_la_req.reset();
        rx_la_ack.reset();
        tx_la_req.reset();
        tx_la_ack.reset();
        alloc_age_counter.reset();

        reg_rxreq_v.reset();
        reg_rxreq_b.reset();
        reg_rxreq_lcrdv.reset();
        rxreq_u_lcrdv.reset();
        rxreq_mon_cnt.reset();
        rxreq_free_popcnt.q = static_cast<uint8_t>(Depth);
        rxreq_free_popcnt.d = static_cast<uint8_t>(Depth);

        reg_rxdat_v.reset();
        reg_rxdat_b.reset();
        reg_rxdat_lcrdv.reset();
        rxdat_u_lcrdv.reset();
        rxdat_init_cnt.reset();
        rxdat_mon_cnt.reset();
        rxdat_buf_cnt.reset();

        reg_txrsp_pend_v.reset();
        reg_txrsp_pend_flit.reset();
        reg_txrsp_v.reset();
        reg_txrsp_flit.reset();
        reg_txrsp_lcrdv.reset();
        txrsp_u_lcrdv.reset();
        txrsp_crd_cnt.reset();

        reg_txdat_pend_v.reset();
        reg_txdat_pend_flit.reset();
        reg_txdat_v.reset();
        reg_txdat_flit.reset();
        reg_txdat_lcrdv.reset();
        txdat_u_lcrdv.reset();
        txdat_crd_cnt.reset();

        ar_spill.reset();
        ar_fire_d1.reset();
        ar_ch_d1.reset();
        ar_ready_d1.reset();
        ar_opdone_spill.reset();
        rid_fifo.reset();

        reg_r_v.reset();
        reg_r_b.reset();

        aw_spill.reset();
        w_spill.reset();
        wid_fifo.reset();
        bid_fifo.reset();
        reg_b_v.reset();
        reg_b_b.reset();

        for (auto& f : reg_free) { f.q = true; f.d = true; }
        for (auto& c : reg_cam) c.reset();
        for (auto& e : entries) e.reset();
    }

    void syncOutputs(bool in_reset, ChiPortPins& sn_pins) const noexcept {
        if (in_reset) {
            sn_pins.rxsactive = false;
            sn_pins.rx_linkactivereq = false;
            sn_pins.tx_linkactiveack = false;
            sn_pins.rx_rsp_flitpend = false;
            sn_pins.rx_rsp_flitv = false;
            sn_pins.rx_rsp_flit = {};
            sn_pins.rx_dat_flitpend = false;
            sn_pins.rx_dat_flitv = false;
            sn_pins.rx_dat_flit = {};
            sn_pins.tx_req_lcrdv = false;
            sn_pins.tx_dat_lcrdv = false;
            return;
        }

        bool all_free = true;
        for (size_t i = 0; i < Depth; ++i) {
            if (!reg_free[i].q) { all_free = false; break; }
        }
        sn_pins.rxsactive = !all_free;
        sn_pins.rx_linkactivereq = tx_la_req.q;
        sn_pins.tx_linkactiveack = rx_la_ack.q;

        sn_pins.rx_rsp_flitpend = reg_txrsp_pend_v.q;
        sn_pins.rx_rsp_flitv    = reg_txrsp_v.q;
        sn_pins.rx_rsp_flit     = reg_txrsp_flit.q;

        sn_pins.rx_dat_flitpend = reg_txdat_pend_v.q;
        sn_pins.rx_dat_flitv    = reg_txdat_v.q;
        sn_pins.rx_dat_flit     = reg_txdat_flit.q;

        sn_pins.tx_req_lcrdv = reg_rxreq_lcrdv.q;
        sn_pins.tx_dat_lcrdv = reg_rxdat_lcrdv.q;
    }

    void peekAxiOutputs(AXI4Bus256& axi) const noexcept {
        axi.ar_valid = ar_spill.outValid();
        const auto& ar = ar_spill.outBits();
        axi.ar_id = ar.id; axi.ar_addr = ar.addr; axi.ar_len = ar.len; axi.ar_size = ar.size; axi.ar_burst = ar.burst;

        axi.aw_valid = aw_spill.outValid();
        const auto& aw = aw_spill.outBits();
        axi.aw_id = aw.id; axi.aw_addr = aw.addr; axi.aw_len = aw.len; axi.aw_size = aw.size; axi.aw_burst = aw.burst;

        axi.w_valid = w_spill.outValid();
        const auto& w = w_spill.outBits();
        axi.w_data = w.data; axi.w_strb = w.strb; axi.w_last = w.last;

        axi.r_ready = true;
        axi.b_ready = true;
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

        // Link Active States (CHILinkActiveManagerRX & CHILinkActiveManagerTX)
        bool rx_run   =  rx_la_req.q &&  rx_la_ack.q;
        bool rx_deact = !rx_la_req.q &&  rx_la_ack.q;
        bool tx_deact = !tx_la_req.q &&  tx_la_ack.q;

        rx_la_req.d = sn_pins.tx_linkactivereq;
        bool n_rx_ack = rx_la_ack.q;
        if (rx_la_req.q && !rx_la_ack.q) n_rx_ack = true;       // goRunReady = true
        else if (!rx_la_req.q && rx_la_ack.q) n_rx_ack = false; // goStopReady = true
        rx_la_ack.d = n_rx_ack;

        tx_la_ack.d = sn_pins.rx_linkactiveack;
        bool n_tx_req = tx_la_req.q;
        if (!tx_la_req.q && !tx_la_ack.q) n_tx_req = true;      // goActivateReady = true, goDeactivateReady = false
        tx_la_req.d = n_tx_req;

        std::array<Entry, Depth> next_e{};
        std::array<bool, Depth> next_free{};
        std::array<OrderCAMEntry, Depth> next_cam{};
        for (size_t i = 0; i < Depth; ++i) {
            next_e[i]    = entries[i].q;
            next_free[i] = reg_free[i].q;
            next_cam[i]  = reg_cam[i].q;
        }

        // 0. NCBTransactionQueue logicEntryFree (evaluated from current registered state!)
        std::array<bool, Depth> entry_free{};
        uint8_t free_pop = 0;
        for (size_t i = 0; i < Depth; ++i) {
            const auto& e = entries[i].q;
            bool any_chi = e.op_comp_valid || e.op_dbid_valid || e.op_compdbid_valid ||
                           e.op_rr_valid || e.op_compdata_valid;
            bool any_axi = e.op_aw_valid || e.op_w_valid || e.op_b_valid ||
                           e.op_ar_valid || e.op_r_valid;
            if (e.valid && !any_chi && !any_axi) {
                entry_free[i] = true;
                ++free_pop;
                next_e[i].valid = false;
                next_free[i] = true;
                next_cam[i].valid = false;
            }
        }
        // Clear order relation on logicEntryFree
        for (size_t i = 0; i < Depth; ++i) {
            if (entries[i].q.valid && entries[i].q.order_valid) {
                size_t oidx = entries[i].q.order_idx % Depth;
                if (oidx != i && entry_free[oidx]) {
                    next_e[i].order_valid = false;
                }
            }
        }

        // NCBTransactionFreeList priority selection
        bool free_avail = false;
        size_t free_idx = 0;
        for (size_t i = 0; i < Depth; ++i) {
            if (reg_free[i].q) { free_avail = true; free_idx = i; break; }
        }

        // Task valid masks (NCBTransactionQueue.scala:714-755: ALL 4 gated on !order.valid!)
        uint64_t ar_mask = 0, aw_mask = 0, rsp_mask = 0, dat_mask = 0;
        for (size_t i = 0; i < Depth; ++i) {
            const auto& e = entries[i].q;
            if (!e.valid || e.order_valid) continue;
            if (e.op_ar_valid) ar_mask |= (1ULL << i);
            if (e.op_aw_valid && !e.aw_barrier_wdata) aw_mask |= (1ULL << i);
            if (e.op_compdbid_valid || e.op_dbid_valid ||
                (e.op_comp_valid && !e.comp_barrier_b) ||
                (e.op_rr_valid && !e.rr_barrier_ar)) {
                rsp_mask |= (1ULL << i);
            }
            if (e.op_compdata_valid && e.down_valid[e.chi_crit & 1u]) {
                dat_mask |= (1ULL << i);
            }
        }

        size_t ar_ch = 0, aw_ch = 0, rsp_ch = 0, dat_ch = 0;
        bool ar_v  = selectOldest(ar_mask, ar_ch);
        bool aw_v  = selectOldest(aw_mask, aw_ch);
        bool rsp_v = selectOldest(rsp_mask, rsp_ch);
        bool dat_v = selectOldest(dat_mask, dat_ch);

        // 1. Downstream AR (NCBDownstreamAR.scala)
        AXI4ARFlit ar_enq{};
        bool ar_spill_rdy = ar_spill.inReady();
        bool ar_spill_fire = ar_v && ar_spill_rdy;
        if (ar_v) {
            const auto& e = entries[ar_ch].q;
            ar_enq.id    = static_cast<uint16_t>(ar_ch);
            ar_enq.addr  = e.axi_addr;
            ar_enq.len   = e.axi_len;
            ar_enq.size  = e.axi_size;
            ar_enq.burst = 1u;
            if (ar_spill_rdy) {
                next_e[ar_ch].op_ar_valid = false; // opPoNR
            }
        }
        bool ar_er = false; AXI4ARFlit ar_out{};
        ar_spill.evalComb(ar_v, ar_enq, axi.ar_ready, ar_er, axi.ar_valid, ar_out);
        axi.ar_id = ar_out.id; axi.ar_addr = ar_out.addr; axi.ar_len = ar_out.len;
        axi.ar_size = ar_out.size; axi.ar_burst = ar_out.burst;

        ar_fire_d1.d  = ar_spill_fire;
        ar_ch_d1.d    = static_cast<uint8_t>(ar_ch);
        ar_ready_d1.d = axi.ar_ready;

        bool opdone_er = false, opdone_dv = false;
        uint8_t opdone_ch = 0;
        ar_opdone_spill.evalComb(ar_fire_d1.q, ar_ch_d1.q, ar_ready_d1.q, opdone_er, opdone_dv, opdone_ch);
        if (opdone_dv && ar_ready_d1.q) {
            size_t ch = opdone_ch % Depth;
            next_e[ch].rr_barrier_ar = false;
        }

        // 2. Downstream R (NCBDownstreamR.scala: io.r.ready := true.B, 1-cycle regR)
        axi.r_ready = true;
        bool rid_er = false, rid_dv = false;
        uint8_t rid_front = 0;
        bool r_last_fire = reg_r_v.q && reg_r_b.q.last;
        rid_fifo.evalComb(ar_spill_fire, static_cast<uint8_t>(ar_ch), r_last_fire, rid_er, rid_dv, rid_front);

        if (reg_r_v.q) {
            size_t rid = reg_r_b.q.id % Depth;
            if (entries[rid].q.valid) {
                uint8_t crit = entries[rid].q.axi_crit & 1u;
                next_e[rid].data[crit] = reg_r_b.q.data;
                next_e[rid].down_valid[crit] = true;
                if (reg_r_b.q.last) {
                    next_e[rid].op_r_valid = false;
                } else {
                    next_e[rid].axi_crit  = static_cast<uint8_t>(crit ^ 1u);
                    next_e[rid].axi_count = static_cast<uint8_t>(entries[rid].q.axi_count - 1u);
                }
            }
        }
        reg_r_v.d = axi.r_valid;
        reg_r_b.d = axi.r_valid ? AXI4RFlit{axi.r_id, axi.r_data, axi.r_resp, axi.r_last} : reg_r_b.q;

        // 3. Downstream AW & W (NCBDownstreamAW.scala & NCBDownstreamW.scala)
        AXI4AWFlit aw_enq{};
        bool aw_spill_rdy = aw_spill.inReady();
        bool aw_spill_fire = aw_v && aw_spill_rdy;
        if (aw_v) {
            const auto& e = entries[aw_ch].q;
            aw_enq.id    = static_cast<uint16_t>(aw_ch);
            aw_enq.addr  = e.axi_addr;
            aw_enq.len   = e.axi_len;
            aw_enq.size  = e.axi_size;
            aw_enq.burst = 1u;
            if (aw_spill_rdy) {
                next_e[aw_ch].op_aw_valid = false; // opPoNR
            }
        }
        bool aw_er = false; AXI4AWFlit aw_out{};
        aw_spill.evalComb(aw_v, aw_enq, axi.aw_ready, aw_er, axi.aw_valid, aw_out);
        axi.aw_id = aw_out.id; axi.aw_addr = aw_out.addr; axi.aw_len = aw_out.len;
        axi.aw_size = aw_out.size; axi.aw_burst = aw_out.burst;

        bool w_enq_v = false;
        bool wid_pop = false;
        size_t w_ch = 0;
        AXI4WFlit w_enq{};
        bool w_spill_rdy = w_spill.inReady();
        if (!wid_fifo.empty()) {
            w_ch = wid_fifo.peekFront() % Depth;
            const auto& e = entries[w_ch].q;
            uint8_t crit = e.axi_crit & 1u;
            if (e.valid && e.up_valid[crit]) {
                bool is_last = (e.axi_count == 0u);
                w_enq_v = true;
                w_enq.data = e.data[crit];
                w_enq.strb = e.strb[crit];
                w_enq.last = is_last;
                if (w_spill_rdy) {
                    if (is_last) {
                        next_e[w_ch].op_w_valid = false; // opPoNR
                        wid_pop = true;
                    } else {
                        next_e[w_ch].axi_crit  = static_cast<uint8_t>(crit ^ 1u);
                        next_e[w_ch].axi_count = static_cast<uint8_t>(e.axi_count - 1u);
                    }
                }
            }
        }
        bool wid_er = false, wid_dv = false;
        uint8_t wid_db = 0;
        wid_fifo.evalComb(aw_spill_fire, static_cast<uint8_t>(aw_ch), wid_pop, wid_er, wid_dv, wid_db);

        bool w_er = false; AXI4WFlit w_out{};
        w_spill.evalComb(w_enq_v, w_enq, axi.w_ready, w_er, axi.w_valid, w_out);
        axi.w_data = w_out.data; axi.w_strb = w_out.strb; axi.w_last = w_out.last;

        // 4. Downstream B (NCBDownstreamB.scala: io.b.ready := true.B, 1-cycle regB)
        axi.b_ready = true;
        bool bid_er = false, bid_dv = false;
        uint8_t bid_front = 0;
        bid_fifo.evalComb(wid_pop, static_cast<uint8_t>(w_ch), reg_b_v.q, bid_er, bid_dv, bid_front);

        if (reg_b_v.q) {
            size_t bid = reg_b_b.q.id % Depth;
            if (entries[bid].q.valid) {
                next_e[bid].op_b_valid     = false;
                next_e[bid].comp_barrier_b = false;
            }
        }
        reg_b_v.d = axi.b_valid;
        reg_b_b.d = axi.b_valid ? AXI4BFlit{axi.b_id, axi.b_resp} : reg_b_b.q;

        // 5. Upstream TXRSP (NCBUpstreamTXRSP.scala + CHILinkCreditManagerTX)
        bool rsp_crd_avail = (txrsp_crd_cnt.q != 0u);
        bool rsp_lcrd_ret  = tx_deact && rsp_crd_avail;
        bool rsp_go        = rsp_crd_avail && rsp_v;

        chi::ChiRspFull rsp_bits{};
        if (rsp_go) {
            const auto& e = entries[rsp_ch].q;
            rsp_bits.qos      = e.req.qos;
            rsp_bits.tgtID    = e.req.srcID;
            rsp_bits.srcID    = e.req.tgtID & 0x7FFu;
            rsp_bits.txnID    = e.req.txnID;
            rsp_bits.dbID     = static_cast<uint16_t>(rsp_ch & 0x3Fu);
            rsp_bits.traceTag = e.req.traceTag;
            if (e.op_compdbid_valid) {
                rsp_bits.opcode = tx_deact ? chi::RspOp::RespLCrdReturn : chi::RspOp::CompDBIDResp;
                next_e[rsp_ch].op_compdbid_valid = false;
            } else if (e.op_dbid_valid) {
                rsp_bits.opcode = tx_deact ? chi::RspOp::RespLCrdReturn : chi::RspOp::DBIDResp;
                next_e[rsp_ch].op_dbid_valid = false;
            } else if (e.op_comp_valid && !e.comp_barrier_b) {
                rsp_bits.opcode = tx_deact ? chi::RspOp::RespLCrdReturn : chi::RspOp::Comp;
                next_e[rsp_ch].op_comp_valid = false;
            } else if (e.op_rr_valid && !e.rr_barrier_ar) {
                rsp_bits.opcode = tx_deact ? chi::RspOp::RespLCrdReturn : chi::RspOp::ReadReceipt;
                next_e[rsp_ch].op_rr_valid = false;
            }
        }
        reg_txrsp_v.d    = reg_txrsp_pend_v.q;
        reg_txrsp_flit.d = reg_txrsp_pend_v.q ? reg_txrsp_pend_flit.q : reg_txrsp_flit.q;

        bool next_rsp_pend_v = rsp_go || rsp_lcrd_ret;
        reg_txrsp_pend_v.d = next_rsp_pend_v;
        reg_txrsp_pend_flit.d = rsp_go ? rsp_bits.pack()
                              : (rsp_lcrd_ret ? chi::ChiRspFull{}.pack() : reg_txrsp_pend_flit.q);

        uint8_t n_rsp_crd = txrsp_crd_cnt.q;
        if (txrsp_u_lcrdv.q && !rsp_go && !rsp_lcrd_ret) n_rsp_crd = static_cast<uint8_t>(n_rsp_crd + 1u);
        else if (!txrsp_u_lcrdv.q && (rsp_go || rsp_lcrd_ret)) n_rsp_crd = static_cast<uint8_t>(n_rsp_crd - 1u);
        txrsp_crd_cnt.d   = n_rsp_crd;
        txrsp_u_lcrdv.d   = reg_txrsp_lcrdv.q;
        reg_txrsp_lcrdv.d = sn_pins.rx_rsp_lcrdv;

        // 6. Upstream TXDAT (NCBUpstreamTXDAT.scala + CHILinkCreditManagerTX)
        bool dat_crd_avail = (txdat_crd_cnt.q != 0u);
        bool dat_lcrd_ret  = tx_deact && dat_crd_avail;
        bool dat_go        = dat_crd_avail && dat_v;

        chi::ChiDatFull dat_bits{};
        if (dat_go) {
            const auto& e = entries[dat_ch].q;
            uint8_t crit = e.chi_crit & 1u;
            dat_bits.qos      = e.req.qos;
            dat_bits.tgtID    = e.req.srcID;
            dat_bits.srcID    = e.req.tgtID & 0x7FFu;
            dat_bits.txnID    = e.req.txnID;
            dat_bits.homeNID  = e.req.srcID;
            dat_bits.opcode   = tx_deact ? chi::DatOp::DataLCrdReturn
                              : (e.op_compdata_sep ? chi::DatOp::DataSepResp : chi::DatOp::CompData);
            dat_bits.resp     = chi::CohState::I;
            dat_bits.dbID     = 0u;
            dat_bits.ccID     = static_cast<uint8_t>((e.req.addr >> 4) & 0x3u);
            dat_bits.dataID   = static_cast<uint8_t>(crit << 1);
            dat_bits.traceTag = e.req.traceTag;
            dat_bits.be       = 0u;
            dat_bits.data     = e.data[crit];
            dat_bits.dataCheck = chi::computeOddParityCheck32(dat_bits.data);

            if (e.chi_count == 0u) {
                next_e[dat_ch].op_compdata_valid = false;
            }
            next_e[dat_ch].chi_crit  = static_cast<uint8_t>(crit ^ 1u);
            next_e[dat_ch].chi_count = static_cast<uint8_t>(e.chi_count - 1u);
        }
        reg_txdat_v.d    = reg_txdat_pend_v.q;
        reg_txdat_flit.d = reg_txdat_pend_v.q ? reg_txdat_pend_flit.q : reg_txdat_flit.q;

        bool next_dat_pend_v = dat_go || dat_lcrd_ret;
        reg_txdat_pend_v.d = next_dat_pend_v;
        reg_txdat_pend_flit.d = dat_go ? dat_bits.pack()
                              : (dat_lcrd_ret ? chi::ChiDatFull{}.pack() : reg_txdat_pend_flit.q);

        uint8_t n_dat_crd = txdat_crd_cnt.q;
        if (txdat_u_lcrdv.q && !dat_go && !dat_lcrd_ret) n_dat_crd = static_cast<uint8_t>(n_dat_crd + 1u);
        else if (!txdat_u_lcrdv.q && (dat_go || dat_lcrd_ret)) n_dat_crd = static_cast<uint8_t>(n_dat_crd - 1u);
        txdat_crd_cnt.d   = n_dat_crd;
        txdat_u_lcrdv.d   = reg_txdat_lcrdv.q;
        reg_txdat_lcrdv.d = sn_pins.rx_dat_lcrdv;

        // 7. Upstream RXREQ (NCBUpstreamRXREQ.scala + CHILinkCreditManagerRX)
        bool rxreq_is_lcrd_ret = reg_rxreq_v.q && (reg_rxreq_b.q.opcode == chi::ReqOp::ReqLCrdReturn);
        bool rxreq_alloc_en    = reg_rxreq_v.q && !rxreq_is_lcrd_ret;

        uint64_t next_age = alloc_age_counter.q;
        if (rxreq_alloc_en && free_avail) {
            const auto& rq = reg_rxreq_b.q;
            uint8_t opc = rq.opcode;
            bool is_rd  = (opc == chi::ReqOp::ReadNoSnp || opc == 0x11u /*ReadNoSnpSep*/ || opc == chi::ReqOp::ReadOnce);
            bool is_wr  = (opc == chi::ReqOp::WriteNoSnpPtl || opc == chi::ReqOp::WriteNoSnpFull);
            bool is_cmo = (opc == chi::ReqOp::CleanShared || opc == 0x27u /*CleanSharedPersist*/ ||
                           opc == chi::ReqOp::CleanInvalid || opc == chi::ReqOp::MakeInvalid);

            Entry ne{};
            ne.valid     = true;
            ne.age_seq   = next_age++;
            ne.req       = rq;
            ne.chi_crit  = static_cast<uint8_t>((rq.addr >> 5) & 1ULL);
            ne.chi_count = (rq.size >= 6u) ? 1u : 0u;

            if (rq.size >= 6u) {
                ne.axi_addr  = rq.addr & ~63ULL;
                ne.axi_size  = 5u;
                ne.axi_len   = 1u;
                ne.down_valid = {false, false};
            } else {
                uint64_t align_mask = (rq.size == 0u) ? ~0ULL : ~((1ULL << rq.size) - 1ULL);
                ne.axi_addr  = rq.addr & align_mask;
                ne.axi_size  = rq.size;
                ne.axi_len   = 0u;
                uint8_t half = static_cast<uint8_t>((rq.addr >> 5) & 1ULL);
                ne.down_valid = {(half != 0u), (half == 0u)}; // ~allocate.mask
            }
            ne.axi_crit  = static_cast<uint8_t>((ne.axi_addr >> 5) & 1ULL);
            ne.axi_count = ne.axi_len;
            ne.up_valid  = {false, false};

            // Query NCBOrderAddressCAM (WriteAddress on DDR, None on MMIO)
            if constexpr (!EmitReadReceipt) {
                uint8_t qmask = getOrderMask(rq.size);
                for (size_t j = 0; j < Depth; ++j) {
                    if (reg_cam[j].q.valid && camCompare(reg_cam[j].q.addr, rq.addr, reg_cam[j].q.mask & qmask)) {
                        ne.order_idx   = static_cast<uint8_t>(j);
                        ne.order_valid = !(j != free_idx && entry_free[j]);
                        break;
                    }
                }
                if (is_wr) {
                    for (size_t j = 0; j < Depth; ++j) {
                        if (j == free_idx) {
                            next_cam[j] = {true, qmask, rq.addr};
                        } else if (reg_cam[j].q.valid &&
                                   camCompare(reg_cam[j].q.addr, rq.addr, reg_cam[j].q.mask & qmask)) {
                            next_cam[j].valid = false;
                        }
                    }
                }
            }

            if (is_rd) {
                ne.op_ar_valid       = true;
                ne.op_r_valid        = true;
                ne.op_compdata_valid = true;
                ne.op_compdata_sep   = (opc == 0x11u);
                bool req_acc = (rq.order == 1u);
                bool end_ord = EmitReadReceipt && (rq.order == 3u || rq.order != 0u);
                if (req_acc || end_ord) {
                    ne.op_rr_valid   = true;
                    ne.rr_barrier_ar = EmitReadReceipt; // readReceiptAfterAcception
                }
            } else if (is_wr) {
                bool use_comp_dbid    = (!EmitReadReceipt) || rq.memAttr.ewa;
                ne.op_compdbid_valid  = use_comp_dbid;
                ne.op_dbid_valid      = !use_comp_dbid;
                ne.op_comp_valid      = !use_comp_dbid;
                ne.comp_barrier_b     = (!rq.memAttr.ewa) && EmitReadReceipt;
                ne.op_aw_valid        = true;
                ne.aw_barrier_wdata   = (opc != chi::ReqOp::WriteNoSnpFull);
                ne.op_w_valid         = true;
                ne.op_b_valid         = true;
            } else if (is_cmo) {
                ne.op_comp_valid   = true;
                ne.comp_barrier_b  = false;
            }

            next_e[free_idx]    = ne;
            next_free[free_idx] = false;
        }
        alloc_age_counter.d = next_age;

        // RXREQ Link Credit Manager
        bool rxreq_mon_full   = (rxreq_mon_cnt.q == 15u);
        bool rxreq_free_crd   = (rxreq_free_popcnt.q != 0u) && rx_run && !rxreq_mon_full;
        bool rxreq_logic_lcrd = rx_run && rxreq_free_crd;
        rxreq_free_popcnt.d = static_cast<uint8_t>(rxreq_free_popcnt.q + free_pop - (rxreq_free_crd ? 1u : 0u));

        uint8_t n_rxreq_mon = rxreq_mon_cnt.q;
        bool rxreq_cons_or_ret = rxreq_alloc_en || rxreq_is_lcrd_ret;
        if (rxreq_logic_lcrd && !rxreq_cons_or_ret) n_rxreq_mon = static_cast<uint8_t>(n_rxreq_mon + 1u);
        else if (!rxreq_logic_lcrd && rxreq_cons_or_ret) n_rxreq_mon = static_cast<uint8_t>(n_rxreq_mon - 1u);
        rxreq_mon_cnt.d   = n_rxreq_mon;
        reg_rxreq_lcrdv.d = rxreq_u_lcrdv.q;
        rxreq_u_lcrdv.d   = rxreq_logic_lcrd;

        reg_rxreq_v.d = sn_pins.tx_req_flitv;
        reg_rxreq_b.d = sn_pins.tx_req_flitv ? chi::ChiReqFull::unpack(sn_pins.tx_req_flit) : reg_rxreq_b.q;

        // 8. Upstream RXDAT (NCBUpstreamRXDAT.scala + CHILinkCreditManagerRX + ProvideBuffer)
        if (reg_rxdat_v.q) {
            const auto& rd = reg_rxdat_b.q;
            size_t did = (rd.txnID & 0x3Fu) % Depth;
            if (rd.opcode == chi::DatOp::NonCopyBackWrData && entries[did].q.valid) {
                uint8_t b = (rd.dataID >> 1) & 1u;
                next_e[did].data[b]     = rd.data;
                next_e[did].strb[b]     = rd.be;
                next_e[did].up_valid[b] = true;
                next_e[did].aw_barrier_wdata = false;
            } else if (rd.opcode == chi::DatOp::WriteDataCancel && entries[did].q.valid) {
                next_e[did].comp_barrier_b = false;
                next_e[did].op_aw_valid = false;
                next_e[did].op_w_valid  = false;
                next_e[did].op_b_valid  = false;
            }
        }

        bool rxdat_init_done = (rxdat_init_cnt.q == 15u);
        uint8_t n_rxdat_init = rxdat_init_cnt.q;
        if (rx_run && !rxdat_init_done) n_rxdat_init = static_cast<uint8_t>(n_rxdat_init + 1u);
        else if (rx_deact) n_rxdat_init = 0u;
        rxdat_init_cnt.d = n_rxdat_init;

        bool rxdat_rdy      = rx_run && rxdat_init_done;
        bool rxdat_buf_emp  = (rxdat_buf_cnt.q == 0u);
        bool rxdat_push     = reg_rxdat_v.q;
        bool rxdat_buf_inc  = rxdat_push && (!rxdat_rdy || rxdat_buf_emp);
        bool rxdat_buf_dec  = (!rxdat_push && rxdat_rdy) && !rxdat_buf_emp;
        uint8_t n_rxdat_buf = rxdat_buf_cnt.q;
        if (rxdat_buf_inc) n_rxdat_buf = static_cast<uint8_t>(n_rxdat_buf + 1u);
        else if (rxdat_buf_dec) n_rxdat_buf = static_cast<uint8_t>(n_rxdat_buf - 1u);
        rxdat_buf_cnt.d = n_rxdat_buf;

        bool rxdat_logic_lcrd = rx_run && (rxdat_init_done ? !rxdat_buf_emp : true);
        uint8_t n_rxdat_mon = rxdat_mon_cnt.q;
        if (rxdat_logic_lcrd && !reg_rxdat_v.q) n_rxdat_mon = static_cast<uint8_t>(n_rxdat_mon + 1u);
        else if (!rxdat_logic_lcrd && reg_rxdat_v.q) n_rxdat_mon = static_cast<uint8_t>(n_rxdat_mon - 1u);
        rxdat_mon_cnt.d   = n_rxdat_mon;
        reg_rxdat_lcrdv.d = rxdat_u_lcrdv.q;
        rxdat_u_lcrdv.d   = rxdat_logic_lcrd;

        reg_rxdat_v.d = sn_pins.tx_dat_flitv;
        reg_rxdat_b.d = sn_pins.tx_dat_flitv ? chi::ChiDatFull::unpack(sn_pins.tx_dat_flit) : reg_rxdat_b.q;

        for (size_t i = 0; i < Depth; ++i) {
            entries[i].d  = next_e[i];
            reg_free[i].d = next_free[i];
            reg_cam[i].d  = next_cam[i];
        }
    }

    void posedge() {
        rx_la_req.posedge();
        rx_la_ack.posedge();
        tx_la_req.posedge();
        tx_la_ack.posedge();
        alloc_age_counter.posedge();

        reg_rxreq_v.posedge();
        reg_rxreq_b.posedge();
        reg_rxreq_lcrdv.posedge();
        rxreq_u_lcrdv.posedge();
        rxreq_mon_cnt.posedge();
        rxreq_free_popcnt.posedge();

        reg_rxdat_v.posedge();
        reg_rxdat_b.posedge();
        reg_rxdat_lcrdv.posedge();
        rxdat_u_lcrdv.posedge();
        rxdat_init_cnt.posedge();
        rxdat_mon_cnt.posedge();
        rxdat_buf_cnt.posedge();

        reg_txrsp_pend_v.posedge();
        reg_txrsp_pend_flit.posedge();
        reg_txrsp_v.posedge();
        reg_txrsp_flit.posedge();
        reg_txrsp_lcrdv.posedge();
        txrsp_u_lcrdv.posedge();
        txrsp_crd_cnt.posedge();

        reg_txdat_pend_v.posedge();
        reg_txdat_pend_flit.posedge();
        reg_txdat_v.posedge();
        reg_txdat_flit.posedge();
        reg_txdat_lcrdv.posedge();
        txdat_u_lcrdv.posedge();
        txdat_crd_cnt.posedge();

        ar_spill.posedge();
        ar_fire_d1.posedge();
        ar_ch_d1.posedge();
        ar_ready_d1.posedge();
        ar_opdone_spill.posedge();
        rid_fifo.posedge();

        reg_r_v.posedge();
        reg_r_b.posedge();

        aw_spill.posedge();
        w_spill.posedge();
        wid_fifo.posedge();
        bid_fifo.posedge();
        reg_b_v.posedge();
        reg_b_b.posedge();

        for (auto& f : reg_free) f.posedge();
        for (auto& c : reg_cam) c.posedge();
        for (auto& e : entries) e.posedge();
    }
};

using OpenNCBDDR  = OpenNCBBridge<64, false>;
using OpenNCBMMIO = OpenNCBBridge<32, true>;

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_UNCORE_OPEN_NCB_HH__
