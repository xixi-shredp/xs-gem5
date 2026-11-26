// 1:1 Chisel-to-C++ OpenLLC Slice, LinkMonitors, Xbars, and SubDirectories
// Mirrors rtl/XSCache/src/main/scala/openLLC/{Slice,MainPipe,Directory,DataStorage,
// RequestBuffer,RequestArb,RefillUnit,ResponseUnit,SnoopUnit,MemUnit}.scala and
// rtl/XSCache/src/main/scala/openLLC/{chi/LinkLayer,chi/TXDAT,chi/RXREQ}.scala
#ifndef __CPU_KMHV3_UNCORE_LLC_SLICE_HH__
#define __CPU_KMHV3_UNCORE_LLC_SLICE_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"

namespace gem5::kmhv3::llc {

static constexpr size_t Banks       = DefaultConfigParams::LLCSlices; // 4
static constexpr size_t Ways        = DefaultConfigParams::LLCWays;   // 16
static constexpr size_t Sets        = (16 * 1024 * 1024) / (Banks * Ways * 64); // 4096
static constexpr size_t ClientSets  = 2048;
static constexpr size_t ClientWays  = 10;
static constexpr size_t MshrsAll    = 16;
static constexpr size_t ReqBufDepth = 8;
static constexpr size_t NumRNs      = 1;

struct LLCBlock512 {
    std::array<std::array<uint64_t, 4>, 2> beats{};
};

struct LLCSelfMeta {
    bool valid = false;
    bool dirty = false;
};

struct LLCClientMeta {
    bool valid = false;
};

inline constexpr void parseLLCAddress(uint64_t addr, uint64_t& tag, uint16_t& set, uint8_t& bank) noexcept {
    bank = static_cast<uint8_t>((addr >> 6) & 0x3ULL);
    set  = static_cast<uint16_t>((addr >> 8) & 0xFFFULL);
    tag  = (addr >> 20) & 0xFFFFFFFULL;
}

inline constexpr void parseClientLineAddr(uint64_t tag, uint16_t set, uint64_t& ctag, uint16_t& cset) noexcept {
    uint64_t line = ((tag & 0xFFFFFFFULL) << 12) | (set & 0xFFFULL);
    cset = static_cast<uint16_t>(line & 0x7FFULL);
    ctag = (line >> 11) & 0x1FFFFFFFULL;
}

inline constexpr uint64_t makeLLCAddress(uint64_t tag, uint16_t set, uint8_t bank, uint8_t off = 0) noexcept {
    return ((tag & 0xFFFFFFFULL) << 20) |
           (static_cast<uint64_t>(set & 0xFFFu) << 8) |
           (static_cast<uint64_t>(bank & 0x3u) << 6) |
           static_cast<uint64_t>(off & 0x3Fu);
}

inline constexpr uint64_t makeClientAddress(uint64_t ctag, uint16_t cset, uint8_t bank, uint8_t off = 0) noexcept {
    uint64_t line = ((ctag & 0x1FFFFFFFULL) << 11) | (cset & 0x7FFULL);
    return (line << 8) |
           (static_cast<uint64_t>(bank & 0x3u) << 6) |
           static_cast<uint64_t>(off & 0x3Fu);
}

// =============================================================================
// 1:1 OpenLLC RNLinkMonitor & SNLinkMonitor (openLLC/chi/LinkLayer.scala)
// Default Blocking = true matches Chisel Queue(15, pipe=true, flow=false)
// =============================================================================
template <bool Blocking = true, size_t Credits = 15>
class RNLinkMonitorT {
private:
    Reg<uint8_t> txState{chi::LinkState::STOP};
    Reg<uint8_t> rxState{chi::LinkState::STOP};
    RegEnable<uint16_t> rnID{0};
    Reg<bool> rx_linkactivereq_d1{false};
    Reg<bool> rx_linkactiveack_reg{false};
    Reg<bool> syscoack_reg{false};

    Decoupled2LCreditLink<4> txsnp_link;
    Decoupled2LCreditLink<3> txrsp_link;
    Decoupled2LCreditLink<14> txdat_link;
    LCredit2DecoupledLink<chi::ChiReqFull, 6, Credits, Blocking> rxreq_link;
    LCredit2DecoupledLink<chi::ChiRspFull, 3, Credits, Blocking> rxrsp_link;
    LCredit2DecoupledLink<chi::ChiDatFull, 14, Credits, Blocking> rxdat_link;

    static uint8_t decodeLinkState(bool req, bool ack) noexcept {
        if (req && !ack) return chi::LinkState::ACTIVATE;
        if (req && ack)  return chi::LinkState::RUN;
        if (!req && ack) return chi::LinkState::DEACTIVATE;
        return chi::LinkState::STOP;
    }

public:
    void reset() {
        txState.reset();
        rxState.reset();
        rnID.reset();
        rx_linkactivereq_d1.reset();
        rx_linkactiveack_reg.reset();
        syscoack_reg.reset();
        txsnp_link.reset();
        txrsp_link.reset();
        txdat_link.reset();
        rxreq_link.reset();
        rxrsp_link.reset();
        rxdat_link.reset();
    }

    [[nodiscard]] bool isActive() const noexcept {
        return txState.q == chi::LinkState::RUN && rxState.q == chi::LinkState::RUN;
    }
    [[nodiscard]] bool txsnpReady() const noexcept { return txsnp_link.inReady(txState.q); }
    [[nodiscard]] bool txrspReady() const noexcept { return txrsp_link.inReady(txState.q); }
    [[nodiscard]] bool txdatReady() const noexcept { return txdat_link.inReady(txState.q); }

    void syncOutputs(bool in_reset, ChiPortPins& rn_pins) const noexcept {
        rn_pins.rxsactive = true;
        rn_pins.rx_linkactivereq = !in_reset;
        bool rxDeact_w = rxreq_link.reclaimLCredit() && rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        rn_pins.tx_linkactiveack = rx_linkactivereq_d1.q || !rxDeact_w;
        rn_pins.syscoack = syscoack_reg.q;

        rn_pins.rx_snp_flitpend = txsnp_link.flitpend();
        rn_pins.rx_snp_flitv = txsnp_link.flitv();
        rn_pins.rx_snp_flit = txsnp_link.flit();

        rn_pins.rx_rsp_flitpend = txrsp_link.flitpend();
        rn_pins.rx_rsp_flitv = txrsp_link.flitv();
        rn_pins.rx_rsp_flit = txrsp_link.flit();

        rn_pins.rx_dat_flitpend = txdat_link.flitpend();
        rn_pins.rx_dat_flitv = txdat_link.flitv();
        rn_pins.rx_dat_flit = txdat_link.flit();

        rn_pins.tx_req_lcrdv = rxreq_link.lcrdv();
        rn_pins.tx_rsp_lcrdv = rxrsp_link.lcrdv();
        rn_pins.tx_dat_lcrdv = rxdat_link.lcrdv();
    }

    void evalComb(bool in_reset, uint16_t entranceID, uint16_t nodeID, ChiPortPins& rn_pins,
                  bool txsnp_valid, const chi::ChiSnpFull& txsnp_bits, bool& txsnp_ready,
                  bool txrsp_valid, const chi::ChiRspFull& txrsp_bits, bool& txrsp_ready,
                  bool txdat_valid, const chi::ChiDatFull& txdat_bits, bool& txdat_ready,
                  bool rxreq_ready, bool& rxreq_valid, chi::ChiReqFull& rxreq_bits,
                  bool rxrsp_ready, bool& rxrsp_valid, chi::ChiRspFull& rxrsp_bits,
                  bool rxdat_ready, bool& rxdat_valid, chi::ChiDatFull& rxdat_bits,
                  bool preserve_srcid = false, bool preserve_rx_ids = false) {
        syncOutputs(in_reset, rn_pins);

        if (rn_pins.tx_req_flitv) {
            // RNLinkMonitor.sv:215: rnID <= io_out_tx_req_flit[146:136]
            uint16_t flit_rnid = static_cast<uint16_t>((rn_pins.tx_req_flit[4] >> 8) & 0x7FFu);
            rnID.update(flit_rnid, true);
        } else {
            rnID.update(0, false);
        }

        txsnp_link.evalCombLazy(txsnp_valid, [&]() {
            if (!preserve_srcid) {
                auto b = txsnp_bits;
                b.srcID = nodeID & 0x7FFu;
                return b.pack();
            }
            return txsnp_bits.pack();
        }, rn_pins.rx_snp_lcrdv, txState.q, txsnp_ready);
        txrsp_link.evalCombLazy(txrsp_valid, [&]() {
            if (!preserve_srcid) {
                auto b = txrsp_bits;
                b.srcID = nodeID & 0x7FFu;
                b.tgtID = rnID.q & 0x7FFu;
                return b.pack();
            }
            return txrsp_bits.pack();
        }, rn_pins.rx_rsp_lcrdv, txState.q, txrsp_ready);
        txdat_link.evalCombLazy(txdat_valid, [&]() {
            if (!preserve_srcid) {
                auto b = txdat_bits;
                b.srcID = nodeID & 0x7FFu;
                b.tgtID = rnID.q & 0x7FFu;
                return b.pack();
            }
            return txdat_bits.pack();
        }, rn_pins.rx_dat_lcrdv, txState.q, txdat_ready);

        rxreq_link.evalComb(rn_pins.tx_req_flitv, rn_pins.tx_req_flit, rxreq_ready, rxState.q, rxreq_valid, rxreq_bits);
        rxrsp_link.evalComb(rn_pins.tx_rsp_flitv, rn_pins.tx_rsp_flit, rxrsp_ready, rxState.q, rxrsp_valid, rxrsp_bits);
        rxdat_link.evalComb(rn_pins.tx_dat_flitv, rn_pins.tx_dat_flit, rxdat_ready, rxState.q, rxdat_valid, rxdat_bits);

        if (!preserve_rx_ids) {
            // RNLinkMonitor.sv:292 passes io_in_tx_req_bits_tgtID straight through (= 2); RNXbar sets srcID = entranceID (0)
            if (rxreq_valid) {
                rxreq_bits.srcID = entranceID & 0x7FFu;
            }
            if (rxrsp_valid) rxrsp_bits.srcID = entranceID & 0x7FFu;
            if (rxdat_valid) rxdat_bits.srcID = entranceID & 0x7FFu;
        }

        bool rxDeact = rxreq_link.reclaimLCredit() && rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        txState.d = decodeLinkState(!in_reset, rn_pins.rx_linkactiveack);
        rxState.d = decodeLinkState(rn_pins.tx_linkactivereq, rx_linkactivereq_d1.q || !rxDeact);
        rx_linkactivereq_d1.d = rn_pins.tx_linkactivereq;
        rx_linkactiveack_reg.d = rx_linkactivereq_d1.q || !rxDeact;
        syscoack_reg.d = rn_pins.syscoreq;
    }

    void posedge() {
        txState.posedge();
        rxState.posedge();
        rnID.posedge();
        rx_linkactivereq_d1.posedge();
        rx_linkactiveack_reg.posedge();
        syscoack_reg.posedge();
        txsnp_link.posedge();
        txrsp_link.posedge();
        txdat_link.posedge();
        rxreq_link.posedge();
        rxrsp_link.posedge();
        rxdat_link.posedge();
    }
};

template <bool Blocking = true>
class SNLinkMonitorT {
private:
    Reg<uint8_t> txState{chi::LinkState::STOP};
    Reg<uint8_t> rxState{chi::LinkState::STOP};
    Reg<bool> rx_linkactivereq_d1{false};
    Reg<bool> rx_linkactiveack_reg{false};

    Decoupled2LCreditLink<6> txreq_link;
    Decoupled2LCreditLink<14> txdat_link;
    LCredit2DecoupledLink<chi::ChiRspFull, 3, 15, Blocking> rxrsp_link;
    LCredit2DecoupledLink<chi::ChiDatFull, 14, 15, Blocking> rxdat_link;

    static uint8_t decodeLinkState(bool req, bool ack) noexcept {
        if (req && !ack) return chi::LinkState::ACTIVATE;
        if (req && ack)  return chi::LinkState::RUN;
        if (!req && ack) return chi::LinkState::DEACTIVATE;
        return chi::LinkState::STOP;
    }

public:
    void reset() {
        txState.reset();
        rxState.reset();
        rx_linkactivereq_d1.reset();
        rx_linkactiveack_reg.reset();
        txreq_link.reset();
        txdat_link.reset();
        rxrsp_link.reset();
        rxdat_link.reset();
    }

    [[nodiscard]] bool txreqReady() const noexcept { return txreq_link.inReady(txState.q); }
    [[nodiscard]] bool txdatReady() const noexcept { return txdat_link.inReady(txState.q); }

    void syncOutputs(bool in_reset, ChiPortPins& sn_pins) const noexcept {
        sn_pins.txsactive = true;
        sn_pins.tx_linkactivereq = !in_reset;
        bool rxDeact_w = rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        sn_pins.rx_linkactiveack = rx_linkactivereq_d1.q || !rxDeact_w;

        sn_pins.tx_req_flitpend = txreq_link.flitpend();
        sn_pins.tx_req_flitv = txreq_link.flitv();
        sn_pins.tx_req_flit = txreq_link.flit();

        sn_pins.tx_dat_flitpend = txdat_link.flitpend();
        sn_pins.tx_dat_flitv = txdat_link.flitv();
        sn_pins.tx_dat_flit = txdat_link.flit();

        sn_pins.rx_rsp_lcrdv = rxrsp_link.lcrdv();
        sn_pins.rx_dat_lcrdv = rxdat_link.lcrdv();
    }

    void evalComb(bool in_reset, uint16_t nodeID, ChiPortPins& sn_pins,
                  bool txreq_valid, const chi::ChiReqFull& txreq_bits, bool& txreq_ready,
                  bool txdat_valid, const chi::ChiDatFull& txdat_bits, bool& txdat_ready,
                  bool rxrsp_ready, bool& rxrsp_valid, chi::ChiRspFull& rxrsp_bits,
                  bool rxdat_ready, bool& rxdat_valid, chi::ChiDatFull& rxdat_bits,
                  bool preserve_srcid = false) {
        syncOutputs(in_reset, sn_pins);

        txreq_link.evalCombLazy(txreq_valid, [&]() {
            if (!preserve_srcid && (((txreq_bits.txnID >> 11) & 1u) == 0u)) {
                auto b = txreq_bits;
                b.srcID = nodeID & 0x7FFu;
                return b.pack();
            }
            return txreq_bits.pack();
        }, sn_pins.tx_req_lcrdv, txState.q, txreq_ready);
        txdat_link.evalCombLazy(txdat_valid, [&]() {
            if (!preserve_srcid && (((txdat_bits.txnID >> 11) & 1u) == 0u)) {
                auto b = txdat_bits;
                b.srcID = nodeID & 0x7FFu;
                return b.pack();
            }
            return txdat_bits.pack();
        }, sn_pins.tx_dat_lcrdv, txState.q, txdat_ready);

        rxrsp_link.evalComb(sn_pins.rx_rsp_flitv, sn_pins.rx_rsp_flit, rxrsp_ready, rxState.q, rxrsp_valid, rxrsp_bits);
        rxdat_link.evalComb(sn_pins.rx_dat_flitv, sn_pins.rx_dat_flit, rxdat_ready, rxState.q, rxdat_valid, rxdat_bits);

        bool rxDeact = rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        txState.d = decodeLinkState(!in_reset, sn_pins.tx_linkactiveack);
        rxState.d = decodeLinkState(sn_pins.rx_linkactivereq, rx_linkactivereq_d1.q || !rxDeact);
        rx_linkactivereq_d1.d = sn_pins.rx_linkactivereq;
        rx_linkactiveack_reg.d = rx_linkactivereq_d1.q || !rxDeact;
    }

    void posedge() {
        txState.posedge();
        rxState.posedge();
        rx_linkactivereq_d1.posedge();
        rx_linkactiveack_reg.posedge();
        txreq_link.posedge();
        txdat_link.posedge();
        rxrsp_link.posedge();
        rxdat_link.posedge();
    }
};

// 1:1 TransmitterLinkMonitor (openLLC/chi/LinkLayer.scala:195-232)
template <bool Blocking = true, size_t Credits = 15>
class TransmitterLinkMonitorT {
private:
    Reg<uint8_t> txState{chi::LinkState::STOP};
    Reg<uint8_t> rxState{chi::LinkState::STOP};
    Reg<bool> rx_linkactivereq_d1{false};
    Reg<bool> rx_linkactiveack_reg{false};

    Decoupled2LCreditLink<6> txreq_link;
    Decoupled2LCreditLink<3> txrsp_link;
    Decoupled2LCreditLink<14> txdat_link;
    LCredit2DecoupledLink<chi::ChiSnpFull, 4, Credits, Blocking> rxsnp_link;
    LCredit2DecoupledLink<chi::ChiRspFull, 3, Credits, Blocking> rxrsp_link;
    LCredit2DecoupledLink<chi::ChiDatFull, 14, Credits, Blocking> rxdat_link;

    static uint8_t decodeLinkState(bool req, bool ack) noexcept {
        if (req && !ack) return chi::LinkState::ACTIVATE;
        if (req && ack)  return chi::LinkState::RUN;
        if (!req && ack) return chi::LinkState::DEACTIVATE;
        return chi::LinkState::STOP;
    }

public:
    void reset() {
        txState.reset();
        rxState.reset();
        rx_linkactivereq_d1.reset();
        rx_linkactiveack_reg.reset();
        txreq_link.reset();
        txrsp_link.reset();
        txdat_link.reset();
        rxsnp_link.reset();
        rxrsp_link.reset();
        rxdat_link.reset();
    }

    [[nodiscard]] bool txreqReady() const noexcept { return txreq_link.inReady(txState.q); }
    [[nodiscard]] bool txrspReady() const noexcept { return txrsp_link.inReady(txState.q); }
    [[nodiscard]] bool txdatReady() const noexcept { return txdat_link.inReady(txState.q); }

    void syncOutputs(bool in_reset, ChiPortPins& out_pins) const noexcept {
        out_pins.txsactive = true;
        out_pins.syscoreq = true;
        out_pins.tx_linkactivereq = !in_reset;
        bool rxDeact_w = rxsnp_link.reclaimLCredit() && rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        out_pins.rx_linkactiveack = rx_linkactivereq_d1.q || !rxDeact_w;

        out_pins.tx_req_flitpend = txreq_link.flitpend();
        out_pins.tx_req_flitv = txreq_link.flitv();
        out_pins.tx_req_flit = txreq_link.flit();

        out_pins.tx_rsp_flitpend = txrsp_link.flitpend();
        out_pins.tx_rsp_flitv = txrsp_link.flitv();
        out_pins.tx_rsp_flit = txrsp_link.flit();

        out_pins.tx_dat_flitpend = txdat_link.flitpend();
        out_pins.tx_dat_flitv = txdat_link.flitv();
        out_pins.tx_dat_flit = txdat_link.flit();

        out_pins.rx_snp_lcrdv = rxsnp_link.lcrdv();
        out_pins.rx_rsp_lcrdv = rxrsp_link.lcrdv();
        out_pins.rx_dat_lcrdv = rxdat_link.lcrdv();
    }

    void evalComb(bool in_reset, ChiPortPins& out_pins,
                  bool txreq_valid, const chi::ChiReqFull& txreq_bits, bool& txreq_ready,
                  bool txrsp_valid, const chi::ChiRspFull& txrsp_bits, bool& txrsp_ready,
                  bool txdat_valid, const chi::ChiDatFull& txdat_bits, bool& txdat_ready,
                  bool rxsnp_ready, bool& rxsnp_valid, chi::ChiSnpFull& rxsnp_bits,
                  bool rxrsp_ready, bool& rxrsp_valid, chi::ChiRspFull& rxrsp_bits,
                  bool rxdat_ready, bool& rxdat_valid, chi::ChiDatFull& rxdat_bits) {
        syncOutputs(in_reset, out_pins);

        txreq_link.evalCombLazy(txreq_valid, [&]() { return txreq_bits.pack(); }, out_pins.tx_req_lcrdv, txState.q, txreq_ready);
        txrsp_link.evalCombLazy(txrsp_valid, [&]() { return txrsp_bits.pack(); }, out_pins.tx_rsp_lcrdv, txState.q, txrsp_ready);
        txdat_link.evalCombLazy(txdat_valid, [&]() { return txdat_bits.pack(); }, out_pins.tx_dat_lcrdv, txState.q, txdat_ready);

        rxsnp_link.evalComb(out_pins.rx_snp_flitv, out_pins.rx_snp_flit, rxsnp_ready, rxState.q, rxsnp_valid, rxsnp_bits);
        rxrsp_link.evalComb(out_pins.rx_rsp_flitv, out_pins.rx_rsp_flit, rxrsp_ready, rxState.q, rxrsp_valid, rxrsp_bits);
        rxdat_link.evalComb(out_pins.rx_dat_flitv, out_pins.rx_dat_flit, rxdat_ready, rxState.q, rxdat_valid, rxdat_bits);

        bool rxDeact = rxsnp_link.reclaimLCredit() && rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        txState.d = decodeLinkState(!in_reset, out_pins.tx_linkactiveack);
        rxState.d = decodeLinkState(out_pins.rx_linkactivereq, rx_linkactivereq_d1.q || !rxDeact);
        rx_linkactivereq_d1.d = out_pins.rx_linkactivereq;
        rx_linkactiveack_reg.d = rx_linkactivereq_d1.q || !rxDeact;
    }

    void posedge() {
        txState.posedge();
        rxState.posedge();
        rx_linkactivereq_d1.posedge();
        rx_linkactiveack_reg.posedge();
        txreq_link.posedge();
        txrsp_link.posedge();
        txdat_link.posedge();
        rxsnp_link.posedge();
        rxrsp_link.posedge();
        rxdat_link.posedge();
    }
};

using ReceiverLinkMonitor    = RNLinkMonitorT<true, 4>;
using TransmitterLinkMonitor = TransmitterLinkMonitorT<true, 15>;
using RNLinkMonitor          = RNLinkMonitorT<true, 15>;
using SNLinkMonitor          = SNLinkMonitorT<true>;
using RNLinkMonitorFast      = RNLinkMonitorT<false, 15>;
using SNLinkMonitorFast      = SNLinkMonitorT<false>;

// =============================================================================
// 1:1 OpenLLC Task & Submodule Data Structures (Common.scala + Slice.scala)
// =============================================================================
struct LLCTask {
    uint64_t tag = 0;
    uint16_t set = 0;
    uint8_t bank = 0;
    uint8_t off = 0;
    uint8_t size = 6;
    bool refillTask = false;
    uint16_t reqID = 0;
    uint16_t tgtID = 0;
    uint16_t srcID = 0;
    uint16_t homeNID = 0;
    uint16_t txnID = 0;
    uint16_t dbID = 0;
    uint8_t chiOpcode = 0;
    uint8_t resp = 0;
    uint8_t fwdState = 0;
    uint8_t pCrdType = 0;
    bool allowRetry = false;
    bool expCompAck = false;
    bool doNotGoToSD = false;
    bool retToSrc = false;
    bool replSnp = false;
    uint8_t snpVec = 0;
    uint8_t bufID = 0;
    chi::ChiMemAttr memAttr{};
    bool snpAttr = false;
    uint8_t order = 0;

    chi::ChiReqFull toCHIReq() const noexcept {
        chi::ChiReqFull r{};
        r.tgtID = tgtID;
        r.srcID = srcID;
        r.txnID = txnID;
        r.opcode = chiOpcode;
        r.size = size;
        r.addr = makeLLCAddress(tag, set, bank, off);
        r.allowRetry = allowRetry;
        r.order = order;
        r.pCrdType = pCrdType;
        r.memAttr = memAttr;
        r.snpAttr = snpAttr;
        r.expCompAck = expCompAck;
        return r;
    }

    chi::ChiRspFull toCHIRsp() const noexcept {
        chi::ChiRspFull r{};
        r.tgtID = tgtID;
        r.srcID = srcID;
        r.txnID = txnID;
        r.opcode = chiOpcode;
        r.resp = resp;
        r.fwdState = fwdState;
        r.dbID = dbID;
        r.pCrdType = pCrdType;
        return r;
    }

    chi::ChiSnpFull toCHISnp() const noexcept {
        chi::ChiSnpFull s{};
        s.srcID = srcID;
        s.txnID = txnID;
        s.opcode = chiOpcode;
        s.addr = makeLLCAddress(tag, set, bank, 0) >> 3;
        s.doNotGoToSD = doNotGoToSD;
        s.retToSrc = retToSrc;
        return s;
    }

    chi::ChiDatFull toCHIDat(uint8_t beat_idx, const LLCBlock512& data) const noexcept {
        chi::ChiDatFull d{};
        d.tgtID = tgtID;
        d.srcID = srcID;
        d.txnID = txnID;
        d.homeNID = homeNID;
        d.opcode = chiOpcode;
        d.resp = resp;
        d.dbID = dbID;
        d.dataID = (beat_idx == 0u) ? 0x0u : 0x2u;
        d.be = 0xFFFFFFFFu;
        d.data = data.beats[beat_idx & 1u];
        d.dataCheck = chi::computeOddParityCheck32(d.data);
        return d;
    }
};

// 1:1 TXDAT.scala (1-cycle registered buffer + 2-beat serializer)
class LLCTxDatModule {
private:
    Reg<uint8_t> beatValids{0};
    RegEnable<LLCTask> buf_task{};
    RegEnable<LLCBlock512> buf_data{};

public:
    void reset() {
        beatValids.reset();
        buf_task.reset();
        buf_data.reset();
    }

    [[nodiscard]] bool isActive() const noexcept { return beatValids.q != 0u; }

    [[nodiscard]] bool inReady(bool out_dat_ready) const noexcept {
        bool valid = (beatValids.q != 0u);
        bool last_beat = (beatValids.q == 0x2u);
        return !valid || (last_beat && out_dat_ready);
    }

    void evalComb(bool in_valid, const LLCTask& in_task, const LLCBlock512& in_data,
                  bool out_dat_ready, bool& in_ready,
                  bool& out_dat_valid, chi::ChiDatFull& out_dat_bits) {
        bool valid = (beatValids.q != 0u);
        uint8_t beat_id = ((beatValids.q & 0x1u) != 0u) ? 0u : 1u;
        bool last_beat = (beatValids.q == 0x2u);
        in_ready = !valid || (last_beat && out_dat_ready);

        out_dat_valid = valid;
        out_dat_bits = valid ? buf_task.q.toCHIDat(beat_id, buf_data.q) : chi::ChiDatFull{};

        bool task_fire = in_valid && in_ready;
        bool dat_fire = out_dat_valid && out_dat_ready;
        if (task_fire) {
            beatValids.d = 0x3u;
        } else if (dat_fire) {
            beatValids.d = static_cast<uint8_t>(beatValids.q & ~(1u << beat_id));
        } else {
            beatValids.d = beatValids.q;
        }
        buf_task.update(in_task, task_fire);
        buf_data.update(in_data, task_fire);
    }

    void posedge() {
        beatValids.posedge();
        buf_task.posedge();
        buf_data.posedge();
    }
};

// =============================================================================
// 1:1 OpenLLC Slice (Slice.scala + Directory.scala + MainPipe.scala + Units)
// =============================================================================
class OpenLLCSlice {
private:
    struct SelfDirResp {
        bool hit = false;
        uint64_t tag = 0;
        uint16_t set = 0;
        uint8_t way = 0;
        LLCSelfMeta meta{};
    };

    struct ClientDirResp {
        bool hit = false;
        uint64_t tag = 0;
        uint16_t set = 0;
        uint8_t way = 0;
        LLCClientMeta meta{};
    };

    struct DirReadPipe {
        bool valid = false;
        uint64_t self_tag = 0;
        uint16_t self_set = 0;
        uint64_t cli_tag = 0;
        uint16_t cli_set = 0;
        uint8_t opcode = 0;
        bool refill = false;
    };

    struct ReqBufEntry {
        bool valid = false;
        LLCTask task{};
    };

    struct RefillEntry {
        bool valid = false;
        bool s_refill = false;
        bool w_datRsp = false;
        bool w_snpRsp = false;
        bool isWrite = false;
        uint8_t beatValids = 0;
        LLCTask task{};
        SelfDirResp selfDir{};
        ClientDirResp cliDir{};
        LLCBlock512 data{};
    };

    struct MemEntry {
        bool valid = false;
        bool s_issueReq = false;
        bool s_issueDat = false;
        bool w_datRsp = false;
        bool w_dbid = false;
        bool w_comp = false;
        LLCTask task{};
        LLCBlock512 data{};
    };

    struct RespEntry {
        bool valid = false;
        bool s_comp = false;
        bool s_urgentRead = true;
        bool w_datRsp = false;
        bool w_snpRsp = true;
        bool w_compack = true;
        bool w_comp = true;
        bool is_miss = false;
        uint8_t beatValids = 0;
        LLCTask task{};
        LLCBlock512 data{};
    };

    struct SnpEntry {
        bool valid = false;
        bool ready = false;
        uint16_t waitID = 0;
        LLCTask task{};
    };

    // RXREQ id_pool (9-bit: 0..511)
    Reg<uint16_t> id_pool{0};

    // Directory arrays & reset sweep
    std::vector<std::array<LLCSelfMeta, Ways>> selfMetaArr;
    std::vector<std::array<uint64_t, Ways>> selfTagArr;
    std::vector<uint16_t> selfPlruArr;

    std::vector<std::array<LLCClientMeta, ClientWays>> cliMetaArr;
    std::vector<std::array<uint64_t, ClientWays>> cliTagArr;
    Reg<uint16_t> cli_lfsr{0x0001u};

    Reg<bool> selfResetFinish{false};
    Reg<uint16_t> selfResetIdx{static_cast<uint16_t>(Sets - 1)};
    Reg<bool> cliResetFinish{false};
    Reg<uint16_t> cliResetIdx{static_cast<uint16_t>(ClientSets - 1)};

    // Directory S2 & S3 pipeline registers
    Reg<DirReadPipe> dir_s2{};
    Reg<DirReadPipe> dir_s3{};
    RegEnable<std::array<LLCSelfMeta, Ways>> selfMeta_s3{};
    RegEnable<std::array<uint64_t, Ways>> selfTag_s3{};
    RegEnable<uint16_t> selfRepl_s3{0};
    RegEnable<std::array<LLCClientMeta, ClientWays>> cliMeta_s3{};
    RegEnable<std::array<uint64_t, ClientWays>> cliTag_s3{};

    // Pending posedge directory & data writes
    bool p_self_mwen = false, p_self_twen = false, p_self_rwen = false;
    uint16_t p_self_mset = 0, p_self_tset = 0, p_self_rset = 0;
    uint16_t p_self_mwaymask = 0;
    uint8_t p_self_tway = 0;
    LLCSelfMeta p_self_wmeta{};
    uint64_t p_self_wtag = 0;
    uint16_t p_self_wrepl = 0;

    bool p_cli_mwen = false, p_cli_twen = false;
    uint16_t p_cli_mset = 0, p_cli_tset = 0;
    uint16_t p_cli_mwaymask = 0;
    uint8_t p_cli_tway = 0;
    LLCClientMeta p_cli_wmeta{};
    uint64_t p_cli_wtag = 0;

    // DataStorage (4096 * 16 blocks + writeBuffer + 2-stage read pipeline)
    std::vector<LLCBlock512> dsBlocks;
    Reg<uint32_t> ds_wb_idx{0};
    Reg<LLCBlock512> ds_wb_data{};
    Reg<bool> ds_ren_d1{false};
    Reg<bool> ds_read_wb_d1{false};
    RegEnable<LLCBlock512> ds_wb_rdata_d1{};
    Reg<LLCBlock512> ds_sram_rdata_d1{};
    RegEnable<LLCBlock512> ds_rdata_s2{};
    bool p_ds_sram_wen = false;
    uint32_t p_ds_sram_widx = 0;
    LLCBlock512 p_ds_sram_wdata{};

    // RequestBuffer (8 entries + FastArbiter)
    std::array<Reg<ReqBufEntry>, ReqBufDepth> req_buf{};
    FastArbiterN<ReqBufDepth> req_buf_arb;

    // RequestArb & MainPipe s2..s6 registers
    Reg<bool> task_s2_v{false};
    RegEnable<LLCTask> task_s2_b{};
    Reg<bool> task_s3_v{false};
    RegEnable<LLCTask> task_s3_b{};
    Reg<bool> task_s4_v{false};
    RegEnable<LLCTask> task_s4_b{};
    RegEnable<SelfDirResp> selfDirResp_s4{};
    RegEnable<ClientDirResp> cliDirResp_s4{};
    Reg<bool> task_s5_v{false};
    RegEnable<LLCTask> task_s5_b{};
    Reg<bool> cleanSelfDirty_s5{false};
    Reg<bool> task_s6_v{false};
    RegEnable<LLCTask> task_s6_b{};
    Reg<bool> cleanSelfDirty_s6{false};

    // RefillBuf read pipeline (s2 -> ridReg s3 -> refillBufResp_s4)
    Reg<bool> refill_rd_s2_d1{false};
    RegEnable<uint8_t> refill_rid_s3{0};
    RegEnable<LLCBlock512> refillBufResp_s4{};

    // Units & Arbiters
    std::array<Reg<RefillEntry>, MshrsAll> refill_buf{};
    FastArbiterN<MshrsAll> refill_arb;

    std::array<Reg<MemEntry>, MshrsAll> mem_buf{};
    FastArbiterN<MshrsAll> mem_txreq_arb;
    FastArbiterN<MshrsAll> mem_txdat_arb;
    Reg<bool> mem_bypass_v{false};
    Reg<uint16_t> mem_bypass_txn{0};
    Reg<LLCBlock512> mem_bypass_data{};

    std::array<Reg<RespEntry>, MshrsAll> resp_buf{};
    FastArbiterN<MshrsAll> resp_txrsp_arb;
    FastArbiterN<MshrsAll> resp_txdat_arb;

    std::array<Reg<SnpEntry>, MshrsAll> snp_buf{};
    FastArbiterN<MshrsAll> snp_arb;

    LLCTxDatModule txdatUp;
    LLCTxDatModule txdatDown;

    bool active_q_ = true;
    bool eval_dirty_ = false;
    bool idle_skipped_comb_ = false;
    bool outputs_clean_ = false;

    [[nodiscard]] bool computeActiveQ() const noexcept {
        if (!selfResetFinish.q || !cliResetFinish.q) return true;
        if (dir_s2.q.valid || dir_s3.q.valid) return true;
        if (task_s2_v.q || task_s3_v.q || task_s4_v.q || task_s5_v.q || task_s6_v.q) return true;
        if (cleanSelfDirty_s5.q || cleanSelfDirty_s6.q) return true;
        if (ds_ren_d1.q || ds_read_wb_d1.q || refill_rd_s2_d1.q || mem_bypass_v.q) return true;
        if (p_self_mwen || p_self_twen || p_self_rwen || p_cli_mwen || p_cli_twen || p_ds_sram_wen) return true;
        if (txdatUp.isActive() || txdatDown.isActive()) return true;
        for (const auto& e : req_buf) {
            if (e.q.valid) return true;
        }
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (refill_buf[i].q.valid || mem_buf[i].q.valid ||
                resp_buf[i].q.valid || snp_buf[i].q.valid) {
                return true;
            }
        }
        return false;
    }

    // SubDirectory_1.sv 16-way PLRU exact helpers
    static uint8_t getPlruWay16(uint16_t s) noexcept {
        bool b3 = ((s >> 14) & 1u) != 0u;
        if (b3) {
            bool b2 = ((s >> 13) & 1u) != 0u;
            if (b2) {
                bool b1 = ((s >> 12) & 1u) != 0u;
                bool b0 = b1 ? (((s >> 11) & 1u) != 0u) : (((s >> 10) & 1u) != 0u);
                return static_cast<uint8_t>(12u | (b1 ? 2u : 0u) | (b0 ? 1u : 0u));
            } else {
                bool b1 = ((s >> 9) & 1u) != 0u;
                bool b0 = b1 ? (((s >> 8) & 1u) != 0u) : (((s >> 7) & 1u) != 0u);
                return static_cast<uint8_t>(8u | (b1 ? 2u : 0u) | (b0 ? 1u : 0u));
            }
        } else {
            bool b2 = ((s >> 6) & 1u) != 0u;
            if (b2) {
                bool b1 = ((s >> 5) & 1u) != 0u;
                bool b0 = b1 ? (((s >> 4) & 1u) != 0u) : (((s >> 3) & 1u) != 0u);
                return static_cast<uint8_t>(4u | (b1 ? 2u : 0u) | (b0 ? 1u : 0u));
            } else {
                bool b1 = ((s >> 2) & 1u) != 0u;
                bool b0 = b1 ? (((s >> 1) & 1u) != 0u) : ((s & 1u) != 0u);
                return static_cast<uint8_t>((b1 ? 2u : 0u) | (b0 ? 1u : 0u));
            }
        }
    }

    static uint16_t nextPlruState16(uint16_t s, uint8_t w) noexcept {
        auto setBit = [](uint16_t v, int bit, bool val) -> uint16_t {
            return val ? static_cast<uint16_t>(v | (1u << bit))
                       : static_cast<uint16_t>(v & ~(1u << bit));
        };
        bool w3 = ((w >> 3) & 1u) != 0u;
        bool w2 = ((w >> 2) & 1u) != 0u;
        bool w1 = ((w >> 1) & 1u) != 0u;
        bool w0 = (w & 1u) != 0u;
        s = setBit(s, 14, !w3);
        if (w3) {
            s = setBit(s, 13, !w2);
            if (w2) {
                s = setBit(s, 12, !w1);
                s = setBit(s, w1 ? 11 : 10, !w0);
            } else {
                s = setBit(s, 9, !w1);
                s = setBit(s, w1 ? 8 : 7, !w0);
            }
        } else {
            s = setBit(s, 6, !w2);
            if (w2) {
                s = setBit(s, 5, !w1);
                s = setBit(s, w1 ? 4 : 3, !w0);
            } else {
                s = setBit(s, 2, !w1);
                s = setBit(s, w1 ? 1 : 0, !w0);
            }
        }
        return s & 0x7FFFu;
    }

    // SubDirectory.sv 10-way LFSR way mapping
    static uint8_t getClientRandomWay10(uint16_t lfsr) noexcept {
        uint8_t r = static_cast<uint8_t>(lfsr & 0x7Fu);
        if (r < 0x0Cu) return 0u;
        if (r < 0x19u) return 1u;
        if (r < 0x26u) return 2u;
        if (r < 0x33u) return 3u;
        if (((r >> 6) & 1u) == 0u) return 4u;
        if (r < 0x4Cu) return 5u;
        if (r < 0x59u) return 6u;
        if (r < 0x66u) return 7u;
        return (r > 0x72u) ? 9u : 8u;
    }

public:
    OpenLLCSlice()
        : selfMetaArr(Sets),
          selfTagArr(Sets),
          selfPlruArr(Sets, 0),
          cliMetaArr(ClientSets),
          cliTagArr(ClientSets),
          dsBlocks(Sets * Ways) {}

    void reset() {
        for (auto& r : selfMetaArr) r.fill(LLCSelfMeta{});
        for (auto& r : selfTagArr) r.fill(0);
        std::fill(selfPlruArr.begin(), selfPlruArr.end(), 0);
        for (auto& r : cliMetaArr) r.fill(LLCClientMeta{});
        for (auto& r : cliTagArr) r.fill(0);
        cli_lfsr.reset();

        id_pool.reset();
        selfResetFinish.reset();
        selfResetIdx.reset();
        cliResetFinish.reset();
        cliResetIdx.reset();

        dir_s2.reset();
        dir_s3.reset();
        selfMeta_s3.reset();
        selfTag_s3.reset();
        selfRepl_s3.reset();
        cliMeta_s3.reset();
        cliTag_s3.reset();

        ds_wb_idx.reset();
        ds_wb_data.reset();
        ds_ren_d1.reset();
        ds_read_wb_d1.reset();
        ds_wb_rdata_d1.reset();
        ds_sram_rdata_d1.reset();
        ds_rdata_s2.reset();

        for (auto& e : req_buf) e.reset();
        req_buf_arb.reset();

        task_s2_v.reset(); task_s2_b.reset();
        task_s3_v.reset(); task_s3_b.reset();
        task_s4_v.reset(); task_s4_b.reset();
        selfDirResp_s4.reset(); cliDirResp_s4.reset();
        task_s5_v.reset(); task_s5_b.reset(); cleanSelfDirty_s5.reset();
        task_s6_v.reset(); task_s6_b.reset(); cleanSelfDirty_s6.reset();

        refill_rd_s2_d1.reset();
        refill_rid_s3.reset();
        refillBufResp_s4.reset();

        for (auto& e : refill_buf) e.reset();
        refill_arb.reset();

        for (auto& e : mem_buf) e.reset();
        mem_txreq_arb.reset();
        mem_txdat_arb.reset();
        mem_bypass_v.reset();
        mem_bypass_txn.reset();
        mem_bypass_data.reset();

        for (auto& e : resp_buf) e.reset();
        resp_txrsp_arb.reset();
        resp_txdat_arb.reset();

        for (auto& e : snp_buf) e.reset();
        snp_arb.reset();

        txdatUp.reset();
        txdatDown.reset();

        p_self_mwen = p_self_twen = p_self_rwen = false;
        p_cli_mwen = p_cli_twen = false;
        p_ds_sram_wen = false;

        active_q_ = true;
        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;
    }

    [[nodiscard]] bool isResetDone() const noexcept { return selfResetFinish.q && cliResetFinish.q; }
    [[nodiscard]] uint16_t getResetIdx() const noexcept { return selfResetIdx.q; }
    [[nodiscard]] uint8_t getSnpMask() const noexcept { return 1u; }
    [[nodiscard]] bool hasL3Miss() const noexcept {
        if (!active_q_) return false;
        for (const auto& r : resp_buf) {
            if (r.q.valid && r.q.is_miss) return true;
        }
        return false;
    }

    void evalComb(uint8_t slice_id,
                  bool rn_txreq_valid, const chi::ChiReqFull& rn_txreq_bits, bool& rn_txreq_ready,
                  bool rn_txrsp_valid, const chi::ChiRspFull& rn_txrsp_bits, bool& rn_txrsp_ready,
                  bool rn_txdat_valid, const chi::ChiDatFull& rn_txdat_bits, bool& rn_txdat_ready,
                  bool rn_rxrsp_ready, bool& rn_rxrsp_valid, chi::ChiRspFull& rn_rxrsp_bits,
                  bool rn_rxdat_ready, bool& rn_rxdat_valid, chi::ChiDatFull& rn_rxdat_bits,
                  bool rn_rxsnp_ready, bool& rn_rxsnp_valid, chi::ChiSnpFull& rn_rxsnp_bits,
                  bool sn_txreq_ready, bool& sn_txreq_valid, chi::ChiReqFull& sn_txreq_bits,
                  bool sn_txdat_ready, bool& sn_txdat_valid, chi::ChiDatFull& sn_txdat_bits,
                  bool sn_rxrsp_valid, const chi::ChiRspFull& sn_rxrsp_bits, bool& sn_rxrsp_ready,
                  bool sn_rxdat_valid, const chi::ChiDatFull& sn_rxdat_bits, bool& sn_rxdat_ready) {
        const bool has_inputs = rn_txreq_valid || rn_txrsp_valid || rn_txdat_valid ||
                                sn_rxrsp_valid || sn_rxdat_valid;
        if (!active_q_ && !eval_dirty_ && !has_inputs) {
            rn_txreq_ready = true;
            rn_txrsp_ready = true;
            rn_txdat_ready = true;
            sn_rxrsp_ready = true;
            sn_rxdat_ready = true;

            rn_rxrsp_valid = false;
            rn_rxdat_valid = false;
            rn_rxsnp_valid = false;
            sn_txreq_valid = false;
            sn_txdat_valid = false;

            if (!outputs_clean_) {
                rn_rxrsp_bits = chi::ChiRspFull{};
                rn_rxdat_bits = chi::ChiDatFull{};
                rn_rxsnp_bits = chi::ChiSnpFull{};
                sn_txreq_bits = chi::ChiReqFull{};
                sn_txdat_bits = chi::ChiDatFull{};
                outputs_clean_ = true;
            }

            // Step 16-bit MaxPeriodFibonacciLFSR_2 unconditionally every cycle
            uint16_t lv = cli_lfsr.q;
            uint16_t fb = ((lv >> 10) ^ (lv >> 12) ^ (lv >> 13) ^ (lv >> 15)) & 1u;
            cli_lfsr.d = static_cast<uint16_t>((lv << 1) | fb);

            p_self_mwen = p_self_twen = p_self_rwen = false;
            p_cli_mwen = p_cli_twen = false;
            p_ds_sram_wen = false;

            idle_skipped_comb_ = true;
            return;
        }
        eval_dirty_ = true;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;

        rn_txrsp_ready = true;
        rn_txdat_ready = true;
        sn_rxrsp_ready = true;
        sn_rxdat_ready = true;

        p_self_mwen = p_self_twen = p_self_rwen = false;
        p_cli_mwen = p_cli_twen = false;
        p_ds_sram_wen = false;

        // Reset sweeps (SubDirectory_1: 4096 sets; SubDirectory: 2048 sets)
        selfResetFinish.d = selfResetFinish.q || (selfResetIdx.q == 0u);
        selfResetIdx.d = selfResetFinish.q ? selfResetIdx.q : static_cast<uint16_t>(selfResetIdx.q - 1u);
        cliResetFinish.d = cliResetFinish.q || (cliResetIdx.q == 0u);
        cliResetIdx.d = cliResetFinish.q ? cliResetIdx.q : static_cast<uint16_t>(cliResetIdx.q - 1u);

        // Step 16-bit MaxPeriodFibonacciLFSR_2 (state_0 <= s10 ^ s12 ^ s13 ^ s15)
        uint16_t lv = cli_lfsr.q;
        uint16_t fb = ((lv >> 10) ^ (lv >> 12) ^ (lv >> 13) ^ (lv >> 15)) & 1u;
        cli_lfsr.d = static_cast<uint16_t>((lv << 1) | fb);

        if (!selfResetFinish.q) {
            p_self_mwen = true;
            p_self_mset = selfResetIdx.q;
            p_self_mwaymask = 0xFFFFu;
            p_self_wmeta = LLCSelfMeta{false, false};
            p_self_rwen = true;
            p_self_rset = selfResetIdx.q;
            p_self_wrepl = 0;
        }
        if (!cliResetFinish.q) {
            p_cli_mwen = true;
            p_cli_mset = cliResetIdx.q;
            p_cli_mwaymask = 0x03FFu;
            p_cli_wmeta = LLCClientMeta{false};
        }

        // Copy unit state arrays for next-state updates
        std::array<ReqBufEntry, ReqBufDepth> next_req_buf{};
        for (size_t i = 0; i < ReqBufDepth; ++i) next_req_buf[i] = req_buf[i].q;
        std::array<RefillEntry, MshrsAll> next_refill{};
        for (size_t i = 0; i < MshrsAll; ++i) next_refill[i] = refill_buf[i].q;
        std::array<MemEntry, MshrsAll> next_mem{};
        for (size_t i = 0; i < MshrsAll; ++i) next_mem[i] = mem_buf[i].q;
        std::array<RespEntry, MshrsAll> next_resp{};
        for (size_t i = 0; i < MshrsAll; ++i) next_resp[i] = resp_buf[i].q;
        std::array<SnpEntry, MshrsAll> next_snp{};
        for (size_t i = 0; i < MshrsAll; ++i) next_snp[i] = snp_buf[i].q;

        // =====================================================================
        // Stage 3: Directory Lookup Result & Tag/Meta Writeback (MainPipe S3)
        // =====================================================================
        SelfDirResp s3_self_resp{};
        ClientDirResp s3_cli_resp{};
        if (dir_s3.q.valid) {
            uint16_t hit_mask = 0;
            uint8_t hit_way = 0;
            bool has_inv = false;
            uint8_t inv_way = 0;
            for (size_t w = 0; w < Ways; ++w) {
                if (selfMeta_s3.q[w].valid && selfTag_s3.q[w] == dir_s3.q.self_tag) {
                    hit_mask |= static_cast<uint16_t>(1u << w);
                    hit_way = static_cast<uint8_t>(w);
                }
                if (!has_inv && !selfMeta_s3.q[w].valid) {
                    has_inv = true;
                    inv_way = static_cast<uint8_t>(w);
                }
            }
            uint8_t repl_way = getPlruWay16(selfRepl_s3.q);
            uint8_t chosen_way = (hit_mask != 0u) ? hit_way : (has_inv ? inv_way : repl_way);
            s3_self_resp.hit = (hit_mask != 0u);
            s3_self_resp.way = chosen_way;
            s3_self_resp.meta = selfMeta_s3.q[chosen_way];
            s3_self_resp.tag = selfTag_s3.q[chosen_way];
            s3_self_resp.set = dir_s3.q.self_set;

            bool upd_hit = s3_self_resp.hit &&
                           (dir_s3.q.opcode == chi::ReqOp::ReadUnique ||
                            dir_s3.q.opcode == chi::ReqOp::ReadNotSharedDirty);
            bool upd_refill = dir_s3.q.refill;
            if (selfResetFinish.q && (upd_hit || upd_refill)) {
                p_self_rwen = true;
                p_self_rset = dir_s3.q.self_set;
                p_self_wrepl = nextPlruState16(selfRepl_s3.q, chosen_way);
            }

            // Client directory hit/way
            uint16_t chit_mask = 0;
            uint8_t chit_way = 0;
            bool chas_inv = false;
            uint8_t cinv_way = 0;
            for (size_t w = 0; w < ClientWays; ++w) {
                if (cliMeta_s3.q[w].valid && cliTag_s3.q[w] == dir_s3.q.cli_tag) {
                    chit_mask |= static_cast<uint16_t>(1u << w);
                    chit_way = static_cast<uint8_t>(w);
                }
                if (!chas_inv && !cliMeta_s3.q[w].valid) {
                    chas_inv = true;
                    cinv_way = static_cast<uint8_t>(w);
                }
            }
            uint8_t crepl_way = getClientRandomWay10(cli_lfsr.q);
            uint8_t cchosen = (chit_mask != 0u) ? chit_way : (chas_inv ? cinv_way : crepl_way);
            s3_cli_resp.hit = (chit_mask != 0u);
            s3_cli_resp.way = cchosen;
            s3_cli_resp.meta = cliMeta_s3.q[cchosen];
            s3_cli_resp.tag = cliTag_s3.q[cchosen];
            s3_cli_resp.set = dir_s3.q.cli_set;
        }

        if (task_s3_v.q) {
            const auto& req_s3 = task_s3_b.q;
            bool refill_s3 = req_s3.refillTask;
            uint8_t op = req_s3.chiOpcode;
            bool rnsd = !refill_s3 && (op == chi::ReqOp::ReadNotSharedDirty);
            bool ru   = !refill_s3 && (op == chi::ReqOp::ReadUnique);
            bool mu   = !refill_s3 && (op == chi::ReqOp::MakeUnique);
            bool wbf  = !refill_s3 && (op == chi::ReqOp::WriteBackFull);
            bool ev   = !refill_s3 && (op == chi::ReqOp::Evict);
            bool mi   = !refill_s3 && (op == chi::ReqOp::MakeInvalid);
            bool ci   = !refill_s3 && (op == chi::ReqOp::CleanInvalid);
            bool cs   = !refill_s3 && (op == chi::ReqOp::CleanShared);
            bool weoe = !refill_s3 && (op == chi::ReqOp::WriteEvictOrEvict);

            bool excl_s3 = ru || rnsd || mu;
            bool rel_s3  = wbf || ev || weoe;
            bool inv_s3  = mi || ci;
            bool cln_s3  = ci || cs;

            bool orig_rn_hit = s3_cli_resp.hit && s3_cli_resp.meta.valid;
            uint64_t ctag = 0; uint16_t cset = 0;
            parseClientLineAddr(req_s3.tag, req_s3.set, ctag, cset);

            if (excl_s3 && !s3_cli_resp.hit) {
                p_cli_twen = true;
                p_cli_tset = cset;
                p_cli_tway = s3_cli_resp.way;
                p_cli_wtag = ctag;
            }
            if ((excl_s3 && !orig_rn_hit) || (rel_s3 && orig_rn_hit)) {
                p_cli_mwen = true;
                p_cli_mset = cset;
                p_cli_mwaymask = static_cast<uint16_t>(1u << s3_cli_resp.way);
                p_cli_wmeta = LLCClientMeta{!(rel_s3 || inv_s3)};
            }

            LLCSelfMeta new_smeta = s3_self_resp.meta;
            bool pass_dirty = ((req_s3.resp >> 2) & 1u) != 0u;
            if (refill_s3) {
                new_smeta.valid = true;
                new_smeta.dirty = pass_dirty || (s3_self_resp.hit && s3_self_resp.meta.dirty);
            }
            if (excl_s3 || inv_s3) new_smeta.valid = false;
            if (cln_s3) new_smeta.dirty = false;

            if (refill_s3 && !s3_self_resp.hit) {
                p_self_twen = true;
                p_self_tset = req_s3.set;
                p_self_tway = s3_self_resp.way;
                p_self_wtag = req_s3.tag;
            }
            if (((excl_s3 || inv_s3) && s3_self_resp.hit) ||
                (cln_s3 && s3_self_resp.hit && s3_self_resp.meta.dirty) ||
                refill_s3) {
                p_self_mwen = true;
                p_self_mset = req_s3.set;
                p_self_mwaymask = static_cast<uint16_t>(1u << s3_self_resp.way);
                p_self_wmeta = new_smeta;
            }
        }

        // =====================================================================
        // Stage 4, 5, 6: MainPipe Actions & DataStorage Read/Write
        // =====================================================================
        bool s4_snp_v = false;
        LLCTask s4_snp_task{};
        bool s4_refill_v = false;
        RefillEntry s4_refill_e{};
        bool s4_comp_v = false;
        RespEntry s4_comp_e{};
        bool s4_mem_v = false;
        MemEntry s4_mem_e{};
        bool ds_ren_s4 = false;
        uint32_t ds_ridx_s4 = 0;
        bool ds_wen_s4 = false;
        uint32_t ds_widx_s4 = 0;
        LLCBlock512 ds_wdata_s4{};
        bool req_drop_s4 = true;
        bool dataUnready_s4 = false;
        bool cleanSelfDirty_s4 = false;
        LLCTask s5_next_task{};

        if (task_s4_v.q) {
            const auto& req_s4 = task_s4_b.q;
            const auto& sdir = selfDirResp_s4.q;
            const auto& cdir = cliDirResp_s4.q;
            bool refill_s4 = req_s4.refillTask;
            uint8_t op = req_s4.chiOpcode;

            bool rnsd = !refill_s4 && (op == chi::ReqOp::ReadNotSharedDirty);
            bool ru   = !refill_s4 && (op == chi::ReqOp::ReadUnique);
            bool mu   = !refill_s4 && (op == chi::ReqOp::MakeUnique);
            bool wbf  = !refill_s4 && (op == chi::ReqOp::WriteBackFull);
            bool ev   = !refill_s4 && (op == chi::ReqOp::Evict);
            bool mi   = !refill_s4 && (op == chi::ReqOp::MakeInvalid);
            bool ci   = !refill_s4 && (op == chi::ReqOp::CleanInvalid);
            bool cs   = !refill_s4 && (op == chi::ReqOp::CleanShared);
            bool wcf  = !refill_s4 && (op == chi::ReqOp::WriteCleanFull);
            bool weoe = !refill_s4 && (op == chi::ReqOp::WriteEvictOrEvict);

            bool excl_s4 = ru || rnsd || mu;
            bool rel_s4  = wbf || ev || weoe;
            bool inv_s4  = mi || ci;
            bool cln_s4  = ci || cs;

            bool self_hit = sdir.hit;
            bool self_dirty = sdir.meta.dirty;
            bool replace_snp = !cdir.hit && cdir.meta.valid && (rnsd || ru || mu);

            uint64_t snp_addr = replace_snp
                ? makeClientAddress(cdir.tag, cdir.set, req_s4.bank, req_s4.off)
                : makeLLCAddress(req_s4.tag, req_s4.set, req_s4.bank, req_s4.off);
            uint64_t snp_tag = 0; uint16_t snp_set = 0; uint8_t snp_bank = 0;
            parseLLCAddress(snp_addr, snp_tag, snp_set, snp_bank);

            if (replace_snp) {
                s4_snp_v = true;
                s4_snp_task = LLCTask{};
                s4_snp_task.tag = snp_tag;
                s4_snp_task.set = snp_set;
                s4_snp_task.bank = snp_bank;
                s4_snp_task.replSnp = true;
                s4_snp_task.txnID = req_s4.reqID;
                s4_snp_task.doNotGoToSD = true;
                s4_snp_task.snpVec = 1u;
                s4_snp_task.chiOpcode = chi::SnpOp::SnpUnique;
                s4_snp_task.retToSrc = true;
            }

            if (((wbf || weoe) && !self_hit) || replace_snp) {
                s4_refill_v = true;
                s4_refill_e.valid = true;
                s4_refill_e.s_refill = false;
                s4_refill_e.w_datRsp = false;
                s4_refill_e.w_snpRsp = !replace_snp;
                s4_refill_e.isWrite = (wbf || weoe);
                s4_refill_e.task = req_s4;
                s4_refill_e.task.tag = snp_tag;
                s4_refill_e.task.set = snp_set;
                s4_refill_e.task.refillTask = true;
                s4_refill_e.task.snpVec = replace_snp ? 1u : 0u;
                s4_refill_e.task.replSnp = replace_snp;
                s4_refill_e.selfDir = sdir;
                s4_refill_e.cliDir = cdir;
            }

            LLCTask comp_t = req_s4;
            comp_t.snpVec = 0u;
            comp_t.replSnp = replace_snp;
            comp_t.tgtID = req_s4.srcID;
            comp_t.homeNID = req_s4.tgtID;
            comp_t.dbID = req_s4.reqID;
            bool respUC = mu || (excl_s4 && (!self_dirty || !self_hit));
            bool respUD = (rnsd || ru) && self_hit && self_dirty;
            comp_t.resp = respUC ? chi::CohState::UC : (respUD ? chi::CohState::UD_PD : chi::CohState::I);

            if (rel_s4 || inv_s4 || cln_s4 || mu || wcf || ((rnsd || ru) && !self_hit)) {
                s4_comp_v = true;
                s4_comp_e.valid = true;
                s4_comp_e.s_comp = false;
                s4_comp_e.s_urgentRead = true;
                s4_comp_e.w_datRsp = !(rnsd || ru);
                s4_comp_e.w_snpRsp = true;
                s4_comp_e.w_compack = !(ru || rnsd || mu || (weoe && self_hit));
                s4_comp_e.w_comp = !(cln_s4 && self_hit && self_dirty);
                s4_comp_e.is_miss = !self_hit;
                s4_comp_e.task = comp_t;
            }

            LLCTask mem_t = req_s4;
            mem_t.tag = refill_s4 ? sdir.tag : req_s4.tag;
            mem_t.set = refill_s4 ? sdir.set : req_s4.set;
            mem_t.txnID = req_s4.reqID;
            mem_t.homeNID = req_s4.tgtID;
            mem_t.chiOpcode = (refill_s4 || cln_s4 || wcf) ? chi::ReqOp::WriteNoSnpFull : chi::ReqOp::ReadNoSnp;
            mem_t.size = 6u;
            mem_t.allowRetry = true;
            mem_t.order = 0u;
            mem_t.memAttr = chi::ChiMemAttr{};
            mem_t.snpAttr = false;
            mem_t.expCompAck = false;

            bool memRead_s4 = (rnsd || ru) && !self_hit;
            bool memWrite_s4 = wcf;
            if (memRead_s4 || memWrite_s4) {
                s4_mem_v = true;
                s4_mem_e.valid = true;
                s4_mem_e.s_issueReq = false;
                s4_mem_e.s_issueDat = !memWrite_s4;
                s4_mem_e.w_datRsp = !memWrite_s4;
                s4_mem_e.w_dbid = !memWrite_s4;
                s4_mem_e.w_comp = !memWrite_s4;
                s4_mem_e.task = mem_t;
            }

            dataUnready_s4 = (rnsd || ru) && self_hit;
            cleanSelfDirty_s4 = (refill_s4 && !self_hit && sdir.meta.valid && self_dirty) ||
                                (cln_s4 && self_hit && self_dirty);

            if (dataUnready_s4 || cleanSelfDirty_s4) {
                ds_ren_s4 = true;
                ds_ridx_s4 = (static_cast<uint32_t>(sdir.way) << 12) | sdir.set;
            }
            if (refill_s4) {
                ds_wen_s4 = true;
                ds_widx_s4 = (static_cast<uint32_t>(sdir.way) << 12) | sdir.set;
                ds_wdata_s4 = refillBufResp_s4.q;
            }

            req_drop_s4 = !(dataUnready_s4 || cleanSelfDirty_s4);
            s5_next_task = dataUnready_s4 ? comp_t : mem_t;
        }

        // DataStorage 2-cycle read & writeBuffer logic (DataStorage.scala)
        bool ds_read_hit = ds_ren_s4 && (ds_ridx_s4 == ds_wb_idx.q);
        ds_ren_d1.d = ds_ren_s4;
        ds_read_wb_d1.d = ds_read_hit;
        ds_wb_rdata_d1.update(ds_wb_data.q, ds_read_hit);
        if (ds_ren_s4 && !ds_read_hit) {
            ds_sram_rdata_d1.d = dsBlocks[ds_ridx_s4 % dsBlocks.size()];
        } else {
            ds_sram_rdata_d1.d = ds_sram_rdata_d1.q;
        }
        LLCBlock512 ds_rdata_s1 = ds_read_wb_d1.q ? ds_wb_rdata_d1.q : ds_sram_rdata_d1.q;
        ds_rdata_s2.update(ds_rdata_s1, ds_ren_d1.q);

        if (ds_wen_s4) {
            if (ds_widx_s4 != ds_wb_idx.q) {
                p_ds_sram_wen = true;
                p_ds_sram_widx = ds_wb_idx.q;
                p_ds_sram_wdata = ds_wb_data.q;
            }
            ds_wb_idx.d = ds_widx_s4;
            ds_wb_data.d = ds_wdata_s4;
        } else {
            ds_wb_idx.d = ds_wb_idx.q;
            ds_wb_data.d = ds_wb_data.q;
        }

        // Stage 6 outputs (comp_s6 & mem_s6)
        bool s6_comp_v = task_s6_v.q && !cleanSelfDirty_s6.q;
        RespEntry s6_comp_e{};
        if (s6_comp_v) {
            s6_comp_e.valid = true;
            s6_comp_e.s_comp = false;
            s6_comp_e.s_urgentRead = true;
            s6_comp_e.w_datRsp = true;
            s6_comp_e.w_snpRsp = (task_s6_b.q.snpVec == 0u);
            s6_comp_e.w_compack = false;
            s6_comp_e.w_comp = true;
            s6_comp_e.is_miss = false;
            s6_comp_e.beatValids = 0x3u;
            s6_comp_e.task = task_s6_b.q;
            s6_comp_e.data = ds_rdata_s2.q;
        }

        bool s6_mem_v = task_s6_v.q && cleanSelfDirty_s6.q;
        MemEntry s6_mem_e{};
        if (s6_mem_v) {
            s6_mem_e.valid = true;
            s6_mem_e.s_issueReq = false;
            s6_mem_e.s_issueDat = false;
            s6_mem_e.w_datRsp = true;
            s6_mem_e.w_dbid = false;
            s6_mem_e.w_comp = false;
            s6_mem_e.task = task_s6_b.q;
            s6_mem_e.data = ds_rdata_s2.q;
        }

        // =====================================================================
        // SnoopUnit (SnoopUnit.scala)
        // =====================================================================
        auto snpConflict = [&](const LLCTask& t, uint16_t& wait_id) -> bool {
            if (!t.replSnp) return false;
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& r = resp_buf[i].q;
                bool r_will_free = r.valid && r.w_datRsp && r.s_comp && r.w_compack && r.w_snpRsp && r.w_comp && r.s_urgentRead;
                bool w_ca = r.w_compack || (rn_txrsp_valid && rn_txrsp_bits.opcode == chi::RspOp::CompAck && rn_txrsp_bits.txnID == r.task.reqID);
                if (r.valid && !r_will_free && !w_ca && r.task.tag == t.tag && r.task.set == t.set &&
                    (r.task.chiOpcode == chi::ReqOp::ReadNotSharedDirty ||
                     r.task.chiOpcode == chi::ReqOp::ReadUnique ||
                     r.task.chiOpcode == chi::ReqOp::MakeUnique)) {
                    wait_id = r.task.reqID;
                    return true;
                }
            }
            return false;
        };

        uint64_t snp_mask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (snp_buf[i].q.valid && snp_buf[i].q.ready) snp_mask |= (1ULL << i);
        }
        bool snp_arb_v = false; size_t snp_arb_ch = 0; uint64_t snp_arb_oh = 0;
        snp_arb.evalComb(snp_mask, rn_rxsnp_ready, snp_arb_v, snp_arb_ch, snp_arb_oh);

        uint16_t s4_snp_wait = 0;
        bool s4_snp_conf = s4_snp_v ? snpConflict(s4_snp_task, s4_snp_wait) : false;
        bool snp_can_flow = !s4_snp_conf && !snp_arb_v;
        bool snp_do_flow = snp_can_flow && rn_rxsnp_ready;

        rn_rxsnp_valid = (s4_snp_v && snp_can_flow) || snp_arb_v;
        LLCTask out_snp_t = snp_can_flow ? s4_snp_task : snp_buf[snp_arb_ch].q.task;
        rn_rxsnp_bits = rn_rxsnp_valid ? out_snp_t.toCHISnp() : chi::ChiSnpFull{};

        if (rn_rxsnp_valid && rn_rxsnp_ready && snp_arb_v) {
            next_snp[snp_arb_ch].valid = false;
            next_snp[snp_arb_ch].ready = false;
        }
        if (rn_txrsp_valid && rn_txrsp_bits.opcode == chi::RspOp::CompAck) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (snp_buf[i].q.valid && !snp_buf[i].q.ready && snp_buf[i].q.waitID == rn_txrsp_bits.txnID) {
                    next_snp[i].ready = true;
                    break;
                }
            }
        }
        if (s4_snp_v && !snp_do_flow) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!snp_buf[i].q.valid) {
                    next_snp[i].valid = true;
                    next_snp[i].ready = !s4_snp_conf;
                    next_snp[i].waitID = s4_snp_wait;
                    next_snp[i].task = s4_snp_task;
                    break;
                }
            }
        }

        // =====================================================================
        // MemUnit (MemUnit.scala)
        // =====================================================================
        bool bypass_s4 = false;
        LLCBlock512 bypass_blk{};
        if (s4_mem_v && s4_mem_e.task.chiOpcode == chi::ReqOp::ReadNoSnp) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& me = mem_buf[i].q;
                if (me.valid && me.task.chiOpcode == chi::ReqOp::WriteNoSnpFull &&
                    me.task.tag == s4_mem_e.task.tag && me.task.set == s4_mem_e.task.set) {
                    bypass_s4 = true;
                    bypass_blk = me.data;
                    break;
                }
            }
            if (!bypass_s4 && s6_mem_v && s6_mem_e.task.chiOpcode == chi::ReqOp::WriteNoSnpFull &&
                s6_mem_e.task.tag == s4_mem_e.task.tag && s6_mem_e.task.set == s4_mem_e.task.set) {
                bypass_s4 = true;
                bypass_blk = s6_mem_e.data;
            }
        }
        mem_bypass_v.d = bypass_s4;
        mem_bypass_txn.d = bypass_s4 ? s4_mem_e.task.txnID : mem_bypass_txn.q;
        mem_bypass_data.d = bypass_s4 ? bypass_blk : mem_bypass_data.q;

        uint64_t m_txreq_mask = 0, m_txdat_mask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& me = mem_buf[i].q;
            if (!me.valid) continue;
            if (me.w_datRsp && !me.s_issueReq) m_txreq_mask |= (1ULL << i);
            if (me.w_datRsp && me.task.chiOpcode == chi::ReqOp::WriteNoSnpFull &&
                me.s_issueReq && me.w_dbid && !me.s_issueDat) {
                m_txdat_mask |= (1ULL << i);
            }
        }
        bool m_req_v = false; size_t m_req_ch = 0; uint64_t m_req_oh = 0;
        mem_txreq_arb.evalComb(m_txreq_mask, /*out_ready=*/true, m_req_v, m_req_ch, m_req_oh);

        bool m_block_by_resp = false;
        if (m_req_v && mem_buf[m_req_ch].q.task.chiOpcode == chi::ReqOp::WriteNoSnpFull) {
            uint16_t rid = mem_buf[m_req_ch].q.task.reqID;
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& r = resp_buf[i].q;
                if (r.valid && !r.w_datRsp && r.w_snpRsp &&
                    (r.task.chiOpcode == chi::ReqOp::ReadUnique || r.task.chiOpcode == chi::ReqOp::ReadNotSharedDirty) &&
                    r.task.reqID == rid) {
                    m_block_by_resp = true;
                    break;
                }
            }
        }

        sn_txreq_valid = m_req_v && !m_block_by_resp;
        sn_txreq_bits = sn_txreq_valid ? mem_buf[m_req_ch].q.task.toCHIReq() : chi::ChiReqFull{};

        if (sn_txreq_valid && sn_txreq_ready) {
            if (mem_buf[m_req_ch].q.task.chiOpcode == chi::ReqOp::WriteNoSnpFull) {
                next_mem[m_req_ch].s_issueReq = true;
            } else {
                next_mem[m_req_ch].valid = false;
            }
        }

        bool down_dat_in_rdy = txdatDown.inReady(sn_txdat_ready);
        bool m_dat_v = false; size_t m_dat_ch = 0; uint64_t m_dat_oh = 0;
        mem_txdat_arb.evalComb(m_txdat_mask, down_dat_in_rdy, m_dat_v, m_dat_ch, m_dat_oh);

        LLCTask down_dat_t = m_dat_v ? mem_buf[m_dat_ch].q.task : LLCTask{};
        down_dat_t.chiOpcode = chi::DatOp::NonCopyBackWrData;
        bool down_dat_rdy_out = false;
        txdatDown.evalComb(m_dat_v, down_dat_t, m_dat_v ? mem_buf[m_dat_ch].q.data : LLCBlock512{},
                           sn_txdat_ready, down_dat_rdy_out, sn_txdat_valid, sn_txdat_bits);
        if (m_dat_v && down_dat_rdy_out) {
            next_mem[m_dat_ch].s_issueDat = true;
        }

        if (sn_rxrsp_valid) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& me = mem_buf[i].q;
                if (me.valid && me.task.chiOpcode == chi::ReqOp::WriteNoSnpFull &&
                    me.s_issueReq && me.task.txnID == sn_rxrsp_bits.txnID) {
                    if (sn_rxrsp_bits.opcode == chi::RspOp::CompDBIDResp) {
                        next_mem[i].w_dbid = true;
                        next_mem[i].w_comp = true;
                        next_mem[i].task.tgtID = sn_rxrsp_bits.srcID;
                        next_mem[i].task.txnID = sn_rxrsp_bits.dbID;
                    } else if (sn_rxrsp_bits.opcode == chi::RspOp::DBIDResp) {
                        next_mem[i].w_dbid = true;
                        next_mem[i].task.tgtID = sn_rxrsp_bits.srcID;
                        next_mem[i].task.txnID = sn_rxrsp_bits.dbID;
                    } else if (sn_rxrsp_bits.opcode == chi::RspOp::Comp) {
                        next_mem[i].w_comp = true;
                    }
                    break;
                }
            }
        }
        if (rn_txdat_valid && rn_txdat_bits.opcode == chi::DatOp::CopyBackWrData) {
            uint8_t bid = (rn_txdat_bits.dataID == 0x2u) ? 1u : 0u;
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& me = mem_buf[i].q;
                if (me.valid && !me.w_datRsp && me.task.reqID == rn_txdat_bits.txnID) {
                    next_mem[i].data.beats[bid] = rn_txdat_bits.data;
                    if (bid == 1u) next_mem[i].w_datRsp = true;
                    break;
                }
            }
        }
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& me = next_mem[i];
            if (me.valid && me.s_issueReq && me.s_issueDat && me.w_dbid && me.w_comp && me.w_datRsp) {
                next_mem[i].valid = false;
            }
        }
        size_t s6_mem_slot = MshrsAll;
        if (s6_mem_v) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!mem_buf[i].q.valid) { next_mem[i] = s6_mem_e; s6_mem_slot = i; break; }
            }
        }
        if (s4_mem_v && !bypass_s4) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!mem_buf[i].q.valid && i != s6_mem_slot) { next_mem[i] = s4_mem_e; break; }
            }
        }

        // =====================================================================
        // ResponseUnit (ResponseUnit.scala)
        // =====================================================================
        uint64_t r_txdat_mask = 0, r_txrsp_mask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& re = resp_buf[i].q;
            if (!re.valid) continue;
            bool is_rd = (re.task.chiOpcode == chi::ReqOp::ReadUnique ||
                          re.task.chiOpcode == chi::ReqOp::ReadNotSharedDirty);
            if (re.w_datRsp && re.w_snpRsp && re.s_urgentRead && !re.s_comp && is_rd) {
                r_txdat_mask |= (1ULL << i);
            }
            if (re.w_datRsp && re.w_snpRsp && re.w_comp && re.s_urgentRead && !re.s_comp && !is_rd) {
                r_txrsp_mask |= (1ULL << i);
            }
        }

        bool up_dat_in_rdy = txdatUp.inReady(rn_rxdat_ready);
        bool r_dat_v = false; size_t r_dat_ch = 0; uint64_t r_dat_oh = 0;
        resp_txdat_arb.evalComb(r_txdat_mask, up_dat_in_rdy, r_dat_v, r_dat_ch, r_dat_oh);

        LLCTask up_dat_t = r_dat_v ? resp_buf[r_dat_ch].q.task : LLCTask{};
        up_dat_t.chiOpcode = chi::DatOp::CompData;
        bool up_dat_rdy_out = false;
        txdatUp.evalComb(r_dat_v, up_dat_t, r_dat_v ? resp_buf[r_dat_ch].q.data : LLCBlock512{},
                         rn_rxdat_ready, up_dat_rdy_out, rn_rxdat_valid, rn_rxdat_bits);
        if (r_dat_v && up_dat_rdy_out) {
            next_resp[r_dat_ch].s_comp = true;
        }

        bool r_rsp_v = false; size_t r_rsp_ch = 0; uint64_t r_rsp_oh = 0;
        resp_txrsp_arb.evalComb(r_txrsp_mask, rn_rxrsp_ready, r_rsp_v, r_rsp_ch, r_rsp_oh);
        rn_rxrsp_valid = r_rsp_v;
        if (r_rsp_v) {
            LLCTask rt = resp_buf[r_rsp_ch].q.task;
            bool use_cdbid = (rt.chiOpcode == chi::ReqOp::WriteBackFull ||
                              rt.chiOpcode == chi::ReqOp::WriteCleanFull ||
                              (rt.chiOpcode == chi::ReqOp::WriteEvictOrEvict && resp_buf[r_rsp_ch].q.is_miss));
            rt.chiOpcode = use_cdbid ? chi::RspOp::CompDBIDResp : chi::RspOp::Comp;
            rn_rxrsp_bits = rt.toCHIRsp();
            if (rn_rxrsp_ready) {
                next_resp[r_rsp_ch].s_comp = true;
            }
        } else {
            rn_rxrsp_bits = chi::ChiRspFull{};
        }

        if (sn_rxdat_valid && sn_rxdat_bits.opcode == chi::DatOp::CompData) {
            uint8_t bid = (sn_rxdat_bits.dataID == 0x2u) ? 1u : 0u;
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& re = resp_buf[i].q;
                if (re.valid && re.task.reqID == sn_rxdat_bits.txnID) {
                    next_resp[i].data.beats[bid] = sn_rxdat_bits.data;
                    uint8_t nbv = static_cast<uint8_t>(re.beatValids | (1u << bid));
                    next_resp[i].beatValids = nbv;
                    if (nbv == 0x3u) next_resp[i].w_datRsp = true;
                    break;
                }
            }
        }
        if (mem_bypass_v.q) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& re = resp_buf[i].q;
                if (re.valid && re.task.reqID == mem_bypass_txn.q) {
                    next_resp[i].data = mem_bypass_data.q;
                    next_resp[i].beatValids = 0x3u;
                    next_resp[i].w_datRsp = true;
                    break;
                }
            }
        }
        if (rn_txrsp_valid && rn_txrsp_bits.opcode == chi::RspOp::CompAck) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& re = resp_buf[i].q;
                if (re.valid && re.w_datRsp && re.s_comp && !re.w_compack && re.task.reqID == rn_txrsp_bits.txnID) {
                    next_resp[i].w_compack = true;
                    break;
                }
            }
        }
        std::array<bool, MshrsAll> resp_will_free{};
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& re = resp_buf[i].q;
            bool wf = re.valid && re.w_datRsp && re.s_comp && re.w_compack && re.w_snpRsp && re.w_comp && re.s_urgentRead;
            resp_will_free[i] = wf;
            if (wf) {
                next_resp[i].valid = false;
                next_resp[i].w_datRsp = false;
            }
        }
        size_t s6_comp_slot = MshrsAll;
        if (s6_comp_v) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!resp_buf[i].q.valid) { next_resp[i] = s6_comp_e; s6_comp_slot = i; break; }
            }
        }
        if (s4_comp_v) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!resp_buf[i].q.valid && i != s6_comp_slot) { next_resp[i] = s4_comp_e; break; }
            }
        }

        // =====================================================================
        // RefillUnit (RefillUnit.scala)
        // =====================================================================
        if (rn_txdat_valid && (rn_txdat_bits.opcode == chi::DatOp::CopyBackWrData ||
                               rn_txdat_bits.opcode == chi::DatOp::SnpRespData)) {
            uint8_t bid = (rn_txdat_bits.dataID == 0x2u) ? 1u : 0u;
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& rf = refill_buf[i].q;
                if (rf.valid && rf.task.reqID == rn_txdat_bits.txnID) {
                    bool cancel = rf.isWrite && (rn_txdat_bits.resp == chi::CohState::I);
                    uint8_t nbv = static_cast<uint8_t>(rf.beatValids | (1u << bid));
                    next_refill[i].valid = !cancel;
                    next_refill[i].beatValids = nbv;
                    next_refill[i].w_datRsp = (nbv == 0x3u);
                    next_refill[i].data.beats[bid] = rn_txdat_bits.data;
                    next_refill[i].task.resp = rn_txdat_bits.resp;
                    if (rn_txdat_bits.opcode == chi::DatOp::SnpRespData) {
                        next_refill[i].task.snpVec = 0u;
                        next_refill[i].w_snpRsp = true;
                    }
                    break;
                }
            }
        }
        if (rn_txrsp_valid && rn_txrsp_bits.opcode == chi::RspOp::SnpResp) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                const auto& rf = refill_buf[i].q;
                if (rf.valid && !rf.w_snpRsp && rf.task.reqID == rn_txrsp_bits.txnID) {
                    next_refill[i].task.snpVec = 0u;
                    next_refill[i].w_snpRsp = true;
                    break;
                }
            }
        }
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& rf = refill_buf[i].q;
            if (rf.valid && !rf.w_datRsp && !rf.isWrite && rf.w_snpRsp && rf.beatValids == 0u) {
                next_refill[i].valid = false;
            }
        }

        uint64_t rf_issue_mask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& rf = refill_buf[i].q;
            if (rf.valid && rf.w_datRsp && !rf.s_refill && (!rf.task.replSnp || rf.w_snpRsp)) {
                rf_issue_mask |= (1ULL << i);
            }
        }
        bool rf_task_v = false; size_t rf_task_ch = 0; uint64_t rf_task_oh = 0;
        refill_arb.evalComb(rf_issue_mask, /*out_ready=*/true, rf_task_v, rf_task_ch, rf_task_oh);

        if (s4_refill_v) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (!refill_buf[i].q.valid) {
                    RefillEntry ne = s4_refill_e;
                    ne.task.bufID = static_cast<uint8_t>(i);
                    next_refill[i] = ne;
                    break;
                }
            }
        }

        // RefillBuf S2 read -> ridReg S3 -> refillBufResp_s4
        bool rf_read_s2 = task_s2_v.q && task_s2_b.q.refillTask;
        uint8_t rf_read_id = task_s2_b.q.bufID % MshrsAll;
        if (rf_read_s2) {
            next_refill[rf_read_id].valid = false;
            next_refill[rf_read_id].w_datRsp = false;
        }
        refill_rd_s2_d1.d = rf_read_s2;
        refill_rid_s3.update(rf_read_id, rf_read_s2);
        refillBufResp_s4.update(refill_buf[refill_rid_s3.q % MshrsAll].q.data, refill_rd_s2_d1.q);

        // =====================================================================
        // RequestBuffer & RequestArb S1 -> S2 (RequestBuffer.scala + RequestArb.scala)
        // =====================================================================
        uint64_t rb_mask = 0;
        bool rb_full = true;
        size_t rb_free_idx = 0;
        for (size_t i = 0; i < ReqBufDepth; ++i) {
            if (req_buf[i].q.valid) rb_mask |= (1ULL << i);
            else if (rb_full) { rb_full = false; rb_free_idx = i; }
        }
        rn_txreq_ready = !rb_full;

        bool bus_task_v = false; size_t bus_task_ch = 0; uint64_t bus_task_oh = 0;
        // RequestBuffer.scala:53: issueArb.io.out.ready := true.B
        req_buf_arb.evalComb(rb_mask, /*out_ready=*/true, bus_task_v, bus_task_ch, bus_task_oh);

        LLCTask cand_s1 = rf_task_v ? refill_buf[rf_task_ch].q.task : req_buf[bus_task_ch].q.task;
        bool has_s1 = rf_task_v || bus_task_v;

        bool dir_read_rdy = selfResetFinish.q && cliResetFinish.q &&
                            !p_self_mwen && !p_self_twen && !p_self_rwen &&
                            !p_cli_mwen && !p_cli_twen;

        // Hazard checks in RequestArb.scala:70-124 (minSetBits = 11)
        uint16_t s1_min_set = cand_s1.set & 0x7FFu;
        uint64_t s1_line = (cand_s1.tag << 12) | cand_s1.set;
        bool block_pipe =
            (task_s2_v.q && ((task_s2_b.q.set & 0x7FFu) == s1_min_set || task_s2_b.q.reqID == cand_s1.reqID)) ||
            (task_s3_v.q && ((task_s3_b.q.set & 0x7FFu) == s1_min_set || task_s3_b.q.reqID == cand_s1.reqID)) ||
            (task_s4_v.q && ((task_s4_b.q.set & 0x7FFu) == s1_min_set || task_s4_b.q.reqID == cand_s1.reqID)) ||
            (task_s5_v.q && (((task_s5_b.q.tag << 12) | task_s5_b.q.set) == s1_line || task_s5_b.q.reqID == cand_s1.reqID)) ||
            (task_s6_v.q && (((task_s6_b.q.tag << 12) | task_s6_b.q.set) == s1_line || task_s6_b.q.reqID == cand_s1.reqID));

        size_t inf_refill = 0, inf_snp = 0, inf_resp = 0, inf_mem = 0;
        bool addr_in_refill = false, reqid_in_refill = false;
        bool addr_in_resp = false, reqid_in_resp = false;
        bool reqid_in_snp = false;
        bool block_mem_conflict = false;

        bool s1_is_read = (cand_s1.chiOpcode == chi::ReqOp::ReadNotSharedDirty ||
                           cand_s1.chiOpcode == chi::ReqOp::ReadUnique);
        bool s1_is_clean = (cand_s1.chiOpcode == chi::ReqOp::CleanInvalid ||
                            cand_s1.chiOpcode == chi::ReqOp::CleanShared ||
                            cand_s1.chiOpcode == chi::ReqOp::WriteCleanFull);

        for (size_t i = 0; i < MshrsAll; ++i) {
            if (refill_buf[i].q.valid) {
                inf_refill++;
                if (((refill_buf[i].q.task.tag << 12) | refill_buf[i].q.task.set) == s1_line) addr_in_refill = true;
                if (refill_buf[i].q.task.reqID == cand_s1.reqID) reqid_in_refill = true;
            }
            if (snp_buf[i].q.valid) {
                inf_snp++;
                if (snp_buf[i].q.task.reqID == cand_s1.reqID) reqid_in_snp = true;
            }
            if (resp_buf[i].q.valid && !resp_will_free[i]) {
                inf_resp++;
                if (((resp_buf[i].q.task.tag << 12) | resp_buf[i].q.task.set) == s1_line) addr_in_resp = true;
                if (resp_buf[i].q.task.reqID == cand_s1.reqID) reqid_in_resp = true;
            }
            if (mem_buf[i].q.valid) {
                inf_mem++;
                uint64_t m_line = (mem_buf[i].q.task.tag << 12) | mem_buf[i].q.task.set;
                if (m_line == s1_line && mem_buf[i].q.task.chiOpcode == chi::ReqOp::WriteNoSnpFull &&
                    (cand_s1.refillTask || s1_is_clean || (!mem_buf[i].q.w_datRsp && s1_is_read))) {
                    block_mem_conflict = true;
                }
                if (mem_buf[i].q.task.reqID == cand_s1.reqID && !cand_s1.refillTask) {
                    block_mem_conflict = true;
                }
            }
        }

        size_t pot_234 = (task_s2_v.q ? 1u : 0u) + (task_s3_v.q ? 1u : 0u) + (task_s4_v.q ? 1u : 0u);
        size_t pot_all = pot_234 + (task_s5_v.q ? 1u : 0u) + (task_s6_v.q ? 1u : 0u);

        bool block_refill = !cand_s1.refillTask &&
                            (addr_in_refill || reqid_in_refill || (inf_refill + pot_234 >= MshrsAll));
        bool block_resp   = !cand_s1.refillTask &&
                            (addr_in_resp || reqid_in_resp || (inf_resp + pot_all >= MshrsAll));
        bool block_snp    = !cand_s1.refillTask &&
                            (reqid_in_snp || (inf_snp + pot_234 >= MshrsAll));
        bool block_mem    = block_mem_conflict || (inf_mem + pot_all >= MshrsAll);

        bool block_entrance = block_pipe || block_refill || block_resp || block_snp || block_mem;
        bool s1_fire = dir_read_rdy && has_s1 && !block_entrance;

        if (s1_fire) {
            if (rf_task_v) {
                next_refill[rf_task_ch].s_refill = true;
            } else {
                next_req_buf[bus_task_ch].valid = false;
            }
        }

        // RXREQ -> RequestBuffer allocation
        if (rn_txreq_valid && rn_txreq_ready) {
            LLCTask nt{};
            uint8_t b = 0;
            parseLLCAddress(rn_txreq_bits.addr, nt.tag, nt.set, b);
            nt.bank = slice_id & 0x3u;
            nt.off = static_cast<uint8_t>(rn_txreq_bits.addr & 0x3Fu);
            nt.size = rn_txreq_bits.size;
            nt.refillTask = false;
            nt.reqID = static_cast<uint16_t>(((slice_id & 0x3u) << 9) | (id_pool.q & 0x1FFu));
            nt.tgtID = rn_txreq_bits.tgtID;
            nt.srcID = 0u;
            nt.txnID = rn_txreq_bits.txnID;
            nt.chiOpcode = rn_txreq_bits.opcode;
            nt.allowRetry = rn_txreq_bits.allowRetry;
            nt.pCrdType = rn_txreq_bits.pCrdType;
            nt.expCompAck = rn_txreq_bits.expCompAck;
            nt.memAttr = rn_txreq_bits.memAttr;
            nt.snpAttr = rn_txreq_bits.snpAttr;
            nt.order = rn_txreq_bits.order;

            next_req_buf[rb_free_idx].valid = true;
            next_req_buf[rb_free_idx].task = nt;
            id_pool.d = static_cast<uint16_t>((id_pool.q + 1u) & 0x1FFu);
        } else {
            id_pool.d = id_pool.q;
        }

        // Directory S1 -> S2 -> S3 pipeline latch
        DirReadPipe next_ds2{};
        if (s1_fire) {
            next_ds2.valid = true;
            next_ds2.self_tag = cand_s1.tag;
            next_ds2.self_set = cand_s1.set;
            parseClientLineAddr(cand_s1.tag, cand_s1.set, next_ds2.cli_tag, next_ds2.cli_set);
            next_ds2.opcode = cand_s1.chiOpcode;
            next_ds2.refill = cand_s1.refillTask;
        }
        dir_s2.d = next_ds2;
        dir_s3.d = dir_s2.q;

        if (dir_s2.q.valid) {
            selfMeta_s3.update(selfMetaArr[dir_s2.q.self_set % Sets], true);
            selfTag_s3.update(selfTagArr[dir_s2.q.self_set % Sets], true);
            selfRepl_s3.update(selfPlruArr[dir_s2.q.self_set % Sets], true);
            cliMeta_s3.update(cliMetaArr[dir_s2.q.cli_set % ClientSets], true);
            cliTag_s3.update(cliTagArr[dir_s2.q.cli_set % ClientSets], true);
        } else {
            selfMeta_s3.update({}, false);
            selfTag_s3.update({}, false);
            selfRepl_s3.update(0, false);
            cliMeta_s3.update({}, false);
            cliTag_s3.update({}, false);
        }

        // MainPipe S1 -> S2 -> S3 -> S4 -> S5 -> S6 progression
        task_s2_v.d = s1_fire;
        task_s2_b.update(cand_s1, s1_fire);

        task_s3_v.d = task_s2_v.q;
        task_s3_b.update(task_s2_b.q, task_s2_v.q);

        task_s4_v.d = task_s3_v.q;
        task_s4_b.update(task_s3_b.q, task_s3_v.q);
        selfDirResp_s4.update(s3_self_resp, task_s3_v.q);
        cliDirResp_s4.update(s3_cli_resp, task_s3_v.q);

        bool s4_to_s5 = task_s4_v.q && !req_drop_s4;
        task_s5_v.d = s4_to_s5;
        task_s5_b.update(s5_next_task, s4_to_s5);
        cleanSelfDirty_s5.d = cleanSelfDirty_s4;

        task_s6_v.d = task_s5_v.q;
        task_s6_b.update(task_s5_b.q, task_s5_v.q);
        cleanSelfDirty_s6.d = cleanSelfDirty_s5.q;

        for (size_t i = 0; i < ReqBufDepth; ++i) req_buf[i].d = next_req_buf[i];
        for (size_t i = 0; i < MshrsAll; ++i) {
            refill_buf[i].d = next_refill[i];
            mem_buf[i].d = next_mem[i];
            resp_buf[i].d = next_resp[i];
            snp_buf[i].d = next_snp[i];
        }
    }

    void posedge() {
        if (idle_skipped_comb_ && !eval_dirty_) {
            cli_lfsr.posedge();
            idle_skipped_comb_ = false;
            return;
        }

        // Apply directory & data SRAM writes
        if (p_self_mwen) {
            auto& row = selfMetaArr[p_self_mset % Sets];
            for (size_t w = 0; w < Ways; ++w) {
                if ((p_self_mwaymask >> w) & 1u) row[w] = p_self_wmeta;
            }
        }
        if (p_self_twen) {
            selfTagArr[p_self_tset % Sets][p_self_tway % Ways] = p_self_wtag;
        }
        if (p_self_rwen) {
            selfPlruArr[p_self_rset % Sets] = p_self_wrepl;
        }
        if (p_cli_mwen) {
            auto& row = cliMetaArr[p_cli_mset % ClientSets];
            for (size_t w = 0; w < ClientWays; ++w) {
                if ((p_cli_mwaymask >> w) & 1u) row[w] = p_cli_wmeta;
            }
        }
        if (p_cli_twen) {
            cliTagArr[p_cli_tset % ClientSets][p_cli_tway % ClientWays] = p_cli_wtag;
        }
        if (p_ds_sram_wen) {
            dsBlocks[p_ds_sram_widx % dsBlocks.size()] = p_ds_sram_wdata;
        }
        p_self_mwen = p_self_twen = p_self_rwen = false;
        p_cli_mwen = p_cli_twen = false;
        p_ds_sram_wen = false;

        id_pool.posedge();
        cli_lfsr.posedge();
        selfResetFinish.posedge();
        selfResetIdx.posedge();
        cliResetFinish.posedge();
        cliResetIdx.posedge();

        dir_s2.posedge();
        dir_s3.posedge();
        selfMeta_s3.posedge();
        selfTag_s3.posedge();
        selfRepl_s3.posedge();
        cliMeta_s3.posedge();
        cliTag_s3.posedge();

        ds_wb_idx.posedge();
        ds_wb_data.posedge();
        ds_ren_d1.posedge();
        ds_read_wb_d1.posedge();
        ds_wb_rdata_d1.posedge();
        ds_sram_rdata_d1.posedge();
        ds_rdata_s2.posedge();

        for (auto& e : req_buf) e.posedge();
        req_buf_arb.posedge();

        task_s2_v.posedge(); task_s2_b.posedge();
        task_s3_v.posedge(); task_s3_b.posedge();
        task_s4_v.posedge(); task_s4_b.posedge();
        selfDirResp_s4.posedge(); cliDirResp_s4.posedge();
        task_s5_v.posedge(); task_s5_b.posedge(); cleanSelfDirty_s5.posedge();
        task_s6_v.posedge(); task_s6_b.posedge(); cleanSelfDirty_s6.posedge();

        refill_rd_s2_d1.posedge();
        refill_rid_s3.posedge();
        refillBufResp_s4.posedge();

        for (auto& e : refill_buf) e.posedge();
        refill_arb.posedge();

        for (auto& e : mem_buf) e.posedge();
        mem_txreq_arb.posedge();
        mem_txdat_arb.posedge();
        mem_bypass_v.posedge();
        mem_bypass_txn.posedge();
        mem_bypass_data.posedge();

        for (auto& e : resp_buf) e.posedge();
        resp_txrsp_arb.posedge();
        resp_txdat_arb.posedge();

        for (auto& e : snp_buf) e.posedge();
        snp_arb.posedge();

        txdatUp.posedge();
        txdatDown.posedge();

        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        active_q_ = computeActiveQ();
    }
};

} // namespace gem5::kmhv3::llc

#endif // __CPU_KMHV3_UNCORE_LLC_SLICE_HH__
