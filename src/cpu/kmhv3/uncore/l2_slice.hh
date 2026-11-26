// 1:1 Chisel-to-C++ CoupledL2 Slice & MMIOBridge Hardware Modules
// Mirrors rtl/XSCache/src/main/scala/coupledL2/{Slice,SinkA,SinkC,SourceB,RequestBuffer,
// RequestArb,Directory,DataStorage,MSHRBuffer,MainPipe,MSHRCtl,MSHR,GrantBuffer,
// CustomL1Hint,TXREQ,TXRSP,TXDAT,RXSNP,RXRSP,RXDAT,MMIOBridge}.scala
#ifndef __CPU_KMHV3_UNCORE_L2_SLICE_HH__
#define __CPU_KMHV3_UNCORE_L2_SLICE_HH__

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>

#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"
#include "cpu/kmhv3/uncore/chi_xbar.hh"
#include "cpu/kmhv3/uncore/l2_prefetcher.hh"

namespace gem5::kmhv3 {

namespace l2 {

static constexpr size_t Ways        = DefaultConfigParams::L2Ways;      // 8
static constexpr size_t Banks       = DefaultConfigParams::L2Slices;    // 4
static constexpr size_t Sets        = (2 * 1024 * 1024) / (Banks * Ways * 64); // 1024
static constexpr size_t BlockBytes  = 64;
static constexpr size_t BeatBytes   = 32;
static constexpr size_t BeatSize    = 2;
static constexpr size_t MshrsAll    = 16;
static constexpr size_t BufBlocks   = 4;
static constexpr size_t MmioEntries = 16;

// TileLink Opcodes & Permissions (RocketChip TLMessages / TLPermissions)
namespace TLOp {
    static constexpr uint8_t PutFullData    = 0;
    static constexpr uint8_t PutPartialData = 1;
    static constexpr uint8_t ArithmeticData = 2;
    static constexpr uint8_t LogicalData    = 3;
    static constexpr uint8_t Get            = 4;
    static constexpr uint8_t Hint           = 5;
    static constexpr uint8_t AcquireBlock   = 6;
    static constexpr uint8_t AcquirePerm    = 7;
    static constexpr uint8_t CBOClean       = 12;
    static constexpr uint8_t CBOFlush       = 13;
    static constexpr uint8_t CBOInval       = 14;

    static constexpr uint8_t Probe          = 6;

    static constexpr uint8_t ProbeAck       = 4;
    static constexpr uint8_t ProbeAckData   = 5;
    static constexpr uint8_t Release        = 6;
    static constexpr uint8_t ReleaseData    = 7;

    static constexpr uint8_t AccessAck      = 0;
    static constexpr uint8_t AccessAckData  = 1;
    static constexpr uint8_t HintAck        = 2;
    static constexpr uint8_t Grant          = 4;
    static constexpr uint8_t GrantData      = 5;
    static constexpr uint8_t ReleaseAck     = 6;
    static constexpr uint8_t CBOAck         = 8;
}

namespace TLPerm {
    // Grow
    static constexpr uint8_t NtoB = 0;
    static constexpr uint8_t NtoT = 1;
    static constexpr uint8_t BtoT = 2;
    // Cap
    static constexpr uint8_t toT  = 0;
    static constexpr uint8_t toB  = 1;
    static constexpr uint8_t toN  = 2;
    // Report
    static constexpr uint8_t TtoB = 0;
    static constexpr uint8_t TtoN = 1;
    static constexpr uint8_t BtoN = 2;
    static constexpr uint8_t TtoT = 3;
    static constexpr uint8_t BtoB = 4;
    static constexpr uint8_t NtoN = 5;
    // Hints
    static constexpr uint8_t PREFETCH_READ  = 0;
    static constexpr uint8_t PREFETCH_WRITE = 1;
}

namespace MetaState {
    static constexpr uint8_t INVALID = 0;
    static constexpr uint8_t BRANCH  = 1;
    static constexpr uint8_t TRUNK   = 2;
    static constexpr uint8_t TIP     = 3;

    inline constexpr bool isT(uint8_t s) noexcept { return (s & 2u) != 0u; }
    inline constexpr bool isValid(uint8_t s) noexcept { return s > INVALID; }
    inline constexpr bool needB(uint8_t op, uint8_t param) noexcept {
        return op == TLOp::Get ||
               (op == TLOp::AcquireBlock && param == TLPerm::NtoB) ||
               (op == TLOp::Hint && param == TLPerm::PREFETCH_READ);
    }
    inline constexpr bool needT(uint8_t op, uint8_t param) noexcept {
        return ((op & 4u) == 0u) ||
               (op == TLOp::Hint && param == TLPerm::PREFETCH_WRITE) ||
               ((op == TLOp::AcquireBlock || op == TLOp::AcquirePerm) && param != TLPerm::NtoB);
    }
    inline constexpr bool isToN(uint8_t p) noexcept {
        return p == TLPerm::TtoN || p == TLPerm::BtoN || p == TLPerm::NtoN;
    }
    inline constexpr bool isToB(uint8_t p) noexcept {
        return p == TLPerm::TtoB || p == TLPerm::BtoB;
    }
    inline constexpr bool isParamFromT(uint8_t p) noexcept {
        return p == TLPerm::TtoN || p == TLPerm::TtoB || p == TLPerm::TtoT;
    }
}

inline constexpr uint8_t odOpGen(uint8_t r) noexcept {
    constexpr std::array<uint8_t, 16> seq = {
        TLOp::AccessAck, TLOp::AccessAck, TLOp::AccessAckData, TLOp::AccessAckData,
        TLOp::AccessAckData, TLOp::HintAck, TLOp::GrantData, TLOp::Grant,
        0, 0, 0, 0, TLOp::CBOAck, TLOp::CBOAck, TLOp::CBOAck, 0
    };
    return seq[r & 0xFu];
}

inline constexpr void parseSliceAddress(uint64_t addr, uint64_t& tag, uint16_t& set, uint8_t& off) noexcept {
    off = static_cast<uint8_t>(addr & 0x3FULL);
    set = static_cast<uint16_t>((addr >> 8) & 0x3FFULL);
    tag = (addr >> 18) & 0x3FFFFFFFULL;
}

inline constexpr uint64_t makeSliceAddress(uint64_t tag, uint16_t set, uint8_t off = 0) noexcept {
    return ((tag & 0x3FFFFFFFULL) << 16) | (static_cast<uint64_t>(set & 0x3FFu) << 6) | (off & 0x3Fu);
}

inline constexpr uint64_t restoreFullAddress(uint64_t slice_addr, uint8_t slice_id) noexcept {
    uint64_t high = slice_addr >> 6;
    uint64_t low  = slice_addr & 0x3FULL;
    return (high << 8) | (static_cast<uint64_t>(slice_id & 3u) << 6) | low;
}

struct L2Beat256 {
    std::array<uint64_t, 4> words{};
};

struct L2Block512 {
    std::array<L2Beat256, 2> beats{};
};

struct L2MetaEntry {
    bool dirty = false;
    uint8_t state = MetaState::INVALID;
    uint8_t clients = 0; // 1-bit coherent client mask
    uint8_t alias = 0;   // 2-bit L1 alias
    bool prefetch = false;
    uint8_t prefetchSrc = 0;
    bool accessed = false;
    bool tagErr = false;
    bool dataErr = false;
    uint8_t cdpPfDepth = 0;
};

struct L2MergeTaskBundle {
    uint8_t off = 0;
    uint8_t alias = 0;
    uint64_t vaddr = 0;
    bool isKeyword = false;
    uint8_t opcode = 0;
    uint8_t param = 0;
    uint8_t sourceId = 0;
    L2MetaEntry meta{};
};

struct L2TaskBundle {
    uint8_t channel = 0;   // bit0: A, bit1: B, bit2: C
    uint8_t txChannel = 0; // bit0: TXREQ, bit1: TXRSP, bit2: TXDAT
    uint16_t set = 0;
    uint64_t tag = 0;
    uint8_t off = 0;
    uint8_t alias = 0;
    uint64_t vaddr = 0;
    bool isKeyword = false;
    uint8_t opcode = 0;
    uint8_t param = 0;
    uint8_t size = 6;
    uint8_t sourceId = 0;
    uint8_t bufIdx = 0;
    bool needProbeAckData = false;
    bool denied = false;
    bool corrupt = false;

    bool mshrTask = false;
    uint8_t mshrId = 0;
    bool aliasTask = false;
    bool useProbeData = false;
    bool mshrRetry = false;
    bool readProbeDataDown = false;
    bool fromL2pft = false;
    bool needHint = false;
    uint8_t cdpPfDepth = 0;
    bool dirty = false;

    uint8_t way = 0;
    L2MetaEntry meta{};
    bool metaWen = false;
    bool tagWen = false;
    bool dsWen = false;
    uint8_t wayMask = 0xFF;
    uint8_t reqSource = 0;
    bool replTask = false;
    bool cmoTask = false;
    bool cmoAll = false;
    bool mergeA = false;
    L2MergeTaskBundle aMergeTask{};

    bool snpHitRelease = false;
    bool snpHitReleaseToInval = false;
    bool snpHitReleaseToClean = false;
    bool snpHitReleaseWithData = false;
    uint8_t snpHitReleaseIdx = 0;
    L2MetaEntry snpHitReleaseMeta{};

    // CHI task fields
    uint16_t tgtID = 0;
    uint16_t srcID = 0;
    uint16_t txnID = 0;
    uint16_t homeNID = 0;
    uint16_t dbID = 0;
    uint16_t fwdNID = 0;
    uint16_t fwdTxnID = 0;
    uint8_t chiOpcode = 0;
    uint8_t resp = 0;
    uint8_t fwdState = 0;
    uint8_t pCrdType = 0;
    bool retToSrc = false;
    bool likelyshared = false;
    bool allowRetry = true;
    bool expCompAck = false;
    bool traceTag = false;
    chi::ChiMemAttr memAttr{};

    [[nodiscard]] bool fromA() const noexcept { return (channel & 1u) != 0u; }
    [[nodiscard]] bool fromB() const noexcept { return (channel & 2u) != 0u; }
    [[nodiscard]] bool fromC() const noexcept { return (channel & 4u) != 0u; }
    [[nodiscard]] bool toTXREQ() const noexcept { return (txChannel & 1u) != 0u; }
    [[nodiscard]] bool toTXRSP() const noexcept { return (txChannel & 2u) != 0u; }
    [[nodiscard]] bool toTXDAT() const noexcept { return (txChannel & 4u) != 0u; }

    chi::ChiReqFull toCHIREQ() const noexcept {
        chi::ChiReqFull req{};
        req.qos = 0xE;
        req.tgtID = tgtID;
        req.srcID = srcID;
        req.txnID = txnID;
        req.opcode = chiOpcode;
        req.size = 0; // overridden to 6 in TXREQ
        req.addr = makeSliceAddress(tag, set, 0);
        req.ns = false;
        req.likelyshared = likelyshared;
        req.allowRetry = allowRetry;
        req.order = 0;
        req.pCrdType = pCrdType;
        req.memAttr = memAttr;
        req.snpAttr = true;
        req.expCompAck = expCompAck;
        return req;
    }
};

struct L2TaskWithData {
    L2TaskBundle task{};
    L2Block512 data{};
};

struct L2ReplacerInfo {
    uint8_t channel = 0;
    uint8_t opcode = 0;
    uint8_t reqSource = 0;
    bool refill_prefetch = false;
};

struct L2DirRead {
    uint64_t tag = 0;
    uint16_t set = 0;
    uint8_t wayMask = 0xFF;
    L2ReplacerInfo replacerInfo{};
    bool refill = false;
    uint8_t mshrId = 0;
    bool cmoAll = false;
    uint8_t cmoWay = 0;
};

struct L2DirResult {
    bool hit = false;
    uint64_t tag = 0;
    uint16_t set = 0;
    uint8_t way = 0;
    L2MetaEntry meta{};
    bool error = false;
    L2ReplacerInfo replacerInfo{};
};

struct L2ReplacerResult {
    uint64_t tag = 0;
    uint16_t set = 0;
    uint8_t way = 0;
    L2MetaEntry meta{};
    uint8_t mshrId = 0;
    bool retry = false;
    bool validHold = false;
};

struct L2MetaWrite {
    bool valid = false;
    uint16_t set = 0;
    uint8_t wayOH = 0;
    L2MetaEntry wmeta{};
};

struct L2TagWrite {
    bool valid = false;
    uint16_t set = 0;
    uint8_t wayOH = 0;
    uint64_t wtag = 0;
};

struct L2MSHRInfo {
    bool valid = false;
    uint8_t channel = 0;
    uint16_t set = 0;
    uint8_t way = 0;
    uint64_t reqTag = 0;
    uint64_t metaTag = 0;
    L2MetaEntry meta{};
    uint8_t reqSource = 0;
    bool aliasTask = false;
    bool needRelease = false;
    bool blockRefill = false;
    bool dirHit = false;
    bool willFree = false;
    bool isAcqOrPrefetch = false;
    bool isPrefetch = false;
    uint8_t param = 0;
    bool mergeA = false;
    bool w_grantfirst = true;
    bool w_grantlast = true;
    bool w_grant = true;
    bool s_release = true;
    bool s_refill = true;
    bool s_cmoresp = true;
    bool s_cmometaw = true;
    bool w_releaseack = true;
    bool w_replResp = true;
    bool w_rprobeacklast = true;
    bool replaceData = false;
    bool releaseToClean = false;

    [[nodiscard]] bool fromA() const noexcept { return (channel & 1u) != 0u; }
};

struct L2FSMState {
    bool s_acquire = true;
    bool s_rprobe = true;
    bool s_pprobe = true;
    bool s_release = true;
    bool s_probeack = true;
    bool s_refill = true;
    bool s_retry = true;
    bool s_cmoresp = true;
    bool s_cmometaw = true;
    bool s_rcompack = true;
    bool s_wcompack = true;
    bool s_cbwrdata = true;
    bool s_reissue = true;
    bool s_dct = true;

    bool w_rprobeackfirst = true;
    bool w_rprobeacklast = true;
    bool w_pprobeackfirst = true;
    bool w_pprobeacklast = true;
    bool w_grantfirst = true;
    bool w_grantlast = true;
    bool w_grant = true;
    bool w_releaseack = true;
    bool w_replResp = true;
};

struct L2MSHRRequest {
    L2DirResult dirResult{};
    L2FSMState state{};
    L2TaskBundle task{};
};

struct L2RespInfo {
    uint8_t opcode = 0;
    uint8_t param = 0;
    bool last = false;
    bool dirty = false;
    bool isHit = false;
    bool denied = false;
    bool corrupt = false;
    uint8_t chiOpcode = 0;
    uint16_t txnID = 0;
    uint16_t srcID = 0;
    uint16_t homeNID = 0;
    uint16_t dbID = 0;
    uint8_t resp = 0;
    uint8_t pCrdType = 0;
    uint8_t respErr = 0;
    bool traceTag = false;
};

struct L2RespBundle {
    bool valid = false;
    uint8_t mshrId = 0;
    uint16_t set = 0;
    uint64_t tag = 0;
    L2RespInfo respInfo{};
};

struct L2NestedWriteback {
    uint16_t set = 0;
    uint64_t tag = 0;
    bool c_set_dirty = false;
    bool c_set_tip = false;
    bool b_inv_dirty = false;
    bool b_toB = false;
    bool b_toN = false;
    bool b_toClean = false;
};

struct L2BlockInfo {
    bool blockA_s1 = false;
    bool blockB_s1 = false;
    bool blockC_s1 = false;
    bool blockG_s1 = false;
};

struct L2PipeStatus {
    bool valid = false;
    uint8_t channel = 0;
    uint8_t txChannel = 0;
    bool mshrTask = false;

    [[nodiscard]] bool fromA() const noexcept { return (channel & 1u) != 0u; }
    [[nodiscard]] bool fromB() const noexcept { return (channel & 2u) != 0u; }
    [[nodiscard]] bool fromC() const noexcept { return (channel & 4u) != 0u; }
    [[nodiscard]] bool toTXREQ() const noexcept { return (txChannel & 1u) != 0u; }
    [[nodiscard]] bool toTXRSP() const noexcept { return (txChannel & 2u) != 0u; }
    [[nodiscard]] bool toTXDAT() const noexcept { return (txChannel & 4u) != 0u; }
};

struct L2EntranceStatus {
    uint16_t c_set = 0, b_set = 0, a_set = 0, g_set = 0;
    uint64_t c_tag = 0, b_tag = 0, a_tag = 0, g_tag = 0;
};

struct L2PCrdQuery {
    bool valid = false;
    uint8_t pCrdType = 0;
    uint16_t srcID = 0;
};

struct L2GrantStatus {
    bool valid = false;
    uint16_t set = 0;
    uint64_t tag = 0;
};

struct L2SourceBReq {
    uint64_t tag = 0;
    uint16_t set = 0;
    uint8_t opcode = TLOp::Probe;
    uint8_t param = TLPerm::toN;
    uint8_t alias = 0;
};

struct L2HintInside {
    bool valid = false;
    uint8_t sourceId = 0;
    bool isKeyword = false;
    bool hasData = false;
    bool isDcache = false;
    bool dualPort = false;
};

struct L2BufWrite {
    bool valid = false;
    uint8_t id = 0;
    L2Block512 data{};
    uint8_t beatMask = 0; // bit0: beat0, bit1: beat1
};

// TileLink Slice Pin Interface matching VCoupledL2 auto_in_0..3_*
struct L2TileLinkSliceIO {
    // Channel A (in)
    bool a_valid = false;
    bool a_ready = false;
    uint8_t a_opcode = 0;
    uint8_t a_param = 0;
    uint8_t a_size = 6;
    uint8_t a_source = 0;
    uint64_t a_address = 0;
    uint8_t a_reqSource = 0;
    uint8_t a_alias = 0;
    uint64_t a_vaddr = 0;
    bool a_needHint = false;
    bool a_isKeyword = false;
    bool a_corrupt = false;

    // Channel B (out)
    bool b_valid = false;
    bool b_ready = true;
    uint8_t b_opcode = 0;
    uint8_t b_param = 0;
    uint64_t b_address = 0;
    L2Beat256 b_data{};

    // Channel C (in)
    bool c_valid = false;
    bool c_ready = false;
    uint8_t c_opcode = 0;
    uint8_t c_param = 0;
    uint8_t c_size = 6;
    uint8_t c_source = 0;
    uint64_t c_address = 0;
    bool c_corrupt = false;
    L2Beat256 c_data{};

    // Channel D (out)
    bool d_valid = false;
    bool d_ready = true;
    uint8_t d_opcode = 0;
    uint8_t d_param = 0;
    uint8_t d_source = 0;
    uint8_t d_sink = 0;
    bool d_denied = false;
    bool d_isKeyword = false;
    bool d_corrupt = false;
    L2Beat256 d_data{};

    // Channel E (in)
    bool e_valid = false;
    bool e_ready = true;
    uint8_t e_sink = 0;
};

// =============================================================================
// 1:1 MSHRBuffer (RefillBuffer wPorts=2, ReleaseBuffer wPorts=3)
// =============================================================================
template <size_t WPorts>
class L2MSHRBuffer {
private:
    std::array<L2Block512, MshrsAll> buffer{};
    std::array<L2BufWrite, WPorts> pending_writes{};
    RegEnable<L2Block512> resp_reg{};

public:
    void reset() {
        buffer.fill(L2Block512{});
        pending_writes.fill(L2BufWrite{});
        resp_reg.reset();
    }

    [[nodiscard]] const L2Block512& resp() const noexcept { return resp_reg.q; }

    void evalComb(bool r_valid, uint8_t r_id, const std::array<L2BufWrite, WPorts>& writes) {
        pending_writes = writes;
        const L2Block512& rdata = buffer[r_id & 0xFu];
        resp_reg.update(rdata, r_valid);
    }

    void posedge() {
        for (size_t i = 0; i < MshrsAll; ++i) {
            for (size_t p = 0; p < WPorts; ++p) {
                if (pending_writes[p].valid && (pending_writes[p].id & 0xFu) == i) {
                    if (pending_writes[p].beatMask & 1u) buffer[i].beats[0] = pending_writes[p].data.beats[0];
                    if (pending_writes[p].beatMask & 2u) buffer[i].beats[1] = pending_writes[p].data.beats[1];
                    break; // PriorityMux across wPorts 0..WPorts-1
                }
            }
        }
        resp_reg.posedge();
    }
};

// =============================================================================
// 1:1 DataStorage (1024 sets x 8 ways, MCP2 2-cycle read latency via SRAMTemplate)
// =============================================================================
class L2DataStorage {
private:
    std::unique_ptr<SRAMTemplate<L2Block512, Sets, Ways, /*Latency=*/2>> sram = std::make_unique<SRAMTemplate<L2Block512, Sets, Ways, /*Latency=*/2>>();
    bool pending_wen = false;
    size_t pending_wset = 0;
    uint32_t pending_waymask = 0;
    SRAMTemplate<L2Block512, Sets, Ways, 2>::WayArray pending_wdata{};
    L2Block512 rdata_out{};

public:
    void reset() {
        sram->reset();
        pending_wen = false;
        rdata_out = L2Block512{};
    }

    [[nodiscard]] const L2Block512& rdata() const noexcept { return sram->getReadData()[rdata_way_pipe1.q & 7u]; }

    const L2Block512& directRead(size_t set_idx, size_t way_idx) const {
        return sram->directRead(set_idx, way_idx);
    }

    void evalComb(bool en_s3, bool req_valid, uint16_t set, uint8_t way, bool wen, const L2Block512& wdata) {
        bool do_ren = en_s3 && req_valid && !wen;
        bool do_wen = en_s3 && req_valid && wen;
        uint32_t wmask = do_wen ? (1u << (way & 7u)) : 0u;
        typename SRAMTemplate<L2Block512, Sets, Ways, 2>::WayArray warr{};
        if (do_wen) warr[way & 7u] = wdata;

        typename SRAMTemplate<L2Block512, Sets, Ways, 2>::WayArray rarr{};
        bool rvalid = false;
        sram->evalComb(do_ren, set & 0x3FFu, do_wen, set & 0x3FFu, wmask, warr, rarr, rvalid);

        pending_wen = do_wen;
        pending_wset = set & 0x3FFu;
        pending_waymask = wmask;
        pending_wdata = warr;

        // Track read way across the 2-cycle MCP2 read
        rdata_out = rdata_way_pipe1.q < Ways ? rarr[rdata_way_pipe1.q] : L2Block512{};
        rdata_way_pipe0.d = do_ren ? (way & 7u) : rdata_way_pipe0.q;
        rdata_way_pipe1.d = rdata_way_pipe0.q;
    }

    void posedge() {
        sram->posedge(pending_wen, pending_wset, pending_waymask, pending_wdata);
        rdata_way_pipe0.posedge();
        rdata_way_pipe1.posedge();
    }

private:
    Reg<uint8_t> rdata_way_pipe0{0};
    Reg<uint8_t> rdata_way_pipe1{0};
};

// =============================================================================
// 1:1 Directory (Tag/Meta/DRRIP/OriginBit single-port SRAMs, s1->s2->s3)
// =============================================================================
class L2Directory {
private:
    SRAMTemplate<uint64_t, Sets, Ways, 1> tagArray;
    SRAMTemplate<L2MetaEntry, Sets, Ways, 1> metaArray;
    SRAMTemplate<uint16_t, Sets, 1, 1> replacerSram;
    SRAMTemplate<uint8_t, Sets, Ways, 1> originBitSram;

    Reg<bool> resetFinish{false};
    Reg<uint16_t> resetIdx{static_cast<uint16_t>(Sets - 1)};
    Reg<uint16_t> psel{512};

    Reg<bool> reqValid_s2{false};
    Reg<bool> reqValid_s3{false};
    RegEnable<L2DirRead> req_s2{};
    RegEnable<L2DirRead> req_s3{};

    Reg<bool> refillReqValid_s2{false};
    Reg<bool> refillReqValid_s3{false};
    RegEnable<bool> refillReqValid_hold_s3{false};

    RegEnable<std::array<L2MetaEntry, Ways>> metaAll_s3{};
    RegEnable<std::array<uint64_t, Ways>> tagAll_s3{};
    RegEnable<uint16_t> repl_state_s3{0};
    RegEnable<std::array<uint8_t, Ways>> origin_bits_s3{};

    RegEnable<uint8_t> occWayMask_s2{0};
    RegEnable<uint8_t> freeWayMask_s3{0xFF};
    RegEnable<bool> refillRetry_s3{false};

    // Pending SRAM write controls latched for posedge
    bool p_tag_wen = false; size_t p_tag_set = 0; uint32_t p_tag_mask = 0;
    SRAMTemplate<uint64_t, Sets, Ways, 1>::WayArray p_tag_wdata{};
    bool p_meta_wen = false; size_t p_meta_set = 0; uint32_t p_meta_mask = 0;
    SRAMTemplate<L2MetaEntry, Sets, Ways, 1>::WayArray p_meta_wdata{};
    bool p_repl_wen = false; size_t p_repl_set = 0;
    SRAMTemplate<uint16_t, Sets, 1, 1>::WayArray p_repl_wdata{};
    bool p_orig_wen = false; size_t p_orig_set = 0; uint32_t p_orig_mask = 0;
    SRAMTemplate<uint8_t, Sets, Ways, 1>::WayArray p_orig_wdata{};

    static uint8_t drripReplaceOH(uint16_t state) noexcept {
        std::array<uint8_t, Ways> rrpv{};
        for (size_t i = 0; i < Ways; ++i) rrpv[i] = static_cast<uint8_t>((state >> (2 * i)) & 3u);
        uint8_t lrr_mask = 0;
        for (size_t i = 0; i < Ways; ++i) {
            bool any_larger = false;
            for (size_t j = 0; j < Ways; ++j) {
                if (rrpv[j] > rrpv[i]) { any_larger = true; break; }
            }
            if (!any_larger) lrr_mask |= static_cast<uint8_t>(1u << i);
        }
        return static_cast<uint8_t>(maskToOH64(lrr_mask));
    }

    static uint16_t drripNextState(uint16_t state, uint8_t touch_wayOH, bool hit, bool inv,
                                   bool use_brrip, uint8_t req_type) noexcept {
        std::array<uint8_t, Ways> cur{};
        for (size_t i = 0; i < Ways; ++i) cur[i] = static_cast<uint8_t>((state >> (2 * i)) & 3u);
        uint8_t touch_s = 0;
        for (size_t i = 0; i < Ways; ++i) {
            if ((touch_wayOH >> i) & 1u) touch_s |= cur[i];
        }
        uint8_t inc = static_cast<uint8_t>((3u - touch_s) & 3u);
        uint16_t next = 0;
        uint8_t rt_low = req_type & 7u;
        for (size_t i = 0; i < Ways; ++i) {
            uint8_t ns = cur[i];
            if ((touch_wayOH >> i) & 1u) {
                if ((rt_low == 0u && hit) || rt_low == 1u || req_type == 12u) ns = 0u;
                else if (rt_low == 3u) ns = 1u;
                else if (req_type == 4u || rt_low == 6u) ns = use_brrip ? 3u : 2u;
            } else {
                ns = (hit || inv) ? cur[i] : static_cast<uint8_t>((cur[i] + inc) & 3u);
            }
            next |= static_cast<uint16_t>(ns << (2 * i));
        }
        return next;
    }

public:
    void reset() {
        tagArray.reset();
        metaArray.reset();
        replacerSram.reset();
        originBitSram.reset();
        resetFinish.reset();
        resetIdx.reset();
        psel.reset();
        reqValid_s2.reset();
        reqValid_s3.reset();
        req_s2.reset();
        req_s3.reset();
        refillReqValid_s2.reset();
        refillReqValid_s3.reset();
        refillReqValid_hold_s3.reset();
        metaAll_s3.reset();
        tagAll_s3.reset();
        repl_state_s3.reset();
        origin_bits_s3.reset();
        occWayMask_s2.reset();
        freeWayMask_s3.reset();
        refillRetry_s3.reset();
        p_tag_wen = p_meta_wen = p_repl_wen = p_orig_wen = false;
    }

    [[nodiscard]] bool isHitDirect(uint16_t set, uint64_t tag) const noexcept {
        for (size_t w = 0; w < Ways; ++w) {
            const auto& m = metaArray.directRead(set & 0x3FFu, w);
            uint64_t t = tagArray.directRead(set & 0x3FFu, w);
            if (m.state != MetaState::INVALID && t == tag) return true;
        }
        return false;
    }

    // Phase A of Directory: compute s3 hit/way/repl outputs from registered s3 state
    void computeS3Outputs(bool& resp_valid, L2DirResult& resp, L2MetaEntry& metaOnHit,
                          uint8_t& wayOH_out, uint8_t& replWayOH_out,
                          bool& replResp_valid, L2ReplacerResult& replResp,
                          bool& retryFastFwd_s2, bool& replacerWen_out, uint16_t& next_repl_state_out,
                          bool& hit_s3_out) const noexcept {
        uint8_t hitOH = 0;
        uint8_t inv_vec = 0;
        for (size_t w = 0; w < Ways; ++w) {
            bool valid_w = (metaAll_s3.q[w].state != MetaState::INVALID);
            if (!valid_w) inv_vec |= static_cast<uint8_t>(1u << w);
            if (valid_w && tagAll_s3.q[w] == req_s3.q.tag) {
                hitOH |= static_cast<uint8_t>(1u << w);
            }
        }
        bool inv = (inv_vec != 0u);
        uint8_t invOH = static_cast<uint8_t>(maskToOH64(inv_vec));
        uint8_t replaceOH = drripReplaceOH(repl_state_s3.q);
        uint8_t chosenOH = inv ? invOH : replaceOH;
        uint8_t finalReplOH = ((chosenOH & freeWayMask_s3.q) != 0u)
                                  ? chosenOH
                                  : static_cast<uint8_t>(maskToOH64(freeWayMask_s3.q));

        bool hit_s3 = (hitOH != 0u);
        uint8_t wayOH = hit_s3 ? hitOH : finalReplOH;
        uint8_t way = static_cast<uint8_t>(ohToUInt64(wayOH, Ways));

        L2MetaEntry meta_s3{};
        L2MetaEntry hit_meta{};
        uint64_t tag_s3 = 0;
        uint8_t orig_hit = 0;
        for (size_t w = 0; w < Ways; ++w) {
            if ((wayOH >> w) & 1u) {
                meta_s3 = metaAll_s3.q[w];
                tag_s3 = tagAll_s3.q[w];
            }
            if ((hitOH >> w) & 1u) {
                hit_meta = metaAll_s3.q[w];
                orig_hit = origin_bits_s3.q[w];
            }
        }

        resp_valid = reqValid_s3.q;
        resp.hit = hit_s3;
        resp.way = way;
        resp.meta = meta_s3;
        resp.tag = tag_s3;
        resp.set = req_s3.q.set;
        resp.error = false;
        resp.replacerInfo = req_s3.q.replacerInfo;
        metaOnHit = hit_meta;
        wayOH_out = wayOH;
        replWayOH_out = finalReplOH;

        retryFastFwd_s2 = (occWayMask_s2.q == 0xFFu) && refillReqValid_s2.q;

        replResp_valid = refillReqValid_s3.q;
        replResp.way = static_cast<uint8_t>(ohToUInt64(finalReplOH, Ways));
        replResp.set = req_s3.q.set;
        replResp.tag = tagAll_s3.q[replResp.way];
        replResp.meta = metaAll_s3.q[replResp.way];
        replResp.mshrId = req_s3.q.mshrId;
        replResp.retry = refillRetry_s3.q;
        replResp.validHold = refillReqValid_hold_s3.q;

        bool chA = (req_s3.q.replacerInfo.channel & 1u) != 0u;
        bool chC = (req_s3.q.replacerInfo.channel & 4u) != 0u;
        uint8_t op = req_s3.q.replacerInfo.opcode;
        bool updateHit = reqValid_s3.q && hit_s3 &&
            ((chA && (op == TLOp::AcquirePerm || op == TLOp::AcquireBlock || op == TLOp::Hint)) ||
             (chC && (op == TLOp::Release || op == TLOp::ReleaseData)));
        bool updateRefill = refillReqValid_s3.q && !refillRetry_s3.q;
        replacerWen_out = updateHit || updateRefill;

        bool is_pref = (!refillReqValid_s3.q && chA && op == TLOp::Hint) ||
                       (chC && meta_s3.prefetch) ||
                       (refillReqValid_s3.q && req_s3.q.replacerInfo.refill_prefetch);
        uint8_t rrip_req_type = static_cast<uint8_t>(
            ((orig_hit & 1u) << 3) | ((chC ? 1u : 0u) << 2) |
            ((is_pref ? 1u : 0u) << 1) | (req_s3.q.refill ? 1u : 0u));

        uint16_t hi = (req_s3.q.set >> 5) & 0x1Fu;
        uint16_t lo = req_s3.q.set & 0x1Fu;
        bool match_a = (hi == lo);
        bool match_b = (hi == ((~lo) & 0x1Fu));
        bool use_brrip = match_a ? false : (match_b ? true : ((psel.q >> 9) & 1u) != 0u);
        next_repl_state_out = drripNextState(repl_state_s3.q, wayOH, hit_s3, inv, use_brrip, rrip_req_type);
        hit_s3_out = hit_s3;
    }

    // Phase B of Directory: evaluate SRAM reads/writes and latch s1->s2->s3 registers
    void evalComb(bool read_valid, const L2DirRead& read_bits,
                  const L2MetaWrite& metaWReq, const L2TagWrite& tagWReq,
                  const std::array<L2MSHRInfo, MshrsAll>& msInfo,
                  bool& read_ready_out) {
        bool resp_v = false, repl_v = false, retry_ff = false, repl_wen = false, hit_s3 = false;
        L2DirResult resp{};
        L2MetaEntry metaOnHit{};
        uint8_t wayOH_s3 = 0, replWayOH_s3 = 0;
        L2ReplacerResult replResp{};
        uint16_t next_repl_s3 = 0;
        computeS3Outputs(resp_v, resp, metaOnHit, wayOH_s3, replWayOH_s3,
                         repl_v, replResp, retry_ff, repl_wen, next_repl_s3, hit_s3);

        // replacerSram & originBitSram have shouldReset = true (1024-cycle reset scan)
        bool sram_reset_busy = !resetFinish.q;
        read_ready_out = !metaWReq.valid && !tagWReq.valid && !repl_wen && !sram_reset_busy;
        bool read_fire = read_valid && read_ready_out;

        // Tag SRAM
        p_tag_wen = tagWReq.valid;
        p_tag_set = tagWReq.set & 0x3FFu;
        p_tag_mask = tagWReq.wayOH;
        p_tag_wdata.fill(tagWReq.wtag);
        std::array<uint64_t, Ways> tag_r_out{};
        bool tag_rv = false;
        tagArray.evalComb(read_fire, read_bits.set & 0x3FFu,
                          p_tag_wen, p_tag_set, p_tag_mask, p_tag_wdata, tag_r_out, tag_rv);

        // Meta SRAM
        p_meta_wen = metaWReq.valid;
        p_meta_set = metaWReq.set & 0x3FFu;
        p_meta_mask = metaWReq.wayOH;
        p_meta_wdata.fill(metaWReq.wmeta);
        std::array<L2MetaEntry, Ways> meta_r_out{};
        bool meta_rv = false;
        metaArray.evalComb(read_fire, read_bits.set & 0x3FFu,
                           p_meta_wen, p_meta_set, p_meta_mask, p_meta_wdata, meta_r_out, meta_rv);

        // Replacer SRAM (shouldReset = true -> writes 0 during !resetFinish)
        p_repl_wen = sram_reset_busy || repl_wen;
        p_repl_set = sram_reset_busy ? (resetIdx.q & 0x3FFu) : (req_s3.q.set & 0x3FFu);
        p_repl_wdata[0] = sram_reset_busy ? 0u : next_repl_s3;
        std::array<uint16_t, 1> repl_r_out{};
        bool repl_rv = false;
        replacerSram.evalComb(read_fire, read_bits.set & 0x3FFu,
                              p_repl_wen, p_repl_set, 1u, p_repl_wdata, repl_r_out, repl_rv);

        // OriginBit SRAM (shouldReset = true)
        p_orig_wen = sram_reset_busy || repl_wen;
        p_orig_set = sram_reset_busy ? (resetIdx.q & 0x3FFu) : (req_s3.q.set & 0x3FFu);
        p_orig_mask = sram_reset_busy ? 0xFFu : wayOH_s3;
        p_orig_wdata.fill(sram_reset_busy ? 0u : (hit_s3 ? 1u : 0u));
        std::array<uint8_t, Ways> orig_r_out{};
        bool orig_rv = false;
        originBitSram.evalComb(read_fire, read_bits.set & 0x3FFu,
                               p_orig_wen, p_orig_set, p_orig_mask, p_orig_wdata, orig_r_out, orig_rv);

        // occWayMask_s1
        uint8_t occ_s1 = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (msInfo[i].valid && msInfo[i].set == read_bits.set &&
                (msInfo[i].blockRefill || msInfo[i].dirHit)) {
                occ_s1 |= static_cast<uint8_t>(1u << (msInfo[i].way & 7u));
            }
        }
        if (refillReqValid_s3.q || (reqValid_s3.q && hit_s3)) {
            occ_s1 |= static_cast<uint8_t>(1u << (resp.way & 7u));
        }

        occWayMask_s2.update(occ_s1, read_fire && read_bits.refill);
        freeWayMask_s3.update(static_cast<uint8_t>(~occWayMask_s2.q), refillReqValid_s2.q);
        refillRetry_s3.update(occWayMask_s2.q == 0xFFu, refillReqValid_s2.q);

        reqValid_s2.d = read_fire;
        reqValid_s3.d = reqValid_s2.q;
        req_s2.update(read_bits, read_fire);
        req_s3.update(req_s2.q, reqValid_s2.q);

        refillReqValid_s2.d = read_fire && read_bits.refill;
        refillReqValid_s3.d = refillReqValid_s2.q;
        refillReqValid_hold_s3.update(refillReqValid_s2.q, !refillReqValid_s3.q);

        metaAll_s3.update(meta_r_out, reqValid_s2.q);
        tagAll_s3.update(tag_r_out, reqValid_s2.q);
        repl_state_s3.update(repl_r_out[0], reqValid_s2.q);
        origin_bits_s3.update(orig_r_out, reqValid_s2.q);

        // DRRIP PSEL update
        uint16_t hi = (req_s3.q.set >> 5) & 0x1Fu;
        uint16_t lo = req_s3.q.set & 0x1Fu;
        bool match_a = (hi == lo);
        bool match_b = (hi == ((~lo) & 0x1Fu));
        uint16_t next_psel = psel.q;
        if (refillReqValid_s3.q && match_a && !hit_s3 && psel.q != 1023u) next_psel++;
        else if (refillReqValid_s3.q && match_b && !hit_s3 && psel.q != 0u) next_psel--;
        psel.d = next_psel;

        // Reset scan counter
        resetFinish.d = resetFinish.q || (resetIdx.q == 0u);
        resetIdx.d = (!resetFinish.q) ? static_cast<uint16_t>(resetIdx.q - 1u) : resetIdx.q;
    }

    void posedge() {
        tagArray.posedge(p_tag_wen, p_tag_set, p_tag_mask, p_tag_wdata);
        metaArray.posedge(p_meta_wen, p_meta_set, p_meta_mask, p_meta_wdata);
        replacerSram.posedge(p_repl_wen, p_repl_set, 1u, p_repl_wdata);
        originBitSram.posedge(p_orig_wen, p_orig_set, p_orig_mask, p_orig_wdata);
        resetFinish.posedge();
        resetIdx.posedge();
        psel.posedge();
        reqValid_s2.posedge();
        reqValid_s3.posedge();
        req_s2.posedge();
        req_s3.posedge();
        refillReqValid_s2.posedge();
        refillReqValid_s3.posedge();
        refillReqValid_hold_s3.posedge();
        metaAll_s3.posedge();
        tagAll_s3.posedge();
        repl_state_s3.posedge();
        origin_bits_s3.posedge();
        occWayMask_s2.posedge();
        freeWayMask_s3.posedge();
        refillRetry_s3.posedge();
    }
};

// =============================================================================
// 1:1 SinkA & RequestBuffer (SinkA.scala & RequestBuffer.scala)
// =============================================================================
class L2RequestBuffer {
public:
    static constexpr size_t Entries = 4;

    struct ReqEntry {
        bool valid = false;
        bool rdy = false;
        L2TaskBundle task{};
        uint8_t waitMP = 0;   // 4-bit shift reg
        uint16_t waitMS = 0;  // 16-bit MSHR mask
    };

    struct ChosenQEntry {
        ReqEntry bits{};
        uint8_t idOH = 0;
    };

private:
    std::array<Reg<ReqEntry>, Entries> buffer{};
    TwoLevelRRArbiterN<Entries> issueArb;
    UncoreQueue<ChosenQEntry, 1, /*Pipe=*/true, /*Flow=*/false> chosenQ;
    Reg<bool> pfThrottleByMSHR{false};
    Reg<bool> s3_sameSet_valid{false};
    RegEnable<uint16_t> s3_sameSet_set{0};

    static bool sameAddr(const L2TaskBundle& a, const L2TaskBundle& b) noexcept {
        return a.tag == b.tag && a.set == b.set;
    }
    static bool sameAddrMS(const L2TaskBundle& a, const L2MSHRInfo& s) noexcept {
        return a.tag == s.reqTag && a.set == s.set;
    }
    static bool addrConflict(const L2TaskBundle& a, const L2MSHRInfo& s) noexcept {
        return a.set == s.set && (a.tag == s.reqTag || (a.tag == s.metaTag && s.needRelease));
    }

public:
    void reset() {
        for (auto& e : buffer) e.reset();
        issueArb.reset();
        chosenQ.reset();
        pfThrottleByMSHR.reset();
        s3_sameSet_valid.reset();
        s3_sameSet_set.reset();
    }

    void evalComb(bool in_valid, const L2TaskBundle& in_bits, bool out_ready,
                  const std::array<L2MSHRInfo, MshrsAll>& mshrInfo,
                  bool mpBlock0, bool mpBlock1,
                  bool task_s2_valid, const L2TaskBundle& task_s2_bits,
                  bool pipe_s2_valid, bool pipe_s3_valid,
                  bool s1Entrance_valid, uint16_t s1Entrance_set,
                  bool& in_ready_out, bool& out_valid_out, L2TaskBundle& out_bits_out,
                  bool& aMerge_valid, uint16_t& aMerge_idOH, L2TaskBundle& aMerge_task) {
        auto conflictMaskFn = [&](const L2TaskBundle& t) -> uint16_t {
            uint16_t m = 0;
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (mshrInfo[i].valid && addrConflict(t, mshrInfo[i]) && !mshrInfo[i].willFree) {
                    m |= static_cast<uint16_t>(1u << i);
                }
            }
            return m;
        };

        auto noFreeWayFn = [&](uint16_t set) -> bool {
            size_t cnt = 0;
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (mshrInfo[i].valid && mshrInfo[i].set == set && mshrInfo[i].fromA()) cnt++;
            }
            if (task_s2_valid && task_s2_bits.fromA() && !task_s2_bits.mshrTask && task_s2_bits.set == set) cnt++;
            if (s3_sameSet_valid.q && s3_sameSet_set.q == set) cnt++;
            return cnt >= Ways;
        };

        auto prefetchBlockedFn = [&](const L2TaskBundle& t) -> bool {
            return t.fromA() && t.opcode == TLOp::Hint && pfThrottleByMSHR.q;
        };

        bool full = true;
        for (size_t i = 0; i < Entries; ++i) full = full && buffer[i].q.valid;

        uint16_t mergeAMask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& s = mshrInfo[i];
            bool mshrInflight = !(s.w_grantlast && s.w_grant);
            if (s.valid && s.isPrefetch && sameAddrMS(in_bits, s) && !s.dirHit && mshrInflight &&
                in_bits.fromA() && (in_bits.opcode == TLOp::AcquireBlock || in_bits.opcode == TLOp::AcquirePerm) &&
                !s.mergeA && !(in_bits.param == TLPerm::NtoT && s.param == TLPerm::NtoB)) {
                mergeAMask |= static_cast<uint16_t>(1u << i);
            }
        }
        bool mergeA = (mergeAMask != 0u);
        aMerge_valid = in_valid && mergeA;
        aMerge_idOH = mergeAMask;
        aMerge_task = in_bits;

        bool isPrefetch = in_bits.fromA() && (in_bits.opcode == TLOp::Hint);
        bool dup = false;
        if (isPrefetch) {
            for (size_t i = 0; i < MshrsAll; ++i) {
                if (mshrInfo[i].valid && mshrInfo[i].isAcqOrPrefetch && sameAddrMS(in_bits, mshrInfo[i])) dup = true;
            }
            for (size_t i = 0; i < Entries; ++i) {
                if (buffer[i].q.valid && sameAddr(in_bits, buffer[i].q.task)) dup = true;
            }
        }

        bool chosenQValid = !chosenQ.empty();
        ChosenQEntry chosenFront = chosenQValid ? chosenQ.peekFront() : ChosenQEntry{};
        bool mpBlock = mpBlock0 || mpBlock1;
        uint16_t in_cmask = conflictMaskFn(in_bits);
        bool canFlow = !full && (in_cmask == 0u) && !chosenQValid && !mpBlock &&
                       !noFreeWayFn(in_bits.set) && !prefetchBlockedFn(in_bits);
        bool doFlow = canFlow && out_ready;

        in_ready_out = (!prefetchBlockedFn(in_bits) && (!full || doFlow)) || mergeA || dup;

        // cancel check on chosenQ
        bool chosen_still_rdy = false;
        if (chosenQValid) {
            for (size_t i = 0; i < Entries; ++i) {
                if ((chosenFront.idOH >> i) & 1u) {
                    if (buffer[i].q.rdy && !prefetchBlockedFn(buffer[i].q.task)) chosen_still_rdy = true;
                }
            }
        }
        bool cancel = !chosen_still_rdy;

        out_valid_out = (chosenQValid && !cancel) || (in_valid && canFlow);
        out_bits_out = chosenQValid ? chosenFront.bits.task : in_bits;
        out_bits_out.wayMask = 0xFFu;
        bool out_fire = out_valid_out && out_ready;

        // Issue arbiter over buffer
        std::array<bool, Entries> arb_in_v{};
        for (size_t i = 0; i < Entries; ++i) {
            arb_in_v[i] = buffer[i].q.valid && buffer[i].q.rdy && !prefetchBlockedFn(buffer[i].q.task);
        }
        bool cq_deq_ready = out_ready || cancel;
        bool cq_enq_ready_peek = chosenQ.enqReady(cq_deq_ready);

        bool arb_out_v = false;
        size_t arb_chosen = 0;
        std::array<bool, Entries> arb_oh{};
        issueArb.evalComb(arb_in_v, cq_enq_ready_peek, arb_out_v, arb_chosen, arb_oh);

        ChosenQEntry cq_enq_bits{};
        if (arb_out_v) {
            cq_enq_bits.bits = buffer[arb_chosen].q;
            cq_enq_bits.idOH = static_cast<uint8_t>(1u << arb_chosen);
        }
        bool cq_enq_ready = false, cq_dv = false;
        ChosenQEntry cq_db{};
        chosenQ.evalComb(arb_out_v, cq_enq_bits, cq_deq_ready, cq_enq_ready, cq_dv, cq_db);
        bool cq_deq_fire = cq_dv && cq_deq_ready;

        // Update existing entries & allocate new entry
        uint16_t willFreeMask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (mshrInfo[i].valid && mshrInfo[i].willFree) willFreeMask |= static_cast<uint16_t>(1u << i);
        }

        uint8_t free_mask = 0;
        for (size_t i = 0; i < Entries; ++i) {
            if (!buffer[i].q.valid) free_mask |= static_cast<uint8_t>(1u << i);
        }
        uint8_t insertOH = static_cast<uint8_t>(maskToOH64(free_mask));
        bool alloc = !full && in_valid && !prefetchBlockedFn(in_bits) && !doFlow && !dup && !mergeA;

        for (size_t i = 0; i < Entries; ++i) {
            ReqEntry next_e = buffer[i].q;
            if (buffer[i].q.valid) {
                uint16_t wms = buffer[i].q.waitMS & (~willFreeMask);
                uint8_t wmp_cur = buffer[i].q.waitMP;
                uint8_t wmp_next = static_cast<uint8_t>(wmp_cur >> 1);
                if (((wmp_cur >> 1) & 1u) == 0u && (wmp_cur & 1u) == 1u) {
                    wms = conflictMaskFn(buffer[i].q.task);
                }
                bool s1A_Block = out_fire && (buffer[i].q.task.set == out_bits_out.set);
                bool s1B_Block = s1Entrance_valid && (s1Entrance_set == buffer[i].q.task.set);
                bool s1_Block = s1A_Block || s1B_Block;
                if (s1_Block) {
                    wmp_next = static_cast<uint8_t>((wmp_cur >> 1) | 0x4u);
                }
                next_e.waitMP = wmp_next;
                next_e.waitMS = wms;
                // Note: in Chisel RequestBuffer.scala:255, `!e.waitMP` tests OLD `e.waitMP == 0`!
                next_e.rdy = (wms == 0u) && (wmp_cur == 0u) && !s1_Block && !noFreeWayFn(buffer[i].q.task.set);

                if (cq_deq_fire && !cancel && ((cq_db.idOH >> i) & 1u)) {
                    next_e.valid = false;
                }
            } else if (alloc && ((insertOH >> i) & 1u)) {
                bool pipeBlockOut = out_fire && (in_bits.set == out_bits_out.set);
                bool probeBlock = s1Entrance_valid && (s1Entrance_set == in_bits.set);
                bool s1Block = pipeBlockOut || probeBlock;
                next_e.valid = true;
                next_e.rdy = (in_cmask == 0u) && !mpBlock && !s1Block && !noFreeWayFn(in_bits.set);
                next_e.task = in_bits;
                next_e.waitMP = static_cast<uint8_t>(
                    ((s1Block ? 1u : 0u) << 3) | ((mpBlock0 ? 1u : 0u) << 2) | ((mpBlock1 ? 1u : 0u) << 1));
                next_e.waitMS = in_cmask;
            }
            buffer[i].d = next_e;
        }

        size_t m_cnt = (pipe_s2_valid ? 1u : 0u) + (pipe_s3_valid ? 1u : 0u);
        for (size_t i = 0; i < MshrsAll; ++i) if (mshrInfo[i].valid) m_cnt++;
        pfThrottleByMSHR.d = (m_cnt >= (MshrsAll - 3));

        s3_sameSet_valid.d = task_s2_valid && task_s2_bits.fromA() && !task_s2_bits.mshrTask;
        s3_sameSet_set.update(task_s2_bits.set, task_s2_valid);
    }

    void posedge() {
        for (auto& e : buffer) e.posedge();
        issueArb.posedge();
        chosenQ.posedge();
        pfThrottleByMSHR.posedge();
        s3_sameSet_valid.posedge();
        s3_sameSet_set.posedge();
    }
};

// =============================================================================
// 1:1 SinkC (SinkC.scala)
// =============================================================================
class L2SinkC {
private:
    Reg<uint8_t> r_counter{0};
    std::array<std::array<Reg<L2Beat256>, BeatSize>, BufBlocks> dataBuf{};
    std::array<std::array<Reg<bool>, BeatSize>, BufBlocks> beatValids{};
    std::array<Reg<L2TaskBundle>, BufBlocks> taskBuf{};
    std::array<Reg<bool>, BufBlocks> taskValids{};
    RegEnable<uint8_t> nextPtrReg{0};
    RegEnable<L2Beat256> probeAckDataBuf{};
    TwoLevelRRArbiterN<BufBlocks> taskArb;

    Reg<bool> task_fire_d1{false};
    Reg<uint8_t> task_bufIdx_d1{0};
    RegEnable<L2Block512> bufResp_s2{};
    Reg<L2Block512> bufResp_s3{};

    Reg<bool> refillBufWrite_valid_reg{false};
    Reg<uint8_t> refillBufWrite_id_reg{0};

public:
    void reset() {
        r_counter.reset();
        for (auto& b : dataBuf) for (auto& beat : b) beat.reset();
        for (auto& b : beatValids) for (auto& v : b) v.reset();
        for (auto& t : taskBuf) t.reset();
        for (auto& v : taskValids) v.reset();
        nextPtrReg.reset();
        probeAckDataBuf.reset();
        taskArb.reset();
        task_fire_d1.reset();
        task_bufIdx_d1.reset();
        bufResp_s2.reset();
        bufResp_s3.reset();
        refillBufWrite_valid_reg.reset();
        refillBufWrite_id_reg.reset();
    }

    [[nodiscard]] const L2Block512& bufResp() const noexcept { return bufResp_s3.q; }

    void evalComb(bool c_valid, uint8_t c_opcode, uint8_t c_param, uint8_t c_size,
                  uint8_t c_source, uint64_t c_address, bool c_corrupt, const L2Beat256& c_data,
                  bool task_ready, const std::array<L2MSHRInfo, MshrsAll>& msInfo,
                  bool& c_ready_out, bool& task_valid_out, L2TaskBundle& task_bits_out,
                  L2RespBundle& resp_out, L2BufWrite& releaseBufWrite_out, L2BufWrite& refillBufWrite_out) {
        bool isRelease = ((c_opcode >> 1) & 1u) != 0u;
        bool hasData = (c_opcode & 1u) != 0u;
        bool r_beats1 = hasData && (c_size >= 6u);
        bool first = (r_counter.q == 0u);
        bool last = (r_counter.q != 0u) || !r_beats1;
        uint8_t beat = (r_beats1 && r_counter.q != 0u) ? 1u : 0u;

        uint8_t bufValids = 0;
        for (size_t i = 0; i < BufBlocks; ++i) {
            bool dv = beatValids[i][0].q || beatValids[i][1].q;
            if (taskValids[i].q || dv) bufValids |= static_cast<uint8_t>(1u << i);
        }
        bool full = (bufValids == 0xFu);
        uint8_t nextPtr = 0;
        for (size_t i = 0; i < BufBlocks; ++i) {
            if (((bufValids >> i) & 1u) == 0u) { nextPtr = static_cast<uint8_t>(i); break; }
        }

        c_ready_out = !isRelease || !first || !full;
        bool c_fire = c_valid && c_ready_out;

        // Task arbiter
        std::array<bool, BufBlocks> arb_in_v{};
        for (size_t i = 0; i < BufBlocks; ++i) arb_in_v[i] = taskValids[i].q;
        bool arb_out_v = false;
        size_t arb_chosen = 0;
        std::array<bool, BufBlocks> arb_oh{};
        taskArb.evalComb(arb_in_v, task_ready, arb_out_v, arb_chosen, arb_oh);

        task_valid_out = arb_out_v;
        task_bits_out = arb_out_v ? taskBuf[arb_chosen].q : L2TaskBundle{};
        bool task_fire = task_valid_out && task_ready;

        // ProbeAck response to MSHRCtl
        uint64_t p_tag = 0; uint16_t p_set = 0; uint8_t p_off = 0;
        parseSliceAddress(c_address, p_tag, p_set, p_off);
        resp_out = L2RespBundle{};
        resp_out.valid = c_valid && (first || last) && !isRelease;
        resp_out.tag = p_tag;
        resp_out.set = p_set;
        resp_out.respInfo.opcode = c_opcode;
        resp_out.respInfo.param = c_param;
        resp_out.respInfo.last = last;
        resp_out.respInfo.dirty = hasData;
        resp_out.respInfo.isHit = hasData;
        resp_out.respInfo.denied = c_corrupt && (c_opcode == TLOp::ProbeAck || c_opcode == TLOp::Release);
        resp_out.respInfo.corrupt = c_corrupt && (c_opcode == TLOp::ProbeAckData || c_opcode == TLOp::ReleaseData);

        probeAckDataBuf.update(c_data, c_valid && c_opcode == TLOp::ProbeAckData && first);

        releaseBufWrite_out = L2BufWrite{};
        releaseBufWrite_out.valid = c_valid && (c_opcode == TLOp::ProbeAckData) && last;
        releaseBufWrite_out.data.beats[0] = probeAckDataBuf.q;
        releaseBufWrite_out.data.beats[1] = c_data;
        releaseBufWrite_out.beatMask = 0x3u;

        // NewDataNestC refillBufWrite
        uint16_t newdataMask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (msInfo[i].valid && msInfo[i].set == task_bits_out.set &&
                msInfo[i].reqTag == task_bits_out.tag && msInfo[i].blockRefill) {
                newdataMask |= static_cast<uint16_t>(1u << i);
            }
        }
        refillBufWrite_out = L2BufWrite{};
        refillBufWrite_out.valid = refillBufWrite_valid_reg.q;
        refillBufWrite_out.id = refillBufWrite_id_reg.q;
        refillBufWrite_out.data.beats[0] = dataBuf[task_bufIdx_d1.q & 3u][0].q;
        refillBufWrite_out.data.beats[1] = dataBuf[task_bufIdx_d1.q & 3u][1].q;
        refillBufWrite_out.beatMask = 0x3u;

        refillBufWrite_valid_reg.d = task_fire && (task_bits_out.opcode == TLOp::ReleaseData) && (newdataMask != 0u);
        refillBufWrite_id_reg.d = static_cast<uint8_t>(ohToUInt64(newdataMask, MshrsAll));

        // Next state updates
        for (size_t i = 0; i < BufBlocks; ++i) {
            dataBuf[i][0].d = dataBuf[i][0].q;
            dataBuf[i][1].d = dataBuf[i][1].q;
            beatValids[i][0].d = beatValids[i][0].q;
            beatValids[i][1].d = beatValids[i][1].q;
            taskBuf[i].d = taskBuf[i].q;
            taskValids[i].d = taskValids[i].q;
        }
        if (task_fire_d1.q) {
            beatValids[task_bufIdx_d1.q & 3u][0].d = false;
            beatValids[task_bufIdx_d1.q & 3u][1].d = false;
        }
        if (task_fire) {
            taskValids[arb_chosen].d = false;
        }
        if (c_fire && isRelease) {
            if (hasData) {
                uint8_t idx = first ? nextPtr : nextPtrReg.q;
                dataBuf[idx & 3u][beat].d = c_data;
                beatValids[idx & 3u][beat].d = true;
            }
            if (last) {
                uint8_t idx = hasData ? nextPtrReg.q : nextPtr;
                L2TaskBundle t{};
                t.channel = 0x4u;
                t.tag = p_tag;
                t.set = p_set;
                t.off = p_off;
                t.opcode = c_opcode;
                t.param = c_param;
                t.size = c_size;
                t.sourceId = c_source;
                t.corrupt = c_corrupt && (c_opcode == TLOp::ProbeAckData || c_opcode == TLOp::ReleaseData);
                t.denied = c_corrupt && (c_opcode == TLOp::ProbeAck || c_opcode == TLOp::Release);
                t.bufIdx = idx;
                t.wayMask = 0xFFu;
                taskValids[idx & 3u].d = true;
                taskBuf[idx & 3u].d = t;
            }
        }

        nextPtrReg.update(nextPtr, c_fire && isRelease && first && hasData);
        if (c_fire) {
            r_counter.d = (r_counter.q != 0u) ? static_cast<uint8_t>(r_counter.q - 1u) : (r_beats1 ? 1u : 0u);
        } else {
            r_counter.d = r_counter.q;
        }

        L2Block512 sel_blk{};
        sel_blk.beats[0] = dataBuf[task_bits_out.bufIdx & 3u][0].q;
        sel_blk.beats[1] = dataBuf[task_bits_out.bufIdx & 3u][1].q;
        bufResp_s2.update(sel_blk, task_fire);
        bufResp_s3.d = bufResp_s2.q;
        task_fire_d1.d = task_fire;
        task_bufIdx_d1.d = task_fire ? task_bits_out.bufIdx : task_bufIdx_d1.q;
    }

    void posedge() {
        r_counter.posedge();
        for (auto& b : dataBuf) for (auto& beat : b) beat.posedge();
        for (auto& b : beatValids) for (auto& v : b) v.posedge();
        for (auto& t : taskBuf) t.posedge();
        for (auto& v : taskValids) v.posedge();
        nextPtrReg.posedge();
        probeAckDataBuf.posedge();
        taskArb.posedge();
        task_fire_d1.posedge();
        task_bufIdx_d1.posedge();
        bufResp_s2.posedge();
        bufResp_s3.posedge();
        refillBufWrite_valid_reg.posedge();
        refillBufWrite_id_reg.posedge();
    }
};

// =============================================================================
// 1:1 SourceB (SourceB.scala)
// =============================================================================
class L2SourceB {
public:
    static constexpr size_t Entries = 4;

    struct ProbeEntry {
        bool valid = false;
        bool rdy = false;
        uint8_t waitG = 0;
        L2SourceBReq task{};
    };

private:
    std::array<Reg<ProbeEntry>, Entries> probes{};
    std::array<Reg<bool>, Entries> rdy_dly{};
    TwoLevelRRArbiterN<Entries> issueArb;

public:
    void reset() {
        for (auto& p : probes) p.reset();
        for (auto& r : rdy_dly) r.reset();
        issueArb.reset();
    }

    void evalComb(bool task_valid, const L2SourceBReq& task_bits,
                  const std::array<L2GrantStatus, MshrsAll>& grantStatus,
                  bool b_ready, bool& task_ready_out,
                  bool& b_valid_out, uint8_t& b_opcode, uint8_t& b_param,
                  uint64_t& b_address, L2Beat256& b_data) {
        bool full = true;
        size_t insertIdx = 0;
        for (size_t i = 0; i < Entries; ++i) {
            if (!probes[i].q.valid) {
                if (full) insertIdx = i;
                full = false;
            }
        }
        task_ready_out = !full;

        uint16_t conflictMask = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (grantStatus[i].valid && grantStatus[i].set == task_bits.set && grantStatus[i].tag == task_bits.tag) {
                conflictMask |= static_cast<uint16_t>(1u << i);
            }
        }
        bool conflict = (conflictMask != 0u);

        std::array<bool, Entries> arb_in_v{};
        for (size_t i = 0; i < Entries; ++i) arb_in_v[i] = probes[i].q.valid && probes[i].q.rdy;
        bool arb_out_v = false;
        size_t arb_chosen = 0;
        std::array<bool, Entries> arb_oh{};
        issueArb.evalComb(arb_in_v, b_ready, arb_out_v, arb_chosen, arb_oh);

        b_valid_out = arb_out_v;
        L2SourceBReq out_req = arb_out_v ? probes[arb_chosen].q.task : L2SourceBReq{};
        b_opcode = out_req.opcode;
        b_param = out_req.param;
        b_address = makeSliceAddress(out_req.tag, out_req.set, 0);
        b_data = L2Beat256{};
        b_data.words[0] = static_cast<uint64_t>((out_req.alias & 3u) << 1);

        bool b_fire = b_valid_out && b_ready;
        bool alloc = !full && task_valid;

        for (size_t i = 0; i < Entries; ++i) {
            ProbeEntry next_p = probes[i].q;
            // RegNext(true.B) in SourceB.scala:129 is constantly true after 1 cycle out of reset
            rdy_dly[i].d = true;
            if (probes[i].q.valid && !grantStatus[probes[i].q.waitG & 0xFu].valid) {
                next_p.rdy = rdy_dly[i].q;
            }
            if (b_fire && arb_chosen == i) {
                next_p.valid = false;
            }
            if (alloc && insertIdx == i) {
                next_p.valid = true;
                next_p.rdy = !conflict;
                next_p.waitG = static_cast<uint8_t>(ohToUInt64(conflictMask, MshrsAll));
                next_p.task = task_bits;
            }
            probes[i].d = next_p;
        }
    }

    void posedge() {
        for (auto& p : probes) p.posedge();
        for (auto& r : rdy_dly) r.posedge();
        issueArb.posedge();
    }
};

// =============================================================================
// 1:1 CustomL1Hint (CustomL1Hint.scala & CustomL1Hint{,_1}.sv)
// =============================================================================
class L2CustomL1Hint {
public:
    struct HintEntry {
        uint8_t source = 0;
        bool isKeyword = false;
        bool isGrantData = false;
        bool hasData = false;
    };

private:
    UncoreQueue<HintEntry, MshrsAll, /*Pipe=*/false, /*Flow=*/false> hintQueue;
    UncoreQueue<HintEntry, 1, /*Pipe=*/true, /*Flow=*/false> hint_s1Queue;
    Reg<bool> prevRespWithDataFire{false};

public:
    void reset() {
        hintQueue.reset();
        hint_s1Queue.reset();
        prevRespWithDataFire.reset();
    }

    void evalComb(uint8_t sliceId,
                  bool mshr_s1_valid, const L2TaskBundle& mshr_s1,
                  bool sinkC_s1_valid, const L2TaskBundle& sinkC_s1,
                  bool retry_s2,
                  bool s3_valid, const L2TaskBundle& s3_task, bool need_mshr_s3,
                  bool l1Hint_ready, L2HintInside& l1Hint_out) {
        auto isGD = [](const L2TaskBundle& t) { return t.fromA() && t.opcode == TLOp::GrantData; };
        auto isG  = [](const L2TaskBundle& t) { return t.fromA() && t.opcode == TLOp::Grant; };
        auto isMGD = [](const L2TaskBundle& t) { return t.fromA() && t.mergeA && t.aMergeTask.opcode == TLOp::GrantData; };
        auto isMG  = [](const L2TaskBundle& t) { return t.fromA() && t.mergeA && t.aMergeTask.opcode == TLOp::Grant; };
        auto isAAD = [](const L2TaskBundle& t) { return t.fromA() && t.opcode == TLOp::AccessAckData; };
        auto isCBO = [](const L2TaskBundle& t) { return t.fromA() && t.opcode == TLOp::CBOAck; };

        bool mshr_GD_s1  = mshr_s1_valid && (isGD(mshr_s1) || isMGD(mshr_s1));
        bool mshr_G_s1   = mshr_s1_valid && (isG(mshr_s1) || isMG(mshr_s1));
        bool mshr_AAD_s1 = mshr_s1_valid && isAAD(mshr_s1);
        bool mshr_CBO_s1 = mshr_s1_valid && isCBO(mshr_s1);
        bool chn_Rel_s1  = sinkC_s1_valid;

        HintEntry enq_s1{};
        if (mshr_s1_valid && mshr_s1.mergeA) enq_s1.source = mshr_s1.aMergeTask.sourceId;
        else if (mshr_s1_valid)              enq_s1.source = mshr_s1.sourceId;
        else if (sinkC_s1_valid)             enq_s1.source = sinkC_s1.sourceId;
        enq_s1.isKeyword = mshr_s1.mergeA ? mshr_s1.aMergeTask.isKeyword : mshr_s1.isKeyword;
        enq_s1.isGrantData = mshr_GD_s1;
        enq_s1.hasData = mshr_GD_s1 || mshr_AAD_s1;
        bool valid_s1 = mshr_GD_s1 || mshr_G_s1 || mshr_AAD_s1 || mshr_CBO_s1 || chn_Rel_s1;

        bool chn_G_s3   = s3_valid && !s3_task.mshrTask && !need_mshr_s3 && s3_task.fromA() && s3_task.opcode == TLOp::Grant;
        bool chn_GD_s3  = s3_valid && !s3_task.mshrTask && !need_mshr_s3 && s3_task.fromA() && s3_task.opcode == TLOp::GrantData;
        bool chn_AAD_s3 = s3_valid && !s3_task.mshrTask && !need_mshr_s3 && s3_task.fromA() && s3_task.opcode == TLOp::AccessAckData;
        bool enqValid_s3 = chn_G_s3 || chn_GD_s3 || chn_AAD_s3;
        HintEntry enq_s3{s3_task.sourceId, s3_task.isKeyword, chn_GD_s3, chn_GD_s3 || chn_AAD_s3};

        bool hq_deq_valid = !hintQueue.empty();
        HintEntry hq_front = hq_deq_valid ? hintQueue.peekFront() : HintEntry{};
        bool s1q_out_valid = !hint_s1Queue.empty();
        HintEntry s1q_front = s1q_out_valid ? hint_s1Queue.peekFront() : HintEntry{};

        // Slice 0/2 -> dcache ch0 [0x40, 0x64), dualPort=false; Slice 1/3 -> dcache ch1 [0x00, 0x24), dualPort=true
        bool odd_slice = (sliceId & 1u) != 0u;
        l1Hint_out.valid = hq_deq_valid && !(retry_s2 && !s1q_out_valid) && !prevRespWithDataFire.q;
        l1Hint_out.sourceId = odd_slice ? hq_front.source : static_cast<uint8_t>(hq_front.source - 0x40u);
        l1Hint_out.isKeyword = hq_front.isKeyword;
        l1Hint_out.hasData = hq_front.hasData;
        if (odd_slice) {
            l1Hint_out.isDcache = ((hq_front.source >> 6) == 0u) && ((hq_front.source & 0x3Fu) < 0x24u);
            l1Hint_out.dualPort = true;
        } else {
            l1Hint_out.isDcache = ((hq_front.source >> 6) == 1u) && ((hq_front.source & 0x3Fu) < 0x24u);
            l1Hint_out.dualPort = false;
        }

        bool respWithDataFire = l1Hint_out.valid && l1Hint_ready && l1Hint_out.hasData;
        bool hq_deq_ready = l1Hint_ready && !prevRespWithDataFire.q;
        bool hq_deq_fire = hq_deq_valid && hq_deq_ready;

        bool canFlow_s1 = !hq_deq_valid || (hintQueue.count() == 1u && hq_deq_fire);
        bool hq_enq_ready_peek = !hintQueue.full();

        bool drop_s1_valid = s1q_out_valid && !retry_s2;
        bool flow_s1_valid = valid_s1 && canFlow_s1;

        // Priority Arbiter: enq_s3 > drop_s1 > flow_s1
        bool hq_enq_valid = enqValid_s3 || drop_s1_valid || flow_s1_valid;
        HintEntry hq_enq_bits = enqValid_s3 ? enq_s3 : (drop_s1_valid ? s1q_front : enq_s1);
        bool drop_s1_ready = hq_enq_ready_peek && !enqValid_s3;
        bool flow_s1_ready = hq_enq_ready_peek && !enqValid_s3 && !drop_s1_valid;

        bool hq_er = false, hq_dv = false; HintEntry hq_db{};
        hintQueue.evalComb(hq_enq_valid, hq_enq_bits, hq_deq_ready, hq_er, hq_dv, hq_db);

        bool s1q_in_valid = valid_s1 && (!canFlow_s1 || !flow_s1_ready);
        bool s1q_out_ready = drop_s1_ready || retry_s2;
        bool s1q_er = false, s1q_dv = false; HintEntry s1q_db{};
        hint_s1Queue.evalComb(s1q_in_valid, enq_s1, s1q_out_ready, s1q_er, s1q_dv, s1q_db);

        prevRespWithDataFire.d = respWithDataFire;
    }

    void posedge() {
        hintQueue.posedge();
        hint_s1Queue.posedge();
        prevRespWithDataFire.posedge();
    }
};

// =============================================================================
// 1:1 GrantBuffer (GrantBuffer.scala)
// =============================================================================
class L2GrantBuffer {
public:
    struct GrantQueueTask {
        L2TaskBundle task{};
        uint8_t grantid = 0;
    };

    struct InflightGrantEntry {
        bool valid = false;
        uint16_t set = 0;
        uint64_t tag = 0;
    };

    struct GrantBufReg {
        L2TaskBundle task{};
        L2Beat256 data{};
        uint8_t grantid = 0;
    };

    struct PftRespEntry {
        uint64_t tag = 0;
        uint16_t set = 0;
        uint64_t vaddr = 0;
        uint8_t pfSource = 0;
    };

private:
    UncoreQueue<GrantQueueTask, MshrsAll, /*Pipe=*/false, /*Flow=*/false> grantQueue;
    UncoreQueue<L2Beat256, MshrsAll, /*Pipe=*/false, /*Flow=*/false> grantQueueData0;
    UncoreQueue<L2Beat256, MshrsAll, /*Pipe=*/false, /*Flow=*/false> grantQueueData1;
    UncoreQueue<PftRespEntry, 10, /*Pipe=*/false, /*Flow=*/true> pftRespQueue;

    std::array<Reg<InflightGrantEntry>, MshrsAll> inflightGrant{};
    Reg<bool> grantBufValid{false};
    Reg<GrantBufReg> grantBuf{};

public:
    void reset() {
        grantQueue.reset();
        grantQueueData0.reset();
        grantQueueData1.reset();
        pftRespQueue.reset();
        for (auto& g : inflightGrant) g.reset();
        grantBufValid.reset();
        grantBuf.reset();
    }

    [[nodiscard]] std::array<L2GrantStatus, MshrsAll> getGrantStatus() const noexcept {
        std::array<L2GrantStatus, MshrsAll> gs{};
        for (size_t i = 0; i < MshrsAll; ++i) {
            gs[i].valid = inflightGrant[i].q.valid;
            gs[i].set = inflightGrant[i].q.set;
            gs[i].tag = inflightGrant[i].q.tag;
        }
        return gs;
    }

    void computeBlockInfo(const L2EntranceStatus& status_s1,
                          const std::array<L2PipeStatus, 4>& pipeStatus_s2_s5,
                          L2BlockInfo& blockSink, bool& blockMSHR) const noexcept {
        size_t cnt_ac = 0;
        size_t cnt_a = 0;
        for (const auto& s : pipeStatus_s2_s5) {
            if (s.valid && (s.fromA() || s.fromC())) cnt_ac++;
            if (s.valid && s.fromA()) cnt_a++;
        }
        size_t gq_cnt = grantQueue.count();
        size_t inf_cnt = 0;
        bool blockB = false;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (inflightGrant[i].q.valid) {
                inf_cnt++;
                if (inflightGrant[i].q.set == status_s1.b_set &&
                    inflightGrant[i].q.tag == status_s1.b_tag) {
                    blockB = true;
                }
            }
        }
        size_t pft_cnt = pftRespQueue.count();
        bool noSpaceForSinkReq = (cnt_ac + gq_cnt) >= MshrsAll;
        bool noSpaceWaitSinkEForSinkReq = (cnt_a + inf_cnt) >= MshrsAll;
        bool noSpaceForMSHRReq = (cnt_ac + gq_cnt) >= (MshrsAll - 1u);
        bool noSpaceWaitSinkEForMSHRReq = (cnt_a + inf_cnt) >= (MshrsAll - 1u);
        bool noSpaceForSinkPft = (cnt_a + pft_cnt) >= 10u;
        bool noSpaceForMSHRPft = (cnt_a + pft_cnt) >= 9u;

        blockSink.blockA_s1 = noSpaceForSinkReq || noSpaceWaitSinkEForSinkReq || noSpaceForSinkPft;
        blockSink.blockB_s1 = blockB;
        blockSink.blockC_s1 = noSpaceForSinkReq;
        blockSink.blockG_s1 = false;
        blockMSHR = noSpaceForMSHRReq || noSpaceWaitSinkEForMSHRReq || noSpaceForMSHRPft;
    }

    void evalComb(bool d_task_valid, const L2TaskWithData& d_task_bits,
                  bool d_ready, bool e_valid, uint8_t e_sink,
                  bool pft_resp_ready,
                  bool& d_task_ready, bool& e_ready,
                  bool& d_valid, uint8_t& d_opcode, uint8_t& d_param, uint8_t& d_size,
                  uint8_t& d_source, uint8_t& d_sink, bool& d_denied, bool& d_echo_isKeyword,
                  bool& d_corrupt, L2Beat256& d_data,
                  bool& pft_resp_valid, PftRespEntry& pft_resp_bits) {
        d_task_ready = true;
        e_ready = true;

        uint8_t inflight_insertIdx = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (!inflightGrant[i].q.valid) {
                inflight_insertIdx = static_cast<uint8_t>(i);
                break;
            }
        }

        const auto& in_t = d_task_bits.task;
        uint8_t dtaskOpcode = in_t.opcode;

        L2TaskBundle mergeAtask{};
        mergeAtask.channel = in_t.channel;
        mergeAtask.txChannel = in_t.txChannel;
        mergeAtask.off = in_t.aMergeTask.off;
        mergeAtask.alias = in_t.aMergeTask.alias;
        mergeAtask.opcode = in_t.aMergeTask.opcode;
        mergeAtask.param = in_t.aMergeTask.param;
        mergeAtask.sourceId = in_t.aMergeTask.sourceId;
        mergeAtask.meta = in_t.aMergeTask.meta;
        mergeAtask.set = in_t.set;
        mergeAtask.tag = in_t.tag;
        mergeAtask.vaddr = in_t.vaddr;
        mergeAtask.isKeyword = in_t.aMergeTask.isKeyword;
        mergeAtask.size = in_t.size;
        mergeAtask.bufIdx = in_t.bufIdx;
        mergeAtask.needProbeAckData = in_t.needProbeAckData;
        mergeAtask.denied = in_t.denied;
        mergeAtask.corrupt = in_t.corrupt || in_t.denied;
        mergeAtask.mshrTask = in_t.mshrTask;
        mergeAtask.mshrId = in_t.mshrId;
        mergeAtask.aliasTask = in_t.aliasTask;
        mergeAtask.dirty = in_t.dirty;
        mergeAtask.way = in_t.way;
        mergeAtask.metaWen = in_t.metaWen;
        mergeAtask.tagWen = in_t.tagWen;
        mergeAtask.dsWen = in_t.dsWen;
        mergeAtask.wayMask = in_t.wayMask;
        mergeAtask.replTask = in_t.replTask;
        mergeAtask.reqSource = in_t.reqSource;

        bool gq_enq_valid = d_task_valid && (dtaskOpcode != TLOp::HintAck || in_t.mergeA);
        GrantQueueTask gq_enq{};
        gq_enq.task = in_t.mergeA ? mergeAtask : in_t;
        gq_enq.task.isKeyword = in_t.mergeA ? mergeAtask.isKeyword : in_t.isKeyword;
        gq_enq.grantid = inflight_insertIdx;

        bool gq_deq_ready = d_ready && !grantBufValid.q;
        bool gq_er = false, d0_er = false, d1_er = false;
        bool deqValid = false, d0_dv = false, d1_dv = false;
        GrantQueueTask deqEntry{};
        L2Beat256 deqBeat0{}, deqBeat1{};

        grantQueue.evalComb(gq_enq_valid, gq_enq, gq_deq_ready, gq_er, deqValid, deqEntry);
        grantQueueData0.evalComb(gq_enq_valid, d_task_bits.data.beats[0], gq_deq_ready, d0_er, d0_dv, deqBeat0);
        grantQueueData1.evalComb(gq_enq_valid, d_task_bits.data.beats[1], gq_deq_ready, d1_er, d1_dv, deqBeat1);

        bool pft_enq_v = d_task_valid && (dtaskOpcode == TLOp::HintAck) && in_t.fromL2pft;
        PftRespEntry pft_enq{in_t.tag, in_t.set, in_t.vaddr, in_t.reqSource};
        bool pft_er = false;
        pftRespQueue.evalComb(pft_enq_v, pft_enq, pft_resp_ready, pft_er, pft_resp_valid, pft_resp_bits);

        const L2TaskBundle& deqTask = deqEntry.task;
        uint8_t deqId = deqEntry.grantid;

        d_valid = grantBufValid.q || deqValid;
        if (grantBufValid.q) {
            const auto& bt = grantBuf.q.task;
            d_opcode = bt.opcode;
            d_param = bt.param;
            d_size = 6u;
            d_source = bt.sourceId;
            d_sink = grantBuf.q.grantid;
            d_denied = bt.denied;
            d_corrupt = bt.corrupt || bt.denied;
            d_echo_isKeyword = bt.isKeyword;
            d_data = grantBuf.q.data;
        } else {
            d_opcode = deqTask.opcode;
            d_param = deqTask.param;
            d_size = 6u;
            d_source = deqTask.sourceId;
            d_sink = deqId;
            d_denied = deqTask.denied;
            d_corrupt = deqTask.corrupt || deqTask.denied;
            d_echo_isKeyword = deqTask.isKeyword;
            d_data = deqTask.isKeyword ? deqBeat1 : deqBeat0;
        }

        GrantBufReg next_gb = grantBuf.q;
        bool next_gb_valid = grantBufValid.q;
        if (grantBufValid.q && d_ready) {
            next_gb_valid = false;
        }
        if (deqValid && d_ready && !grantBufValid.q && ((deqTask.opcode & 1u) != 0u)) {
            next_gb_valid = true;
            next_gb.task = deqTask;
            next_gb.data = deqTask.isKeyword ? deqBeat0 : deqBeat1;
            next_gb.grantid = deqId;
        }
        grantBufValid.d = next_gb_valid;
        grantBuf.d = next_gb;

        bool alloc_inflight = d_task_valid &&
            (dtaskOpcode == TLOp::Grant || dtaskOpcode == TLOp::GrantData || in_t.mergeA);
        for (size_t i = 0; i < MshrsAll; ++i) {
            InflightGrantEntry ne = inflightGrant[i].q;
            if (alloc_inflight && inflight_insertIdx == i) {
                ne.valid = true;
                ne.set = in_t.set;
                ne.tag = in_t.tag;
            }
            if (e_valid && (e_sink & 0xFu) == i) {
                ne.valid = false;
            }
            inflightGrant[i].d = ne;
        }
    }

    void posedge() {
        grantQueue.posedge();
        grantQueueData0.posedge();
        grantQueueData1.posedge();
        pftRespQueue.posedge();
        for (auto& g : inflightGrant) g.posedge();
        grantBufValid.posedge();
        grantBuf.posedge();
    }
};

// =============================================================================
// 1:1 TXREQ, TXRSP, TXDAT, RXSNP, RXRSP, RXDAT
// =============================================================================
class L2TXREQ {
private:
    UncoreQueue<chi::ChiReqFull, MshrsAll, /*Pipe=*/false, /*Flow=*/false> queue;

public:
    void reset() { queue.reset(); }

    void computeBlock(const std::array<L2PipeStatus, 5>& pipeStatus_s1_s5,
                      bool& blockMSHR) const noexcept {
        // TXREQ.sv:103: count s1..s4 mshrTask&&toTXREQ + 1 - (s1.valid && !(s1.mshrTask && s1.toTXREQ)) + queue.count
        size_t cnt_mshr_txreq = 0;
        for (size_t i = 0; i < 4; ++i) {
            if (pipeStatus_s1_s5[i].valid && pipeStatus_s1_s5[i].mshrTask && pipeStatus_s1_s5[i].toTXREQ()) {
                cnt_mshr_txreq++;
            }
        }
        size_t sub = (pipeStatus_s1_s5[0].valid &&
                      !(pipeStatus_s1_s5[0].mshrTask && pipeStatus_s1_s5[0].toTXREQ())) ? 1u : 0u;
        size_t inflightCnt = (cnt_mshr_txreq + 1u - sub) + queue.count();
        blockMSHR = (inflightCnt >= MshrsAll);
    }

    void evalComb(uint8_t sliceId,
                  bool pipeReq_valid, const chi::ChiReqFull& pipeReq_bits,
                  bool mshrReq_valid, const chi::ChiReqFull& mshrReq_bits,
                  const std::array<L2PipeStatus, 5>& pipeStatus_s1_s5,
                  bool out_ready,
                  bool& pipeReq_ready, bool& mshrReq_ready,
                  bool& out_valid, chi::ChiReqFull& out_bits) {
        bool noSpaceForMSHR = false;
        computeBlock(pipeStatus_s1_s5, noSpaceForMSHR);
        pipeReq_ready = true;
        mshrReq_ready = !pipeReq_valid && !noSpaceForMSHR;

        bool enq_valid = pipeReq_valid || (mshrReq_valid && !noSpaceForMSHR);
        chi::ChiReqFull enq_bits = pipeReq_valid ? pipeReq_bits : mshrReq_bits;
        if (pipeReq_valid) {
            enq_bits.qos = 0xEu;
            enq_bits.snpAttr = true;
            enq_bits.order = 0u;
        }
        bool er = false;
        chi::ChiReqFull deq_bits{};
        queue.evalComb(enq_valid, enq_bits, out_ready, er, out_valid, deq_bits);
        out_bits = deq_bits;
        out_bits.tgtID = 0u;
        out_bits.size = 6u;
        out_bits.addr = restoreFullAddress(deq_bits.addr, sliceId);
    }

    void posedge() { queue.posedge(); }
};

class L2TXRSP {
private:
    UncoreQueue<chi::ChiRspFull, MshrsAll, /*Pipe=*/false, /*Flow=*/false> queue;

public:
    void reset() { queue.reset(); }

    void computeBlock(const std::array<L2PipeStatus, 5>& pipeStatus_s1_s5,
                      bool& blockSinkB, bool& blockMSHR) const noexcept {
        size_t cnt = queue.count();
        for (size_t i = 3; i < 5; ++i) {
            const auto& s = pipeStatus_s1_s5[i];
            if (s.valid && s.toTXRSP() && (s.fromB() || s.mshrTask)) cnt++;
        }
        for (size_t i = 1; i < 3; ++i) {
            const auto& s = pipeStatus_s1_s5[i];
            if (s.valid && (s.mshrTask ? s.toTXRSP() : s.fromB())) cnt++;
        }
        blockSinkB = (cnt >= MshrsAll);
        blockMSHR = (cnt >= (MshrsAll - 2u));
    }

    static chi::ChiRspFull taskToCHIRSP(const L2TaskBundle& task) noexcept {
        chi::ChiRspFull rsp{};
        rsp.tgtID = task.tgtID;
        rsp.srcID = task.srcID;
        rsp.txnID = task.txnID;
        rsp.dbID = task.dbID;
        rsp.pCrdType = task.pCrdType;
        rsp.opcode = task.chiOpcode;
        rsp.resp = task.resp;
        rsp.fwdState = task.fwdState;
        rsp.traceTag = task.traceTag;
        rsp.respErr = task.denied ? chi::RespErr::NDERR : chi::RespErr::OK;
        return rsp;
    }

    void evalComb(bool pipeRsp_valid, const L2TaskBundle& pipeRsp_bits,
                  bool mshrRsp_valid, const chi::ChiRspFull& mshrRsp_bits,
                  const std::array<L2PipeStatus, 5>& pipeStatus_s1_s5,
                  bool out_ready,
                  bool& pipeRsp_ready, bool& mshrRsp_ready,
                  bool& out_valid, chi::ChiRspFull& out_bits) {
        bool noSpaceB = false, noSpaceMSHR = false;
        computeBlock(pipeStatus_s1_s5, noSpaceB, noSpaceMSHR);
        pipeRsp_ready = true;
        mshrRsp_ready = !pipeRsp_valid && !noSpaceB && !noSpaceMSHR;

        bool enq_valid = pipeRsp_valid || (mshrRsp_valid && !noSpaceB && !noSpaceMSHR);
        chi::ChiRspFull enq_bits = pipeRsp_valid ? taskToCHIRSP(pipeRsp_bits) : mshrRsp_bits;
        bool er = false;
        queue.evalComb(enq_valid, enq_bits, out_ready, er, out_valid, out_bits);
    }

    void posedge() { queue.posedge(); }
};

class L2TXDAT {
private:
    UncoreQueue<L2TaskBundle, MshrsAll, /*Pipe=*/false, /*Flow=*/true> queue;
    UncoreQueue<L2Beat256, MshrsAll, /*Pipe=*/false, /*Flow=*/true> queueData0;
    UncoreQueue<L2Beat256, MshrsAll, /*Pipe=*/false, /*Flow=*/true> queueData1;
    Reg<uint8_t> beatValids{0}; // 2-bit mask
    Reg<L2TaskWithData> taskR{};

public:
    void reset() {
        queue.reset();
        queueData0.reset();
        queueData1.reset();
        beatValids.reset();
        taskR.reset();
    }

    void computeBlock(const std::array<L2PipeStatus, 5>& pipeStatus_s1_s5,
                      bool& blockSinkB, bool& blockMSHR) const noexcept {
        size_t cnt = queue.count();
        for (size_t i = 3; i < 5; ++i) {
            const auto& s = pipeStatus_s1_s5[i];
            if (s.valid && s.toTXDAT() && (s.fromB() || s.mshrTask)) cnt++;
        }
        for (size_t i = 1; i < 3; ++i) {
            const auto& s = pipeStatus_s1_s5[i];
            if (s.valid && (s.mshrTask ? s.toTXDAT() : s.fromB())) cnt++;
        }
        blockSinkB = (cnt >= MshrsAll);
        blockMSHR = (cnt >= (MshrsAll - 2u));
    }

    void evalComb(bool in_valid, const L2TaskWithData& in_bits,
                  bool out_ready,
                  bool& in_ready, bool& out_valid, chi::ChiDatFull& out_bits) {
        bool taskValid = (beatValids.q != 0u);
        bool dequeueReady = !taskValid;

        bool q_er = false, d0_er = false, d1_er = false;
        bool q_dv = false, d0_dv = false, d1_dv = false;
        L2TaskBundle q_db{};
        L2Beat256 d0_db{}, d1_db{};
        queue.evalComb(in_valid, in_bits.task, dequeueReady, q_er, q_dv, q_db);
        queueData0.evalComb(in_valid, in_bits.data.beats[0], dequeueReady, d0_er, d0_dv, d0_db);
        queueData1.evalComb(in_valid, in_bits.data.beats[1], dequeueReady, d1_er, d1_dv, d1_db);
        in_ready = q_er;

        uint8_t beatsOH = beatValids.q;
        uint8_t selOH = static_cast<uint8_t>(maskToOH64(beatsOH));
        const L2Beat256& selBeat = (selOH & 1u) ? taskR.q.data.beats[0] : taskR.q.data.beats[1];
        uint8_t next_beatsOH = static_cast<uint8_t>(beatsOH & (~selOH));

        out_valid = taskValid;
        out_bits = chi::ChiDatFull{};
        const auto& t = taskR.q.task;
        out_bits.tgtID = t.tgtID;
        out_bits.srcID = t.srcID;
        out_bits.txnID = t.txnID;
        out_bits.homeNID = t.homeNID;
        out_bits.dbID = t.dbID;
        out_bits.opcode = t.chiOpcode;
        out_bits.resp = t.resp;
        out_bits.dataSource = t.fwdState & 0x7u;
        out_bits.be = 0xFFFFFFFFu;
        out_bits.data = selBeat.words;
        // beatsOH == 3 (0b11, first beat) -> dataID = 0b00; beatsOH == 2 (0b10, second beat) -> dataID = 0b10
        out_bits.dataID = (beatsOH == 0x2u) ? 0x2u : 0x0u;
        out_bits.traceTag = t.traceTag;
        out_bits.respErr = t.corrupt ? chi::RespErr::DERR : chi::RespErr::OK;
        out_bits.dataCheck = chi::computeOddParityCheck32(out_bits.data);
        out_bits.poison = t.corrupt ? 0xFu : 0x0u;

        uint8_t next_bv = beatValids.q;
        L2TaskWithData next_tr = taskR.q;
        if (q_dv && dequeueReady) {
            next_bv = 0x3u;
            next_tr.task = q_db;
            next_tr.data.beats[0] = d0_db;
            next_tr.data.beats[1] = d1_db;
        } else if (out_valid && out_ready) {
            next_bv = next_beatsOH;
        }
        beatValids.d = next_bv;
        taskR.d = next_tr;
    }

    void posedge() {
        queue.posedge();
        queueData0.posedge();
        queueData1.posedge();
        beatValids.posedge();
        taskR.posedge();
    }
};

class L2RXSNP {
private:
    UncoreQueue<chi::ChiSnpFull, 2, /*Pipe=*/false, /*Flow=*/false> queue;
    std::array<Reg<bool>, MshrsAll> w_replResp_d1{};

public:
    void reset() {
        queue.reset();
        for (auto& r : w_replResp_d1) r.reset();
    }

    void evalComb(bool rxsnp_valid, const chi::ChiSnpFull& rxsnp_bits,
                  bool task_ready, const std::array<L2MSHRInfo, MshrsAll>& msInfo,
                  bool& rxsnp_ready, bool& task_valid, L2TaskBundle& task_bits) {
        bool q_dv = !queue.empty();
        chi::ChiSnpFull snp = q_dv ? queue.peekFront() : chi::ChiSnpFull{};

        uint64_t snpFullAddr = (snp.addr << 3);
        uint64_t t_tag = 0; uint16_t t_set = 0; uint8_t t_off = 0;
        parseSliceAddress(snpFullAddr, t_tag, t_set, t_off);

        uint16_t reqBlockMask = 0;
        uint16_t cmoBlockMask = 0;
        uint16_t replBlockMask = 0;
        uint16_t replNestMask = 0;
        uint16_t relToInvalMask = 0;
        uint16_t relToCleanMask = 0;
        uint16_t replDataMask = 0;

        for (size_t i = 0; i < MshrsAll; ++i) {
            const auto& s = msInfo[i];
            w_replResp_d1[i].d = s.w_replResp;
            if (s.valid && s.set == t_set && s.reqTag == t_tag &&
                (s.w_grantfirst || (s.aliasTask && !s.w_rprobeacklast)) &&
                (s.blockRefill || s.w_releaseack) && !s.willFree) {
                reqBlockMask |= static_cast<uint16_t>(1u << i);
            }
            if (s.valid && s.dirHit && MetaState::isValid(s.meta.state) &&
                !s.s_cmoresp && (!s.s_release || !s.w_rprobeacklast || !s.s_cmometaw) && !s.willFree) {
                cmoBlockMask |= static_cast<uint16_t>(1u << i);
            }
            if (s.valid && s.set == t_set && s.metaTag == t_tag && !s.dirHit && MetaState::isValid(s.meta.state) &&
                s.s_cmoresp && s.w_replResp && (!s.w_rprobeacklast || s.w_releaseack || !w_replResp_d1[i].q) &&
                !s.willFree) {
                replBlockMask |= static_cast<uint16_t>(1u << i);
            }
            if (s.valid && s.set == t_set && s.metaTag == t_tag &&
                (!s.dirHit || !s.s_cmoresp) && s.meta.state != MetaState::INVALID &&
                w_replResp_d1[i].q && s.w_rprobeacklast && !s.w_releaseack) {
                uint16_t bit = static_cast<uint16_t>(1u << i);
                replNestMask |= bit;
                if (!s.releaseToClean) relToInvalMask |= bit;
                else relToCleanMask |= bit;
            }
            if (s.replaceData) replDataMask |= static_cast<uint16_t>(1u << i);
        }

        L2MetaEntry nestMeta{};
        for (size_t i = 0; i < MshrsAll; ++i) {
            if ((replNestMask >> i) & 1u) {
                const auto& m = msInfo[i].meta;
                nestMeta.dirty |= m.dirty;
                nestMeta.state |= m.state;
                nestMeta.clients |= m.clients;
                nestMeta.alias |= m.alias;
                nestMeta.prefetch |= m.prefetch;
                nestMeta.prefetchSrc |= m.prefetchSrc;
                nestMeta.accessed |= m.accessed;
                nestMeta.tagErr |= m.tagErr;
                nestMeta.dataErr |= m.dataErr;
            }
        }

        bool stall = (reqBlockMask != 0u) || (replBlockMask != 0u) || (cmoBlockMask != 0u);
        bool q_deq_ready = task_ready && !stall;
        bool q_dv_out = false;
        chi::ChiSnpFull q_db{};
        queue.evalComb(rxsnp_valid, rxsnp_bits, q_deq_ready, rxsnp_ready, q_dv_out, q_db);

        task_valid = q_dv && !stall;
        task_bits = L2TaskBundle{};
        task_bits.channel = 0x2u;
        task_bits.tag = t_tag;
        task_bits.set = t_set;
        task_bits.off = t_off;
        task_bits.size = 6u;
        task_bits.wayMask = 0xFFu;
        task_bits.snpHitRelease = (replNestMask != 0u);
        task_bits.snpHitReleaseToInval = (relToInvalMask != 0u);
        task_bits.snpHitReleaseToClean = (relToCleanMask != 0u);
        task_bits.snpHitReleaseWithData = ((replNestMask & replDataMask) != 0u);
        task_bits.snpHitReleaseIdx = static_cast<uint8_t>(ohToUInt64(maskToOH64(replNestMask), MshrsAll));
        task_bits.snpHitReleaseMeta = nestMeta;
        task_bits.srcID = snp.srcID;
        task_bits.txnID = snp.txnID;
        task_bits.fwdNID = snp.fwdNID;
        task_bits.fwdTxnID = snp.fwdTxnID;
        task_bits.chiOpcode = snp.opcode;
        task_bits.retToSrc = snp.retToSrc;
        task_bits.traceTag = snp.traceTag;
    }

    void posedge() {
        queue.posedge();
        for (auto& r : w_replResp_d1) r.posedge();
    }
};

inline void evalL2RXRSP(bool valid, const chi::ChiRspFull& bits, bool& ready_out, L2RespBundle& resp_out) noexcept {
    ready_out = true;
    resp_out = L2RespBundle{};
    resp_out.valid = valid;
    resp_out.mshrId = static_cast<uint8_t>(bits.txnID & 0xFu);
    resp_out.respInfo.chiOpcode = bits.opcode;
    resp_out.respInfo.txnID = bits.txnID;
    resp_out.respInfo.srcID = bits.srcID;
    resp_out.respInfo.dbID = bits.dbID;
    resp_out.respInfo.resp = bits.resp;
    resp_out.respInfo.pCrdType = bits.pCrdType;
    resp_out.respInfo.respErr = bits.respErr;
    resp_out.respInfo.last = true;
    resp_out.respInfo.traceTag = bits.traceTag;
}

inline void evalL2RXDAT(bool valid, const chi::ChiDatFull& bits,
                        bool& ready_out, L2RespBundle& resp_out, L2BufWrite& refillBufWrite_out) noexcept {
    ready_out = true;
    bool first = (bits.dataID == 0x0u);
    bool last  = (bits.dataID == 0x2u);
    bool dataCheckErr = chi::hasOddParityError32(bits.data, bits.dataCheck);
    bool poison = (bits.poison != 0u);

    refillBufWrite_out = L2BufWrite{};
    refillBufWrite_out.valid = valid;
    refillBufWrite_out.id = static_cast<uint8_t>(bits.txnID & 0xFu);
    refillBufWrite_out.data.beats[0].words = bits.data;
    refillBufWrite_out.data.beats[1].words = bits.data;
    refillBufWrite_out.beatMask = static_cast<uint8_t>((last ? 2u : 0u) | (first ? 1u : 0u));

    resp_out = L2RespBundle{};
    resp_out.valid = (first || last) && valid;
    resp_out.mshrId = static_cast<uint8_t>(bits.txnID & 0xFu);
    resp_out.respInfo.last = last;
    resp_out.respInfo.chiOpcode = bits.opcode;
    resp_out.respInfo.txnID = bits.txnID;
    resp_out.respInfo.srcID = bits.srcID;
    resp_out.respInfo.homeNID = bits.homeNID;
    resp_out.respInfo.dbID = bits.dbID;
    resp_out.respInfo.resp = bits.resp;
    resp_out.respInfo.respErr = bits.respErr;
    resp_out.respInfo.traceTag = bits.traceTag;
    resp_out.respInfo.denied = (bits.respErr == chi::RespErr::NDERR);
    resp_out.respInfo.corrupt = (bits.respErr == chi::RespErr::DERR) ||
                                (bits.respErr == chi::RespErr::NDERR) || dataCheckErr || poison;
}


// =============================================================================
// 1:1 MSHR & MSHRCtl (MSHR.scala & MSHRCtl.scala)
// =============================================================================
template <typename T>
struct L2RawSlot {
    static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);
    union {
        T v;
    };
    L2RawSlot() noexcept {}
    ~L2RawSlot() noexcept {}
};

template <typename T, size_t N>
struct L2RawArray {
    static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);
    union Slot {
        T v;
        Slot() noexcept {}
        ~Slot() noexcept {}
    };
    std::array<Slot, N> slots;
    T& operator[](size_t i) noexcept { return slots[i].v; }
    const T& operator[](size_t i) const noexcept { return slots[i].v; }
};

class L2MSHR {
public:
    struct StatusOut {
        bool valid = false;
        uint8_t channel = 0;
        uint16_t set = 0;
        uint64_t reqTag = 0;
        uint64_t metaTag = 0;
        bool needsRepl = false;
        bool w_c_resp = false;
        bool w_d_resp = false;
        bool will_free = false;
        uint8_t reqSource = 0;
    };

private:
    Reg<bool> req_valid{false};
    Reg<L2TaskBundle> req{};
    Reg<L2DirResult> dirResult{};
    Reg<L2FSMState> state{};

    Reg<bool> gotT{false};
    Reg<bool> gotDirty{false};
    Reg<bool> gotGrantData{false};
    Reg<bool> probeDirty{false};
    Reg<bool> releaseDirty{false};
    Reg<uint8_t> beatCnt{0};

    Reg<uint8_t> req_released_chiOpcode{0};
    Reg<bool> req_released_likelyShared{false};

    Reg<uint8_t> retryTimes{0};
    Reg<uint8_t> backoffTimer{0};

    Reg<uint16_t> tgtid_rcompack{0};
    Reg<uint16_t> txnid_rcompack{0};
    Reg<uint16_t> tgtid_wcompack{0};
    Reg<uint16_t> txnid_wcompack{0};
    Reg<bool> cbWrDataTraceTag{false};

    Reg<uint16_t> srcid_retryack{0};
    Reg<uint8_t> pcrdtype{0};
    Reg<bool> gotRetryAck{false};
    Reg<bool> gotPCrdGrant{false};

    Reg<bool> denied{false};
    Reg<bool> corrupt{false};

    Reg<bool> mergeA{false};
    RegEnable<L2TaskBundle> merge_task{};

    Reg<bool> releaseNotSent_d1{false};
    Reg<bool> releaseNotSent_d2{false};
    bool dirty_d_ = false;

    void rollbackD() noexcept {
        req_valid.d = req_valid.q;
        req.d = req.q;
        dirResult.d = dirResult.q;
        state.d = state.q;
        gotT.d = gotT.q;
        gotDirty.d = gotDirty.q;
        gotGrantData.d = gotGrantData.q;
        probeDirty.d = probeDirty.q;
        releaseDirty.d = releaseDirty.q;
        beatCnt.d = beatCnt.q;
        req_released_chiOpcode.d = req_released_chiOpcode.q;
        req_released_likelyShared.d = req_released_likelyShared.q;
        retryTimes.d = retryTimes.q;
        backoffTimer.d = backoffTimer.q;
        tgtid_rcompack.d = tgtid_rcompack.q;
        txnid_rcompack.d = txnid_rcompack.q;
        tgtid_wcompack.d = tgtid_wcompack.q;
        txnid_wcompack.d = txnid_wcompack.q;
        cbWrDataTraceTag.d = cbWrDataTraceTag.q;
        srcid_retryack.d = srcid_retryack.q;
        pcrdtype.d = pcrdtype.q;
        gotRetryAck.d = gotRetryAck.q;
        gotPCrdGrant.d = gotPCrdGrant.q;
        denied.d = denied.q;
        corrupt.d = corrupt.q;
        mergeA.d = mergeA.q;
        merge_task.d = merge_task.q;
        merge_task.en = false;
        releaseNotSent_d1.d = releaseNotSent_d1.q;
        releaseNotSent_d2.d = releaseNotSent_d2.q;
    }

    static uint8_t metaStateToChi(uint8_t st) noexcept {
        if (st == MetaState::INVALID) return chi::CohState::I;
        if (st == MetaState::BRANCH)  return chi::CohState::SC;
        return chi::CohState::UC;
    }

public:
    void reset() {
        req_valid.reset();
        req.reset();
        dirResult.reset();
        state.reset();
        gotT.reset();
        gotDirty.reset();
        gotGrantData.reset();
        probeDirty.reset();
        releaseDirty.reset();
        beatCnt.reset();
        req_released_chiOpcode.reset();
        req_released_likelyShared.reset();
        retryTimes.reset();
        backoffTimer.reset();
        tgtid_rcompack.reset();
        txnid_rcompack.reset();
        tgtid_wcompack.reset();
        txnid_wcompack.reset();
        cbWrDataTraceTag.reset();
        srcid_retryack.reset();
        pcrdtype.reset();
        gotRetryAck.reset();
        gotPCrdGrant.reset();
        denied.reset();
        corrupt.reset();
        mergeA.reset();
        merge_task.reset();
        releaseNotSent_d1.reset();
        releaseNotSent_d2.reset();
        dirty_d_ = false;
    }

    [[nodiscard]] StatusOut computeStatus() const noexcept {
        if (!req_valid.q) {
            return StatusOut{};
        }
        StatusOut st{};
        const auto& s = state.q;
        bool no_schedule = s.s_acquire && s.s_rprobe && s.s_pprobe && s.s_release &&
                           s.s_probeack && s.s_refill && s.s_retry && s.s_cmoresp &&
                           s.s_cmometaw && s.s_rcompack && s.s_wcompack &&
                           s.s_cbwrdata && s.s_reissue && s.s_dct;
        bool no_wait = s.w_rprobeacklast && s.w_pprobeacklast && s.w_grantlast &&
                       s.w_grant && s.w_releaseack && s.w_replResp;
        st.valid = req_valid.q;
        st.channel = req.q.channel;
        st.set = req.q.set;
        st.reqTag = req.q.tag;
        st.metaTag = dirResult.q.tag;
        st.needsRepl = !s.s_release;
        st.w_c_resp = !s.w_rprobeacklast || !s.w_pprobeacklast;
        st.w_d_resp = !s.w_grantlast || !s.w_grant || !s.w_releaseack;
        st.will_free = no_schedule && no_wait;
        st.reqSource = req.q.reqSource;
        return st;
    }

    [[nodiscard]] L2MSHRInfo computeMSHRInfo() const noexcept {
        if (!req_valid.q) {
            L2MSHRInfo info{};
            info.blockRefill = !state.q.s_release || releaseNotSent_d1.q || releaseNotSent_d2.q;
            info.w_replResp = state.q.w_replResp;
            return info;
        }
        L2MSHRInfo info{};
        const auto& r = req.q;
        const auto& dr = dirResult.q;
        const auto& m = dr.meta;
        const auto& s = state.q;
        StatusOut st = computeStatus();

        bool req_acquire = (r.opcode == TLOp::AcquireBlock && r.fromA()) || (r.opcode == TLOp::AcquirePerm);
        bool req_prefetch = (r.opcode == TLOp::Hint);
        bool req_cboClean = r.fromA() && (r.opcode == TLOp::CBOClean);
        bool req_cboFlush = r.fromA() && (r.opcode == TLOp::CBOFlush);
        bool req_cboInval = r.fromA() && (r.opcode == TLOp::CBOInval);
        bool isWriteBackFull = !req_cboClean && !req_cboInval && MetaState::isT(m.state) && m.dirty;
        bool isWriteEvictOrEvict = !req_cboFlush && !req_cboInval && !req_cboClean && !isWriteBackFull;

        bool releaseNotSent = !s.s_release;
        info.valid = req_valid.q;
        info.channel = r.channel;
        info.set = r.set;
        info.way = dr.way;
        info.reqTag = r.tag;
        info.metaTag = dr.tag;
        info.meta = m;
        info.reqSource = r.reqSource;
        info.aliasTask = r.aliasTask;
        info.needRelease = !s.w_releaseack;
        info.blockRefill = releaseNotSent || releaseNotSent_d1.q || releaseNotSent_d2.q;
        info.dirHit = dr.hit;
        info.willFree = st.will_free;
        info.isAcqOrPrefetch = req_acquire || req_prefetch;
        info.isPrefetch = req_prefetch;
        info.param = r.param;
        info.mergeA = mergeA.q;
        info.w_grantfirst = s.w_grantfirst;
        info.w_grantlast = s.w_grantlast;
        info.w_grant = s.w_grant;
        info.s_release = s.s_release;
        info.s_refill = s.s_refill;
        info.s_cmoresp = s.s_cmoresp;
        info.s_cmometaw = s.s_cmometaw;
        info.w_releaseack = s.w_releaseack;
        info.w_replResp = s.w_replResp;
        info.w_rprobeacklast = s.w_rprobeacklast;
        info.replaceData = (MetaState::isT(m.state) && m.dirty) || isWriteEvictOrEvict;
        info.releaseToClean = req_cboClean;
        return info;
    }

    [[nodiscard]] L2PCrdQuery computePCrdQuery() const noexcept {
        L2PCrdQuery q{};
        q.valid = gotRetryAck.q && !gotPCrdGrant.q;
        q.pCrdType = pcrdtype.q;
        q.srcID = srcid_retryack.q;
        return q;
    }

    void computeTasks(uint8_t id,
                      bool& txreq_valid, chi::ChiReqFull& txreq_bits,
                      bool& txrsp_valid, chi::ChiRspFull& txrsp_bits,
                      bool& source_b_valid, L2SourceBReq& source_b_bits,
                      bool& mp_valid, L2TaskBundle& mp_bits,
                      bool& rcompack_valid_out, bool& wcompack_valid_out,
                      bool& mp_grant_valid_out, bool& mp_release_valid_out,
                      bool& mp_cbwrdata_valid_out, bool& mp_probeack_valid_out,
                      bool& mp_dct_valid_out, bool& mp_cmometaw_valid_out,
                      bool& isEvict_out, bool& isWriteEvictOrEvict_out,
                      bool& pending_grant_valid_out) const noexcept {
        if (!req_valid.q) {
            txreq_valid = txrsp_valid = source_b_valid = mp_valid = false;
            rcompack_valid_out = wcompack_valid_out = false;
            mp_grant_valid_out = mp_release_valid_out = mp_cbwrdata_valid_out = false;
            mp_probeack_valid_out = mp_dct_valid_out = mp_cmometaw_valid_out = false;
            isEvict_out = isWriteEvictOrEvict_out = pending_grant_valid_out = false;
            return;
        }
        const auto& r = req.q;
        const auto& dr = dirResult.q;
        const auto& m = dr.meta;
        const auto& s = state.q;

        bool meta_pft = m.prefetch;
        bool meta_no_client = (m.clients == 0u);
        bool req_needT = MetaState::needT(r.opcode, r.param);
        bool req_acquire = (r.opcode == TLOp::AcquireBlock && r.fromA()) || (r.opcode == TLOp::AcquirePerm);
        bool req_acquirePerm = (r.opcode == TLOp::AcquirePerm);
        bool req_get = (r.opcode == TLOp::Get);
        bool req_prefetch = (r.opcode == TLOp::Hint);
        uint8_t req_chiOp = r.chiOpcode;
        bool snpToN = chi::isSnpToN(req_chiOp);
        bool snpToB = chi::isSnpToB(req_chiOp);

        bool req_cboClean = r.fromA() && (r.opcode == TLOp::CBOClean);
        bool req_cboFlush = r.fromA() && (r.opcode == TLOp::CBOFlush);
        bool req_cboInval = r.fromA() && (r.opcode == TLOp::CBOInval);
        bool cmo_cbo = req_cboClean || req_cboFlush || req_cboInval;

        bool tagErr = m.tagErr;
        uint8_t metaChi = metaStateToChi(m.state);

        bool hitDirty = dr.hit && m.dirty;
        bool hitWriteBack = r.snpHitRelease && r.snpHitReleaseWithData && r.snpHitReleaseMeta.dirty && r.snpHitReleaseToInval;
        bool hitWriteClean = r.snpHitRelease && r.snpHitReleaseWithData && r.snpHitReleaseMeta.dirty && r.snpHitReleaseToClean;
        bool hitWriteEvict = r.snpHitRelease && r.snpHitReleaseWithData && !r.snpHitReleaseMeta.dirty;
        bool hitWriteX = hitWriteBack || hitWriteClean || hitWriteEvict;
        bool hitWriteDirty = hitWriteBack || hitWriteClean;
        bool hitDirtyOrWriteDirty = hitDirty || hitWriteDirty;

        bool doRespData_dirty = hitDirtyOrWriteDirty && (
            req_chiOp == chi::SnpOp::SnpOnce || snpToB ||
            req_chiOp == chi::SnpOp::SnpUnique || req_chiOp == chi::SnpOp::SnpUniqueStash ||
            req_chiOp == chi::SnpOp::SnpCleanShared || req_chiOp == chi::SnpOp::SnpCleanInvalid ||
            req_chiOp == chi::SnpOp::SnpPreferUnique);
        bool doRespData_retToSrc_fwd = r.retToSrc && chi::isSnpToBFwd(req_chiOp);
        bool doRespData_retToSrc_nonFwd = r.retToSrc && dr.hit && (m.state == MetaState::BRANCH) &&
            (chi::isSnpToBNonFwd(req_chiOp) || chi::isSnpToNNonFwd(req_chiOp) || req_chiOp == chi::SnpOp::SnpOnce);
        bool doRespData_once = ((hitWriteBack || hitWriteClean) && req_chiOp == chi::SnpOp::SnpOnceFwd) ||
            (((dr.hit && !m.dirty && m.state != MetaState::BRANCH) || hitWriteEvict) && req_chiOp == chi::SnpOp::SnpOnce);
        bool doRespData = (doRespData_dirty || doRespData_retToSrc_fwd || doRespData_retToSrc_nonFwd || doRespData_once) && !tagErr;

        bool doFwd = chi::isSnpXFwd(req_chiOp) && dr.hit;
        bool doFwdHitRelease = chi::isSnpXFwd(req_chiOp) && hitWriteX;

        bool promoteT_normal = dr.hit && meta_no_client && (m.state == MetaState::TIP);
        bool promoteT_L3 = !dr.hit && gotT.q;
        bool promoteT_alias = dr.hit && r.aliasTask && (m.state == MetaState::TRUNK || m.state == MetaState::TIP);
        bool req_promoteT = (req_acquire || req_get || req_prefetch) && (promoteT_normal || promoteT_L3 || promoteT_alias);

        bool release_valid1_cmo = !s.s_release && s.w_rprobeacklast && cmo_cbo;
        bool release_valid1 = (!s.s_release && s.w_rprobeacklast && s.w_grantlast && s.w_grant && s.w_replResp) || release_valid1_cmo;
        bool release_valid2 = !s.s_reissue && !s.w_releaseack && gotRetryAck.q && gotPCrdGrant.q;

        txreq_valid = req_valid.q && (
            (!s.s_acquire && !(cmo_cbo && (!s.w_rprobeacklast || !s.w_releaseack || !s.s_cmometaw || !s.s_cbwrdata))) ||
            (!s.s_reissue && !s.w_grant && gotRetryAck.q && gotPCrdGrant.q) ||
            release_valid2);

        bool rcompack_valid = req_valid.q && !s.s_rcompack && s.w_grant && s.w_grantfirst;
        bool wcompack_valid = req_valid.q && !s.s_wcompack && s.s_rcompack;
        txrsp_valid = rcompack_valid || wcompack_valid;
        source_b_valid = req_valid.q && (!s.s_pprobe || !s.s_rprobe);

        bool mp_release_valid = req_valid.q && release_valid1;
        bool mp_cbwrdata_valid = req_valid.q && !s.s_cbwrdata && s.w_releaseack;
        bool mp_probeack_valid = req_valid.q && !s.s_probeack && s.w_pprobeacklast;
        bool pending_grant_valid = req_valid.q &&
            ((!s.s_refill) || (!s.s_cmoresp && s.w_releaseack && s.s_cbwrdata)) &&
            s.w_grantlast && s.w_grant && s.w_rprobeacklast;
        bool mp_grant_valid = pending_grant_valid && (retryTimes.q < 3u || backoffTimer.q == 20u);
        bool mp_dct_valid = req_valid.q && !s.s_dct && s.s_probeack;
        bool mp_cmometaw_valid = req_valid.q && !s.s_cmometaw;

        mp_valid = mp_release_valid || mp_probeack_valid || mp_grant_valid ||
                   mp_cbwrdata_valid || mp_dct_valid || mp_cmometaw_valid;

        rcompack_valid_out = rcompack_valid;
        wcompack_valid_out = wcompack_valid;
        mp_grant_valid_out = mp_grant_valid;
        mp_release_valid_out = mp_release_valid;
        mp_cbwrdata_valid_out = mp_cbwrdata_valid;
        mp_probeack_valid_out = mp_probeack_valid;
        mp_dct_valid_out = mp_dct_valid;
        mp_cmometaw_valid_out = mp_cmometaw_valid;
        pending_grant_valid_out = pending_grant_valid;

        if (txrsp_valid) {
            std::construct_at(&txrsp_bits);
            txrsp_bits.tgtID = wcompack_valid ? tgtid_wcompack.q : tgtid_rcompack.q;
            txrsp_bits.srcID = 0;
            txrsp_bits.txnID = wcompack_valid ? txnid_wcompack.q : txnid_rcompack.q;
            txrsp_bits.opcode = chi::RspOp::CompAck;
            txrsp_bits.traceTag = r.traceTag;
        }

        bool isWriteCleanFull = req_cboClean;
        bool isWriteBackFull = !req_cboClean && !req_cboInval && MetaState::isT(m.state) && m.dirty;
        bool isWriteEvictOrEvict = !req_cboFlush && !req_cboInval && !isWriteCleanFull && !isWriteBackFull;
        bool isEvict = !isWriteCleanFull && !isWriteBackFull && !isWriteEvictOrEvict;
        isEvict_out = isEvict;
        isWriteEvictOrEvict_out = isWriteEvictOrEvict;

        if (txreq_valid) {
            std::construct_at(&txreq_bits);
            txreq_bits.qos = 0xEu;
            txreq_bits.tgtID = (!s.s_reissue) ? srcid_retryack.q : 0u;
            txreq_bits.txnID = id;
            if (release_valid2) txreq_bits.opcode = req_released_chiOpcode.q;
            else if (req_cboClean) txreq_bits.opcode = chi::ReqOp::CleanShared;
            else if (req_cboFlush) txreq_bits.opcode = chi::ReqOp::CleanInvalid;
            else if (req_cboInval) txreq_bits.opcode = chi::ReqOp::MakeInvalid;
            else if (req_acquirePerm) txreq_bits.opcode = chi::ReqOp::MakeUnique;
            else if (req_needT) txreq_bits.opcode = chi::ReqOp::ReadUnique;
            else txreq_bits.opcode = chi::ReqOp::ReadNotSharedDirty;

            uint64_t oa_tag = release_valid2 ? dr.tag : r.tag;
            txreq_bits.addr = makeSliceAddress(oa_tag, r.set, 0);
            txreq_bits.size = 6u;
            txreq_bits.likelyshared = release_valid2 ? req_released_likelyShared.q : false;
            txreq_bits.allowRetry = s.s_reissue;
            txreq_bits.order = 0u;
            txreq_bits.pCrdType = (!s.s_reissue) ? pcrdtype.q : 0u;
            txreq_bits.expCompAck = release_valid2 ? (req_released_chiOpcode.q == chi::ReqOp::WriteEvictOrEvict) : (!cmo_cbo);
            txreq_bits.memAttr.cacheable = true;
            txreq_bits.memAttr.allocate = !release_valid2 || (!isEvict && !cmo_cbo);
            txreq_bits.memAttr.device = false;
            txreq_bits.memAttr.ewa = true;
            txreq_bits.snpAttr = true;
        }

        if (source_b_valid) {
            std::construct_at(&source_b_bits);
            source_b_bits.tag = dr.tag;
            source_b_bits.set = dr.set;
            source_b_bits.opcode = TLOp::Probe;
            if (!s.s_pprobe) {
                source_b_bits.param = snpToB ? TLPerm::toB : (snpToN ? TLPerm::toN : TLPerm::toT);
            } else {
                source_b_bits.param = ((req_get || req_cboClean) && dr.hit && m.state == MetaState::TRUNK)
                                          ? TLPerm::toB : TLPerm::toN;
            }
            source_b_bits.alias = m.alias;
        }

        if (mp_valid) {
        uint8_t respCacheState = metaChi;
        bool respPassDirty = false;
        uint8_t fwdCacheState = chi::CohState::I;
        bool fwdPassDirty = false;
        if (mp_probeack_valid || mp_dct_valid) {
            if (snpToN || tagErr) respCacheState = chi::CohState::I;
            else if (snpToB) respCacheState = r.snpHitReleaseToInval ? chi::CohState::I : chi::CohState::SC;
            else if (chi::isSnpOnceX(req_chiOp)) {
                if (r.snpHitReleaseToInval) respCacheState = chi::CohState::I;
                else if (r.snpHitReleaseToClean) respCacheState = r.snpHitReleaseMeta.dirty ? chi::CohState::SC : metaChi;
                else respCacheState = m.dirty ? chi::CohState::UD : metaChi;
            } else if (chi::isSnpStashX(req_chiOp) || chi::isSnpQuery(req_chiOp)) {
                respCacheState = m.dirty ? chi::CohState::UD : metaChi;
            } else if (req_chiOp == chi::SnpOp::SnpCleanShared) {
                respCacheState = MetaState::isT(m.state) ? chi::CohState::UC : metaChi;
            }
            respPassDirty = (hitDirtyOrWriteDirty && !tagErr && (
                snpToB || req_chiOp == chi::SnpOp::SnpUnique || req_chiOp == chi::SnpOp::SnpUniqueStash ||
                req_chiOp == chi::SnpOp::SnpCleanShared || req_chiOp == chi::SnpOp::SnpCleanInvalid ||
                req_chiOp == chi::SnpOp::SnpPreferUnique)) ||
                (hitWriteDirty && req_chiOp == chi::SnpOp::SnpOnceFwd);

            fwdCacheState = tagErr ? chi::CohState::I
                : (chi::isSnpToBFwd(req_chiOp) ? chi::CohState::SC
                   : (chi::isSnpToNFwd(req_chiOp) ? chi::CohState::UC : chi::CohState::I));
            fwdPassDirty = chi::isSnpToNFwd(req_chiOp) && hitDirtyOrWriteDirty && !tagErr;
        }
        std::construct_at(&mp_bits);
        if (mp_grant_valid) {
            L2TaskBundle g{};
            g.channel = r.channel;
            g.tag = r.tag;
            g.set = r.set;
            g.off = r.off;
            g.sourceId = r.sourceId;
            g.isKeyword = r.isKeyword;
            g.opcode = odOpGen(r.opcode);
            if (req_get || req_prefetch) g.param = 0u;
            else if (r.param == TLPerm::NtoB) g.param = req_promoteT ? TLPerm::toT : TLPerm::toB;
            else if (r.param == TLPerm::BtoT || r.param == TLPerm::NtoT) g.param = TLPerm::toT;
            else g.param = r.param;
            g.denied = denied.q;
            g.corrupt = corrupt.q;
            g.mshrTask = true;
            g.mshrId = id;
            g.way = dr.way;
            uint8_t aliasFinal = (req_get || req_prefetch) ? m.alias : r.alias;
            g.alias = aliasFinal;
            g.aliasTask = r.aliasTask;
            g.useProbeData = (dr.hit && req_get) || (r.aliasTask && !(dr.meta.state == MetaState::BRANCH && req_needT));
            g.meta.dirty = gotDirty.q || (dr.hit && m.dirty);
            if (req_get) {
                g.meta.state = dr.hit ? (MetaState::isT(m.state) ? MetaState::TIP : MetaState::BRANCH)
                                      : (req_promoteT ? MetaState::TIP : MetaState::BRANCH);
            } else {
                g.meta.state = (req_promoteT || req_needT)
                                   ? (req_prefetch ? MetaState::TIP : MetaState::TRUNK)
                                   : MetaState::BRANCH;
            }
            if (req_prefetch) g.meta.clients = dr.hit ? m.clients : 0u;
            else g.meta.clients = (req_get && (!dr.hit || meta_no_client)) ? 0u : 1u;
            g.meta.alias = aliasFinal;
            g.meta.prefetch = req_prefetch || (dr.hit && meta_pft);
            g.meta.prefetchSrc = PfSrc::fromMemReqSource(r.reqSource);
            g.meta.accessed = req_acquire || req_get;
            g.meta.cdpPfDepth = r.cdpPfDepth;
            g.metaWen = !cmo_cbo && !denied.q;
            g.tagWen = !cmo_cbo && !dr.hit && !denied.q;
            g.dsWen = (gotGrantData.q || (probeDirty.q && (req_get || r.aliasTask))) && !denied.q;
            g.fromL2pft = r.fromL2pft;
            g.replTask = !dr.hit && !s.w_replResp && !denied.q;
            g.cmoTask = cmo_cbo;
            g.mshrRetry = !s.s_retry;
            g.mergeA = mergeA.q;
            const auto& mt = merge_task.q;
            g.aMergeTask.off = mt.off;
            g.aMergeTask.alias = mt.alias;
            g.aMergeTask.vaddr = mt.vaddr;
            g.aMergeTask.isKeyword = mt.isKeyword;
            g.aMergeTask.opcode = odOpGen(mt.opcode);
            if (mt.param == TLPerm::NtoB) g.aMergeTask.param = req_promoteT ? TLPerm::toT : TLPerm::toB;
            else if (mt.param == TLPerm::BtoT || mt.param == TLPerm::NtoT) g.aMergeTask.param = TLPerm::toT;
            else g.aMergeTask.param = mt.param;
            g.aMergeTask.sourceId = mt.sourceId;
            g.aMergeTask.meta.dirty = gotDirty.q || (dr.hit && m.dirty);
            g.aMergeTask.meta.state = (req_promoteT || MetaState::needT(mt.opcode, mt.param))
                                          ? MetaState::TRUNK : MetaState::BRANCH;
            g.aMergeTask.meta.clients = 1u;
            g.aMergeTask.meta.alias = mt.alias;
            g.aMergeTask.meta.accessed = true;
            mp_bits = g;
        } else if (mp_release_valid) {
            L2TaskBundle rel{};
            rel.channel = r.channel;
            rel.txChannel = 0x1u;
            rel.tag = dr.tag;
            rel.set = r.set;
            rel.param = MetaState::isT(m.state) ? TLPerm::TtoN : TLPerm::BtoN;
            rel.size = 6u;
            rel.mshrTask = true;
            rel.mshrId = id;
            rel.way = dr.way;
            rel.dsWen = !req_acquirePerm;
            rel.replTask = true;
            rel.cmoTask = cmo_cbo;
            rel.wayMask = 0u;
            rel.denied = denied.q;
            rel.corrupt = corrupt.q;
            rel.txnID = id;
            rel.chiOpcode = isWriteBackFull ? chi::ReqOp::WriteBackFull
                          : (isWriteEvictOrEvict ? chi::ReqOp::WriteEvictOrEvict : chi::ReqOp::Evict);
            rel.retToSrc = r.retToSrc;
            rel.likelyshared = isWriteEvictOrEvict ? (m.state == MetaState::BRANCH) : false;
            rel.expCompAck = isWriteEvictOrEvict;
            rel.allowRetry = s.s_reissue;
            rel.memAttr.allocate = !isEvict;
            rel.memAttr.cacheable = true;
            rel.memAttr.device = false;
            rel.memAttr.ewa = true;
            if (cmo_cbo) {
                rel.useProbeData = true;
                rel.readProbeDataDown = req_cboClean ? true : (req_cboFlush ? isWriteBackFull : false);
                rel.param = req_cboClean ? TLPerm::TtoB : (MetaState::isT(m.state) ? TLPerm::TtoN : TLPerm::BtoN);
                rel.meta = req_cboClean ? m : L2MetaEntry{};
                rel.meta.dirty = false;
                rel.meta.state = req_cboClean ? (m.state == MetaState::TRUNK ? MetaState::TIP : m.state) : MetaState::INVALID;
                rel.metaWen = true;
                rel.dsWen = probeDirty.q;
                rel.replTask = false;
                rel.chiOpcode = req_cboClean ? chi::ReqOp::WriteCleanFull
                              : (req_cboFlush ? (isWriteBackFull ? chi::ReqOp::WriteBackFull : chi::ReqOp::Evict)
                                              : chi::ReqOp::Evict);
                rel.likelyshared = false;
                rel.memAttr.allocate = false;
            }
            mp_bits = rel;
        } else if (mp_cbwrdata_valid) {
            L2TaskBundle cb{};
            cb.channel = r.channel;
            cb.txChannel = 0x4u;
            cb.tag = dr.tag;
            cb.set = r.set;
            cb.size = 6u;
            cb.mshrTask = true;
            cb.mshrId = id;
            cb.readProbeDataDown = true;
            cb.way = dr.way;
            cb.cmoTask = cmo_cbo;
            cb.wayMask = 0u;
            cb.denied = denied.q;
            cb.corrupt = corrupt.q;
            cb.tgtID = tgtid_wcompack.q;
            cb.txnID = txnid_wcompack.q;
            cb.chiOpcode = chi::DatOp::CopyBackWrData;
            cb.resp = chi::CohState::setPD(metaChi, m.dirty);
            cb.retToSrc = r.retToSrc;
            cb.traceTag = cbWrDataTraceTag.q;
            mp_bits = cb;
        } else if (mp_probeack_valid) {
            L2TaskBundle pa{};
            pa.channel = r.channel;
            pa.txChannel = doRespData ? 0x4u : 0x2u;
            pa.tag = r.tag;
            pa.set = r.set;
            pa.off = r.off;
            pa.size = 6u;
            pa.mshrTask = true;
            pa.mshrId = id;
            pa.useProbeData = true;
            pa.way = dr.way;
            pa.dirty = hitDirty;
            pa.meta.dirty = !tagErr && (
                !(!dr.hit || !m.dirty || snpToN || snpToB ||
                  req_chiOp == chi::SnpOp::SnpCleanShared ||
                  (chi::isSnpOnceX(req_chiOp) && r.snpHitReleaseToClean)) ||
                (chi::isSnpOnceX(req_chiOp) && probeDirty.q));
            pa.meta.state = (snpToN || tagErr) ? MetaState::INVALID
                          : ((snpToB || (req_chiOp == chi::SnpOp::SnpOnceFwd && hitWriteClean))
                             ? MetaState::BRANCH : m.state);
            pa.meta.clients = snpToN ? 0u : m.clients;
            pa.meta.alias = m.alias;
            pa.meta.prefetch = !snpToN && meta_pft;
            pa.meta.accessed = !snpToN && m.accessed;
            pa.metaWen = !r.snpHitReleaseToInval;
            pa.dsWen = !(snpToN || tagErr) && probeDirty.q && !releaseDirty.q;
            pa.readProbeDataDown = doRespData || pa.dsWen;
            pa.wayMask = 0u;
            pa.cmoTask = cmo_cbo;
            pa.tgtID = r.srcID;
            pa.txnID = r.txnID;
            pa.dbID = r.txnID;
            bool fwdFlag = doFwd || doFwdHitRelease;
            pa.chiOpcode = (!fwdFlag && !doRespData) ? chi::RspOp::SnpResp
                         : (fwdFlag && !doRespData)  ? chi::RspOp::SnpRespFwded
                         : (!fwdFlag && doRespData)  ? chi::DatOp::SnpRespData
                                                     : chi::DatOp::SnpRespDataFwded;
            pa.resp = chi::CohState::setPD(respCacheState, respPassDirty);
            pa.fwdState = chi::CohState::setPD(fwdCacheState, fwdPassDirty);
            pa.retToSrc = r.retToSrc;
            pa.traceTag = r.traceTag;
            pa.snpHitRelease = r.snpHitRelease;
            pa.snpHitReleaseToInval = r.snpHitReleaseToInval;
            pa.snpHitReleaseToClean = r.snpHitReleaseToClean;
            pa.snpHitReleaseWithData = r.snpHitReleaseWithData;
            pa.snpHitReleaseIdx = r.snpHitReleaseIdx;
            mp_bits = pa;
        } else if (mp_dct_valid) {
            L2TaskBundle dct{};
            dct.channel = r.channel;
            dct.txChannel = 0x4u;
            dct.tag = r.tag;
            dct.set = r.set;
            dct.off = r.off;
            dct.size = 6u;
            dct.mshrTask = true;
            dct.mshrId = id;
            dct.useProbeData = true;
            dct.readProbeDataDown = true;
            dct.way = dr.way;
            dct.dirty = hitDirty;
            dct.wayMask = 0u;
            dct.cmoTask = cmo_cbo;
            dct.tgtID = r.fwdNID;
            dct.txnID = r.fwdTxnID;
            dct.homeNID = r.srcID;
            dct.dbID = r.txnID;
            dct.chiOpcode = chi::DatOp::CompData;
            dct.resp = chi::CohState::setPD(fwdCacheState, fwdPassDirty);
            dct.traceTag = r.traceTag;
            dct.snpHitRelease = r.snpHitRelease;
            dct.snpHitReleaseToInval = r.snpHitReleaseToInval;
            dct.snpHitReleaseToClean = r.snpHitReleaseToClean;
            dct.snpHitReleaseWithData = r.snpHitReleaseWithData;
            dct.snpHitReleaseIdx = r.snpHitReleaseIdx;
            dct.snpHitReleaseMeta = r.snpHitReleaseMeta;
            mp_bits = dct;
        } else if (mp_cmometaw_valid) {
            L2TaskBundle cm{};
            cm.tag = r.tag;
            cm.set = r.set;
            cm.off = r.off;
            cm.size = 6u;
            cm.mshrTask = true;
            cm.mshrId = id;
            cm.way = dr.way;
            cm.dirty = hitDirty;
            cm.meta = m;
            cm.meta.dirty = false;
            cm.meta.state = MetaState::TIP;
            cm.metaWen = true;
            cm.wayMask = 0u;
            cm.cmoTask = cmo_cbo;
            mp_bits = cm;
        }
        mp_bits.reqSource = r.reqSource;
        mp_bits.isKeyword = r.isKeyword;
        }
    }

    void evalUpdate(uint8_t id,
                    bool alloc_valid, const L2MSHRRequest& alloc_bits,
                    bool txreq_fire, bool txrsp_fire, bool source_b_fire, bool mainpipe_ready,
                    bool c_resp_valid, const L2RespInfo& c_resp,
                    bool rxrsp_valid, const L2RespInfo& rxrsp,
                    bool rxdat_valid, const L2RespInfo& rxdat,
                    bool replResp_valid, const L2ReplacerResult& replResp,
                    bool pCrd_grant,
                    bool aMerge_valid, const L2TaskBundle& aMerge_bits,
                    const L2NestedWriteback& nestedwb,
                    bool& nestedwbData_out) {
        nestedwbData_out = false;
        const bool idle_no_events = !req_valid.q && !alloc_valid && !aMerge_valid &&
                                    !c_resp_valid && !rxrsp_valid && !rxdat_valid &&
                                    !replResp_valid && !pCrd_grant;
        if (idle_no_events) {
            if (dirty_d_) {
                rollbackD();
                dirty_d_ = false;
            }
            if (!releaseNotSent_d1.q && !releaseNotSent_d2.q && state.q.s_release) {
                return;
            }
            releaseNotSent_d1.d = !state.q.s_release;
            releaseNotSent_d2.d = releaseNotSent_d1.q;
            dirty_d_ = true;
            return;
        }
        dirty_d_ = true;

        bool n_req_valid = req_valid.q;
        L2TaskBundle n_req = req.q;
        L2DirResult n_dr = dirResult.q;
        L2FSMState n_state = state.q;
        bool n_gotT = gotT.q;
        bool n_gotDirty = gotDirty.q;
        bool n_gotGrantData = gotGrantData.q;
        bool n_probeDirty = probeDirty.q;
        bool n_releaseDirty = releaseDirty.q;
        uint8_t n_beatCnt = beatCnt.q;
        uint8_t n_rel_op = req_released_chiOpcode.q;
        bool n_rel_ls = req_released_likelyShared.q;
        uint8_t n_retryTimes = retryTimes.q;
        uint8_t n_backoff = backoffTimer.q;
        uint16_t n_tgt_rc = tgtid_rcompack.q;
        uint16_t n_txn_rc = txnid_rcompack.q;
        uint16_t n_tgt_wc = tgtid_wcompack.q;
        uint16_t n_txn_wc = txnid_wcompack.q;
        bool n_cb_tt = cbWrDataTraceTag.q;
        uint16_t n_src_ra = srcid_retryack.q;
        uint8_t n_pcrd = pcrdtype.q;
        bool n_gotRA = gotRetryAck.q;
        bool n_gotPG = gotPCrdGrant.q;
        bool n_denied = denied.q;
        bool n_corrupt = corrupt.q;
        bool n_mergeA = mergeA.q;

        bool txreq_v = false, txrsp_v = false, sb_v = false, mp_v = false;
        L2RawSlot<chi::ChiReqFull> txreq_b; L2RawSlot<chi::ChiRspFull> txrsp_b;
        L2RawSlot<L2SourceBReq> sb_b; L2RawSlot<L2TaskBundle> mp_b;
        bool rcomp_v = false, wcomp_v = false;
        bool mpg_v = false, mpr_v = false, mpcb_v = false, mppa_v = false, mpdct_v = false, mpcm_v = false;
        bool isEvict = false, isWEOE = false, pend_grant = false;
        computeTasks(id, txreq_v, txreq_b.v, txrsp_v, txrsp_b.v, sb_v, sb_b.v, mp_v, mp_b.v,
                     rcomp_v, wcomp_v, mpg_v, mpr_v, mpcb_v, mppa_v, mpdct_v, mpcm_v,
                     isEvict, isWEOE, pend_grant);

        const auto& r = req.q;
        bool req_acquire = (r.opcode == TLOp::AcquireBlock && r.fromA()) || (r.opcode == TLOp::AcquirePerm);
        bool req_get = (r.opcode == TLOp::Get);
        bool req_prefetch = (r.opcode == TLOp::Hint);
        bool req_mayRepl = req_acquire || req_get || req_prefetch;
        bool req_cboClean = r.fromA() && (r.opcode == TLOp::CBOClean);
        bool cmo_cbo = r.fromA() && (r.opcode == TLOp::CBOClean || r.opcode == TLOp::CBOFlush || r.opcode == TLOp::CBOInval);

        if (alloc_valid) {
            n_req_valid = true;
            n_state = alloc_bits.state;
            n_dr = alloc_bits.dirResult;
            n_req = alloc_bits.task;
            n_gotT = false;
            n_gotDirty = false;
            n_gotGrantData = false;
            n_probeDirty = false;
            n_releaseDirty = false;
            n_gotRA = false;
            n_gotPG = false;
            n_pcrd = 0;
            n_denied = false;
            n_corrupt = false;
            n_cb_tt = false;
            n_retryTimes = 0;
            n_backoff = 0;
            n_mergeA = false;
        }
        if (aMerge_valid) {
            n_mergeA = true;
        }
        merge_task.update(aMerge_bits, aMerge_valid);

        if (pend_grant && backoffTimer.q < 20u && retryTimes.q == 3u) {
            n_backoff = static_cast<uint8_t>(backoffTimer.q + 1u);
        }

        if (txreq_v && txreq_fire) {
            n_state.s_acquire = cmo_cbo ? (n_state.s_acquire || n_state.w_releaseack) : true;
            if (!state.q.s_reissue) {
                n_state.s_reissue = true;
                n_gotRA = false;
                n_gotPG = false;
            }
        }
        if (txrsp_v && txrsp_fire) {
            if (rcomp_v) n_state.s_rcompack = true;
            if (wcomp_v) n_state.s_wcompack = true;
        }
        if (sb_v && source_b_fire) {
            n_state.s_pprobe = true;
            n_state.s_rprobe = true;
        }
        if (mp_v && mainpipe_ready) {
            if (mpg_v) {
                n_state.s_refill = true;
                n_state.s_retry = true;
                if (mp_b.v.opcode == TLOp::CBOAck) n_state.s_cmoresp = true;
            } else if (mpr_v) {
                n_rel_op = mp_b.v.chiOpcode;
                n_rel_ls = mp_b.v.likelyshared;
                n_state.s_release = true;
                n_state.s_cbwrdata = isEvict;
                if (isEvict) {
                    n_dr.meta.state = MetaState::INVALID;
                    n_dr.meta.dirty = false;
                }
            } else if (mpcb_v) {
                n_state.s_cbwrdata = true;
                n_dr.meta.state = MetaState::INVALID;
                n_dr.meta.dirty = false;
            } else if (mppa_v) {
                n_state.s_probeack = true;
            } else if (mpdct_v) {
                n_state.s_dct = true;
            } else if (mpcm_v) {
                n_state.s_cmometaw = true;
            }
        }

        if (c_resp_valid) {
            if (c_resp.opcode == TLOp::ProbeAck || c_resp.opcode == TLOp::ProbeAckData) {
                n_state.w_rprobeackfirst = true;
                n_state.w_rprobeacklast = n_state.w_rprobeacklast || c_resp.last;
                n_state.w_pprobeackfirst = true;
                n_state.w_pprobeacklast = n_state.w_pprobeacklast || c_resp.last;
            }
            if (c_resp.opcode == TLOp::ProbeAckData) {
                n_probeDirty = true;
                n_dr.meta.dirty = true;
            }
            if (MetaState::isToN(c_resp.param)) {
                n_dr.meta.state = MetaState::isT(n_dr.meta.state) ? MetaState::TIP : n_dr.meta.state;
                n_dr.meta.clients = 0u;
            }
            if (MetaState::isToB(c_resp.param)) {
                n_dr.meta.state = MetaState::isT(n_dr.meta.state) ? MetaState::TIP : n_dr.meta.state;
            }
            if (MetaState::isParamFromT(c_resp.param)) {
                n_dr.meta.tagErr = c_resp.denied;
                n_dr.meta.dataErr = c_resp.corrupt;
                n_denied = n_denied || c_resp.denied;
                n_corrupt = n_corrupt || c_resp.corrupt;
            }
            if (req_cboClean) {
                if (c_resp.opcode == TLOp::ProbeAckData && state.q.w_rprobeackfirst) {
                    n_state.s_release = false;
                    n_state.w_releaseack = false;
                }
                if (c_resp.opcode == TLOp::ProbeAck) {
                    if (dirResult.q.meta.dirty) {
                        n_state.s_release = false;
                        n_state.w_releaseack = false;
                    } else {
                        n_state.s_cmometaw = false;
                    }
                }
            }
        }

        if (rxdat_valid) {
            bool nderr = (rxdat.respErr == chi::RespErr::NDERR);
            bool derr = (rxdat.respErr == chi::RespErr::DERR);
            bool rxdatIsU = (rxdat.resp == chi::CohState::UC);
            bool rxdatIsU_PD = (rxdat.resp == chi::CohState::UC_PD);
            if (rxdat.chiOpcode == chi::DatOp::DataSepResp) {
                n_beatCnt = static_cast<uint8_t>((beatCnt.q + 1u) & 1u);
                n_state.w_grantfirst = true;
                n_state.w_grantlast = state.q.w_grantfirst && (beatCnt.q == 1u);
                n_state.w_replResp = n_state.w_replResp || nderr;
                n_gotT = rxdatIsU || rxdatIsU_PD;
                n_gotDirty = n_gotDirty || rxdatIsU_PD;
                n_gotGrantData = true;
                n_denied = n_denied || nderr;
                n_corrupt = n_corrupt || derr || nderr || rxdat.corrupt;
            }
            if (rxdat.chiOpcode == chi::DatOp::CompData) {
                n_state.w_grantfirst = true;
                n_state.w_grantlast = state.q.w_grantfirst;
                n_state.w_grant = true;
                n_state.w_replResp = n_state.w_replResp || nderr;
                n_gotT = rxdatIsU || rxdatIsU_PD;
                n_gotDirty = n_gotDirty || rxdatIsU_PD;
                n_gotGrantData = true;
                n_txn_rc = rxdat.dbID;
                n_tgt_rc = rxdat.homeNID;
                n_denied = n_denied || nderr;
                n_corrupt = n_corrupt || derr || nderr || rxdat.corrupt;
                n_req.traceTag = n_req.traceTag || rxdat.traceTag;
            }
        }

        if (rxrsp_valid) {
            bool nderr = (rxrsp.respErr == chi::RespErr::NDERR);
            bool rxrspIsU = (rxrsp.resp == chi::CohState::UC);
            if (rxrsp.chiOpcode == chi::RspOp::RespSepData) {
                n_state.w_grant = true;
                n_state.w_replResp = n_state.w_replResp || nderr;
                n_tgt_rc = rxrsp.srcID;
                n_txn_rc = rxrsp.dbID;
                n_denied = n_denied || nderr;
                n_req.traceTag = rxrsp.traceTag;
            }
            if (rxrsp.chiOpcode == chi::RspOp::Comp) {
                if (!state.q.w_grant && (state.q.s_cmoresp || state.q.w_releaseack)) {
                    n_state.w_grantfirst = true;
                    n_state.w_grantlast = true;
                    n_state.w_grant = true;
                    n_gotT = rxrspIsU;
                    n_gotDirty = false;
                    n_denied = n_denied || nderr;
                    n_req.traceTag = rxrsp.traceTag;
                    n_tgt_rc = rxrsp.srcID;
                    n_txn_rc = rxrsp.dbID;
                }
                if (!state.q.w_releaseack) {
                    n_state.w_releaseack = true;
                    if (isWEOE) {
                        n_req.traceTag = rxrsp.traceTag;
                        n_state.s_cbwrdata = true;
                        n_state.s_wcompack = false;
                        n_tgt_wc = rxrsp.srcID;
                        n_txn_wc = rxrsp.dbID;
                    }
                }
            }
            if (rxrsp.chiOpcode == chi::RspOp::CompDBIDResp) {
                n_state.w_releaseack = true;
                n_tgt_wc = rxrsp.srcID;
                n_txn_wc = rxrsp.dbID;
                n_cb_tt = rxrsp.traceTag;
            }
            if (rxrsp.chiOpcode == chi::RspOp::RetryAck) {
                n_src_ra = rxrsp.srcID;
                n_pcrd = rxrsp.pCrdType;
                n_gotRA = true;
            }
        }

        if (pCrd_grant) {
            n_state.s_reissue = false;
            n_gotPG = true;
        }

        if (replResp_valid && replResp.retry) {
            n_state.s_refill = false;
            n_state.s_retry = false;
            n_dr.way = replResp.way;
            if (retryTimes.q < 3u) n_retryTimes = static_cast<uint8_t>(retryTimes.q + 1u);
            n_backoff = 0;
        }
        if (replResp_valid && !replResp.retry) {
            n_state.w_replResp = true;
            n_dr.tag = replResp.tag;
            n_dr.way = replResp.way;
            n_dr.meta = replResp.meta;
            if (replResp.meta.state != MetaState::INVALID) {
                n_state.s_release = false;
                n_state.w_releaseack = false;
                if (replResp.meta.clients != 0u) {
                    n_state.s_rprobe = false;
                    n_state.w_rprobeackfirst = false;
                    n_state.w_rprobeacklast = false;
                }
            }
        }

        StatusOut cur_st = computeStatus();
        if (cur_st.will_free && req_valid.q) {
            n_req_valid = false;
        }

        bool nestedwb_match = req_valid.q && (dirResult.q.meta.state != MetaState::INVALID) &&
            (dirResult.q.set == nestedwb.set) && (dirResult.q.tag == nestedwb.tag) &&
            state.q.w_replResp && (state.q.s_cmoresp || dirResult.q.hit) &&
            (req_mayRepl || dirResult.q.hit);
        bool nestedwb_hit_match = req_valid.q && dirResult.q.hit &&
            (dirResult.q.set == nestedwb.set) && (dirResult.q.tag == nestedwb.tag);

        if (nestedwb_match) {
            if (nestedwb.c_set_dirty) {
                n_dr.meta.dirty = true;
                n_dr.meta.state = MetaState::TIP;
                n_dr.meta.clients = 0u;
                n_releaseDirty = true;
            }
            if (nestedwb.c_set_tip) {
                n_dr.meta.state = MetaState::TIP;
                n_dr.meta.clients = 0u;
            }
            if (nestedwb.b_inv_dirty && r.fromA()) {
                n_dr.meta.dirty = false;
                n_dr.meta.state = MetaState::INVALID;
                n_probeDirty = false;
            }
        }
        if (nestedwb_hit_match) {
            if (nestedwb.b_toClean && r.fromA()) {
                n_dr.meta.dirty = false;
                n_probeDirty = false;
            }
            if (nestedwb.b_toB && r.fromA()) {
                n_dr.meta.state = (n_dr.meta.state >= MetaState::BRANCH) ? MetaState::BRANCH : MetaState::INVALID;
            }
            if (nestedwb.b_toN && r.fromA()) {
                n_dr.meta.dirty = false;
                n_dr.meta.state = MetaState::INVALID;
                n_dr.meta.clients = 0u;
                n_probeDirty = false;
            }
        }
        nestedwbData_out = nestedwb_match && nestedwb.c_set_dirty;

        bool cur_releaseNotSent = !state.q.s_release;
        releaseNotSent_d1.d = cur_releaseNotSent;
        releaseNotSent_d2.d = releaseNotSent_d1.q;

        req_valid.d = n_req_valid;
        req.d = n_req;
        dirResult.d = n_dr;
        state.d = n_state;
        gotT.d = n_gotT;
        gotDirty.d = n_gotDirty;
        gotGrantData.d = n_gotGrantData;
        probeDirty.d = n_probeDirty;
        releaseDirty.d = n_releaseDirty;
        beatCnt.d = n_beatCnt;
        req_released_chiOpcode.d = n_rel_op;
        req_released_likelyShared.d = n_rel_ls;
        retryTimes.d = n_retryTimes;
        backoffTimer.d = n_backoff;
        tgtid_rcompack.d = n_tgt_rc;
        txnid_rcompack.d = n_txn_rc;
        tgtid_wcompack.d = n_tgt_wc;
        txnid_wcompack.d = n_txn_wc;
        cbWrDataTraceTag.d = n_cb_tt;
        srcid_retryack.d = n_src_ra;
        pcrdtype.d = n_pcrd;
        gotRetryAck.d = n_gotRA;
        gotPCrdGrant.d = n_gotPG;
        denied.d = n_denied;
        corrupt.d = n_corrupt;
        mergeA.d = n_mergeA;
    }

    void posedge() {
        if (!dirty_d_ && !req_valid.q && !releaseNotSent_d1.q && !releaseNotSent_d2.q) {
            return;
        }
        req_valid.posedge();
        req.posedge();
        dirResult.posedge();
        state.posedge();
        gotT.posedge();
        gotDirty.posedge();
        gotGrantData.posedge();
        probeDirty.posedge();
        releaseDirty.posedge();
        beatCnt.posedge();
        req_released_chiOpcode.posedge();
        req_released_likelyShared.posedge();
        retryTimes.posedge();
        backoffTimer.posedge();
        tgtid_rcompack.posedge();
        txnid_rcompack.posedge();
        tgtid_wcompack.posedge();
        txnid_wcompack.posedge();
        cbWrDataTraceTag.posedge();
        srcid_retryack.posedge();
        pcrdtype.posedge();
        gotRetryAck.posedge();
        gotPCrdGrant.posedge();
        denied.posedge();
        corrupt.posedge();
        mergeA.posedge();
        merge_task.posedge();
        releaseNotSent_d1.posedge();
        releaseNotSent_d2.posedge();
        dirty_d_ = false;
    }
};

class L2MSHRCtl {
private:
    std::array<L2MSHR, MshrsAll> mshrs{};
    TwoLevelRRArbiterN<MshrsAll> txreqArb;
    TwoLevelRRArbiterN<MshrsAll> txrspArb;
    TwoLevelRRArbiterN<MshrsAll> sourceBArb;
    TwoLevelRRArbiterN<MshrsAll> mshrTaskArb;
    L2SourceB sourceB;

public:
    void reset() {
        for (auto& m : mshrs) m.reset();
        txreqArb.reset();
        txrspArb.reset();
        sourceBArb.reset();
        mshrTaskArb.reset();
        sourceB.reset();
    }

    template <size_t... Is>
    [[nodiscard]] std::array<L2MSHRInfo, MshrsAll> getMSHRInfoImpl(std::index_sequence<Is...>) const noexcept {
        return {{ mshrs[Is].computeMSHRInfo()... }};
    }

    [[nodiscard]] std::array<L2MSHRInfo, MshrsAll> getMSHRInfo() const noexcept {
        return getMSHRInfoImpl(std::make_index_sequence<MshrsAll>{});
    }

    [[nodiscard]] std::array<L2PCrdQuery, MshrsAll> getPCrdQueries() const noexcept {
        std::array<L2PCrdQuery, MshrsAll> arr{};
        for (size_t i = 0; i < MshrsAll; ++i) arr[i] = mshrs[i].computePCrdQuery();
        return arr;
    }

    [[nodiscard]] uint8_t getAllocPtr() const noexcept {
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (!mshrs[i].computeStatus().valid) return static_cast<uint8_t>(i);
        }
        return 0;
    }

    void computeBlockAndMiss(bool pipe_s2_valid, bool pipe_s3_valid,
                             L2BlockInfo& toReqArb, bool& l2Miss_out) const noexcept {
        size_t mshrCnt = 0;
        bool miss = false;
        for (size_t i = 0; i < MshrsAll; ++i) {
            auto st = mshrs[i].computeStatus();
            if (st.valid) {
                mshrCnt++;
                if (((st.channel & 1u) != 0u) && (st.reqSource == 2u || st.reqSource == 3u)) {
                    miss = true;
                }
            }
        }
        size_t pipeCnt = (pipe_s2_valid ? 1u : 0u) + (pipe_s3_valid ? 1u : 0u);
        toReqArb.blockC_s1 = false;
        toReqArb.blockB_s1 = (pipeCnt + mshrCnt) >= MshrsAll;
        toReqArb.blockA_s1 = (pipeCnt + mshrCnt) >= (MshrsAll - 1u);
        toReqArb.blockG_s1 = false;
        l2Miss_out = miss;
    }

    struct ArbSnapshot {
        std::array<bool, MshrsAll> txreq_oh{};
        std::array<bool, MshrsAll> txrsp_oh{};
        std::array<bool, MshrsAll> sb_oh{};
        std::array<bool, MshrsAll> mp_oh{};
        bool sb_task_ready = false;
    };

    void evalTasks(bool mshrTask_ready, bool toTXREQ_ready, bool toTXRSP_ready,
                   bool b_ready, const std::array<L2GrantStatus, MshrsAll>& grantStatus,
                   bool& mshrTask_valid, L2TaskBundle& mshrTask_bits,
                   bool& toTXREQ_valid, chi::ChiReqFull& toTXREQ_bits,
                   bool& toTXRSP_valid, chi::ChiRspFull& toTXRSP_bits,
                   bool& b_valid, uint8_t& b_opcode, uint8_t& b_param,
                   uint64_t& b_address, L2Beat256& b_data,
                   ArbSnapshot& snap) {
        std::array<bool, MshrsAll> txreq_v{}, txrsp_v{}, sb_v{}, mp_v{};
        L2RawArray<chi::ChiReqFull, MshrsAll> txreq_b;
        L2RawArray<chi::ChiRspFull, MshrsAll> txrsp_b;
        L2RawArray<L2SourceBReq, MshrsAll> sb_b;
        L2RawArray<L2TaskBundle, MshrsAll> mp_b;

        for (size_t i = 0; i < MshrsAll; ++i) {
            bool rc = false, wc = false, g = false, rl = false, cb = false, pa = false, dc = false, cm = false;
            bool ev = false, we = false, pg = false;
            mshrs[i].computeTasks(static_cast<uint8_t>(i),
                                  txreq_v[i], txreq_b[i], txrsp_v[i], txrsp_b[i],
                                  sb_v[i], sb_b[i], mp_v[i], mp_b[i],
                                  rc, wc, g, rl, cb, pa, dc, cm, ev, we, pg);
        }

        size_t txreq_ch = 0, txrsp_ch = 0, sb_ch = 0, mp_ch = 0;
        txreqArb.evalComb(txreq_v, toTXREQ_ready, toTXREQ_valid, txreq_ch, snap.txreq_oh);
        toTXREQ_bits = toTXREQ_valid ? txreq_b[txreq_ch] : chi::ChiReqFull{};

        txrspArb.evalComb(txrsp_v, toTXRSP_ready, toTXRSP_valid, txrsp_ch, snap.txrsp_oh);
        toTXRSP_bits = toTXRSP_valid ? txrsp_b[txrsp_ch] : chi::ChiRspFull{};

        mshrTaskArb.evalComb(mp_v, mshrTask_ready, mshrTask_valid, mp_ch, snap.mp_oh);
        mshrTask_bits = mshrTask_valid ? mp_b[mp_ch] : L2TaskBundle{};
        mshrTask_bits.mshrId = static_cast<uint8_t>(mp_ch);

        bool sb_arb_v = false;
        sourceBArb.evalComb(sb_v, false, sb_arb_v, sb_ch, snap.sb_oh);
        L2SourceBReq sb_sel = sb_arb_v ? sb_b[sb_ch] : L2SourceBReq{};
        sourceB.evalComb(sb_arb_v, sb_sel, grantStatus, b_ready, snap.sb_task_ready,
                         b_valid, b_opcode, b_param, b_address, b_data);
        sourceBArb.evalComb(sb_v, snap.sb_task_ready, sb_arb_v, sb_ch, snap.sb_oh);
    }

    void evalUpdate(bool alloc_valid, const L2MSHRRequest& alloc_bits,
                    bool mshrTask_ready, bool toTXREQ_ready, bool toTXRSP_ready,
                    const ArbSnapshot& snap,
                    const L2RespBundle& sinkC_resp,
                    const L2RespBundle& rxrsp_resp,
                    const L2RespBundle& rxdat_resp,
                    bool replResp_valid, const L2ReplacerResult& replResp,
                    const std::array<bool, MshrsAll>& pCrd_grants,
                    bool aMerge_valid, uint16_t aMerge_idOH, const L2TaskBundle& aMerge_task,
                    const L2NestedWriteback& nestedwb,
                    uint8_t& releaseBufWriteId_out,
                    bool& nestedwbDataId_valid, uint8_t& nestedwbDataId_bits) {
        uint16_t selOH = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            if (!mshrs[i].computeStatus().valid) {
                selOH = static_cast<uint16_t>(1u << i);
                break;
            }
        }

        std::array<bool, MshrsAll> sinkC_match{};
        releaseBufWriteId_out = 0;
        bool found_sc = false;
        for (size_t i = 0; i < MshrsAll; ++i) {
            auto st = mshrs[i].computeStatus();
            uint64_t m_tag = st.needsRepl ? st.metaTag : st.reqTag;
            sinkC_match[i] = st.valid && st.w_c_resp && (sinkC_resp.set == st.set) && (sinkC_resp.tag == m_tag);
            if (sinkC_match[i] && !found_sc) {
                releaseBufWriteId_out = static_cast<uint8_t>(i);
                found_sc = true;
            }
        }

        nestedwbDataId_valid = false;
        nestedwbDataId_bits = 0;
        for (size_t i = 0; i < MshrsAll; ++i) {
            auto st = mshrs[i].computeStatus();
            bool m_alloc = alloc_valid && (((selOH >> i) & 1u) != 0u);
            bool m_txreq_fire = snap.txreq_oh[i] && toTXREQ_ready;
            bool m_txrsp_fire = snap.txrsp_oh[i] && toTXRSP_ready;
            bool m_sb_fire    = snap.sb_oh[i] && snap.sb_task_ready;
            bool m_mp_ready   = snap.mp_oh[i] && mshrTask_ready;

            bool m_c_v = sinkC_resp.valid && sinkC_match[i];
            bool m_rxrsp_v = st.valid && rxrsp_resp.valid && (rxrsp_resp.mshrId == i);
            bool m_rxdat_v = st.valid && rxdat_resp.valid && (rxdat_resp.mshrId == i);
            bool m_repl_v = replResp_valid && (replResp.mshrId == i);
            bool m_am_v = aMerge_valid && (((aMerge_idOH >> i) & 1u) != 0u);

            bool nwb_d = false;
            mshrs[i].evalUpdate(static_cast<uint8_t>(i),
                                m_alloc, alloc_bits,
                                m_txreq_fire, m_txrsp_fire, m_sb_fire, m_mp_ready,
                                m_c_v, sinkC_resp.respInfo,
                                m_rxrsp_v, rxrsp_resp.respInfo,
                                m_rxdat_v, rxdat_resp.respInfo,
                                m_repl_v, replResp,
                                pCrd_grants[i],
                                m_am_v, aMerge_task,
                                nestedwb, nwb_d);
            if (nwb_d && !nestedwbDataId_valid) {
                nestedwbDataId_valid = true;
                nestedwbDataId_bits = static_cast<uint8_t>(i);
            }
        }
    }

    void posedge() {
        for (auto& m : mshrs) m.posedge();
        txreqArb.posedge();
        txrspArb.posedge();
        sourceBArb.posedge();
        mshrTaskArb.posedge();
        sourceB.posedge();
    }
};

// =============================================================================
// 1:1 RequestArb (RequestArb.scala)
// =============================================================================
class L2RequestArb {
private:
    Reg<bool> resetFinish{false};
    Reg<uint16_t> resetIdx{static_cast<uint16_t>(Sets - 1)};
    Reg<bool> mshr_task_s1_valid{false};
    Reg<L2TaskBundle> mshr_task_s1_bits{};
    Reg<bool> ds_mcp2_stall{false};
    Reg<bool> task_s2_valid{false};
    Reg<L2TaskBundle> task_s2_bits{};

public:
    void reset() {
        resetFinish.reset();
        resetIdx.reset();
        mshr_task_s1_valid.reset();
        mshr_task_s1_bits.reset();
        ds_mcp2_stall.reset();
        task_s2_valid.reset();
        task_s2_bits.reset();
    }

    [[nodiscard]] bool taskS2Valid() const noexcept { return task_s2_valid.q; }
    [[nodiscard]] const L2TaskBundle& taskS2Bits() const noexcept { return task_s2_bits.q; }
    [[nodiscard]] bool s2Ready() const noexcept { return !ds_mcp2_stall.q; }

    [[nodiscard]] bool s1NeedsReplRead() const noexcept {
        if (!mshr_task_s1_valid.q) return false;
        const auto& b = mshr_task_s1_bits.q;
        return b.fromA() && b.replTask && (
            b.opcode == TLOp::Grant || b.opcode == TLOp::GrantData ||
            b.opcode == TLOp::AccessAckData || b.opcode == TLOp::HintAck);
    }

    [[nodiscard]] L2EntranceStatus getEntranceStatus(const L2TaskBundle& c_task,
                                                     const L2TaskBundle& b_task,
                                                     uint16_t a_set, uint64_t a_tag) const noexcept {
        L2EntranceStatus st{};
        st.c_set = c_task.set; st.c_tag = c_task.tag;
        st.b_set = b_task.set; st.b_tag = b_task.tag;
        st.a_set = a_set;      st.a_tag = a_tag;
        st.g_set = mshr_task_s1_bits.q.set;
        st.g_tag = mshr_task_s1_bits.q.tag;
        return st;
    }

    [[nodiscard]] L2PipeStatus getStatusS2() const noexcept {
        L2PipeStatus s{};
        s.valid = task_s2_valid.q;
        s.channel = task_s2_bits.q.channel;
        s.txChannel = task_s2_bits.q.txChannel;
        s.mshrTask = task_s2_bits.q.mshrTask;
        return s;
    }

    void computeBufferReadsS2(bool& refillBufRead_valid, uint8_t& refillBufRead_id,
                              bool& releaseBufRead_valid, uint8_t& releaseBufRead_id) const noexcept {
        bool mshrTask_s2 = task_s2_valid.q && task_s2_bits.q.mshrTask;
        const auto& t2 = task_s2_bits.q;
        bool mshrTask_s2_a_upwards = t2.fromA() && (
            t2.opcode == TLOp::GrantData ||
            (t2.opcode == TLOp::Grant && t2.dsWen) ||
            t2.opcode == TLOp::AccessAckData ||
            (t2.opcode == TLOp::HintAck && t2.dsWen));
        bool releaseRefillData = t2.replTask && t2.toTXREQ() && (
            t2.chiOpcode == chi::ReqOp::WriteBackFull ||
            t2.chiOpcode == chi::ReqOp::WriteEvictFull ||
            t2.chiOpcode == chi::ReqOp::WriteEvictOrEvict ||
            t2.chiOpcode == chi::ReqOp::Evict);

        refillBufRead_valid = mshrTask_s2 && (releaseRefillData || (mshrTask_s2_a_upwards && !t2.useProbeData));
        refillBufRead_id = t2.mshrId;

        bool snpHitReleaseNeedData = !mshrTask_s2 && t2.fromB() && t2.snpHitReleaseWithData;
        releaseBufRead_valid = task_s2_valid.q && (mshrTask_s2
            ? (t2.readProbeDataDown || (mshrTask_s2_a_upwards && t2.useProbeData))
            : snpHitReleaseNeedData);
        releaseBufRead_id = t2.snpHitRelease ? t2.snpHitReleaseIdx : t2.mshrId;
    }

    [[nodiscard]] bool computeMshrTaskReady(bool blockMSHR_grant, bool blockMSHR_txdat,
                                            bool blockMSHR_txrsp, bool blockMSHR_txreq) const noexcept {
        bool s2_rdy = !ds_mcp2_stall.q;
        return !blockMSHR_grant && !s1NeedsReplRead() &&
               !(mshr_task_s1_valid.q && !s2_rdy) &&
               !blockMSHR_txdat && !blockMSHR_txrsp && !blockMSHR_txreq;
    }

    void evalComb(bool sinkA_valid, const L2TaskBundle& sinkA_bits,
                  bool sinkB_valid, const L2TaskBundle& sinkB_bits,
                  bool sinkC_valid, const L2TaskBundle& sinkC_bits,
                  bool mshrTask_valid, const L2TaskBundle& mshrTask_bits,
                  bool dirRead_ready,
                  const L2BlockInfo& fromMSHRCtl,
                  const L2BlockInfo& fromMainPipe,
                  const L2BlockInfo& fromGrantSink, bool fromGrantMSHR,
                  bool txdat_blockB, bool txdat_blockMSHR,
                  bool txrsp_blockB, bool txrsp_blockMSHR,
                  bool txreq_blockMSHR,
                  bool& sinkA_ready, bool& sinkB_ready, bool& sinkC_ready, bool& mshrTask_ready,
                  bool& dirRead_valid, L2DirRead& dirRead_bits,
                  bool& s1Entrance_valid, uint16_t& s1Entrance_set,
                  bool& mshrHint_valid, L2TaskBundle& mshrHint_bits,
                  bool& sinkCHint_valid, L2TaskBundle& sinkCHint_bits,
                  L2PipeStatus& status_s1_out) {
        bool s2_rdy = !ds_mcp2_stall.q;
        bool s1_repl = s1NeedsReplRead();

        mshrTask_ready = computeMshrTaskReady(fromGrantMSHR, txdat_blockMSHR, txrsp_blockMSHR, txreq_blockMSHR);
        bool s0_fire = mshrTask_valid && mshrTask_ready;

        bool mshr_replRead_stall = mshr_task_s1_valid.q && s1_repl && (!dirRead_ready || fromMainPipe.blockG_s1);

        bool block_A = fromMSHRCtl.blockA_s1 || fromMainPipe.blockA_s1 || fromGrantSink.blockA_s1;
        bool block_B = fromMSHRCtl.blockB_s1 || fromMainPipe.blockB_s1 || fromGrantSink.blockB_s1 ||
                       txdat_blockB || txrsp_blockB;
        bool block_C = fromMSHRCtl.blockC_s1 || fromMainPipe.blockC_s1 || fromGrantSink.blockC_s1;

        bool sv_c = sinkC_valid && !block_C;
        bool sv_b = sinkB_valid && !block_B;
        bool sv_a = sinkA_valid && !block_A;

        bool sink_ready_basic = dirRead_ready && resetFinish.q && !mshr_task_s1_valid.q && s2_rdy;
        sinkC_ready = sink_ready_basic && !block_C;
        sinkB_ready = sink_ready_basic && !block_B && !sv_c;
        sinkA_ready = sink_ready_basic && !block_A && !sv_b && !sv_c;

        bool chnl_s1_valid = dirRead_ready && (sv_c || sv_b || sv_a) && resetFinish.q;
        L2TaskBundle chnl_s1_bits = sv_c ? sinkC_bits : (sv_b ? sinkB_bits : sinkA_bits);

        bool task_s1_valid = mshr_task_s1_valid.q ? true : chnl_s1_valid;
        L2TaskBundle task_s1_bits = mshr_task_s1_valid.q ? mshr_task_s1_bits.q : chnl_s1_bits;

        bool s1_cango = task_s1_valid && !mshr_replRead_stall;
        bool s1_fire = s1_cango && s2_rdy;

        mshrHint_valid = mshr_task_s1_valid.q && !mshr_replRead_stall && s2_rdy;
        mshrHint_bits = mshr_task_s1_bits.q;
        sinkCHint_valid = sinkC_valid && sinkC_ready;
        sinkCHint_bits = sinkC_bits;

        dirRead_valid = s2_rdy && ((chnl_s1_valid && !mshr_task_s1_valid.q) || (s1_repl && !fromMainPipe.blockG_s1));
        dirRead_bits = L2DirRead{};
        dirRead_bits.set = task_s1_bits.set;
        dirRead_bits.tag = task_s1_bits.tag;
        dirRead_bits.wayMask = (mshr_task_s1_valid.q && mshr_task_s1_bits.q.mshrRetry)
                                   ? static_cast<uint8_t>(~(1u << (mshr_task_s1_bits.q.way & 7u)))
                                   : 0xFFu;
        dirRead_bits.replacerInfo.opcode = task_s1_bits.opcode;
        dirRead_bits.replacerInfo.channel = task_s1_bits.channel;
        dirRead_bits.replacerInfo.reqSource = task_s1_bits.reqSource;
        dirRead_bits.replacerInfo.refill_prefetch = s1_repl &&
            (mshr_task_s1_bits.q.opcode == TLOp::HintAck && mshr_task_s1_bits.q.dsWen);
        dirRead_bits.refill = s1_repl;
        dirRead_bits.mshrId = task_s1_bits.mshrId;
        dirRead_bits.cmoAll = sinkA_bits.cmoAll;
        dirRead_bits.cmoWay = sinkA_bits.way;

        bool sinkC_fire = sinkC_valid && sinkC_ready;
        bool sinkB_fire = sinkB_valid && sinkB_ready;
        bool sinkA_fire = sinkA_valid && sinkA_ready;

        s1Entrance_valid = (mshr_task_s1_valid.q && s2_rdy && mshr_task_s1_bits.q.metaWen) || sinkC_fire || sinkB_fire;
        s1Entrance_set = (mshr_task_s1_valid.q && mshr_task_s1_bits.q.metaWen)
                             ? mshr_task_s1_bits.q.set
                             : (sinkC_fire ? sinkC_bits.set : sinkB_bits.set);

        status_s1_out.valid = task_s1_valid;
        status_s1_out.channel = task_s1_bits.channel;
        status_s1_out.txChannel = task_s1_bits.txChannel;
        status_s1_out.mshrTask = task_s1_bits.mshrTask;

        // Latch updates
        mshr_task_s1_valid.d = (mshr_task_s1_valid.q && !s1_fire) || s0_fire;
        mshr_task_s1_bits.d = s0_fire ? mshrTask_bits : mshr_task_s1_bits.q;

        bool s1_AHint_fire = sinkA_fire && (sinkA_bits.opcode == TLOp::Hint);
        ds_mcp2_stall.d = s1_fire && !s1_AHint_fire;

        task_s2_valid.d = s1_fire;
        task_s2_bits.d = s1_fire ? task_s1_bits : task_s2_bits.q;

        resetFinish.d = resetFinish.q || (resetIdx.q == 0u);
        resetIdx.d = (!resetFinish.q) ? static_cast<uint16_t>(resetIdx.q - 1u) : resetIdx.q;
    }

    void posedge() {
        resetFinish.posedge();
        resetIdx.posedge();
        mshr_task_s1_valid.posedge();
        mshr_task_s1_bits.posedge();
        ds_mcp2_stall.posedge();
        task_s2_valid.posedge();
        task_s2_bits.posedge();
    }
};

// =============================================================================
// 1:1 MainPipe (MainPipe.scala, stages s3, s4, s5)
// =============================================================================
struct L2SlicePrefetchTrain {
    uint64_t tag = 0;
    uint16_t set = 0;
    bool needT = false;
    uint8_t source = 0;
    uint64_t vaddr = 0;
    bool hit = false;
    bool prefetched = false;
    uint8_t pfsource = 0;
    uint8_t reqsource = 0;
    uint64_t evict_tag = 0;
    uint16_t evict_set = 0;
    bool cdp_vpn_train_valid = false;
    bool cdp_filter_train_hit = false;
    bool cdp_filter_train_evict = false;
    bool is_cdp_train = false;
    bool is_other_train = false;
};

class L2MainPipe {
private:
    Reg<bool> resetFinish{false};
    Reg<uint16_t> resetIdx{static_cast<uint16_t>(Sets - 1)};

    // CDP s3 -> s4 -> s5 trigger pipeline regs (MainPipe.scala:908-931)
    Reg<bool> cdp_dr_hit_d1{false}, cdp_dr_hit_d2{false};
    Reg<uint8_t> cdp_dr_pfsrc_d1{0}, cdp_dr_pfsrc_d2{0};
    Reg<uint8_t> cdp_hit_depth_d1{0}, cdp_hit_depth_d2{0};
    Reg<uint8_t> cdp_hit_pfsrc_d1{0}, cdp_hit_pfsrc_d2{0};
    Reg<bool> cdp_ref_trig_d1{false}, cdp_ref_trig_d2{false};
    Reg<L2Block512> cdp_ref_data_d1{}, cdp_ref_data_d2{};
    Reg<uint8_t> cdp_ref_depth_d1{0}, cdp_ref_depth_d2{0};
    Reg<uint8_t> cdp_ref_pfsrc_d1{0}, cdp_ref_pfsrc_d2{0};

    Reg<bool> task_s3_valid{false};
    Reg<L2TaskBundle> task_s3_bits{};
    RegEnable<uint8_t> reqWayOH_s3{0};
    Reg<bool> task_s2_valid_d1{false};
    RegEnable<bool> task_s3_valid_hold2{false};

    Reg<bool> task_s4_valid{false};
    Reg<L2TaskBundle> task_s4_bits{};
    Reg<bool> data_unready_s4{false};
    Reg<L2Block512> data_s4{};
    Reg<bool> ren_s4{false};
    Reg<bool> need_write_releaseBuf_s4{false};
    Reg<bool> isD_s4{false}, isTXREQ_s4{false}, isTXRSP_s4{false}, isTXDAT_s4{false};
    Reg<bool> tagError_s4{false}, dataError_s4{false}, l2Error_s4{false};

    Reg<bool> task_s5_valid{false};
    Reg<L2TaskBundle> task_s5_bits{};
    Reg<bool> ren_s5{false};
    Reg<L2Block512> data_s5{};
    Reg<bool> need_write_releaseBuf_s5{false};
    Reg<bool> isD_s5{false}, isTXREQ_s5{false}, isTXRSP_s5{false}, isTXDAT_s5{false};
    Reg<bool> tagError_s5{false}, dataMetaError_s5{false}, l2TagError_s5{false};

    Reg<bool> chnl_fire_s3_d1{false};
    Reg<bool> chnl_fire_s3_d2{false};
    Reg<bool> chnl_fire_s4_d1{false};

    L2CustomL1Hint customL1Hint;

    static bool s23Block(uint16_t s1_set, const L2TaskBundle& s) noexcept {
        return (s.set == s1_set) && !(s.mshrTask && !s.metaWen);
    }

public:
    void reset() {
        resetFinish.reset();
        resetIdx.reset();
        task_s3_valid.reset();
        task_s3_bits.reset();
        reqWayOH_s3.reset();
        task_s2_valid_d1.reset();
        task_s3_valid_hold2.reset();
        task_s4_valid.reset();
        task_s4_bits.reset();
        data_unready_s4.reset();
        data_s4.reset();
        ren_s4.reset();
        need_write_releaseBuf_s4.reset();
        isD_s4.reset(); isTXREQ_s4.reset(); isTXRSP_s4.reset(); isTXDAT_s4.reset();
        tagError_s4.reset(); dataError_s4.reset(); l2Error_s4.reset();
        task_s5_valid.reset();
        task_s5_bits.reset();
        ren_s5.reset();
        data_s5.reset();
        need_write_releaseBuf_s5.reset();
        isD_s5.reset(); isTXREQ_s5.reset(); isTXRSP_s5.reset(); isTXDAT_s5.reset();
        tagError_s5.reset(); dataMetaError_s5.reset(); l2TagError_s5.reset();
        chnl_fire_s3_d1.reset();
        chnl_fire_s3_d2.reset();
        chnl_fire_s4_d1.reset();
        cdp_dr_hit_d1.reset(); cdp_dr_hit_d2.reset();
        cdp_dr_pfsrc_d1.reset(); cdp_dr_pfsrc_d2.reset();
        cdp_hit_depth_d1.reset(); cdp_hit_depth_d2.reset();
        cdp_hit_pfsrc_d1.reset(); cdp_hit_pfsrc_d2.reset();
        cdp_ref_trig_d1.reset(); cdp_ref_trig_d2.reset();
        cdp_ref_data_d1.reset(); cdp_ref_data_d2.reset();
        cdp_ref_depth_d1.reset(); cdp_ref_depth_d2.reset();
        cdp_ref_pfsrc_d1.reset(); cdp_ref_pfsrc_d2.reset();
        customL1Hint.reset();
    }

    [[nodiscard]] bool taskS3Valid() const noexcept { return task_s3_valid.q; }

    void computeBlockAndStatus(bool task_s2_valid, const L2TaskBundle& task_s2_bits,
                               const L2EntranceStatus& s1_st,
                               const L2ReplacerResult& replResp,
                               bool& toReqBuf0, bool& toReqBuf1,
                               L2BlockInfo& toReqArb,
                               std::array<L2PipeStatus, 3>& status_toD,
                               std::array<L2PipeStatus, 3>& status_toTX) const noexcept {
        toReqBuf0 = task_s2_valid && s23Block(s1_st.a_set, task_s2_bits);
        toReqBuf1 = task_s3_valid.q && s23Block(s1_st.a_set, task_s3_bits.q);

        toReqArb.blockC_s1 = task_s2_valid && s23Block(s1_st.c_set, task_s2_bits);
        toReqArb.blockB_s1 =
            (task_s2_valid && task_s2_bits.set == s1_st.b_set) ||
            (task_s3_valid.q && task_s3_bits.q.set == s1_st.b_set) ||
            (task_s4_valid.q && task_s4_bits.q.set == s1_st.b_set && task_s4_bits.q.tag == s1_st.b_tag) ||
            (task_s5_valid.q && task_s5_bits.q.set == s1_st.b_set && task_s5_bits.q.tag == s1_st.b_tag);
        toReqArb.blockA_s1 = false;
        toReqArb.blockG_s1 = task_s2_valid && s23Block(s1_st.g_set, task_s2_bits);

        const auto& r3 = task_s3_bits.q;
        bool mshr_refill_s3 = r3.mshrTask && r3.fromA() && (
            r3.opcode == TLOp::AccessAckData || r3.opcode == TLOp::HintAck ||
            r3.opcode == TLOp::Grant || r3.opcode == TLOp::GrantData);
        bool retry = replResp.validHold && replResp.retry;

        status_toD[0].valid = task_s3_valid.q && (r3.mshrTask ? (mshr_refill_s3 && !retry) : true);
        status_toD[0].channel = r3.channel;

        bool pendingD_s4 = task_s4_bits.q.fromA() && !task_s4_bits.q.mshrTask && !need_write_releaseBuf_s4.q &&
            (task_s4_bits.q.opcode == TLOp::GrantData || task_s4_bits.q.opcode == TLOp::Grant ||
             task_s4_bits.q.opcode == TLOp::AccessAckData);
        status_toD[1].valid = task_s4_valid.q && (isD_s4.q || pendingD_s4);
        status_toD[1].channel = task_s4_bits.q.channel;

        bool chnl_valid_s5 = task_s5_valid.q && !chnl_fire_s4_d1.q && !chnl_fire_s3_d2.q;
        status_toD[2].valid = chnl_valid_s5 && isD_s5.q;
        status_toD[2].channel = task_s5_bits.q.channel;

        status_toTX[0] = {task_s3_valid.q, r3.channel, r3.txChannel, r3.mshrTask};
        status_toTX[1] = {task_s4_valid.q, task_s4_bits.q.channel, task_s4_bits.q.txChannel, task_s4_bits.q.mshrTask};
        status_toTX[2] = {task_s5_valid.q, task_s5_bits.q.channel, task_s5_bits.q.txChannel, task_s5_bits.q.mshrTask};
    }

    void evalComb(uint8_t sliceId,
                  bool task_s2_valid, const L2TaskBundle& task_s2_bits,
                  bool mshrHint_valid, const L2TaskBundle& mshrHint_bits,
                  bool sinkCHint_valid, const L2TaskBundle& sinkCHint_bits,
                  const L2DirResult& dirResult_s3,
                  const L2MetaEntry& metaOnHit_s3,
                  uint8_t dirWayOH_s3, uint8_t dirReplWayOH_s3,
                  bool /*replResp_valid*/, const L2ReplacerResult& replResp,
                  bool retryFastFwd_s2,
                  uint8_t mshr_alloc_ptr,
                  const L2Block512& c_releaseData_s3,
                  bool /*refillBufResp_s3_valid*/, const L2Block512& refillBufResp_s3_bits,
                  bool releaseBufResp_s3_valid, const L2Block512& releaseBufResp_s3_bits,
                  const L2Block512& ds_rdata_s5,
                  bool toSourceD_ready, bool toTXREQ_ready, bool toTXRSP_ready, bool toTXDAT_ready,
                  bool l1Hint_ready,
                  bool& mshr_alloc_valid, L2MSHRRequest& mshr_alloc_bits,
                  bool& ds_en_s3, bool& ds_req_valid, uint16_t& ds_set, uint8_t& ds_way, bool& ds_wen, L2Block512& ds_wdata,
                  L2MetaWrite& metaWReq, L2TagWrite& tagWReq,
                  L2BufWrite& releaseBufWrite,
                  L2NestedWriteback& nestedwb, L2Block512& nestedwbData,
                  bool& toSourceD_valid, L2TaskWithData& toSourceD_bits,
                  bool& toTXREQ_valid, chi::ChiReqFull& toTXREQ_bits,
                  bool& toTXRSP_valid, L2TaskBundle& toTXRSP_bits,
                  bool& toTXDAT_valid, L2TaskWithData& toTXDAT_bits,
                  L2HintInside& l1Hint_out,
                  bool& pft_train_valid, L2SlicePrefetchTrain& pft_train_bits,
                  bool& cdp_trig_valid, L2CDPDetectTask512& cdp_trig_bits,
                  bool& error_valid, bool& error_bits_valid, uint64_t& error_address) {
        const auto& req_s3 = task_s3_bits.q;
        const auto& meta_s3 = dirResult_s3.meta;

        bool mshr_req_s3 = req_s3.mshrTask;
        bool sinkA_req_s3 = !mshr_req_s3 && req_s3.fromA();
        bool sinkB_req_s3 = !mshr_req_s3 && req_s3.fromB();
        bool sinkC_req_s3 = !mshr_req_s3 && req_s3.fromC();

        bool req_acquire_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::AcquireBlock || req_s3.opcode == TLOp::AcquirePerm);
        bool req_acquireBlock_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::AcquireBlock);
        bool req_prefetch_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::Hint);
        bool req_get_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::Get);
        bool req_cbo_clean_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::CBOClean);
        bool req_cbo_flush_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::CBOFlush);
        bool req_cbo_inval_s3 = sinkA_req_s3 && (req_s3.opcode == TLOp::CBOInval);
        bool cmo_cbo_s3 = req_cbo_clean_s3 || req_cbo_flush_s3 || req_cbo_inval_s3;

        bool mshr_grant_s3 = mshr_req_s3 && req_s3.fromA() && (req_s3.opcode == TLOp::Grant || req_s3.opcode == TLOp::GrantData);
        bool mshr_grantdata_s3 = mshr_req_s3 && req_s3.fromA() && (req_s3.opcode == TLOp::GrantData);
        bool mshr_accessackdata_s3 = mshr_req_s3 && req_s3.fromA() && (req_s3.opcode == TLOp::AccessAckData);
        bool mshr_hintack_s3 = mshr_req_s3 && req_s3.fromA() && (req_s3.opcode == TLOp::HintAck);
        bool mshr_cmoresp_s3 = mshr_req_s3 && req_s3.fromA() && (req_s3.opcode == TLOp::CBOAck);

        bool mshr_snpRespX_s3 = mshr_req_s3 && req_s3.toTXRSP() &&
            (req_s3.chiOpcode == chi::RspOp::SnpResp || req_s3.chiOpcode == chi::RspOp::SnpRespFwded);
        bool mshr_snpRespDataX_s3 = mshr_req_s3 && req_s3.toTXDAT() &&
            (req_s3.chiOpcode == chi::DatOp::SnpRespData || req_s3.chiOpcode == chi::DatOp::SnpRespDataPtl ||
             req_s3.chiOpcode == chi::DatOp::SnpRespDataFwded);
        bool mshr_dct_s3 = mshr_req_s3 && req_s3.toTXDAT() && (req_s3.chiOpcode == chi::DatOp::CompData);
        bool mshr_writeCleanFull_s3 = mshr_req_s3 && req_s3.toTXREQ() && (req_s3.chiOpcode == chi::ReqOp::WriteCleanFull);
        bool mshr_writeBackFull_s3 = mshr_req_s3 && req_s3.toTXREQ() && (req_s3.chiOpcode == chi::ReqOp::WriteBackFull);
        bool mshr_writeEvictFull_s3 = mshr_req_s3 && req_s3.toTXREQ() && (req_s3.chiOpcode == chi::ReqOp::WriteEvictFull);
        bool mshr_writeEvictOrEvict_s3 = mshr_req_s3 && req_s3.toTXREQ() && (req_s3.chiOpcode == chi::ReqOp::WriteEvictOrEvict);
        bool mshr_evict_s3 = mshr_req_s3 && req_s3.toTXREQ() && (req_s3.chiOpcode == chi::ReqOp::Evict);
        bool mshr_cbWrData_s3 = mshr_req_s3 && req_s3.toTXDAT() && (req_s3.chiOpcode == chi::DatOp::CopyBackWrData);

        bool metaOnHit_has_clients_s3 = (metaOnHit_s3.clients != 0u);
        bool req_needT_s3 = MetaState::needT(req_s3.opcode, req_s3.param);

        bool cache_alias = req_acquire_s3 && dirResult_s3.hit && ((metaOnHit_s3.clients & 1u) != 0u) &&
                           (metaOnHit_s3.alias != req_s3.alias);

        L2DirResult nestable_dr_s3 = dirResult_s3;
        nestable_dr_s3.meta = metaOnHit_s3;
        if (req_s3.snpHitRelease) {
            nestable_dr_s3.hit = (req_s3.snpHitReleaseMeta.state != MetaState::INVALID);
            nestable_dr_s3.meta = req_s3.snpHitReleaseMeta;
            nestable_dr_s3.set = req_s3.set;
            nestable_dr_s3.tag = req_s3.tag;
        }
        const auto& nestable_meta_s3 = nestable_dr_s3.meta;

        bool tagError_s3 = dirResult_s3.error || meta_s3.tagErr;
        bool dataError_s3 = meta_s3.dataErr;
        bool l2Error_s3 = dirResult_s3.error;

        bool mshr_refill_s3 = mshr_accessackdata_s3 || mshr_hintack_s3 || mshr_grant_s3;
        bool replResp_valid_hold = replResp.validHold;
        bool retry = replResp_valid_hold && replResp.retry;
        bool need_repl = replResp_valid_hold && (replResp.meta.state != MetaState::INVALID) && req_s3.replTask;

        bool acquire_on_miss_s3 = req_acquire_s3 || req_prefetch_s3 || req_get_s3;
        bool acquire_on_hit_s3 = (metaOnHit_s3.state == MetaState::BRANCH) && req_needT_s3 && !req_prefetch_s3;
        bool need_acquire_s3_a = req_s3.fromA() && ((dirResult_s3.hit ? acquire_on_hit_s3 : acquire_on_miss_s3) || cmo_cbo_s3);
        bool need_probe_s3_a = dirResult_s3.hit && metaOnHit_has_clients_s3 && (
            (req_get_s3 && metaOnHit_s3.state == MetaState::TRUNK) ||
            (req_cbo_clean_s3 && metaOnHit_s3.state == MetaState::TRUNK) ||
            req_cbo_flush_s3 || req_cbo_inval_s3);
        bool need_release_s3_a = dirResult_s3.hit && (
            (req_cbo_clean_s3 && !need_probe_s3_a && metaOnHit_s3.dirty) ||
            (req_cbo_flush_s3 && MetaState::isValid(metaOnHit_s3.state)) ||
            (req_cbo_inval_s3 && MetaState::isValid(metaOnHit_s3.state)));
        bool need_cmoresp_s3_a = cmo_cbo_s3;
        bool need_compack_s3_a = !cmo_cbo_s3;
        bool need_mshr_s3_a = need_acquire_s3_a || need_probe_s3_a || cache_alias;

        bool expectFwd = chi::isSnpXFwd(req_s3.chiOpcode);
        bool canFwd = nestable_dr_s3.hit && !(req_s3.snpHitRelease ? req_s3.snpHitReleaseMeta.tagErr : metaOnHit_s3.tagErr);
        bool doFwd = expectFwd && canFwd;

        bool need_pprobe_stable = req_s3.fromB() &&
            (chi::isSnpOnceX(req_s3.chiOpcode) || chi::isSnpQuery(req_s3.chiOpcode) || chi::isSnpStashX(req_s3.chiOpcode)) &&
            dirResult_s3.hit && (metaOnHit_s3.state == MetaState::TRUNK) && metaOnHit_has_clients_s3;
        bool need_pprobe_toB = req_s3.fromB() &&
            (chi::isSnpToB(req_s3.chiOpcode) || req_s3.chiOpcode == chi::SnpOp::SnpCleanShared) &&
            dirResult_s3.hit && (metaOnHit_s3.state == MetaState::TRUNK) && metaOnHit_has_clients_s3;
        bool need_pprobe_toN = req_s3.fromB() &&
            (chi::isSnpUniqueX(req_s3.chiOpcode) || req_s3.chiOpcode == chi::SnpOp::SnpCleanInvalid ||
             chi::isSnpMakeInvalidX(req_s3.chiOpcode)) &&
            dirResult_s3.hit && metaOnHit_has_clients_s3;
        bool need_pprobe_nderr = req_s3.fromB() && metaOnHit_s3.tagErr && dirResult_s3.hit;
        bool need_pprobe_s3_b = need_pprobe_stable || need_pprobe_toB || need_pprobe_toN || need_pprobe_nderr;
        bool need_dct_s3_b = doFwd;
        bool need_mshr_s3_b = need_pprobe_s3_b || need_dct_s3_b;
        bool need_mshr_s3 = need_mshr_s3_a || need_mshr_s3_b;

        // MSHR alloc state
        L2FSMState alloc_state{};
        if (req_s3.fromA()) {
            alloc_state.s_refill = cmo_cbo_s3;
            alloc_state.w_replResp = cmo_cbo_s3 || dirResult_s3.hit;
            if (need_acquire_s3_a) {
                alloc_state.s_acquire = false;
                alloc_state.s_rcompack = !need_compack_s3_a;
                alloc_state.w_grantfirst = false;
                alloc_state.w_grantlast = false;
                alloc_state.w_grant = false;
            }
            if (cache_alias || need_probe_s3_a) {
                alloc_state.s_rprobe = false;
                alloc_state.w_rprobeackfirst = false;
                alloc_state.w_rprobeacklast = false;
            }
            if (need_release_s3_a) {
                alloc_state.s_release = false;
                alloc_state.w_releaseack = false;
            }
            if (need_cmoresp_s3_a) {
                alloc_state.s_cmoresp = false;
            }
        }
        if (req_s3.fromB()) {
            alloc_state.s_probeack = false;
            if (need_pprobe_s3_b) {
                alloc_state.s_pprobe = false;
                alloc_state.w_pprobeackfirst = false;
                alloc_state.w_pprobeacklast = false;
            }
            if (need_dct_s3_b) {
                alloc_state.s_dct = false;
            }
        }

        mshr_alloc_valid = task_s3_valid.q && !mshr_req_s3 && need_mshr_s3;
        mshr_alloc_bits.dirResult = nestable_dr_s3;
        mshr_alloc_bits.state = alloc_state;
        mshr_alloc_bits.task = req_s3;
        mshr_alloc_bits.task.bufIdx = 0u;
        mshr_alloc_bits.task.mshrTask = false;
        mshr_alloc_bits.task.aliasTask = cache_alias;
        mshr_alloc_bits.task.wayMask = 0u;

        // SinkA/B/C direct s3 responses
        bool sink_resp_s3_a_promoteT = dirResult_s3.hit && MetaState::isT(metaOnHit_s3.state);
        bool retToSrc = req_s3.retToSrc;
        bool neverRespData = chi::isSnpMakeInvalidX(req_s3.chiOpcode) ||
                             chi::isSnpStashX(req_s3.chiOpcode) ||
                             chi::isSnpQuery(req_s3.chiOpcode) ||
                             req_s3.chiOpcode == chi::SnpOp::SnpOnceFwd ||
                             req_s3.chiOpcode == chi::SnpOp::SnpUniqueFwd ||
                             req_s3.chiOpcode == chi::SnpOp::SnpPreferUniqueFwd;
        bool shouldRespData_dirty = nestable_dr_s3.hit &&
            (nestable_meta_s3.state == MetaState::TIP || nestable_meta_s3.state == MetaState::TRUNK) &&
            nestable_meta_s3.dirty;
        bool shouldRespData_once = nestable_dr_s3.hit && (nestable_meta_s3.state == MetaState::TIP) &&
            !nestable_meta_s3.dirty && (req_s3.chiOpcode == chi::SnpOp::SnpOnce);
        bool shouldRespData_fwd = nestable_dr_s3.hit && retToSrc && chi::isSnpXFwd(req_s3.chiOpcode);
        bool shouldRespData_nonFwd = nestable_dr_s3.hit && retToSrc && (nestable_meta_s3.state == MetaState::BRANCH) &&
            (req_s3.chiOpcode == chi::SnpOp::SnpOnce || req_s3.chiOpcode == chi::SnpOp::SnpUnique ||
             req_s3.chiOpcode == chi::SnpOp::SnpPreferUnique || chi::isSnpToBNonFwd(req_s3.chiOpcode));
        bool doRespData = (shouldRespData_dirty || shouldRespData_once || shouldRespData_fwd || shouldRespData_nonFwd) && !neverRespData;

        uint8_t respCacheState = chi::CohState::I;
        bool respPassDirty = doRespData && nestable_dr_s3.hit && MetaState::isT(nestable_meta_s3.state) &&
            nestable_meta_s3.dirty && (req_s3.chiOpcode != chi::SnpOp::SnpOnce || req_s3.snpHitRelease) &&
            !(chi::isSnpStashX(req_s3.chiOpcode) || chi::isSnpQuery(req_s3.chiOpcode));
        if (nestable_dr_s3.hit && !tagError_s3) {
            if (chi::isSnpToB(req_s3.chiOpcode)) {
                respCacheState = req_s3.snpHitReleaseToInval ? chi::CohState::I : chi::CohState::SC;
            }
            if (chi::isSnpOnceX(req_s3.chiOpcode) || chi::isSnpStashX(req_s3.chiOpcode) || chi::isSnpQuery(req_s3.chiOpcode)) {
                respCacheState = (nestable_meta_s3.state == MetaState::BRANCH) ? chi::CohState::SC
                               : (nestable_meta_s3.dirty ? chi::CohState::UD : chi::CohState::UC);
            }
            if (chi::isSnpOnceX(req_s3.chiOpcode)) {
                if (req_s3.snpHitReleaseToClean && nestable_meta_s3.dirty) respCacheState = chi::CohState::SC;
                if (req_s3.snpHitReleaseToInval) respCacheState = chi::CohState::I;
            }
            if (req_s3.chiOpcode == chi::SnpOp::SnpCleanShared) {
                respCacheState = MetaState::isT(nestable_meta_s3.state) ? chi::CohState::UC : chi::CohState::SC;
            }
        }
        uint8_t fwdCacheState = chi::CohState::I;
        bool fwdPassDirty = false;
        if (nestable_dr_s3.hit) {
            if (chi::isSnpToBFwd(req_s3.chiOpcode)) {
                fwdCacheState = req_s3.snpHitReleaseToInval ? chi::CohState::I : chi::CohState::SC;
            }
            if (req_s3.chiOpcode == chi::SnpOp::SnpUniqueFwd || req_s3.chiOpcode == chi::SnpOp::SnpPreferUniqueFwd) {
                if (nestable_meta_s3.state == MetaState::TIP && nestable_meta_s3.dirty) {
                    fwdCacheState = chi::CohState::UD;
                    fwdPassDirty = true;
                } else {
                    fwdCacheState = chi::CohState::UC;
                }
            }
        }

        // Directory write calculations
        bool wen_c = sinkC_req_s3 && MetaState::isParamFromT(req_s3.param) && ((req_s3.opcode & 1u) != 0u) && dirResult_s3.hit;
        bool wen_mshr = req_s3.dsWen && (
            mshr_snpRespX_s3 || mshr_snpRespDataX_s3 ||
            mshr_writeCleanFull_s3 || mshr_writeBackFull_s3 ||
            mshr_writeEvictFull_s3 || mshr_writeEvictOrEvict_s3 || mshr_evict_s3 ||
            (mshr_refill_s3 && !need_repl && !retry));
        bool wen = wen_c || wen_mshr;

        bool metaW_valid_s3_a = sinkA_req_s3 && !need_mshr_s3_a && !req_get_s3 && !req_prefetch_s3 && !cmo_cbo_s3;
        bool metaW_valid_s3_b = sinkB_req_s3 && !need_mshr_s3_b && dirResult_s3.hit &&
            (!(req_s3.chiOpcode == chi::SnpOp::SnpOnce) || (req_s3.snpHitReleaseToClean && req_s3.snpHitReleaseMeta.dirty)) &&
            !chi::isSnpStashX(req_s3.chiOpcode) && !chi::isSnpQuery(req_s3.chiOpcode) &&
            (metaOnHit_s3.state == MetaState::TIP || (metaOnHit_s3.state == MetaState::BRANCH && chi::isSnpToN(req_s3.chiOpcode)));
        bool metaW_valid_s3_c = sinkC_req_s3 && dirResult_s3.hit;
        bool metaW_valid_s3_mshr = mshr_req_s3 && req_s3.metaWen && !(mshr_refill_s3 && retry);
        bool metaW_valid_s3_cmo = req_cbo_inval_s3 && dirResult_s3.hit;

        L2MetaEntry metaW_s3_a{};
        metaW_s3_a.dirty = metaOnHit_s3.dirty;
        metaW_s3_a.state = (req_needT_s3 || sink_resp_s3_a_promoteT) ? MetaState::TRUNK : metaOnHit_s3.state;
        metaW_s3_a.clients = l2Error_s3 ? 0u : 1u;
        metaW_s3_a.alias = (req_get_s3 || req_prefetch_s3) ? metaOnHit_s3.alias : req_s3.alias;
        metaW_s3_a.prefetchSrc = meta_s3.prefetchSrc;
        metaW_s3_a.accessed = true;
        metaW_s3_a.tagErr = metaOnHit_s3.tagErr;
        metaW_s3_a.dataErr = metaOnHit_s3.dataErr;

        L2MetaEntry metaW_s3_b{};
        if (!chi::isSnpToN(req_s3.chiOpcode)) {
            metaW_s3_b.dirty = false;
            metaW_s3_b.state = (req_s3.chiOpcode == chi::SnpOp::SnpCleanShared) ? metaOnHit_s3.state : MetaState::BRANCH;
            metaW_s3_b.clients = metaOnHit_s3.clients;
            metaW_s3_b.alias = metaOnHit_s3.alias;
            metaW_s3_b.accessed = metaOnHit_s3.accessed;
            metaW_s3_b.tagErr = metaOnHit_s3.tagErr;
            metaW_s3_b.dataErr = metaOnHit_s3.dataErr;
            metaW_s3_b.prefetchSrc = metaOnHit_s3.prefetchSrc;
            metaW_s3_b.cdpPfDepth = metaOnHit_s3.cdpPfDepth;
        }

        L2MetaEntry metaW_s3_c{};
        metaW_s3_c.dirty = metaOnHit_s3.dirty || wen_c;
        metaW_s3_c.state = MetaState::isParamFromT(req_s3.param) ? MetaState::TIP : metaOnHit_s3.state;
        metaW_s3_c.clients = MetaState::isToN(req_s3.param) ? 0u : 1u;
        metaW_s3_c.alias = metaOnHit_s3.alias;
        metaW_s3_c.accessed = metaOnHit_s3.accessed;
        metaW_s3_c.tagErr = wen_c ? req_s3.denied : metaOnHit_s3.tagErr;
        metaW_s3_c.dataErr = wen_c ? req_s3.corrupt : metaOnHit_s3.dataErr;
        metaW_s3_c.prefetchSrc = metaOnHit_s3.prefetchSrc;
        metaW_s3_c.cdpPfDepth = metaOnHit_s3.cdpPfDepth;

        L2MetaEntry metaW_s3_mshr = req_s3.mergeA ? req_s3.aMergeTask.meta : req_s3.meta;
        metaW_s3_mshr.tagErr = req_s3.denied;
        metaW_s3_mshr.dataErr = req_s3.corrupt;

        uint8_t metaW_wayOH = (mshr_refill_s3 && req_s3.replTask) ? dirReplWayOH_s3
                            : (mshr_req_s3 ? reqWayOH_s3.q : dirWayOH_s3);

        metaWReq.valid = !resetFinish.q || (task_s3_valid.q && (
            metaW_valid_s3_a || metaW_valid_s3_b || metaW_valid_s3_c || metaW_valid_s3_mshr || metaW_valid_s3_cmo));
        metaWReq.set = resetFinish.q ? req_s3.set : resetIdx.q;
        metaWReq.wayOH = resetFinish.q ? metaW_wayOH : 0xFFu;
        if (!resetFinish.q) metaWReq.wmeta = L2MetaEntry{};
        else if (metaW_valid_s3_a) metaWReq.wmeta = metaW_s3_a;
        else if (metaW_valid_s3_b) metaWReq.wmeta = metaW_s3_b;
        else if (metaW_valid_s3_c) metaWReq.wmeta = metaW_s3_c;
        else if (metaW_valid_s3_mshr) metaWReq.wmeta = metaW_s3_mshr;
        else metaWReq.wmeta = L2MetaEntry{};

        tagWReq.valid = task_s3_valid.q && req_s3.tagWen && mshr_refill_s3 && !retry;
        tagWReq.set = req_s3.set;
        tagWReq.wayOH = (mshr_refill_s3 && req_s3.replTask) ? dirReplWayOH_s3 : reqWayOH_s3.q;
        tagWReq.wtag = req_s3.tag;

        // sink_resp_s3
        bool sink_resp_s3_valid = task_s3_valid.q && !mshr_req_s3 && !need_mshr_s3;
        L2TaskBundle sink_resp_s3 = req_s3;
        sink_resp_s3.mshrId = static_cast<uint8_t>(0x8u + sink_resp_s3.sourceId);
        if (req_s3.fromA()) {
            sink_resp_s3.opcode = odOpGen(req_s3.opcode);
            sink_resp_s3.param = req_acquire_s3
                ? ((req_s3.param == TLPerm::NtoB && !sink_resp_s3_a_promoteT) ? TLPerm::toB : TLPerm::toT)
                : 0u;
        } else if (req_s3.fromB()) {
            sink_resp_s3.opcode = 0u;
            sink_resp_s3.param = 0u;
            sink_resp_s3.tgtID = req_s3.srcID;
            sink_resp_s3.srcID = req_s3.tgtID;
            sink_resp_s3.txnID = req_s3.txnID;
            sink_resp_s3.dbID = 0u;
            sink_resp_s3.pCrdType = 0u;
            sink_resp_s3.chiOpcode = (!doFwd && !doRespData) ? chi::RspOp::SnpResp
                                   : (doFwd && !doRespData)  ? chi::RspOp::SnpRespFwded
                                   : (!doFwd && doRespData)  ? chi::DatOp::SnpRespData
                                                             : chi::DatOp::SnpRespDataFwded;
            sink_resp_s3.resp = chi::CohState::setPD(respCacheState, respPassDirty && doRespData);
            sink_resp_s3.fwdState = chi::CohState::setPD(fwdCacheState, fwdPassDirty);
            sink_resp_s3.txChannel = doRespData ? 0x4u : 0x2u;
            sink_resp_s3.size = 6u;
            sink_resp_s3.meta = metaW_s3_b;
            sink_resp_s3.metaWen = metaW_valid_s3_b;
        } else {
            sink_resp_s3.opcode = TLOp::ReleaseAck;
            sink_resp_s3.param = 0u;
        }

        L2TaskBundle source_req_s3 = sink_resp_s3_valid ? sink_resp_s3 : req_s3;
        source_req_s3.isKeyword = req_s3.isKeyword;

        const L2Block512& data_s3 = releaseBufResp_s3_valid ? releaseBufResp_s3_bits : refillBufResp_s3_bits;
        bool hasData_s3_tl = (source_req_s3.opcode & 1u) != 0u;
        bool hasData_s3_chi = source_req_s3.toTXDAT();
        bool hasData_s3 = hasData_s3_tl || hasData_s3_chi;

        bool need_data_a = dirResult_s3.hit && (req_get_s3 || req_acquireBlock_s3);
        bool need_data_b = sinkB_req_s3 && (doRespData || doFwd || (nestable_dr_s3.hit && nestable_meta_s3.state == MetaState::TRUNK));
        bool need_data_mshr_repl = mshr_refill_s3 && need_repl && !retry;
        bool need_data_cmo = cmo_cbo_s3 && nestable_dr_s3.hit && nestable_meta_s3.dirty;
        bool ren = need_data_a || need_data_b || need_data_mshr_repl || need_data_cmo;

        ds_en_s3 = task_s3_valid.q && (ren || wen);
        ds_req_valid = task_s3_valid_hold2.q && (ren || wen);
        ds_way = (mshr_refill_s3 && req_s3.replTask) ? replResp.way : (mshr_req_s3 ? req_s3.way : dirResult_s3.way);
        ds_set = req_s3.set;
        ds_wen = wen;
        ds_wdata = (!mshr_req_s3) ? c_releaseData_s3 : (req_s3.useProbeData ? releaseBufResp_s3_bits : refillBufResp_s3_bits);

        bool need_write_releaseBuf = need_probe_s3_a || cache_alias ||
                                     (need_data_b && need_mshr_s3_b) || need_data_mshr_repl || need_data_cmo;

        bool data_unready_s3 = hasData_s3 && !mshr_req_s3;
        bool data_unready_s3_tl = hasData_s3_tl && !mshr_req_s3;

        // Note: d_s3_latch == true, txdat_s3_latch == true in MainPipe.scala:644-645
        bool isD_s3 = mshr_req_s3
            ? (mshr_cmoresp_s3 || (mshr_refill_s3 && !retry))
            : (req_s3.fromC() || (req_s3.fromA() && !need_mshr_s3_a && !data_unready_s3_tl && req_s3.opcode != TLOp::Hint));
        bool isD_s3_ready = mshr_req_s3
            ? (mshr_cmoresp_s3 || (mshr_refill_s3 && !retry))
            : req_s3.fromC();
        bool isTXRSP_s3 = mshr_req_s3
            ? mshr_snpRespX_s3
            : (req_s3.fromB() && !need_mshr_s3_b && !hasData_s3);
        bool isTXDAT_s3 = mshr_req_s3
            ? (mshr_snpRespDataX_s3 || mshr_cbWrData_s3 || mshr_dct_s3)
            : (req_s3.fromB() && !need_mshr_s3_b &&
               (doRespData && (!data_unready_s3 || (req_s3.snpHitRelease && req_s3.snpHitReleaseWithData))));
        bool isTXDAT_s3_ready = mshr_req_s3
            ? (mshr_snpRespDataX_s3 || mshr_cbWrData_s3 || mshr_dct_s3)
            : false;
        bool isTXREQ_s3 = mshr_req_s3 && (
            mshr_writeBackFull_s3 || mshr_writeCleanFull_s3 ||
            mshr_writeEvictFull_s3 || mshr_writeEvictOrEvict_s3 || mshr_evict_s3);

        bool txreq_s3_v = task_s3_valid.q && isTXREQ_s3;
        bool txrsp_s3_v = task_s3_valid.q && isTXRSP_s3;
        bool txdat_s3_v = task_s3_valid.q && isTXDAT_s3_ready;
        bool d_s3_v     = task_s3_valid.q && isD_s3_ready;

        chi::ChiReqFull txreq_s3_b = source_req_s3.toCHIREQ();
        L2TaskBundle txrsp_s3_b = source_req_s3;
        L2TaskWithData txdat_s3_b{source_req_s3, data_s3};
        L2TaskWithData d_s3_b{source_req_s3, data_s3};
        d_s3_b.task.opcode = mshr_req_s3 ? req_s3.opcode : sink_resp_s3.opcode;

        // Nested writeback output
        nestedwb.set = req_s3.set;
        nestedwb.tag = req_s3.tag;
        nestedwb.c_set_dirty = task_s3_valid.q && req_s3.fromC() && req_s3.opcode == TLOp::ReleaseData && req_s3.param == TLPerm::TtoN;
        nestedwb.c_set_tip   = task_s3_valid.q && req_s3.fromC() && req_s3.opcode == TLOp::Release && req_s3.param == TLPerm::TtoN;
        nestedwb.b_inv_dirty = task_s3_valid.q && req_s3.fromB() && source_req_s3.snpHitReleaseToInval &&
                               !(chi::isSnpStashX(req_s3.chiOpcode) || chi::isSnpQuery(req_s3.chiOpcode));
        nestedwb.b_toB   = task_s3_valid.q && req_s3.fromB() && source_req_s3.metaWen && (source_req_s3.meta.state == MetaState::BRANCH);
        nestedwb.b_toN   = task_s3_valid.q && req_s3.fromB() && source_req_s3.metaWen && (source_req_s3.meta.state == MetaState::INVALID);
        nestedwb.b_toClean = task_s3_valid.q && req_s3.fromB() && source_req_s3.metaWen && !source_req_s3.meta.dirty;
        nestedwbData = c_releaseData_s3;

        // Stage 4 outputs
        bool chnl_valid_s4 = task_s4_valid.q && !chnl_fire_s3_d1.q;
        bool d_s4_v = chnl_valid_s4 && isD_s4.q &&
            !((task_s4_bits.q.opcode == TLOp::Grant && task_s4_bits.q.fromA() && !task_s4_bits.q.mshrTask) &&
              !need_write_releaseBuf_s4.q);
        bool txreq_s4_v = chnl_valid_s4 && isTXREQ_s4.q;
        bool txrsp_s4_v = chnl_valid_s4 && isTXRSP_s4.q;
        bool txdat_s4_v = chnl_valid_s4 && isTXDAT_s4.q;

        L2TaskWithData d_s4_b{task_s4_bits.q, data_s4.q};
        chi::ChiReqFull txreq_s4_b = task_s4_bits.q.toCHIREQ();
        L2TaskBundle txrsp_s4_b = task_s4_bits.q;
        L2TaskWithData txdat_s4_b{task_s4_bits.q, data_s4.q};

        // Stage 5 outputs
        bool dataError_s5_w = dataMetaError_s5.q;
        bool l2Error_s5_w = l2TagError_s5.q;
        const L2Block512& out_data_s5 = (task_s5_bits.q.mshrTask || task_s5_bits.q.snpHitReleaseWithData)
                                            ? data_s5.q : ds_rdata_s5;

        releaseBufWrite = L2BufWrite{};
        releaseBufWrite.valid = task_s5_valid.q && need_write_releaseBuf_s5.q;
        releaseBufWrite.id = task_s5_bits.q.mshrId;
        releaseBufWrite.data = ds_rdata_s5;
        releaseBufWrite.beatMask = 0x3u;

        bool chnl_valid_s5 = task_s5_valid.q && !chnl_fire_s4_d1.q && !chnl_fire_s3_d2.q;
        bool d_s5_v = chnl_valid_s5 && isD_s5.q;
        bool txreq_s5_v = chnl_valid_s5 && isTXREQ_s5.q;
        bool txrsp_s5_v = chnl_valid_s5 && isTXRSP_s5.q;
        bool txdat_s5_v = chnl_valid_s5 && isTXDAT_s5.q;

        L2TaskWithData d_s5_b{task_s5_bits.q, out_data_s5};
        if (!(task_s5_bits.q.mshrTask || task_s5_bits.q.snpHitReleaseWithData)) {
            d_s5_b.task.denied = tagError_s5.q;
            d_s5_b.task.corrupt = dataError_s5_w;
        }
        chi::ChiReqFull txreq_s5_b = task_s5_bits.q.toCHIREQ();
        L2TaskBundle txrsp_s5_b = task_s5_bits.q;
        txrsp_s5_b.denied = tagError_s5.q;
        L2TaskWithData txdat_s5_b{task_s5_bits.q, out_data_s5};
        txdat_s5_b.task.denied = tagError_s5.q;
        txdat_s5_b.task.corrupt = task_s5_bits.q.corrupt || dataError_s5_w;

        // Static priority Arbiter3: s5 > s4 > s3
        toSourceD_valid = d_s5_v || d_s4_v || d_s3_v;
        toSourceD_bits = d_s5_v ? d_s5_b : (d_s4_v ? d_s4_b : d_s3_b);
        bool d_s4_fire = d_s4_v && toSourceD_ready && !d_s5_v;
        bool d_s3_fire = d_s3_v && toSourceD_ready && !d_s5_v && !d_s4_v;

        toTXREQ_valid = txreq_s5_v || txreq_s4_v || txreq_s3_v;
        toTXREQ_bits = txreq_s5_v ? txreq_s5_b : (txreq_s4_v ? txreq_s4_b : txreq_s3_b);
        bool txreq_s4_fire = txreq_s4_v && toTXREQ_ready && !txreq_s5_v;
        bool txreq_s3_fire = txreq_s3_v && toTXREQ_ready && !txreq_s5_v && !txreq_s4_v;

        toTXRSP_valid = txrsp_s5_v || txrsp_s4_v || txrsp_s3_v;
        toTXRSP_bits = txrsp_s5_v ? txrsp_s5_b : (txrsp_s4_v ? txrsp_s4_b : txrsp_s3_b);
        bool txrsp_s4_fire = txrsp_s4_v && toTXRSP_ready && !txrsp_s5_v;
        bool txrsp_s3_fire = txrsp_s3_v && toTXRSP_ready && !txrsp_s5_v && !txrsp_s4_v;

        toTXDAT_valid = txdat_s5_v || txdat_s4_v || txdat_s3_v;
        toTXDAT_bits = txdat_s5_v ? txdat_s5_b : (txdat_s4_v ? txdat_s4_b : txdat_s3_b);
        bool txdat_s4_fire = txdat_s4_v && toTXDAT_ready && !txdat_s5_v;
        bool txdat_s3_fire = txdat_s3_v && toTXDAT_ready && !txdat_s5_v && !txdat_s4_v;

        bool chnl_fire_s3 = d_s3_fire || txreq_s3_fire || txrsp_s3_fire || txdat_s3_fire;
        bool req_drop_s3 = (!need_write_releaseBuf && ((!mshr_req_s3 && need_mshr_s3) || chnl_fire_s3)) ||
                           (mshr_refill_s3 && retry);

        bool chnl_fire_s4 = d_s4_fire || txreq_s4_fire || txrsp_s4_fire || txdat_s4_fire;
        bool req_drop_s4 = !need_write_releaseBuf_s4.q && chnl_fire_s4;

        // CustomL1Hint
        L2TaskBundle hint_s3_task = req_s3;
        hint_s3_task.opcode = sink_resp_s3_valid ? sink_resp_s3.opcode : req_s3.opcode;
        customL1Hint.evalComb(sliceId, mshrHint_valid, mshrHint_bits,
                              sinkCHint_valid, sinkCHint_bits,
                              retryFastFwd_s2 && task_s2_valid,
                              task_s3_valid.q, hint_s3_task, need_mshr_s3_a,
                              l1Hint_ready, l1Hint_out);

        error_valid = task_s5_valid.q;
        error_bits_valid = l2Error_s5_w;
        error_address = makeSliceAddress(task_s5_bits.q.tag, task_s5_bits.q.set, task_s5_bits.q.off);

        // Prefetch train (MainPipe.scala:722-785)
        bool cdp_vpn_tv = task_s3_valid.q && (((req_acquire_s3 || req_get_s3) && req_s3.needHint) || req_s3.mergeA);
        bool cdp_flt_hit = task_s3_valid.q && (((req_acquire_s3 || req_get_s3) && req_s3.needHint && dirResult_s3.hit) || req_s3.mergeA);
        bool cdp_flt_evict = task_s3_valid.q && mshr_refill_s3 && req_s3.replTask &&
                             !replResp.retry && !replResp.meta.accessed &&
                             replResp.meta.prefetch && (replResp.meta.prefetchSrc == PfSrc::CDP);
        bool is_cdp_tr = cdp_vpn_tv || cdp_flt_hit || cdp_flt_evict;
        bool is_oth_tr = task_s3_valid.q &&
                         (((req_acquire_s3 || req_get_s3) && req_s3.needHint && (!dirResult_s3.hit || metaOnHit_s3.prefetch)) ||
                          req_s3.mergeA);
        pft_train_valid = is_oth_tr || is_cdp_tr;
        pft_train_bits = L2SlicePrefetchTrain{};
        pft_train_bits.tag = req_s3.tag;
        pft_train_bits.set = req_s3.set;
        pft_train_bits.needT = req_s3.mergeA ? MetaState::needT(req_s3.aMergeTask.opcode, req_s3.aMergeTask.param) : req_needT_s3;
        pft_train_bits.source = req_s3.mergeA ? req_s3.aMergeTask.sourceId : req_s3.sourceId;
        pft_train_bits.vaddr = req_s3.mergeA ? req_s3.aMergeTask.vaddr : req_s3.vaddr;
        pft_train_bits.hit = req_s3.mergeA ? true : dirResult_s3.hit;
        pft_train_bits.prefetched = req_s3.mergeA ? true : metaOnHit_s3.prefetch;
        pft_train_bits.pfsource = req_s3.mergeA ? req_s3.meta.prefetchSrc : metaOnHit_s3.prefetchSrc;
        pft_train_bits.reqsource = req_s3.reqSource;
        pft_train_bits.evict_tag = replResp.tag;
        pft_train_bits.evict_set = replResp.set;
        pft_train_bits.cdp_vpn_train_valid = cdp_vpn_tv;
        pft_train_bits.cdp_filter_train_hit = cdp_flt_hit;
        pft_train_bits.cdp_filter_train_evict = cdp_flt_evict;
        pft_train_bits.is_cdp_train = is_cdp_tr;
        pft_train_bits.is_other_train = is_oth_tr;

        // CDP detect trigger s5 output + s3->s4->s5 delay regs (MainPipe.scala:908-938)
        bool req_s5_sinkA = !task_s5_bits.q.mshrTask && task_s5_bits.q.fromA();
        bool req_s5_acq_blk = req_s5_sinkA && (task_s5_bits.q.opcode == TLOp::GrantData);
        bool from_eligible_pf = (cdp_dr_pfsrc_d2.q == PfSrc::CDP || cdp_dr_pfsrc_d2.q == PfSrc::SMS ||
                                 cdp_dr_pfsrc_d2.q == PfSrc::BOP || cdp_dr_pfsrc_d2.q == PfSrc::PBOP);
        bool is_hit_trig_s5 = task_s5_valid.q && cdp_dr_hit_d2.q && req_s5_acq_blk && from_eligible_pf;
        bool is_ref_trig_s5 = cdp_ref_trig_d2.q;

        cdp_trig_valid = is_hit_trig_s5 || is_ref_trig_s5;
        const L2Block512& trig_blk = is_hit_trig_s5 ? out_data_s5 : cdp_ref_data_d2.q;
        for (size_t b = 0; b < 2; ++b) {
            for (size_t w = 0; w < 4; ++w) {
                cdp_trig_bits.data[b * 4 + w] = trig_blk.beats[b].words[w];
            }
        }
        cdp_trig_bits.pfDepth  = is_hit_trig_s5 ? cdp_hit_depth_d2.q : cdp_ref_depth_d2.q;
        cdp_trig_bits.pfSource = is_hit_trig_s5 ? cdp_hit_pfsrc_d2.q : cdp_ref_pfsrc_d2.q;
        cdp_trig_bits.isHit    = is_hit_trig_s5;

        cdp_dr_hit_d1.d   = dirResult_s3.hit;
        cdp_dr_hit_d2.d   = cdp_dr_hit_d1.q;
        cdp_dr_pfsrc_d1.d = dirResult_s3.meta.prefetchSrc;
        cdp_dr_pfsrc_d2.d = cdp_dr_pfsrc_d1.q;
        cdp_hit_depth_d1.d = dirResult_s3.meta.cdpPfDepth;
        cdp_hit_depth_d2.d = cdp_hit_depth_d1.q;
        cdp_hit_pfsrc_d1.d = dirResult_s3.meta.accessed ? PfSrc::NoWhere : dirResult_s3.meta.prefetchSrc;
        cdp_hit_pfsrc_d2.d = cdp_hit_pfsrc_d1.q;
        cdp_ref_trig_d1.d  = task_s3_valid.q && (mshr_grantdata_s3 || mshr_hintack_s3);
        cdp_ref_trig_d2.d  = cdp_ref_trig_d1.q;
        cdp_ref_data_d1.d  = req_s3.useProbeData ? releaseBufResp_s3_bits : refillBufResp_s3_bits;
        cdp_ref_data_d2.d  = cdp_ref_data_d1.q;
        cdp_ref_depth_d1.d = metaW_s3_mshr.cdpPfDepth;
        cdp_ref_depth_d2.d = cdp_ref_depth_d1.q;
        cdp_ref_pfsrc_d1.d = metaW_s3_mshr.prefetchSrc;
        cdp_ref_pfsrc_d2.d = cdp_ref_pfsrc_d1.q;

        // Next stage latches
        task_s3_valid.d = task_s2_valid;
        task_s3_bits.d = task_s2_valid ? task_s2_bits : task_s3_bits.q;
        reqWayOH_s3.update(static_cast<uint8_t>(1u << (task_s2_bits.way & 7u)), task_s2_valid);
        task_s2_valid_d1.d = task_s2_valid;
        task_s3_valid_hold2.update(task_s2_valid, !task_s2_valid_d1.q);

        bool s3_to_s4 = task_s3_valid.q && !req_drop_s3;
        task_s4_valid.d = s3_to_s4;
        if (s3_to_s4) {
            L2TaskBundle next_s4 = source_req_s3;
            if (!req_s3.mshrTask && need_mshr_s3) {
                next_s4.mshrId = mshr_alloc_ptr;
            }
            task_s4_bits.d = next_s4;
            data_unready_s4.d = data_unready_s3;
            data_s4.d = data_s3;
            ren_s4.d = ren;
            need_write_releaseBuf_s4.d = need_write_releaseBuf;
            isD_s4.d = isD_s3;
            isTXREQ_s4.d = isTXREQ_s3;
            isTXRSP_s4.d = isTXRSP_s3;
            isTXDAT_s4.d = isTXDAT_s3;
            tagError_s4.d = tagError_s3;
            dataError_s4.d = dataError_s3;
            l2Error_s4.d = l2Error_s3;
        } else {
            task_s4_bits.d = task_s4_bits.q;
            data_unready_s4.d = data_unready_s4.q;
            data_s4.d = data_s4.q;
            ren_s4.d = ren_s4.q;
            need_write_releaseBuf_s4.d = need_write_releaseBuf_s4.q;
            isD_s4.d = isD_s4.q;
            isTXREQ_s4.d = isTXREQ_s4.q;
            isTXRSP_s4.d = isTXRSP_s4.q;
            isTXDAT_s4.d = isTXDAT_s4.q;
            tagError_s4.d = tagError_s4.q;
            dataError_s4.d = dataError_s4.q;
            l2Error_s4.d = l2Error_s4.q;
        }

        bool pendingTXDAT_s4 = task_s4_bits.q.fromB() && !task_s4_bits.q.mshrTask && task_s4_bits.q.toTXDAT();
        bool pendingD_s4 = task_s4_bits.q.fromA() && !task_s4_bits.q.mshrTask && !need_write_releaseBuf_s4.q &&
            (task_s4_bits.q.opcode == TLOp::GrantData || task_s4_bits.q.opcode == TLOp::Grant ||
             task_s4_bits.q.opcode == TLOp::AccessAckData);
        bool s4_to_s5 = task_s4_valid.q &&
            ((need_write_releaseBuf_s4.q || pendingD_s4 || pendingTXDAT_s4) || !req_drop_s4);
        task_s5_valid.d = s4_to_s5;
        if (s4_to_s5) {
            task_s5_bits.d = task_s4_bits.q;
            ren_s5.d = ren_s4.q;
            data_s5.d = data_s4.q;
            need_write_releaseBuf_s5.d = need_write_releaseBuf_s4.q;
            isD_s5.d = isD_s4.q || pendingD_s4;
            isTXREQ_s5.d = isTXREQ_s4.q;
            isTXRSP_s5.d = isTXRSP_s4.q;
            isTXDAT_s5.d = isTXDAT_s4.q || pendingTXDAT_s4;
            tagError_s5.d = tagError_s4.q;
            dataMetaError_s5.d = dataError_s4.q;
            l2TagError_s5.d = l2Error_s4.q;
        } else {
            task_s5_bits.d = task_s5_bits.q;
            ren_s5.d = ren_s5.q;
            data_s5.d = data_s5.q;
            need_write_releaseBuf_s5.d = need_write_releaseBuf_s5.q;
            isD_s5.d = isD_s5.q;
            isTXREQ_s5.d = isTXREQ_s5.q;
            isTXRSP_s5.d = isTXRSP_s5.q;
            isTXDAT_s5.d = isTXDAT_s5.q;
            tagError_s5.d = tagError_s5.q;
            dataMetaError_s5.d = dataMetaError_s5.q;
            l2TagError_s5.d = l2TagError_s5.q;
        }

        chnl_fire_s3_d1.d = chnl_fire_s3;
        chnl_fire_s3_d2.d = chnl_fire_s3_d1.q;
        chnl_fire_s4_d1.d = chnl_fire_s4;

        resetFinish.d = resetFinish.q || (resetIdx.q == 0u);
        resetIdx.d = (!resetFinish.q) ? static_cast<uint16_t>(resetIdx.q - 1u) : resetIdx.q;
    }

    void posedge() {
        resetFinish.posedge();
        resetIdx.posedge();
        task_s3_valid.posedge();
        task_s3_bits.posedge();
        reqWayOH_s3.posedge();
        task_s2_valid_d1.posedge();
        task_s3_valid_hold2.posedge();
        task_s4_valid.posedge();
        task_s4_bits.posedge();
        data_unready_s4.posedge();
        data_s4.posedge();
        ren_s4.posedge();
        need_write_releaseBuf_s4.posedge();
        isD_s4.posedge(); isTXREQ_s4.posedge(); isTXRSP_s4.posedge(); isTXDAT_s4.posedge();
        tagError_s4.posedge(); dataError_s4.posedge(); l2Error_s4.posedge();
        task_s5_valid.posedge();
        task_s5_bits.posedge();
        ren_s5.posedge();
        data_s5.posedge();
        need_write_releaseBuf_s5.posedge();
        isD_s5.posedge(); isTXREQ_s5.posedge(); isTXRSP_s5.posedge(); isTXDAT_s5.posedge();
        tagError_s5.posedge(); dataMetaError_s5.posedge(); l2TagError_s5.posedge();
        chnl_fire_s3_d1.posedge();
        chnl_fire_s3_d2.posedge();
        chnl_fire_s4_d1.posedge();
        cdp_dr_hit_d1.posedge(); cdp_dr_hit_d2.posedge();
        cdp_dr_pfsrc_d1.posedge(); cdp_dr_pfsrc_d2.posedge();
        cdp_hit_depth_d1.posedge(); cdp_hit_depth_d2.posedge();
        cdp_hit_pfsrc_d1.posedge(); cdp_hit_pfsrc_d2.posedge();
        cdp_ref_trig_d1.posedge(); cdp_ref_trig_d2.posedge();
        cdp_ref_data_d1.posedge(); cdp_ref_data_d2.posedge();
        cdp_ref_depth_d1.posedge(); cdp_ref_depth_d2.posedge();
        cdp_ref_pfsrc_d1.posedge(); cdp_ref_pfsrc_d2.posedge();
        customL1Hint.posedge();
    }
};

// =============================================================================
// 1:1 CoupledL2 Slice (Slice.scala)
// =============================================================================
struct L2SliceTLPorts {
    // Channel A
    bool a_valid = false;
    bool a_ready = false;
    uint8_t a_opcode = 0;
    uint8_t a_param = 0;
    uint8_t a_size = 6;
    uint8_t a_source = 0;
    uint64_t a_address = 0;
    uint8_t a_user_reqSource = 0;
    uint8_t a_user_alias = 0;
    uint64_t a_user_vaddr = 0;
    bool a_user_needHint = false;
    bool a_echo_isKeyword = false;
    bool a_corrupt = false;

    // Channel B
    bool b_valid = false;
    bool b_ready = false;
    uint8_t b_opcode = 0;
    uint8_t b_param = 0;
    uint64_t b_address = 0;
    L2Beat256 b_data{};

    // Channel C
    bool c_valid = false;
    bool c_ready = false;
    uint8_t c_opcode = 0;
    uint8_t c_param = 0;
    uint8_t c_size = 6;
    uint8_t c_source = 0;
    uint64_t c_address = 0;
    L2Beat256 c_data{};
    bool c_corrupt = false;

    // Channel D
    bool d_valid = false;
    bool d_ready = false;
    uint8_t d_opcode = 0;
    uint8_t d_param = 0;
    uint8_t d_size = 6;
    uint8_t d_source = 0;
    uint8_t d_sink = 0;
    bool d_denied = false;
    bool d_echo_isKeyword = false;
    L2Beat256 d_data{};
    bool d_corrupt = false;

    // Channel E
    bool e_valid = false;
    bool e_ready = false;
    uint8_t e_sink = 0;
};

class L2Slice {
private:
    L2Directory directory;
    L2DataStorage dataStorage;
    L2MSHRBuffer<2> refillBuf;
    L2MSHRBuffer<3> releaseBuf;
    L2RequestBuffer reqBuf;
    L2SinkC sinkC;
    L2GrantBuffer grantBuf;
    L2TXREQ txreq;
    L2TXRSP txrsp;
    L2TXDAT txdat;
    L2RXSNP rxsnp;
    L2MSHRCtl mshrCtl;
    L2RequestArb reqArb;
    L2MainPipe mainPipe;

    Reg<bool> refillBufResp_s3_valid{false};
    Reg<bool> releaseBufResp_s3_valid{false};
    Reg<bool> err_valid_reg{false};
    Reg<bool> err_bits_valid_reg{false};
    Reg<uint64_t> err_addr_reg{0};

public:
    void reset() {
        directory.reset();
        dataStorage.reset();
        refillBuf.reset();
        releaseBuf.reset();
        reqBuf.reset();
        sinkC.reset();
        grantBuf.reset();
        txreq.reset();
        txrsp.reset();
        txdat.reset();
        rxsnp.reset();
        mshrCtl.reset();
        reqArb.reset();
        mainPipe.reset();
        refillBufResp_s3_valid.reset();
        releaseBufResp_s3_valid.reset();
        err_valid_reg.reset();
        err_bits_valid_reg.reset();
        err_addr_reg.reset();
    }

    [[nodiscard]] bool isHitDirect(uint64_t full_addr) const noexcept {
        uint64_t tag = 0; uint16_t set = 0; uint8_t off = 0;
        parseSliceAddress(full_addr, tag, set, off);
        return directory.isHitDirect(set, tag);
    }

    [[nodiscard]] std::array<L2PCrdQuery, MshrsAll> getPCrdQueries() const noexcept {
        return mshrCtl.getPCrdQueries();
    }

    void evalComb(uint8_t sliceId,
                  L2SliceTLPorts& tl,
                  bool tx_req_ready, bool& tx_req_valid, chi::ChiReqFull& tx_req_bits,
                  bool tx_rsp_ready, bool& tx_rsp_valid, chi::ChiRspFull& tx_rsp_bits,
                  bool tx_dat_ready, bool& tx_dat_valid, chi::ChiDatFull& tx_dat_bits,
                  bool rx_snp_valid, const chi::ChiSnpFull& rx_snp_bits, bool& rx_snp_ready,
                  bool rx_rsp_valid, const chi::ChiRspFull& rx_rsp_bits, bool& rx_rsp_ready,
                  bool rx_dat_valid, const chi::ChiDatFull& rx_dat_bits, bool& rx_dat_ready,
                  const std::array<bool, MshrsAll>& pCrd_grants,
                  bool l1Hint_ready, L2HintInside& l1Hint_out,
                  bool pft_req_valid, const L2PrefetchReq& pft_req_bits, bool& pft_req_ready,
                  bool& pft_train_valid, L2SlicePrefetchTrain& pft_train_bits,
                  bool pft_resp_ready, bool& pft_resp_valid, typename L2GrantBuffer::PftRespEntry& pft_resp_bits,
                  bool& cdp_trig_valid, L2CDPDetectTask512& cdp_trig_bits,
                  bool& l2Miss_out,
                  bool& error_valid_out, bool& error_bits_valid_out, uint64_t& error_addr_out) {
        // 1. Registered outputs from Directory, Buffers, DataStorage, MSHRs, GrantBuf
        bool dir_resp_v = false, repl_resp_v = false, retryFastFwd_s2 = false, repl_wen = false, hit_s3 = false;
        L2DirResult dirResp_s3{};
        L2MetaEntry metaOnHit_s3{};
        uint8_t dirWayOH_s3 = 0, dirReplWayOH_s3 = 0;
        L2ReplacerResult replResp{};
        uint16_t next_repl_s3 = 0;
        directory.computeS3Outputs(dir_resp_v, dirResp_s3, metaOnHit_s3, dirWayOH_s3, dirReplWayOH_s3,
                                   repl_resp_v, replResp, retryFastFwd_s2, repl_wen, next_repl_s3, hit_s3);

        auto msInfo = mshrCtl.getMSHRInfo();
        uint8_t mshr_alloc_ptr = mshrCtl.getAllocPtr();
        auto grantStatus = grantBuf.getGrantStatus();

        const L2Block512& refillResp_s3 = refillBuf.resp();
        const L2Block512& releaseResp_s3 = releaseBuf.resp();
        const L2Block512& sinkCBufResp_s3 = sinkC.bufResp();
        const L2Block512& ds_rdata_s5 = dataStorage.rdata();

        bool refillRead_s2_v = false, releaseRead_s2_v = false;
        uint8_t refillRead_s2_id = 0, releaseRead_s2_id = 0;
        reqArb.computeBufferReadsS2(refillRead_s2_v, refillRead_s2_id, releaseRead_s2_v, releaseRead_s2_id);

        // 2. SinkA task construction (exact SinkA.scala:94-135 fromTLA vs fromPrefetchReq mux)
        L2TaskBundle sinkA_in_task{};
        sinkA_in_task.channel = 0x1u;
        if (tl.a_valid) {
            parseSliceAddress(tl.a_address, sinkA_in_task.tag, sinkA_in_task.set, sinkA_in_task.off);
            sinkA_in_task.alias = tl.a_user_alias & 3u;
            sinkA_in_task.vaddr = tl.a_user_vaddr & 0xFFFFFFFFFFFULL;
            sinkA_in_task.isKeyword = tl.a_echo_isKeyword;
            sinkA_in_task.opcode = tl.a_opcode & 0xFu;
            sinkA_in_task.param = tl.a_param & 7u;
            sinkA_in_task.size = tl.a_size & 7u;
            sinkA_in_task.sourceId = tl.a_source;
            sinkA_in_task.corrupt = tl.a_corrupt;
            sinkA_in_task.needHint = tl.a_user_needHint;
            sinkA_in_task.reqSource = tl.a_user_reqSource & 0x1Fu;
        } else {
            uint64_t pf_full_addr = pft_req_bits.addr();
            uint8_t dummy_off = 0;
            parseSliceAddress(pf_full_addr, sinkA_in_task.tag, sinkA_in_task.set, dummy_off);
            sinkA_in_task.off = 0;
            sinkA_in_task.opcode = TLOp::Hint;
            sinkA_in_task.param = pft_req_bits.needT ? TLPerm::PREFETCH_WRITE : TLPerm::PREFETCH_READ;
            sinkA_in_task.size = 6u;
            sinkA_in_task.sourceId = pft_req_bits.source;
            sinkA_in_task.fromL2pft = pft_req_bits.needAck();
            sinkA_in_task.cdpPfDepth = pft_req_bits.cdpPfDepth & 3u;
            sinkA_in_task.reqSource = pft_req_bits.pfSource & 0x1Fu;
            sinkA_in_task.vaddr = pft_req_bits.vaddr & 0xFFFFFFFFFFFULL;
        }
        sinkA_in_task.wayMask = 0xFFu;
        bool sinkA_in_valid = tl.a_valid || pft_req_valid;

        // 3. RXRSP & RXDAT combinational decode
        L2RespBundle rxrsp_resp{}, rxdat_resp{};
        L2BufWrite rxdat_refillW{};
        evalL2RXRSP(rx_rsp_valid, rx_rsp_bits, rx_rsp_ready, rxrsp_resp);
        evalL2RXDAT(rx_dat_valid, rx_dat_bits, rx_dat_ready, rxdat_resp, rxdat_refillW);

        // 4. Peek SinkC & RXSNP candidate tasks (without committing ready yet) to get status_s1 sets/tags
        bool sinkC_task_v = false, rxsnp_task_v = false;
        L2TaskBundle sinkC_task_b{}, rxsnp_task_b{};
        L2RespBundle sinkC_resp{};
        L2BufWrite sinkC_relW{}, sinkC_refW{};
        sinkC.evalComb(tl.c_valid, tl.c_opcode, tl.c_param, tl.c_size, tl.c_source, tl.c_address,
                       tl.c_corrupt, tl.c_data, /*task_ready=*/false, msInfo,
                       tl.c_ready, sinkC_task_v, sinkC_task_b, sinkC_resp, sinkC_relW, sinkC_refW);
        rxsnp.evalComb(rx_snp_valid, rx_snp_bits, /*task_ready=*/false, msInfo,
                       rx_snp_ready, rxsnp_task_v, rxsnp_task_b);

        L2EntranceStatus status_s1 = reqArb.getEntranceStatus(
            sinkC_task_b, rxsnp_task_b, sinkA_in_task.set, sinkA_in_task.tag);

        // 5. Compute pipeline statuses & block signals for RequestArb
        bool toReqBuf0 = false, toReqBuf1 = false;
        L2BlockInfo mpBlock{};
        std::array<L2PipeStatus, 3> mp_status_toD{};
        std::array<L2PipeStatus, 3> mp_status_toTX{};
        mainPipe.computeBlockAndStatus(reqArb.taskS2Valid(), reqArb.taskS2Bits(),
                                       status_s1, replResp,
                                       toReqBuf0, toReqBuf1, mpBlock,
                                       mp_status_toD, mp_status_toTX);

        L2PipeStatus s2_status = reqArb.getStatusS2();
        std::array<L2PipeStatus, 4> status_s2_s5_toD = {
            s2_status, mp_status_toD[0], mp_status_toD[1], mp_status_toD[2]
        };

        L2BlockInfo gbSinkBlock{};
        bool gbMSHRBlock = false;
        grantBuf.computeBlockInfo(status_s1, status_s2_s5_toD, gbSinkBlock, gbMSHRBlock);

        L2BlockInfo mshrBlock{};
        mshrCtl.computeBlockAndMiss(s2_status.valid, mp_status_toD[0].valid, mshrBlock, l2Miss_out);

        // Note: TXDAT and TXRSP block logic only reads s2..s5 (`pipeStatus_s1_s5[1..4]`), NOT s1!
        std::array<L2PipeStatus, 5> dummy_s1_toTX = {
            L2PipeStatus{}, s2_status, mp_status_toTX[0], mp_status_toTX[1], mp_status_toTX[2]
        };
        bool txdat_blockB = false, txdat_blockMSHR = false;
        bool txrsp_blockB = false, txrsp_blockMSHR = false;
        txdat.computeBlock(dummy_s1_toTX, txdat_blockB, txdat_blockMSHR);
        txrsp.computeBlock(dummy_s1_toTX, txrsp_blockB, txrsp_blockMSHR);

        // Peek RequestBuffer output task (with out_ready=false first) and MainPipe outputs so we know
        // Directory read_ready and TXREQ s1 status cleanly!
        bool mshr_alloc_v = false;
        L2MSHRRequest mshr_alloc_b{};
        bool ds_en_s3 = false, ds_req_v = false, ds_wen = false;
        uint16_t ds_set = 0; uint8_t ds_way = 0; L2Block512 ds_wdata{};
        L2MetaWrite metaWReq{};
        L2TagWrite tagWReq{};
        L2BufWrite mp_relW{};
        L2NestedWriteback nestedwb{};
        L2Block512 nestedwbData{};
        bool mp_toD_v = false, mp_toTXREQ_v = false, mp_toTXRSP_v = false, mp_toTXDAT_v = false;
        L2TaskWithData mp_toD_b{}, mp_toTXDAT_b{};
        chi::ChiReqFull mp_toTXREQ_b{};
        L2TaskBundle mp_toTXRSP_b{};

        // Note: grantBuf.d_task.ready == true, txreq.pipeReq.ready == true, txrsp.pipeRsp.ready == true,
        // and txdat.in.ready is !txdat.queue.full() (guaranteed true by backpressure).
        // First, let us check Directory read_ready from s3 metaWReq / tagWReq / repl_wen:
        // Wait: in MainPipe, metaWReq and tagWReq ONLY depend on s3 registers & Directory s3 outputs!
        // They do NOT depend on s1!
        // Let us run MainPipe once after RequestArb so mshrHint & sinkCHint feed CustomL1Hint in the exact cycle!
        // To get dirRead_ready before RequestArb, compute s3 metaW_valid & tagW_valid right here or peek:
        // Wait: directory.evalComb computes read_ready_out = !metaWReq.valid && !tagWReq.valid && !repl_wen && !sram_reset_busy.
        // Let us compute MainPipe s3 metaW/tagW with a preliminary call or helper, OR call mainPipe.evalComb
        // after RequestArb once we know dirRead_ready!
        // Look at MainPipe::evalComb: metaWReq.valid and tagWReq.valid ONLY depend on task_s3, dirResult_s3, metaOnHit_s3, replResp!
        // Let us evaluate MainPipe s3 meta/tag write flags via a small peek of s3:
        bool prelim_dir_ready = false;
        {
            const auto& r3 = dirResp_s3; // just to silence unused
            (void)r3;
            // Peek metaWReq & tagWReq by evaluating MainPipe with dummy s1 hints first (overwritten cleanly below)
            bool d_err_v = false, d_err_bv = false; uint64_t d_err_a = 0;
            L2HintInside d_hint{};
            mainPipe.evalComb(sliceId, reqArb.taskS2Valid(), reqArb.taskS2Bits(),
                              false, L2TaskBundle{}, false, L2TaskBundle{},
                              dirResp_s3, metaOnHit_s3, dirWayOH_s3, dirReplWayOH_s3,
                              repl_resp_v, replResp, retryFastFwd_s2, mshr_alloc_ptr,
                              sinkCBufResp_s3,
                              refillBufResp_s3_valid.q, refillResp_s3,
                              releaseBufResp_s3_valid.q, releaseResp_s3,
                              ds_rdata_s5,
                              /*toSourceD_ready=*/true, /*toTXREQ_ready=*/true,
                              /*toTXRSP_ready=*/true, /*toTXDAT_ready=*/true,
                              l1Hint_ready,
                              mshr_alloc_v, mshr_alloc_b,
                              ds_en_s3, ds_req_v, ds_set, ds_way, ds_wen, ds_wdata,
                              metaWReq, tagWReq, mp_relW, nestedwb, nestedwbData,
                              mp_toD_v, mp_toD_b, mp_toTXREQ_v, mp_toTXREQ_b,
                              mp_toTXRSP_v, mp_toTXRSP_b, mp_toTXDAT_v, mp_toTXDAT_b,
                              d_hint, pft_train_valid, pft_train_bits,
                              cdp_trig_valid, cdp_trig_bits,
                              d_err_v, d_err_bv, d_err_a);
            directory.evalComb(false, L2DirRead{}, metaWReq, tagWReq, msInfo, prelim_dir_ready);
        }

        // Compute TXREQ blockMSHR accurately:
        // In TXREQ.sv, inflightCnt checks `s1.valid && !(s1.mshrTask && s1.toTXREQ)`.
        // Notice: `txreq_blockMSHR` ONLY gates `io.mshrTask.ready` (s0), NOT `mshr_task_s1`!
        // Let us peek reqBuf.out_valid (with out_ready=false) so s1.valid is 100% exact:
        bool reqBuf_out_v = false, aMerge_v = false;
        uint16_t aMerge_idOH = 0;
        L2TaskBundle reqBuf_out_b{}, aMerge_task{};
        reqBuf.evalComb(sinkA_in_valid, sinkA_in_task, /*out_ready=*/false,
                        msInfo, toReqBuf0, toReqBuf1,
                        reqArb.taskS2Valid(), reqArb.taskS2Bits(),
                        s2_status.valid, mp_status_toD[0].valid,
                        /*s1Entrance_valid=*/false, /*s1Entrance_set=*/0,
                        tl.a_ready, reqBuf_out_v, reqBuf_out_b,
                        aMerge_v, aMerge_idOH, aMerge_task);

        // Peek RequestArb s1 status with txreq_blockMSHR=false (s1 status does not depend on s0_fire!)
        bool sinkA_rdy = false, sinkB_rdy = false, sinkC_rdy = false, mshrTask_rdy = false;
        bool dirRead_v = false; L2DirRead dirRead_b{};
        bool s1Ent_v = false; uint16_t s1Ent_set = 0;
        bool mshrHint_v = false, sinkCHint_v = false;
        L2TaskBundle mshrHint_b{}, sinkCHint_b{};
        L2PipeStatus status_s1_pipe{};
        reqArb.evalComb(reqBuf_out_v, reqBuf_out_b, rxsnp_task_v, rxsnp_task_b,
                        sinkC_task_v, sinkC_task_b, false, L2TaskBundle{},
                        prelim_dir_ready, mshrBlock, mpBlock, gbSinkBlock, gbMSHRBlock,
                        txdat_blockB, txdat_blockMSHR, txrsp_blockB, txrsp_blockMSHR,
                        /*txreq_blockMSHR=*/false,
                        sinkA_rdy, sinkB_rdy, sinkC_rdy, mshrTask_rdy,
                        dirRead_v, dirRead_b, s1Ent_v, s1Ent_set,
                        mshrHint_v, mshrHint_b, sinkCHint_v, sinkCHint_b, status_s1_pipe);

        std::array<L2PipeStatus, 5> full_status_toTX = {
            status_s1_pipe, s2_status, mp_status_toTX[0], mp_status_toTX[1], mp_status_toTX[2]
        };
        bool txreq_blockMSHR = false;
        txreq.computeBlock(full_status_toTX, txreq_blockMSHR);

        // Compute exact mshrTask_ready, TXREQ mshrReq_ready, TXRSP mshrRsp_ready
        bool final_mshrTask_rdy = reqArb.computeMshrTaskReady(
            gbMSHRBlock, txdat_blockMSHR, txrsp_blockMSHR, txreq_blockMSHR);
        bool mshr_toTXREQ_rdy = !mp_toTXREQ_v && !txreq_blockMSHR;
        bool mshr_toTXRSP_rdy = !mp_toTXRSP_v && !txrsp_blockB && !txrsp_blockMSHR;

        // 6. Evaluate MSHRCtl task arbiters & SourceB
        bool mshrTask_v = false, mshr_toTXREQ_v = false, mshr_toTXRSP_v = false;
        L2TaskBundle mshrTask_b{};
        chi::ChiReqFull mshr_toTXREQ_b{};
        chi::ChiRspFull mshr_toTXRSP_b{};
        uint64_t slice_b_addr = 0;
        typename L2MSHRCtl::ArbSnapshot mshrSnap{};
        mshrCtl.evalTasks(final_mshrTask_rdy, mshr_toTXREQ_rdy, mshr_toTXRSP_rdy,
                          tl.b_ready, grantStatus,
                          mshrTask_v, mshrTask_b,
                          mshr_toTXREQ_v, mshr_toTXREQ_b,
                          mshr_toTXRSP_v, mshr_toTXRSP_b,
                          tl.b_valid, tl.b_opcode, tl.b_param, slice_b_addr, tl.b_data,
                          mshrSnap);
        tl.b_address = slice_b_addr; // CoupledL2 top restores sliceId into [7:6]

        // 7. Final RequestArb, SinkC, RXSNP, RequestBuffer, Directory evaluations with exact ready signals
        reqArb.evalComb(reqBuf_out_v, reqBuf_out_b, rxsnp_task_v, rxsnp_task_b,
                        sinkC_task_v, sinkC_task_b, mshrTask_v, mshrTask_b,
                        prelim_dir_ready, mshrBlock, mpBlock, gbSinkBlock, gbMSHRBlock,
                        txdat_blockB, txdat_blockMSHR, txrsp_blockB, txrsp_blockMSHR,
                        txreq_blockMSHR,
                        sinkA_rdy, sinkB_rdy, sinkC_rdy, mshrTask_rdy,
                        dirRead_v, dirRead_b, s1Ent_v, s1Ent_set,
                        mshrHint_v, mshrHint_b, sinkCHint_v, sinkCHint_b, status_s1_pipe);

        sinkC.evalComb(tl.c_valid, tl.c_opcode, tl.c_param, tl.c_size, tl.c_source, tl.c_address,
                       tl.c_corrupt, tl.c_data, sinkC_rdy, msInfo,
                       tl.c_ready, sinkC_task_v, sinkC_task_b, sinkC_resp, sinkC_relW, sinkC_refW);

        rxsnp.evalComb(rx_snp_valid, rx_snp_bits, sinkB_rdy, msInfo,
                       rx_snp_ready, rxsnp_task_v, rxsnp_task_b);

        bool sinkA_task_rdy = false;
        reqBuf.evalComb(sinkA_in_valid, sinkA_in_task, sinkA_rdy,
                        msInfo, toReqBuf0, toReqBuf1,
                        reqArb.taskS2Valid(), reqArb.taskS2Bits(),
                        s2_status.valid, mp_status_toD[0].valid,
                        s1Ent_v, s1Ent_set,
                        sinkA_task_rdy, reqBuf_out_v, reqBuf_out_b,
                        aMerge_v, aMerge_idOH, aMerge_task);
        tl.a_ready = sinkA_task_rdy;
        pft_req_ready = sinkA_task_rdy && !tl.a_valid;

        // 8. Final MainPipe, TXDAT, TXREQ, TXRSP, GrantBuffer, Directory, DataStorage, MSHRBuffer, MSHRCtl updates
        bool txdat_in_rdy = true, txreq_pipe_rdy = true, txrsp_pipe_rdy = true, gb_dtask_rdy = true;
        bool mp_err_v = false, mp_err_bv = false; uint64_t mp_err_addr = 0;

        mainPipe.evalComb(sliceId, reqArb.taskS2Valid(), reqArb.taskS2Bits(),
                          mshrHint_v, mshrHint_b, sinkCHint_v, sinkCHint_b,
                          dirResp_s3, metaOnHit_s3, dirWayOH_s3, dirReplWayOH_s3,
                          repl_resp_v, replResp, retryFastFwd_s2, mshr_alloc_ptr,
                          sinkCBufResp_s3,
                          refillBufResp_s3_valid.q, refillResp_s3,
                          releaseBufResp_s3_valid.q, releaseResp_s3,
                          ds_rdata_s5,
                          /*toSourceD_ready=*/true, /*toTXREQ_ready=*/true,
                          /*toTXRSP_ready=*/true, /*toTXDAT_ready=*/true,
                          l1Hint_ready,
                          mshr_alloc_v, mshr_alloc_b,
                          ds_en_s3, ds_req_v, ds_set, ds_way, ds_wen, ds_wdata,
                          metaWReq, tagWReq, mp_relW, nestedwb, nestedwbData,
                          mp_toD_v, mp_toD_b, mp_toTXREQ_v, mp_toTXREQ_b,
                          mp_toTXRSP_v, mp_toTXRSP_b, mp_toTXDAT_v, mp_toTXDAT_b,
                          l1Hint_out, pft_train_valid, pft_train_bits,
                          cdp_trig_valid, cdp_trig_bits,
                          mp_err_v, mp_err_bv, mp_err_addr);

        txdat.evalComb(mp_toTXDAT_v, mp_toTXDAT_b, tx_dat_ready, txdat_in_rdy, tx_dat_valid, tx_dat_bits);
        txreq.evalComb(sliceId, mp_toTXREQ_v, mp_toTXREQ_b, mshr_toTXREQ_v, mshr_toTXREQ_b,
                       full_status_toTX, tx_req_ready, txreq_pipe_rdy, mshr_toTXREQ_rdy, tx_req_valid, tx_req_bits);
        txrsp.evalComb(mp_toTXRSP_v, mp_toTXRSP_b, mshr_toTXRSP_v, mshr_toTXRSP_b,
                       full_status_toTX, tx_rsp_ready, txrsp_pipe_rdy, mshr_toTXRSP_rdy, tx_rsp_valid, tx_rsp_bits);

        grantBuf.evalComb(mp_toD_v, mp_toD_b, tl.d_ready, tl.e_valid, tl.e_sink,
                          pft_resp_ready,
                          gb_dtask_rdy, tl.e_ready,
                          tl.d_valid, tl.d_opcode, tl.d_param, tl.d_size,
                          tl.d_source, tl.d_sink, tl.d_denied, tl.d_echo_isKeyword,
                          tl.d_corrupt, tl.d_data,
                          pft_resp_valid, pft_resp_bits);

        bool dir_rdy_final = false;
        directory.evalComb(dirRead_v, dirRead_b, metaWReq, tagWReq, msInfo, dir_rdy_final);
        dataStorage.evalComb(ds_en_s3, ds_req_v, ds_set, ds_way, ds_wen, ds_wdata);

        uint8_t relBufWriteId = 0;
        bool nestedwbId_v = false; uint8_t nestedwbId_b = 0;
        mshrCtl.evalUpdate(mshr_alloc_v, mshr_alloc_b,
                           final_mshrTask_rdy, mshr_toTXREQ_rdy, mshr_toTXRSP_rdy,
                           mshrSnap,
                           sinkC_resp, rxrsp_resp, rxdat_resp,
                           repl_resp_v, replResp,
                           pCrd_grants,
                           aMerge_v, aMerge_idOH, aMerge_task,
                           nestedwb,
                           relBufWriteId, nestedwbId_v, nestedwbId_b);

        std::array<L2BufWrite, 2> refillWrites = {rxdat_refillW, sinkC_refW};
        refillBuf.evalComb(refillRead_s2_v, refillRead_s2_id, refillWrites);

        L2BufWrite nestedW{};
        nestedW.valid = nestedwbId_v;
        nestedW.id = nestedwbId_b;
        nestedW.data = nestedwbData;
        nestedW.beatMask = 0x3u;
        L2BufWrite scRelW = sinkC_relW;
        scRelW.id = relBufWriteId;
        std::array<L2BufWrite, 3> releaseWrites = {nestedW, scRelW, mp_relW};
        releaseBuf.evalComb(releaseRead_s2_v, releaseRead_s2_id, releaseWrites);

        refillBufResp_s3_valid.d = refillRead_s2_v;
        releaseBufResp_s3_valid.d = releaseRead_s2_v;

        error_valid_out = err_valid_reg.q;
        error_bits_valid_out = err_bits_valid_reg.q;
        error_addr_out = err_addr_reg.q;
        err_valid_reg.d = mp_err_v;
        err_bits_valid_reg.d = mp_err_bv;
        err_addr_reg.d = mp_err_addr;
    }

    void posedge() {
        directory.posedge();
        dataStorage.posedge();
        refillBuf.posedge();
        releaseBuf.posedge();
        reqBuf.posedge();
        sinkC.posedge();
        grantBuf.posedge();
        txreq.posedge();
        txrsp.posedge();
        txdat.posedge();
        rxsnp.posedge();
        mshrCtl.posedge();
        reqArb.posedge();
        mainPipe.posedge();
        refillBufResp_s3_valid.posedge();
        releaseBufResp_s3_valid.posedge();
        err_valid_reg.posedge();
        err_bits_valid_reg.posedge();
        err_addr_reg.posedge();
    }
};

// =============================================================================
// 1:1 CoupledL2 MMIOBridge (MMIOBridge.scala)
// =============================================================================
struct L2MMIOTLPorts {
    bool a_valid = false;
    bool a_ready = false;
    uint8_t a_opcode = 0;
    uint8_t a_param = 0;
    uint8_t a_size = 3;
    uint8_t a_source = 0;
    uint64_t a_address = 0;
    bool a_user_memBackType_MM = false;
    bool a_user_memPageType_NC = false;
    uint8_t a_mask = 0xFF;
    uint64_t a_data = 0;
    bool a_corrupt = false;

    bool d_valid = false;
    bool d_ready = false;
    uint8_t d_opcode = 0;
    uint8_t d_param = 0;
    uint8_t d_size = 3;
    uint8_t d_source = 0;
    bool d_sink = false;
    bool d_denied = false;
    uint64_t d_data = 0;
    bool d_corrupt = false;
};

class L2MMIOBridge {
public:
    struct ReqBundle {
        uint8_t opcode = 0;
        uint8_t param = 0;
        uint8_t size = 3;
        uint8_t source = 0;
        uint64_t address = 0;
        bool memBackType_MM = false;
        bool memPageType_NC = false;
        uint8_t mask = 0xFF;
        uint64_t data = 0;
        bool corrupt = false;
    };

    class Entry {
    private:
        Reg<bool> s_txreq{true};
        Reg<bool> s_ncbwrdata{true};
        Reg<bool> s_resp{true};
        Reg<bool> w_comp{true};
        Reg<bool> w_dbidresp{true};
        Reg<bool> w_compdata{true};
        Reg<bool> w_pcrdgrant{true};
        Reg<bool> w_readreceipt{true};

        RegEnable<ReqBundle> req{};
        Reg<std::array<uint64_t, 4>> rdata{};
        Reg<uint16_t> srcID{0};
        Reg<uint16_t> dbID{0};
        Reg<bool> allowRetry{true};
        Reg<uint8_t> pCrdType{0};
        Reg<bool> denied{false};
        Reg<bool> corrupt{false};
        Reg<bool> traceTag{false};

    public:
        void reset() {
            s_txreq.reset(); s_ncbwrdata.reset(); s_resp.reset();
            w_comp.reset(); w_dbidresp.reset(); w_compdata.reset();
            w_pcrdgrant.reset(); w_readreceipt.reset();
            req.reset(); rdata.reset(); srcID.reset(); dbID.reset();
            allowRetry.reset(); pCrdType.reset();
            denied.reset(); corrupt.reset(); traceTag.reset();
        }

        [[nodiscard]] bool reqReady() const noexcept {
            return s_txreq.q && s_ncbwrdata.q && s_resp.q &&
                   w_comp.q && w_dbidresp.q && w_compdata.q && w_pcrdgrant.q && w_readreceipt.q;
        }
        [[nodiscard]] bool isRead() const noexcept { return req.q.opcode == TLOp::Get; }
        [[nodiscard]] bool waitOnReadReceipt() const noexcept { return !w_readreceipt.q && s_txreq.q; }

        [[nodiscard]] L2PCrdQuery pCrdQuery() const noexcept {
            L2PCrdQuery q{};
            q.valid = !w_pcrdgrant.q;
            q.pCrdType = pCrdType.q;
            q.srcID = srcID.q;
            return q;
        }

        void computeOutputs(uint8_t id,
                            bool& txreq_valid, chi::ChiReqFull& txreq_bits,
                            bool& txdat_valid, chi::ChiDatFull& txdat_bits,
                            bool& resp_valid, L2MMIOTLPorts& resp_d,
                            bool& rxrsp_ready, bool& rxdat_ready) const noexcept {
            bool is_rd = isRead();
            const auto& r = req.q;

            txreq_valid = !s_txreq.q && w_pcrdgrant.q;
            txreq_bits = chi::ChiReqFull{};
            txreq_bits.qos = 0xEu;
            txreq_bits.tgtID = 0u;
            txreq_bits.txnID = id;
            txreq_bits.opcode = is_rd ? chi::ReqOp::ReadNoSnp : chi::ReqOp::WriteNoSnpPtl;
            txreq_bits.size = r.size & 7u;
            txreq_bits.addr = r.address & 0xFFFFFFFFFFFFULL;
            txreq_bits.ns = false;
            txreq_bits.allowRetry = allowRetry.q;
            txreq_bits.pCrdType = allowRetry.q ? 0u : pCrdType.q;
            txreq_bits.expCompAck = false;
            txreq_bits.order = (!r.memBackType_MM) ? 0x3u : 0x2u; // EndpointOrder=3, RequestOrder=2
            txreq_bits.memAttr.allocate = false;
            txreq_bits.memAttr.cacheable = false;
            txreq_bits.memAttr.device = !r.memBackType_MM;
            txreq_bits.memAttr.ewa = r.memPageType_NC || r.memBackType_MM;

            size_t wordIdx = static_cast<size_t>((r.address >> 3) & 3ULL);
            resp_valid = !s_resp.q && (is_rd ? w_compdata.q : (w_comp.q && w_dbidresp.q && s_ncbwrdata.q));
            resp_d.d_opcode = is_rd ? TLOp::AccessAckData : TLOp::AccessAck;
            resp_d.d_param = 0u;
            resp_d.d_size = r.size & 7u;
            resp_d.d_source = r.source;
            resp_d.d_sink = false;
            resp_d.d_denied = denied.q;
            resp_d.d_corrupt = is_rd && corrupt.q;
            resp_d.d_data = rdata.q[wordIdx];

            txdat_valid = !s_ncbwrdata.q && w_dbidresp.q;
            txdat_bits = chi::ChiDatFull{};
            txdat_bits.tgtID = srcID.q;
            txdat_bits.txnID = dbID.q;
            txdat_bits.opcode = chi::DatOp::NonCopyBackWrData;
            txdat_bits.ccID = static_cast<uint8_t>((r.address >> 4) & 3ULL);
            txdat_bits.dataID = static_cast<uint8_t>(((r.address >> 5) & 1ULL) << 1);
            txdat_bits.be = static_cast<uint32_t>(r.mask) << (wordIdx * 8u);
            for (size_t k = 0; k < 4; ++k) {
                uint8_t byte_en = static_cast<uint8_t>((txdat_bits.be >> (k * 8u)) & 0xFFu);
                uint64_t bmask = 0;
                for (size_t b = 0; b < 8; ++b) {
                    if ((byte_en >> b) & 1u) bmask |= (0xFFULL << (b * 8u));
                }
                txdat_bits.data[k] = r.data & bmask;
            }
            txdat_bits.traceTag = traceTag.q;
            txdat_bits.respErr = r.corrupt ? chi::RespErr::DERR : chi::RespErr::OK;
            txdat_bits.dataCheck = chi::computeOddParityCheck32(txdat_bits.data);
            txdat_bits.poison = r.corrupt ? 0xFu : 0x0u;

            rxrsp_ready = (!w_comp.q || !w_dbidresp.q || !w_readreceipt.q) && s_txreq.q;
            rxdat_ready = !w_compdata.q && s_txreq.q;
        }

        void evalUpdate(bool req_fire, const ReqBundle& req_bits,
                        bool txreq_fire, bool txdat_fire, bool resp_fire,
                        bool rxrsp_valid, const chi::ChiRspFull& rxrsp_bits,
                        bool rxdat_valid, const chi::ChiDatFull& rxdat_bits,
                        bool pCrd_grant) {
            bool ns_txreq = s_txreq.q;
            bool ns_ncb = s_ncbwrdata.q;
            bool ns_resp = s_resp.q;
            bool nw_comp = w_comp.q;
            bool nw_dbid = w_dbidresp.q;
            bool nw_cdat = w_compdata.q;
            bool nw_pcrd = w_pcrdgrant.q;
            bool nw_rr   = w_readreceipt.q;

            auto n_rdata = rdata.q;
            uint16_t n_src = srcID.q;
            uint16_t n_db  = dbID.q;
            bool n_ar = allowRetry.q;
            uint8_t n_pt = pCrdType.q;
            bool n_den = denied.q;
            bool n_cor = corrupt.q;
            bool n_tt  = traceTag.q;

            bool rxrsp_rdy = (!w_comp.q || !w_dbidresp.q || !w_readreceipt.q) && s_txreq.q;
            bool rxdat_rdy = !w_compdata.q && s_txreq.q;

            req.update(req_bits, req_fire);
            if (req_fire) {
                ns_txreq = false;
                ns_resp = false;
                n_ar = true;
                n_den = false;
                n_cor = false;
                n_tt = false;
                if (req_bits.opcode == TLOp::Get) {
                    nw_cdat = false;
                    nw_rr = false;
                } else if (req_bits.opcode == TLOp::PutFullData || req_bits.opcode == TLOp::PutPartialData) {
                    nw_comp = false;
                    nw_dbid = false;
                    ns_ncb = false;
                }
            }
            if (txreq_fire) ns_txreq = true;
            if (rxdat_valid && rxdat_rdy) {
                nw_cdat = true;
                n_rdata = rxdat_bits.data;
                bool nderr = (rxdat_bits.respErr == chi::RespErr::NDERR);
                bool derr  = (rxdat_bits.respErr == chi::RespErr::DERR);
                bool dcErr = chi::hasOddParityError32(rxdat_bits.data, rxdat_bits.dataCheck);
                bool pois  = (rxdat_bits.poison != 0u);
                n_den = n_den || nderr;
                n_cor = n_cor || derr || nderr || dcErr || pois;
            }
            if (resp_fire) ns_resp = true;
            if (rxrsp_valid && rxrsp_rdy) {
                if (rxrsp_bits.opcode == chi::RspOp::CompDBIDResp || rxrsp_bits.opcode == chi::RspOp::Comp) {
                    nw_comp = true;
                    n_den = n_den || rxrsp_bits.respErr == chi::RespErr::NDERR || rxrsp_bits.respErr == chi::RespErr::DERR;
                }
                if (rxrsp_bits.opcode == chi::RspOp::CompDBIDResp ||
                    rxrsp_bits.opcode == chi::RspOp::DBIDResp ||
                    rxrsp_bits.opcode == chi::RspOp::DBIDRespOrd) {
                    nw_dbid = true;
                    n_src = rxrsp_bits.srcID;
                    n_db  = rxrsp_bits.dbID;
                    n_tt  = rxrsp_bits.traceTag;
                }
                if (rxrsp_bits.opcode == chi::RspOp::RetryAck) {
                    ns_txreq = false;
                    nw_pcrd = false;
                    n_ar = false;
                    n_pt = rxrsp_bits.pCrdType;
                    n_src = rxrsp_bits.srcID;
                }
                if (rxrsp_bits.opcode == chi::RspOp::ReadReceipt) {
                    nw_rr = true;
                }
            }
            if (txdat_fire) ns_ncb = true;
            if (pCrd_grant) nw_pcrd = true;

            s_txreq.d = ns_txreq; s_ncbwrdata.d = ns_ncb; s_resp.d = ns_resp;
            w_comp.d = nw_comp; w_dbidresp.d = nw_dbid; w_compdata.d = nw_cdat;
            w_pcrdgrant.d = nw_pcrd; w_readreceipt.d = nw_rr;
            rdata.d = n_rdata; srcID.d = n_src; dbID.d = n_db;
            allowRetry.d = n_ar; pCrdType.d = n_pt;
            denied.d = n_den; corrupt.d = n_cor; traceTag.d = n_tt;
        }

        void posedge() {
            s_txreq.posedge(); s_ncbwrdata.posedge(); s_resp.posedge();
            w_comp.posedge(); w_dbidresp.posedge(); w_compdata.posedge();
            w_pcrdgrant.posedge(); w_readreceipt.posedge();
            req.posedge(); rdata.posedge(); srcID.posedge(); dbID.posedge();
            allowRetry.posedge(); pCrdType.posedge();
            denied.posedge(); corrupt.posedge(); traceTag.posedge();
        }
    };

private:
    std::array<Entry, MmioEntries> entries{};
    TwoLevelRRArbiterN<MmioEntries> txreqArb;

    bool active_q_ = false;
    bool eval_dirty_ = false;
    bool idle_skipped_comb_ = false;
    bool outputs_clean_ = false;

    [[nodiscard]] bool computeActiveQ() const noexcept {
        for (const auto& e : entries) {
            if (!e.reqReady()) return true;
        }
        return false;
    }

public:
    void reset() {
        for (auto& e : entries) e.reset();
        txreqArb.reset();
        active_q_ = false;
        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;
    }

    [[nodiscard]] std::array<L2PCrdQuery, MmioEntries> getPCrdQueries() const noexcept {
        if (!active_q_) return {};
        std::array<L2PCrdQuery, MmioEntries> arr{};
        for (size_t i = 0; i < MmioEntries; ++i) arr[i] = entries[i].pCrdQuery();
        return arr;
    }

    void evalComb(L2MMIOTLPorts& bus,
                  bool tx_req_ready, bool& tx_req_valid, chi::ChiReqFull& tx_req_bits,
                  bool tx_dat_ready, bool& tx_dat_valid, chi::ChiDatFull& tx_dat_bits,
                  bool rx_rsp_valid, const chi::ChiRspFull& rx_rsp_bits, bool& rx_rsp_ready,
                  bool rx_dat_valid, const chi::ChiDatFull& rx_dat_bits, bool& rx_dat_ready,
                  const std::array<bool, MmioEntries>& pCrd_grants) {
        bool any_pcrd_grant = false;
        for (bool g : pCrd_grants) {
            if (g) {
                any_pcrd_grant = true;
                break;
            }
        }
        if (!active_q_ && !eval_dirty_ && !bus.a_valid && !rx_rsp_valid && !rx_dat_valid && !any_pcrd_grant) {
            bus.a_ready = true;
            tx_req_valid = false;
            tx_dat_valid = false;
            bus.d_valid = false;
            bus.d_opcode = 0;
            bus.d_param = 0;
            bus.d_size = 0;
            bus.d_source = 0;
            bus.d_sink = false;
            bus.d_denied = false;
            bus.d_data = 0;
            bus.d_corrupt = false;
            rx_rsp_ready = true;
            rx_dat_ready = false;
            if (!outputs_clean_) {
                tx_req_bits = chi::ChiReqFull{};
                tx_dat_bits = chi::ChiDatFull{};
                outputs_clean_ = true;
            }
            idle_skipped_comb_ = true;
            return;
        }
        eval_dirty_ = true;
        idle_skipped_comb_ = false;
        outputs_clean_ = false;

        bool any_ready = false;
        size_t selIdx = 0;
        bool waitOnRR = false;
        for (size_t i = 0; i < MmioEntries; ++i) {
            if (entries[i].reqReady() && !any_ready) {
                any_ready = true;
                selIdx = i;
            }
            if (entries[i].waitOnReadReceipt()) waitOnRR = true;
        }
        bus.a_ready = any_ready;

        std::array<bool, MmioEntries> txreq_in_v{};
        std::array<chi::ChiReqFull, MmioEntries> e_txreq_b{};
        std::array<bool, MmioEntries> e_txdat_v{}, e_resp_v{}, e_rxrsp_rdy{}, e_rxdat_rdy{};
        std::array<chi::ChiDatFull, MmioEntries> e_txdat_b{};
        std::array<L2MMIOTLPorts, MmioEntries> e_resp_d{};

        for (size_t i = 0; i < MmioEntries; ++i) {
            bool raw_txreq_v = false;
            entries[i].computeOutputs(static_cast<uint8_t>(i),
                                      raw_txreq_v, e_txreq_b[i],
                                      e_txdat_v[i], e_txdat_b[i],
                                      e_resp_v[i], e_resp_d[i],
                                      e_rxrsp_rdy[i], e_rxdat_rdy[i]);
            bool block = entries[i].isRead() && waitOnRR;
            txreq_in_v[i] = raw_txreq_v && !block;
        }

        size_t txreq_ch = 0;
        std::array<bool, MmioEntries> txreq_oh{};
        txreqArb.evalComb(txreq_in_v, tx_req_ready, tx_req_valid, txreq_ch, txreq_oh);
        tx_req_bits = tx_req_valid ? e_txreq_b[txreq_ch] : chi::ChiReqFull{};

        // Static priority Arbiter16 for txdat & bus.d
        tx_dat_valid = false;
        size_t txdat_ch = 0;
        for (size_t i = 0; i < MmioEntries; ++i) {
            if (e_txdat_v[i]) { tx_dat_valid = true; txdat_ch = i; break; }
        }
        tx_dat_bits = tx_dat_valid ? e_txdat_b[txdat_ch] : chi::ChiDatFull{};

        bus.d_valid = false;
        size_t resp_ch = 0;
        for (size_t i = 0; i < MmioEntries; ++i) {
            if (e_resp_v[i]) { bus.d_valid = true; resp_ch = i; break; }
        }
        if (bus.d_valid) {
            bus.d_opcode = e_resp_d[resp_ch].d_opcode;
            bus.d_param = e_resp_d[resp_ch].d_param;
            bus.d_size = e_resp_d[resp_ch].d_size;
            bus.d_source = e_resp_d[resp_ch].d_source;
            bus.d_sink = e_resp_d[resp_ch].d_sink;
            bus.d_denied = e_resp_d[resp_ch].d_denied;
            bus.d_data = e_resp_d[resp_ch].d_data;
            bus.d_corrupt = e_resp_d[resp_ch].d_corrupt;
        } else {
            bus.d_opcode = 0; bus.d_param = 0; bus.d_size = 0; bus.d_source = 0;
            bus.d_sink = false; bus.d_denied = false; bus.d_data = 0; bus.d_corrupt = false;
        }

        rx_rsp_ready = true;
        rx_dat_ready = false;
        for (size_t i = 0; i < MmioEntries; ++i) {
            if (e_rxdat_rdy[i] && rx_dat_bits.txnID == i) rx_dat_ready = true;
        }

        ReqBundle rb{};
        rb.opcode = bus.a_opcode & 7u;
        rb.param = bus.a_param & 7u;
        rb.size = bus.a_size & 7u;
        rb.source = bus.a_source & 0x3Fu;
        rb.address = bus.a_address & 0xFFFFFFFFFFFFULL;
        rb.memBackType_MM = bus.a_user_memBackType_MM;
        rb.memPageType_NC = bus.a_user_memPageType_NC;
        rb.mask = bus.a_mask;
        rb.data = bus.a_data;
        rb.corrupt = bus.a_corrupt;

        for (size_t i = 0; i < MmioEntries; ++i) {
            bool req_fire = bus.a_valid && any_ready && (selIdx == i);
            bool txreq_fire = tx_req_valid && tx_req_ready && txreq_oh[i];
            bool txdat_fire = tx_dat_valid && tx_dat_ready && (txdat_ch == i);
            bool resp_fire  = bus.d_valid && bus.d_ready && (resp_ch == i);
            bool e_rxrsp_v  = rx_rsp_valid && (rx_rsp_bits.txnID == i);
            bool e_rxdat_v  = rx_dat_valid && (rx_dat_bits.txnID == i);
            entries[i].evalUpdate(req_fire, rb, txreq_fire, txdat_fire, resp_fire,
                                  e_rxrsp_v, rx_rsp_bits, e_rxdat_v, rx_dat_bits,
                                  pCrd_grants[i]);
        }
    }

    void posedge() {
        if (idle_skipped_comb_ && !eval_dirty_) {
            idle_skipped_comb_ = false;
            return;
        }
        for (auto& e : entries) e.posedge();
        txreqArb.posedge();
        eval_dirty_ = false;
        idle_skipped_comb_ = false;
        active_q_ = computeActiveQ();
    }
};

} // namespace l2

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_UNCORE_L2_SLICE_HH__
