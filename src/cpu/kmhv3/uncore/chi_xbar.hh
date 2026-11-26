// 1:1 Chisel-to-C++ CHI Issue E.b Link Layer, FlitCodec, Arbiters, and Xbars
// Mirrors rtl/XSCache/src/main/scala/xscache/chi/{Message.scala,Opcode.scala,LinkLayer.scala},
// rtl/XSCache/src/main/scala/coupledL2/LinkMonitor.scala, and
// rtl/XSCache/src/main/scala/openLLC/utils/{CHIXbar.scala,MMIOBridge.scala}
#ifndef __CPU_KMHV3_UNCORE_CHI_XBAR_HH__
#define __CPU_KMHV3_UNCORE_CHI_XBAR_HH__

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

namespace chi {

// CHI Issue E.b Field Widths (Message.scala Eb_CONFIG)
static constexpr size_t QOS_WIDTH        = 4;
static constexpr size_t NODEID_WIDTH     = 11;
static constexpr size_t TXNID_WIDTH      = 12;
static constexpr size_t REQ_OPCODE_WIDTH = 7;
static constexpr size_t RSP_OPCODE_WIDTH = 5;
static constexpr size_t SNP_OPCODE_WIDTH = 5;
static constexpr size_t DAT_OPCODE_WIDTH = 4;
static constexpr size_t ADDR_WIDTH       = 48;
static constexpr size_t SNP_ADDR_WIDTH   = 45;
static constexpr size_t CHI_SIZE_WIDTH   = 3;
static constexpr size_t PCRDTYPE_WIDTH   = 4;
static constexpr size_t ORDER_WIDTH      = 2;
static constexpr size_t RESPERR_WIDTH    = 2;
static constexpr size_t RESP_WIDTH       = 3;
static constexpr size_t FWDSTATE_WIDTH   = 3;
static constexpr size_t DATASOURCE_WIDTH = 4;
static constexpr size_t CBUSY_WIDTH      = 3;
static constexpr size_t CCID_WIDTH       = 2;
static constexpr size_t DATAID_WIDTH     = 2;
static constexpr size_t TAGOP_WIDTH      = 2;
static constexpr size_t TAG_WIDTH        = 8;
static constexpr size_t TU_WIDTH         = 2;
static constexpr size_t RSVDC_WIDTH      = 4;
static constexpr size_t BE_WIDTH         = 32;
static constexpr size_t DATA_WIDTH       = 256;
static constexpr size_t DATACHECK_WIDTH  = 32;
static constexpr size_t POISON_WIDTH     = 4;
static constexpr size_t MPAM_WIDTH       = 11;

static constexpr size_t REQ_FLIT_BITS    = 162;
static constexpr size_t RSP_FLIT_BITS    = 73;
static constexpr size_t DAT_FLIT_BITS    = 422;
static constexpr size_t SNP_FLIT_BITS    = 115;

// CHI Request Opcodes (Opcode.scala)
namespace ReqOp {
    static constexpr uint8_t ReqLCrdReturn       = 0x00;
    static constexpr uint8_t ReadShared          = 0x01;
    static constexpr uint8_t ReadClean           = 0x02;
    static constexpr uint8_t ReadOnce            = 0x03;
    static constexpr uint8_t ReadNoSnp           = 0x04;
    static constexpr uint8_t PCrdReturn          = 0x05;
    static constexpr uint8_t ReadUnique          = 0x07;
    static constexpr uint8_t CleanShared         = 0x08;
    static constexpr uint8_t CleanInvalid        = 0x09;
    static constexpr uint8_t MakeInvalid         = 0x0A;
    static constexpr uint8_t CleanUnique         = 0x0B;
    static constexpr uint8_t MakeUnique          = 0x0C;
    static constexpr uint8_t Evict               = 0x0D;
    static constexpr uint8_t WriteEvictFull      = 0x15;
    static constexpr uint8_t WriteCleanFull      = 0x17;
    static constexpr uint8_t WriteUniquePtl      = 0x18;
    static constexpr uint8_t WriteUniqueFull     = 0x19;
    static constexpr uint8_t WriteBackPtl        = 0x1A;
    static constexpr uint8_t WriteBackFull       = 0x1B;
    static constexpr uint8_t WriteNoSnpPtl       = 0x1C;
    static constexpr uint8_t WriteNoSnpFull      = 0x1D;
    static constexpr uint8_t ReadNotSharedDirty  = 0x26;
    static constexpr uint8_t WriteEvictOrEvict   = 0x42;
}

// CHI Response Opcodes (Opcode.scala)
namespace RspOp {
    static constexpr uint8_t RespLCrdReturn      = 0x00;
    static constexpr uint8_t SnpResp             = 0x01;
    static constexpr uint8_t CompAck             = 0x02;
    static constexpr uint8_t RetryAck            = 0x03;
    static constexpr uint8_t Comp                = 0x04;
    static constexpr uint8_t CompDBIDResp        = 0x05;
    static constexpr uint8_t DBIDResp            = 0x06;
    static constexpr uint8_t PCrdGrant           = 0x07;
    static constexpr uint8_t ReadReceipt         = 0x08;
    static constexpr uint8_t SnpRespFwded        = 0x09;
    static constexpr uint8_t RespSepData         = 0x0B;
    static constexpr uint8_t DBIDRespOrd         = 0x0E;
}

// CHI Data Opcodes (Opcode.scala)
namespace DatOp {
    static constexpr uint8_t DataLCrdReturn      = 0x0;
    static constexpr uint8_t SnpRespData         = 0x1;
    static constexpr uint8_t CopyBackWrData      = 0x2;
    static constexpr uint8_t NonCopyBackWrData   = 0x3;
    static constexpr uint8_t CompData            = 0x4;
    static constexpr uint8_t SnpRespDataPtl      = 0x5;
    static constexpr uint8_t SnpRespDataFwded    = 0x6;
    static constexpr uint8_t WriteDataCancel     = 0x7;
    static constexpr uint8_t DataSepResp         = 0xB;
}

// CHI Snoop Opcodes (Opcode.scala)
namespace SnpOp {
    static constexpr uint8_t SnpLCrdReturn        = 0x00;
    static constexpr uint8_t SnpShared            = 0x01;
    static constexpr uint8_t SnpClean             = 0x02;
    static constexpr uint8_t SnpOnce              = 0x03;
    static constexpr uint8_t SnpNotSharedDirty    = 0x04;
    static constexpr uint8_t SnpUniqueStash       = 0x05;
    static constexpr uint8_t SnpMakeInvalidStash  = 0x06;
    static constexpr uint8_t SnpUnique            = 0x07;
    static constexpr uint8_t SnpCleanShared       = 0x08;
    static constexpr uint8_t SnpCleanInvalid      = 0x09;
    static constexpr uint8_t SnpMakeInvalid       = 0x0A;
    static constexpr uint8_t SnpStashUnique       = 0x0B;
    static constexpr uint8_t SnpStashShared       = 0x0C;
    static constexpr uint8_t SnpQuery             = 0x10;
    static constexpr uint8_t SnpSharedFwd         = 0x11;
    static constexpr uint8_t SnpCleanFwd          = 0x12;
    static constexpr uint8_t SnpOnceFwd           = 0x13;
    static constexpr uint8_t SnpNotSharedDirtyFwd = 0x14;
    static constexpr uint8_t SnpPreferUnique      = 0x15;
    static constexpr uint8_t SnpPreferUniqueFwd   = 0x16;
    static constexpr uint8_t SnpUniqueFwd         = 0x17;
}

// CHI Coherence States (Message.scala CHICohStates)
namespace CohState {
    static constexpr uint8_t I         = 0b000;
    static constexpr uint8_t SC        = 0b001;
    static constexpr uint8_t UC        = 0b010;
    static constexpr uint8_t UD        = 0b010;
    static constexpr uint8_t SD        = 0b011;
    static constexpr uint8_t PassDirty = 0b100;
    static constexpr uint8_t I_PD      = 0b100;
    static constexpr uint8_t SC_PD     = 0b101;
    static constexpr uint8_t UC_PD     = 0b110;
    static constexpr uint8_t UD_PD     = 0b110;
    static constexpr uint8_t SD_PD     = 0b111;

    inline constexpr uint8_t setPD(uint8_t st, bool pd) {
        return static_cast<uint8_t>((st & 0x3u) | (pd ? PassDirty : 0u));
    }
}

namespace LinkState {
    static constexpr uint8_t STOP       = 0;
    static constexpr uint8_t ACTIVATE   = 1;
    static constexpr uint8_t RUN        = 2;
    static constexpr uint8_t DEACTIVATE = 3;
}

inline bool isSnpXFwd(uint8_t op) {
    return op == SnpOp::SnpSharedFwd || op == SnpOp::SnpCleanFwd ||
           op == SnpOp::SnpOnceFwd || op == SnpOp::SnpNotSharedDirtyFwd ||
           op == SnpOp::SnpUniqueFwd || op == SnpOp::SnpPreferUniqueFwd;
}
inline bool isSnpOnceX(uint8_t op) { return op == SnpOp::SnpOnce || op == SnpOp::SnpOnceFwd; }
inline bool isSnpCleanX(uint8_t op) { return op == SnpOp::SnpClean || op == SnpOp::SnpCleanFwd; }
inline bool isSnpSharedX(uint8_t op) { return op == SnpOp::SnpShared || op == SnpOp::SnpSharedFwd; }
inline bool isSnpNotSharedDirtyX(uint8_t op) {
    return op == SnpOp::SnpNotSharedDirty || op == SnpOp::SnpNotSharedDirtyFwd;
}
inline bool isSnpToB(uint8_t op) {
    return isSnpCleanX(op) || isSnpSharedX(op) || isSnpNotSharedDirtyX(op);
}
inline bool isSnpToBNonFwd(uint8_t op) {
    return op == SnpOp::SnpClean || op == SnpOp::SnpNotSharedDirty || op == SnpOp::SnpShared;
}
inline bool isSnpToBFwd(uint8_t op) {
    return op == SnpOp::SnpCleanFwd || op == SnpOp::SnpNotSharedDirtyFwd || op == SnpOp::SnpSharedFwd;
}
inline bool isSnpUniqueX(uint8_t op) {
    return op == SnpOp::SnpUnique || op == SnpOp::SnpUniqueFwd || op == SnpOp::SnpUniqueStash ||
           op == SnpOp::SnpPreferUnique || op == SnpOp::SnpPreferUniqueFwd;
}
inline bool isSnpMakeInvalidX(uint8_t op) {
    return op == SnpOp::SnpMakeInvalid || op == SnpOp::SnpMakeInvalidStash;
}
inline bool isSnpToN(uint8_t op) {
    return isSnpUniqueX(op) || op == SnpOp::SnpCleanInvalid || isSnpMakeInvalidX(op);
}
inline bool isSnpToNNonFwd(uint8_t op) {
    return op == SnpOp::SnpUnique || op == SnpOp::SnpUniqueStash || op == SnpOp::SnpPreferUnique;
}
inline bool isSnpToNFwd(uint8_t op) {
    return op == SnpOp::SnpUniqueFwd || op == SnpOp::SnpPreferUniqueFwd;
}
inline bool isSnpStashX(uint8_t op) {
    return op == SnpOp::SnpStashUnique || op == SnpOp::SnpStashShared;
}
inline bool isSnpQuery(uint8_t op) { return op == SnpOp::SnpQuery; }

// Odd-parity DataCheck helper (TXDAT.scala / RXDAT.scala: byte.xorR ^ 1)
namespace RespErr {
    static constexpr uint8_t OK    = 0;
    static constexpr uint8_t EXOK  = 1;
    static constexpr uint8_t DERR  = 2;
    static constexpr uint8_t NDERR = 3;
}

inline uint32_t computeOddParityCheck32(const std::array<uint64_t, 4>& data256) {
    uint32_t dc = 0;
    for (size_t i = 0; i < 32; ++i) {
        uint8_t byte_val = static_cast<uint8_t>((data256[i / 8] >> ((i % 8) * 8)) & 0xFFu);
        uint32_t xor_r = static_cast<uint32_t>(__builtin_parity(byte_val));
        if ((xor_r ^ 1u) != 0u) {
            dc |= (1u << i);
        }
    }
    return dc;
}

inline bool hasOddParityError32(const std::array<uint64_t, 4>& data256, uint32_t dataCheck) {
    return computeOddParityCheck32(data256) != dataCheck;
}

// Bitfield pack/unpack helpers into Verilator WData (uint32_t words)
template <size_t NWords>
inline void putBits(std::array<uint32_t, NWords>& words, size_t lsb, size_t width, uint64_t val) {
    for (size_t b = 0; b < width; ++b) {
        size_t pos = lsb + b;
        uint32_t bit = static_cast<uint32_t>((val >> b) & 1ULL);
        if (bit) words[pos / 32] |= (1u << (pos % 32));
        else     words[pos / 32] &= ~(1u << (pos % 32));
    }
}

template <size_t NWords>
inline uint64_t getBits(const std::array<uint32_t, NWords>& words, size_t lsb, size_t width) {
    uint64_t val = 0;
    for (size_t b = 0; b < width; ++b) {
        size_t pos = lsb + b;
        uint64_t bit = (words[pos / 32] >> (pos % 32)) & 1u;
        val |= (bit << b);
    }
    return val;
}

struct ChiMemAttr {
    bool allocate = false;
    bool cacheable = false;
    bool device = false;
    bool ewa = false;
};

// Full CHI Issue E.b Flits matching Decoupled2LCredit*.sv & LCredit2Decoupled*.sv
struct ChiReqFull {
    uint8_t qos = 0;
    uint16_t tgtID = 0;
    uint16_t srcID = 0;
    uint16_t txnID = 0;
    uint16_t returnNID = 0;
    bool stashNIDValid = false;
    uint16_t returnTxnID = 0;
    uint8_t opcode = 0;
    uint8_t size = 0;
    uint64_t addr = 0;
    bool ns = false;
    bool likelyshared = false;
    bool allowRetry = true;
    uint8_t order = 0;
    uint8_t pCrdType = 0;
    ChiMemAttr memAttr{};
    bool snpAttr = false;
    uint8_t lpIDWithPadding = 0;
    bool snoopMe = false;
    bool expCompAck = false;
    uint8_t tagOp = 0;
    bool traceTag = false;
    bool mpam_perfMonGroup = false;
    uint16_t mpam_partID = 0;
    bool mpam_mpamNS = false;
    uint8_t rsvdc = 0;

    std::array<uint32_t, 6> pack() const {
        std::array<uint32_t, 6> w{};
        size_t o = 0;
        putBits(w, o, 4, qos); o += 4;
        putBits(w, o, 11, tgtID); o += 11;
        putBits(w, o, 11, srcID); o += 11;
        putBits(w, o, 12, txnID); o += 12;
        putBits(w, o, 11, returnNID); o += 11;
        putBits(w, o, 1, stashNIDValid ? 1 : 0); o += 1;
        putBits(w, o, 12, returnTxnID); o += 12;
        putBits(w, o, 7, opcode); o += 7;
        putBits(w, o, 3, size); o += 3;
        putBits(w, o, 48, addr); o += 48;
        putBits(w, o, 1, ns ? 1 : 0); o += 1;
        putBits(w, o, 1, likelyshared ? 1 : 0); o += 1;
        putBits(w, o, 1, allowRetry ? 1 : 0); o += 1;
        putBits(w, o, 2, order); o += 2;
        putBits(w, o, 4, pCrdType); o += 4;
        putBits(w, o, 1, memAttr.ewa ? 1 : 0); o += 1;
        putBits(w, o, 1, memAttr.device ? 1 : 0); o += 1;
        putBits(w, o, 1, memAttr.cacheable ? 1 : 0); o += 1;
        putBits(w, o, 1, memAttr.allocate ? 1 : 0); o += 1;
        putBits(w, o, 1, snpAttr ? 1 : 0); o += 1;
        putBits(w, o, 8, lpIDWithPadding); o += 8;
        putBits(w, o, 1, snoopMe ? 1 : 0); o += 1;
        putBits(w, o, 1, expCompAck ? 1 : 0); o += 1;
        putBits(w, o, 2, tagOp); o += 2;
        putBits(w, o, 1, traceTag ? 1 : 0); o += 1;
        putBits(w, o, 1, mpam_mpamNS ? 1 : 0); o += 1;
        putBits(w, o, 9, mpam_partID); o += 9;
        putBits(w, o, 1, mpam_perfMonGroup ? 1 : 0); o += 1;
        putBits(w, o, 4, rsvdc); o += 4;
        assert(o == REQ_FLIT_BITS);
        return w;
    }

    static ChiReqFull unpack(const std::array<uint32_t, 6>& w) {
        ChiReqFull f{};
        size_t o = 0;
        f.qos = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.tgtID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.srcID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.txnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.returnNID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.stashNIDValid = getBits(w, o, 1) != 0; o += 1;
        f.returnTxnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.opcode = static_cast<uint8_t>(getBits(w, o, 7)); o += 7;
        f.size = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.addr = getBits(w, o, 48); o += 48;
        f.ns = getBits(w, o, 1) != 0; o += 1;
        f.likelyshared = getBits(w, o, 1) != 0; o += 1;
        f.allowRetry = getBits(w, o, 1) != 0; o += 1;
        f.order = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.pCrdType = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.memAttr.ewa = getBits(w, o, 1) != 0; o += 1;
        f.memAttr.device = getBits(w, o, 1) != 0; o += 1;
        f.memAttr.cacheable = getBits(w, o, 1) != 0; o += 1;
        f.memAttr.allocate = getBits(w, o, 1) != 0; o += 1;
        f.snpAttr = getBits(w, o, 1) != 0; o += 1;
        f.lpIDWithPadding = static_cast<uint8_t>(getBits(w, o, 8)); o += 8;
        f.snoopMe = getBits(w, o, 1) != 0; o += 1;
        f.expCompAck = getBits(w, o, 1) != 0; o += 1;
        f.tagOp = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.traceTag = getBits(w, o, 1) != 0; o += 1;
        f.mpam_mpamNS = getBits(w, o, 1) != 0; o += 1;
        f.mpam_partID = static_cast<uint16_t>(getBits(w, o, 9)); o += 9;
        f.mpam_perfMonGroup = getBits(w, o, 1) != 0; o += 1;
        f.rsvdc = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        return f;
    }
};

struct ChiRspFull {
    uint8_t qos = 0;
    uint16_t tgtID = 0;
    uint16_t srcID = 0;
    uint16_t txnID = 0;
    uint8_t opcode = 0;
    uint8_t respErr = 0;
    uint8_t resp = 0;
    uint8_t fwdState = 0;
    uint8_t cBusy = 0;
    uint16_t dbID = 0;
    uint8_t pCrdType = 0;
    uint8_t tagOp = 0;
    bool traceTag = false;

    std::array<uint32_t, 3> pack() const {
        std::array<uint32_t, 3> w{};
        size_t o = 0;
        putBits(w, o, 4, qos); o += 4;
        putBits(w, o, 11, tgtID); o += 11;
        putBits(w, o, 11, srcID); o += 11;
        putBits(w, o, 12, txnID); o += 12;
        putBits(w, o, 5, opcode); o += 5;
        putBits(w, o, 2, respErr); o += 2;
        putBits(w, o, 3, resp); o += 3;
        putBits(w, o, 3, fwdState); o += 3;
        putBits(w, o, 3, cBusy); o += 3;
        putBits(w, o, 12, dbID); o += 12;
        putBits(w, o, 4, pCrdType); o += 4;
        putBits(w, o, 2, tagOp); o += 2;
        putBits(w, o, 1, traceTag ? 1 : 0); o += 1;
        assert(o == RSP_FLIT_BITS);
        return w;
    }

    static ChiRspFull unpack(const std::array<uint32_t, 3>& w) {
        ChiRspFull f{};
        size_t o = 0;
        f.qos = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.tgtID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.srcID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.txnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.opcode = static_cast<uint8_t>(getBits(w, o, 5)); o += 5;
        f.respErr = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.resp = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.fwdState = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.cBusy = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.dbID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.pCrdType = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.tagOp = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.traceTag = getBits(w, o, 1) != 0; o += 1;
        return f;
    }
};

struct ChiDatFull {
    uint8_t qos = 0;
    uint16_t tgtID = 0;
    uint16_t srcID = 0;
    uint16_t txnID = 0;
    uint16_t homeNID = 0;
    uint8_t opcode = 0;
    uint8_t respErr = 0;
    uint8_t resp = 0;
    uint8_t dataSource = 0;
    uint8_t cBusy = 0;
    uint16_t dbID = 0;
    uint8_t ccID = 0;
    uint8_t dataID = 0;
    uint8_t tagOp = 0;
    uint8_t tag = 0;
    uint8_t tu = 0;
    bool traceTag = false;
    uint8_t rsvdc = 0;
    uint32_t be = 0xFFFFFFFFu;
    std::array<uint64_t, 4> data{};
    uint32_t dataCheck = 0xFFFFFFFFu;
    uint8_t poison = 0;

    std::array<uint32_t, 14> pack() const {
        std::array<uint32_t, 14> w{};
        size_t o = 0;
        putBits(w, o, 4, qos); o += 4;
        putBits(w, o, 11, tgtID); o += 11;
        putBits(w, o, 11, srcID); o += 11;
        putBits(w, o, 12, txnID); o += 12;
        putBits(w, o, 11, homeNID); o += 11;
        putBits(w, o, 4, opcode); o += 4;
        putBits(w, o, 2, respErr); o += 2;
        putBits(w, o, 3, resp); o += 3;
        putBits(w, o, 4, dataSource); o += 4;
        putBits(w, o, 3, cBusy); o += 3;
        putBits(w, o, 12, dbID); o += 12;
        putBits(w, o, 2, ccID); o += 2;
        putBits(w, o, 2, dataID); o += 2;
        putBits(w, o, 2, tagOp); o += 2;
        putBits(w, o, 8, tag); o += 8;
        putBits(w, o, 2, tu); o += 2;
        putBits(w, o, 1, traceTag ? 1 : 0); o += 1;
        putBits(w, o, 4, rsvdc); o += 4;
        putBits(w, o, 32, be); o += 32;
        for (size_t k = 0; k < 4; ++k) {
            putBits(w, o, 64, data[k]); o += 64;
        }
        putBits(w, o, 32, dataCheck); o += 32;
        putBits(w, o, 4, poison); o += 4;
        assert(o == DAT_FLIT_BITS);
        return w;
    }

    static ChiDatFull unpack(const std::array<uint32_t, 14>& w) {
        ChiDatFull f{};
        size_t o = 0;
        f.qos = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.tgtID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.srcID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.txnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.homeNID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.opcode = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.respErr = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.resp = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.dataSource = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.cBusy = static_cast<uint8_t>(getBits(w, o, 3)); o += 3;
        f.dbID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.ccID = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.dataID = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.tagOp = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.tag = static_cast<uint8_t>(getBits(w, o, 8)); o += 8;
        f.tu = static_cast<uint8_t>(getBits(w, o, 2)); o += 2;
        f.traceTag = getBits(w, o, 1) != 0; o += 1;
        f.rsvdc = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.be = static_cast<uint32_t>(getBits(w, o, 32)); o += 32;
        for (size_t k = 0; k < 4; ++k) {
            f.data[k] = getBits(w, o, 64); o += 64;
        }
        f.dataCheck = static_cast<uint32_t>(getBits(w, o, 32)); o += 32;
        f.poison = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        return f;
    }
};

struct ChiSnpFull {
    uint8_t qos = 0;
    uint16_t srcID = 0;
    uint16_t txnID = 0;
    uint16_t fwdNID = 0;
    uint16_t fwdTxnID = 0;
    uint8_t opcode = 0;
    uint64_t addr = 0; // 45-bit snp addr (byte_addr >> 3)
    bool ns = false;
    bool doNotGoToSD = false;
    bool retToSrc = false;
    bool traceTag = false;
    bool mpam_mpamNS = false;
    uint16_t mpam_partID = 0;
    bool mpam_perfMonGroup = false;

    std::array<uint32_t, 4> pack() const {
        std::array<uint32_t, 4> w{};
        size_t o = 0;
        putBits(w, o, 4, qos); o += 4;
        putBits(w, o, 11, srcID); o += 11;
        putBits(w, o, 12, txnID); o += 12;
        putBits(w, o, 11, fwdNID); o += 11;
        putBits(w, o, 12, fwdTxnID); o += 12;
        putBits(w, o, 5, opcode); o += 5;
        putBits(w, o, 45, addr); o += 45;
        putBits(w, o, 1, ns ? 1 : 0); o += 1;
        putBits(w, o, 1, doNotGoToSD ? 1 : 0); o += 1;
        putBits(w, o, 1, retToSrc ? 1 : 0); o += 1;
        putBits(w, o, 1, traceTag ? 1 : 0); o += 1;
        putBits(w, o, 1, mpam_mpamNS ? 1 : 0); o += 1;
        putBits(w, o, 9, mpam_partID); o += 9;
        putBits(w, o, 1, mpam_perfMonGroup ? 1 : 0); o += 1;
        assert(o == SNP_FLIT_BITS);
        return w;
    }

    static ChiSnpFull unpack(const std::array<uint32_t, 4>& w) {
        ChiSnpFull f{};
        size_t o = 0;
        f.qos = static_cast<uint8_t>(getBits(w, o, 4)); o += 4;
        f.srcID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.txnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.fwdNID = static_cast<uint16_t>(getBits(w, o, 11)); o += 11;
        f.fwdTxnID = static_cast<uint16_t>(getBits(w, o, 12)); o += 12;
        f.opcode = static_cast<uint8_t>(getBits(w, o, 5)); o += 5;
        f.addr = getBits(w, o, 45); o += 45;
        f.ns = getBits(w, o, 1) != 0; o += 1;
        f.doNotGoToSD = getBits(w, o, 1) != 0; o += 1;
        f.retToSrc = getBits(w, o, 1) != 0; o += 1;
        f.traceTag = getBits(w, o, 1) != 0; o += 1;
        f.mpam_mpamNS = getBits(w, o, 1) != 0; o += 1;
        f.mpam_partID = static_cast<uint16_t>(getBits(w, o, 9)); o += 9;
        f.mpam_perfMonGroup = getBits(w, o, 1) != 0; o += 1;
        return f;
    }
};

} // namespace chi

// =============================================================================
// 1:1 Chisel Queue(gen, entries, pipe, flow) using CircularQueuePtr & Reg
// =============================================================================
template <typename T, size_t Entries, bool Pipe = false, bool Flow = false>
class UncoreQueue {
public:
    using Ptr = CircularQueuePtr<Entries>;

private:
    std::array<T, Entries> ram{};
    Reg<Ptr> enq_ptr{};
    Reg<Ptr> deq_ptr{};
    bool pending_write = false;
    uint32_t pending_write_idx = 0;
    T pending_write_data{};

public:
    void reset() {
        ram.fill(T{});
        enq_ptr.reset();
        deq_ptr.reset();
        pending_write = false;
    }

    [[nodiscard]] bool empty() const noexcept { return enq_ptr.q == deq_ptr.q; }
    [[nodiscard]] bool full() const noexcept { return Ptr::isFull(enq_ptr.q, deq_ptr.q); }
    [[nodiscard]] uint32_t count() const noexcept { return Ptr::distanceBetween(enq_ptr.q, deq_ptr.q); }

    [[nodiscard]] bool deqValid(bool enq_valid = false) const noexcept {
        if constexpr (Flow) return !empty() || enq_valid;
        return !empty();
    }

    [[nodiscard]] const T& deqBits(const T& enq_bits) const noexcept {
        if constexpr (Flow) {
            if (empty()) return enq_bits;
        }
        return ram[deq_ptr.q.value];
    }

    [[nodiscard]] const T& peekFront() const noexcept {
        return ram[deq_ptr.q.value];
    }

    [[nodiscard]] bool enqReady(bool deq_ready = false) const noexcept {
        if constexpr (Pipe) return !full() || deq_ready;
        return !full();
    }

    void evalComb(bool enq_valid, const T& enq_bits, bool deq_ready,
                  bool& enq_ready_out, bool& deq_valid_out, T& deq_bits_out) {
        bool is_empty = empty();
        bool is_full = full();
        deq_valid_out = Flow ? (!is_empty || enq_valid) : !is_empty;
        deq_bits_out = (Flow && is_empty) ? enq_bits : ram[deq_ptr.q.value];
        enq_ready_out = Pipe ? (!is_full || deq_ready) : !is_full;

        bool do_enq = enq_ready_out && enq_valid;
        bool do_deq = deq_ready && deq_valid_out;
        if constexpr (Flow) {
            if (is_empty) {
                do_deq = false;
                if (deq_ready) do_enq = false;
            }
        }

        enq_ptr.d = do_enq ? (enq_ptr.q + 1u) : enq_ptr.q;
        deq_ptr.d = do_deq ? (deq_ptr.q + 1u) : deq_ptr.q;
        pending_write = do_enq;
        if (do_enq) {
            pending_write_idx = enq_ptr.q.value;
            pending_write_data = enq_bits;
        }
    }

    void posedge() {
        if (pending_write) {
            ram[pending_write_idx] = pending_write_data;
            pending_write = false;
        }
        enq_ptr.posedge();
        deq_ptr.posedge();
    }
};

// =============================================================================
// 1:1 Chisel FastArbiter & TwoLevelRRArbiter (utility/FastArbiter.scala)
// =============================================================================
inline uint64_t maskToOH64(uint64_t mask) noexcept {
    return mask & (~mask + 1ULL);
}

inline size_t ohToUInt64(uint64_t oh, size_t n) noexcept {
    for (size_t i = 0; i < n; ++i) {
        if ((oh >> i) & 1ULL) return i;
    }
    return 0;
}

template <size_t N>
class FastArbiterN {
    static_assert(N > 0 && N <= 64, "FastArbiterN supports 1..64 inputs");

private:
    RegEnable<uint64_t> pendingMask{0};
    RegEnable<uint64_t> rrGrantMask{0};

public:
    void reset() {
        pendingMask.reset();
        rrGrantMask.reset();
    }

    void evalComb(uint64_t valids, bool out_ready,
                  bool& out_valid, size_t& chosen, uint64_t& chosenOH) {
        uint64_t rrSelOH = maskToOH64(rrGrantMask.q & pendingMask.q);
        uint64_t firstOneOH = maskToOH64(valids);
        bool rrValid = (rrSelOH & valids) != 0ULL;
        chosenOH = rrValid ? rrSelOH : firstOneOH;
        out_valid = (valids != 0ULL);
        chosen = ohToUInt64(chosenOH, N);

        bool out_fire = out_valid && out_ready;
        uint64_t next_pending = valids & (~chosenOH);
        uint64_t next_rr = 0;
        for (size_t i = 1; i < N; ++i) {
            uint64_t lower_mask = (1ULL << i) - 1ULL;
            if ((chosenOH & lower_mask) != 0ULL) {
                next_rr |= (1ULL << i);
            }
        }
        pendingMask.update(next_pending, out_fire);
        rrGrantMask.update(next_rr, out_fire);
    }

    void posedge() {
        pendingMask.posedge();
        rrGrantMask.posedge();
    }
};

template <size_t N>
class TwoLevelRRArbiterN {
    static_assert(N > 0 && N <= 128, "TwoLevelRRArbiterN supports 1..128 inputs");
    static constexpr size_t Mid = (N > 1) ? (N / 2) : 1;
    static constexpr size_t Rest = (N > 1) ? (N - Mid) : 1;

private:
    FastArbiterN<Mid> lowArb;
    FastArbiterN<Rest> highArb;
    Reg<bool> selLow{false};

public:
    void reset() {
        lowArb.reset();
        highArb.reset();
        selLow.reset();
    }

    void evalComb(const std::array<bool, N>& valids, bool out_ready,
                  bool& out_valid, size_t& chosen, std::array<bool, N>& chosen_oh) {
        chosen_oh.fill(false);
        if constexpr (N == 1) {
            out_valid = valids[0];
            chosen = 0;
            chosen_oh[0] = valids[0];
            selLow.d = selLow.q;
            return;
        } else {
            uint64_t low_v = 0;
            for (size_t i = 0; i < Mid; ++i) {
                if (valids[i]) low_v |= (1ULL << i);
            }
            uint64_t high_v = 0;
            for (size_t i = 0; i < Rest; ++i) {
                if (valids[Mid + i]) high_v |= (1ULL << i);
            }

            bool low_valid = (low_v != 0ULL);
            bool high_valid = (high_v != 0ULL);
            bool finalSelLow = false;
            if (low_valid && high_valid) finalSelLow = selLow.q;
            else if (low_valid && !high_valid) finalSelLow = true;
            else finalSelLow = false;

            out_valid = low_valid || high_valid;
            bool low_ready = out_ready && finalSelLow;
            bool high_ready = out_ready && !finalSelLow;

            bool lv_out = false, hv_out = false;
            size_t l_chosen = 0, h_chosen = 0;
            uint64_t l_oh = 0, h_oh = 0;
            lowArb.evalComb(low_v, low_ready, lv_out, l_chosen, l_oh);
            highArb.evalComb(high_v, high_ready, hv_out, h_chosen, h_oh);

            if (finalSelLow) {
                chosen = l_chosen;
                if (out_valid) chosen_oh[l_chosen] = true;
            } else {
                chosen = Mid + h_chosen;
                if (out_valid) chosen_oh[Mid + h_chosen] = true;
            }

            selLow.d = selLow.q;
            if (out_valid && out_ready) {
                selLow.d = finalSelLow ? (!high_valid) : low_valid;
            }
        }
    }

    void posedge() {
        if constexpr (N > 1) {
            lowArb.posedge();
            highArb.posedge();
            selLow.posedge();
        }
    }
};

// =============================================================================
// 1:1 Chisel Decoupled2LCredit & LCredit2Decoupled (LinkLayer.scala)
// =============================================================================
template <size_t FlitWords>
class Decoupled2LCreditLink {
private:
    Reg<uint8_t> lcreditPool{0};
    Reg<bool> out_flitpend{false};
    Reg<bool> out_flitv{false};
    RegEnable<std::array<uint32_t, FlitWords>> out_flit{};

public:
    void reset() {
        lcreditPool.reset();
        out_flitpend.reset();
        out_flitv.reset();
        out_flit.reset();
    }

    [[nodiscard]] bool inReady(uint8_t link_state) const noexcept {
        bool disableFlit = (link_state == chi::LinkState::STOP || link_state == chi::LinkState::ACTIVATE);
        return (lcreditPool.q != 0u) && !disableFlit;
    }

    [[nodiscard]] bool flitpend() const noexcept { return out_flitpend.q; }
    [[nodiscard]] bool flitv() const noexcept { return out_flitv.q; }
    [[nodiscard]] const std::array<uint32_t, FlitWords>& flit() const noexcept { return out_flit.q; }

    void evalComb(bool in_valid, const std::array<uint32_t, FlitWords>& in_flit,
                  bool lcrdv, uint8_t link_state, bool& in_ready_out) {
        evalCombLazy(in_valid, [&]() -> const std::array<uint32_t, FlitWords>& {
            return in_flit;
        }, lcrdv, link_state, in_ready_out);
    }

    template <typename PackFn>
    void evalCombLazy(bool in_valid, PackFn&& pack_fn,
                      bool lcrdv, uint8_t link_state, bool& in_ready_out) {
        in_ready_out = inReady(link_state);
        bool acceptLCredit = lcrdv && (link_state != chi::LinkState::STOP);
        bool returnLCreditValid = !in_valid && (link_state == chi::LinkState::DEACTIVATE) && (lcreditPool.q != 0u);
        bool fire_flit = (in_valid && in_ready_out) || returnLCreditValid;

        uint8_t next_pool = lcreditPool.q;
        if (acceptLCredit) {
            if (!fire_flit && next_pool < 15u) next_pool++;
        } else if (fire_flit && next_pool > 0u) {
            next_pool--;
        }
        lcreditPool.d = next_pool;
        out_flitpend.d = true;
        out_flitv.d = fire_flit;
        static constexpr std::array<uint32_t, FlitWords> zero_flit{};
        if (fire_flit && in_valid) {
            out_flit.update(pack_fn(), true);
        } else {
            out_flit.update(zero_flit, fire_flit);
        }
    }

    void posedge() {
        lcreditPool.posedge();
        out_flitpend.posedge();
        out_flitv.posedge();
        out_flit.posedge();
    }
};

template <typename TFlit, size_t FlitWords, size_t Credits, bool Blocking>
class LCredit2DecoupledLink {
private:
    Reg<uint8_t> lcreditInflight{0};
    Reg<uint8_t> lcreditPool{static_cast<uint8_t>(Credits)};
    Reg<bool> out_lcrdv{false};
    UncoreQueue<TFlit, Credits, /*Pipe=*/true, /*Flow=*/false> queue;

public:
    void reset() {
        lcreditInflight.reset();
        lcreditPool.reset();
        out_lcrdv.reset();
        queue.reset();
    }

    [[nodiscard]] bool lcrdv() const noexcept { return out_lcrdv.q; }
    [[nodiscard]] bool reclaimLCredit() const noexcept { return lcreditInflight.q == 0u; }

    void evalComb(bool in_flitv, const std::array<uint32_t, FlitWords>& in_flit_raw,
                  bool out_ready, uint8_t link_state,
                  bool& out_valid, TFlit& out_bits) {
        bool enableLCredit = (link_state == chi::LinkState::RUN);
        bool accept = (lcreditInflight.q != 0u) && in_flitv;

        bool lcreditOut = false;
        if constexpr (Blocking) {
            bool q_deq_valid = !queue.empty();
            TFlit q_front = q_deq_valid ? queue.peekFront() : TFlit{};
            bool is_lcrd_return = q_deq_valid && (q_front.opcode == 0u);
            bool q_deq_ready = out_ready || is_lcrd_return;

            bool q_enq_ready = false, q_dv = false;
            TFlit q_db{};
            if (accept) {
                TFlit unpacked = TFlit::unpack(in_flit_raw);
                queue.evalComb(true, unpacked, q_deq_ready, q_enq_ready, q_dv, q_db);
            } else {
                static const TFlit empty_flit{};
                queue.evalComb(false, empty_flit, q_deq_ready, q_enq_ready, q_dv, q_db);
            }

            lcreditOut = (lcreditPool.q > queue.count()) && enableLCredit;
            out_valid = q_dv && (q_db.opcode != 0u);
            out_bits = q_db;
        } else {
            lcreditOut = (lcreditPool.q > 0u) && enableLCredit && out_ready;
            if (accept) {
                TFlit unpacked = TFlit::unpack(in_flit_raw);
                out_valid = (unpacked.opcode != 0u);
                out_bits = unpacked;
            } else {
                out_valid = false;
            }
        }

        uint8_t next_in = lcreditInflight.q;
        uint8_t next_pool = lcreditPool.q;
        if (lcreditOut) {
            if (!accept) {
                next_in++;
                next_pool--;
            }
        } else if (accept) {
            next_in--;
            next_pool++;
        }
        lcreditInflight.d = next_in;
        lcreditPool.d = next_pool;
        out_lcrdv.d = lcreditOut;
    }

    void posedge() {
        lcreditInflight.posedge();
        lcreditPool.posedge();
        out_lcrdv.posedge();
        if constexpr (Blocking) {
            queue.posedge();
        }
    }
};

// =============================================================================
// Raw CHI Port Pin Bundle (matches VCoupledL2 io_chi_* & OpenLLC PortIO)
// =============================================================================
struct ChiPortPins {
    // Outputs from RN (CoupledL2) / Inputs to HN (OpenLLC)
    bool txsactive = false;
    bool syscoreq = false;
    bool tx_linkactivereq = false;
    bool tx_req_flitpend = false;
    bool tx_req_flitv = false;
    std::array<uint32_t, 6> tx_req_flit{};
    bool tx_rsp_flitpend = false;
    bool tx_rsp_flitv = false;
    std::array<uint32_t, 3> tx_rsp_flit{};
    bool tx_dat_flitpend = false;
    bool tx_dat_flitv = false;
    std::array<uint32_t, 14> tx_dat_flit{};
    bool rx_linkactiveack = false;
    bool rx_rsp_lcrdv = false;
    bool rx_dat_lcrdv = false;
    bool rx_snp_lcrdv = false;

    // Inputs to RN (CoupledL2) / Outputs from HN (OpenLLC)
    bool rxsactive = false;
    bool syscoack = false;
    bool tx_linkactiveack = false;
    bool tx_req_lcrdv = false;
    bool tx_rsp_lcrdv = false;
    bool tx_dat_lcrdv = false;
    bool rx_linkactivereq = false;
    bool rx_rsp_flitpend = false;
    bool rx_rsp_flitv = false;
    std::array<uint32_t, 3> rx_rsp_flit{};
    bool rx_dat_flitpend = false;
    bool rx_dat_flitv = false;
    std::array<uint32_t, 14> rx_dat_flit{};
    bool rx_snp_flitpend = false;
    bool rx_snp_flitv = false;
    std::array<uint32_t, 4> rx_snp_flit{};

    // Dedicated XSTop TargetBinder MMIO link (linkMonitor_2 <-> OpenNCB_1 chi_mmioBridge_opt)
    bool raw_reset = false;
    bool has_mmio = false;
    bool mmio_txsactive = false;
    bool mmio_tx_linkactivereq = false;
    bool mmio_tx_req_flitpend = false;
    bool mmio_tx_req_flitv = false;
    std::array<uint32_t, 6> mmio_tx_req_flit{};
    bool mmio_tx_dat_flitpend = false;
    bool mmio_tx_dat_flitv = false;
    std::array<uint32_t, 14> mmio_tx_dat_flit{};
    bool mmio_rx_linkactiveack = false;
    bool mmio_rx_rsp_lcrdv = false;
    bool mmio_rx_dat_lcrdv = false;

    bool mmio_rxsactive = false;
    bool mmio_tx_linkactiveack = false;
    bool mmio_tx_req_lcrdv = false;
    bool mmio_tx_dat_lcrdv = false;
    bool mmio_rx_linkactivereq = false;
    bool mmio_rx_rsp_flitpend = false;
    bool mmio_rx_rsp_flitv = false;
    std::array<uint32_t, 3> mmio_rx_rsp_flit{};
    bool mmio_rx_dat_flitpend = false;
    bool mmio_rx_dat_flitv = false;
    std::array<uint32_t, 14> mmio_rx_dat_flit{};
};

// =============================================================================
// 1:1 CoupledL2 LinkMonitor (coupledL2/LinkMonitor.scala & LinkMonitor.sv)
// =============================================================================
class CoupledL2LinkMonitor {
private:
    Reg<uint8_t> txState{chi::LinkState::STOP};
    Reg<uint8_t> rxState{chi::LinkState::STOP};
    Reg<bool> exitcoDone_reg{false};
    Reg<bool> tx_linkactivereq_reg{false};
    Reg<bool> rx_linkactivereq_d1{false};
    Reg<bool> rx_linkactiveack_reg{false};
    Reg<bool> syscoreq_reg{false};
    Reg<bool> txsactive_reg{false};

    Decoupled2LCreditLink<6> txreq_link;
    Decoupled2LCreditLink<3> txrsp_link;
    Decoupled2LCreditLink<14> txdat_link;
    LCredit2DecoupledLink<chi::ChiSnpFull, 4, 4, true> rxsnp_link;
    LCredit2DecoupledLink<chi::ChiRspFull, 3, 15, false> rxrsp_link;
    LCredit2DecoupledLink<chi::ChiDatFull, 14, 15, false> rxdat_link;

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
        exitcoDone_reg.reset();
        tx_linkactivereq_reg.reset();
        // rx_linkactivereq_d1 (io_out_rx_linkactiveack_REG) is an un-reset RegNext in LinkMonitor.sv:263
        rx_linkactiveack_reg.reset();
        syscoreq_reg.reset();
        txsactive_reg.reset();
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

    void syncOutputs(ChiPortPins& pins) const noexcept {
        pins.txsactive = txsactive_reg.q;
        pins.syscoreq = syscoreq_reg.q;
        pins.tx_linkactivereq = tx_linkactivereq_reg.q;
        pins.rx_linkactiveack = rx_linkactiveack_reg.q;

        pins.tx_req_flitpend = txreq_link.flitpend();
        pins.tx_req_flitv = txreq_link.flitv();
        pins.tx_req_flit = txreq_link.flit();

        pins.tx_rsp_flitpend = txrsp_link.flitpend();
        pins.tx_rsp_flitv = txrsp_link.flitv();
        pins.tx_rsp_flit = txrsp_link.flit();

        pins.tx_dat_flitpend = txdat_link.flitpend();
        pins.tx_dat_flitv = txdat_link.flitv();
        pins.tx_dat_flit = txdat_link.flit();

        pins.rx_snp_lcrdv = rxsnp_link.lcrdv();
        pins.rx_rsp_lcrdv = rxrsp_link.lcrdv();
        pins.rx_dat_lcrdv = rxdat_link.lcrdv();
    }

    void evalComb(uint16_t nodeID, ChiPortPins& pins,
                  bool txreq_valid, const chi::ChiReqFull& txreq_bits, bool& txreq_ready,
                  bool txrsp_valid, const chi::ChiRspFull& txrsp_bits, bool& txrsp_ready,
                  bool txdat_valid, const chi::ChiDatFull& txdat_bits, bool& txdat_ready,
                  bool rxsnp_ready, bool& rxsnp_valid, chi::ChiSnpFull& rxsnp_bits,
                  bool rxrsp_ready, bool& rxrsp_valid, chi::ChiRspFull& rxrsp_bits,
                  bool rxdat_ready, bool& rxdat_valid, chi::ChiDatFull& rxdat_bits) {
        syncOutputs(pins);

        txreq_link.evalCombLazy(txreq_valid, [&]() {
            auto b = txreq_bits;
            b.srcID = nodeID & 0x7FFu;
            return b.pack();
        }, pins.tx_req_lcrdv, txState.q, txreq_ready);
        txrsp_link.evalCombLazy(txrsp_valid, [&]() {
            auto b = txrsp_bits;
            b.srcID = nodeID & 0x7FFu;
            return b.pack();
        }, pins.tx_rsp_lcrdv, txState.q, txrsp_ready);
        txdat_link.evalCombLazy(txdat_valid, [&]() {
            auto b = txdat_bits;
            b.srcID = nodeID & 0x7FFu;
            return b.pack();
        }, pins.tx_dat_lcrdv, txState.q, txdat_ready);

        rxsnp_link.evalComb(pins.rx_snp_flitv, pins.rx_snp_flit, rxsnp_ready, rxState.q, rxsnp_valid, rxsnp_bits);
        rxrsp_link.evalComb(pins.rx_rsp_flitv, pins.rx_rsp_flit, rxrsp_ready, rxState.q, rxrsp_valid, rxrsp_bits);
        rxdat_link.evalComb(pins.rx_dat_flitv, pins.rx_dat_flit, rxdat_ready, rxState.q, rxdat_valid, rxdat_bits);

        bool rxDeact = rxsnp_link.reclaimLCredit() && rxrsp_link.reclaimLCredit() && rxdat_link.reclaimLCredit();
        bool exitcoDone = !syscoreq_reg.q && !pins.syscoack && exitcoDone_reg.q;

        txState.d = decodeLinkState(tx_linkactivereq_reg.q, pins.tx_linkactiveack);
        rxState.d = decodeLinkState(pins.rx_linkactivereq, rx_linkactiveack_reg.q);
        exitcoDone_reg.d = true;
        tx_linkactivereq_reg.d = !exitcoDone;
        rx_linkactivereq_d1.d = pins.rx_linkactivereq;
        rx_linkactiveack_reg.d = rx_linkactivereq_d1.q || !rxDeact;
        syscoreq_reg.d = true;
        txsactive_reg.d = !exitcoDone;
    }

    void evalResetComb(const ChiPortPins& pins) noexcept {
        rx_linkactivereq_d1.d = pins.rx_linkactivereq;
    }

    void stepUnresetRegs() noexcept {
        rx_linkactivereq_d1.posedge();
    }

    void posedge() {
        txState.posedge();
        rxState.posedge();
        exitcoDone_reg.posedge();
        tx_linkactivereq_reg.posedge();
        rx_linkactiveack_reg.posedge();
        syscoreq_reg.posedge();
        txsactive_reg.posedge();
        txreq_link.posedge();
        txrsp_link.posedge();
        txdat_link.posedge();
        rxsnp_link.posedge();
        rxrsp_link.posedge();
        rxdat_link.posedge();
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_UNCORE_CHI_XBAR_HH__
