// Frozen Inter-Subsystem IO Bundle Contracts
// Mirrors rtl/src/main/scala/xiangshan/Bundles.scala, XSCache TileLink/CHI, & AXI4
#ifndef __CPU_KMHV3_COMMON_BUNDLES_HH__
#define __CPU_KMHV3_COMMON_BUNDLES_HH__

#include <array>
#include <cstdint>

#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

// Base RTL Module Contract (2-phase synchronous evaluation)
class XSModule {
public:
    virtual ~XSModule() = default;
    virtual void reset(bool rst) = 0;
    virtual void evalComb() = 0;
    virtual void posedge() = 0;
};

// Standard Queue Pointers (DefaultConfig)
using FtqPtr = CircularQueuePtr<DefaultConfigParams::FtqSize>;
using RobPtr = CircularQueuePtr<DefaultConfigParams::RobSize>;
using LqPtr  = CircularQueuePtr<DefaultConfigParams::VirtualLoadQueueSize>;
using SqPtr  = CircularQueuePtr<DefaultConfigParams::StoreQueueSize>;

// Redirect Bundle (Mirrors Bundles.scala: Redirect)
enum class RedirectLevel : uint8_t {
    FlushAfter = 0, // Redirect instructions strictly after robIdx
    Flush      = 1  // Flush robIdx itself as well (e.g. replay / exception /csr / fence)
};

struct CfiUpdateInfo {
    uint64_t pc = 0;
    uint64_t target = 0;
    bool pd_valid = false;
    bool pd_isRVC = false;
    uint8_t pd_brType = 0;
    bool pd_isCall = false;
    bool pd_isRet = false;
    bool predTaken = false;
    bool taken = false;
    bool isMisPred = false;
    uint16_t shr = 0;
};

struct RedirectBundle {
    RobPtr robIdx{};
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    RedirectLevel level = RedirectLevel::FlushAfter;
    bool interrupt = false;
    bool isException = false;
    bool isLoadStore = false;
    bool isFlushPipe = false;
    CfiUpdateInfo cfiUpdate{};
    FtqPtr stFtqIdx{};
    uint8_t stFtqOffset = 0;

    [[nodiscard]] bool shouldFlush(const RobPtr& ptr) const noexcept {
        return (level == RedirectLevel::Flush) ? (ptr >= robIdx) : (ptr > robIdx);
    }
};

// Frontend -> CtrlBlock Fetch/PreDecode Bundles (Mirrors CfCtrl / CtrlFlow)
struct PreDecodeInfo {
    bool valid = false;
    bool isRVC = false;
    uint8_t brType = 0; // 0: none, 1: branch, 2: jal, 3: jalr
    bool isCall = false;
    bool isRet = false;
};

struct CfCtrlBundle {
    uint32_t instr = 0;
    uint64_t pc = 0;
    uint64_t foldpc = 0;
    bool exceptionVec_instrPageFault = false;
    bool exceptionVec_instrAccessFault = false;
    bool exceptionVec_instrGuestPageFault = false;
    PreDecodeInfo pd{};
    bool pred_taken = false;
    bool crossPageIPFFix = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;
};

struct FrontendToCtrlIO {
    std::array<Decoupled<CfCtrlBundle>, DefaultConfigParams::DecodeWidth> cfVec{};
    Valid<RedirectBundle> fromFtqRedirect{};
};

// CtrlBlock <-> Backend / MemBlock Micro-Op & Writeback Bundles (Mirrors DynInst & ExuOutput)
enum class FuType : uint8_t {
    ALU = 0, BJU = 1, MUL = 2, DIV = 3, BKU = 4, CSR = 5, FENCE = 6,
    LDU = 7, STA = 8, STD = 9, MOU = 10,
    FALU = 11, FMAC = 12, FDIV = 13, I2F = 14, F2I = 15,
    VALU = 16, VSET = 17, VLD = 18, VST = 19
};

enum class SrcType : uint8_t {
    Imm = 0, Xp = 1, Fp = 2, Vp = 3, V0 = 4, Vl = 5, No = 6
};

struct DynInstUop {
    uint32_t instr = 0;
    uint64_t pc = 0;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;
    RobPtr robIdx{};
    LqPtr lqIdx{};
    SqPtr sqIdx{};
    FuType fuType = FuType::ALU;
    uint16_t fuOpType = 0;
    std::array<SrcType, 3> srcType{SrcType::No, SrcType::No, SrcType::No};
    std::array<uint16_t, 3> psrc{0, 0, 0};
    uint16_t pdest = 0;
    uint16_t old_pdest = 0;
    uint8_t ldest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    bool flushPipe = false;
    bool replayInst = false;
    bool waitForward = false;
    int64_t imm = 0;
    PreDecodeInfo pd{};
    bool pred_taken = false;
    bool fpu_wflags = false;
};

struct ExuInputBundle {
    DynInstUop uop{};
    std::array<uint64_t, 3> src{0, 0, 0};
    std::array<uint64_t, 2> vecSrcHi{0, 0};
};

struct ExuOutputBundle {
    DynInstUop uop{};
    uint64_t data = 0;
    uint64_t dataHi = 0;
    uint8_t fflags = 0;
    Valid<RedirectBundle> redirect{};
    bool exceptionValid = false;
    uint64_t exceptionCause = 0;
    uint64_t exceptionTval = 0;
    bool lqReplay = false;
};

// MMU / TLB / PTW Bundles (Mirrors TLB.scala & PageTableWalker.scala)
struct SfenceBundle {
    bool valid = false;
    bool rs1 = false;
    bool rs2 = false;
    uint64_t addr = 0;
    uint16_t asid = 0;
    bool flushPipe = false;
};

struct TlbReqBundle {
    uint64_t vaddr = 0;
    uint8_t cmd = 0; // 0: load, 1: store, 2: fetch
    uint8_t size = 3;
    RobPtr robIdx{};
};

struct TlbRespBundle {
    uint64_t paddr = 0;
    bool miss = false;
    bool excp_pf = false;
    bool excp_af = false;
    bool pbmt_nc = false;
    bool pbmt_io = false;
};

struct PtwReqBundle {
    uint64_t vpn = 0;
    uint8_t source = 0; // 0: ITLB, 1: LDTLB, 2: STTLB, 3: Prefetch
};

struct PtwRespBundle {
    uint64_t vpn = 0;
    uint64_t ppn = 0;
    uint16_t ptePerm = 0;
    uint8_t level = 0; // 0: 4KB, 1: 2MB, 2: 1GB
    bool pf = false;
    bool af = false;
    uint8_t source = 0;
};

// TileLink Cached Bus Channels (L1 I$/D$/PTW <-> CoupledL2)
struct TileLinkA {
    uint8_t opcode = 0; // Get=4, AcquireBlock=6, AcquirePerm=7, PutFullData=0, PutPartialData=1
    uint8_t param = 0;
    uint8_t size = 6;   // 2^6 = 64B
    uint16_t source = 0;
    uint64_t address = 0;
    uint64_t mask = ~0ULL;
    std::array<uint64_t, 8> data{};
};

struct TileLinkB {
    uint8_t opcode = 6; // Probe
    uint8_t param = 0;
    uint8_t size = 6;
    uint16_t source = 0;
    uint64_t address = 0;
};

struct TileLinkC {
    uint8_t opcode = 0; // ProbeAck=4, ProbeAckData=5, Release=6, ReleaseData=7
    uint8_t param = 0;
    uint8_t size = 6;
    uint16_t source = 0;
    uint64_t address = 0;
    std::array<uint64_t, 8> data{};
};

struct TileLinkD {
    uint8_t opcode = 0; // AccessAck=0, AccessAckData=1, Grant=4, GrantData=5, ReleaseAck=6
    uint8_t param = 0;
    uint8_t size = 6;
    uint16_t source = 0;
    uint16_t sink = 0;
    bool denied = false;
    bool corrupt = false;
    uint8_t beat = 0;
    std::array<uint64_t, 4> data256{}; // 256-bit beat (2 beats per 64B line)
};

struct TileLinkE {
    uint16_t sink = 0; // GrantAck
};

// CHI Issue E.b Channels (CoupledL2 <-> OpenLLC <-> OpenNCB)
struct ChiReqFlit {
    uint8_t opcode = 0;
    uint16_t srcId = 0;
    uint16_t tgtId = 0;
    uint16_t txnId = 0;
    uint64_t addr = 0;
    uint8_t size = 6;
    bool allowRetry = true;
    uint8_t pCrdType = 0;
};

struct ChiRspFlit {
    uint8_t opcode = 0; // CompAck, Comp, RetryAck, PCrdGrant, CompDBIDResp
    uint16_t srcId = 0;
    uint16_t tgtId = 0;
    uint16_t txnId = 0;
    uint16_t dbid = 0;
    uint8_t resp = 0;
    uint8_t pCrdType = 0;
};

struct ChiDatFlit {
    uint8_t opcode = 0; // CompData, CopyBackWrData, NonCopyBackWrData, SnpRespData
    uint16_t srcId = 0;
    uint16_t tgtId = 0;
    uint16_t txnId = 0;
    uint16_t homeNId = 0;
    uint16_t dbid = 0;
    uint8_t resp = 0;
    uint8_t dataId = 0; // 0 or 2 for 256b beats
    std::array<uint64_t, 4> data256{};
};

struct ChiSnpFlit {
    uint8_t opcode = 0;
    uint16_t srcId = 0;
    uint16_t txnId = 0;
    uint64_t addr = 0;
    bool retToSrc = false;
};

// AXI4 Channels (OpenNCB / SimMMIO <-> AXI4RAM / AXI4Flash / CLINT / UART)
struct Axi4AddrFlit {
    uint16_t id = 0;
    uint64_t addr = 0;
    uint8_t len = 0;   // beats - 1
    uint8_t size = 3;  // 2^size bytes
    uint8_t burst = 1; // INCR
};

struct Axi4WriteDataFlit {
    std::array<uint64_t, 4> data{};
    uint32_t strb = 0xFF;
    bool last = true;
};

struct Axi4WriteRespFlit {
    uint16_t id = 0;
    uint8_t resp = 0;
};

struct Axi4ReadDataFlit {
    uint16_t id = 0;
    std::array<uint64_t, 4> data{};
    uint8_t resp = 0;
    bool last = true;
};

// Vector Memory Issue / Writeback / Feedback Bundles (Backend <-> MemBlock, MemBlock.sv:759-842, 1206-1395)
struct VecMemIssueBundle {
    bool valid = false;
    bool ready = true;
    uint64_t fuType = 0;
    uint16_t fuOpType = 0;
    std::array<uint64_t, 4> src_lo{};
    std::array<uint64_t, 4> src_hi{};
    uint8_t vl = 0;
    RobPtr robIdx{};
    uint8_t pdest = 0;
    uint8_t pdestVl = 0;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;

    bool vpu_vill = false;
    bool vpu_vma = false;
    bool vpu_vta = false;
    uint8_t vpu_vsew = 0;
    uint8_t vpu_vlmul = 0;
    bool vpu_vm = false;
    uint8_t vpu_vstart = 0;
    uint8_t vpu_vuopIdx = 0;
    bool vpu_lastUop = false;
    uint64_t vpu_vmask_lo = 0;
    uint64_t vpu_vmask_hi = 0;
    uint8_t vpu_nf = 0;
    uint8_t vpu_veew = 0;
    bool vpu_isMove = false;
    bool vpu_isDependOldVd = false;
    bool vpu_isWritePartVd = false;
    bool vpu_isVleff = false;
    uint16_t vpu_maskVecGen = 0;

    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    uint8_t numLsElem = 0;
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
};

struct VecMemWritebackBundle {
    bool valid = false;
    bool ready = true;
    uint64_t data_lo = 0;
    uint64_t data_hi = 0;
    uint8_t pdest = 0;
    uint8_t pdestVl = 0;
    RobPtr robIdx{};
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint32_t exceptionVec = 0;
    uint8_t trigger = 0xFu;

    bool vls_vpu_vill = false;
    bool vls_vpu_vma = false;
    bool vls_vpu_vta = false;
    uint8_t vls_vpu_vsew = 0;
    uint8_t vls_vpu_vlmul = 0;
    bool vls_vpu_vm = false;
    uint8_t vls_vpu_vstart = 0;
    uint8_t vls_vpu_vuopIdx = 0;
    bool vls_vpu_lastUop = false;
    uint64_t vls_vpu_vmask_lo = 0;
    uint64_t vls_vpu_vmask_hi = 0;
    uint8_t vls_vpu_vl = 0;
    uint8_t vls_vpu_nf = 0;
    uint8_t vls_vpu_veew = 0;
    bool vls_vpu_isMove = false;
    bool vls_vpu_isDependOldVd = false;
    bool vls_vpu_isWritePartVd = false;
    bool vls_vpu_isVleff = false;
    uint16_t vls_vpu_maskVecGen = 0;
    uint8_t vls_oldVdPsrc = 0;
    uint8_t vls_vdIdx = 0;
    uint8_t vls_vdIdxInField = 0;
    bool vls_isIndexed = false;
    bool vls_isMasked = false;
    bool vls_isStrided = false;
    bool vls_isWhole = false;
    bool vls_isVecLoad = false;
    bool vls_isVlm = false;

    bool isMMIO = false;
    bool isNCIO = false;
    bool isPerfCnt = false;
    uint64_t paddr = 0;
    uint64_t vaddr = 0;
};

struct VecMemIqFeedbackBundle {
    bool valid = false;
    bool hit = true;
    RobPtr robIdx{};
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
    uint8_t sourceType = 0;
    bool dataInvalidSqIdx_first_flag = false;
    bool dataInvalidSqIdx_second_flag = false;
    uint8_t dataInvalidSqIdx_value = 0;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_COMMON_BUNDLES_HH__
