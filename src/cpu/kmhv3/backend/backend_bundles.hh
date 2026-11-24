// 1:1 Cycle-Exact Chisel-to-C++ Backend Top-Level & Cross-Region Bundles
// Mirrors rtl/build/rtl/{Backend,Region,Region_1,Region_2,WbDataPath,NewCSR,Fence}.sv
#ifndef __CPU_KMHV3_BACKEND_BACKEND_BUNDLES_HH__
#define __CPU_KMHV3_BACKEND_BACKEND_BUNDLES_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

// ============================================================================
// 1. 1:1 ImmExtractor & PC Offset Helpers (ImmExtractor.sv & Bundles.scala:1177)
// ============================================================================
namespace BackendImmExtractor {
    static constexpr uint8_t SEL_X          = 0x0;
    static constexpr uint8_t SEL_IMM_SB     = 0x1;
    static constexpr uint8_t SEL_IMM_U      = 0x2;
    static constexpr uint8_t SEL_IMM_UJ     = 0x3;
    static constexpr uint8_t SEL_IMM_I      = 0x4;
    static constexpr uint8_t SEL_IMM_Z      = 0x5;
    static constexpr uint8_t SEL_INVALID    = 0x6;
    static constexpr uint8_t SEL_IMM_X      = 0x7;
    static constexpr uint8_t SEL_IMM_B6     = 0x8;
    static constexpr uint8_t SEL_IMM_OPIVIS = 0x9;
    static constexpr uint8_t SEL_IMM_OPIVIU = 0xA;
    static constexpr uint8_t SEL_IMM_LUI32  = 0xB;
    static constexpr uint8_t SEL_IMM_VSETVLI  = 0xC;
    static constexpr uint8_t SEL_IMM_VSETIVLI = 0xD;
    static constexpr uint8_t SEL_IMM_S      = 0xE;
    static constexpr uint8_t SEL_IMM_VRORVI = 0xF;

    inline uint64_t extract64(uint32_t rawImm, uint8_t selImm) noexcept {
        switch (selImm & 0xFu) {
        case SEL_IMM_SB: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0xFFFu) << 20) >> 19);
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_U: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0xFFFFFu) << 12));
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_UJ: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0xFFFFFu) << 12) >> 11);
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_I:
        case SEL_IMM_S: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0xFFFu) << 20) >> 20);
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_Z:
            return static_cast<uint64_t>(rawImm & 0x1FFFFFu);
        case SEL_IMM_B6:
        case SEL_IMM_VRORVI:
            return static_cast<uint64_t>(rawImm & 0x3Fu);
        case SEL_IMM_OPIVIS: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0x1Fu) << 27) >> 27);
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_OPIVIU:
            return static_cast<uint64_t>(rawImm & 0x1Fu);
        case SEL_IMM_LUI32: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>(rawImm));
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_VSETVLI: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0x7FFu) << 21) >> 21);
            return static_cast<uint64_t>(v);
        }
        case SEL_IMM_VSETIVLI: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>((rawImm & 0x7FFFu) << 17) >> 17);
            return static_cast<uint64_t>(v);
        }
        case SEL_X:
        default: {
            int64_t v = static_cast<int64_t>(static_cast<int32_t>(rawImm));
            return static_cast<uint64_t>(v);
        }
        }
    }

    // Bundles.scala:1177: ftqOffset points to the last 2B parcel of the instruction
    inline int64_t getPcOffset(uint8_t ftqOffset, bool isRVC) noexcept {
        int64_t byteOff = static_cast<int64_t>(ftqOffset & 0x1Fu) << 1;
        int64_t rvcSub  = isRVC ? 0 : 2;
        return byteOff - rvcSub;
    }

    inline uint8_t getNextPcOffset(uint8_t ftqOffset) noexcept {
        return static_cast<uint8_t>(((ftqOffset & 0x1Fu) << 1) + 2u);
    }

    inline uint64_t signExt50To64(uint64_t vaddr50) noexcept {
        int64_t s = static_cast<int64_t>(vaddr50 << 14) >> 14;
        return static_cast<uint64_t>(s);
    }
} // namespace BackendImmExtractor

// ============================================================================
// 2. 1:1 Redirect, BJU Resolve, Dispatch Uop, & Writeback Bundles
// ============================================================================
struct BackendRedirect {
    RobPtr robIdx{};
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    RedirectLevel level = RedirectLevel::FlushAfter;
    bool interrupt = false;
    bool isMisPred = false;
    bool taken = false;
    bool canTrain = false;
    bool isRVC = false;
    uint8_t branchType = 0; // 0: None, 1: Conditional, 2: Direct, 3: Indirect
    uint8_t rasAction = 0;  // bit1: push, bit0: pop
    uint64_t pc = 0;        // 50-bit fetch block / instr PC
    uint64_t target = 0;    // 50-bit / 64-bit target
    uint64_t fullTarget = 0;// 64-bit full target
    bool backendIAF = false;
    bool backendIPF = false;
    bool backendIGPF = false;
    bool satpFlush = false;
    FtqPtr stFtqIdx{};
    uint8_t stFtqOffset = 0;
    bool stIsRVC = false;
    bool debugIsCtrl = false;
    bool debugIsMemVio = false;

    [[nodiscard]] RedirectBundle toRedirectBundle() const noexcept {
        RedirectBundle r{};
        r.robIdx = robIdx;
        r.ftqIdx = ftqIdx;
        r.ftqOffset = ftqOffset;
        r.level = level;
        r.interrupt = interrupt;
        r.cfiUpdate.pc = pc;
        r.cfiUpdate.target = fullTarget ? fullTarget : target;
        r.cfiUpdate.pd_isRVC = isRVC;
        r.cfiUpdate.pd_brType = branchType;
        r.cfiUpdate.pd_isCall = ((rasAction >> 1) & 1u) != 0;
        r.cfiUpdate.pd_isRet  = (rasAction & 1u) != 0;
        r.cfiUpdate.taken     = taken;
        r.cfiUpdate.isMisPred = isMisPred;
        r.stFtqIdx = stFtqIdx;
        r.stFtqOffset = stFtqOffset;
        return r;
    }

    static BackendRedirect fromRedirectBundle(const RedirectBundle& r) noexcept {
        BackendRedirect b{};
        b.robIdx = r.robIdx;
        b.ftqIdx = r.ftqIdx;
        b.ftqOffset = r.ftqOffset;
        b.level = r.level;
        b.interrupt = r.interrupt;
        b.pc = r.cfiUpdate.pc;
        b.target = r.cfiUpdate.target;
        b.fullTarget = r.cfiUpdate.target;
        b.isRVC = r.cfiUpdate.pd_isRVC;
        b.branchType = r.cfiUpdate.pd_brType;
        b.rasAction = static_cast<uint8_t>(((r.cfiUpdate.pd_isCall ? 1u : 0u) << 1) |
                                           (r.cfiUpdate.pd_isRet ? 1u : 0u));
        b.taken = r.cfiUpdate.taken;
        b.isMisPred = r.cfiUpdate.isMisPred;
        b.stFtqIdx = r.stFtqIdx;
        b.stFtqOffset = r.stFtqOffset;
        return b;
    }
};

inline bool robNeedFlush(const RobPtr& ptr, const BackendRedirect& r) noexcept {
    bool flushItself = (r.level == RedirectLevel::Flush) && (ptr == r.robIdx);
    return flushItself || (ptr > r.robIdx);
}

struct BackendBJUResolve {
    bool valid = false;
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    uint64_t pc = 0;         // 50-bit PrunedAddr (vaddr >> 1) matching PcInit()
    uint64_t target = 0;     // 50-bit PrunedAddr (target >> 1) matching PcInit()
    uint64_t fullPc = 0;     // 64-bit unshifted PC
    uint64_t fullTarget = 0; // 64-bit unshifted target
    bool taken = false;
    bool mispredict = false;
    uint8_t branchType = 0;  // 1=Cond, 2=Direct, 3=Indirect
    uint8_t rasAction = 0;   // 2b
    bool isRVC = false;
};

// 1:1 Dispatch -> IssueBlock uop bundle (matches CtrlBlock::DispatchOutUop 1:1)
struct BackendDispatchUop {
    bool isRVC = false;
    bool fixedTaken = false;
    bool predTaken = false;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;

    std::array<uint8_t, 5> srcType{0, 0, 0, 0, 0}; // 0=Imm/No, 1=Xp, 2=Fp, 4=Vp, 8=V0
    uint64_t fuType = 0;   // 36-bit FuTypeOH
    uint16_t fuOpType = 0; // 9-bit
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t selImm = 0;    // 4-bit
    uint32_t imm = 0;      // 32-bit packed imm
    bool flushPipe = false;

    bool fpu_wflags = false;
    uint8_t fpu_fmt = 0;
    uint8_t fpu_rm = 0;
    bool vpu_vill = false;
    bool vpu_vma = false;
    bool vpu_vta = false;
    uint8_t vpu_vsew = 0;
    uint8_t vpu_vlmul = 0;
    bool vpu_specVill = false;
    bool vpu_specVma = false;
    bool vpu_specVta = false;
    uint8_t vpu_specVsew = 0;
    uint8_t vpu_specVlmul = 0;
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
    uint8_t uopIdx = 0;
    bool lastUop = true;

    std::array<uint8_t, 5> psrc{0, 0, 0, 0, 0};
    uint8_t psrcVl = 0;
    uint8_t pdest = 0;
    uint8_t pdestVl = 0;
    RobPtr robIdx{};
    uint8_t numLsElem = 1;
    uint8_t rasAction = 0;

    bool storeSetHit = false;
    RobPtr waitForRobIdx{};
    bool loadWaitBit = false;
    bool loadWaitStrict = false;
    uint8_t ssid = 0;

    std::array<bool, 5> srcState{true, true, true, true, true};
    bool srcStateVl = true;
    std::array<std::array<uint8_t, 3>, 5> srcLoadDependency{};
    std::array<bool, 2> useRegCache{false, false};
    std::array<uint8_t, 2> regCacheIdx{0, 0};

    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;

    bool singleStep = false;
    bool isDropAmocasSta = false;
    uint64_t debug_pc = 0;
    uint32_t debug_instr = 0;
};

struct BackendWakeupToDispatch {
    bool valid = false;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t pdest = 0;
    uint8_t rcDest = 0;
    bool is0Lat = false;
    std::array<uint8_t, 3> loadDependency{0, 0, 0};
};

// 1:1 24-Channel WbDataPath -> CtrlBlock Writeback Port
struct BackendWriteBackRobPort {
    bool valid = false;
    RobPtr robIdx{};
    uint64_t data = 0;
    uint64_t dataHi = 0;
    uint8_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool vecWen = false;
    bool v0Wen = false;
    bool vlWen = false;
    uint8_t fflags = 0;
    bool wflags = false;
    bool vxsat = false;
    bool flushPipe = false;
    bool replay = false;
    bool satpFlush = false;
    uint8_t trigger = 0xFu;
    uint32_t exceptionVec = 0;
    Valid<BackendRedirect> redirect{};
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
    bool isRVC = false;
    bool isPerfCnt = false;
    bool isMMIO = false;
    bool isNCIO = false;
    uint8_t pdestVl = 0;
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

    bool debug_isMMIO = false;
    bool debug_isNCIO = false;
    uint64_t debug_paddr = 0;
    uint64_t debug_vaddr = 0;
};

// 1:1 Backend <-> MemBlock Issue / Writeback / Feedback / LRQ Wakeup Bundles
struct BackendMemIssuePort {
    bool valid = false;
    bool ready = true;
    uint64_t fuType = 0;
    uint16_t fuOpType = 0;
    std::array<uint64_t, 2> src{0, 0};
    uint64_t imm = 0;
    RobPtr robIdx{};
    uint8_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    FtqPtr ftqIdx{};
    uint8_t ftqOffset = 0;
    uint64_t pc = 0;
    bool isFirstIssue = false;
    bool isRVC = false;
    bool flushPipe = false;
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
    bool storeSetHit = false;
    RobPtr waitForRobIdx{};
    bool loadWaitBit = false;
    bool loadWaitStrict = false;
    uint8_t ssid = 0;
};

struct BackendMemWritebackPort {
    bool valid = false;
    RobPtr robIdx{};
    uint8_t pdest = 0;
    bool rfWen = false;
    bool fpWen = false;
    bool isFromLoadUnit = true;
    uint64_t data = 0;
    uint64_t fpData = 0;
    uint32_t exceptionVec = 0;
    uint8_t trigger = 0xFu;
    bool flushPipe = false;
    bool replay = false;
    LqPtr lqIdx{};
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
    bool isMMIO = false;
    bool isNCIO = false;
    uint64_t paddr = 0;
    uint64_t vaddr = 0;
};

struct BackendMemRSFeedback {
    bool feedbackSlow_valid = false;
    bool feedbackSlow_hit = false;
    bool feedbackSlow_flushState = false;
    LqPtr feedbackSlow_lqIdx{};
    bool feedbackSlow_sqIdx_first_flag = false;
    bool feedbackSlow_sqIdx_second_flag = false;
    uint8_t feedbackSlow_sqIdx_value = 0;

    bool feedbackFast_valid = false;
    bool feedbackFast_hit = false;
};

struct BackendLRQWakeup {
    bool valid = false;
    bool sqIdx_first_flag = false;
    bool sqIdx_second_flag = false;
    uint8_t sqIdx_value = 0;
};

struct BackendLRQWakeupCancel {
    bool og0Cancel = false;
    bool og1Cancel = false;
};

// ============================================================================
// 3. 1:1 NewPipelineConnectPipe (NewPipelineConnectPipe.sv) & RealWBArbiter2
// ============================================================================
template <typename T>
class NewPipelineConnect {
private:
    Reg<bool> valid_reg{false};
    RegEnable<T> data_reg{};

public:
    void reset() {
        valid_reg.reset();
        data_reg.en = false;
    }

    void evalComb(bool inValid, const T& inBits, bool outReady, bool rightOutFire, bool isFlush) {
        bool leftFire = inValid && outReady;
        bool curValid = valid_reg.read();
        bool nextValid = !isFlush && (leftFire || (!rightOutFire && curValid));
        valid_reg.write(nextValid);
        data_reg.update(inBits, leftFire);
    }

    void posedge(bool rst) {
        if (rst) {
            valid_reg.reset();
        } else {
            valid_reg.posedge();
        }
        data_reg.posedge();
    }

    [[nodiscard]] bool valid() const noexcept { return valid_reg.read(); }
    [[nodiscard]] const T& bits() const noexcept { return data_reg.read(); }
};

struct RealWBArbiter2 {
    struct Entry {
        bool valid = false;
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        bool vlWen = false;
        uint8_t pdest = 0;
        uint64_t data = 0;
        uint64_t dataHi = 0;
    };

    static Entry arbitrate(const Entry& in0, const Entry& in1, bool& in0_ready, bool& in1_ready) noexcept {
        in0_ready = true;
        in1_ready = !in0.valid || !in1.valid;
        if (in0.valid) return in0;
        if (in1.valid) return in1;
        return Entry{};
    }
};

// ============================================================================
// 4. 1:1 CSR / Fence / TLB / CustomCSRCtrl / Difftest CSR Bundles
// ============================================================================
struct BackendSfenceBundle {
    bool valid = false;
    bool rs1 = false;
    bool rs2 = false;
    uint64_t addr = 0;
    uint16_t id = 0;
    bool hv = false;
    bool hg = false;
};

struct BackendTlbCsrBundle {
    bool satp_changed = false;
    uint8_t satp_mode = 0;
    uint16_t satp_asid = 0;
    uint64_t satp_ppn = 0;

    bool vsatp_changed = false;
    uint8_t vsatp_mode = 0;
    uint16_t vsatp_asid = 0;
    uint64_t vsatp_ppn = 0;

    bool hgatp_changed = false;
    uint8_t hgatp_mode = 0;
    uint16_t hgatp_vmid = 0;
    uint64_t hgatp_ppn = 0;

    bool priv_mxr = false;
    bool priv_sum = false;
    bool priv_vmxr = false;
    bool priv_vsum = false;
    bool priv_spvp = false;
    bool priv_virt = false;
    bool priv_virt_changed = false;
    uint8_t priv_imode = 3;
    uint8_t priv_dmode = 3;
    bool priv_debug = false;
    bool mPBMTE = false;
    bool hPBMTE = false;
    uint8_t pmm_mseccfg = 0;
    uint8_t pmm_menvcfg = 0;
    uint8_t pmm_henvcfg = 0;
    uint8_t pmm_hstatus = 0;
    uint8_t pmm_senvcfg = 0;
};

struct BackendCustomCSRCtrl {
    // 0x5c0 sbpctl (reset = 0x7F: all 7 BPU predictors enabled)
    bool ubtb_enable = true;
    bool abtb_enable = true;
    bool mbtb_enable = true;
    bool tage_enable = true;
    bool sc_enable = true;
    bool ittage_enable = true;
    bool ras_enable = true;

    // 0x5c1 spfctl (exact SpfctlModule.sv reset defaults)
    bool l1I_pf_enable = true;
    bool l2_pf_enable = true;
    bool l1D_pf_enable = true;
    bool l1D_pf_train_on_hit = false;
    bool l1D_pf_enable_agt = true;
    bool l1D_pf_enable_pht = true;
    uint8_t l1D_pf_active_threshold = 12; // 0xC
    uint8_t l1D_pf_active_stride = 30;    // 0x1E
    bool l1D_pf_enable_stride = true;
    bool l2_pf_store_only = false;
    bool l2_pf_recv_enable = true;
    bool l2_pf_pbop_enable = true;
    bool l2_pf_vbop_enable = true;
    bool l2_pf_tp_enable = true;
    uint16_t l2_pf_delay_latency = 0;     // 0x0
    bool l1D_pf_berti_enable = true;
    bool l1D_pf_stream_enable = true;
    bool l2_pf_cdp_enable = true;

    // 0x5c2 slvpredctl (exact SlvpredctlModule.sv reset defaults)
    bool lvpred_disable = false;
    bool no_spec_load = false;
    bool storeset_wait_store = false;
    bool storeset_no_fast_wakeup = false;
    uint8_t lvpred_timeout = 3;           // 0x3

    // 0x5c3 smblockctl (exact SmblockctlModule.sv reset defaults)
    uint8_t sbuffer_threshold = 7;        // 0x7
    bool ldld_vio_check_enable = true;
    bool soft_prefetch_enable = true;
    bool cache_error_enable = true;
    bool uncache_write_outstanding_enable = false;
    bool hd_misalign_st_enable = true;
    bool hd_misalign_ld_enable = true;
    uint32_t sbuffer_timeout = 0x100000u; // 0x100000

    // 0x5c4 srnctl (exact SrnctlModule.sv reset defaults)
    bool fusion_enable = true;
    bool wfi_enable = true;

    // Status / PMP / trigger distribute pulse
    bool distribute_csr_w_valid = false;
    uint16_t distribute_csr_w_addr = 0;
    uint64_t distribute_csr_w_data = 0;

    bool singlestep = false;
    bool frontend_trigger_tUpdate_valid = false;
    bool mem_trigger_tUpdate_valid = false;
    bool fsIsOff = false;
    bool vsIsOff = false;
    bool icache_parity_enable = false;
};

struct BackendCsrToDecodeOut {
    bool illegalInst_sfenceVMA = false;
    bool illegalInst_sfencePart = false;
    bool illegalInst_hfenceGVMA = false;
    bool illegalInst_hfenceVVMA = false;
    bool illegalInst_hlsv = false;
    bool illegalInst_fsIsOff = false;
    bool illegalInst_vsIsOff = false;
    bool illegalInst_wfi = false;
    bool illegalInst_wrs_nto = false;
    bool illegalInst_frm = false;
    bool illegalInst_cboZ = false;
    bool illegalInst_cboCF = false;
    bool illegalInst_cboI = false;
    bool virtualInst_sfenceVMA = false;
    bool virtualInst_sfencePart = false;
    bool virtualInst_hfence = false;
    bool virtualInst_hlsv = false;
    bool virtualInst_wfi = false;
    bool virtualInst_wrs_nto = false;
    bool virtualInst_cboZ = false;
    bool virtualInst_cboCF = false;
    bool virtualInst_cboI = false;
    bool special_cboI2F = false;
};

struct BackendRobExceptionIn {
    bool valid = false;
    uint64_t pc = 0;
    uint32_t instr = 0;
    uint32_t commitType = 0;
    uint32_t exceptionVec = 0;
    bool isPcBkpt = false;
    bool isFetchMalAddr = false;
    uint64_t gpaddr = 0;
    bool singleStep = false;
    bool crossPageIPFFix = false;
    bool isInterrupt = false;
    bool isHls = false;
    uint8_t trigger = 0xFu;
    bool isForVSnonLeafPTE = false;
    bool satpFlushFirstFetchFault = false;
    bool vls = false;
};

struct BackendRobCommitCsrIn {
    Valid<uint8_t> fflags{};
    bool dirty_fs = false;
    Valid<bool> vxsat{};
    bool dirty_vs = false;
    Valid<uint64_t> vstart{};
    Valid<uint64_t> vtype{};
    bool hasVsetvl = false;
    uint8_t vl = 0;
    uint8_t retiredInstr = 0;
    RobPtr robDeqPtr{};
};

struct BackendExternalInterruptIn {
    bool meip = false;
    bool mtip = false;
    bool msip = false;
    bool seip = false;
    bool debug = false;
    bool nmi_31 = false;
    bool nmi_43 = false;
};

struct BackendDifftestCSRState {
    uint64_t privilegeMode = 3;
    uint64_t mstatus = 0;
    uint64_t sstatus = 0;
    uint64_t mepc = 0;
    uint64_t sepc = 0;
    uint64_t mtval = 0;
    uint64_t stval = 0;
    uint64_t mtvec = 0;
    uint64_t stvec = 0;
    uint64_t mcause = 0;
    uint64_t scause = 0;
    uint64_t satp = 0;
    uint64_t mip = 0;
    uint64_t mie = 0;
    uint64_t mscratch = 0;
    uint64_t sscratch = 0;
    uint64_t mideleg = 0;
    uint64_t medeleg = 0;
    uint64_t fcsr = 0;
    uint64_t vstart = 0;
    uint64_t vxsat = 0;
    uint64_t vxrm = 0;
    uint64_t vcsr = 0;
    uint64_t vl = 0;
    uint64_t vtype = 0;
    uint64_t vlenb = 16;
    uint64_t mcycle = 0;
    uint64_t minstret = 0;
    uint64_t mnstatus = 0;
    uint64_t mnepc = 0;
    uint64_t mncause = 0;
    uint64_t mnscratch = 0;
    std::array<uint64_t, 4> pmpcfg{};
    std::array<uint64_t, 16> pmpaddr{};
    uint64_t htval = 0;
    uint64_t vstval = 0;
    bool archEventValid = false;
    bool archIsInterrupt = false;
    uint64_t archCauseNo = 0;
    bool archIrToHS = false;
    bool archIrToVS = false;
    bool platformIRPMeip = false;
    bool platformIRPMtip = false;
    bool platformIRPMsip = false;
    bool platformIRPSeip = false;
    bool platformIRPStip = false;
    bool platformIRPVseip = false;
    bool platformIRPVstip = false;
    bool localCounterOverflowInterruptReq = false;
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    namespace BackendImmExtractor = gem5::kmhv3::BackendImmExtractor;
    using gem5::kmhv3::BackendRedirect;
    using gem5::kmhv3::BackendBJUResolve;
    using gem5::kmhv3::BackendDispatchUop;
    using gem5::kmhv3::BackendWakeupToDispatch;
    using gem5::kmhv3::BackendWriteBackRobPort;
    using gem5::kmhv3::BackendMemIssuePort;
    using gem5::kmhv3::BackendMemWritebackPort;
    using gem5::kmhv3::BackendMemRSFeedback;
    using gem5::kmhv3::BackendLRQWakeup;
    using gem5::kmhv3::BackendLRQWakeupCancel;
    using gem5::kmhv3::NewPipelineConnect;
    using gem5::kmhv3::RealWBArbiter2;
    using gem5::kmhv3::BackendSfenceBundle;
    using gem5::kmhv3::BackendTlbCsrBundle;
    using gem5::kmhv3::BackendCustomCSRCtrl;
    using gem5::kmhv3::BackendCsrToDecodeOut;
    using gem5::kmhv3::BackendRobExceptionIn;
    using gem5::kmhv3::BackendRobCommitCsrIn;
    using gem5::kmhv3::BackendExternalInterruptIn;
    using gem5::kmhv3::BackendDifftestCSRState;
} // namespace kmhv3

#endif // __CPU_KMHV3_BACKEND_BACKEND_BUNDLES_HH__
