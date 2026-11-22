#ifndef __CPU_KMHV3_FRONTEND_IFU_HH__
#define __CPU_KMHV3_FRONTEND_IFU_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/frontend/icache.hh"
#include "cpu/kmhv3/frontend/rvc_expander.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct TriggerReg {
    uint8_t matchType = 0;
    bool select = false;
    uint8_t action = 0;
    bool chain = false;
    uint64_t tdata2 = 0;
};

/**
 * IFU + InstrUncache (1:1 RTL-accurate for KMHv3 DefaultConfig):
 *   - InstrUncache (Invalid / RefillReq / RefillResp / SendResp + cross-8B resend + cross-page needResend)
 *   - IFU S0: InstrBoundary + compact input latch
 *   - IFU S1: Compact + 4-bank alignment + cross-block half-RVI stitch + foldpc
 *   - IFU S2: 36x RvcExpander + PreDecode + PredChecker S1 + FrontendTrigger + IfuUncacheUnit + toIBuffer
 *   - IFU WB: PredChecker S2 + checkFlushWb / uncacheFlushWb -> FTQ
 *   - IfuPerfAnalysis: 3-stage topdownStages
 */
class IFU {
public:
    static constexpr size_t FetchBlockSize = 64;
    static constexpr size_t FetchPorts = 2;
    static constexpr uint64_t DefaultResetVector = 0x10000000ULL;

    // Legacy struct preserved for standalone tests
    struct FetchPacket {
        uint64_t pc = 0;
        std::array<uint8_t, FetchBlockSize> data{};
        uint32_t mask = 0;
        bool valid = false;
    };

    struct FetchBlockInfo {
        bool valid = false;
        FtqPtr ftqIdx{};
        uint64_t startVAddr = 0; // GuardedPc (51-bit)
        bool takenCfiOffsetValid = false;
        uint8_t takenCfiOffsetBits = 0;
        uint32_t range = 0;
        uint8_t size = 0;
        uint64_t pcUpperBitsPlus1 = 0;
    };

    struct RawInstr {
        bool valid = false;
        uint32_t data = 0;
        bool isRvc = false;
        bool isPredTaken = false;
        bool invalidTaken = false;
        bool blockSel = false;
        uint8_t startOffset = 0;
        uint8_t endOffset = 0;
        bool isPrevEndHalfRvi = false;
        bool isCrossBlockInstr = false;
    };

    struct MetaSlot {
        ExceptionType exception{};
        bool pmpMmio = false;
        bool isBackendException = false;
        bool hasSatpFlush = false;
        bool isForVSnonLeafPTE = false;
        uint8_t itlbPbmt = 0;
        uint64_t pAddr = 0;
        uint64_t gpAddr = 0;

        [[nodiscard]] bool isUncache() const noexcept {
            return pmpMmio || (itlbPbmt == 1u || itlbPbmt == 2u);
        }
    };

private:
    // Legacy state
    Reg<uint64_t> current_pc;
    Reg<bool> in_reset;
    bool redirect_valid = false;
    uint64_t redirect_target = 0;
    FetchPacket fetch_stage1{};
    FetchPacket fetch_stage2{};
    bool req_ready = true;

    // -------------------------------------------------------------------------
    // 1. InstrUncache state (1 entry)
    // -------------------------------------------------------------------------
    static constexpr uint8_t UC_Invalid    = 0;
    static constexpr uint8_t UC_RefillReq  = 1;
    static constexpr uint8_t UC_RefillResp = 2;
    static constexpr uint8_t UC_SendResp   = 3;

    uint8_t uc_state_q = UC_Invalid, uc_state_d = UC_Invalid;
    bool uc_needFlush_q = false, uc_needFlush_d = false;
    uint64_t uc_req_addr_q = 0, uc_req_addr_d = 0;
    bool uc_req_mm_q = false, uc_req_mm_d = false;
    bool uc_req_nc_q = false, uc_req_nc_d = false;
    bool uc_resending_q = false, uc_resending_d = false;
    std::array<uint16_t, 2> uc_respData_q{0, 0}, uc_respData_d{0, 0};
    bool uc_respCorrupt_q = false, uc_respCorrupt_d = false;
    bool uc_respDenied_q = false, uc_respDenied_d = false;

    // -------------------------------------------------------------------------
    // 2. IfuUncacheUnit state
    // -------------------------------------------------------------------------
    static constexpr uint8_t UU_Idle           = 0;
    static constexpr uint8_t UU_WaitLastCommit = 1;
    static constexpr uint8_t UU_SendReq        = 2;
    static constexpr uint8_t UU_WaitResp       = 3;

    uint8_t uu_state_q = UU_Idle, uu_state_d = UU_Idle;
    uint32_t uu_data_q = 0, uu_data_d = 0;
    ExceptionType uu_excp_q{}, uu_excp_d{};
    bool uu_needResend_q = false, uu_needResend_d = false;
    bool uu_finish_q = false, uu_finish_d = false;
    uint64_t uu_paddr_q = 0, uu_paddr_d = 0;
    bool uu_isMmio_q = false, uu_isMmio_d = false;
    uint8_t uu_pbmt_q = 0, uu_pbmt_d = 0;

    // -------------------------------------------------------------------------
    // 3. FrontendTrigger state (4 triggers)
    // -------------------------------------------------------------------------
    std::array<TriggerReg, 4> trig_q{}, trig_d{};

    // -------------------------------------------------------------------------
    // 4. IFU S0 -> S1 registers
    // -------------------------------------------------------------------------
    bool s0_prevHalfRvi_q = false, s0_prevHalfRvi_d = false;

    bool s1_valid_q = false, s1_valid_d = false;
    std::array<FetchBlockInfo, 2> s1_fb_q{}, s1_fb_d{};
    uint8_t s1_totalEndPos_q = 0, s1_totalEndPos_d = 0;
    uint32_t s1_instrEndMask_q = 0, s1_instrEndMask_d = 0;
    std::array<RawInstr, 32> s1_compactIn_q{}, s1_compactIn_d{};
    uint8_t s1_specInstrCnt_q = 0, s1_specInstrCnt_d = 0;
    uint32_t s1_firstRange_q = 0, s1_firstRange_d = 0;
    uint32_t s1_totalRawValid_q = 0, s1_totalRawValid_d = 0;
    bool s1_firstEndHalf_q = false, s1_firstEndHalf_d = false;
    bool s1_totalEndHalf_q = false, s1_totalEndHalf_d = false;

    IBufPtr s1_prevEnqPtr_q{}, s1_prevEnqPtr_d{};
    bool s1_prevHalfRvi_q = false, s1_prevHalfRvi_d = false;
    uint16_t s1_prevHalfData_q = 0, s1_prevHalfData_d = 0;
    uint64_t s1_prevHalfPc_q = 0, s1_prevHalfPc_d = 0;

    std::array<uint16_t, 32> s1_instrData_q{}, s1_instrData_d{};
    std::array<MetaSlot, 2> s1_metaIn_q{}, s1_metaIn_d{};
    ICachePerfInfo s1_perf_q{}, s1_perf_d{};

    // -------------------------------------------------------------------------
    // 5. IFU S1 -> S2 registers
    // -------------------------------------------------------------------------
    bool s2_valid_q = false, s2_valid_d = false;
    bool s2_firstValid_q = false, s2_firstValid_d = false;
    bool s2_secondValid_q = false, s2_secondValid_d = false;
    std::array<FetchBlockInfo, 2> s2_fb_q{}, s2_fb_d{};
    IBufPtr s2_prevEnqPtr_q{}, s2_prevEnqPtr_d{};
    bool s2_prevHalfRvi_q = false, s2_prevHalfRvi_d = false;
    uint64_t s2_prevHalfPc_q = 0, s2_prevHalfPc_d = 0;
    uint16_t s2_prevHalfData_q = 0, s2_prevHalfData_d = 0;

    bool s2_firstEndHalf_q = false, s2_firstEndHalf_d = false;
    uint64_t s2_firstEndHalfPc_q = 0, s2_firstEndHalfPc_d = 0;
    uint16_t s2_firstEndHalfData_q = 0, s2_firstEndHalfData_d = 0;
    bool s2_totalEndHalf_q = false, s2_totalEndHalf_d = false;
    uint64_t s2_totalEndHalfPc_q = 0, s2_totalEndHalfPc_d = 0;
    uint16_t s2_totalEndHalfData_q = 0, s2_totalEndHalfData_d = 0;

    uint8_t s2_instrCount_q = 0, s2_instrCount_d = 0;
    uint64_t s2_alignedValid_q = 0, s2_alignedValid_d = 0;
    std::array<MetaSlot, 2> s2_meta_q{}, s2_meta_d{};
    std::array<RawInstr, 36> s2_alignedInstr_q{}, s2_alignedInstr_d{};
    std::array<uint64_t, 36> s2_alignedPc_q{}, s2_alignedPc_d{};
    std::array<uint16_t, 36> s2_alignedFoldPc_q{}, s2_alignedFoldPc_d{};
    bool s2_reqIsUncache_q = false, s2_reqIsUncache_d = false;
    bool s2_useUncacheFetch_q = false, s2_useUncacheFetch_d = false;
    ICachePerfInfo s2_perf_q{}, s2_perf_d{};

    bool uncacheBusy_q = false, uncacheBusy_d = false;
    uint64_t uncachePc_q = 0, uncachePc_d = 0;
    bool isFirstInstr_q = true, isFirstInstr_d = true;

    // -------------------------------------------------------------------------
    // 6. IFU S2 -> WB & PredChecker S2 registers
    // -------------------------------------------------------------------------
    bool s1_fire_no_flush_next_q = false, s1_fire_no_flush_next_d = false;
    bool wb_valid_q = false, wb_valid_d = false;
    bool wb_firstValid_q = false, wb_firstValid_d = false;
    bool wb_secondValid_q = false, wb_secondValid_d = false;
    std::array<FetchBlockInfo, 2> wb_fb_q{}, wb_fb_d{};
    IBufPtr wb_prevEnqPtr_q{}, wb_prevEnqPtr_d{};
    uint8_t wb_instrCount_q = 0, wb_instrCount_d = 0;
    bool wb_firstEndHalf_q = false, wb_firstEndHalf_d = false;
    uint64_t wb_firstEndHalfPc_q = 0, wb_firstEndHalfPc_d = 0;
    uint16_t wb_firstEndHalfData_q = 0, wb_firstEndHalfData_d = 0;
    bool wb_totalEndHalf_q = false, wb_totalEndHalf_d = false;
    uint64_t wb_totalEndHalfPc_q = 0, wb_totalEndHalfPc_d = 0;
    uint16_t wb_totalEndHalfData_q = 0, wb_totalEndHalfData_d = 0;

    bool pc_wbValid_q = false, pc_wbValid_d = false;
    bool pc_misValid_q = false, pc_misValid_d = false;
    uint8_t pc_misIdx_q = 0, pc_misIdx_d = 0;
    bool pc_isRvc_q = false, pc_isRvc_d = false;
    BranchAttribute pc_attr_q{}, pc_attr_d{};
    bool pc_invalidTaken_q = false, pc_invalidTaken_d = false;
    bool pc_selectBlock_q = false, pc_selectBlock_d = false;
    uint64_t pc_jumpTarget_q = 0, pc_jumpTarget_d = 0;
    uint64_t pc_seqTarget_q = 0, pc_seqTarget_d = 0;
    bool pc_fixedIsJump_q = false, pc_fixedIsJump_d = false;
    uint8_t pc_endOffset_q = 0, pc_endOffset_d = 0;
    uint64_t pc_finalPc_q = 0, pc_finalPc_d = 0;
    bool pc_fixedTaken_q = false, pc_fixedTaken_d = false;

    // -------------------------------------------------------------------------
    // 7. IfuPerfAnalysis 3-stage topdownStages
    // -------------------------------------------------------------------------
    std::array<FrontendTopDownBundle, 3> td_stages_q{}, td_stages_d{};

    // Cached current-cycle outputs
    bool cur_wb_redirect_valid = false;
    FrontendRedirect cur_wb_redirect_bits{};
    bool cur_from_icache_ready = false;
    bool cur_to_ibuf_valid = false;
    FetchToIBufferBundle cur_to_ibuf_bits{};
    bool cur_uc_wfi_safe = true;

public:
    explicit IFU(uint64_t reset_vec = DefaultResetVector);
    ~IFU() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Early combinational helper: compute toFtq.wbRedirect BEFORE BPU/ICache evaluate!
    // Depends ONLY on WB/S2 registers, backend_redirect_valid, ibuf_ready, and InstrUncache SendResp!
    void evalEarlyWbRedirect(bool backend_redirect_valid,
                             bool ibuf_ready,
                             bool csr_fs_is_off);

    // Full combinational evaluation after FTQ & ICache Phase 1 have produced fromICache.req
    void evalFull(FrontendPortIO& io,
                  const ICacheToIfuOut& from_icache,
                  bool backend_redirect_valid,
                  const BpuFlushInfo& bpu_flush,
                  const FrontendTopDownBundle& ftq_topdown,
                  const BackendRedirectTopdown& backend_topdown,
                  bool ibuf_ready,
                  bool ibuf_empty,
                  bool csr_fs_is_off,
                  bool trig_upd_valid,
                  uint8_t trig_upd_addr,
                  uint8_t trig_upd_matchType,
                  bool trig_upd_select,
                  uint8_t trig_upd_action,
                  bool trig_upd_chain,
                  uint64_t trig_upd_tdata2,
                  const std::array<bool, 4>& trig_enable_vec,
                  bool trig_debug_mode,
                  bool trig_can_raise_bp,
                  bool wfi_req);

    [[nodiscard]] bool getWbRedirectValid() const noexcept { return cur_wb_redirect_valid; }
    [[nodiscard]] const FrontendRedirect& getWbRedirectBits() const noexcept { return cur_wb_redirect_bits; }
    [[nodiscard]] bool getFromICacheReady() const noexcept { return cur_from_icache_ready; }
    [[nodiscard]] bool getToIBufValid() const noexcept { return cur_to_ibuf_valid; }
    [[nodiscard]] const FetchToIBufferBundle& getToIBufBits() const noexcept { return cur_to_ibuf_bits; }
    [[nodiscard]] bool getUncacheWfiSafe() const noexcept { return cur_uc_wfi_safe; }

    // Legacy standalone methods
    void redirect(uint64_t target);
    [[nodiscard]] uint64_t getPC() const noexcept { return current_pc.read(); }
    [[nodiscard]] bool isReady() const noexcept { return req_ready; }
    [[nodiscard]] const FetchPacket& getFetchPacket() const noexcept { return fetch_stage2; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::IFU;
}

#endif // __CPU_KMHV3_FRONTEND_IFU_HH__
