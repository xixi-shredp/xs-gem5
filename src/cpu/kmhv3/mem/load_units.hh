#ifndef __CPU_KMHV3_MEM_LOAD_UNITS_HH__
#define __CPU_KMHV3_MEM_LOAD_UNITS_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"
#include "cpu/kmhv3/mem/dcache.hh"
#include "cpu/kmhv3/mem/lsq.hh"
#include "cpu/kmhv3/mem/prefetcher.hh"
#include "cpu/kmhv3/mem/sbuffer.hh"
#include "cpu/kmhv3/mem/uncache.hh"

namespace gem5::kmhv3 {

struct LoadIssueBundle {
    bool           valid          = false;
    bool           ready          = true;
    uint64_t       fuType         = 0;
    uint16_t       fuOpType       = 0;
    uint64_t       src0           = 0;
    uint64_t       imm            = 0;
    RobPtr352      robIdx         = {};
    uint8_t        uopIdx         = 0;
    LqPtr120       lqIdx          = {};
    MultiFlagSqPtr sqIdx          = {};
    FtqPtr64       ftqPtr         = {};
    uint8_t        ftqOffset      = 0;
    uint8_t        pdest          = 0;
    bool           rfWen          = false;
    bool           fpWen          = false;
    bool           vecWen         = false;
    bool           v0Wen          = false;
    bool           vlWen          = false;
    bool           loadWaitBit    = false;
    bool           loadWaitStrict = false;
    RobPtr352      waitForRobIdx  = {};
    uint8_t        ssid           = 0;
    bool           storeSetHit    = false;
    bool           isRVC          = false;
    bool           isFirstIssue   = true;
    bool           hasROBEntry    = true;
    uint64_t       pc             = 0;
};

struct LoadWakeupOutBundle {
    bool      valid  = false;
    uint8_t   pdest  = 0;
    bool      rfWen  = false;
    bool      fpWen  = false;
    bool      vecWen = false;
    bool      v0Wen  = false;
    bool      vlWen  = false;
    uint8_t   lpv0   = 0;
    uint8_t   lpv1   = 0;
    uint8_t   lpv2   = 0;
};

struct LoadWritebackOutBundle {
    bool      toRob_valid  = false;
    RobPtr352 robIdx       = {};
    LqPtr120  lqIdx        = {};
    uint32_t  exceptionVec = 0;
    bool      isMMIO       = false;
    bool      isNCIO       = false;
    bool      isRVC        = false;
    bool      flushPipe    = false;
    bool      replayInst   = false;
    uint64_t  paddr        = 0;
    uint64_t  vaddr        = 0;

    bool      toIntRf_valid  = false;
    bool      isFromLoadUnit = true;
    uint8_t   int_pdest      = 0;
    uint64_t  int_data       = 0;

    bool      toFpRf_valid  = false;
    uint8_t   fp_pdest      = 0;
    uint64_t  fp_data       = 0;
};

// ============================================================================
// LoadUnits: 1:1 Hardware NewLoadUnit x3 (S0 -> S1 -> S2 -> S3) +
// RRArbiterInit<3> for rrBankConflictFastReplay!
// ============================================================================
class LoadUnits {
public:
    static constexpr size_t LduCnt = 3;

    // Legacy compatibility structs
    struct LoadReq {
        uint64_t vaddr     = 0;
        uint64_t paddr     = 0;
        uint8_t  pdest     = 0;
        uint16_t rob_idx   = 0;
        uint8_t  size      = 0;
        bool     is_signed = false;
        bool     valid     = false;
    };
    struct LoadResp {
        uint64_t data    = 0;
        uint8_t  pdest   = 0;
        uint16_t rob_idx = 0;
        bool     valid   = false;
    };

    struct IO {
        RedirectMemBundle redirect = {};
        bool ldld_vio_check_enable = true;

        // Issue Queue inputs (intIssue_0..2_0) & Vector Load Split inputs (0..1)
        std::array<LoadIssueBundle, LduCnt> ldin    = {};
        std::array<VecLoadInBundle, 2>      vecldin = {};

        // Replay inputs from LoadQueueReplay (S2)
        std::array<LoadReplayIssueReq, LduCnt> replay_in = {};


        // DTLB ld ports (0..2) + PMP responses (0..2)
        std::array<L1TlbReq, LduCnt>      tlb_req  = {};
        std::array<L1TlbResp, LduCnt>     tlb_resp = {};
        std::array<bool, LduCnt>          tlb_s2xlate_kill = {};
        std::array<PMPRespBundle, LduCnt> pmp_resp = {};

        // DCache LoadPipe ports (0..2) & Forwarding queries
        std::array<DCacheLoadPortIO, LduCnt>                      dcache = {};
        std::array<std::array<DCacheForwardQueryIO, 2>, LduCnt>   forward_D = {};
        std::array<DCacheForwardQueryIO, LduCnt>                  forward_mshr = {};
        std::array<DCacheForwardQueryIO, LduCnt>                  forward_mshrStData = {};

        // SQ Forward, SBuffer Forward, Uncache Forward, Uncache Bypass
        std::array<SqForwardQueryIO, LduCnt>      sq_fwd      = {};
        std::array<StoreForwardReqS0, LduCnt>     sbuf_fwd_s0 = {};
        std::array<uint64_t, LduCnt>              sbuf_fwd_s1_paddr = {};
        std::array<bool, LduCnt>                  sbuf_fwd_s1_kill  = {};
        std::array<SbufferForwardRespS2, LduCnt>  sbuf_fwd_s2 = {};

        std::array<StoreForwardReqS0, LduCnt>     unc_fwd_s0  = {};
        std::array<uint64_t, LduCnt>              unc_fwd_s1_paddr = {};
        std::array<bool, LduCnt>                  unc_fwd_s1_kill  = {};
        std::array<SbufferForwardRespS2, LduCnt>  unc_fwd_s2  = {};

        std::array<UncacheBypassQueryIO, LduCnt>  unc_bypass  = {};

        // LSQ RAR/RAW queries & S3 lqWrite
        std::array<LSQ::IO::LdViolationQuery, LduCnt> ld_viol_query = {};
        std::array<LqWriteBundle, LduCnt>             lq_write      = {};

        // Store S1 nuke query (from StoreUnit x2 S1)
        struct StaNukeQuery {
            bool           valid     = false;
            RobPtr352      robIdx    = {};
            MultiFlagSqPtr sqIdx     = {};
            uint64_t       paddr     = 0;
            uint16_t       mask      = 0;
            bool           matchLine = false;
        };
        std::array<StaNukeQuery, 2> sta_nuke = {};
        std::array<uint8_t, LduCnt> tlb_hint_id   = {};
        std::array<bool, LduCnt>    tlb_hint_full = {};

        // Wakeup, Cancel, Writeback, Rollback outputs to Backend
        std::array<LoadWakeupOutBundle, LduCnt>    wakeup     = {};
        std::array<bool, LduCnt>                   ld1Cancel  = {};
        std::array<bool, LduCnt>                   ld2Cancel  = {};
        std::array<LoadWritebackOutBundle, LduCnt> ldout          = {};
        std::array<VecPipeFeedbackBundle, LduCnt>  vecldout       = {};
        std::array<RollbackOutBundle, LduCnt>      rollback       = {};
        std::array<SoftIfetchPrefetchBundle, LduCnt> ifetchPrefetch = {};
        std::array<MemExceptionInfoBundle, LduCnt> excp_info      = {};

        // Prefetch train outputs (NewLoadUnit.scala:784, 1192-1203, 2054, 2076-2078)
        std::array<bool, LduCnt>             prefetchTrainHintS1 = {};
        std::array<bool, LduCnt>             prefetchTrainHintS2 = {};
        std::array<PfTrainReqBundle, LduCnt> prefetchTrain       = {};
    } io;

    LoadUnits();
    ~LoadUnits() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    bool issueLoad(size_t pipe_idx, const LoadReq& req);
    [[nodiscard]] const std::array<LoadResp, LduCnt>& getResponses() const noexcept { return legacy_resps_; }

private:
    bool in_reset_ = true;
    std::array<LoadResp, LduCnt> legacy_resps_{};

    enum class SrcEntrance : uint8_t {
        UnalignTail  = 0,
        ReplayHiPrio = 1,
        FastReplay   = 2,
        ReplayLoPrio = 3,
        VectorIssue  = 4,
        ScalarIssue  = 5,
    };

    struct PipeItem {
        bool           valid          = false;
        SrcEntrance    entrance       = SrcEntrance::ScalarIssue;
        RobPtr352      robIdx         = {};
        uint8_t        uopIdx         = 0;
        LqPtr120       lqIdx          = {};
        MultiFlagSqPtr sqIdx          = {};
        FtqPtr64       ftqPtr         = {};
        uint8_t        ftqOffset      = 0;
        uint64_t       fuType         = 0;
        uint16_t       fuOpType       = 0;
        uint8_t        pdest          = 0;
        bool           rfWen          = false;
        bool           fpWen          = false;
        bool           vecWen         = false;
        bool           v0Wen          = false;
        bool           vlWen          = false;
        bool           loadWaitBit    = false;
        bool           loadWaitStrict = false;
        RobPtr352      waitForRobIdx  = {};
        uint8_t        ssid           = 0;
        bool           storeSetHit    = false;
        bool           isRVC          = false;
        bool           isVector       = false;
        uint8_t        elemIdx        = 0;
        uint8_t        mbIndex        = 0;
        uint8_t        regOffset      = 0;
        uint8_t        elemIdxInsideVd = 0;
        bool           usSecondInv    = false;
        bool           vecActive      = true;
        uint8_t        vpu_vstart     = 0;
        uint8_t        vpu_veew       = 0;
        uint8_t        vecVaddrOffset = 0;
        bool           isPrefetch     = false;
        bool           isSwInstrPrefetch = false;
        uint64_t       vaddr          = 0;
        uint64_t       fullva         = 0;
        uint64_t       paddr          = 0;
        uint64_t       gpaddr         = 0;
        uint8_t        size           = 0;
        uint16_t       mask           = 0;
        bool           isFirstIssue   = true;
        bool           isLoadReplay   = false;
        bool           isFastReplay   = false;
        uint8_t        schedIndex     = 0;
        uint8_t        mshrId         = 0;
        bool           handledByMSHR  = false;
        uint8_t        tlbId          = 0;
        bool           tlbFull        = false;
        bool           forwardD       = false;
        bool           uncacheReplay  = false;
        bool           ncReplay       = false;
        bool           tlbMiss        = false;
        uint32_t       exceptionVec   = 0;
        bool           hasException   = false;
        bool           mmio           = false;
        bool           nc             = false;
        bool           pmp_mmio       = false;
        bool           memBackTypeMM  = true;
        bool           isForVSnonLeafPTE = false;
        bool           vaNeedExt      = true;
        bool           isHyper        = false;

        // Unalign handling (NewLoadUnit.scala:306-313, 670-685, 1660-1680)
        bool           align          = true;
        bool           unalignHead    = false;
        bool           readWholeBank  = false;

        // S2 -> S3 / S3 -> S4 computed outcomes
        uint16_t       cause          = 0;
        bool           fastReplayNukeFirst = false;
        bool           shouldWakeup   = false;
        bool           shouldWriteback = false;
        bool           shouldFastReplay = false;
        bool           rrBcCandidate  = false;
        bool           rrBcGrant      = false;
        bool           matchInvalid   = false;
        bool           rarViolation   = false;
        bool           rollbackValid  = false;
        uint8_t        rollbackLevel  = 0;
        bool           headAlwaysWriteback   = false;
        bool           writebackDependOnTail = false;
        bool           shouldRarViolation    = false;
        MultiFlagSqPtr dataInvSqIdx   = {};
        MultiFlagSqPtr addrInvSqIdx   = {};
        std::array<uint8_t, 16> s3_lane16 = {};
        uint8_t        bankOffset     = 0;
        uint64_t       final_rdata    = 0;
    };

    std::array<PipeItem, LduCnt> s1_{}, s1_next_{};
    std::array<PipeItem, LduCnt> s2_{}, s2_next_{};
    std::array<PipeItem, LduCnt> s3_{}, s3_next_{};
    std::array<PipeItem, LduCnt> s4_{}, s4_next_{};

    // Exact 128-bit LoadUnitDataPath S4 head shift register & tail bank offset
    std::array<__uint128_t, LduCnt> dp_s4_shift_head_{}, dp_s4_shift_head_next_{};
    std::array<uint8_t, LduCnt>     dp_head_bank_off_{}, dp_head_bank_off_next_{};
    std::array<uint8_t, LduCnt>     dp_s3_head_bank_off_{}, dp_s3_head_bank_off_next_{};
    std::array<bool, LduCnt>        dp_s2_unalign_tail_{}, dp_s2_unalign_tail_next_{};
    std::array<bool, LduCnt>        dp_s3_unalign_tail_{}, dp_s3_unalign_tail_next_{};

    RedirectMemBundle            redir_d1_{}, redir_d1_next_{};
    RedirectMemBundle            redir_d2_{}, redir_d2_next_{};
    RRArbiterInit<LduCnt>        rr_bc_arb_{};
    std::array<PfTrainReqBundle, LduCnt> pf_train_s3_reg_{}, pf_train_s3_next_{};
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::LoadUnits;
}

#endif // __CPU_KMHV3_MEM_LOAD_UNITS_HH__
