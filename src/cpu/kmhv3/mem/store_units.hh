#ifndef __CPU_KMHV3_MEM_STORE_UNITS_HH__
#define __CPU_KMHV3_MEM_STORE_UNITS_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"
#include "cpu/kmhv3/mem/dcache.hh"
#include "cpu/kmhv3/mem/lsq.hh"
#include "cpu/kmhv3/mem/load_units.hh"

namespace gem5::kmhv3 {

struct StoreIssueBundle {
    bool           valid        = false;
    bool           ready        = true;
    uint64_t       fuType       = 0;
    uint16_t       fuOpType     = 0;
    uint64_t       src0         = 0;
    uint64_t       imm          = 0;
    RobPtr352      robIdx       = {};
    uint8_t        uopIdx       = 0;
    LqPtr120       lqIdx        = {};
    MultiFlagSqPtr sqIdx        = {};
    FtqPtr64       ftqPtr       = {};
    uint8_t        ftqOffset    = 0;
    uint8_t        ssid         = 0;
    bool           storeSetHit  = false;
    uint8_t        pdest        = 0;
    bool           rfWen        = false;
    bool           isRVC        = false;
    bool           isFirstIssue = true;
};

struct IqFeedbackOutBundle {
    bool           valid       = false;
    bool           hit         = true;
    bool           flushState  = false;
    RobPtr352      robIdx      = {};
    MultiFlagSqPtr sqIdx       = {};
    LqPtr120       lqIdx       = {};
    uint8_t        sourceType  = 0; // 0 = tlbMiss
    uint8_t        dataInvalidSqIdx = 0;
};

struct StoreWritebackOutBundle {
    bool           toRob_valid  = false;
    RobPtr352      robIdx       = {};
    MultiFlagSqPtr sqIdx        = {};
    LqPtr120       lqIdx        = {};
    uint32_t       exceptionVec = 0;
    bool           isMMIO       = false;
    bool           isNCIO       = false;
    bool           isRVC        = false;
    bool      flushPipe    = false;
    bool      replayInst   = false;
    uint64_t  paddr        = 0;
    uint64_t  vaddr        = 0;
};

// ============================================================================
// StoreUnits: 1:1 Hardware NewStoreUnit x2 (S0 -> S1 -> S2 -> S3 -> S4 Delay1)
// + sqStoutLatch PipelineReg for MMIO Store Writeback on intWriteback_3_0!
// ============================================================================
class StoreUnits {
public:
    static constexpr size_t StaCnt = 2;

    struct StoreAddrReq {
        uint64_t vaddr   = 0;
        uint64_t paddr   = 0;
        uint16_t sq_idx  = 0;
        uint16_t rob_idx = 0;
        bool     valid   = false;
    };

    struct IO {
        RedirectMemBundle redirect       = {};
        MultiFlagSqPtr    sqDeqPtr       = {};
        MultiFlagSqPtr    sqAddrReadyPtr = {};

        // Issue Queue inputs (intIssue_3_0, intIssue_4_0) & Vector Store Split inputs (0..1)
        std::array<StoreIssueBundle, StaCnt> stin    = {};
        std::array<VecStoreInBundle, StaCnt> vecstin = {};

        // DTLB st ports (0..1) + PMP responses (0..1)
        std::array<L1TlbReq, StaCnt>      tlb_req  = {};
        std::array<L1TlbResp, StaCnt>     tlb_resp = {};
        std::array<PMPRespBundle, StaCnt> pmp_resp = {};

        // DCache StorePipe ports (0..1)
        std::array<DCacheStorePortIO, StaCnt> dcache = {};

        // Outputs to PhysicalStoreQueue & LoadUnits
        std::array<StoreAddrInBundle, StaCnt>           toSqAddr       = {};
        std::array<StoreAddrInReBundle, StaCnt>         toSqAddrRe     = {};
        std::array<UnalignQueueReqBundle, StaCnt>       toUnalignQueue = {};
        std::array<LoadUnits::IO::StaNukeQuery, StaCnt> staNuke        = {};

        // MMIO Store writeback from LSQ (latched via sqStoutLatch onto stout[0] when STA0 idle!)
        MmioStoreWbBundle mmioStout = {};

        // Feedback to STA IQ (S2 = RegNext(S1)), LFST update (S1), ExceptionInfo (S4), & Writeback to ROB (S4)
        std::array<IqFeedbackOutBundle, StaCnt>     feedbackSlow = {};
        std::array<StoreWritebackOutBundle, StaCnt> stout        = {};
        std::array<VecPipeFeedbackBundle, StaCnt>   vecstout     = {};
        std::array<UpdateLFSTBundle, StaCnt>        updateLFST   = {};
        std::array<MemExceptionInfoBundle, StaCnt>  excp_info    = {};
    } io;

    StoreUnits();
    ~StoreUnits() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    bool issueStoreAddr(size_t pipe_idx, const StoreAddrReq& req);

private:
    bool in_reset_ = true;

    struct StaPipeItem {
        bool           valid         = false;
        RobPtr352      robIdx        = {};
        uint8_t        uopIdx        = 0;
        LqPtr120       lqIdx         = {};
        MultiFlagSqPtr sqIdx         = {};
        FtqPtr64       ftqPtr        = {};
        uint8_t        ftqOffset     = 0;
        uint8_t        ssid          = 0;
        bool           storeSetHit   = false;
        bool           isRVC         = false;
        bool           isVector      = false;
        uint64_t       vecBaseVaddr  = 0;
        uint8_t        vecVaddrOffset = 0;
        uint8_t        vpu_vstart    = 0;
        uint8_t        vpu_veew      = 0;
        uint8_t        elemIdx       = 0;
        uint8_t        mbIndex       = 0;
        bool           usSecondInv   = false;
        uint64_t       fuType        = 0;
        uint16_t       fuOpType      = 0;
        uint64_t       vaddr         = 0;
        uint64_t       fullva        = 0;
        uint64_t       paddr         = 0;
        uint64_t       gpaddr        = 0;
        uint8_t        size          = 0;
        uint16_t       mask          = 0;
        bool           tlbMiss       = false;
        bool           illegalSqIdx  = false;
        uint32_t       exceptionVec  = 0;
        bool           hasException  = false;
        uint8_t        pbmt          = 0;
        bool           mmio          = false;
        bool           nc            = false;
        bool           memBackTypeMM = true;
        bool           isForVSnonLeafPTE = false;
        bool           vaNeedExt     = true;
        bool           isHyper       = false;
        bool           align         = true;
        bool           unalignHead   = false;
        bool           unalignTail   = false;
        bool           cross4KPage   = false;
        bool           isAddrReadyHead = false;
        bool           tlbHit        = false;
        bool           needRSReplay  = false;
        bool           shouldWb      = false;
    };

    std::array<StaPipeItem, StaCnt> s1_{}, s1_next_{};
    std::array<StaPipeItem, StaCnt> s2_{}, s2_next_{};
    std::array<StaPipeItem, StaCnt> s3_{}, s3_next_{};
    std::array<StaPipeItem, StaCnt> s4_concat_{}, s4_concat_next_{}; // StoreUnitS4 unalignConcat
    std::array<StaPipeItem, StaCnt> s4_{}, s4_next_{};               // DelayPipeline(numDelays=1)

    std::array<IqFeedbackOutBundle, StaCnt> fb_s2_reg_{}, fb_s2_next_{};
    PipelineReg<MmioStoreWbBundle>          sq_stout_latch_{};
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::StoreUnits;
}

#endif // __CPU_KMHV3_MEM_STORE_UNITS_HH__
