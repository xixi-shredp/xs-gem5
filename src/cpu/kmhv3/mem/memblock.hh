#ifndef __CPU_KMHV3_MEM_MEMBLOCK_HH__
#define __CPU_KMHV3_MEM_MEMBLOCK_HH__

#include <array>
#include <cstdint>
#include <memory>
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/dtlb.hh"
#include "cpu/kmhv3/mem/l2tlb.hh"
#include "cpu/kmhv3/mem/uncache.hh"
#include "cpu/kmhv3/mem/atomics.hh"
#include "cpu/kmhv3/mem/sbuffer.hh"
#include "cpu/kmhv3/mem/dcache.hh"
#include "cpu/kmhv3/mem/lsq.hh"
#include "cpu/kmhv3/mem/load_units.hh"
#include "cpu/kmhv3/mem/store_units.hh"
#include "cpu/kmhv3/mem/std_units.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/mem/ptw.hh"
#include "cpu/kmhv3/mem/prefetcher.hh"
#include "cpu/kmhv3/mem/vlsu.hh"

namespace gem5::kmhv3 {

// ============================================================================
// ExceptionInfoGenHw: Exact 1:1 Hardware ExceptionInfoGen (ExceptionInfoGen.scala)
//   S0 (13 reqs) -> S1 (RegNext, 4 groups of <=4) -> S2 (RegNext, final oldest)
//   -> currentValid/currentExcp -> GenExceptionVa -> MemBlock RegNext
// ============================================================================
class ExceptionInfoGenHw {
public:
    static constexpr size_t NumReqs   = 13;
    static constexpr size_t NumGroups = 4; // [0..3], [4..7], [8..11], [12]

    void reset() {
        s1_valid_.fill(false); s1_valid_next_.fill(false);
        s1_bits_ = {};         s1_bits_next_ = {};
        s2_valid_.fill(false); s2_valid_next_.fill(false);
        s2_bits_ = {};         s2_bits_next_ = {};
        cur_valid_ = cur_valid_next_ = false;
        cur_excp_  = cur_excp_next_  = {};
    }

    static bool isOlder(const MemExceptionInfoBundle &l, const MemExceptionInfoBundle &r) noexcept {
        return (l.robIdx < r.robIdx) || (l.robIdx == r.robIdx && l.uopIdx < r.uopIdx);
    }

    static int64_t signExt64(uint64_t v, unsigned bits) noexcept {
        const unsigned sh = 64 - bits;
        return static_cast<int64_t>(v << sh) >> sh;
    }

    static uint64_t genExceptionVa(uint8_t dmode, bool isVirt, bool vaNeedExt,
                                   uint8_t satp_mode, uint8_t vsatp_mode, uint8_t hgatp_mode,
                                   uint64_t vaddr) noexcept {
        if (!vaNeedExt) return vaddr;
        const bool satp_none     = (satp_mode == 0);
        const bool satp_sv39     = (satp_mode == 8);
        const bool satp_sv48     = (satp_mode == 9);
        const bool vsatp_none    = (vsatp_mode == 0);
        const bool vsatp_sv39    = (vsatp_mode == 8);
        const bool vsatp_sv48    = (vsatp_mode == 9);
        const bool hgatp_none    = (hgatp_mode == 0);
        const bool hgatp_sv39x4  = (hgatp_mode == 8);
        const bool hgatp_sv48x4  = (hgatp_mode == 9);

        const bool use_bare   = (isVirt && vsatp_none && hgatp_none) ||
                                (!isVirt && (dmode == 3)) ||
                                (!isVirt && (dmode != 3) && satp_none);
        const bool use_sv39   = (isVirt && vsatp_sv39) || (!isVirt && (dmode != 3) && satp_sv39);
        const bool use_sv48   = (isVirt && vsatp_sv48) || (!isVirt && (dmode != 3) && satp_sv48);
        const bool use_sv39x4 = isVirt && vsatp_none && hgatp_sv39x4;
        const bool use_sv48x4 = isVirt && vsatp_none && hgatp_sv48x4;

        uint64_t out = 0;
        if (use_bare)   out |= (vaddr & 0xFFFFFFFFFFFFULL);
        if (use_sv39)   out |= static_cast<uint64_t>(signExt64(vaddr & ((1ULL << 39) - 1ULL), 39));
        if (use_sv48)   out |= static_cast<uint64_t>(signExt64(vaddr & ((1ULL << 48) - 1ULL), 48));
        if (use_sv39x4) out |= (vaddr & ((1ULL << 41) - 1ULL));
        if (use_sv48x4) out |= (vaddr & ((1ULL << 50) - 1ULL));
        return out;
    }

    static void selectOldestPair(bool v0, const MemExceptionInfoBundle &b0,
                                 bool v1, const MemExceptionInfoBundle &b1,
                                 bool &vo, MemExceptionInfoBundle &bo) noexcept {
        bool pick0 = (v0 && v1) ? isOlder(b0, b1) : (v0 && !v1);
        vo = pick0 ? v0 : v1;
        bo = pick0 ? b0 : b1;
    }

    static void selectOldest4(const std::array<bool, 4> &v,
                              const std::array<MemExceptionInfoBundle, 4> &b,
                              bool &vo, MemExceptionInfoBundle &bo) noexcept {
        bool v01 = false, v23 = false;
        MemExceptionInfoBundle b01{}, b23{};
        selectOldestPair(v[0], b[0], v[1], b[1], v01, b01);
        selectOldestPair(v[2], b[2], v[3], b[3], v23, b23);
        selectOldestPair(v01, b01, v23, b23, vo, bo);
    }

    void evalComb(const std::array<MemExceptionInfoBundle, NumReqs> &reqs,
                  const RedirectMemBundle &redir,
                  const MemTlbCsrBundle &csr,
                  uint64_t &out_vaddr,
                  uint64_t &out_gpaddr,
                  bool &out_isForVSnonLeafPTE,
                  uint8_t &out_vl,
                  uint8_t &out_vstart) {
        // Output combinational GenExceptionVa from currentExcp
        out_vaddr = genExceptionVa(csr.priv_dmode, csr.priv_virt || cur_excp_.isHyper,
                                   cur_excp_.vaNeedExt, csr.satp_mode, csr.vsatp_mode, csr.hgatp_mode,
                                   cur_excp_.vaddr);
        out_gpaddr = cur_excp_.gpaddr;
        out_isForVSnonLeafPTE = cur_excp_.isForVSnonLeafPTE;
        out_vl = cur_excp_.vl;
        out_vstart = cur_excp_.vstart;

        // S2 -> currentValid / currentExcp
        std::array<bool, 4> s2_sel_v{};
        for (size_t g = 0; g < NumGroups; ++g) {
            s2_sel_v[g] = s2_valid_[g] && (s2_bits_[g].exceptionVec != 0) &&
                          !robNeedFlush(s2_bits_[g].robIdx, redir);
        }
        bool out_valid = false;
        MemExceptionInfoBundle oldest_bits{};
        selectOldest4(s2_sel_v, s2_bits_, out_valid, oldest_bits);

        cur_excp_next_  = cur_excp_;
        cur_valid_next_ = cur_valid_;
        if (cur_valid_) {
            if (out_valid && isOlder(oldest_bits, cur_excp_)) {
                cur_excp_next_ = oldest_bits;
            }
        } else {
            cur_excp_next_ = oldest_bits;
        }
        if (!cur_valid_ && out_valid) {
            cur_valid_next_ = true;
        } else if (cur_valid_ && robNeedFlush(cur_excp_.robIdx, redir) && !out_valid) {
            cur_valid_next_ = false;
        }

        // S1 -> S2
        std::array<bool, NumReqs> s1_sel_v{};
        for (size_t i = 0; i < NumReqs; ++i) {
            s1_sel_v[i] = s1_valid_[i] && (s1_bits_[i].exceptionVec != 0) &&
                          !robNeedFlush(s1_bits_[i].robIdx, redir);
        }
        for (size_t g = 0; g < 3; ++g) {
            std::array<bool, 4> gv{s1_sel_v[4 * g + 0], s1_sel_v[4 * g + 1],
                                   s1_sel_v[4 * g + 2], s1_sel_v[4 * g + 3]};
            std::array<MemExceptionInfoBundle, 4> gb{s1_bits_[4 * g + 0], s1_bits_[4 * g + 1],
                                                     s1_bits_[4 * g + 2], s1_bits_[4 * g + 3]};
            selectOldest4(gv, gb, s2_valid_next_[g], s2_bits_next_[g]);
        }
        s2_valid_next_[3] = s1_sel_v[12];
        s2_bits_next_[3]  = s1_bits_[12];

        // S0 -> S1
        for (size_t i = 0; i < NumReqs; ++i) {
            s1_valid_next_[i] = reqs[i].valid && !robNeedFlush(reqs[i].robIdx, redir);
            s1_bits_next_[i]  = reqs[i];
        }
    }

    void posedge() {
        s1_valid_  = s1_valid_next_;
        s1_bits_   = s1_bits_next_;
        s2_valid_  = s2_valid_next_;
        s2_bits_   = s2_bits_next_;
        cur_valid_ = cur_valid_next_;
        cur_excp_  = cur_excp_next_;
    }

    [[nodiscard]] bool isValid() const noexcept { return cur_valid_; }

private:
    std::array<bool, NumReqs>                   s1_valid_{}, s1_valid_next_{};
    std::array<MemExceptionInfoBundle, NumReqs> s1_bits_{},  s1_bits_next_{};
    std::array<bool, NumGroups>                   s2_valid_{}, s2_valid_next_{};
    std::array<MemExceptionInfoBundle, NumGroups> s2_bits_{},  s2_bits_next_{};
    bool                   cur_valid_ = false, cur_valid_next_ = false;
    MemExceptionInfoBundle cur_excp_{},        cur_excp_next_{};
};

// ============================================================================
// MemBlock: Full 1:1 Hardware Memory Execution Subsystem for KMHv3
// ============================================================================
class MemBlock {
public:
    // Top-level pin interface matching VMemBlock.h 1:1
    struct IO {
        uint8_t           hartId   = 0;
        RedirectMemBundle redirect = {};

        // OOO -> Mem control
        MemSfenceBundle      sfence   = {};
        MemTlbCsrBundle      tlbCsr   = {};
        CustomCsrCtrlBundle  csrCtrl  = {};
        bool                 pf_l1I_enable        = false;
        bool                 pf_l2_enable         = false;
        bool                 pf_l1D_enable        = false;
        bool                 pf_l1D_train_on_hit  = false;
        bool                 pf_l1D_enable_agt    = false;
        bool                 pf_l1D_enable_pht    = false;
        uint8_t              pf_l1D_active_page   = 0;
        uint8_t              pf_l1D_active_stride = 0;
        bool                 pf_l1D_enable_stride = false;
        bool                 pf_l1D_enable_stream = false;
        bool                 pf_l1D_enable_berti  = false;
        bool                 pf_l2_pf_store_only  = false;
        bool                 pf_icache_parity_en  = false;
        bool                 pf_l2_tp_en          = false;
        bool                 pf_l2_bop_en         = false;
        bool                 pf_l2_pbop_en        = false;
        bool                 pf_l2_vbop_en        = false;

        bool                 flushSb              = false;
        bool                 isStoreException     = false;
        bool                 isVlsException       = false;
        bool                 wfiReq               = false;
        bool                 wfiSafe              = false;
        RobPtr352            lsq_pendingPtr       = {};
        RobPtr352            lsq_pendingPtrNext   = {};
        std::array<bool, 4>           wakeupToLRQ_valid     = {};
        std::array<MultiFlagSqPtr, 4> wakeupToLRQ_sqIdx     = {};
        std::array<bool, 4>           wakeupToLRQ_og1Cancel = {};

        // 8-wide LSQ Dispatch Enqueue
        std::array<LsqEnqReqSlot, 8>   enqLsq_req       = {};
        bool                           enqLsq_canAccept = true;
        std::array<LqPtr120, 8>        enqLsq_resp_lqIdx = {};
        std::array<MultiFlagSqPtr, 8>  enqLsq_resp_sqIdx = {};

        // 7 Integer Issue ports: 0..2 = LDA, 3..4 = STA/MOU, 5..6 = STD
        std::array<LoadIssueBundle, 3>  intIssue_lda = {};
        std::array<StoreIssueBundle, 2> intIssue_sta = {};
        std::array<StdIssueBundle, 2>   intIssue_std = {};
        std::array<uint64_t, 2>         storePc      = {};

        // Mem -> OOO Writeback, Wakeup, Cancel, Feedback, Pointers
        std::array<LoadWritebackOutBundle, 3>  intWb_ld     = {}; // intWriteback_0..2_0
        std::array<StoreWritebackOutBundle, 2> intWb_st     = {}; // intWriteback_3..4_0
        std::array<bool, 2>                    intWb_std_valid = {}; // intWriteback_5..6_0
        std::array<RobPtr352, 2>               intWb_std_robIdx = {};

        std::array<LoadWakeupOutBundle, 3>     wakeup       = {};
        std::array<bool, 3>                    ld1Cancel    = {};
        std::array<bool, 3>                    ld2Cancel    = {};
        std::array<IqFeedbackOutBundle, 2>     staIqFeedback  = {};
        std::array<IqFeedbackOutBundle, 2>     stdIqFeedback  = {};

        // Vector Memory Issue / Writeback / Feedback ports (MemBlock.scala:1214-1356)
        std::array<VecMemIssueBundle, 2>       vecIssue       = {};
        std::array<VecMemWritebackBundle, 2>   vecWb          = {};
        std::array<VecMemIqFeedbackBundle, 2>  vstuIqFeedback = {};
        std::array<VecMemIqFeedbackBundle, 2>  vlduIqFeedback = {};

        bool              sbIsEmpty        = true;
        bool              mmioBusy         = false;
        bool              lqFull           = false;
        bool              sqFull           = false;
        bool              dcacheMSHRFull   = false;
        LqPtr120          lqDeqPtr         = {};
        MultiFlagSqPtr    sqDeqPtr         = {};
        MultiFlagSqPtr    stIssuePtr       = {};
        RollbackOutBundle memoryViolation  = {};
        std::array<UpdateLFSTBundle, 2> updateLFST = {};
        MdpTrainBundle    mdpTrain         = {};

        // ExceptionInfoGen -> RegNext outputs (lsqio_vaddr / gpaddr / isForVSnonLeafPTE)
        uint64_t lsq_vaddr             = 0;
        uint64_t lsq_gpaddr            = 0;
        uint8_t  lsq_vl                = 0;
        uint8_t  lsq_vstart            = 0;
        bool     lsq_isForVSnonLeafPTE = false;
        bool     lsq_excp_valid        = false; // 1-cycle registered currentValid diagnostic

        // Software instruction prefetch (LoadUnit x3 S1 -> Frontend)
        std::array<SoftIfetchPrefetchBundle, 3> ifetchPrefetch = {};

        // CoupledL2 <-> MemBlock early wakeup hints & L2 prefetcher TLB/PMP port
        std::array<L2ToL1HintBundle, 2> l2_hint    = {};
        L2TlbReqPortBundle              l2_tlb_req = {};
        PMPRespBundle                   l2_pmp_resp = {};

        // To LsqEnqCtrl
        bool           lqDeq_valid         = false;
        uint8_t        lqDeq_bits          = 0;
        bool           sqDeq_valid         = false;
        uint8_t        sqDeq_bits          = 0;
        bool           lqRedirect_valid    = false;
        LqPtr120       lqRedirect_bits     = {};
        bool           sqRedirect_valid    = false;
        MultiFlagSqPtr sqRedirect_bits     = {};
        bool           lqRecoverStall      = false;
        bool           sqRecoverStall      = false;

        // Fetch -> Mem ITLB Page Walk Port (via itlbRepeater3 -> L2TLB port 0)
        bool                itlb_req_valid  = false;
        bool                itlb_req_ready  = true;
        TlbToPtwReq         itlb_req_bits   = {};
        bool                itlb_resp_valid = false;
        bool                itlb_resp_ready = true;
        PtwSectorRespBundle itlb_resp_bits  = {};

        // Outer TileLink Ports:
        // 1) Dual-Channel L1D <-> CoupledL2 (auto_inner_dcache_client_0/1_out)
        std::array<DCacheTLChannelIO, 2> dcache_tl = {};
        // 2) Uncache MMIO/NC <-> SoC/L2 (auto_inner_buffers_out)
        bool             uncache_tl_a_valid = false;
        bool             uncache_tl_a_ready = true;
        UncacheTlBundleA uncache_tl_a_bits  = {};
        bool             uncache_tl_d_valid = false;
        bool             uncache_tl_d_ready = true;
        UncacheTlBundleD uncache_tl_d_bits  = {};
        // 3) L2TLB / PTW <-> CoupledL2 (auto_inner_ptw_to_l2_buffer_out)
        bool         ptw_tl_a_valid = false;
        bool         ptw_tl_a_ready = true;
        PtwTlBundleA ptw_tl_a_bits  = {};
        bool         ptw_tl_d_valid = false;
        bool         ptw_tl_d_ready = true;
        PtwTlBundleD ptw_tl_d_bits  = {};

        // Prefetch outputs
        L1StridePrefetcherHw::L2PfOut l2_pf_sender_out = {};
        bool outer_l2Pf_en     = false;
        bool outer_l2Pf_tp_en  = false;
        bool outer_l2Pf_bop_en = false;
        bool outer_l2Pf_vbop_en = false;
        bool outer_l2Pf_pbop_en = false;
    } io;

    // Legacy status fields preserved for top/sim_top & standalone tests
    bool in_reset       = true;
    bool can_accept_lsq = true;
    bool issue_ready    = true;
    int  vlq_count      = 0;
    int  sq_count       = 0;

private:
    std::unique_ptr<LoadUnits>        load_units;
    std::unique_ptr<StoreUnits>       store_units;
    std::unique_ptr<StdUnits>         std_units;
    std::unique_ptr<LSQ>              lsq;
    std::unique_ptr<SBuffer>          sbuffer;
    std::unique_ptr<DCache>           dcache;
    std::unique_ptr<PTW>              ptw;   // standalone PTW handle for getPTW()
    std::unique_ptr<DTLB>             dtlb;
    std::unique_ptr<L2TLBWrapper>     l2tlb;
    std::unique_ptr<PTWRepeaterNB<2>> itlb_rep;
    std::unique_ptr<PTWNewFilter>     dtlb_filter;
    std::unique_ptr<UncacheSubsystem> uncache;
    std::unique_ptr<AtomicsUnit>      atomics;
    L1StridePrefetcherHw              prefetcher{};

    // Vector LSU hardware modules (MemBlock.scala:1214-1360)
    std::array<VSplitImpHw<false>, 2>                   vl_split_{};
    std::array<VSplitImpHw<true>, 2>                    vs_split_{};
    std::array<VlsuNewPipeConnect<VecLoadInBundle>, 2>  vl_split_pipe_{};
    std::array<VlsuNewPipeConnect<VecStoreInBundle>, 2> vs_split_pipe_{};
    VLMergeBufferHw                                     vl_merge_buf_{};
    std::array<VSMergeBufferHw, 2>                      vs_merge_buf_{};
    VfofBufferHw                                        vfof_buf_{};

    // Top-level MemBlock pipeline / delay registers (1:1 with MemBlock.scala)
    Reg<bool>                  redirect_valid_reg_{false};
    RegEnable<RedirectMemBundle> redirect_bits_reg_{};
    DelayN<MemSfenceBundle, 2> sfence_delay_{};
    DelayN<MemTlbCsrBundle, 2> tlbcsr_delay_{};
    DelayN<CustomCsrCtrlBundle, 2> csr_delay_{};

    Reg<bool> sb_empty_reg_{false};
    Reg<bool> unc_wfi_safe_reg_{false};
    Reg<bool> ptw_wfi_req_d1_reg_{false};
    Reg<bool> ptw_wfi_safe_reg_{false};
    Reg<bool> sbuf_flush_valid_reg_{false};
    Reg<bool> sbuf_flush_cmo_reg_{false};

    // Atomics state: 0 = s_normal, 1 = s_atomics(0), 2 = s_atomics(1)
    Reg<uint8_t> amo_state_reg_{0};

    // MemBlock uncacheState: 0 = s_idle, 1 = s_scalar_uncache
    Reg<uint8_t> mb_unc_state_reg_{0};

    // 1-cycle registered CoupledL2 hint (MemBlock.scala:964: l2_hint = RegNext(io.l2_hint))
    std::array<Reg<L2ToL1HintBundle>, 2> l2_hint_reg_{};

    // ExceptionInfoGen + 1-cycle output registers (MemBlock.scala:1447-1451)
    ExceptionInfoGenHw excp_gen_{};
    Reg<uint64_t>      lsq_vaddr_reg_{0};
    Reg<uint64_t>      lsq_gpaddr_reg_{0};
    Reg<uint8_t>       lsq_vl_reg_{0};
    Reg<uint8_t>       lsq_vstart_reg_{0};
    Reg<bool>          lsq_vs_nonleaf_reg_{false};
    Reg<bool>          lsq_excp_valid_reg_{false};

    struct L2PfCtrlBundle {
        bool en = false, tp = false, bop = false, vbop = false, pbop = false;
    };
    DelayN<L2PfCtrlBundle, 2> outer_l2pf_delay_{};

public:
    MemBlock();
    ~MemBlock();

    void reset(bool rst);
    void evalComb();
    void posedge();

    [[nodiscard]] LoadUnits*        getLoadUnits() noexcept { return load_units.get(); }
    [[nodiscard]] StoreUnits*       getStoreUnits() noexcept { return store_units.get(); }
    [[nodiscard]] StdUnits*         getStdUnits() noexcept { return std_units.get(); }
    [[nodiscard]] LSQ*              getLSQ() noexcept { return lsq.get(); }
    [[nodiscard]] SBuffer*          getSBuffer() noexcept { return sbuffer.get(); }
    [[nodiscard]] DCache*           getDCache() noexcept { return dcache.get(); }
    [[nodiscard]] PTW*              getPTW() noexcept { return ptw.get(); }
    [[nodiscard]] DTLB*             getDTLB() noexcept { return dtlb.get(); }
    [[nodiscard]] L2TLBWrapper*     getL2TLB() noexcept { return l2tlb.get(); }
    [[nodiscard]] UncacheSubsystem* getUncache() noexcept { return uncache.get(); }
    [[nodiscard]] AtomicsUnit*      getAtomics() noexcept { return atomics.get(); }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::MemBlock;
}

#endif // __CPU_KMHV3_MEM_MEMBLOCK_HH__
