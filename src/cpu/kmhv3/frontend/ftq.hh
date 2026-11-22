#ifndef __CPU_KMHV3_FRONTEND_FTQ_HH__
#define __CPU_KMHV3_FRONTEND_FTQ_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 RTL-accurate FTQ (Fetch Target Queue) matching
 * rtl/src/main/scala/xiangshan/frontend/ftq/{Ftq,BackendRedirectReceiver,IfuRedirectReceiver,ResolveQueue,CommitQueue}.scala.
 *
 * Also preserves the legacy standalone FTQ API used by test_kmhv3_pipeline / sim_top.
 */
class FTQ {
public:
    static constexpr size_t FtqSize                  = FrontendParams::FtqSize; // 64
    static constexpr size_t ResolveQueueSize         = FrontendParams::ResolveQueueSize; // 16
    static constexpr size_t ResolveEntryBranchNumber = FrontendParams::ResolveEntryBranchNumber; // 8
    static constexpr size_t BpRunAheadDistance       = FrontendParams::BpRunAheadDistance; // 8
    static constexpr size_t BpTrainStallLimit        = FrontendParams::BpTrainStallLimit;  // 8
    static constexpr size_t CommitQueueSize          = FrontendParams::CommitQueueSize;    // 64
    static constexpr size_t CommitWidth              = FrontendParams::CommitWidth;        // 8

    using Ptr        = CircularQueuePtr<FtqSize>;
    using ResolvePtr = CircularQueuePtr<ResolveQueueSize>;
    using CommitPtr  = CircularQueuePtr<CommitQueueSize>;

    // Legacy standalone entry
    struct Entry {
        uint64_t start_pc = 0;
        uint64_t target_pc = 0;
        bool taken = false;
        bool mispredict = false;
        uint32_t inst_mask = 0;
        bool valid = false;
    };

    // 1:1 RTL structs
    struct FtqEntry {
        uint64_t startPc = 0; // GuardedPc byte addr
        bool taken = false;
        uint8_t endPosition = 0;
    };

    struct RedirectBundle {
        FtqPtr ftqIdx{};
        uint64_t pc = 0;
        bool taken = false;
        uint8_t ftqOffset = 0;
        bool isRVC = false;
        BranchAttribute attribute{};
        uint64_t target = 0;
        bool level = false;
        bool backendIGPF = false;
        bool backendIPF = false;
        bool backendIAF = false;
        bool interrupt = false;
        bool isMisPred = false;
        bool satpFlush = false;
        bool debugIsCtrl = false;
        bool debugIsMemVio = false;

        [[nodiscard]] bool hasBackendFault() const noexcept {
            return backendIGPF || backendIPF || backendIAF;
        }

        [[nodiscard]] FtqPtr newFtqIdx() const noexcept {
            if (level && (ftqOffset == 0u || (ftqOffset == 1u && !isRVC))) {
                return ftqIdx;
            }
            return ftqIdx + 1u;
        }
    };

    struct ResolveBundle {
        FtqPtr ftqIdx{};
        uint8_t ftqOffset = 0;
        uint64_t pc = 0;     // Pc byte addr
        uint64_t target = 0; // Pc byte addr
        bool taken = false;
        bool mispredict = false;
        BranchAttribute attribute{};
    };

    struct ResolveEntry {
        FtqPtr ftqIdx{};
        bool flushed = false;
        uint64_t startPc = 0;
        std::array<Valid<BranchInfoBundle>, ResolveEntryBranchNumber> branches{};
    };

    struct CallRetCommitEntry {
        uint8_t rasAction = 0;
        uint8_t ftqPtr_value = 0;
    };

private:
    bool in_reset = true;

    // Legacy standalone queue
    std::array<Entry, FtqSize> entries{};
    Ptr enq_ptr{};
    Ptr deq_ptr{};

    // 1:1 RTL FTQ Pointers (_q / _d)
    Ptr bpuPtr_q{}, bpuPtr_d{};
    Ptr pfPtr_q{}, pfPtr_d{};
    Ptr fetchPtr_q{}, fetchPtr_d{};
    Ptr commitPtr_q{}, commitPtr_d{};
    Ptr pnrPtr_q{}, pnrPtr_d{};

    // 1:1 RTL Queues (uninitialized Reg(Vec(FtqSize, ...)), zeroed on reset for determinism)
    std::array<FtqEntry, FtqSize> entryQueue_q{}, entryQueue_d{};
    std::array<BpuRedirectMeta, FtqSize> metaQueueRedirect_q{}, metaQueueRedirect_d{};
    std::array<BpuResolveMeta, FtqSize> metaQueueResolve_q{}, metaQueueResolve_d{};
    std::array<BpuCommitMeta, FtqSize> metaQueueCommit_q{}, metaQueueCommit_d{};

    // BackendRedirectReceiver state
    Valid<Ptr> ftqIdxAheadNext_q{}, ftqIdxAheadNext_d{};
    Valid<RedirectBundle> redirectReg_q{}, redirectReg_d{};

    // IfuRedirectReceiver state
    Valid<RedirectBundle> ifuRedirectReg_q{}, ifuRedirectReg_d{};
    Valid<ResolveBundle> ifuResolveReg_q{}, ifuResolveReg_d{};

    // RegNext(metaQueueRedirect(redirectFtqIdxInAdvance.value))
    BpuRedirectMeta redirectMetaReg_q{}, redirectMetaReg_d{};

    // Backend exception / satpFlush tracking
    ExceptionType backendException_q{}, backendException_d{};
    bool hasSatpFlush_q = false, hasSatpFlush_d = false;
    Ptr backendFlagPtr_q{}, backendFlagPtr_d{};

    // BPU train stall counter
    uint8_t bpTrainStallCnt_q = 0, bpTrainStallCnt_d = 0;

    // ResolveQueue state
    std::array<Valid<ResolveEntry>, ResolveQueueSize> rq_mem_q{}, rq_mem_d{};
    ResolvePtr rq_enqPtr_q{}, rq_enqPtr_d{};
    ResolvePtr rq_deqPtr_q{}, rq_deqPtr_d{};
    bool rq_backRedir1_q = false, rq_backRedir1_d = false;
    bool rq_backRedir2_q = false, rq_backRedir2_d = false;
    Ptr rq_backRedirPtr_q{}, rq_backRedirPtr_d{};

    // trainCache & 1-cycle delayed backendRedirect for trainCache flush guard
    Valid<BpuTrainBundle> trainCache_q{}, trainCache_d{};
    Ptr trainIndexCache_q{}, trainIndexCache_d{};
    bool prevBackRedirValid_q = false, prevBackRedirValid_d = false;
    Ptr prevBackRedirPtr_q{}, prevBackRedirPtr_d{};

    // CommitQueue state
    std::array<Valid<CallRetCommitEntry>, CommitQueueSize> cq_mem_q{}, cq_mem_d{};
    CommitPtr cq_enqPtr_q{}, cq_enqPtr_d{};
    CommitPtr cq_deqPtr_q{}, cq_deqPtr_d{};

    // robCommitPtr DataHoldBypass latch (resets to FtqPtr(true, 63))
    Ptr robCommitHold_q{true, static_cast<uint32_t>(FtqSize - 1)};
    Ptr robCommitHold_d{true, static_cast<uint32_t>(FtqSize - 1)};

    // Topdown stage
    FrontendTopDownBundle topdownStage_q{}, topdownStage_d{};

    // Combinational wires shared across phases in the same cycle
    Valid<Ptr> cur_backFtqIdxInAdv{};
    Valid<RedirectBundle> cur_backendRedirect{};
    Valid<RedirectBundle> cur_ifuRedirect{};
    Valid<RedirectBundle> cur_redirect{};
    BackendRedirectTopdown cur_backendRedirectTopdown{};

    bool cur_fromBpu_pred_ready = false;
    bool cur_toBpu_redirect_valid = false;
    BpuRedirectBundle cur_toBpu_redirect_bits{};
    bool cur_toBpu_redirectFromIFU = false;
    Ptr cur_toBpu_bpuPtr{};
    bool cur_toBpu_train_valid = false;
    BpuTrainBundle cur_toBpu_train_bits{};
    bool cur_toBpu_commit_valid = false;
    BpuCommitBundle cur_toBpu_commit_bits{};

    BpuFlushInfo cur_bpuFlush{};
    bool cur_toPrefetch_valid = false;
    FtqToPrefetchBundle cur_toPrefetch_bits{};
    bool cur_toMainPipe_valid = false;
    FtqToMainPipeBundle cur_toMainPipe_bits{};
    FrontendTopDownBundle cur_toIfu_topdown{};

    bool cur_s3Override = false;
    Ptr cur_s3FtqPtr{};

public:
    FTQ();
    ~FTQ() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Phase 1: BackendRedirectReceiver -> backendRedirect.valid & backendRedirectTopdown
    void evalEarlyRedirect(const FrontendPortIO& io) noexcept;

    // Phase 2: IfuRedirectReceiver + redirect mux + all FtqToBpu outputs & fromBpu.prediction.ready
    void evalMain(const FrontendPortIO& io,
                  bool wb_redirect_valid,
                  const FrontendRedirect& wb_redirect_bits) noexcept;

    // Phase 3: consume BPU outputs, build ICache prefetch/fetch requests, toBackend, ResolveQueue, CommitQueue
    void evalRequests(FrontendPortIO& io,
                      bool bpu_pred_valid,
                      const BpuPredictionBundle& bpu_pred_bits,
                      bool bpu_meta_valid,
                      const Ptr& bpu_s3_ftq_ptr,
                      const BpuRedirectMeta& bpu_redir_meta,
                      const BpuResolveMeta& bpu_resolve_meta,
                      const BpuCommitMeta& bpu_commit_meta,
                      bool bpu_train_ready,
                      const FrontendTopDownBundle& bpu_topdown) noexcept;

    // Phase 4: finalize pfPtr_d & fetchPtr_d using ICache ready & realTwoFetchValid
    void evalFinalize(bool icache_to_pf_ready,
                      bool icache_to_mp_ready,
                      bool icache_real_two_fetch) noexcept;

    // Combinational getters
    [[nodiscard]] bool getBackendRedirectValid() const noexcept { return cur_backendRedirect.valid; }
    [[nodiscard]] const BackendRedirectTopdown& getBackendRedirectTopdown() const noexcept { return cur_backendRedirectTopdown; }
    [[nodiscard]] bool getRedirectValid() const noexcept { return cur_redirect.valid; }

    [[nodiscard]] bool getFromBpuPredReady() const noexcept { return cur_fromBpu_pred_ready; }
    [[nodiscard]] bool getToBpuRedirectValid() const noexcept { return cur_toBpu_redirect_valid; }
    [[nodiscard]] const BpuRedirectBundle& getToBpuRedirectBits() const noexcept { return cur_toBpu_redirect_bits; }
    [[nodiscard]] bool getToBpuRedirectFromIFU() const noexcept { return cur_toBpu_redirectFromIFU; }
    [[nodiscard]] Ptr getToBpuPtr() const noexcept { return cur_toBpu_bpuPtr; }
    [[nodiscard]] bool getToBpuTrainValid() const noexcept { return cur_toBpu_train_valid; }
    [[nodiscard]] const BpuTrainBundle& getToBpuTrainBits() const noexcept { return cur_toBpu_train_bits; }
    [[nodiscard]] bool getToBpuCommitValid() const noexcept { return cur_toBpu_commit_valid; }
    [[nodiscard]] const BpuCommitBundle& getToBpuCommitBits() const noexcept { return cur_toBpu_commit_bits; }

    [[nodiscard]] const BpuFlushInfo& getBpuFlush() const noexcept { return cur_bpuFlush; }
    [[nodiscard]] bool getToPrefetchValid() const noexcept { return cur_toPrefetch_valid; }
    [[nodiscard]] const FtqToPrefetchBundle& getToPrefetchBits() const noexcept { return cur_toPrefetch_bits; }
    [[nodiscard]] bool getToMainPipeValid() const noexcept { return cur_toMainPipe_valid; }
    [[nodiscard]] const FtqToMainPipeBundle& getToMainPipeBits() const noexcept { return cur_toMainPipe_bits; }
    [[nodiscard]] const FrontendTopDownBundle& getToIfuTopdown() const noexcept { return cur_toIfu_topdown; }

    // Legacy standalone API
    [[nodiscard]] bool canEnqueue() const noexcept {
        return !Ptr::isFull(enq_ptr, deq_ptr);
    }

    [[nodiscard]] bool isEmpty() const noexcept {
        return Ptr::isEmpty(enq_ptr, deq_ptr);
    }

    [[nodiscard]] size_t count() const noexcept {
        return Ptr::distanceBetween(enq_ptr, deq_ptr);
    }

    bool enqueue(const Entry& entry);
    bool dequeue(Entry& entry);
    void rollback(Ptr target_ptr);

    [[nodiscard]] Ptr getEnqPtr() const noexcept { return enq_ptr; }
    [[nodiscard]] Ptr getDeqPtr() const noexcept { return deq_ptr; }
    [[nodiscard]] const Entry& getEntry(size_t idx) const { return entries[idx % FtqSize]; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::FTQ;
}

#endif // __CPU_KMHV3_FRONTEND_FTQ_HH__
