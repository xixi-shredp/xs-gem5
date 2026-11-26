#ifndef __CPU_KMHV3_MEM_LSQ_HH__
#define __CPU_KMHV3_MEM_LSQ_HH__

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/uncache.hh"
#include "cpu/kmhv3/mem/sbuffer.hh"

namespace gem5::kmhv3 {

// ============================================================================
// LSQ Shared Bundles (1:1 with LSQBundle.scala / LSQWrapper.scala)
// ============================================================================
struct LsqEnqReqSlot {
    bool           valid        = false;
    uint8_t        needAlloc    = 0; // bit 0 = load, bit 1 = store
    bool           iqAccept     = true;
    uint64_t       fuType       = 0;
    uint16_t       fuOpType     = 0;
    uint8_t        numLsElem    = 1;
    uint8_t        uopIdx       = 0;
    bool           lastUop      = true;
    RobPtr352      robIdx       = {};
    LqPtr120       reqStartLqIdx = {};
    LqPtr120       reqEndLqIdx   = {};
    MultiFlagSqPtr reqStartSqIdx = {};
    MultiFlagSqPtr reqEndSqIdx   = {};
};

struct FastArbiter8 {
    uint8_t pendingMask = 0, pendingMask_next = 0;
    uint8_t rrGrantMask = 0, rrGrantMask_next = 0;
    void reset() { pendingMask = pendingMask_next = 0; rrGrantMask = rrGrantMask_next = 0; }
    uint8_t evalComb(uint8_t valids, bool out_ready) {
        pendingMask_next = pendingMask;
        rrGrantMask_next = rrGrantMask;
        uint8_t rr_cand  = rrGrantMask & pendingMask;
        uint8_t rrSelOH  = static_cast<uint8_t>(rr_cand & (~rr_cand + 1U));
        uint8_t chosenOH = ((rrSelOH & valids) != 0) ? rrSelOH : static_cast<uint8_t>(valids & (~valids + 1U));
        if (out_ready && valids != 0) {
            pendingMask_next = static_cast<uint8_t>(valids & ~chosenOH);
            rrGrantMask_next = static_cast<uint8_t>(~(chosenOH | (chosenOH - 1U)));
        }
        return chosenOH;
    }
    void posedge() { pendingMask = pendingMask_next; rrGrantMask = rrGrantMask_next; }
};

struct TwoLevelRRArbiter16 {
    FastArbiter8 lowArb{}, highArb{};
    bool selLow = false, selLow_next = false;
    void reset() { lowArb.reset(); highArb.reset(); selLow = selLow_next = false; }
    int evalComb(uint16_t valids, bool out_ready) {
        selLow_next = selLow;
        uint8_t lv = static_cast<uint8_t>(valids & 0xFFU);
        uint8_t hv = static_cast<uint8_t>((valids >> 8) & 0xFFU);
        bool low_v  = (lv != 0);
        bool high_v = (hv != 0);
        bool finalSelLow = (low_v && high_v && selLow) || (low_v && !high_v);
        uint8_t l_oh = lowArb.evalComb(lv, out_ready && finalSelLow);
        uint8_t h_oh = highArb.evalComb(hv, out_ready && !finalSelLow);
        if (out_ready && (low_v || high_v)) {
            selLow_next = finalSelLow ? !high_v : low_v;
        }
        if (!(low_v || high_v)) return -1;
        uint16_t full_oh = finalSelLow ? static_cast<uint16_t>(l_oh) : static_cast<uint16_t>(static_cast<uint16_t>(h_oh) << 8);
        for (int i = 0; i < 16; ++i) if ((full_oh >> i) & 1U) return i;
        return -1;
    }
    void posedge() { lowArb.posedge(); highArb.posedge(); selLow = selLow_next; }
};

template <size_t Size, size_t AllocWidth, size_t FreeWidth, bool EnablePreAlloc = true>
struct MemFreeList {
    static_assert(Size % FreeWidth == 0, "Size must be divisible by FreeWidth");
    using Ptr = CircularQueuePtr<Size>;

    std::array<uint8_t, Size> list{};
    Ptr headPtr{false, 0};
    Ptr tailPtr{true, 0};
    uint32_t freeSlotCnt = static_cast<uint32_t>(Size);
    std::array<bool, Size> freeMask{};
    std::array<bool, FreeWidth> freeReq{};
    std::array<uint8_t, FreeWidth> freeSlotIdx{};
    std::array<bool, AllocWidth> canAllocReg{};
    std::array<uint8_t, AllocWidth> allocSlotReg{};

    std::array<uint8_t, Size> list_next{};
    Ptr headPtr_next{false, 0};
    Ptr tailPtr_next{true, 0};
    uint32_t freeSlotCnt_next = static_cast<uint32_t>(Size);
    std::array<bool, Size> freeMask_next{};
    std::array<bool, FreeWidth> freeReq_next{};
    std::array<uint8_t, FreeWidth> freeSlotIdx_next{};
    std::array<bool, AllocWidth> canAllocReg_next{};
    std::array<uint8_t, AllocWidth> allocSlotReg_next{};

    void reset() {
        for (size_t i = 0; i < Size; ++i) list[i] = static_cast<uint8_t>(i);
        headPtr = Ptr(false, 0);
        tailPtr = Ptr(true, 0);
        freeSlotCnt = static_cast<uint32_t>(Size);
        freeMask.fill(false);
        freeReq.fill(false);
        freeSlotIdx.fill(0);
        canAllocReg.fill(true);
        for (size_t i = 0; i < AllocWidth; ++i) allocSlotReg[i] = static_cast<uint8_t>(i);

        list_next = list;
        headPtr_next = headPtr;
        tailPtr_next = tailPtr;
        freeSlotCnt_next = freeSlotCnt;
        freeMask_next = freeMask;
        freeReq_next = freeReq;
        freeSlotIdx_next = freeSlotIdx;
        canAllocReg_next = canAllocReg;
        allocSlotReg_next = allocSlotReg;
    }

    [[nodiscard]] bool canAlloc(size_t offset) const noexcept {
        if constexpr (EnablePreAlloc) {
            return canAllocReg[offset];
        } else {
            return (headPtr + static_cast<uint32_t>(offset)) < tailPtr;
        }
    }
    [[nodiscard]] uint8_t allocateSlot(size_t offset) const noexcept {
        if constexpr (EnablePreAlloc) {
            return allocSlotReg[offset];
        } else {
            return list[(headPtr + static_cast<uint32_t>(offset)).value];
        }
    }
    [[nodiscard]] bool empty() const noexcept {
        return freeSlotCnt == 0;
    }

    void evalComb(uint8_t numAllocate, const std::array<bool, Size>& free_in) {
        list_next = list;
        std::array<bool, Size> freeSelMask{};
        uint8_t numFree = 0;
        for (size_t fp = 0; fp < FreeWidth; ++fp) {
            if (freeReq[fp]) {
                Ptr enqPtr = tailPtr + numFree;
                list_next[enqPtr.value] = freeSlotIdx[fp];
                freeSelMask[freeSlotIdx[fp]] = true;
                ++numFree;
            }
        }
        tailPtr_next = (numFree > 0) ? (tailPtr + numFree) : tailPtr;

        for (size_t i = 0; i < Size; ++i) {
            freeMask_next[i] = (free_in[i] || freeMask[i]) && !freeSelMask[i];
        }

        for (size_t rem = 0; rem < FreeWidth; ++rem) {
            freeReq_next[rem] = false;
            freeSlotIdx_next[rem] = freeSlotIdx[rem];
            for (size_t k = 0; k < Size / FreeWidth; ++k) {
                size_t idx = k * FreeWidth + rem;
                if (freeMask[idx] && !freeSelMask[idx]) {
                    freeReq_next[rem] = true;
                    freeSlotIdx_next[rem] = static_cast<uint8_t>(idx);
                    break;
                }
            }
        }

        headPtr_next = (numAllocate > 0) ? (headPtr + numAllocate) : headPtr;
        freeSlotCnt_next = freeSlotCnt + numFree - numAllocate;

        for (size_t a = 0; a < AllocWidth; ++a) {
            Ptr deqPtr = headPtr + static_cast<uint32_t>(numAllocate + a);
            canAllocReg_next[a] = (deqPtr < tailPtr);
            allocSlotReg_next[a] = list[deqPtr.value];
        }
    }

    void posedge() {
        list = list_next;
        headPtr = headPtr_next;
        tailPtr = tailPtr_next;
        freeSlotCnt = freeSlotCnt_next;
        freeMask = freeMask_next;
        freeReq = freeReq_next;
        freeSlotIdx = freeSlotIdx_next;
        canAllocReg = canAllocReg_next;
        allocSlotReg = allocSlotReg_next;
    }
};

struct EnterSbufferQueue2 {
    using Ptr = CircularQueuePtr<2>;
    std::array<SbufferWriteReq, 2> entries{};
    std::array<bool, 2> deq_move_flag{true, true};
    std::array<bool, 2> allocated{};
    Ptr enqPtr{false, 0};
    Ptr deqPtr{false, 0};

    std::array<SbufferWriteReq, 2> entries_next{};
    std::array<bool, 2> deq_move_flag_next{true, true};
    std::array<bool, 2> allocated_next{};
    Ptr enqPtr_next{false, 0};
    Ptr deqPtr_next{false, 0};

    void reset() {
        entries = {};
        deq_move_flag = {true, true};
        allocated.fill(false);
        enqPtr = Ptr(false, 0);
        deqPtr = Ptr(false, 0);
        entries_next = entries;
        deq_move_flag_next = deq_move_flag;
        allocated_next = allocated;
        enqPtr_next = enqPtr;
        deqPtr_next = deqPtr;
    }

    [[nodiscard]] bool empty() const noexcept { return (enqPtr == deqPtr); }

    void evalComb(const std::array<SbufferWriteReq, 2>& enq_in,
                  const std::array<bool, 2>& enq_deq_move,
                  const std::array<bool, 2>& sbuf_ready,
                  std::array<bool, 2>& enq_ready,
                  std::array<bool, 2>& enq_fire_out,
                  std::array<SbufferWriteReq, 2>& sbuf_out,
                  uint8_t& enq_fire_cnt,
                  uint8_t& deq_move_cnt,
                  bool& deq_move_p0) {
        entries_next = entries;
        deq_move_flag_next = deq_move_flag;
        allocated_next = allocated;
        enq_fire_out = {false, false};

        // Drive toSbuffer outputs from deqPtr + 0, deqPtr + 1
        std::array<bool, 2> to_sbuf_fire{};
        uint8_t do_deq = 0;
        uint8_t do_ptr_move = 0;
        for (int i = 0; i < 2; ++i) {
            Ptr dp = deqPtr + i;
            sbuf_out[i] = entries[dp.value];
            sbuf_out[i].valid = allocated[dp.value];
            to_sbuf_fire[i] = sbuf_out[i].valid && sbuf_ready[i];
            if (to_sbuf_fire[i]) {
                ++do_deq;
                if (deq_move_flag[dp.value]) ++do_ptr_move;
            }
        }
        deq_move_cnt = do_ptr_move;
        deq_move_p0  = to_sbuf_fire[0] && deq_move_flag[deqPtr.value];

        // deqSameCycle per physical slot 0..1
        std::array<bool, 2> deq_same{};
        for (int slot = 0; slot < 2; ++slot) {
            for (int j = 0; j < 2; ++j) {
                if ((deqPtr + j).value == static_cast<uint8_t>(slot) && to_sbuf_fire[j])
                    deq_same[slot] = true;
            }
        }

        for (int i = 0; i < 2; ++i) {
            uint8_t eslot = (enqPtr + i).value;
            bool slot_rdy = !allocated[eslot] || deq_same[eslot];
            enq_ready[i] = (i == 0) ? slot_rdy : (slot_rdy && enq_ready[0]);
        }

        uint8_t do_enq = 0;
        std::array<bool, 2> enq_set{};
        for (int i = 0; i < 2; ++i) {
            if (enq_in[i].valid && enq_ready[i]) {
                uint8_t eslot = (enqPtr + i).value;
                entries_next[eslot] = enq_in[i];
                deq_move_flag_next[eslot] = enq_deq_move[i];
                enq_set[eslot] = true;
                enq_fire_out[i] = true;
                ++do_enq;
            }
        }
        enq_fire_cnt = do_enq;

        for (int slot = 0; slot < 2; ++slot) {
            if (enq_set[slot]) allocated_next[slot] = true;
            else if (deq_same[slot]) allocated_next[slot] = false;
        }

        enqPtr_next = enqPtr + do_enq;
        deqPtr_next = deqPtr + do_deq;
    }

    void posedge() {
        entries = entries_next;
        deq_move_flag = deq_move_flag_next;
        allocated = allocated_next;
        enqPtr = enqPtr_next;
        deqPtr = deqPtr_next;
    }
};

struct LqWriteBundle {
    bool           valid           = false;
    RobPtr352      robIdx          = {};
    uint8_t        uopIdx          = 0;
    LqPtr120       lqIdx           = {};
    MultiFlagSqPtr sqIdx           = {};
    FtqPtr64       ftqPtr          = {};
    uint8_t        ftqOffset       = 0;
    uint64_t       fuType          = 0;
    uint16_t       fuOpType        = 0;
    uint8_t        pdest           = 0;
    bool           rfWen           = false;
    bool           fpWen           = false;
    bool           vecWen          = false;
    bool           v0Wen           = false;
    bool           vlWen           = false;
    bool           loadWaitBit     = false;
    bool           loadWaitStrict  = false;
    RobPtr352      waitForRobIdx   = {};
    uint8_t        ssid            = 0;
    bool           storeSetHit     = false;
    bool           isRVC           = false;
    uint32_t       exceptionVec    = 0;
    uint64_t       vaddr           = 0;
    uint64_t       fullva          = 0;
    uint64_t       paddr           = 0;
    uint64_t       gpaddr          = 0;
    uint16_t       mask            = 0;
    bool           isvec           = false;
    bool           is128bit        = false;
    uint8_t        elemIdx         = 0;
    uint8_t        alignedType     = 0;
    uint8_t        mbIndex         = 0;
    uint8_t        reg_offset      = 0;
    uint8_t        elemIdxInsideVd = 0;
    bool           usSecondInv     = false;
    bool           vecActive       = true;
    uint8_t        vpu_vstart      = 0;
    uint8_t        vpu_veew        = 0;
    bool           isLoadReplay    = false;
    uint8_t        schedIndex      = 0;
    bool           updateAddrValid = false;
    bool           hasException    = false;
    bool           handledByMSHR   = false;

    // Replay info (rep_info)
    bool           rep_need_rep    = false;
    uint16_t       rep_cause       = 0; // 13-bit LoadReplayCause bitmap
    bool           rep_mmioOrNc    = false;
    bool           rep_nonCacheable = false;
    bool           memBackTypeMM   = true;
    uint8_t        rep_mshr_id     = 0;
    uint8_t        rep_tlb_id      = 0;
    bool           rep_tlb_full    = false;
    MultiFlagSqPtr rep_data_inv_sq_idx = {};
    MultiFlagSqPtr rep_addr_inv_sq_idx = {};
};

struct LoadReplayIssueReq {
    bool           valid          = false;
    bool           ready          = false;
    bool           hiPrio         = false; // true if C_DM or C_UNCACHE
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
    uint64_t       vaddr          = 0;
    uint8_t        size           = 0; // 0=1B, 1=2B, 2=4B, 3=8B
    uint16_t       mask           = 0;
    uint8_t        mshrId         = 0;
    uint8_t        replayQueueIdx = 0;
    uint16_t       cause          = 0;
    bool           forwardDChannel = false;
    bool           uncacheReplay  = false;
    bool           ncReplay       = false;
    bool           isvec          = false;
    uint8_t        elemIdx        = 0;
    uint8_t        mbIndex        = 0;
    uint8_t        reg_offset     = 0;
    uint8_t        elemIdxInsideVd = 0;
    bool           usSecondInv    = false;
    bool           vecActive      = true;
    uint8_t        vpu_vstart     = 0;
    uint8_t        vpu_veew       = 0;
};

struct UnalignQueueReqBundle {
    bool           valid  = false;
    bool           ready  = true;
    MultiFlagSqPtr sqIdx  = {};
    uint64_t       paddr  = 0;
    RobPtr352      robIdx = {};
};

struct StoreAddrInBundle {
    bool           valid         = false; // S1 fire
    RobPtr352      robIdx        = {};
    uint8_t        uopIdx        = 0;
    MultiFlagSqPtr sqIdx         = {};
    FtqPtr64       ftqPtr        = {};
    uint8_t        ftqOffset     = 0;
    bool           isRVC         = false;
    uint16_t       fuOpType      = 0;
    uint64_t       vaddr         = 0;
    uint64_t       paddr         = 0;
    uint64_t       gpaddr        = 0;
    uint8_t        size          = 0; // 0=1B, 1=2B, 2=4B, 3=8B
    uint16_t       mask          = 0;
    bool           miss          = false; // S1 !feedBackHit
    bool           hasException  = false;
    uint32_t       exceptionVec  = 0;
    bool           wlineflag     = false;
    bool           isUnalign     = false;
    bool           cross16Byte   = false;
    bool           isLastRequest = true;
    bool           isVec         = false;
};

struct StoreAddrInReBundle {
    bool           valid         = false; // S2 fire & !s1_tlbMiss
    MultiFlagSqPtr sqIdx         = {};
    uint64_t       paddr         = 0;
    bool           mmio          = false;
    bool           nc            = false;
    bool           memBackTypeMM = true;
    bool           af            = false; // PMP access fault in S2
    bool           hasException  = false;
    bool           isUnalign     = false;
    bool           cross16Byte   = false;
    bool           isLastRequest = true;
};

struct StoreDataInBundle {
    bool           valid    = false; // STD S0 fire
    MultiFlagSqPtr sqIdx    = {};
    uint16_t       fuOpType = 0;
    uint64_t       data     = 0;
    uint64_t       data_hi  = 0;
};

struct SqForwardQueryIO {
    // S0 inputs
    bool           s0_valid          = false;
    uint64_t       s0_vaddr          = 0;
    uint8_t        s0_size           = 0;
    MultiFlagSqPtr s0_sqIdx          = {};
    bool           s0_loadWaitBit    = false;
    bool           s0_loadWaitStrict = false;
    RobPtr352      s0_waitForRobIdx  = {};

    // S1 inputs
    bool           s1_kill           = false;
    uint64_t       s1_paddr          = 0; // full paddr

    // S2 outputs
    bool           s2_valid          = false;
    uint16_t       s2_forwardMask    = 0;
    std::array<uint8_t, 16> s2_forwardData = {};
    bool           s2_addrInvalid_valid = false;
    MultiFlagSqPtr s2_addrInvalid_sqIdx = {};
    bool           s2_dataInvalid_valid = false;
    MultiFlagSqPtr s2_dataInvalid_sqIdx = {};
    bool           s2_forwardInvalid    = false;
    bool           s2_matchInvalid      = false;
};

struct UncacheBypassQueryIO {
    bool           s0_valid  = false;
    LqPtr120       s0_lqIdx  = {};
    bool           s1_kill   = false;
    bool           s1_valid  = false;
    uint64_t       s1_paddr  = 0;

    bool           s2_valid  = false;
    uint64_t       s2_data   = 0;
    bool           s2_nderr  = false;
};

struct RollbackOutBundle {
    bool      valid        = false;
    RobPtr352 robIdx       = {};
    FtqPtr64  ftqIdx       = {};
    uint8_t   ftqOffset    = 0;
    uint8_t   level        = 0; // 0 = flushAfter, 1 = flushItself
    bool      isRVC        = false;
    FtqPtr64  stFtqIdx     = {};
    uint8_t   stFtqOffset  = 0;
    bool      stIsRVC      = false;
};

struct MmioStoreWbBundle {
    bool           valid    = false;
    bool           ready    = false;
    RobPtr352      robIdx   = {};
    MultiFlagSqPtr sqIdx    = {};
    uint64_t       paddr    = 0;
    uint64_t       vaddr    = 0;
    bool           isMMIO   = true;
    bool           isNCIO   = false;
    bool           isRVC    = false;
    bool           nderr    = false;
    bool           hwerr    = false;
};

// ============================================================================
// LSQ: 1:1 Hardware Implementation of LsqWrapper
//   - VirtualLoadQueue (120)
//   - LoadQueueRAR (96)
//   - LoadQueueRAW (56)
//   - LoadQueueReplay (120, s0->s1->s2)
//   - LoadQueueUncache (4)
//   - VirtualStoreQueue (128) + PhysicalStoreQueue (64) + EnterSbufferQueue (2)
// ============================================================================
class LSQ {
public:
    static constexpr size_t VirtualLoadQueueSize   = 120;
    static constexpr size_t LoadQueueRARSize       = 96;
    static constexpr size_t LoadQueueRAWSize       = 56;
    static constexpr size_t LoadQueueReplaySize    = 120;
    static constexpr size_t LoadQueueUncacheSize   = 16;
    static constexpr size_t StoreQueueSize         = 128; // VirtualStoreQueue
    static constexpr size_t StoreQueuePhysicalSize = 64;  // PhysicalStoreQueue

    using VlqPtr = CircularQueuePtr<VirtualLoadQueueSize>;
    using SqPtr  = CircularQueuePtr<StoreQueuePhysicalSize>;

    struct IO {
        // Redirect (already 1-cycle registered at MemBlock top!)
        RedirectMemBundle redirect = {};
        RobPtr352         rob_pendingPtr = {};
        std::array<FeedbackToLsqBundle, 2> ldvecFeedback = {};
        std::array<FeedbackToLsqBundle, 2> stvecFeedback = {};

        // Dispatch enqueue (8-wide)
        std::array<LsqEnqReqSlot, 8> enq_req = {};
        bool                         enq_canAccept = true;
        std::array<LqPtr120, 8>       enq_resp_lqIdx = {};
        std::array<MultiFlagSqPtr, 8> enq_resp_sqIdx = {};

        // To LsqEnqCtrl (in OOO CtrlBlock)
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

        LqPtr120       lqDeqPtr            = {};
        MultiFlagSqPtr sqDeqPtr            = {};
        MultiFlagSqPtr issuePtrExt         = {}; // stAddrReadySqPtr

        // LoadUnit x3 S3 writeback into LSQ (VLQ, LQR, LQUncache)
        std::array<LqWriteBundle, 3> ldin = {};
        std::array<bool, 3>          ldin_ready = {true, true, true};

        // LoadQueueRAR & LoadQueueRAW queries from LoadUnit S1/S2
        struct LdViolationQuery {
            bool           s1_valid           = false;
            LqPtr120       s1_lqIdx           = {};
            MultiFlagSqPtr s1_sqIdx           = {};
            RobPtr352      s1_robIdx          = {};
            FtqPtr64       s1_ftqPtr          = {};
            uint8_t        s1_ftqOffset       = 0;
            bool           s1_isRVC           = false;
            uint64_t       s1_paddr           = 0;
            uint16_t       s1_mask            = 0;
            bool           s2_kill            = false;
            bool           s2_valid           = false; // nukeQueryReqValid in S2
            bool           s2_is_nc           = false; // enq.bits.nc in S2
            bool           s2_data_valid      = true;  // enq.bits.dataValid in S2
            bool           s3_revoke_last     = false; // S3 revokeLastCycle
            bool           s3_revoke_last_last = false; // S3 revokeLastLastCycle
            bool           s2_rar_nack        = false;
            bool           s2_raw_nack        = false;
            bool           s2_ld_ld_viol      = false;
        };
        std::array<LdViolationQuery, 3> ld_viol_query = {};

        // Replay output from LoadQueueReplay (S2) to LoadUnit x3 (S0)
        std::array<LoadReplayIssueReq, 3> replay_out = {};


        // Store pipelines (STA x2 S1 & S2, STD x2 S0, UnalignQueue x2 S1)
        std::array<StoreAddrInBundle, 2>     storeAddrIn     = {};
        std::array<StoreAddrInReBundle, 2>   storeAddrInRe   = {};
        std::array<UnalignQueueReqBundle, 2> unalignQueueReq = {};
        std::array<StoreDataInBundle, 2>     storeDataIn     = {};

        // Store-to-Load Forwarding (S0..S2) & Uncache Load Bypass (S0..S2)
        std::array<SqForwardQueryIO, 3>     forward = {};
        std::array<UncacheBypassQueryIO, 3> bypass  = {};

        // Wakeups into LoadQueueReplay
        std::array<bool, 4>            ooo_wakeupToLRQ_valid = {};
        std::array<MultiFlagSqPtr, 4>  ooo_wakeupToLRQ_sqIdx = {};
        std::array<bool, 4>            ooo_wakeupToLRQ_og1Cancel = {};
        std::array<bool, 2>             loadWakeup_valid  = {};
        std::array<uint8_t, 2>          loadWakeup_mshrId = {};
        std::array<L2ToL1HintBundle, 2> l2_hint           = {};
        bool                            tlb_hint_valid    = false;
        uint8_t                tlb_hint_id       = 0;
        bool                   tlb_hint_full     = false;

        // DCache release notification (for LoadQueueRAR)
        bool     release_valid = false;
        uint64_t release_paddr = 0;

        // SBuffer write interface (2-wide)
        std::array<SbufferWriteReq, 2> sbuffer_req = {};
        std::array<bool, 2>            sbuffer_ready = {};
        bool                           sbuffer_empty = true;
        bool                           flushSbuffer_valid = false;
        bool                           force_write = false;
        bool                           physicalStoreQueueFull = false;

        // CMO (Zicbom) interface to DCache (LSQWrapper.scala:219-220)
        bool     cmo_req_valid    = false;
        bool     cmo_req_ready    = false;
        uint8_t  cmo_req_opcode   = 0;
        uint64_t cmo_req_address  = 0;
        bool     cmo_resp_valid   = false;
        bool     cmo_resp_ready   = false;
        bool     cmo_resp_denied  = false;
        bool     cmo_resp_corrupt = false;
        bool     cmo_inval_event_valid = false;
        uint64_t cmo_inval_event_paddr = 0;

        // Uncache bus interface (to MemBlock uncacheState arbiter / UncacheSubsystem)
        bool             uncache_req_valid = false;
        bool             uncache_req_ready = false;
        UncacheWordReq   uncache_req_bits  = {};
        bool             uncache_resp_valid = false;
        bool             uncache_resp_ready = true;
        UncacheWordResp  uncache_resp_bits  = {};
        bool             uncache_idResp_valid = false;
        UncacheIdResp    uncache_idResp_bits  = {};
        bool             uncacheOutstanding   = false;

        // MMIO Store writeback to ROB (via StoreUnit 0 sqStoutLatch)
        MmioStoreWbBundle mmioStout = {};

        // Rollback outputs (RAW violation / NACK) + MDP train + ExceptionInfoGen inputs
        std::array<RollbackOutBundle, 2> nuke_rollback = {};
        RollbackOutBundle                nack_rollback = {};
        MdpTrainBundle                   mdpTrain      = {};
        MemExceptionInfoBundle           stExcpInfo    = {};
        MemExceptionInfoBundle           ldExcpInfo    = {};

        // Status flags
        bool lqFull    = false;
        bool sqFull    = false;
        bool lqEmpty   = true;
        bool sqEmpty   = true;
        bool mmioBusy  = false;
    } io;

    LSQ();
    ~LSQ() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Legacy compatibility helpers
    [[nodiscard]] bool canAccept() const noexcept { return io.enq_canAccept; }
    [[nodiscard]] int getVlqCount() const noexcept { return legacy_vlq_count_; }
    [[nodiscard]] int getSqCount() const noexcept { return legacy_sq_count_; }
    bool allocLoad(uint16_t rob_idx, uint8_t pdest, uint16_t& vlq_idx);
    bool allocStore(uint16_t rob_idx, uint16_t& sq_idx);
    void rollback();
    void flush();

private:
    bool in_reset_ = true;
    int  legacy_vlq_count_ = 0;
    int  legacy_sq_count_  = 0;

    template <size_t Size>
    struct DirtyBitset {
        static constexpr size_t Words = (Size + 63U) / 64U;
        std::array<uint64_t, Words> words{};

        void reset() noexcept { words.fill(0); }

        void mark(size_t idx) noexcept {
            if (idx < Size) {
                words[idx >> 6U] |= (1ULL << (idx & 63U));
            }
        }

        template <typename EntryT>
        void rollback(std::array<EntryT, Size>& next,
                      const std::array<EntryT, Size>& cur) noexcept {
            for (size_t w = 0; w < Words; ++w) {
                uint64_t m = words[w];
                if (m == 0) continue;
                words[w] = 0;
                const size_t base = w << 6U;
                do {
                    const unsigned bit = static_cast<unsigned>(std::countr_zero(m));
                    const size_t idx = base + bit;
                    next[idx] = cur[idx];
                    m &= (m - 1U);
                } while (m != 0);
            }
        }

        template <typename EntryT>
        void commit(std::array<EntryT, Size>& cur,
                    const std::array<EntryT, Size>& next) noexcept {
            for (size_t w = 0; w < Words; ++w) {
                uint64_t m = words[w];
                if (m == 0) continue;
                words[w] = 0;
                const size_t base = w << 6U;
                do {
                    const unsigned bit = static_cast<unsigned>(std::countr_zero(m));
                    const size_t idx = base + bit;
                    cur[idx] = next[idx];
                    m &= (m - 1U);
                } while (m != 0);
            }
        }
    };

    // ------------------------------------------------------------------------
    // 1. VirtualLoadQueue (120 entries)
    // ------------------------------------------------------------------------
    struct VlqEntry {
        bool      allocated = false;
        bool      committed = false;
        bool      isvec     = false;
        uint8_t   uopIdx    = 0;
        RobPtr352 robIdx    = {};
    };
    std::array<VlqEntry, VirtualLoadQueueSize> vlq_{}, vlq_next_{};
    DirtyBitset<VirtualLoadQueueSize> vlq_dirty_{};
    LqPtr120 vlq_enqPtr_{}, vlq_enqPtr_next_{};
    LqPtr120 vlq_deqPtr_{}, vlq_deqPtr_next_{};
    uint8_t  vlq_lastCommitCount_ = 0, vlq_lastCommitCount_next_ = 0;
    uint8_t  vlq_lqDeq_bits_reg_  = 0, vlq_lqDeq_bits_next_      = 0;
    bool     vlq_lqDeq_valid_reg_ = false, vlq_lqDeq_valid_next_ = false;
    RedirectMemBundle vlq_lastRedir_{}, vlq_lastRedir_next_{};
    RedirectMemBundle vlq_lastLastRedir_{}, vlq_lastLastRedir_next_{};
    std::array<bool, VirtualLoadQueueSize> vlq_lastNeedCancel_{}, vlq_lastNeedCancel_next_{};
    uint8_t  vlq_lastEnqCancel_ = 0,         vlq_lastEnqCancel_next_ = 0;
    uint8_t  vlq_redirectCancelCount_ = 0,   vlq_redirectCancelCount_next_ = 0;
    bool     vlq_lqRedir_valid_reg_ = false, vlq_lqRedir_valid_next_ = false;
    LqPtr120 vlq_lqRedir_bits_reg_{},        vlq_lqRedir_bits_next_{};
    bool     vlq_recoverStall_reg_  = false, vlq_recoverStall_next_  = false;
    bool     vlq_empty_reg_         = true,  vlq_empty_next_         = true;

    // ------------------------------------------------------------------------
    // 2. LoadQueueRAR (96 entries) & LoadQueueRAW (56 entries)
    // ------------------------------------------------------------------------
    struct RarEntry {
        bool      allocated = false;
        bool      released  = false;
        LqPtr120  lqIdx     = {};
        RobPtr352 robIdx    = {};
        uint16_t  ppaddr    = 0;
    };
    std::array<RarEntry, LoadQueueRARSize> rar_{}, rar_next_{};
    DirtyBitset<LoadQueueRARSize> rar_dirty_{};
    MemFreeList<LoadQueueRARSize, 3, 4, false> rar_freelist_{};
    bool     rar_rel_d1_valid_ = false, rar_rel_d1_valid_next_ = false;
    bool     rar_rel_d2_valid_ = false, rar_rel_d2_valid_next_ = false;
    uint64_t rar_rel_d1_paddr_ = 0,     rar_rel_d1_paddr_next_ = 0;
    std::array<bool, LoadQueueRARSize> rar_rel_set_mask_{}, rar_rel_set_mask_next_{};

    struct RawEntry {
        bool           allocated = false;
        bool           datavalid = false;
        LqPtr120       lqIdx     = {};
        MultiFlagSqPtr sqIdx     = {};
        RobPtr352      robIdx    = {};
        FtqPtr64       ftqPtr    = {};
        uint8_t        ftqOffset = 0;
        bool           isRVC     = false;
        uint64_t       paddr     = 0;
        uint16_t       mask      = 0;
    };
    std::array<RawEntry, LoadQueueRAWSize> raw_{}, raw_next_{};
    DirtyBitset<LoadQueueRAWSize> raw_dirty_{};
    MemFreeList<LoadQueueRAWSize, 3, 4, true> raw_freelist_{};
    // Exact 3-stage RAW rollback pipe (TotalSelectCycles = 3: store S1 -> s1 -> s2 -> s3)
    std::array<RollbackOutBundle, 2> raw_rb_s1_{}, raw_rb_s1_next_{};
    std::array<RollbackOutBundle, 2> raw_rb_s2_{}, raw_rb_s2_next_{};
    std::array<RollbackOutBundle, 2> raw_rb_s3_{}, raw_rb_s3_next_{};
    std::array<IO::LdViolationQuery, 3> viol_s2_reg_{}, viol_s2_next_{};
    std::array<bool, 3>    rar_last_acc_{},  rar_last_acc_next_{};
    std::array<uint8_t, 3> rar_last_idx_{},  rar_last_idx_next_{};
    std::array<bool, 3>    rar_last2_acc_{}, rar_last2_acc_next_{};
    std::array<uint8_t, 3> rar_last2_idx_{}, rar_last2_idx_next_{};
    std::array<bool, 3>    raw_last_acc_{},  raw_last_acc_next_{};
    std::array<uint8_t, 3> raw_last_idx_{},  raw_last_idx_next_{};
    std::array<bool, 3>    raw_last2_acc_{}, raw_last2_acc_next_{};
    std::array<uint8_t, 3> raw_last2_idx_{}, raw_last2_idx_next_{};

    // ------------------------------------------------------------------------
    // 3. LoadQueueReplay (120 entries, FreeList, s0 -> s1 -> s2)
    // ------------------------------------------------------------------------
    struct LqrEntry {
        bool           allocated      = false;
        bool           scheduled      = false;
        bool           blocking       = false;
        bool           strict         = false;
        bool           isNC           = false;
        uint16_t       cause          = 0;
        uint8_t        missMSHRId     = 0;
        uint8_t        tlbHintId      = 0;
        MultiFlagSqPtr blockSqIdx     = {};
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
        bool           dataInLastBeat = false;
        uint64_t       vaddr          = 0;
        uint16_t       mask           = 0;
        bool           isvec          = false;
        bool           is128bit       = false;
        uint8_t        elemIdx        = 0;
        uint8_t        alignedType    = 0;
        uint8_t        mbIndex        = 0;
        uint8_t        reg_offset     = 0;
        uint8_t        elemIdxInsideVd = 0;
        bool           usSecondInv    = false;
        bool           vecActive      = true;
        uint8_t        vpu_vstart     = 0;
        uint8_t        vpu_veew       = 0;
        uint64_t       enqSeq         = 0;
    };
    std::array<LqrEntry, LoadQueueReplaySize> lqr_{}, lqr_next_{};
    DirtyBitset<LoadQueueReplaySize> lqr_dirty_{};
    MemFreeList<LoadQueueReplaySize, 3, 4> lqr_freelist_{};
    uint64_t lqr_seq_ = 1, lqr_seq_next_ = 1;
    std::array<bool, 2> lqr_tlDLastValid_{}, lqr_tlDLastValid_next_{};
    std::array<uint8_t, 2> lqr_tlDLastMshrId_{}, lqr_tlDLastMshrId_next_{};

    struct LqrStage1 {
        bool    valid = false;
        uint8_t idx   = 0;
    };
    struct LqrStage2 {
        bool     valid = false;
        uint8_t  idx   = 0;
        LqrEntry entry = {};
    };
    std::array<LqrStage1, 3> lqr_s1_{}, lqr_s1_next_{};
    std::array<LqrStage2, 3> lqr_s2_{}, lqr_s2_next_{};
    std::array<uint8_t, 3>   lqr_coldCnt_{}, lqr_coldCnt_next_{};
    std::array<bool, 3>      lqr_lastReplay_{}, lqr_lastReplay_next_{};
    RedirectMemBundle        lqr_prevRedir_{}, lqr_prevRedir_next_{};

    // ------------------------------------------------------------------------
    // 4. LoadQueueUncache (4 entries: s1 -> s2_req -> UncacheEntry)
    // ------------------------------------------------------------------------
    struct LqUncacheEntry {
        bool      valid         = false;
        uint8_t   state         = 0; // 0=idle, 1=req, 2=resp, 3=wakeup, 4=wait
        bool      needFlushReg  = false;
        bool      slaveAccept   = false;
        uint8_t   sid           = 0;
        RobPtr352 robIdx        = {};
        LqPtr120  lqIdx         = {};
        uint16_t  fuOpType      = 0;
        uint64_t  vaddr         = 0;
        uint64_t  fullva        = 0;
        uint64_t  paddr         = 0;
        uint16_t  mask          = 0;
        bool      nc            = false;
        bool      memBackTypeMM = false;
        uint64_t  resp_data     = 0;
        bool      resp_nderr    = false;
    };
    std::array<LqUncacheEntry, LoadQueueUncacheSize> lqu_{}, lqu_next_{};
    MemFreeList<LoadQueueUncacheSize, 3, 4> lqu_freelist_{};
    TwoLevelRRArbiter16 lqu_nc_arb_{};
    struct LquEnqS2 {
        bool           valid     = false;
        FtqPtr64       ftqPtr    = {};
        uint8_t        ftqOffset = 0;
        bool           isRVC     = false;
        LqUncacheEntry entry     = {};
    };
    std::array<LquEnqS2, 3> lqu_s2_enq_{}, lqu_s2_enq_next_{};
    RollbackOutBundle lqu_nack_rb_reg_{}, lqu_nack_rb_next_{};
    RobPtr352 lqu_pendingPtr_reg_{}, lqu_pendingPtr_next_{};

    PipelineReg<UncacheWordReq> lqu_req_pipe_{};
    struct BypassS1 {
        bool     valid = false;
        uint64_t paddr = 0;
        uint64_t data  = 0;
        bool     nderr = false;
    };
    struct BypassS2 {
        bool     valid = false;
        uint64_t data  = 0;
        bool     nderr = false;
    };
    std::array<BypassS1, 3> bypass_s1_{}, bypass_s1_next_{};
    std::array<BypassS2, 3> bypass_s2_{}, bypass_s2_next_{};

    // ------------------------------------------------------------------------
    // 5. VirtualStoreQueue (128) & PhysicalStoreQueue (64) & EnterSbufferQueue (2)
    // ------------------------------------------------------------------------
    struct VsqEntry {
        bool           allocated   = false;
        bool           isVec       = false;
        bool           vecMbCommit = false;
        RobPtr352      robIdx      = {};
        uint8_t        uopIdx     = 0;
        uint8_t        reqNum     = 1;
        MultiFlagSqPtr endSqIdx   = {};
    };
    std::array<VsqEntry, StoreQueueSize> vsq_{}, vsq_next_{};
    DirtyBitset<StoreQueueSize> vsq_dirty_{};
    VsqPtr128      vsq_enqPtr_{}, vsq_enqPtr_next_{};
    VsqPtr128      vsq_deqPtr_{}, vsq_deqPtr_next_{};
    VsqPtr128      vsq_preCommitPtr_{}, vsq_preCommitPtr_next_{};
    MultiFlagSqPtr vsq_physEnqPtr_{}, vsq_physEnqPtr_next_{};
    MultiFlagSqPtr vsq_toPhysRetirePtr_{}, vsq_toPhysRetirePtr_next_{};
    RobPtr352      vsq_robHeadPtr_{}, vsq_robHeadPtr_next_{};
    uint8_t        vsq_state_ = 0, vsq_state_next_ = 0; // 0=idle, 1=waitRelease, 2=walk
    bool           vsq_allowEnq_reg_ = true, vsq_allowEnq_next_ = true;
    bool           vsq_redir_d1_ = false, vsq_redir_d1_next_ = false;
    bool           vsq_redir_d2_ = false, vsq_redir_d2_next_ = false;
    bool           vsq_redir_d3_ = false, vsq_redir_d3_next_ = false;
    RedirectMemBundle vsq_redirBits_reg_{}, vsq_redirBits_next_{};
    MultiFlagSqPtr vsq_redirPtr_reg_{}, vsq_redirPtr_next_{};
    bool           vsq_retireValid_reg_ = false, vsq_retireValid_next_ = false;
    uint8_t        vsq_retireNum_reg_   = 0,     vsq_retireNum_next_   = 0;
    bool           vsq_preCommitValid_reg_ = false, vsq_preCommitValid_next_ = false;
    MultiFlagSqPtr vsq_preCommitSqPtr_reg_{}, vsq_preCommitSqPtr_next_{};

    struct PsqEntry {
        bool      addrValid     = false;
        bool      dataValid     = false;
        bool      vecInactive   = false;
        bool      allValid      = false;
        bool      committed     = false;
        bool      waitStoreS2   = false;
        bool      hasException  = false;
        bool      mmio          = false;
        bool      nc            = false;
        bool      memBackTypeMM = true;
        bool      cross16Byte   = false;
        bool      isCbo         = false;
        uint8_t   cboType       = 0; // 0=clean, 1=flush, 2=inval, 3=zero
        RobPtr352 robIdx        = {};
        uint8_t   size          = 0;
        bool      isRVC         = false;
        uint64_t  vaddr         = 0;
        uint64_t  paddr         = 0;
        uint16_t  byteMask      = 0; // unshifted 16b mask (e.g. 0xFF for 8B)
        uint64_t  data_lo       = 0; // unshifted raw STD data
        uint64_t  data_hi       = 0;
    };
    std::array<PsqEntry, StoreQueuePhysicalSize> psq_{}, psq_next_{};
    DirtyBitset<StoreQueuePhysicalSize> psq_dirty_{};
    MultiFlagSqPtr psq_deqPtr_{}, psq_deqPtr_next_{};
    MultiFlagSqPtr psq_rdataPtr_{}, psq_rdataPtr_next_{};
    MultiFlagSqPtr psq_commitPtr_{}, psq_commitPtr_next_{};
    MultiFlagSqPtr psq_addrReadyPtr_{}, psq_addrReadyPtr_next_{};
    MultiFlagSqPtr psq_dataReadyPtr_{}, psq_dataReadyPtr_next_{};
    std::array<bool, StoreQueuePhysicalSize> psq_stAddrReadyVec_{}, psq_stAddrReadyVec_next_{};
    std::array<bool, StoreQueuePhysicalSize> psq_stDataReadyVec_{}, psq_stDataReadyVec_next_{};
    uint8_t        psq_virtValidCnt_reg_ = 0, psq_virtValidCnt_next_ = 0;
    bool           psq_forceWrite_reg_   = false, psq_forceWrite_next_ = false;

    // 1-cycle registered preCommit & redirect into PSQ
    bool           psq_preCommit_v_reg_ = false, psq_preCommit_v_next_ = false;
    MultiFlagSqPtr psq_preCommit_ptr_reg_{},     psq_preCommit_ptr_next_{};
    bool           psq_redir_d4_ = false,        psq_redir_d4_next_ = false;
    MultiFlagSqPtr psq_redirPtr_d4_{},           psq_redirPtr_d4_next_{};

    // EnterSbufferQueue (2 entries, 2-wide) + 1-cycle delayed deqPtrMove / sqDeq
    EnterSbufferQueue2 ensbuf_q_{};

    // UnalignQueue (SQUnalignQueueSize = 2: NewStoreQueue.scala:1386-1465)
    static constexpr size_t SQUnalignQueueSize = 2;
    using UqPtr2 = CircularQueuePtr<SQUnalignQueueSize>;
    struct UqEntry {
        uint64_t       paddrHigh = 0; // 4K-aligned tail paddr (paddr & ~0xFFFULL)
        MultiFlagSqPtr sqIdx     = {};
    };
    std::array<UqEntry, SQUnalignQueueSize> uq_{}, uq_next_{};
    std::array<bool, SQUnalignQueueSize>    uq_alloc_{}, uq_alloc_next_{};
    UqPtr2 uq_enqPtr_{false, 0}, uq_enqPtr_next_{false, 0};
    UqPtr2 uq_deqPtr_{false, 0}, uq_deqPtr_next_{false, 0};
    uint8_t psq_deqMove_d1_  = 0,     psq_deqMove_d1_next_  = 0;
    bool    psq_deqMove0_d1_ = false, psq_deqMove0_d1_next_ = false;
    bool    psq_sqDeq_v_reg_ = false, psq_sqDeq_v_next_ = false;
    uint8_t psq_sqDeq_b_reg_ = 0,     psq_sqDeq_b_next_ = 0;

    // Store MMIO & CBO state machines in PhysicalStoreQueue DeqModule (NewStoreQueue.scala:912-1080)
    uint8_t  st_unc_state_ = 0, st_unc_state_next_ = 0; // 0=idle, 1=sendReq, 2=waitResp, 3=writeback, 4=waitReqAck
    bool     st_unc_nderr_ = false, st_unc_nderr_next_ = false;
    uint8_t  cbo_state_    = 0, cbo_state_next_    = 0; // 0=idle, 1=writeZero, 2=flushSb, 3=sendReq, 4=waitResp, 5=writeback
    bool     st_has_hw_err_ = false, st_has_hw_err_next_ = false;
    bool     st_has_af_     = false, st_has_af_next_     = false;

    // ForwardModule S0 -> S1 -> S2 registers (3 load pipes)
    struct SqFwdS1 {
        bool           valid          = false;
        uint64_t       vaddr_hi       = 0; // vaddr >> 4
        uint8_t        loadStart      = 0;
        uint8_t        loadEnd        = 0;
        bool           loadWaitBit    = false;
        bool           loadWaitStrict = false;
        RobPtr352      waitForRobIdx  = {};
        MultiFlagSqPtr loadSqIdx      = {};
        bool           loadOutOfRange = false;
        uint64_t       ageMaskLow     = 0;
        uint64_t       ageMaskHigh    = 0;
    };
    struct SqFwdS2 {
        bool                    valid            = false;
        uint16_t                forwardMask      = 0;
        std::array<uint8_t, 16> forwardData      = {};
        bool                    addrInvalid_valid = false;
        MultiFlagSqPtr          addrInvalid_sqIdx = {};
        bool                    dataInvalid_valid = false;
        MultiFlagSqPtr          dataInvalid_sqIdx = {};
        bool                    forwardInvalid   = false;
        bool                    matchInvalid     = false;
    };
    std::array<SqFwdS1, 3> sq_fwd_s1_{}, sq_fwd_s1_next_{};
    std::array<SqFwdS2, 3> sq_fwd_s2_{}, sq_fwd_s2_next_{};

    // LsqWrapper uncache arbiter state + mmioBusy reg
    uint8_t lsq_unc_state_ = 0, lsq_unc_state_next_ = 0; // 0=s_idle, 1=s_load, 2=s_store
    bool    mmio_busy_reg_ = false, mmio_busy_next_ = false;
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::LSQ;
}

#endif // __CPU_KMHV3_MEM_LSQ_HH__
