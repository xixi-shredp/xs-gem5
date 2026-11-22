#ifndef __CPU_KMHV3_FRONTEND_IBUFFER_HH__
#define __CPU_KMHV3_FRONTEND_IBUFFER_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 RTL-accurate IBuffer + VTypeGen matching
 * rtl/src/main/scala/xiangshan/frontend/ibuffer/IBuffer.scala and
 * rtl/src/main/scala/xiangshan/backend/decode/VTypeGen.scala.
 *
 * Also preserves the legacy standalone queue API used by test_kmhv3_pipeline / sim_top.
 */
class IBuffer {
public:
    static constexpr size_t IBufferSize     = FrontendParams::IBufferSize; // 48
    static constexpr size_t NumWriteBank    = 4; // 4
    static constexpr size_t NumReadBank     = 8;  // 8
    static constexpr size_t ReadBankSize    = IBufferSize / NumReadBank;        // 6
    static constexpr size_t WriteBankSize   = IBufferSize / NumWriteBank;       // 12
    static constexpr size_t MaxDecodeWidth  = FrontendParams::DecodeWidth;      // 8
    static constexpr size_t EnqueueWidth    = FrontendParams::IBufferEnqueueWidth; // 36
    static constexpr size_t MaxBypassNum    = MaxDecodeWidth + NumWriteBank;    // 12
    static constexpr size_t EnqPtrDupNum    = 3;

    using Ptr       = CircularQueuePtr<IBufferSize>;
    using InBankPtr = CircularQueuePtr<ReadBankSize>;
    using BankPtr   = CircularQueuePtr<NumReadBank>;

    struct Instruction {
        uint64_t pc = 0;
        uint32_t raw_inst = 0;
        bool is_rvc = false;
        bool valid = false;
        uint64_t ftq_idx = 0;
        uint64_t ftq_start_pc = 0;
        bool pred_taken = false;
        uint64_t pred_target = 0;
        uint64_t fetch_cycle = 0;
        bool is_cross_block_rvi = false;
        uint64_t bpu_lookup_pc = 0;
        size_t ras_spec_sp = 0;
        size_t ras_spec_tosr = 0;
    };

    struct IBufEntry {
        uint32_t inst = 0;
        uint64_t pc = 0;
        uint16_t foldpc = 0;
        bool isRvc = false;
        bool predTaken = false;
        bool fixedTaken = false;
        FtqPtr ftqPtr{};
        uint8_t instrEndOffset = 0;
        uint8_t triggered = 0;
        bool isLastInFtqEntry = false;
    };

    struct IBufExceptionEntry {
        ExceptionType exceptionType{};
        bool exceptionCrossPage = false;
        bool isBackendException = false;
        bool hasSatpFlush = false;
    };

    struct IBufOutEntry {
        uint32_t inst = 0;
        uint64_t pc = 0;
        uint16_t foldpc = 0;
        bool isRvc = false;
        bool predTaken = false;
        bool fixedTaken = false;
        FtqPtr ftqPtr{};
        ExceptionType exceptionType{};
        bool exceptionCrossPage = false;
        bool isBackendException = false;
        bool hasSatpFlush = false;
        uint8_t triggered = 0;
        bool isLastInFtqEntry = false;
        uint8_t instrEndOffset = 0;
        VTypeVal vtype{};
        VTypeVal specvtype{};
    };

private:
    bool in_reset = true;

    // Legacy standalone ring buffer (kept strictly separated from RTL state)
    std::array<Instruction, IBufferSize> buffer{};
    Ptr head{};
    Ptr tail{};

    // 1:1 RTL state (_q / _d)
    std::array<IBufEntry, IBufferSize> ibuf_q{}, ibuf_d{};
    std::array<Valid<IBufOutEntry>, MaxDecodeWidth> outputEntries_q{}, outputEntries_d{};

    std::array<BankPtr, MaxDecodeWidth> deqBankPtrVec_q{}, deqBankPtrVec_d{};
    std::array<InBankPtr, NumReadBank> deqInBankPtr_q{}, deqInBankPtr_d{};
    std::array<Ptr, MaxDecodeWidth> deqPtrVec_q{}, deqPtrVec_d{};

    std::array<Ptr, EnqueueWidth> enqPtrVec_q{}, enqPtrVec_d{};
    std::array<Ptr, EnqPtrDupNum> enqPtrDup_q{}, enqPtrDup_d{};
    std::array<Ptr, EnqueueWidth> ifuAlignedEnqPtrVec_q{}, ifuAlignedEnqPtrVec_d{};

    bool allowEnq_q = true, allowEnq_d = true;

    Ptr firstExceptionIdx_q{}, firstExceptionIdx_d{};
    Valid<IBufExceptionEntry> firstException_q{}, firstException_d{};

    // VTypeGen state
    VTypeVal vtypeSpec_q{true, false, false, 0, 0}, vtypeSpec_d{true, false, false, 0, 0};
    VTypeVal vtypeArch_q{true, false, false, 0, 0}, vtypeArch_d{true, false, false, 0, 0};

    // 2-stage TopDown pipeline
    std::array<FrontendTopDownBundle, 2> topdownStages_q{}, topdownStages_d{};

    // Registered combinational outputs
    bool cur_in_ready = true;
    bool cur_full     = false;
    bool cur_empty    = true;

    static IBufOutEntry toIBufOutEntry(const IBufEntry& e, const IBufExceptionEntry& exc) noexcept;
    static bool isVsetInstr(uint32_t inst) noexcept;
    static VTypeVal evalVsetModule(uint32_t inst, bool is_vsetvli) noexcept;

public:
    IBuffer();
    ~IBuffer() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Phase 1: registered outputs (io.cfVec, io.stallReason, in_ready, full, empty)
    void evalOutputs(FrontendPortIO& io) noexcept;

    // Phase 2: enqueue from IFU + dequeue/bypass + VTypeGen + flush + TopDown
    void evalEnqDeq(const FrontendPortIO& io,
                    bool in_valid,
                    const FetchToIBufferBundle& in_bits,
                    bool io_flush,
                    const BackendRedirectTopdown& backend_topdown) noexcept;

    [[nodiscard]] bool getInReady() const noexcept { return cur_in_ready; }
    [[nodiscard]] bool getFull() const noexcept { return cur_full; }
    [[nodiscard]] bool getEmpty() const noexcept { return cur_empty; }
    [[nodiscard]] Ptr getRtlEnqPtr() const noexcept { return enqPtrDup_q[0]; }

    // Legacy standalone API
    [[nodiscard]] bool canAccept(size_t count = 1) const noexcept {
        return Ptr::hasFreeEntries(head, tail) >= count;
    }

    [[nodiscard]] size_t countEntries() const noexcept {
        return Ptr::distanceBetween(head, tail);
    }

    [[nodiscard]] bool isEmpty() const noexcept {
        return Ptr::isEmpty(head, tail);
    }

    bool push(const Instruction& inst);
    size_t pop(std::array<Instruction, MaxDecodeWidth>& out_insts, size_t max_count = MaxDecodeWidth);
    [[nodiscard]] bool peek(size_t offset, Instruction& out_inst) const noexcept {
        if (in_reset || offset >= countEntries()) return false;
        Ptr p = tail + static_cast<uint32_t>(offset);
        out_inst = buffer[p.value];
        return true;
    }
    [[nodiscard]] Instruction* getMutable(size_t offset) noexcept {
        if (in_reset || offset >= countEntries()) return nullptr;
        Ptr p = tail + static_cast<uint32_t>(offset);
        return &buffer[p.value];
    }
    void popCount(size_t count) noexcept {
        for (size_t i = 0; i < count && !isEmpty(); ++i) {
            buffer[tail.value].valid = false;
            tail = tail + 1;
        }
    }
    void flush();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::IBuffer;
}

#endif // __CPU_KMHV3_FRONTEND_IBUFFER_HH__
