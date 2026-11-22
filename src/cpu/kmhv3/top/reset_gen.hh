#ifndef __CPU_KMHV3_TOP_RESET_GEN_HH__
#define __CPU_KMHV3_TOP_RESET_GEN_HH__

#include <cstddef>
#include <cstdint>

namespace gem5 {
namespace kmhv3 {

/**
 * ResetGen synchronizer module.
 * Exactly matches Chisel ResetGen.scala:27-40 and ResetGen.sv:
 * Asynchronous assertion: when in_reset is true, immediately forces pipe_reset = 0x7 (3'b111).
 * Synchronous deassertion: when in_reset drops to false, pipe_reset shifts out over SYNC_NUM = 3 cycles.
 */
template <size_t SyncNum = 3>
class ResetGen {
    static_assert(SyncNum > 0 && SyncNum <= 32, "SyncNum must be between 1 and 32");

public:
    static constexpr uint32_t InitialMask = (1u << SyncNum) - 1u;

private:
    uint32_t pipe_reset = InitialMask;
    uint32_t next_pipe_reset = InitialMask;
    bool raw_reset = true;

public:
    ResetGen() = default;

    void reset() {
        pipe_reset = InitialMask;
        next_pipe_reset = InitialMask;
        raw_reset = true;
    }

    /**
     * Combinational evaluation phase.
     * Evaluates asynchronous assertion and computes next shift state.
     */
    void evalComb(bool in_reset) {
        if (in_reset) {
            // Asynchronous assertion: immediately asserts reset
            pipe_reset = InitialMask;
            next_pipe_reset = InitialMask;
            raw_reset = true;
        } else {
            // Synchronous shift preparation
            next_pipe_reset = (pipe_reset << 1u) & InitialMask;
            raw_reset = (pipe_reset >> (SyncNum - 1u)) & 1u;
        }
    }

    /**
     * Sequential state update phase on rising clock edge.
     */
    void posedge(bool in_reset) {
        if (in_reset) {
            pipe_reset = InitialMask;
        } else {
            pipe_reset = next_pipe_reset;
        }
        raw_reset = (pipe_reset >> (SyncNum - 1u)) & 1u;
    }

    [[nodiscard]] bool isReset() const noexcept {
        return raw_reset;
    }

    [[nodiscard]] bool getReset() const noexcept {
        return raw_reset;
    }

    [[nodiscard]] bool isAsserted() const noexcept {
        return raw_reset;
    }

    operator bool() const noexcept {
        return raw_reset;
    }

    [[nodiscard]] uint32_t getPipe() const noexcept {
        return pipe_reset;
    }
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_TOP_RESET_GEN_HH__
