#ifndef __CPU_KMHV3_PRIMITIVES_DECOUPLED_HH__
#define __CPU_KMHV3_PRIMITIVES_DECOUPLED_HH__

#include <cstdint>
#include <utility>

namespace gem5 {
namespace kmhv3 {

/**
 * Valid bundle representing unidirectional signal with valid strobe.
 */
template <typename T>
struct Valid {
    bool valid = false;
    T bits{};

    Valid() = default;
    Valid(bool v, T b) : valid(v), bits(std::move(b)) {}

    void clear() {
        valid = false;
        bits = T{};
    }
};

/**
 * Decoupled valid/ready handshake bundle.
 * Matches Chisel DecoupledIO.
 * Fire occurs if and only if valid && ready.
 */
template <typename T>
struct Decoupled {
    bool valid = false;
    bool ready = false;
    T bits{};

    Decoupled() = default;
    Decoupled(bool v, bool r, T b) : valid(v), ready(r), bits(std::move(b)) {}

    [[nodiscard]] bool fire() const noexcept {
        return valid && ready;
    }

    void clear() {
        valid = false;
        ready = false;
        bits = T{};
    }
};

/**
 * SkidBuffer (FullyRegistered RegisterSlice).
 * Exactly matches Chisel RegisterSlice.scala:22-125 (FullyRegistered).
 * 2-entry ping-pong buffer with 3-state FSM (s_empty, s_busy, s_full)
 * breaking all combinational paths in both forward (valid, bits) and
 * backward (ready) directions with 0-bubble cycles.
 */
template <typename T>
class SkidBuffer {
public:
    enum State {
        s_empty = 0,
        s_busy  = 1,
        s_full  = 2
    };

private:
    State state = s_empty;
    State next_state = s_empty;

    bool in_ready = true;
    bool next_in_ready = true;

    bool out_valid = false;
    bool next_out_valid = false;

    T out_payload{};
    T next_out_payload{};

    T payload_buf{};
    T next_payload_buf{};

public:
    SkidBuffer() = default;

    void reset() {
        state = s_empty;
        next_state = s_empty;
        in_ready = true;
        next_in_ready = true;
        out_valid = false;
        next_out_valid = false;
        out_payload = T{};
        next_out_payload = T{};
        payload_buf = T{};
        next_payload_buf = T{};
    }

    /**
     * Combinational evaluation phase.
     * Drives output ports and ready backpressure from registered state,
     * and computes next state transitions based on in.fire and out.fire.
     */
    void evalComb(Decoupled<T>& in, Decoupled<T>& out, bool flush = false) {
        // Output ports driven by registers
        out.valid = out_valid;
        out.bits = out_payload;
        in.ready = in_ready;

        bool in_fire = in.fire();
        bool out_fire = out.fire();

        next_state = state;
        next_in_ready = in_ready;
        next_out_valid = out_valid;
        next_out_payload = out_payload;
        next_payload_buf = payload_buf;

        if (flush) {
            next_in_ready = true;
            next_out_valid = false;
            next_state = s_empty;
        } else {
            switch (state) {
            case s_empty:
                if (in_fire) {
                    next_out_valid = true;
                    next_out_payload = in.bits;
                    next_state = s_busy;
                }
                break;
            case s_busy:
                if (in_fire && out_fire) {
                    next_out_payload = in.bits;
                } else if (!in_fire && out_fire) {
                    next_out_valid = false;
                    next_state = s_empty;
                } else if (in_fire && !out_fire) {
                    next_in_ready = false;
                    next_payload_buf = in.bits;
                    next_state = s_full;
                }
                break;
            case s_full:
                if (out_fire) {
                    next_in_ready = true;
                    next_out_payload = payload_buf;
                    next_state = s_busy;
                }
                break;
            }
        }
    }

    /**
     * Overload for const in bundle (updates out, sets next states, returns ready).
     */
    bool evalComb(const Decoupled<T>& in, Decoupled<T>& out, bool flush = false) {
        out.valid = out_valid;
        out.bits = out_payload;

        bool in_fire = in.valid && in_ready;
        bool out_fire = out_valid && out.ready;

        next_state = state;
        next_in_ready = in_ready;
        next_out_valid = out_valid;
        next_out_payload = out_payload;
        next_payload_buf = payload_buf;

        if (flush) {
            next_in_ready = true;
            next_out_valid = false;
            next_state = s_empty;
        } else {
            switch (state) {
            case s_empty:
                if (in_fire) {
                    next_out_valid = true;
                    next_out_payload = in.bits;
                    next_state = s_busy;
                }
                break;
            case s_busy:
                if (in_fire && out_fire) {
                    next_out_payload = in.bits;
                } else if (!in_fire && out_fire) {
                    next_out_valid = false;
                    next_state = s_empty;
                } else if (in_fire && !out_fire) {
                    next_in_ready = false;
                    next_payload_buf = in.bits;
                    next_state = s_full;
                }
                break;
            case s_full:
                if (out_fire) {
                    next_in_ready = true;
                    next_out_payload = payload_buf;
                    next_state = s_busy;
                }
                break;
            }
        }
        return in_ready;
    }

    /**
     * Sequential state update phase on rising clock edge.
     */
    void posedge() {
        state = next_state;
        in_ready = next_in_ready;
        out_valid = next_out_valid;
        out_payload = next_out_payload;
        payload_buf = next_payload_buf;
    }

    [[nodiscard]] State getState() const noexcept { return state; }
    [[nodiscard]] bool empty() const noexcept { return state == s_empty; }
    [[nodiscard]] bool busy() const noexcept { return state == s_busy; }
    [[nodiscard]] bool full() const noexcept { return state == s_full; }
    [[nodiscard]] bool ready() const noexcept { return in_ready; }
    [[nodiscard]] bool valid() const noexcept { return out_valid; }
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_PRIMITIVES_DECOUPLED_HH__
