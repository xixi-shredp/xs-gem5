#ifndef __CPU_KMHV3_PRIMITIVES_CIRCULAR_QUEUE_PTR_HH__
#define __CPU_KMHV3_PRIMITIVES_CIRCULAR_QUEUE_PTR_HH__

#include <cassert>
#include <cstdint>

namespace gem5 {
namespace kmhv3 {

constexpr size_t calc_bit_width(uint32_t x) {
    size_t w = 0;
    while (x > 0) {
        w++;
        x >>= 1;
    }
    return w;
}

/**
 * CircularQueuePtr template.
 * Exactly matches Chisel CircularQueuePtr.scala:27-75.
 * Pointer struct with inverted wrap-around flag 'flag' and counter 'value'.
 * Fully supports both power-of-2 and non-power-of-2 entry counts (e.g. 96, 120, 352).
 */
template <size_t Entries>
class CircularQueuePtr {
    static_assert(Entries > 0, "CircularQueuePtr requires Entries > 0");

public:
    static constexpr bool IsPow2 = (Entries & (Entries - 1)) == 0;
    static constexpr size_t Width = calc_bit_width(static_cast<uint32_t>(Entries - 1));

    bool flag = false;
    uint32_t value = 0;

    CircularQueuePtr() = default;
    CircularQueuePtr(bool f, uint32_t v) : flag(f), value(v) {
        assert(value < Entries);
    }

    void reset() {
        flag = false;
        value = 0;
    }

    CircularQueuePtr operator+(uint32_t v) const noexcept {
        CircularQueuePtr res;
        if constexpr (IsPow2) {
            uint32_t raw = ((flag ? 1u : 0u) << Width) | value;
            raw += v;
            res.flag = (raw >> Width) & 1u;
            res.value = raw & ((1u << Width) - 1u);
        } else {
            uint32_t total = value + v;
            uint32_t wraps = total / Entries;
            uint32_t rem = total % Entries;
            res.flag = (wraps & 1u) ? !flag : flag;
            res.value = rem;
        }
        return res;
    }

    CircularQueuePtr operator-(uint32_t v) const noexcept {
        if (v == 0) return *this;
        uint32_t mod_v = v % Entries;
        uint32_t wraps = v / Entries;
        CircularQueuePtr flipped = *this + (Entries - mod_v);
        CircularQueuePtr res;
        res.flag = (wraps & 1u) ? flipped.flag : !flipped.flag;
        res.value = flipped.value;
        return res;
    }

    CircularQueuePtr& operator++() noexcept {
        *this = *this + 1;
        return *this;
    }

    CircularQueuePtr operator++(int) noexcept {
        CircularQueuePtr tmp = *this;
        *this = *this + 1;
        return tmp;
    }

    CircularQueuePtr& operator--() noexcept {
        *this = *this - 1;
        return *this;
    }

    CircularQueuePtr operator--(int) noexcept {
        CircularQueuePtr tmp = *this;
        *this = *this - 1;
        return tmp;
    }

    CircularQueuePtr& operator+=(uint32_t v) noexcept {
        *this = *this + v;
        return *this;
    }

    CircularQueuePtr& operator-=(uint32_t v) noexcept {
        *this = *this - v;
        return *this;
    }

    bool operator==(const CircularQueuePtr& o) const noexcept {
        return flag == o.flag && value == o.value;
    }

    bool operator!=(const CircularQueuePtr& o) const noexcept {
        return !(*this == o);
    }

    bool operator>(const CircularQueuePtr& o) const noexcept {
        bool diff_flag = flag ^ o.flag;
        bool compare = value > o.value;
        return diff_flag ^ compare;
    }

    bool operator<(const CircularQueuePtr& o) const noexcept {
        bool diff_flag = flag ^ o.flag;
        bool compare = value < o.value;
        return diff_flag ^ compare;
    }

    bool operator>=(const CircularQueuePtr& o) const noexcept {
        bool diff_flag = flag ^ o.flag;
        bool compare = value >= o.value;
        return diff_flag ^ compare;
    }

    bool operator<=(const CircularQueuePtr& o) const noexcept {
        bool diff_flag = flag ^ o.flag;
        bool compare = value <= o.value;
        return diff_flag ^ compare;
    }

    // Static helper methods matching Chisel HasCircularQueuePtrHelper
    static bool isEmpty(const CircularQueuePtr& enq, const CircularQueuePtr& deq) noexcept {
        return enq == deq;
    }

    static bool isFull(const CircularQueuePtr& enq, const CircularQueuePtr& deq) noexcept {
        return (enq.flag != deq.flag) && (enq.value == deq.value);
    }

    static uint32_t distanceBetween(const CircularQueuePtr& enq, const CircularQueuePtr& deq) noexcept {
        return (enq.flag == deq.flag) ? (enq.value - deq.value) : (Entries + enq.value - deq.value);
    }

    static uint32_t hasFreeEntries(const CircularQueuePtr& enq, const CircularQueuePtr& deq) noexcept {
        return Entries - distanceBetween(enq, deq);
    }

    static bool isAfter(const CircularQueuePtr& left, const CircularQueuePtr& right) noexcept {
        return left > right;
    }

    static bool isBefore(const CircularQueuePtr& left, const CircularQueuePtr& right) noexcept {
        return left < right;
    }

    static bool isNotAfter(const CircularQueuePtr& left, const CircularQueuePtr& right) noexcept {
        return left <= right;
    }

    static bool isNotBefore(const CircularQueuePtr& left, const CircularQueuePtr& right) noexcept {
        return left >= right;
    }
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_PRIMITIVES_CIRCULAR_QUEUE_PTR_HH__
