#ifndef __CPU_KMHV3_PRIMITIVES_REG_HH__
#define __CPU_KMHV3_PRIMITIVES_REG_HH__

#include <array>
#include <cstddef>
#include <utility>

namespace gem5 {
namespace kmhv3 {

/**
 * Two-phase Register primitive.
 * State 'q' is latched on posedge clock edge.
 * Combinational updates write into 'd'.
 * Matches RTL Reg / RegInit.
 */
template <typename T>
class RegInit {
public:
    T q{};
    T d{};
    T init_val{};

    RegInit() = default;
    explicit RegInit(T init) : q(init), d(init), init_val(init) {}

    void reset() {
        q = init_val;
        d = init_val;
    }

    void write(const T& val) {
        d = val;
    }

    [[nodiscard]] const T& read() const noexcept {
        return q;
    }

    operator const T&() const noexcept {
        return q;
    }

    RegInit& operator=(const T& val) {
        d = val;
        return *this;
    }

    void posedge() {
        q = d;
    }
};

template <typename T, bool Small = (sizeof(T) <= 8)>
class Reg : public RegInit<T> {
public:
    using RegInit<T>::RegInit;

    Reg() = default;
    Reg(const Reg&) = default;
    Reg(Reg&&) = default;
    Reg& operator=(const Reg&) = default;
    Reg& operator=(Reg&&) = default;

    Reg& operator=(const T& val) {
        this->d = val;
        return *this;
    }
};

template <typename T>
class Reg<T, false> {
public:
    T q{};
    T d{};

    Reg() = default;
    explicit Reg(T) = delete;

    void reset() {
        q = T{};
        d = T{};
    }

    void write(const T& val) {
        d = val;
    }

    [[nodiscard]] const T& read() const noexcept {
        return q;
    }

    operator const T&() const noexcept {
        return q;
    }

    Reg& operator=(const T& val) {
        d = val;
        return *this;
    }

    void posedge() {
        q = d;
    }
};

template <typename T>
using ZeroReg = Reg<T, false>;

/**
 * Enabled Register primitive.
 * Only commits 'd' to 'q' on posedge if 'en' was asserted.
 * Matches RTL RegEnable.
 */
template <typename T>
class RegEnableInit {
public:
    T q{};
    T d{};
    T init_val{};
    bool en = false;

    RegEnableInit() = default;
    explicit RegEnableInit(T init) : q(init), d(init), init_val(init), en(false) {}

    void reset() {
        q = init_val;
        d = init_val;
        en = false;
    }

    void update(const T& val, bool enable) {
        if (enable) {
            d = val;
        }
        en = enable;
    }

    void write(const T& val) {
        update(val, true);
    }

    [[nodiscard]] const T& read() const noexcept {
        return q;
    }

    operator const T&() const noexcept {
        return q;
    }

    void posedge() {
        if (en) {
            q = d;
        }
        en = false;
    }
};

template <typename T, bool Small = (sizeof(T) <= 8)>
class RegEnable : public RegEnableInit<T> {
public:
    using RegEnableInit<T>::RegEnableInit;
};

template <typename T>
class RegEnable<T, false> {
public:
    T q{};
    T d{};
    bool en = false;

    RegEnable() = default;
    explicit RegEnable(T) = delete;

    void reset() {
        q = T{};
        d = T{};
        en = false;
    }

    void update(const T& val, bool enable) {
        if (enable) {
            d = val;
        }
        en = enable;
    }

    void write(const T& val) {
        update(val, true);
    }

    [[nodiscard]] const T& read() const noexcept {
        return q;
    }

    operator const T&() const noexcept {
        return q;
    }

    void posedge() {
        if (en) {
            q = d;
        }
        en = false;
    }
};

template <typename T>
using ZeroRegEnable = RegEnable<T, false>;

/**
 * ValidHold: Set-Reset valid latch.
 * Exactly matches Chisel Hold.scala:36-45:
 * Holds valid high after infire until outfire or flush.
 * Priority: flush > infire > outfire.
 */
class ValidHold {
public:
    bool q = false;
    bool d = false;

    ValidHold() = default;
    explicit ValidHold(bool init) : q(init), d(init) {}

    void reset() {
        q = false;
        d = false;
    }

    /**
     * Combinational evaluation.
     * Priority: flush > infire > outfire.
     * Returns current cycle valid state 'q'.
     */
    bool evalComb(bool infire, bool outfire, bool flush = false) {
        bool next = q;
        if (outfire) next = false;
        if (infire)  next = true;
        if (flush)   next = false;
        d = next;
        return q;
    }

    void posedge() {
        q = d;
    }

    [[nodiscard]] bool valid() const noexcept {
        return q;
    }

    operator bool() const noexcept {
        return q;
    }
};

/**
 * DelayN: Parameterized N-stage shift register.
 * Matches Chisel Hold.scala:70-85.
 * Propagates input through N registers before producing output.
 */
template <typename T, size_t N>
class DelayN {
    static_assert(N > 0, "DelayN requires N > 0");

private:
    std::array<T, N> q{};
    std::array<T, N> d{};

public:
    DelayN() = default;
    explicit DelayN(const T& init) {
        q.fill(init);
        d.fill(init);
    }

    void reset(const T& init = T{}) {
        q.fill(init);
        d.fill(init);
    }

    /**
     * Combinational phase: shifts previous stage outputs into next stage inputs.
     * Returns current cycle delayed output.
     */
    const T& evalComb(const T& in) {
        d[0] = in;
        for (size_t i = 1; i < N; ++i) {
            d[i] = q[i - 1];
        }
        return q[N - 1];
    }

    [[nodiscard]] const T& read() const noexcept {
        return q[N - 1];
    }

    operator const T&() const noexcept {
        return q[N - 1];
    }

    void posedge() {
        q = d;
    }
};

// Specialization for N = 0 (wire passthrough)
template <typename T>
class DelayN<T, 0> {
private:
    T current_val{};

public:
    DelayN() = default;
    explicit DelayN(const T& init) : current_val(init) {}

    void reset(const T& init = T{}) {
        current_val = init;
    }

    const T& evalComb(const T& in) {
        current_val = in;
        return current_val;
    }

    [[nodiscard]] const T& read() const noexcept {
        return current_val;
    }

    operator const T&() const noexcept {
        return current_val;
    }

    void posedge() {}
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_PRIMITIVES_REG_HH__
