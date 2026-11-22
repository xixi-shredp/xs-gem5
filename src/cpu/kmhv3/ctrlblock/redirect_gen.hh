#ifndef __CPU_KMHV3_CTRLBLOCK_REDIRECT_GEN_HH__
#define __CPU_KMHV3_CTRLBLOCK_REDIRECT_GEN_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 Chisel RedirectGenerator matching
 * rtl/src/main/scala/xiangshan/backend/ctrlblock/RedirectGenerator.scala
 */
class RedirectGenerator {
public:
    enum class RedirectLevel : uint8_t {
        None = 0,
        BranchMispredict = 1,
        MemoryViolation = 2,
        Exception = 3
    };

    struct RedirectRequest {
        bool valid = false;
        RedirectLevel level = RedirectLevel::None;
        uint64_t target_pc = 0;
        uint16_t rob_idx = 0;
        uint8_t ftq_idx_flag = 0;
        uint8_t ftq_idx_value = 0;
    };

    // 1:1 Hardware IO ports
    uint8_t io_hartId = 0;
    Valid<RtlRedirect> io_oldestExuRedirect{};
    Valid<RtlRedirect> io_loadReplay{};
    Valid<RtlRedirect> io_robFlush{};

    Valid<RtlRedirect> io_stage2Redirect{};
    uint8_t io_stage2oldestOH = 0;

    // 1:1 Sequential state registers
    Reg<Valid<RtlRedirect>> flushAfter_reg{};
    Reg<uint8_t> flushAfterCounter_reg{0};
    RegEnable<RtlRedirect> s1_redirect_bits_reg{};
    Reg<bool> s1_redirect_valid_reg{false};
    std::array<Reg<bool>, 2> s1_redirect_onehot_reg{Reg<bool>{false}, Reg<bool>{false}};

private:
    bool in_reset = true;
    RedirectRequest current_redirect{};

public:
    RedirectGenerator();
    ~RedirectGenerator() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Legacy standalone helper API
    void requestRedirect(const RedirectRequest& req);
    [[nodiscard]] const RedirectRequest& getRedirect() const noexcept { return current_redirect; }
    void clear();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::RedirectGenerator;
}

#endif // __CPU_KMHV3_CTRLBLOCK_REDIRECT_GEN_HH__
