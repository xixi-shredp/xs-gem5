#ifndef __CPU_KMHV3_MEM_STD_UNITS_HH__
#define __CPU_KMHV3_MEM_STD_UNITS_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/lsq.hh"
#include "cpu/kmhv3/mem/store_units.hh"

namespace gem5::kmhv3 {

struct StdIssueBundle {
    bool           valid    = false;
    bool           ready    = true;
    uint64_t       fuType   = 0;
    uint16_t       fuOpType = 0;
    uint64_t       src0     = 0;
    RobPtr352      robIdx   = {};
    LqPtr120       lqIdx    = {};
    MultiFlagSqPtr sqIdx    = {};
};

// ============================================================================
// StdUnits: 1:1 Hardware StdExeUnit x2
//   - Combinational S0 writeback (intWriteback_5_0, intWriteback_6_0) & sqData!
//   - 1-cycle registered stdIqFeedback_0..1_feedbackSlow!
// ============================================================================
class StdUnits {
public:
    static constexpr size_t StdCnt = 2;

    struct StoreDataReq {
        uint64_t data   = 0;
        uint8_t  mask   = 0xFF;
        uint16_t sq_idx = 0;
        bool     valid  = false;
    };

    struct IO {
        MultiFlagSqPtr                        sqDeqPtr     = {};
        std::array<StdIssueBundle, StdCnt>    stdin_req    = {};
        std::array<StoreDataInBundle, StdCnt> vstd_in      = {};
        std::array<StoreDataInBundle, StdCnt> sqData       = {};
        std::array<bool, StdCnt>              wb_toRob_valid = {};
        std::array<RobPtr352, StdCnt>         wb_robIdx    = {};
        std::array<IqFeedbackOutBundle, StdCnt> feedbackSlow = {};
    } io;

    StdUnits();
    ~StdUnits() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    bool issueStoreData(size_t pipe_idx, const StoreDataReq& req);

private:
    bool in_reset_ = true;
    std::array<IqFeedbackOutBundle, StdCnt> fb_s1_reg_{}, fb_s1_next_{};
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::StdUnits;
}

#endif // __CPU_KMHV3_MEM_STD_UNITS_HH__
