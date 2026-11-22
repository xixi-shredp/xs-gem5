#include "cpu/kmhv3/mem/std_units.hh"

namespace gem5::kmhv3 {

StdUnits::StdUnits() {
    reset(true);
    reset(false);
}

void StdUnits::reset(bool rst) {
    in_reset_ = rst;
    if (rst) {
        fb_s1_reg_ = {};
        fb_s1_next_ = {};
        io = IO{};
    }
}

void StdUnits::evalComb() {
    if (in_reset_) return;

    fb_s1_next_ = {};
    for (size_t i = 0; i < StdCnt; ++i) {
        const auto &vstd = io.vstd_in[i];
        const auto &in   = io.stdin_req[i];

        io.stdin_req[i].ready = !vstd.valid;
        io.sqData[i]          = {};
        io.wb_toRob_valid[i]  = false;
        io.wb_robIdx[i]       = {};
        io.feedbackSlow[i]    = fb_s1_reg_[i];

        bool is_amo = ((in.fuType & MemFuTypeOH::MOU) != 0);
        bool legal  = in.sqIdx.withInPhysicalQueue(io.sqDeqPtr);
        bool scalar_wb = in.valid && !vstd.valid && !is_amo && legal;

        if (scalar_wb) {
            io.wb_toRob_valid[i] = true;
            io.wb_robIdx[i]      = in.robIdx;
        }

        if (vstd.valid) {
            io.sqData[i] = vstd;
        } else if (scalar_wb) {
            io.sqData[i].valid    = true;
            io.sqData[i].sqIdx    = in.sqIdx;
            io.sqData[i].fuOpType = in.fuOpType;
            io.sqData[i].data     = in.src0;
            io.sqData[i].data_hi  = 0;
        }

        if (in.valid) {
            fb_s1_next_[i].valid      = true;
            fb_s1_next_[i].hit        = legal || is_amo;
            fb_s1_next_[i].flushState = false;
            fb_s1_next_[i].robIdx     = in.robIdx;
            fb_s1_next_[i].sqIdx      = in.sqIdx;
            fb_s1_next_[i].lqIdx      = in.lqIdx;
            fb_s1_next_[i].sourceType = 0;
        }
    }
}

void StdUnits::posedge() {
    if (in_reset_) return;
    fb_s1_reg_ = fb_s1_next_;
}

bool StdUnits::issueStoreData(size_t pipe_idx, const StoreDataReq& /*req*/) {
    return pipe_idx < StdCnt;
}

} // namespace gem5::kmhv3
