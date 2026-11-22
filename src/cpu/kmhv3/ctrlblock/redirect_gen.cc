#include "cpu/kmhv3/ctrlblock/redirect_gen.hh"

namespace gem5::kmhv3 {

RedirectGenerator::RedirectGenerator() {
    reset(true);
}

void RedirectGenerator::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        flushAfter_reg.reset();
        flushAfterCounter_reg.reset();
        s1_redirect_bits_reg.reset();
        s1_redirect_valid_reg.reset();
        s1_redirect_onehot_reg[0].reset();
        s1_redirect_onehot_reg[1].reset();

        io_oldestExuRedirect = Valid<RtlRedirect>{};
        io_loadReplay = Valid<RtlRedirect>{};
        io_robFlush = Valid<RtlRedirect>{};
        io_stage2Redirect = Valid<RtlRedirect>{};
        io_stage2oldestOH = 0;

        current_redirect = RedirectRequest{};
    }
}

void RedirectGenerator::evalComb() {
    const auto& r0 = io_oldestExuRedirect;
    const auto& r1 = io_loadReplay;

    // Redirect.selectOldestRedirect(VecInit(oldestExuRedirect, loadRedirect))
    bool r0AfterR1 = r0.bits.robIdx > r1.bits.robIdx;
    bool oh0 = r0.valid && (!r1.valid || !r0AfterR1);
    bool oh1 = r1.valid && (!r0.valid || r0AfterR1);

    const auto& flushAfter = flushAfter_reg.read();
    bool nf0 = (flushAfter.valid && flushAfter.bits.needFlush(r0.bits.robIdx)) || io_robFlush.valid;
    bool nf1 = (flushAfter.valid && flushAfter.bits.needFlush(r1.bits.robIdx)) || io_robFlush.valid;

    bool oldestValid = (oh0 && !nf0) || (oh1 && !nf1);
    RtlRedirect oldestBits{};
    if (oh0 && oh1) {
        oldestBits = r0.bits;
    } else if (oh0) {
        oldestBits = r0.bits;
    } else if (oh1) {
        oldestBits = r1.bits;
    }

    s1_redirect_bits_reg.update(oldestBits, oldestValid);
    s1_redirect_valid_reg.write(oldestValid);
    s1_redirect_onehot_reg[0].write(oh0);
    s1_redirect_onehot_reg[1].write(oh1);

    uint8_t curCnt = flushAfterCounter_reg.read() & 0x7u;
    bool robFlushOrExuFlushValid = oldestValid || io_robFlush.valid;

    Valid<RtlRedirect> nextFlushAfter = flushAfter;
    if (robFlushOrExuFlushValid) {
        nextFlushAfter.valid = true;
        nextFlushAfter.bits = io_robFlush.valid ? io_robFlush.bits : oldestBits;
    } else if ((curCnt & 1u) == 0) {
        nextFlushAfter.valid = false;
    }
    flushAfter_reg.write(nextFlushAfter);

    uint8_t nextCnt = curCnt;
    if (robFlushOrExuFlushValid) {
        nextCnt = 0b111u;
    } else if ((curCnt & 1u) != 0) {
        nextCnt = static_cast<uint8_t>(curCnt >> 1);
    }
    flushAfterCounter_reg.write(nextCnt);

    // Stage 1 -> Stage 2 combinational output
    io_stage2Redirect.valid = s1_redirect_valid_reg.read() && !io_robFlush.valid;
    io_stage2Redirect.bits = s1_redirect_bits_reg.read();
    io_stage2oldestOH = static_cast<uint8_t>(
        (s1_redirect_onehot_reg[0].read() ? 1u : 0u) |
        (s1_redirect_onehot_reg[1].read() ? 2u : 0u));
}

void RedirectGenerator::posedge() {
    if (in_reset) return;
    flushAfter_reg.posedge();
    flushAfterCounter_reg.posedge();
    s1_redirect_bits_reg.posedge();
    s1_redirect_valid_reg.posedge();
    s1_redirect_onehot_reg[0].posedge();
    s1_redirect_onehot_reg[1].posedge();
}

void RedirectGenerator::requestRedirect(const RedirectRequest& req) {
    if (in_reset || !req.valid) return;
    if (!current_redirect.valid ||
        static_cast<uint8_t>(req.level) > static_cast<uint8_t>(current_redirect.level)) {
        current_redirect = req;
    }
}

void RedirectGenerator::clear() {
    current_redirect = RedirectRequest{};
}

} // namespace gem5::kmhv3
