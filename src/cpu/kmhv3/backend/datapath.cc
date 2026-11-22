#include "cpu/kmhv3/backend/datapath.hh"

namespace gem5::kmhv3 {

namespace {

inline uint64_t mux1hBankData(uint8_t bankMask, const std::array<uint64_t, 4>& bankData) noexcept {
    uint64_t res = 0ULL;
    for (size_t b = 0; b < 4; ++b) {
        if ((bankMask >> b) & 0x1u) {
            res |= bankData[b];
        }
    }
    return res;
}

inline uint8_t packBankRen(const std::array<bool, 4>& b) noexcept {
    return static_cast<uint8_t>((b[0] ? 1u : 0u) |
                                (b[1] ? 2u : 0u) |
                                (b[2] ? 4u : 0u) |
                                (b[3] ? 8u : 0u));
}

// Maps exuSources[s] (4-bit) for Int/Mem channels (ch 0..13) to og0_cancel_delay index (0..20), or -1 if none/load
inline int decodeIntExuSourceToNoLoadIdx(uint8_t val) noexcept {
    switch (val & 0xFu) {
    case 1: return 0; // ALU0 (exuIdx 0)
    case 2: return 2; // ALU1 (exuIdx 2)
    case 3: return 4; // ALU2 (exuIdx 4)
    case 4: return 6; // ALU3 (exuIdx 6)
    case 5: return 7; // ALU4 (exuIdx 7)
    case 6: return 8; // ALU5 (exuIdx 8)
    default: return -1; // 0 or 7..9 (LDU0..2) or >=10
    }
}

// Maps exuSources[0] (4-bit) for STD0/STD1 (ch 14..15) to og0_cancel_delay index (0..20), or -1
inline int decodeStdExuSourceToNoLoadIdx(uint8_t val) noexcept {
    switch (val & 0xFu) {
    case 1: return 0;   // ALU0
    case 2: return 2;   // ALU1
    case 3: return 4;   // ALU2
    case 4: return 6;   // ALU3
    case 5: return 7;   // ALU4
    case 6: return 8;   // ALU5
    case 10: return 13; // FEX0 (exuIdx 16)
    case 11: return 14; // FEX1 (exuIdx 17)
    case 12: return 15; // FEX2 (exuIdx 18)
    case 13: return 16; // FEX3 (exuIdx 19)
    default: return -1; // 0, 7..9 (LDU0..2), >=14
    }
}

// Maps exuSources[s] (3-bit) for FEX0..3 to og0_cancel_delay index (0..20), or -1
inline int decodeFpExuSourceToNoLoadIdx(uint8_t val) noexcept {
    switch (val & 0x7u) {
    case 4: return 13; // FEX0
    case 5: return 14; // FEX1
    case 6: return 15; // FEX2
    case 7: return 16; // FEX3
    default: return -1; // 0, 1..3 (LDU0..2)
    }
}

} // namespace

// ============================================================================
// DataPath Implementation
// ============================================================================
DataPath::DataPath() {
    for (size_t i = 0; i < 9; ++i) {
        intRfWenRegs[i] = Reg<bool>(false);
        intRfWaddrRegs[i] = RegEnable<uint8_t>(0);
        intRfWdataRegs[i] = RegEnable<uint64_t>(0);
    }
    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        s1_toExuValid[ch] = Reg<bool>(false);
        s1_toExuData[ch] = Reg<S1LatchedData>(S1LatchedData{});
        s1_intRfBankRaddr[ch][0] = Reg<uint8_t>(0);
        s1_intRfBankRaddr[ch][1] = Reg<uint8_t>(0);
        io_toIntExu[ch].ready = true;
    }
    for (auto& r : og0_cancel_delay) r = Reg<bool>(false);
    for (auto& r : iqsFireDelay) r = Reg<bool>(false);
    reset(true);
}

void DataPath::reset(bool rst) {
    in_reset = rst;
    regCache.reset(rst);
    if (rst) {
        for (size_t b = 0; b < 4; ++b) {
            rdArb_p0[b].asyncReset();
            rdArb_p1[b].asyncReset();
            rdArb_p2[b].asyncReset();
            rdArb_p3[b].asyncReset();
            rdArb_p5[b].asyncReset();
            rdArb_p6[b].asyncReset();
            rdArb_p7[b].asyncReset();
            rdArb_p8[b].asyncReset();
            rdArb_p9[b].asyncReset();
            rdArb_p11[b].asyncReset();
        }
        intWbArb_p3.asyncReset();
        intWbArb_p4.asyncReset();
        fpWbArb_p0.asyncReset();
        fpWbArb_p6.asyncReset();
        v0WbArb_p2.asyncReset();
        v0WbArb_p3.asyncReset();
        flushRegValid.reset();
    }
    evalComb();
}

void DataPath::evalComb() {
    // ------------------------------------------------------------------------
    // 1. IntRFBankReadArbiter (12 ports x 4 banks)
    // ------------------------------------------------------------------------
    auto setArb2 = [&](std::array<OldestArbiter<2>, 4>& arb, size_t portIdx,
                       size_t ch0, size_t s0, size_t ch1, size_t s1,
                       bool& rdy0, bool& rdy1) {
        rdy0 = true;
        rdy1 = true;
        for (size_t b = 0; b < 4; ++b) {
            arb[b].in[0] = {io_fromIntIQ[ch0].rfBankRen[s0][b],
                            static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[ch0].psrc[s0] >> 2) & 0x3Fu),
                            io_fromIntIQ[ch0].robIdx,
                            io_fromIntIQ[ch0].valid};
            arb[b].in[1] = {io_fromIntIQ[ch1].rfBankRen[s1][b],
                            static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[ch1].psrc[s1] >> 2) & 0x3Fu),
                            io_fromIntIQ[ch1].robIdx,
                            io_fromIntIQ[ch1].valid};
            arb[b].evalComb();
            rdy0 = rdy0 && arb[b].in_ready[0];
            rdy1 = rdy1 && arb[b].in_ready[1];
            intRegFile.raddr[portIdx][b] = arb[b].out_addr;
        }
    };

    auto setArb3 = [&](std::array<OldestArbiter<3>, 4>& arb, size_t portIdx,
                       size_t ch0, size_t s0, size_t ch1, size_t s1, size_t ch2, size_t s2,
                       bool& rdy0, bool& rdy1, bool& rdy2) {
        rdy0 = true;
        rdy1 = true;
        rdy2 = true;
        for (size_t b = 0; b < 4; ++b) {
            arb[b].in[0] = {io_fromIntIQ[ch0].rfBankRen[s0][b],
                            static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[ch0].psrc[s0] >> 2) & 0x3Fu),
                            io_fromIntIQ[ch0].robIdx,
                            io_fromIntIQ[ch0].valid};
            arb[b].in[1] = {io_fromIntIQ[ch1].rfBankRen[s1][b],
                            static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[ch1].psrc[s1] >> 2) & 0x3Fu),
                            io_fromIntIQ[ch1].robIdx,
                            io_fromIntIQ[ch1].valid};
            arb[b].in[2] = {io_fromIntIQ[ch2].rfBankRen[s2][b],
                            static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[ch2].psrc[s2] >> 2) & 0x3Fu),
                            io_fromIntIQ[ch2].robIdx,
                            io_fromIntIQ[ch2].valid};
            arb[b].evalComb();
            rdy0 = rdy0 && arb[b].in_ready[0];
            rdy1 = rdy1 && arb[b].in_ready[1];
            rdy2 = rdy2 && arb[b].in_ready[2];
            intRegFile.raddr[portIdx][b] = arb[b].out_addr;
        }
    };

    std::array<std::array<bool, 2>, NumIntExuCh> intRdWinner{};
    for (auto& w : intRdWinner) w = {true, true};

    // Port 0: ALU0(ch0,s0,p0), STD0(ch14,s0,p1)
    setArb2(rdArb_p0, 0, 0, 0, 14, 0, intRdWinner[0][0], intRdWinner[14][0]);
    // Port 1: ALU0(ch0,s1,p0), BJU0(ch1,s0,p1)
    setArb2(rdArb_p1, 1, 0, 1, 1, 0, intRdWinner[0][1], intRdWinner[1][0]);
    // Port 2: ALU1(ch2,s0,p0), STD1(ch15,s0,p1)
    setArb2(rdArb_p2, 2, 2, 0, 15, 0, intRdWinner[2][0], intRdWinner[15][0]);
    // Port 3: ALU1(ch2,s1,p0), BJU1(ch3,s0,p1)
    setArb2(rdArb_p3, 3, 2, 1, 3, 0, intRdWinner[2][1], intRdWinner[3][0]);
    // Port 4: ALU2(ch4,s0,p0) - single contender
    for (size_t b = 0; b < 4; ++b) {
        intRegFile.raddr[4][b] = static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[4].psrc[0] >> 2) & 0x3Fu);
    }
    intRdWinner[4][0] = true;
    // Port 5: ALU2(ch4,s1,p0), BJU2(ch5,s0,p1)
    setArb2(rdArb_p5, 5, 4, 1, 5, 0, intRdWinner[4][1], intRdWinner[5][0]);
    // Port 6: ALU3(ch6,s0,p0), STA0(ch12,s0,p1)
    setArb2(rdArb_p6, 6, 6, 0, 12, 0, intRdWinner[6][0], intRdWinner[12][0]);
    // Port 7: LDU0(ch9,s0,p0), ALU3(ch6,s1,p1), BJU0(ch1,s1,p2)
    setArb3(rdArb_p7, 7, 9, 0, 6, 1, 1, 1, intRdWinner[9][0], intRdWinner[6][1], intRdWinner[1][1]);
    // Port 8: ALU4(ch7,s0,p0), STA1(ch13,s0,p1)
    setArb2(rdArb_p8, 8, 7, 0, 13, 0, intRdWinner[7][0], intRdWinner[13][0]);
    // Port 9: LDU1(ch10,s0,p0), ALU4(ch7,s1,p1), BJU1(ch3,s1,p2)
    setArb3(rdArb_p9, 9, 10, 0, 7, 1, 3, 1, intRdWinner[10][0], intRdWinner[7][1], intRdWinner[3][1]);
    // Port 10: ALU5(ch8,s0,p0) - single contender
    for (size_t b = 0; b < 4; ++b) {
        intRegFile.raddr[10][b] = static_cast<uint8_t>((io_fromIntIQDeqOg1Payload[8].psrc[0] >> 2) & 0x3Fu);
    }
    intRdWinner[8][0] = true;
    // Port 11: LDU2(ch11,s0,p0), ALU5(ch8,s1,p1), BJU2(ch5,s1,p2)
    setArb3(rdArb_p11, 11, 11, 0, 8, 1, 5, 1, intRdWinner[11][0], intRdWinner[8][1], intRdWinner[5][1]);

    // ------------------------------------------------------------------------
    // 2. IntPregFile write ports (registered from io_fromIntWb) & evalComb
    // ------------------------------------------------------------------------
    for (size_t w = 0; w < 9; ++w) {
        intRegFile.writePorts[w].wen  = intRfWenRegs[w].read();
        intRegFile.writePorts[w].addr = intRfWaddrRegs[w].read();
        intRegFile.writePorts[w].data = intRfWdataRegs[w].read();

        intRfWenRegs[w].write(io_fromIntWb[w].wen);
        intRfWaddrRegs[w].update(io_fromIntWb[w].pdest, io_fromIntWb[w].wen);
        intRfWdataRegs[w].update(io_fromIntWb[w].data, io_fromIntWb[w].wen);
    }
    intRegFile.evalComb();

    // ------------------------------------------------------------------------
    // 3. RegCache (25 read ports + 9 write ports)
    // ------------------------------------------------------------------------
    for (size_t ch = 0; ch < 9; ++ch) {
        for (size_t s = 0; s < 2; ++s) {
            size_t rp = ch * 2 + s;
            regCache.readPortsIn[rp].ren =
                io_fromIntIQ[ch].valid && DataSourceEnc::readRegCache(io_fromIntIQ[ch].dataSources[s]);
            regCache.readPortsIn[rp].addr = io_fromIntIQ[ch].rcIdx[s] & 0x3Fu;
        }
    }
    for (size_t ch = 9; ch < NumIntExuCh; ++ch) {
        size_t rp = 18 + (ch - 9);
        regCache.readPortsIn[rp].ren =
            io_fromIntIQ[ch].valid && DataSourceEnc::readRegCache(io_fromIntIQ[ch].dataSources[0]);
        regCache.readPortsIn[rp].addr = io_fromIntIQ[ch].rcIdx[0] & 0x3Fu;
    }
    for (size_t w = 0; w < 9; ++w) {
        regCache.writePortsIn[w].wen  = io_fromBypassNetwork[w].wen;
        regCache.writePortsIn[w].data = io_fromBypassNetwork[w].data;
        regCache.writePortsIn[w].tag  = io_fromBypassNetwork[w].tag;
    }
    regCache.evalComb();

    io_toWakeupQueueRCIdx = regCache.toWakeupQueueRCIdx;
    for (size_t ch = 0; ch < 9; ++ch) {
        io_toBypassNetworkRCData[ch][0] = regCache.readDataOut[ch * 2 + 0];
        io_toBypassNetworkRCData[ch][1] = regCache.readDataOut[ch * 2 + 1];
    }
    for (size_t ch = 9; ch < NumIntExuCh; ++ch) {
        io_toBypassNetworkRCData[ch][0] = regCache.readDataOut[18 + (ch - 9)];
        io_toBypassNetworkRCData[ch][1] = 0ULL;
    }

    // ------------------------------------------------------------------------
    // 4. RFWBCollideCheckers (WBArbiters)
    // ------------------------------------------------------------------------
    std::array<bool, NumIntExuCh> wbNotBlockInt{};
    wbNotBlockInt.fill(true);
    std::array<bool, NumFpIQCh> wbNotBlockFp{};
    wbNotBlockFp.fill(true);

    // IntWB Port 3: ALU3(ch 6, prio 0) vs FEX0(fp 0, prio 1)
    intWbArb_p3.in_valid[0] = io_fromIntIQ[6].valid && io_fromIntIQ[6].rfWen;
    intWbArb_p3.in_valid[1] = io_fromFpIQ[0].valid && io_fromFpIQ[0].rfWen;
    intWbArb_p3.evalComb();
    wbNotBlockInt[6] = wbNotBlockInt[6] && intWbArb_p3.in_ready[0];
    wbNotBlockFp[0]  = wbNotBlockFp[0]  && intWbArb_p3.in_ready[1];

    // IntWB Port 4: ALU4(ch 7, prio 0) vs VFEX0(tied 0)
    intWbArb_p4.in_valid[0] = io_fromIntIQ[7].valid && io_fromIntIQ[7].rfWen;
    intWbArb_p4.in_valid[1] = false;
    intWbArb_p4.evalComb();
    wbNotBlockInt[7] = wbNotBlockInt[7] && intWbArb_p4.in_ready[0];

    // FpWB Port 0: FEX0(fp 0, prio 0) vs ALU2(ch 4, prio 1)
    fpWbArb_p0.in_valid[0] = io_fromFpIQ[0].valid && io_fromFpIQ[0].fpWen;
    fpWbArb_p0.in_valid[1] = io_fromIntIQ[4].valid && io_fromIntIQ[4].fpWen;
    fpWbArb_p0.evalComb();
    wbNotBlockFp[0]  = wbNotBlockFp[0]  && fpWbArb_p0.in_ready[0];
    wbNotBlockInt[4] = wbNotBlockInt[4] && fpWbArb_p0.in_ready[1];

    // FpWB Port 6: LDU2(ch 11, prio 0) vs VFEX0(tied 0)
    fpWbArb_p6.in_valid[0] = io_fromIntIQ[11].valid && io_fromIntIQ[11].fpWen;
    fpWbArb_p6.in_valid[1] = false;
    fpWbArb_p6.evalComb();
    wbNotBlockInt[11] = wbNotBlockInt[11] && fpWbArb_p6.in_ready[0];

    // V0WB Port 2: ALU2(ch 4, prio 0) vs VLSU0(tied 0)
    v0WbArb_p2.in_valid[0] = io_fromIntIQ[4].valid && io_fromIntIQ[4].v0Wen;
    v0WbArb_p2.in_valid[1] = false;
    v0WbArb_p2.evalComb();
    wbNotBlockInt[4] = wbNotBlockInt[4] && v0WbArb_p2.in_ready[0];

    // V0WB Port 3: FEX0(fp 0, prio 0) vs VLSU1(tied 0)
    v0WbArb_p3.in_valid[0] = io_fromFpIQ[0].valid && io_fromFpIQ[0].v0Wen;
    v0WbArb_p3.in_valid[1] = false;
    v0WbArb_p3.evalComb();
    wbNotBlockFp[0] = wbNotBlockFp[0] && v0WbArb_p3.in_ready[0];

    // ------------------------------------------------------------------------
    // 5. S0 Ready, S0 Cancel (from og0_cancel_delay), OG0Resp, & S0 -> S1 Latch
    // ------------------------------------------------------------------------
    std::array<bool, NumIntExuCh> fromIntIQFire{};
    std::array<bool, NumFpIQCh> fromFpIQFire{};
    std::array<bool, NumNoLoad> og0_cancel_no_load{};
    og0_cancel_no_load.fill(false);

    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        size_t numSrc = (ch < 9) ? 2 : 1;
        bool rdNotBlock = true;
        for (size_t s = 0; s < numSrc; ++s) {
            if (DataSourceEnc::readReg(io_fromIntIQ[ch].dataSources[s]) && !intRdWinner[ch][s]) {
                rdNotBlock = false;
            }
        }
        bool notBlock = rdNotBlock && wbNotBlockInt[ch];

        // s0_cancel from og0_cancel_delay
        bool s0_cancel_hit = false;
        for (size_t s = 0; s < numSrc; ++s) {
            if (DataSourceEnc::readForward(io_fromIntIQ[ch].dataSources[s])) {
                int nlIdx = (ch >= 14)
                    ? decodeStdExuSourceToNoLoadIdx(io_fromIntIQ[ch].exuSources[s])
                    : decodeIntExuSourceToNoLoadIdx(io_fromIntIQ[ch].exuSources[s]);
                if (nlIdx >= 0 && og0_cancel_delay[nlIdx].read()) {
                    s0_cancel_hit = true;
                }
            }
        }
        bool s0_cancel = s0_cancel_hit && io_fromIntIQ[ch].valid;

        bool s0_ready = notBlock && !s0_cancel;
        io_fromIntIQ_ready[ch] = s0_ready;
        bool s0_fire = io_fromIntIQ[ch].valid && s0_ready;
        fromIntIQFire[ch] = s0_fire;

        bool og0_failed = io_fromIntIQ[ch].valid && !s0_ready;
        io_toIntIQ[ch].og0_failed = og0_failed;
        io_toIntIQ[ch].og0_fuType = io_fromIntIQ[ch].fuType;

        if (ch < 9) {
            og0_cancel_no_load[ch] = og0_failed;
        } else if (ch >= 12) {
            og0_cancel_no_load[ch - 3] = og0_failed; // ch 12..15 -> nlIdx 9..12
        }

        // s1_flush & s0_ldCancel
        bool s1_flush = (io_flush.valid && robNeedFlush(io_fromIntIQ[ch].robIdx, io_flush.bits)) ||
                        (flushRegValid.read() && robNeedFlush(io_fromIntIQ[ch].robIdx, flushRegBits.read()));
        bool s0_ldCancel = loadShouldCancel(io_fromIntIQ[ch].loadDependency, io_ldCancel);

        s1_toExuValid[ch].write(s0_fire && !s1_flush && !s0_ldCancel);

        S1LatchedData nextS1{};
        nextS1.fuType       = io_fromIntIQ[ch].fuType;
        nextS1.robIdx       = io_fromIntIQ[ch].robIdx;
        nextS1.isFirstIssue = io_fromIntIQ[ch].isFirstIssue;
        nextS1.rfRen[0]     = packBankRen(io_fromIntIQ[ch].rfBankRen[0]) != 0;
        nextS1.rfRen[1]     = (numSrc > 1) ? (packBankRen(io_fromIntIQ[ch].rfBankRen[1]) != 0) : false;
        nextS1.fpRen0       = io_fromIntIQ[ch].fpRen0;
        nextS1.rfWen        = io_fromIntIQ[ch].rfWen;
        nextS1.fpWen        = io_fromIntIQ[ch].fpWen;
        nextS1.vecWen       = io_fromIntIQ[ch].vecWen;
        nextS1.v0Wen        = io_fromIntIQ[ch].v0Wen;
        nextS1.vlWen        = io_fromIntIQ[ch].vlWen;
        nextS1.pdest        = io_fromIntIQ[ch].pdest;
        nextS1.pdestVl      = io_fromIntIQ[ch].pdestVl;
        nextS1.flushPipe    = io_fromIntIQ[ch].flushPipe;
        nextS1.ftqIdx       = io_fromIntIQ[ch].ftqIdx;
        nextS1.ftqOffset    = io_fromIntIQ[ch].ftqOffset;
        nextS1.dataSources  = io_fromIntIQ[ch].dataSources;
        nextS1.exuSources   = io_fromIntIQ[ch].exuSources;
        for (size_t d = 0; d < 3; ++d) {
            nextS1.loadDependency[d] = static_cast<uint8_t>((io_fromIntIQ[ch].loadDependency[d] << 1) & 0x3u);
        }
        nextS1.og1 = io_fromIntIQDeqOg1Payload[ch];

        s1_toExuData[ch].write(nextS1);
        s1_intRfBankRaddr[ch][0].write(packBankRen(io_fromIntIQ[ch].rfBankRen[0]));
        s1_intRfBankRaddr[ch][1].write((numSrc > 1) ? packBankRen(io_fromIntIQ[ch].rfBankRen[1]) : 0u);
    }

    // FpIQ channels (fp 0..3 -> nlIdx 13..16)
    for (size_t f = 0; f < NumFpIQCh; ++f) {
        bool s0_cancel_hit = false;
        for (size_t s = 0; s < 3; ++s) {
            if (DataSourceEnc::readForward(io_fromFpIQ[f].dataSources[s])) {
                int nlIdx = decodeFpExuSourceToNoLoadIdx(io_fromFpIQ[f].exuSources[s]);
                if (nlIdx >= 0 && og0_cancel_delay[nlIdx].read()) {
                    s0_cancel_hit = true;
                }
            }
        }
        bool fp_ready = wbNotBlockFp[f] && !(s0_cancel_hit && io_fromFpIQ[f].valid);
        io_fromFpIQ_ready[f] = fp_ready;
        fromFpIQFire[f] = io_fromFpIQ[f].valid && fp_ready;
        og0_cancel_no_load[13 + f] = io_fromFpIQ[f].valid && !fp_ready;
    }

    // Update og0_cancel_delay registers (nlIdx 0..20)
    for (size_t ch = 0; ch < 9; ++ch) {
        og0_cancel_delay[ch].write(og0_cancel_no_load[ch] && BackendFuTypeOH::is0latency(io_fromIntIQ[ch].fuType));
    }
    for (size_t ch = 12; ch < NumIntExuCh; ++ch) {
        size_t nl = ch - 3;
        og0_cancel_delay[nl].write(og0_cancel_no_load[nl] && BackendFuTypeOH::is0latency(io_fromIntIQ[ch].fuType));
    }
    for (size_t f = 0; f < NumFpIQCh; ++f) {
        size_t nl = 13 + f;
        og0_cancel_delay[nl].write(og0_cancel_no_load[nl] && BackendFuTypeOH::is0latency(io_fromFpIQ[f].fuType));
    }
    for (size_t v = 17; v < NumNoLoad; ++v) {
        og0_cancel_delay[v].write(false);
    }

    // Update flushReg
    flushRegValid.write(io_flush.valid);
    flushRegBits.update(io_flush.bits, io_flush.valid);

    // ------------------------------------------------------------------------
    // 6. S1 -> Exu Outputs, OG1Resp, io_og0Cancel, io_og1Cancel
    // ------------------------------------------------------------------------
    io_og0Cancel.fill(false);
    io_og0Cancel[0] = og0_cancel_no_load[0]; // ALU0
    io_og0Cancel[2] = og0_cancel_no_load[2]; // ALU1
    io_og0Cancel[4] = og0_cancel_no_load[4]; // ALU2
    io_og0Cancel[6] = og0_cancel_no_load[6]; // ALU3
    io_og0Cancel[7] = og0_cancel_no_load[7]; // ALU4
    io_og0Cancel[8] = og0_cancel_no_load[8]; // ALU5

    io_og1Cancel.fill(false);

    // Map channel -> IntRegFile read port for src0 & src1
    static constexpr std::array<std::array<int, 2>, NumIntExuCh> kIntRdPortMap = {{
        {0, 1},   // ch 0: ALU0
        {1, 7},   // ch 1: BJU0
        {2, 3},   // ch 2: ALU1
        {3, 9},   // ch 3: BJU1
        {4, 5},   // ch 4: ALU2
        {5, 11},  // ch 5: BJU2
        {6, 7},   // ch 6: ALU3
        {8, 9},   // ch 7: ALU4
        {10, 11}, // ch 8: ALU5
        {7, -1},  // ch 9: LDU0
        {9, -1},  // ch 10: LDU1
        {11, -1}, // ch 11: LDU2
        {6, -1},  // ch 12: STA0
        {8, -1},  // ch 13: STA1
        {0, -1},  // ch 14: STD0
        {2, -1}   // ch 15: STD1
    }};

    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        bool s1_v = s1_toExuValid[ch].read();
        const auto& s1_d = s1_toExuData[ch].read();
        bool exu_rdy = io_toIntExu[ch].ready;

        bool og1_failed = false;
        if (ch == 0) {
            bool is_unc = BackendFuTypeOH::isUncertain(s1_d.fuType);
            og1_failed = s1_v && is_unc && (!exu_rdy || (exu_rdy && lastUncertainFire_0.read()));
        } else if (ch == 2) {
            bool is_unc = BackendFuTypeOH::isUncertain(s1_d.fuType);
            og1_failed = s1_v && is_unc && (!exu_rdy || (exu_rdy && lastUncertainFire_2.read()));
        } else {
            og1_failed = s1_v && !exu_rdy;
        }

        bool exu_v = s1_v && !og1_failed;
        io_toIntExu[ch].valid = exu_v;
        io_og1Cancel[ch] = exu_v && !(exu_v && exu_rdy);

        io_toIntIQ[ch].og1_failed = og1_failed;
        io_toIntIQ[ch].og1_fuType = s1_d.fuType;
        // finalSuccess is false for LDU/STA/STD (ch 9..15), true when s1_v && !og1_failed for IntExu (ch 0..8)
        io_toIntIQ[ch].og1_finalSuccess = (ch < 9) ? (s1_v && !og1_failed) : false;

        // Populate Exu output bundle
        auto& out = io_toIntExu[ch];
        out.fuType          = s1_d.fuType;
        out.robIdx          = s1_d.robIdx;
        out.isFirstIssue    = s1_d.isFirstIssue;
        out.rfWen           = s1_d.rfWen;
        out.fpWen           = s1_d.fpWen;
        out.vecWen          = s1_d.vecWen;
        out.v0Wen           = s1_d.v0Wen;
        out.vlWen           = s1_d.vlWen;
        out.pdest           = s1_d.pdest;
        out.pdestVl         = s1_d.pdestVl;
        out.flushPipe       = s1_d.flushPipe;
        out.ftqIdx          = s1_d.ftqIdx;
        out.ftqOffset       = s1_d.ftqOffset;
        out.dataSources     = s1_d.dataSources;
        out.exuSources      = s1_d.exuSources;
        out.loadDependency  = s1_d.loadDependency;
        out.fuOpType        = s1_d.og1.fuOpType & 0x1FFu;
        if (ch == 1 || ch == 3 || ch == 5) {
            out.imm = s1_d.og1.imm & 0xFFFFFu;
        } else if (ch == 12 || ch == 13) {
            out.imm = s1_d.og1.imm & 0xFFFu;
        } else if (ch >= 14) {
            out.imm = 0u;
        } else {
            out.imm = s1_d.og1.imm;
        }
        out.selImm          = s1_d.og1.selImm & 0xFu;
        out.isRVC           = s1_d.og1.isRVC;
        out.fixedTaken      = s1_d.og1.fixedTaken;
        out.predTaken       = s1_d.og1.predTaken;
        out.rasAction       = s1_d.og1.rasAction & 0x3u;
        out.fpu_wflags      = s1_d.og1.fpu_wflags;
        out.fpu_fmt         = s1_d.og1.fpu_fmt & 0x3u;
        out.fpu_rm          = s1_d.og1.fpu_rm & 0x7u;
        out.storeSetHit     = s1_d.og1.storeSetHit;
        out.waitForRobIdx   = s1_d.og1.waitForRobIdx;
        out.loadWaitBit     = s1_d.og1.loadWaitBit;
        out.loadWaitStrict  = s1_d.og1.loadWaitStrict;
        out.ssid            = s1_d.og1.ssid & 0x3Fu;
        out.lqIdx           = s1_d.og1.lqIdx;
        out.sqIdx_first_flag  = s1_d.og1.sqIdx_first_flag;
        out.sqIdx_second_flag = s1_d.og1.sqIdx_second_flag;
        out.sqIdx_value       = s1_d.og1.sqIdx_value & 0x3Fu;

        // Operand data from IntRegFile / FpRegFile
        int rp0 = kIntRdPortMap[ch][0];
        int rp1 = kIntRdPortMap[ch][1];
        uint64_t intSrc0 = (rp0 >= 0 && s1_d.rfRen[0])
            ? mux1hBankData(s1_intRfBankRaddr[ch][0].read(), intRegFile.rdata[rp0])
            : 0ULL;
        uint64_t intSrc1 = (rp1 >= 0 && s1_d.rfRen[1])
            ? mux1hBankData(s1_intRfBankRaddr[ch][1].read(), intRegFile.rdata[rp1])
            : 0ULL;

        if (ch == 14) {
            out.src[0] = intSrc0 | (s1_d.fpRen0 ? io_fpRfRdataIn_12 : 0ULL);
            out.src[1] = 0ULL;
        } else if (ch == 15) {
            out.src[0] = intSrc0 | (s1_d.fpRen0 ? io_fpRfRdataIn_13 : 0ULL);
            out.src[1] = 0ULL;
        } else {
            out.src[0] = intSrc0;
            out.src[1] = intSrc1;
        }
        out.pc = 0ULL;
        out.predTarget = 0ULL;
    }

    // Update uncertain fire latches
    lastUncertainFire_0.write(io_toIntExu[0].valid &&
                              BackendFuTypeOH::isUncertain(s1_toExuData[0].read().fuType) &&
                              io_toIntExu[0].ready);
    lastUncertainFire_2.write(io_toIntExu[2].valid &&
                              BackendFuTypeOH::isUncertain(s1_toExuData[2].read().fuType) &&
                              io_toIntExu[2].ready);

    // ------------------------------------------------------------------------
    // 7. PcTargetMem connections (BJU0..2 -> idx 0..2, LDU0..2 -> idx 3..5)
    // ------------------------------------------------------------------------
    static constexpr std::array<size_t, 6> kPcSrcCh = {1, 3, 5, 9, 10, 11};
    for (size_t i = 0; i < 6; ++i) {
        size_t ch = kPcSrcCh[i];
        io_fromPcTargetMem.fromDataPathValid[i]      = io_fromIntIQ[ch].valid;
        io_fromPcTargetMem.fromDataPathFtqPtr[i]     = static_cast<uint8_t>(io_fromIntIQ[ch].ftqIdx.value & 0x3Fu);
        io_fromPcTargetMem.fromDataPathFtqPtrFull[i] = io_fromIntIQ[ch].ftqIdx;
        io_fromPcTargetMem.fromDataPathFtqOffset[i]  = io_fromIntIQ[ch].ftqOffset & 0x1Fu;
    }
    static constexpr uint64_t kPcMask50 = (1ULL << 50) - 1ULL;
    io_toIntExu[0].pc = io_fromPcTargetMem.toDataPathPC[0] & kPcMask50;
    io_toIntExu[1].pc = io_fromPcTargetMem.toDataPathPC[0] & kPcMask50;
    io_toIntExu[1].predTarget = io_fromPcTargetMem.toDataPathTargetPC[0] & kPcMask50;

    io_toIntExu[2].pc = io_fromPcTargetMem.toDataPathPC[1] & kPcMask50;
    io_toIntExu[3].pc = io_fromPcTargetMem.toDataPathPC[1] & kPcMask50;
    io_toIntExu[3].predTarget = io_fromPcTargetMem.toDataPathTargetPC[1] & kPcMask50;

    io_toIntExu[4].pc = io_fromPcTargetMem.toDataPathPC[2] & kPcMask50;
    io_toIntExu[5].pc = io_fromPcTargetMem.toDataPathPC[2] & kPcMask50;
    io_toIntExu[5].predTarget = io_fromPcTargetMem.toDataPathTargetPC[2] & kPcMask50;

    io_toIntExu[9].pc  = io_fromPcTargetMem.toDataPathPC[3] & kPcMask50;
    io_toIntExu[10].pc = io_fromPcTargetMem.toDataPathPC[4] & kPcMask50;
    io_toIntExu[11].pc = io_fromPcTargetMem.toDataPathPC[5] & kPcMask50;

    // ------------------------------------------------------------------------
    // 8. TopDown outputs
    // ------------------------------------------------------------------------
    uint8_t issuedCnt = 0;
    for (size_t i = 0; i < 20; ++i) {
        if (iqsFireDelay[i].read()) issuedCnt++;
    }
    io_uopTopDown.uopsIssued    = (issuedCnt > 0);
    io_uopTopDown.uopsIssuedCnt = issuedCnt;
    io_uopTopDown.noStoreIssued = !(fromIntIQFire[12] || fromIntIQFire[13] ||
                                    fromIntIQFire[14] || fromIntIQFire[15]);

    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        iqsFireDelay[ch].write(fromIntIQFire[ch]);
    }
    for (size_t f = 0; f < NumFpIQCh; ++f) {
        iqsFireDelay[16 + f].write(fromFpIQFire[f]);
    }
}

void DataPath::posedge() {
    for (size_t b = 0; b < 4; ++b) {
        rdArb_p0[b].posedge(in_reset);
        rdArb_p1[b].posedge(in_reset);
        rdArb_p2[b].posedge(in_reset);
        rdArb_p3[b].posedge(in_reset);
        rdArb_p5[b].posedge(in_reset);
        rdArb_p6[b].posedge(in_reset);
        rdArb_p7[b].posedge(in_reset);
        rdArb_p8[b].posedge(in_reset);
        rdArb_p9[b].posedge(in_reset);
        rdArb_p11[b].posedge(in_reset);
    }

    intWbArb_p3.posedge(in_reset);
    intWbArb_p4.posedge(in_reset);
    fpWbArb_p0.posedge(in_reset);
    fpWbArb_p6.posedge(in_reset);
    v0WbArb_p2.posedge(in_reset);
    v0WbArb_p3.posedge(in_reset);

    intRegFile.posedge();
    regCache.posedge();

    for (size_t w = 0; w < 9; ++w) {
        intRfWenRegs[w].posedge();
        intRfWaddrRegs[w].posedge();
        intRfWdataRegs[w].posedge();
    }

    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        s1_toExuValid[ch].posedge();
        s1_toExuData[ch].posedge();
        s1_intRfBankRaddr[ch][0].posedge();
        s1_intRfBankRaddr[ch][1].posedge();
    }

    for (auto& r : og0_cancel_delay) r.posedge();

    if (in_reset) {
        flushRegValid.reset();
    } else {
        flushRegValid.posedge();
    }
    flushRegBits.posedge();

    lastUncertainFire_0.posedge();
    lastUncertainFire_2.posedge();

    for (auto& r : iqsFireDelay) r.posedge();
}

// ============================================================================
// BypassNetwork Implementation (BypassNetwork.scala)
// ============================================================================
void BypassNetwork::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        for (auto& r : bypassDataRegs) r.reset();
        for (auto& r : fpBypassDataRegs) r.reset();
        for (auto& r : bypassIntWenRegs) r.reset();
        for (auto& r : bypassTagRegs) r.reset();
    }
    evalComb();
}

void BypassNetwork::evalComb() {
    // 1. 1-cycle registered RegCache write ports & gated bypassDataRegs (BypassNetwork.scala:103-117, 301-326)
    for (size_t s = 0; s < NumBypassSources; ++s) {
        toDataPathRCWrite[s].wen  = bypassIntWenRegs[s].read();
        toDataPathRCWrite[s].data = bypassDataRegs[s].read();
        toDataPathRCWrite[s].tag  = bypassTagRegs[s].read();

        bool forwardIntWen = fromExus[s].valid && fromExus[s].intWen && (fromExus[s].pdest != 0);
        bypassIntWenRegs[s].write(forwardIntWen);
        bypassTagRegs[s].update(fromExus[s].pdest, forwardIntWen);
        // BypassNetwork.scala:111: ALU3 (s == 3, needDataFromF2I) removes clock gate!
        bypassDataRegs[s].update(fromExus[s].data, (s == 3) ? true : fromExus[s].valid);
    }
    for (size_t f = 0; f < 4; ++f) {
        fpBypassDataRegs[f].update(fromFpExus[f].data, fromFpExus[f].valid);
    }

    // 2. Resolve S1 -> Exu operands, ImmExtractor, & PC offsets (BypassNetwork.scala:164-233)
    for (size_t ch = 0; ch < NumIntExuCh; ++ch) {
        toExus[ch] = fromDataPath[ch];
        const auto& in = fromDataPath[ch];

        uint64_t extImm = BackendImmExtractor::extract64(in.imm, in.selImm);
        int64_t thisPcOff = BackendImmExtractor::getPcOffset(in.ftqOffset, in.isRVC);
        uint8_t nextPcOff = BackendImmExtractor::getNextPcOffset(in.ftqOffset);
        toExus[ch].nextPcOffset = nextPcOff;

        bool aluNeedPc = (ch == 0 || ch == 2 || ch == 4);
        bool hasLoadFu = (ch >= 9 && ch <= 11);
        bool hasBrhFu  = (ch == 1 || ch == 3 || ch == 5);
        bool hasCsrOrFence = (ch == 0);

        bool isAlu   = (in.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Alu)) != 0;
        bool isJmpFu = (in.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Jmp)) != 0;
        bool isCsrFu = (in.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Csr)) != 0;
        bool isFenFu = (in.fuType & BackendFuTypeOH::mask(BackendFuTypeOH::Fence)) != 0;

        if (hasBrhFu || hasCsrOrFence) {
            bool isJalr = isJmpFu && ((in.fuOpType & 0x1u) != 0);
            uint64_t immBJU = extImm + (isJalr ? 0ULL : static_cast<uint64_t>(thisPcOff));
            uint64_t immCsrFence = static_cast<uint64_t>(in.imm);
            toExus[ch].imm64 = ((isCsrFu || isFenFu) && hasCsrOrFence) ? immCsrFence : immBJU;
        } else if (ch >= 12 && ch <= 13) {
            int64_t simm12 = static_cast<int64_t>(static_cast<int32_t>((in.imm & 0xFFFu) << 20) >> 20);
            toExus[ch].imm64 = (in.selImm != 0) ? extImm : static_cast<uint64_t>(simm12);
        } else if (hasLoadFu) {
            int64_t simm12 = static_cast<int64_t>(static_cast<int32_t>((in.imm & 0xFFFu) << 20) >> 20);
            toExus[ch].imm64 = (in.selImm != 0) ? extImm : static_cast<uint64_t>(simm12);
        } else {
            toExus[ch].imm64 = extImm;
        }

        size_t numSrc = (ch < 9) ? 2 : 1;
        for (size_t k = 0; k < numSrc; ++k) {
            uint8_t ds = in.dataSources[k];
            uint8_t es = in.exuSources[k] & 0xFu;
            uint16_t oh = (es >= 1 && es <= 13) ? static_cast<uint16_t>(1u << (es - 1)) : 0u;

            uint64_t immOperand = extImm;
            if (hasLoadFu && k == 0) {
                int64_t uimm = static_cast<int64_t>(static_cast<int32_t>(in.imm & 0xFFFFF000u));
                immOperand = static_cast<uint64_t>(uimm);
            } else if (aluNeedPc && k == 1) {
                bool isAluJmp = ((in.fuOpType & 0x7Cu) == 0x78u);
                if (isAlu && isAluJmp) {
                    bool isAuipc = ((in.fuOpType & 0x2u) != 0);
                    immOperand = isAuipc ? (extImm + static_cast<uint64_t>(thisPcOff))
                                         : static_cast<uint64_t>(nextPcOff);
                }
            }

            uint64_t resolved = 0ULL;
            if (DataSourceEnc::readForward(ds)) {
                for (size_t b = 0; b < NumBypassSources; ++b) {
                    if ((oh >> b) & 0x1u) resolved |= fromExus[b].data;
                }
                if (ch >= 14) {
                    for (size_t f = 0; f < 4; ++f) {
                        if ((oh >> (9 + f)) & 0x1u) resolved |= fromFpExus[f].data;
                    }
                }
            } else if (DataSourceEnc::readBypass(ds)) {
                for (size_t b = 0; b < NumBypassSources; ++b) {
                    if ((oh >> b) & 0x1u) resolved |= bypassDataRegs[b].read();
                }
                if (ch >= 14) {
                    for (size_t f = 0; f < 4; ++f) {
                        if ((oh >> (9 + f)) & 0x1u) resolved |= fpBypassDataRegs[f].read();
                    }
                }
            } else if (DataSourceEnc::readRegCache(ds)) {
                resolved = fromDataPathRCData[ch][k];
            } else if (DataSourceEnc::readRegOH(ds)) {
                resolved = in.src[k];
            } else if (DataSourceEnc::readImm(ds)) {
                resolved = immOperand;
            } else {
                resolved = 0ULL;
            }
            toExus[ch].src[k] = resolved;
        }
    }
}

void BypassNetwork::posedge() {
    if (in_reset) {
        for (auto& r : bypassIntWenRegs) r.reset();
    } else {
        for (auto& r : bypassIntWenRegs) r.posedge();
    }
    for (auto& r : bypassTagRegs) r.posedge();
    for (auto& r : bypassDataRegs) r.posedge();
    for (auto& r : fpBypassDataRegs) r.posedge();
}

} // namespace gem5::kmhv3
