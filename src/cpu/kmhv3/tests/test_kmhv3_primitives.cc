#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "cpu/kmhv3/primitives/decoupled.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"
#include "cpu/kmhv3/top/reset_gen.hh"
#include "cpu/kmhv3/top/axi4_flash.hh"
#include "cpu/kmhv3/top/axi4_ram.hh"
#include "cpu/kmhv3/top/sim_top.hh"

using namespace gem5::kmhv3;

#define TEST_ASSERT(cond, msg) \
    do { \
        if (!(cond)) { \
            std::fprintf(stderr, "[FAIL] %s:%d: Assertion failed: %s (%s)\n", \
                         __FILE__, __LINE__, #cond, (msg)); \
            std::exit(1); \
        } \
    } while (0)

// =========================================================================
// Suite 1: Decoupled & SkidBuffer Tests
// =========================================================================

void test_decoupled_bundle() {
    std::printf("[RUN ] test_decoupled_bundle...\n");
    Decoupled<uint32_t> b;
    TEST_ASSERT(!b.valid && !b.ready && !b.fire(), "Initial Decoupled state");

    b.valid = true;
    b.ready = false;
    b.bits = 42;
    TEST_ASSERT(!b.fire(), "valid=1, ready=0 should not fire");

    b.valid = false;
    b.ready = true;
    TEST_ASSERT(!b.fire(), "valid=0, ready=1 should not fire");

    b.valid = true;
    b.ready = true;
    TEST_ASSERT(b.fire(), "valid=1, ready=1 must fire");
    TEST_ASSERT(b.bits == 42, "bits preserved");

    b.clear();
    TEST_ASSERT(!b.valid && !b.ready && b.bits == 0, "clear() resets state");
    std::printf("[PASS] test_decoupled_bundle\n");
}

void test_skid_buffer_throughput_0_bubble() {
    std::printf("[RUN ] test_skid_buffer_throughput_0_bubble...\n");
    SkidBuffer<uint64_t> skid;
    skid.reset();
    TEST_ASSERT(skid.empty(), "SkidBuffer initially empty");
    TEST_ASSERT(skid.ready(), "SkidBuffer ready to accept");

    Decoupled<uint64_t> in;
    Decoupled<uint64_t> out;

    const size_t NUM_ITEMS = 50;
    std::vector<uint64_t> received;

    // Stream items with out.ready continuously true
    out.ready = true;
    size_t in_idx = 0;

    for (size_t cycle = 0; cycle < NUM_ITEMS + 5; ++cycle) {
        if (in_idx < NUM_ITEMS) {
            in.valid = true;
            in.bits = 1000 + in_idx;
        } else {
            in.valid = false;
            in.bits = 0;
        }

        skid.evalComb(in, out, false);

        if (out.fire()) {
            received.push_back(out.bits);
        }
        if (in.fire()) {
            in_idx++;
        }

        skid.posedge();
    }

    TEST_ASSERT(received.size() == NUM_ITEMS, "All items received");
    for (size_t i = 0; i < NUM_ITEMS; ++i) {
        TEST_ASSERT(received[i] == 1000 + i, "Item order and payload preserved");
    }
    TEST_ASSERT(skid.empty(), "SkidBuffer empty after stream drain");
    std::printf("[PASS] test_skid_buffer_throughput_0_bubble\n");
}

void test_skid_buffer_backpressure_and_flush() {
    std::printf("[RUN ] test_skid_buffer_backpressure_and_flush...\n");
    SkidBuffer<uint32_t> skid;
    skid.reset();

    Decoupled<uint32_t> in;
    Decoupled<uint32_t> out;

    // Cycle 0: send item 1, downstream not ready
    in.valid = true;
    in.bits = 11;
    out.ready = false;
    skid.evalComb(in, out, false);
    TEST_ASSERT(in.ready, "Empty buffer must accept cycle 0");
    TEST_ASSERT(!out.valid, "Output not valid before posedge");
    skid.posedge();
    TEST_ASSERT(skid.busy(), "State transitions to s_busy");

    // Cycle 1: send item 2, downstream still not ready
    in.valid = true;
    in.bits = 22;
    out.ready = false;
    skid.evalComb(in, out, false);
    TEST_ASSERT(out.valid && out.bits == 11, "Output holds item 1");
    TEST_ASSERT(in.ready, "Busy buffer can accept 1 more item (skid capacity = 2)");
    skid.posedge();
    TEST_ASSERT(skid.full(), "State transitions to s_full");

    // Cycle 2: buffer is full, cannot accept item 3
    in.valid = true;
    in.bits = 33;
    out.ready = false;
    skid.evalComb(in, out, false);
    TEST_ASSERT(!in.ready, "Full buffer must assert backpressure (in.ready=false)");
    TEST_ASSERT(!in.fire(), "Cannot fire when full");
    TEST_ASSERT(out.valid && out.bits == 11, "Item 1 still on output");
    skid.posedge();
    TEST_ASSERT(skid.full(), "Remains full");

    // Cycle 3: Downstream unblocks!
    out.ready = true;
    in.valid = false;
    skid.evalComb(in, out, false);
    TEST_ASSERT(out.fire(), "Item 1 fires downstream");
    skid.posedge();
    TEST_ASSERT(skid.busy(), "Transitions from s_full to s_busy");

    // Cycle 4: Downstream takes item 2
    skid.evalComb(in, out, false);
    TEST_ASSERT(out.valid && out.bits == 22, "Item 2 emerges from skid buffer");
    TEST_ASSERT(out.fire(), "Item 2 fires");
    skid.posedge();
    TEST_ASSERT(skid.empty(), "Transitions to s_empty");

    // Flush test
    in.valid = true;
    in.bits = 99;
    out.ready = false;
    skid.evalComb(in, out, false);
    skid.posedge();
    TEST_ASSERT(skid.busy(), "Buffer has item");

    // Assert flush
    skid.evalComb(in, out, true);
    skid.posedge();
    TEST_ASSERT(skid.empty(), "Flush resets buffer to s_empty");
    TEST_ASSERT(skid.ready(), "Ready after flush");
    std::printf("[PASS] test_skid_buffer_backpressure_and_flush\n");
}

// =========================================================================
// Suite 2: SRAMTemplate Tests
// =========================================================================

void test_sram_template_basic_and_latency() {
    std::printf("[RUN ] test_sram_template_basic_and_latency...\n");
    // 64 sets, 4 ways, Latency = 1
    SRAMTemplate<uint32_t, 64, 4, 1> sram;
    sram.reset();

    std::array<uint32_t, 4> wdata = {0x1111, 0x2222, 0x3333, 0x4444};
    std::array<uint32_t, 4> rdata{};
    bool rvalid = false;

    // Cycle 0: Write set 5 with waymask 0b1011 (ways 0, 1, 3)
    sram.evalComb(false, 0, true, 5, 0b1011, wdata, rdata, rvalid);
    sram.posedge(true, 5, 0b1011, wdata);

    // Verify direct inspection
    TEST_ASSERT(sram.directRead(5, 0) == 0x1111, "Way 0 written");
    TEST_ASSERT(sram.directRead(5, 1) == 0x2222, "Way 1 written");
    TEST_ASSERT(sram.directRead(5, 2) == 0,      "Way 2 masked (untouched)");
    TEST_ASSERT(sram.directRead(5, 3) == 0x4444, "Way 3 written");

    // Cycle 1: Synchronous read of set 5
    sram.evalComb(true, 5, false, 0, 0, {}, rdata, rvalid);
    // At cycle 1, read is in flight (latency = 1)
    TEST_ASSERT(!rvalid, "Read output not valid before posedge for Latency=1");
    sram.posedge(false, 0, 0, {});

    // Cycle 2: Read data emerges
    sram.evalComb(false, 0, false, 0, 0, {}, rdata, rvalid);
    TEST_ASSERT(rvalid, "Read valid after 1 cycle");
    TEST_ASSERT(rdata[0] == 0x1111, "Read way 0");
    TEST_ASSERT(rdata[1] == 0x2222, "Read way 1");
    TEST_ASSERT(rdata[2] == 0,      "Read way 2");
    TEST_ASSERT(rdata[3] == 0x4444, "Read way 3");

    std::printf("[PASS] test_sram_template_basic_and_latency\n");
}

void test_sram_template_conflict_policies() {
    std::printf("[RUN ] test_sram_template_conflict_policies...\n");
    SRAMTemplate<uint32_t, 32, 2, 1> sram;
    sram.reset();

    // Initialize set 12
    sram.directWrite(12, 0, 0xAAAA);
    sram.directWrite(12, 1, 0xBBBB);

    std::array<uint32_t, 2> wdata = {0x0000, 0xCCCC}; // Overwrite way 1
    std::array<uint32_t, 2> rdata{};
    bool rvalid = false;

    // Test 1: BypassWrite policy
    // Simultaneous read and write to set 12
    sram.evalComb(true, 12, true, 12, 0b10, wdata, rdata, rvalid, SRAMConflictPolicy::BypassWrite);
    sram.posedge(true, 12, 0b10, wdata);

    sram.evalComb(false, 0, false, 0, 0, {}, rdata, rvalid);
    TEST_ASSERT(rvalid, "Read valid");
    TEST_ASSERT(rdata[0] == 0xAAAA, "Way 0 unwritten, returns old data");
    TEST_ASSERT(rdata[1] == 0xCCCC, "Way 1 written, returns bypassed new data!");

    // Test 2: CorruptReadWay policy
    sram.directWrite(15, 0, 0x1234);
    sram.directWrite(15, 1, 0x5678);
    std::array<uint32_t, 2> wdata2 = {0x9999, 0};

    sram.evalComb(true, 15, true, 15, 0b01, wdata2, rdata, rvalid, SRAMConflictPolicy::CorruptReadWay);
    sram.posedge(true, 15, 0b01, wdata2);

    sram.evalComb(false, 0, false, 0, 0, {}, rdata, rvalid);
    TEST_ASSERT(rvalid, "Read valid");
    TEST_ASSERT(rdata[0] == 0, "Way 0 written with CorruptReadWay returns corrupted/zeroed data");
    TEST_ASSERT(rdata[1] == 0x5678, "Way 1 unwritten returns clean old data");

    std::printf("[PASS] test_sram_template_conflict_policies\n");
}

// =========================================================================
// Suite 3: Reg, RegEnable, ValidHold, DelayN Tests
// =========================================================================

void test_reg_primitives() {
    std::printf("[RUN ] test_reg_primitives...\n");

    // Reg<T>
    Reg<uint32_t> r(10);
    TEST_ASSERT(r.read() == 10, "Reg init");
    r.write(20);
    TEST_ASSERT(r.read() == 10, "Reg q unchanged before posedge");
    r.posedge();
    TEST_ASSERT(r.read() == 20, "Reg q updated after posedge");
    r.reset();
    TEST_ASSERT(r.read() == 10, "Reg reset restored init");

    // RegEnable<T>
    RegEnable<uint64_t> re(100);
    re.update(200, false);
    re.posedge();
    TEST_ASSERT(re.read() == 100, "RegEnable without en does not update");
    re.update(200, true);
    re.posedge();
    TEST_ASSERT(re.read() == 200, "RegEnable with en updates");
    re.posedge();
    TEST_ASSERT(re.read() == 200, "en auto-clears on posedge");

    // Size-gated Reg<T> / RegInit<T> / ZeroReg<T> compression & reset parity
    struct BigNonZeroDefault {
        uint32_t a = 0xCAFEBABEu;
        uint64_t b = 0x123456789ABCDEF0ULL;
        bool c = true;
    };
    static_assert(sizeof(Reg<BigNonZeroDefault>) == 2 * sizeof(BigNonZeroDefault),
                  "Large Reg<T> must drop init_val");
    static_assert(sizeof(RegInit<BigNonZeroDefault>) == 3 * sizeof(BigNonZeroDefault),
                  "RegInit<T> must retain init_val");
    static_assert(sizeof(ZeroReg<uint64_t>) == 2 * sizeof(uint64_t),
                  "ZeroReg<uint64_t> must drop init_val");
    static_assert(sizeof(ZeroReg<bool>) == 2 * sizeof(bool),
                  "ZeroReg<bool> must drop init_val");
    static_assert(sizeof(RegEnable<BigNonZeroDefault>) < 3 * sizeof(BigNonZeroDefault),
                  "Large RegEnable<T> must drop init_val");

    Reg<BigNonZeroDefault> br;
    TEST_ASSERT(br.read().a == 0xCAFEBABEu && br.read().b == 0x123456789ABCDEF0ULL && br.read().c,
                "Large Reg preserves non-zero default member initializers");
    br.write(BigNonZeroDefault{1u, 2ULL, false});
    br.posedge();
    TEST_ASSERT(br.read().a == 1u && br.read().b == 2ULL && !br.read().c,
                "Large Reg latches written value");
    br.reset();
    TEST_ASSERT(br.read().a == 0xCAFEBABEu && br.read().b == 0x123456789ABCDEF0ULL && br.read().c,
                "Large Reg reset restores default member initializers");

    RegEnable<BigNonZeroDefault> bre;
    bre.update(BigNonZeroDefault{9u, 10ULL, false}, false);
    bre.posedge();
    TEST_ASSERT(bre.read().a == 0xCAFEBABEu, "Large RegEnable without en does not update");
    bre.update(BigNonZeroDefault{9u, 10ULL, false}, true);
    bre.posedge();
    TEST_ASSERT(bre.read().a == 9u && bre.read().b == 10ULL && !bre.read().c,
                "Large RegEnable with en updates");
    bre.reset();
    TEST_ASSERT(bre.read().a == 0xCAFEBABEu && bre.read().b == 0x123456789ABCDEF0ULL && bre.read().c && !bre.en,
                "Large RegEnable reset restores defaults and clears en");

    RegInit<BigNonZeroDefault> bri(BigNonZeroDefault{99u, 88ULL, false});
    bri.write(BigNonZeroDefault{1u, 2ULL, true});
    bri.posedge();
    TEST_ASSERT(bri.read().a == 1u, "RegInit latches written value");
    bri.reset();
    TEST_ASSERT(bri.read().a == 99u && bri.read().b == 88ULL && !bri.read().c,
                "RegInit reset restores custom init_val");

    RegEnableInit<BigNonZeroDefault> brei(BigNonZeroDefault{55u, 66ULL, false});
    brei.update(BigNonZeroDefault{1u, 2ULL, true}, true);
    brei.posedge();
    TEST_ASSERT(brei.read().a == 1u, "RegEnableInit latches written value");
    brei.reset();
    TEST_ASSERT(brei.read().a == 55u && brei.read().b == 66ULL && !brei.read().c && !brei.en,
                "RegEnableInit reset restores custom init_val and clears en");

    ZeroReg<uint64_t> zr;
    zr.write(42ULL);
    zr.posedge();
    TEST_ASSERT(zr.read() == 42ULL, "ZeroReg latches value");
    zr.reset();
    TEST_ASSERT(zr.read() == 0ULL, "ZeroReg reset clears to zero");

    ZeroRegEnable<uint64_t> zre;
    zre.update(77ULL, true);
    zre.posedge();
    TEST_ASSERT(zre.read() == 77ULL, "ZeroRegEnable latches value");
    zre.reset();
    TEST_ASSERT(zre.read() == 0ULL && !zre.en, "ZeroRegEnable reset clears to zero");

    // ValidHold
    ValidHold vh(false);
    TEST_ASSERT(!vh.valid(), "ValidHold init false");

    // infire asserts valid
    vh.evalComb(true, false, false);
    vh.posedge();
    TEST_ASSERT(vh.valid(), "ValidHold valid after infire");

    // holds valid across idle cycles
    vh.evalComb(false, false, false);
    vh.posedge();
    TEST_ASSERT(vh.valid(), "ValidHold holds valid high");

    // outfire clears valid
    vh.evalComb(false, true, false);
    vh.posedge();
    TEST_ASSERT(!vh.valid(), "ValidHold cleared after outfire");

    // Priority test: infire > outfire
    vh.evalComb(true, true, false);
    vh.posedge();
    TEST_ASSERT(vh.valid(), "infire overrides outfire");

    // Priority test: flush > infire
    vh.evalComb(true, false, true);
    vh.posedge();
    TEST_ASSERT(!vh.valid(), "flush overrides infire");

    // DelayN<uint32_t, 3>
    DelayN<uint32_t, 3> d3(0);
    // Cycle 0: input 1
    d3.evalComb(1);
    d3.posedge();
    // Cycle 1: input 2
    d3.evalComb(2);
    d3.posedge();
    // Cycle 2: input 3
    d3.evalComb(3);
    d3.posedge();
    // Cycle 3: input 4 -> output should be 1
    uint32_t delayed = d3.evalComb(4);
    TEST_ASSERT(delayed == 1, "DelayN<3> produces 3-cycle delayed value");
    d3.posedge();
    // Cycle 4 -> output should be 2
    delayed = d3.evalComb(5);
    TEST_ASSERT(delayed == 2, "DelayN<3> produces second delayed value");

    std::printf("[PASS] test_reg_primitives\n");
}

// =========================================================================
// Suite 4: CircularQueuePtr Tests
// =========================================================================

void test_circular_queue_ptr_pow2() {
    std::printf("[RUN ] test_circular_queue_ptr_pow2 (Entries=64)...\n");
    CircularQueuePtr<64> enq(false, 0);
    CircularQueuePtr<64> deq(false, 0);

    TEST_ASSERT(CircularQueuePtr<64>::isEmpty(enq, deq), "Initially empty");
    TEST_ASSERT(!CircularQueuePtr<64>::isFull(enq, deq), "Initially not full");
    TEST_ASSERT(CircularQueuePtr<64>::distanceBetween(enq, deq) == 0, "Distance 0");

    // Advance enq by 63
    enq = enq + 63;
    TEST_ASSERT(enq.value == 63 && !enq.flag, "enq at 63");
    TEST_ASSERT(CircularQueuePtr<64>::distanceBetween(enq, deq) == 63, "Distance 63");

    // Advance 1 more -> rollover to flag=true, value=0
    enq = enq + 1;
    TEST_ASSERT(enq.value == 0 && enq.flag, "Rollover: flag inverted, value 0");
    TEST_ASSERT(CircularQueuePtr<64>::isFull(enq, deq), "Full test: flag differs, value equal");
    TEST_ASSERT(!CircularQueuePtr<64>::isEmpty(enq, deq), "Not empty when full");
    TEST_ASSERT(CircularQueuePtr<64>::distanceBetween(enq, deq) == 64, "Distance 64");

    // Subtraction
    CircularQueuePtr<64> p1(true, 0);
    CircularQueuePtr<64> p2 = p1 - 1;
    TEST_ASSERT(!p2.flag && p2.value == 63, "{true, 0} - 1 == {false, 63}");

    std::printf("[PASS] test_circular_queue_ptr_pow2\n");
}

void test_circular_queue_ptr_non_pow2() {
    std::printf("[RUN ] test_circular_queue_ptr_non_pow2 (Entries=96, 120, 352)...\n");

    // Test RAR 96 entries
    {
        CircularQueuePtr<96> ptr(false, 0);
        for (uint32_t i = 1; i < 96; ++i) {
            ptr = ptr + 1;
            TEST_ASSERT(ptr.value == i && !ptr.flag, "Advance within non-pow2 boundary");
        }
        ptr = ptr + 1;
        TEST_ASSERT(ptr.value == 0 && ptr.flag, "Rollover at 96 via modular diff");

        // Same flag: enq ahead of deq
        CircularQueuePtr<96> deq1(false, 10);
        CircularQueuePtr<96> enq1(false, 25);
        TEST_ASSERT(enq1 > deq1, "Ordering: enq1 > deq1 within same flag");
        TEST_ASSERT(deq1 < enq1, "Ordering: deq1 < enq1 within same flag");
        TEST_ASSERT(CircularQueuePtr<96>::distanceBetween(enq1, deq1) == 15, "Distance 15");

        // Across wrap: enq wrapped to true, deq still at false
        CircularQueuePtr<96> deq2(false, 80);
        CircularQueuePtr<96> enq2(true, 10);
        TEST_ASSERT(CircularQueuePtr<96>::distanceBetween(enq2, deq2) == 96 + 10 - 80, "Distance across wrap = 26");
        TEST_ASSERT(enq2 > deq2, "Ordering: enq2 > deq2 across wrap");
        TEST_ASSERT(deq2 < enq2, "Ordering: deq2 < enq2 across wrap");
    }

    // Test VLQ 120 entries
    {
        CircularQueuePtr<120> p(false, 115);
        p = p + 8; // 115 + 8 = 123 -> diff = 123 - 120 = 3
        TEST_ASSERT(p.value == 3 && p.flag, "Non-power-of-2 multi-step wrap at 120");

        CircularQueuePtr<120> back = p - 8;
        TEST_ASSERT(back.value == 115 && !back.flag, "Subtraction across wrap boundary");
    }

    // Test ROB 352 entries
    {
        CircularQueuePtr<352> rob_head(false, 0);
        CircularQueuePtr<352> rob_tail(false, 0);

        // Advance tail in 8-wide increments
        for (int step = 0; step < 44; ++step) {
            rob_tail += 8;
        }
        // 44 * 8 = 352
        TEST_ASSERT(rob_tail.value == 0 && rob_tail.flag, "ROB tail wraps at 352");
        TEST_ASSERT(CircularQueuePtr<352>::isFull(rob_tail, rob_head), "ROB is full");
        TEST_ASSERT(CircularQueuePtr<352>::distanceBetween(rob_tail, rob_head) == 352, "Distance 352");
        TEST_ASSERT(CircularQueuePtr<352>::hasFreeEntries(rob_tail, rob_head) == 0, "0 free entries");

        // Retire 8
        rob_head += 8;
        TEST_ASSERT(!CircularQueuePtr<352>::isFull(rob_tail, rob_head), "No longer full after commit");
        TEST_ASSERT(CircularQueuePtr<352>::hasFreeEntries(rob_tail, rob_head) == 8, "8 free entries");
    }

    std::printf("[PASS] test_circular_queue_ptr_non_pow2\n");
}

// =========================================================================
// Suite 5: ResetGen Tests
// =========================================================================

void test_reset_gen_3_cycle_deassertion() {
    std::printf("[RUN ] test_reset_gen_3_cycle_deassertion...\n");
    ResetGen<3> rst;
    rst.reset();
    TEST_ASSERT(rst.isReset(), "ResetGen initially asserted");

    // Keep reset asserted
    rst.evalComb(true);
    rst.posedge(true);
    TEST_ASSERT(rst.isReset(), "Remains asserted");

    // Drop raw reset to 0
    // Cycle 1:
    rst.evalComb(false);
    TEST_ASSERT(rst.isReset(), "Cycle 1: output reset stays asserted");
    rst.posedge(false);
    TEST_ASSERT(rst.isReset(), "Cycle 1: post-posedge stays asserted");

    // Cycle 2:
    rst.evalComb(false);
    TEST_ASSERT(rst.isReset(), "Cycle 2: output reset stays asserted");
    rst.posedge(false);
    TEST_ASSERT(rst.isReset(), "Cycle 2: post-posedge stays asserted");

    // Cycle 3:
    rst.evalComb(false);
    TEST_ASSERT(rst.isReset(), "Cycle 3: output reset stays asserted during comb phase");
    rst.posedge(false);
    // On the 3rd posedge, pipe_reset shifts out last 1, output drops to 0!
    TEST_ASSERT(!rst.isReset(), "Cycle 3: output reset synchronously released after 3 posedges!");

    // Asynchronous reassertion test
    rst.evalComb(true);
    TEST_ASSERT(rst.isReset(), "Asynchronous assertion: immediately high on evalComb");

    std::printf("[PASS] test_reset_gen_3_cycle_deassertion\n");
}

// =========================================================================
// Suite 6: SimTop, Memory Mapping, and Springboard Jump Tests
// =========================================================================

void test_sim_top_and_memory_mapping() {
    std::printf("[RUN ] test_sim_top_and_memory_mapping...\n");

    SimTop sim(16 * 1024 * 1024); // 16MB RAM
    sim.reset();

    // 1. Verify Flash memory mapping and boot springboard
    AXI4Flash* flash = sim.getFlash();
    TEST_ASSERT(flash->contains(0x10000000ULL), "Flash contains 0x10000000");
    TEST_ASSERT(flash->contains(0x10000014ULL), "Flash contains springboard jump address");
    TEST_ASSERT(!flash->contains(0x08000000ULL), "Flash does not contain low address");
    TEST_ASSERT(!flash->contains(0x80000000ULL), "Flash does not contain RAM address");

    // Check springboard instructions
    uint32_t i0 = flash->read32(0x10000000ULL);
    uint32_t i1 = flash->read32(0x10000004ULL);
    uint32_t i4 = flash->read32(0x10000010ULL);
    uint32_t i5 = flash->read32(0x10000014ULL);

    TEST_ASSERT(i0 == 0x74446073u, "Instruction 0: csrrsi x0, mnstatus, 8");
    TEST_ASSERT(i1 == 0x0010029bu, "Instruction 1: addiw t0, zero, 1");
    TEST_ASSERT(i4 == 0x01f29293u, "Instruction 4: slli t0, t0, 31 (targets 0x80000000)");
    TEST_ASSERT(i5 == 0x00028067u, "Instruction 5: jr t0 (jump to RAM entry)");

    // 2. Verify RAM mapping and read/write
    AXI4RAM* ram = sim.getRam();
    TEST_ASSERT(ram->contains(0x80000000ULL), "RAM contains 0x80000000");
    TEST_ASSERT(ram->contains(0x80001000ULL), "RAM contains 0x80001000");

    ram->write32(0x80000000ULL, 0x12345678u);
    TEST_ASSERT(ram->read32(0x80000000ULL) == 0x12345678u, "RAM write/read 32");

    ram->write64(0x80000008ULL, 0xCAFEBABE11223344ULL);
    TEST_ASSERT(ram->read64(0x80000008ULL) == 0xCAFEBABE11223344ULL, "RAM write/read 64");

    // 3. SimTop two-phase clocking and ResetGen release
    TEST_ASSERT(sim.isCoreInReset(), "Core starts in reset");

    // Release raw reset
    sim.setRawReset(false);

    // Step 1
    sim.step(1);
    TEST_ASSERT(sim.getCycle() == 1, "Cycle 1");
    TEST_ASSERT(sim.isCoreInReset(), "Core in reset during cycle 1");

    // Step 2
    sim.step(1);
    TEST_ASSERT(sim.getCycle() == 2, "Cycle 2");
    TEST_ASSERT(sim.isCoreInReset(), "Core in reset during cycle 2");

    // Step 3
    sim.step(1);
    TEST_ASSERT(sim.getCycle() == 3, "Cycle 3");
    TEST_ASSERT(!sim.isCoreInReset(), "Core released from reset at cycle 3!");

    // Step 10 more cycles
    sim.step(10);
    TEST_ASSERT(sim.getCycle() == 13, "Cycle 13 reached");
    TEST_ASSERT(!sim.isCoreInReset(), "Core remains running");

    // 4. Test Difftest hook dynamic loading
    const char* nemu_so = "/home/xuejing/workbench/kmhv3/rtl/ready-to-run/riscv64-nemu-interpreter-so";
    bool loaded = sim.initDifftest(nemu_so);
    if (loaded) {
        std::printf("[INFO] NEMU Difftest shared library loaded successfully via dlmopen!\n");
        TEST_ASSERT(sim.isDifftestLoaded(), "Difftest active");
        TEST_ASSERT(sim.getDifftestHooks().step != nullptr, "difftest_exec hook bound");
        TEST_ASSERT(sim.getDifftestHooks().regcpy != nullptr, "difftest_regcpy hook bound");
        sim.closeDifftest();
        TEST_ASSERT(!sim.isDifftestLoaded(), "Difftest cleanly closed");
    } else {
        std::printf("[WARN] NEMU Difftest so could not be loaded directly\n");
    }

    std::printf("[PASS] test_sim_top_and_memory_mapping\n");
}

// =========================================================================
// Main Entry Point
// =========================================================================

int main() {
    std::printf("========================================================\n");
    std::printf("Running KMHv3 Milestone 2 Unit Verification Suite\n");
    std::printf("========================================================\n");

    test_decoupled_bundle();
    test_skid_buffer_throughput_0_bubble();
    test_skid_buffer_backpressure_and_flush();

    test_sram_template_basic_and_latency();
    test_sram_template_conflict_policies();

    test_reg_primitives();

    test_circular_queue_ptr_pow2();
    test_circular_queue_ptr_non_pow2();

    test_reset_gen_3_cycle_deassertion();

    test_sim_top_and_memory_mapping();

    std::printf("========================================================\n");
    std::printf("ALL MILESTONE 2 UNIT TESTS PASSED SUCCESSFULLY! (0 errors)\n");
    std::printf("========================================================\n");
    return 0;
}
