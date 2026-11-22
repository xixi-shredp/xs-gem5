#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <vector>
#include <memory>

#include "cpu/kmhv3/frontend/frontend.hh"
#include "cpu/kmhv3/ctrlblock/ctrlblock.hh"
#include "cpu/kmhv3/backend/backend.hh"
#include "cpu/kmhv3/mem/memblock.hh"
#include "cpu/kmhv3/uncore/coupled_l2.hh"
#include "cpu/kmhv3/uncore/open_llc.hh"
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

void test_frontend_pipeline() {
    std::printf("[RUN ] test_frontend_pipeline...\n");
    auto frontend = std::make_unique<Frontend>(0x10000000ULL);
    frontend->reset(true);
    TEST_ASSERT(frontend->in_reset, "Frontend in reset");
    TEST_ASSERT(frontend->pc == 0x10000000ULL, "Reset vector");

    frontend->reset(false);
    TEST_ASSERT(!frontend->in_reset, "Frontend deassert reset");
    TEST_ASSERT(frontend->ptw_ready, "PTW ready");
    TEST_ASSERT(frontend->icache_ctrl_ready, "ICache ctrl ready");

    // Advance 5 cycles
    for (int i = 0; i < 5; ++i) {
        frontend->posedge();
    }
    TEST_ASSERT(frontend->pc == (0x10000000ULL + 5 * 32), "PC advanced sequentially");

    // Test Redirect
    frontend->redirect(0x80000000ULL);
    TEST_ASSERT(frontend->pc == 0x80000000ULL, "Redirected to 0x80000000");
    frontend->posedge();
    TEST_ASSERT(frontend->pc == 0x80000000ULL, "Redirect settled");
    frontend->posedge();
    TEST_ASSERT(frontend->pc == 0x80000020ULL, "PC advanced from target");

    // Test FTQ
    auto* ftq = frontend->getFTQ();
    TEST_ASSERT(ftq->isEmpty(), "FTQ starts empty");
    FTQ::Entry e{};
    e.start_pc = 0x80000000ULL;
    e.target_pc = 0x80000020ULL;
    TEST_ASSERT(ftq->enqueue(e), "FTQ enqueue");
    TEST_ASSERT(ftq->count() == 1, "FTQ count 1");

    // Test IBuffer
    auto* ibuf = frontend->getIBuffer();
    TEST_ASSERT(ibuf->isEmpty(), "IBuffer starts empty");
    IBuffer::Instruction inst{};
    inst.pc = 0x80000000ULL;
    inst.raw_inst = 0x0010029b; // addiw t0, zero, 1
    TEST_ASSERT(ibuf->push(inst), "IBuffer push");
    TEST_ASSERT(ibuf->countEntries() == 1, "IBuffer count 1");

    // Test BPU
    auto* bpu = frontend->getBPU();
    bpu->update(0x80000040ULL, true, 0x80000100ULL, true, false, false);
    auto pred = bpu->predict(0x80000040ULL);
    TEST_ASSERT(pred.taken && pred.target == 0x80000100ULL, "BPU predict hit");

    std::printf("[PASS] test_frontend_pipeline\n");
}

void test_ctrlblock_pipeline() {
    std::printf("[RUN ] test_ctrlblock_pipeline...\n");
    auto cb = std::make_unique<CtrlBlock>();
    cb->reset(true);
    TEST_ASSERT(cb->in_reset, "CtrlBlock in reset");

    cb->reset(false);
    TEST_ASSERT(!cb->in_reset, "CtrlBlock deassert reset");

    // 1. Decode & Fusion
    auto* dec = cb->getDecode();
    std::array<IBuffer::Instruction, Decode::DecodeWidth> inst_bundle{};
    // Pair: LUI + ADDI (fusible)
    inst_bundle[0].pc = 0x80000000ULL;
    inst_bundle[0].raw_inst = 0x100002b7; // lui t0, 0x10000
    inst_bundle[0].valid = true;
    inst_bundle[1].pc = 0x80000004ULL;
    inst_bundle[1].raw_inst = 0x00028293; // addi t0, t0, 0
    inst_bundle[1].valid = true;
    size_t count = dec->decodeBundle(inst_bundle, 2);
    TEST_ASSERT(count == 2, "Decoded 2 instructions");
    TEST_ASSERT(dec->getDecodedUops()[0].is_fused && dec->getDecodedUops()[1].is_fused, "Fusion detected");

    // 2. Rename & Snapshots Lifecycle
    auto* rename = cb->getRename();
    TEST_ASSERT(rename->canAllocate(2, 0), "FreeList has entries (224 pregs)");
    auto u0 = dec->getDecodedUops()[0];

    // Allocate all 4 snapshots
    uint8_t s0 = rename->takeSnapshot();
    uint8_t s1 = rename->takeSnapshot();
    uint8_t s2 = rename->takeSnapshot();
    uint8_t s3 = rename->takeSnapshot();
    TEST_ASSERT(s0 == 0 && s1 == 1 && s2 == 2 && s3 == 3, "4 Snapshots allocated sequentially");

    // Test restoreSnapshot(2) restores post-branch state at slot 2 and reclaims younger slot 3
    rename->restoreSnapshot(2);
    uint8_t s_reused = rename->takeSnapshot();
    TEST_ASSERT(s_reused == 3, "Younger snapshot slot 3 reclaimed after restoreSnapshot(2)");

    // Test freeSnapshot allows committing branch to release snapshot slot and wrap circularly
    rename->freeSnapshot(0);
    uint8_t s_wrapped = rename->takeSnapshot();
    TEST_ASSERT(s_wrapped == 0, "Snapshot slot 0 reused after freeSnapshot(0) via circular wrap");

    // Test 1:1 RTL SnapshotGenerator<uint32_t> circular flushVec rollback
    SnapshotGenerator<uint32_t> rtl_snpt;
    rtl_snpt.reset();
    for (uint32_t i = 0; i < 4; ++i) {
        rtl_snpt.evalComb(true, 100u + i, false, false, {false, false, false, false});
        rtl_snpt.posedge();
    }
    // Commit slot 0, enqueue wrapped slot 0
    rtl_snpt.evalComb(false, 0, true, false, {false, false, false, false});
    rtl_snpt.posedge();
    rtl_snpt.evalComb(true, 200u, false, false, {false, false, false, false});
    rtl_snpt.posedge();
    // Flush slots 2, 3, and wrapped 0 (keeping slot 1)
    rtl_snpt.evalComb(false, 0, false, true, {true, false, true, true});
    rtl_snpt.posedge();
    TEST_ASSERT(rtl_snpt.valids()[1] && !rtl_snpt.valids()[2] && !rtl_snpt.valids()[3] && !rtl_snpt.valids()[0],
                "RTL SnapshotGenerator flushed younger wrapped slots cleanly");

    TEST_ASSERT(rename->renameUop(u0), "Rename uop0");
    TEST_ASSERT(u0.pdest >= 32, "Allocated physical register >= 32");

    // 3. Dispatch Buffer
    auto* disp = cb->getDispatch();
    TEST_ASSERT(disp->canAccept(1), "Dispatch can accept");
    TEST_ASSERT(disp->push(u0), "Dispatch push uop");
    TEST_ASSERT(disp->getCount() == 1, "Dispatch count 1");

    // 4. ROB Lifecycle & Redirect Deassertion Recovery
    auto* rob = cb->getROB();
    TEST_ASSERT(rob->isEmpty(), "ROB starts empty");
    TEST_ASSERT(rob->canAccept(8), "ROB can accept 8");
    TEST_ASSERT(rob->canAcceptForDispatch(), "ROB can accept for dispatch (< 344)");
    uint16_t rob_idx = 0;
    TEST_ASSERT(rob->enqueueUop(u0, rob_idx), "ROB enqueue uop");
    TEST_ASSERT(rob->getCount() == 1, "ROB count 1");
    rob->setCompleted(rob_idx, 0x1234);
    std::array<ROB::RobEntry, ROB::CommitWidth> cmt_batch{};
    size_t cmt_count = rob->commitBatch(cmt_batch, 8);
    TEST_ASSERT(cmt_count == 1, "ROB committed 1 uop");
    TEST_ASSERT(rob->isEmpty(), "ROB empty after commit");

    // Test ROB Redirect deassertion & unfreeze recovery
    rob->enqueueUop(u0, rob_idx);
    rob->redirect(rob_idx);
    rob->evalComb();
    rob->posedge();
    rob->evalComb();
    TEST_ASSERT(!rob->redirect_valid, "ROB redirect_valid must deassert on rising clock edge");
    TEST_ASSERT(!rob->canAccept(), "ROB stalled during walk cycles");

    // Advance walk cycles (`evalComb` + `posedge`) until ROB walk completes and recovers
    for (int i = 0; i < 10; ++i) {
        rob->evalComb();
        rob->posedge();
    }
    rob->evalComb();
    TEST_ASSERT(rob->canAccept(), "ROB canAccept must recover after redirect walk completes");
    TEST_ASSERT(rob->io_enq_canAccept, "ROB io_enq_canAccept cleanly recovered");

    // 5. LsqEnqCtrl
    auto* lsq_ctrl = cb->getLsqEnqCtrl();
    TEST_ASSERT(lsq_ctrl->canAccept(1, 1), "LSQ ctrl can accept");
    TEST_ASSERT(lsq_ctrl->allocate(true, false), "Allocated 1 load");
    TEST_ASSERT(lsq_ctrl->getLoadCount() == 1, "LSQ load count 1");

    // 6. Redirect Generator
    auto* rgen = cb->getRedirectGen();
    RedirectGenerator::RedirectRequest r1{true, RedirectGenerator::RedirectLevel::BranchMispredict, 0x80000040ULL, 1, 0, 10};
    RedirectGenerator::RedirectRequest r2{true, RedirectGenerator::RedirectLevel::Exception, 0x80000080ULL, 2, 0, 20};
    rgen->requestRedirect(r1);
    TEST_ASSERT(rgen->getRedirect().target_pc == 0x80000040ULL, "Redirect level 1 recorded");
    rgen->requestRedirect(r2); // Exception overrides branch mispredict
    TEST_ASSERT(rgen->getRedirect().target_pc == 0x80000080ULL, "Exception higher priority");

    std::printf("[PASS] test_ctrlblock_pipeline\n");
}

void test_backend_and_memblock() {
    std::printf("[RUN ] test_backend_and_memblock...\n");

    // Backend
    auto backend = std::make_unique<Backend>();
    backend->reset(true);
    TEST_ASSERT(backend->in_reset, "Backend in reset");
    backend->reset(false);
    TEST_ASSERT(backend->iq_ready, "Backend IQ ready");

    auto* int_reg = backend->getIntRegion();
    int_reg->writePreg(1, 42);
    TEST_ASSERT(int_reg->readPreg(1) == 42, "Read written preg");
    int_reg->writePreg(0, 999);
    TEST_ASSERT(int_reg->readPreg(0) == 0, "Preg x0 is hardwired to 0");

    // MemBlock
    auto memblock = std::make_unique<MemBlock>();
    memblock->reset(true);
    TEST_ASSERT(memblock->in_reset, "MemBlock in reset");
    memblock->reset(false);
    TEST_ASSERT(memblock->can_accept_lsq, "MemBlock can accept LSQ");
    TEST_ASSERT(memblock->issue_ready, "MemBlock issue ready");

    // LSQ
    auto* lsq = memblock->getLSQ();
    uint16_t vlq_id = 0;
    TEST_ASSERT(lsq->allocLoad(0, 32, vlq_id), "LSQ alloc load");
    TEST_ASSERT(lsq->getVlqCount() == 1, "VLQ count 1");
    lsq->rollback();
    TEST_ASSERT(lsq->getVlqCount() == 0, "VLQ count 0 after rollback");

    // SBuffer Byte-Level Coalescing & Drain Bounds
    auto* sbuf = memblock->getSBuffer();
    sbuf->reset(false);
    TEST_ASSERT(sbuf->canAccept(), "SBuffer can accept");

    // Byte-level coalescing: store byte 0 (0xAA) then byte 1 (0xBB00)
    TEST_ASSERT(sbuf->push(0x80001000ULL, 0xAAULL, 0x01), "SBuffer push byte 0");
    TEST_ASSERT(sbuf->push(0x80001000ULL, 0xBB00ULL, 0x02), "SBuffer coalesce byte 1");
    TEST_ASSERT(sbuf->getCount() == 1, "SBuffer coalesced into 1 entry");
    TEST_ASSERT(sbuf->getEntries()[0].byte_mask == 0x03ULL, "64B SBuffer byte_mask coalesced to 0x03");
    TEST_ASSERT(sbuf->hasBytes(0x80001000ULL, 2), "SBuffer covers coalesced 2-byte store");
    uint64_t dr_addr = 0, dr_data = 0; uint8_t dr_mask = 0;
    TEST_ASSERT(sbuf->drainOne(dr_addr, dr_data, dr_mask), "SBuffer drain coalesced line");
    TEST_ASSERT(dr_addr == 0x80001000ULL, "Drained cacheline addr match");

    // SBuffer Search Bounds after drain
    sbuf->reset(false);
    sbuf->push(0x1000ULL, 0x11ULL, 0xFF);
    sbuf->push(0x2000ULL, 0x22ULL, 0xFF);
    sbuf->push(0x3000ULL, 0x33ULL, 0xFF);
    TEST_ASSERT(sbuf->getCount() == 3, "Pushed 3 entries");
    sbuf->drainOne(dr_addr, dr_data, dr_mask); // Drains slot 0
    TEST_ASSERT(sbuf->getCount() == 2, "Drained 1 entry, count = 2");
    // Push matching slot 2 (0x3000): must search all slots and coalesce
    sbuf->push(0x3000ULL, 0x44ULL, 0x01);
    TEST_ASSERT(sbuf->getCount() == 2, "Coalesced into slot 2 without duplicate entry");

    // 1:1 RTL PTW Multi-Level Page Walk (Sv39 Level 2 -> Level 1 Megapage Leaf)
    auto* ptw = memblock->getPTW();
    ptw->reset(true);
    ptw->evalComb();
    ptw->posedge();
    ptw->reset(false);
    ptw->io_csr_satp_mode = 8; // Sv39
    ptw->io_csr_satp_ppn = 0x80000ULL;
    ptw->io_pmp_resp_ld = false;
    ptw->io_pmp_resp_mmio = false;
    ptw->evalComb();
    TEST_ASSERT(ptw->isIdle() && ptw->io_req_ready, "PTW starts idle and ready");

    // Issue Sv39 walk request for VPN 0x12345
    ptw->io_req_valid = true;
    ptw->io_req_bits_req_info_vpn = 0x12345ULL;
    ptw->io_req_bits_req_info_source = 1;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_req_valid = false;

    // Cycle through PMP check -> Level 2 memory request
    for (int i = 0; i < 4 && !ptw->io_mem_req_valid; ++i) {
        ptw->evalComb();
        ptw->posedge();
    }
    TEST_ASSERT(!ptw->isIdle() && ptw->io_mem_req_valid, "PTW issued Level 2 memory walk request");
    ptw->io_mem_req_ready = true;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_mem_req_ready = false;

    // Return Level 2 non-leaf PDE pointing to PPN 0x90000
    uint64_t inter_pte = (0x90000ULL << 10) | 0x1ULL; // V=1, non-leaf
    ptw->io_mem_resp_valid = true;
    ptw->io_mem_resp_bits = inter_pte;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_mem_resp_valid = false;

    // Advance to Level 1 memory request
    for (int i = 0; i < 4 && !ptw->io_mem_req_valid; ++i) {
        ptw->evalComb();
        ptw->posedge();
    }
    TEST_ASSERT(ptw->io_mem_req_valid && ptw->getCurrentLevel() == 1, "PTW decremented walk level to 1");
    ptw->io_mem_req_ready = true;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_mem_req_ready = false;

    // Return Level 1 megapage leaf PTE (PPN=0xA0000, D=1, A=1, W=1, R=1, V=1)
    uint64_t leaf_pte = (0xA0000ULL << 10) | 0xC7ULL;
    ptw->io_mem_resp_valid = true;
    ptw->io_mem_resp_bits = leaf_pte;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_mem_resp_valid = false;

    for (int i = 0; i < 4 && !ptw->io_resp_valid; ++i) {
        ptw->evalComb();
        ptw->posedge();
    }
    TEST_ASSERT(ptw->io_resp_valid, "PTW asserted io_resp_valid on megapage leaf PTE");
    ptw->io_resp_ready = true;
    ptw->evalComb();
    ptw->posedge();
    ptw->io_resp_ready = false;
    ptw->evalComb();
    TEST_ASSERT(ptw->isIdle(), "PTW returned to idle after response handshake");

    std::printf("[PASS] test_backend_and_memblock\n");
}

void test_uncore_and_sim_top() {
    std::printf("[RUN ] test_uncore_and_sim_top...\n");
    auto l2 = std::make_unique<CoupledL2>();
    l2->reset(true);
    TEST_ASSERT(!l2->isBankReady(0), "L2 bank 0 not ready in reset");
    l2->reset(false);
    TEST_ASSERT(l2->isBankReady(0) && l2->isBankReady(1) && l2->isBankReady(2) && l2->isBankReady(3), "All 4 L2 banks ready");

    auto llc = std::make_unique<OpenLLC>();
    llc->reset(true);
    TEST_ASSERT(!llc->isReady(), "OpenLLC not ready in reset");
    llc->reset(false);
    TEST_ASSERT(llc->isReady(), "OpenLLC ready");

    // SimTop Full Step
    auto sim_top = std::make_unique<SimTop>();
    TEST_ASSERT(sim_top->isCoreInReset(), "SimTop initial reset");
    // Run 10 cycles of reset deassertion
    sim_top->setRawReset(false);
    for (int i = 0; i < 5; ++i) {
        sim_top->step(1);
    }
    TEST_ASSERT(!sim_top->isCoreInReset(), "ResetGen released reset after 3 cycles");

    // Step 50 cycles
    sim_top->step(50);
    TEST_ASSERT(sim_top->getCycle() == 55, "Stepped 55 total cycles");

    // Full end-to-end 1:1 SimTop baremetal boot: Flash (0x10000000) -> RAM (0x80000000) -> GoodTrap (0x6b)
    auto e2e_sim = std::make_unique<SimTop>();
    e2e_sim->getFlash()->reset();
    const uint32_t prog[] = {
        0x02a00293u, // addi t0, zero, 42
        0x00000513u, // addi a0, zero, 0 (GoodTrap code = 0)
        0x0000006bu, // nemu_trap
        0x00000013u  // nop
    };
    e2e_sim->getRam()->write(AXI4RAM::DefaultBaseAddr, prog, sizeof(prog));
    e2e_sim->performColdBootReset(50);
    bool saw_trap = false;
    uint64_t trap_code = 0xDEADULL;
    for (int c = 0; c < 5000; ++c) {
        auto sum = e2e_sim->stepCycle();
        if (sum.has_trap) {
            saw_trap = true;
            trap_code = sum.trap_code;
            break;
        }
    }
    TEST_ASSERT(saw_trap && trap_code == 0, "End-to-end 1:1 SimTop executed Flash->RAM->GoodTrap");
    TEST_ASSERT(e2e_sim->getRetiredInsts() >= 4, "Retired Flash springboard + RAM instructions");

    std::printf("[PASS] test_uncore_and_sim_top (retired=%lu, cycle=%lu)\n",
                static_cast<unsigned long>(e2e_sim->getRetiredInsts()),
                static_cast<unsigned long>(e2e_sim->getCycle()));
}

int main() {
    std::cout << "========================================================\n";
    std::cout << "Running KMHv3 Milestone 3 Core Pipeline Unit Suite\n";
    std::cout << "========================================================\n";

    test_frontend_pipeline();
    test_ctrlblock_pipeline();
    test_backend_and_memblock();
    test_uncore_and_sim_top();

    std::cout << "========================================================\n";
    std::cout << "ALL MILESTONE 3 PIPELINE TESTS PASSED SUCCESSFULLY!\n";
    std::cout << "========================================================\n";
    return 0;
}
