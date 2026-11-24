#ifndef __CPU_KMHV3_TOP_SIM_TOP_HH__
#define __CPU_KMHV3_TOP_SIM_TOP_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

#include "cpu/kmhv3/top/axi4_flash.hh"
#include "cpu/kmhv3/top/axi4_ram.hh"
#include "cpu/kmhv3/top/reset_gen.hh"
#include "cpu/kmhv3/frontend/frontend.hh"
#include "cpu/kmhv3/ctrlblock/ctrlblock.hh"
#include "cpu/kmhv3/backend/backend.hh"
#include "cpu/kmhv3/mem/memblock.hh"
#include "cpu/kmhv3/uncore/coupled_l2.hh"
#include "cpu/kmhv3/uncore/open_llc.hh"
#include "cpu/kmhv3/uncore/soc_devices.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 Chisel Queue(entries=2, pipe=false, flow=false) matching Queue2_TLBundle*.sv.
 * Both enq_ready (~full) and deq_valid (~empty) are purely Moore (registered) outputs.
 */
template <typename T>
class TileQueue2 {
private:
    std::array<T, 2> ram{};
    Reg<uint8_t> enq_ptr{0};
    Reg<uint8_t> deq_ptr{0};
    Reg<bool> maybe_full{false};
    bool pending_write = false;
    uint8_t pending_waddr = 0;
    T pending_wdata{};

public:
    void reset() noexcept {
        ram = {};
        enq_ptr.reset();
        deq_ptr.reset();
        maybe_full.reset();
        pending_write = false;
    }

    [[nodiscard]] bool full() const noexcept {
        return (enq_ptr.read() == deq_ptr.read()) && maybe_full.read();
    }
    [[nodiscard]] bool empty() const noexcept {
        return (enq_ptr.read() == deq_ptr.read()) && !maybe_full.read();
    }
    [[nodiscard]] bool enqReady() const noexcept { return !full(); }
    [[nodiscard]] bool deqValid() const noexcept { return !empty(); }
    [[nodiscard]] const T& deqBits() const noexcept { return ram[deq_ptr.read() & 1u]; }

    void evalComb(bool enq_valid, const T& enq_bits, bool deq_ready) noexcept {
        bool do_enq = !full() && enq_valid;
        bool do_deq = deq_ready && !empty();
        pending_write = do_enq;
        if (do_enq) {
            pending_waddr = enq_ptr.read() & 1u;
            pending_wdata = enq_bits;
            enq_ptr.write(static_cast<uint8_t>(enq_ptr.read() ^ 1u));
        } else {
            enq_ptr.write(enq_ptr.read());
        }
        if (do_deq) {
            deq_ptr.write(static_cast<uint8_t>(deq_ptr.read() ^ 1u));
        } else {
            deq_ptr.write(deq_ptr.read());
        }
        if (do_enq != do_deq) {
            maybe_full.write(do_enq);
        } else {
            maybe_full.write(maybe_full.read());
        }
    }

    void posedge(bool rst) noexcept {
        if (rst) {
            reset();
            return;
        }
        if (pending_write) {
            ram[pending_waddr & 1u] = pending_wdata;
            pending_write = false;
        }
        enq_ptr.posedge();
        deq_ptr.posedge();
        maybe_full.posedge();
    }
};

template <typename T, size_t Depth>
class TileQueue2Chain {
private:
    std::array<TileQueue2<T>, Depth> stages{};

public:
    void reset() noexcept {
        for (auto& s : stages) s.reset();
    }

    [[nodiscard]] bool enqReady() const noexcept { return stages[0].enqReady(); }
    [[nodiscard]] bool deqValid() const noexcept { return stages[Depth - 1].deqValid(); }
    [[nodiscard]] const T& deqBits() const noexcept { return stages[Depth - 1].deqBits(); }

    void evalComb(bool in_valid, const T& in_bits, bool out_ready) noexcept {
        for (size_t i = 0; i < Depth; ++i) {
            bool ev = (i == 0) ? in_valid : stages[i - 1].deqValid();
            const T& eb = (i == 0) ? in_bits : stages[i - 1].deqBits();
            bool dr = (i + 1 == Depth) ? out_ready : stages[i + 1].enqReady();
            stages[i].evalComb(ev, eb, dr);
        }
    }

    void posedge(bool rst) noexcept {
        for (auto& s : stages) s.posedge(rst);
    }
};

/**
 * XSCore: Master Core Pipeline integrating Frontend, CtrlBlock, Backend, MemBlock,
 * and FrontendBridge (MemBlock.scala:280-310).
 */
class XSCore {
public:
    struct ICacheABundle {
        uint8_t source = 0;
        uint64_t address = 0;
        uint8_t user_alias = 0;
    };
    struct ICacheDBundle {
        uint8_t opcode = 0;
        uint8_t size = 6;
        uint8_t source = 0;
        bool denied = false;
        std::array<uint64_t, 4> data{};
        bool corrupt = false;
    };
    struct InstrUncacheABundle {
        uint64_t address = 0;
        bool user_memPageType_NC = false;
        bool user_memBackType_MM = false;
    };
    struct InstrUncacheDBundle {
        bool source = false;
        bool denied = false;
        uint64_t data = 0;
        bool corrupt = false;
    };
    struct ICacheCtrlABundle {
        uint8_t opcode = 0;
        uint8_t size = 0;
        uint8_t source = 0;
        uint32_t address = 0;
        uint8_t mask = 0;
        uint64_t data = 0;
    };
    struct ICacheCtrlDBundle {
        uint8_t opcode = 0;
        uint8_t size = 0;
        uint8_t source = 0;
        uint64_t data = 0;
    };

    // External XSCore IO signals (facing L2Top / XSTile)
    uint8_t io_hartId = 0;
    uint64_t io_reset_vector = DefaultConfigParams::FlashResetVector;
    Valid<uint64_t> io_clintTime{};
    BackendExternalInterruptIn io_extIntr{};
    bool io_l2_flush_done = false;
    std::array<L2ToL1HintBundle, 2> io_l2_hint{};
    L2TlbReqPortBundle io_l2_tlb_req{};
    PMPRespBundle io_l2_pmp_resp{};
    bool io_cpu_wfi = false;

    // FrontendBridge outer ports (after 2x Queue2 buffers in MemBlock.frontendBridge)
    TileQueue2Chain<ICacheABundle, 2> fb_icache_a{};
    TileQueue2Chain<ICacheDBundle, 2> fb_icache_d{};
    TileQueue2Chain<InstrUncacheABundle, 2> fb_iuncache_a{};
    TileQueue2Chain<InstrUncacheDBundle, 2> fb_iuncache_d{};
    TileQueue2Chain<ICacheCtrlABundle, 2> fb_ictrl_a{};
    TileQueue2Chain<ICacheCtrlDBundle, 2> fb_ictrl_d{};

    bool fb_icache_a_out_ready = false;
    bool fb_icache_d_in_valid = false;
    ICacheDBundle fb_icache_d_in_bits{};

    bool fb_iuncache_a_out_ready = false;
    bool fb_iuncache_d_in_valid = false;
    InstrUncacheDBundle fb_iuncache_d_in_bits{};

    bool fb_ictrl_a_in_valid = false;
    ICacheCtrlABundle fb_ictrl_a_in_bits{};
    bool fb_ictrl_d_out_ready = true;

private:
    std::unique_ptr<Frontend> frontend;
    std::unique_ptr<CtrlBlock> ctrlblock;
    std::unique_ptr<Backend> backend;
    std::unique_ptr<MemBlock> memblock;
    bool in_reset = true;

    void wireBackendAndMemToCtrl();
    void wireCtrlAndMemToBackend();
    void wireCtrlAndBackendToMem();
    void wireToFrontend();

public:
    XSCore();
    ~XSCore();

    void reset(bool rst);
    void evalComb(bool rst);
    void posedge(bool rst);

    [[nodiscard]] Frontend* getFrontend() noexcept { return frontend.get(); }
    [[nodiscard]] CtrlBlock* getCtrlBlock() noexcept { return ctrlblock.get(); }
    [[nodiscard]] Backend* getBackend() noexcept { return backend.get(); }
    [[nodiscard]] MemBlock* getMemBlock() noexcept { return memblock.get(); }
};

/**
 * XSTile: Wraps XSCore, L2Top (TLXbar_5, TLXbar_6, exact TLBuffers, DelayN), and CoupledL2.
 */
class XSTile {
public:
    struct CachedABeat {
        uint8_t opcode = 0;
        uint8_t param = 0;
        uint8_t size = 6;
        uint8_t source = 0;
        uint64_t address = 0;
        uint8_t user_reqSource = 0;
        uint8_t user_alias = 0;
        uint64_t user_vaddr = 0;
        bool user_needHint = false;
        bool echo_isKeyword = false;
        uint32_t mask = 0xFFFFFFFFu;
        std::array<uint64_t, 4> data{};
        bool corrupt = false;
    };
    struct CachedBBeat {
        uint8_t opcode = 6;
        uint8_t param = 0;
        uint64_t address = 0;
        std::array<uint64_t, 4> data{};
    };
    struct CachedCBeat {
        uint8_t opcode = 0;
        uint8_t param = 0;
        uint8_t size = 6;
        uint8_t source = 0;
        uint64_t address = 0;
        std::array<uint64_t, 4> data{};
        bool corrupt = false;
    };
    struct CachedDBeat {
        uint8_t opcode = 0;
        uint8_t param = 0;
        uint8_t size = 6;
        uint8_t source = 0;
        uint8_t sink = 0;
        bool denied = false;
        bool echo_isKeyword = false;
        std::array<uint64_t, 4> data{};
        bool corrupt = false;
    };
    struct CachedEBeat {
        uint8_t sink = 0;
    };
    struct UncachedABeat {
        uint8_t opcode = 4;
        uint8_t param = 0;
        uint8_t size = 3;
        uint8_t source = 0;
        uint64_t address = 0;
        bool user_memBackType_MM = false;
        bool user_memPageType_NC = false;
        uint8_t mask = 0xFFu;
        uint64_t data = 0;
        bool corrupt = false;
    };
    struct UncachedDBeat {
        uint8_t opcode = 1;
        uint8_t param = 0;
        uint8_t size = 3;
        uint8_t source = 0;
        bool sink = false;
        bool denied = false;
        uint64_t data = 0;
        bool corrupt = false;
    };

    // External XSTile inputs (from XSTop / SoC)
    uint8_t io_hartId = 0;
    uint16_t io_nodeID = 0;
    uint64_t io_reset_vector = DefaultConfigParams::FlashResetVector;
    Valid<uint64_t> io_clintTime{};
    BackendExternalInterruptIn io_extIntr{};

private:
    std::unique_ptr<XSCore> core;
    std::unique_ptr<CoupledL2> l2_cache;
    bool current_reset = true;

    // L2Top buffers & pipeline stages matching L2Top.sv:
    // 1) ptw_to_l2_buffer (TLBuffer_6: 1x Queue2 on A & D)
    TileQueue2<PtwTlBundleA> ptw_l2_buf_a{};
    TileQueue2<PtwTlBundleD> ptw_l2_buf_d{};

    // 2) xbar_l2_buffer (TLBuffer_14: 1x Queue2 per slice 0..3 on A, B, C, D, E)
    std::array<TileQueue2<CachedABeat>, 4> slice_buf_a{};
    std::array<TileQueue2<CachedBBeat>, 4> slice_buf_b{};
    std::array<TileQueue2<CachedCBeat>, 4> slice_buf_c{};
    std::array<TileQueue2<CachedDBeat>, 4> slice_buf_d{};
    std::array<TileQueue2<CachedEBeat>, 4> slice_buf_e{};

    // 3) Uncached buffers in L2Top.sv:
    //    - i_mmio_buffer (1) + inner_buffers..1 (2) = 3x Queue2 on InstrUncache
    TileQueue2Chain<UncachedABeat, 3> i_mmio_buf_a{};
    TileQueue2Chain<UncachedDBeat, 3> i_mmio_buf_d{};
    //    - inner_buffers_2..3 (2x Queue2) on Data Uncache
    TileQueue2Chain<UncachedABeat, 2> d_mmio_buf_a{};
    TileQueue2Chain<UncachedDBeat, 2> d_mmio_buf_d{};
    //    - inner_buffer_1 (1x Queue2) between mmio_xbar and CoupledL2.mmio_in
    TileQueue2<UncachedABeat> l2_mmio_buf_a{};
    TileQueue2<UncachedDBeat> l2_mmio_buf_d{};
    //    - icachectrl_port_opt (1x Queue2) between mmio_xbar and FrontendBridge.ictrl
    TileQueue2<XSCore::ICacheCtrlABundle> ictrl_mmio_buf_a{};
    TileQueue2<XSCore::ICacheCtrlDBundle> ictrl_mmio_buf_d{};

    // 4) TLXbar_5 & TLXbar_6 round-robin & multi-beat lock registers
    std::array<Reg<uint8_t>, 4> xbar5_a_mask{Reg<uint8_t>{0x7u}, Reg<uint8_t>{0x7u}, Reg<uint8_t>{0x7u}, Reg<uint8_t>{0x7u}};
    std::array<Reg<uint8_t>, 2> xbar5_b_mask{Reg<uint8_t>{0x3u}, Reg<uint8_t>{0x3u}};
    std::array<Reg<uint8_t>, 4> xbar5_d_mask{Reg<uint8_t>{0x3u}, Reg<uint8_t>{0x3u}, Reg<uint8_t>{0xFu}, Reg<uint8_t>{0xFu}};
    std::array<Reg<uint8_t>, 4> xbar5_d_beats_left{};
    std::array<Reg<uint8_t>, 4> xbar5_d_locked_src{};

    Reg<uint8_t> xbar6_a_mask{0x3u};

    // 5) L2Top DelayNWithValid_219 on clintTime + IntBuffer (1c reg) on interrupts + 2c reset_vector
    Reg<bool> clint_time_valid_reg{false};
    RegEnable<uint64_t> clint_time_bits_reg{0};
    DelayN<uint64_t, 2> reset_vec_delay{DefaultConfigParams::FlashResetVector};
    Reg<BackendExternalInterruptIn> tile_intr_buf{};

public:
    XSTile();
    ~XSTile();

    void reset();
    void evalComb(bool tile_reset);
    void posedge(bool tile_reset);

    [[nodiscard]] bool inReset() const noexcept { return current_reset; }
    [[nodiscard]] XSCore* getCore() noexcept { return core.get(); }
    [[nodiscard]] CoupledL2* getL2() noexcept { return l2_cache.get(); }
};

/**
 * XSTop: Wraps ResetGen<3>, XSTile, OpenLLC, and IntBuffer.
 */
class XSTop {
private:
    ResetGen<3> reset_gen;
    std::unique_ptr<XSTile> tile;
    std::unique_ptr<OpenLLC> llc;
    bool current_reset = true;

public:
    Valid<uint64_t> io_clintTime{};
    BackendExternalInterruptIn io_extIntr{};

    XSTop();
    ~XSTop();

    void reset();
    void evalComb(bool raw_reset);
    void posedge(bool raw_reset);

    [[nodiscard]] bool inReset() const noexcept { return reset_gen.isReset(); }
    [[nodiscard]] ResetGen<3>& getResetGen() noexcept { return reset_gen; }
    [[nodiscard]] XSTile* getTile() noexcept { return tile.get(); }
    [[nodiscard]] OpenLLC* getLLC() noexcept { return llc.get(); }
};

/**
 * XiangShanSim: Wraps XSTop, SoCUncoreBridge (OpenNCB + SoCMMIORouter), AXI4Flash, and AXI4RAM.
 */
class XiangShanSim {
public:
    static constexpr uint64_t RtcClockDiv = 100;

private:
    std::unique_ptr<XSTop> xs_top;
    std::unique_ptr<SoCUncoreBridge> soc_bridge;
    std::unique_ptr<AXI4Flash> flash;
    std::unique_ptr<AXI4RAM> ram;

    uint64_t rtc_counter = 0;
    bool rtc_tick = false;

public:
    explicit XiangShanSim(size_t ram_size = AXI4RAM::DefaultSize);
    ~XiangShanSim();

    void reset();
    void evalComb(bool raw_reset);
    void posedge(bool raw_reset);

    [[nodiscard]] XSTop* getTop() noexcept { return xs_top.get(); }
    [[nodiscard]] SoCUncoreBridge* getSoCBridge() noexcept { return soc_bridge.get(); }
    [[nodiscard]] AXI4Flash* getFlash() noexcept { return flash.get(); }
    [[nodiscard]] AXI4RAM* getRam() noexcept { return ram.get(); }
    [[nodiscard]] bool getRtcTick() const noexcept { return rtc_tick; }
};

/**
 * SimTop: Master 1:1 cycle-exact simulation harness matching RTL SimTop + Emulator.
 */
class SimTop {
public:
    struct DifftestHooks {
        void* handle = nullptr;
        void (*init)() = nullptr;
        void (*init_v2)(size_t) = nullptr;
        void (*step)(uint64_t) = nullptr;
        void (*regcpy)(void*, bool, bool) = nullptr;
        void (*csrcpy)(void*, bool) = nullptr;
        void (*memcpy)(uint64_t, void*, size_t, bool) = nullptr;
        void (*raise_intr)(uint64_t) = nullptr;
        void (*interrupt_delegate)(void*) = nullptr;
        void (*non_reg_interrupt_pending)(void*) = nullptr;
        void (*guided_exec)(void*) = nullptr;
        void (*load_flash)(const char*, size_t) = nullptr;
        void (*set_ramsize)(size_t) = nullptr;
        void (*memcpy_init)(uint64_t, void*, size_t, bool) = nullptr;
    };

    // Exact 1400-byte NEMU riscv64_CPU_regfile layout (matches xs-gem5/src/cpu/difftest.hh)
    struct NemuDiffRegFile {
        uint64_t gpr[32]{};
        uint64_t fpr[32]{};

        uint64_t mode = 3;
        uint64_t mstatus = 0, sstatus = 0;
        uint64_t mepc = 0, sepc = 0;
        uint64_t mtval = 0, stval = 0;
        uint64_t mtvec = 0, stvec = 0;
        uint64_t mcause = 0, scause = 0;
        uint64_t satp = 0;
        uint64_t mip = 0, mie = 0;
        uint64_t mscratch = 0, sscratch = 0;
        uint64_t mideleg = 0, medeleg = 0;
        uint64_t pc = 0;

        uint64_t v = 0;
        uint64_t mtval2 = 0, mtinst = 0, hstatus = 0, hideleg = 0, hedeleg = 0;
        uint64_t hcounteren = 0, htval = 0, htinst = 0, hgatp = 0, vsstatus = 0;
        uint64_t vstvec = 0, vsepc = 0, vscause = 0, vstval = 0, vsatp = 0, vsscratch = 0;

        uint64_t vr[32][2]{};

        uint64_t vstart = 0;
        uint64_t vxsat = 0, vxrm = 0, vcsr = 0;
        uint64_t vl = 0, vtype = 0, vlenb = 16;

        uint64_t fcsr = 0;

        uint64_t tselect = 0;
        uint64_t tdata1 = 0;
        uint64_t tinfo = 0;
    };
    static_assert(sizeof(NemuDiffRegFile) == 1400, "NemuDiffRegFile must be 1400 bytes");

    struct StepSummary {
        uint32_t committed = 0;
        bool has_trap = false;
        uint64_t trap_code = 0;
        uint64_t trap_pc = 0;
        bool difftest_error = false;
        std::string difftest_msg;
    };

private:
    std::unique_ptr<XiangShanSim> sim;
    uint64_t cycle_count = 0;
    uint64_t retired_insts = 0;
    bool raw_reset = true;

    bool trap_occurred = false;
    uint64_t trap_code = 0;
    uint64_t trap_pc = 0;

    struct RobArchDestUpdate {
        uint8_t ldest = 0;
        uint8_t pdest = 0;
        uint8_t pdestVl = 0;
        bool rfWen = false;
        bool fpWen = false;
        bool vecWen = false;
        bool v0Wen = false;
        bool vlWen = false;
    };
    struct RobArchUpdateGroup {
        uint8_t count = 0;
        bool first_fpWen = false;
        bool first_vecWen = false;
        bool first_v0Wen = false;
        std::array<RobArchDestUpdate, 16> updates{};
    };

    // Immediate ROB-commit architectural pdest tracker & Difftest MMIO/PerfCnt skip flags
    std::array<uint8_t, 32> commit_int_pdest{};
    std::array<uint8_t, 32> commit_fp_pdest{};
    std::array<uint8_t, 47> commit_vec_pdest{};
    uint8_t commit_v0_pdest = 0;
    uint8_t commit_vl_pdest = 0;
    std::array<bool, DefaultConfigParams::RobSize> rob_skip_flags{};
    std::array<bool, DefaultConfigParams::RobSize> rob_pc_sext{};
    struct PendingArchEvent {
        bool valid = false;
        bool is_interrupt = false;
        uint32_t exception_vec = 0;
    };
    std::array<PendingArchEvent, 3> arch_event_delay{};
    std::array<RobArchUpdateGroup, DefaultConfigParams::RobSize> rob_arch_groups{};
    bool prev_rob_excp_valid = false;
    uint32_t prev_non_reg_ip_mask = 0xFFFFFFFFu;
    std::array<uint64_t, 8> last_commit_data{};

    struct TraceCommitRecord {
        uint64_t cycle = 0;
        uint32_t cmt_idx = 0;
        uint64_t pc = 0;
        uint32_t inst = 0;
        int wen_flag = 0;
        int wdest = 0;
        uint64_t data = 0;
        uint32_t rob_idx = 0;
        int is_load = 0;
        int is_store = 0;
    };
    struct TraceDelayerStage {
        uint8_t count = 0;
        std::array<TraceCommitRecord, 8> recs{};
    };
    struct PendingTrapDrain {
        bool valid = false;
        uint64_t pc = 0;
        uint64_t code = 0;
        uint8_t drain_cycles = 0;
    };

    // 1:1 Rob.scala:1261-1269 instrCnt + DiffInstrCommit (delay=3) + emu_tracer 3-cycle trap drain
    uint32_t prev_commit_retire_cnt = 0;
    std::array<TraceDelayerStage, 3> trace_delayer{};
    PendingTrapDrain pending_trap{};

    // Streaming JSONL commit trace
    std::FILE* trace_fp = nullptr;
    std::string trace_path;

    // NEMU Difftest state
    DifftestHooks difftest{};
    bool difftest_enabled = false;
    bool difftest_synced = false;
    bool is_flash_workload = false;
    std::string flash_bin_path;
    size_t flash_bin_size = 0;
    std::string difftest_path;

    void fillDifftestRegFile(NemuDiffRegFile& out, uint64_t pc) const noexcept;

public:
    explicit SimTop(size_t ram_size = AXI4RAM::DefaultSize);
    ~SimTop();

    void reset();
    void performColdBootReset(size_t hold_cycles = 50);

    bool loadWorkload(const std::string& cpt_path,
                      bool raw_cpt = false,
                      const std::string& gcpt_restorer = "",
                      uint64_t overwrite_nbytes = 0xe00ULL);

    bool openTraceFile(const std::string& filepath);
    void closeTraceFile();

    void setRawReset(bool r) { raw_reset = r; }
    void setReset(bool r) { raw_reset = r; }
    [[nodiscard]] bool getRawReset() const noexcept { return raw_reset; }
    [[nodiscard]] bool isCoreInReset() const noexcept;

    void evalComb();
    void posedge();

    StepSummary stepCycle();
    void step(size_t n = 1);

    void incCycle() noexcept { cycle_count++; }
    [[nodiscard]] uint64_t getCycle() const noexcept { return cycle_count; }
    [[nodiscard]] uint64_t getRetiredInsts() const noexcept { return retired_insts; }
    [[nodiscard]] bool hasTrap() const noexcept { return trap_occurred; }
    [[nodiscard]] uint64_t getTrapCode() const noexcept { return trap_code; }
    [[nodiscard]] uint64_t getTrapPc() const noexcept { return trap_pc; }

    [[nodiscard]] XiangShanSim* getSim() noexcept { return sim.get(); }
    [[nodiscard]] AXI4Flash* getFlash() noexcept { return sim->getFlash(); }
    [[nodiscard]] AXI4RAM* getRam() noexcept { return sim->getRam(); }

    bool initDifftest(const std::string& ref_so);
    void closeDifftest();
    void syncMemoryToDifftest();
    [[nodiscard]] bool isDifftestLoaded() const noexcept { return difftest_enabled; }
    [[nodiscard]] const DifftestHooks& getDifftestHooks() const noexcept { return difftest; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::XSCore;
    using gem5::kmhv3::XSTile;
    using gem5::kmhv3::XSTop;
    using gem5::kmhv3::XiangShanSim;
    using gem5::kmhv3::SimTop;
}

#endif // __CPU_KMHV3_TOP_SIM_TOP_HH__
