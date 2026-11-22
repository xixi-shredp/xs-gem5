#ifndef __CPU_KMHV3_MEM_SBUFFER_HH__
#define __CPU_KMHV3_MEM_SBUFFER_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/uncache.hh"

namespace gem5::kmhv3 {

class DCache;
class CoupledL2;

struct SbufferWriteReq {
    bool valid = false;
    bool ready = false;
    uint64_t addr = 0;      // 48b (16B-aligned)
    uint64_t vaddr = 0;     // 50b (16B-aligned)
    uint64_t data_lo = 0;   // low 64b of 128b VWord
    uint64_t data_hi = 0;   // high 64b of 128b VWord
    uint16_t mask = 0;      // 16b
    bool wline = false;     // cbo.zero full cacheline
    bool vecValid = true;
    bool prefetch = false;
};

struct SbufferToDCacheReq {
    bool valid = false;
    bool ready = false;
    uint8_t cmd = MemOpCmd::M_XWR;
    uint64_t addr = 0;  // 64B-aligned paddr
    uint64_t vaddr = 0; // 64B-aligned vaddr
    std::array<uint8_t, 64> data{};
    uint64_t mask = 0;  // 64-bit byte mask
    uint8_t id = 0;     // 0..15 sbuffer index
};

struct DCacheToSbufferResp {
    bool valid = false;
    uint8_t id = 0;
    bool replay = false;
    bool miss = false;
};

struct SbufferForwardRespS2 {
    bool valid = false;
    std::array<uint8_t, 16> forwardData{};
    uint16_t forwardMask = 0;
    bool matchInvalid = false;
};

/**
 * SBuffer: Genuine 1:1 Chisel-style Store Buffer matching Sbuffer.scala (DefaultConfig: 16 entries, threshold = 9).
 */
class SBuffer {
public:
    static constexpr size_t StoreBufferSize = 16;
    static constexpr size_t StoreBufferThreshold = 9;
    static constexpr size_t EnsbufferWidth = 2;

    enum class SbState : uint8_t {
        Idle = 0,
        Replace = 1,
        DrainAll = 2,
        DrainSbuffer = 3
    };

    struct HwEntryState {
        bool state_valid = false;
        bool state_inflight = false;
        bool w_timeout = false;
        bool w_sameblock_inflight = false;

        [[nodiscard]] bool isInvalid() const noexcept { return !state_valid; }
        [[nodiscard]] bool isValid() const noexcept { return state_valid; }
        [[nodiscard]] bool isActive() const noexcept { return state_valid && !state_inflight; }
        [[nodiscard]] bool isInflight() const noexcept { return state_inflight; }
        [[nodiscard]] bool isDcacheReqCandidate() const noexcept {
            return state_valid && !state_inflight && !w_sameblock_inflight;
        }
    };

    // Legacy compatibility view used by top/kmhv3_cpu.cc
    struct SBufferEntry {
        uint64_t line_addr = 0;
        uint64_t refill_ready_cycle = 0;
        uint64_t alloc_seq = 0;
        uint64_t coh_count = 0;
        uint64_t byte_mask = 0;
        bool valid = false;
        bool inflight = false;
    };

private:
    bool in_reset = true;

    // 1:1 Hardware State (SbufferData + Sbuffer)
    std::array<std::array<uint8_t, 64>, StoreBufferSize> data_ram{};
    std::array<std::array<uint8_t, 64>, StoreBufferSize> next_data_ram{};
    std::array<uint64_t, StoreBufferSize> mask_ram{};
    std::array<uint64_t, StoreBufferSize> next_mask_ram{};

    // SbufferData 2-cycle write pipeline (s1 -> s2) & 2-cycle mask clean flag
    struct LineWritePipe {
        Reg<bool> s2_wen{false};
        RegEnable<uint64_t> data_lo{0};
        RegEnable<uint64_t> data_hi{0};
        RegEnable<uint16_t> mask{0};
        RegEnable<uint8_t> vword_off{0};
        RegEnable<bool> wline{false};
    };
    std::array<std::array<LineWritePipe, StoreBufferSize>, EnsbufferWidth> line_write_pipes{};
    std::array<Reg<bool>, StoreBufferSize> line_mask_clean_flag{};

    // Metadata & FSM
    std::array<uint64_t, StoreBufferSize> ptag{}; // paddr >> 6
    std::array<uint64_t, StoreBufferSize> vtag{}; // vaddr >> 6
    std::array<uint16_t, StoreBufferSize> wait_inflight_mask{};
    std::array<uint64_t, StoreBufferSize> next_ptag{};
    std::array<uint64_t, StoreBufferSize> next_vtag{};
    std::array<uint16_t, StoreBufferSize> next_wait_inflight_mask{};

    std::array<HwEntryState, StoreBufferSize> state_vec{};
    std::array<HwEntryState, StoreBufferSize> next_state_vec{};
    std::array<uint32_t, StoreBufferSize> coh_count{};
    std::array<uint32_t, StoreBufferSize> next_coh_count{};
    std::array<uint8_t, StoreBufferSize> missq_replay_count{};
    std::array<uint8_t, StoreBufferSize> next_missq_replay_count{};

    MemPseudoLRU<StoreBufferSize> plru{};
    std::array<Reg<bool>, EnsbufferWidth> plru_enq_v{};
    std::array<RegEnable<uint8_t>, EnsbufferWidth> plru_enq_idx{};

    Reg<uint16_t> coh_timeout_mask{0};
    Reg<bool> missq_replay_has_timeout_gen_reg{false};
    RegEnable<uint8_t> missq_replay_timeout_idx_reg{0};
    Reg<bool> s0_fire_prev_reg{false};

    Reg<bool> do_eviction_reg{false};
    Reg<bool> sb_empty_reg{false};
    Reg<bool> sb_full_reg{false};
    Reg<bool> flush_empty_reg{false};
    SbState sb_state = SbState::Idle;
    SbState next_sb_state = SbState::Idle;

    Reg<bool> fwd_uarch_drain_d1{false};
    Reg<bool> mrg_uarch_drain_d1{false};
    Reg<bool> mrg_uarch_drain_d2{false};

    // sbuffer_out_s1 pipeline
    Reg<bool> should_wait_write_finish{false};
    Reg<bool> out_s1_valid{false};
    RegEnable<uint8_t> out_s1_idx{0};
    RegEnable<uint64_t> out_s1_ptag{0};
    RegEnable<uint64_t> out_s1_vtag{0};

    // Delayed hit_resp for w_sameblock_inflight clear
    Reg<bool> hit_resp_fire_d1{false};
    RegEnable<uint8_t> hit_resp_id_d1{0};

    // Forwarding S0 -> S1 -> S2 registers (3 load pipes)
    struct FwdPipe {
        Reg<bool> s1_v{false};
        RegEnable<StoreForwardReqS0> s1_req{};
        Reg<bool> s2_v{false};
        RegEnable<uint16_t> s2_valid_match_oh{0};
        RegEnable<uint16_t> s2_inflight_match_oh{0};
        RegEnable<uint16_t> s2_vtag_match_oh{0};
        RegEnable<uint16_t> s2_active_or_inflight_oh{0};
        RegEnable<bool> s2_kill{false};
        RegEnable<uint64_t> s2_req_ptag{0};
        std::array<RegEnable<uint64_t>, StoreBufferSize> s2_ent_ptag{};
        std::array<RegEnable<uint16_t>, StoreBufferSize> s2_cand_mask{};
        std::array<RegEnable<std::array<uint8_t, 16>>, StoreBufferSize> s2_cand_data{};
    };
    std::array<FwdPipe, 3> fwd_pipes{};

    // Compatibility mirror updated from hardware state
    mutable std::array<SBufferEntry, StoreBufferSize> compat_entries{};
    void syncCompatEntries() const noexcept;

public:
    // Hardware IO outputs
    std::array<bool, EnsbufferWidth> in_req_ready{true, true};
    SbufferToDCacheReq dcache_req{};
    std::array<SbufferForwardRespS2, 3> forward_s2_resp{};
    std::array<bool, 2> store_prefetch_valid{false, false};
    std::array<uint64_t, 2> store_prefetch_vaddr{0, 0};
    bool sb_empty = false;
    bool sb_full = false;
    bool flush_empty = false;

    SBuffer();
    ~SBuffer() = default;

    void reset(bool rst);
    void evalComb();
    void evalComb(const std::array<SbufferWriteReq, EnsbufferWidth>& in_reqs,
                  bool dcache_req_ready,
                  const DCacheToSbufferResp& dcache_hit_resp,
                  const DCacheToSbufferResp& dcache_replay_resp,
                  const std::array<StoreForwardReqS0, 3>& fwd_s0,
                  const std::array<uint64_t, 3>& fwd_s1_paddr,
                  const std::array<bool, 3>& fwd_s1_kill,
                  bool sq_empty,
                  bool phys_sq_full,
                  bool mshr_store_empty,
                  bool flush_valid,
                  bool flush_is_cmo,
                  bool force_write,
                  uint32_t sbuffer_timeout_csr,
                  const std::array<bool, 2>& store_prefetch_ready);
    void posedge();

    [[nodiscard]] const std::array<HwEntryState, StoreBufferSize>& getHwStates() const noexcept { return state_vec; }
    [[nodiscard]] uint64_t getEntryPTag(size_t idx) const noexcept { return ptag[idx]; }
    [[nodiscard]] uint64_t getEntryMask(size_t idx) const noexcept { return mask_ram[idx]; }
    [[nodiscard]] const std::array<uint8_t, 64>& getEntryData(size_t idx) const noexcept { return data_ram[idx]; }

    // Legacy compatibility helpers (preserved for top/kmhv3_cpu.cc)
    [[nodiscard]] bool canAccept() const noexcept;
    [[nodiscard]] bool canAccept(uint64_t paddr) const noexcept;
    [[nodiscard]] bool hasLine(uint64_t paddr) const noexcept;
    [[nodiscard]] bool hasBytes(uint64_t paddr, size_t size) const noexcept;
    [[nodiscard]] bool hasActiveLine(uint64_t paddr) const noexcept;
    [[nodiscard]] bool needsDrain() const noexcept;
    [[nodiscard]] size_t getCount() const noexcept;
    [[nodiscard]] size_t getActiveCount() const noexcept;
    [[nodiscard]] size_t getInflightCount() const noexcept;
    [[nodiscard]] const std::array<SBufferEntry, StoreBufferSize>& getEntries() const noexcept;

    bool push(uint64_t paddr, uint64_t data = 0, uint8_t mask = 0);
    bool drainOne(uint64_t& paddr, uint64_t& data, uint8_t& mask);
    void tick(uint64_t cur_cycle, CoupledL2* l2, DCache* dcache);
    void flush();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::SBuffer;
}

#endif // __CPU_KMHV3_MEM_SBUFFER_HH__
