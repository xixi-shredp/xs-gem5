#ifndef __CPU_KMHV3_MEM_PTW_HH__
#define __CPU_KMHV3_MEM_PTW_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/decoupled.hh"

namespace gem5::kmhv3 {

/**
 * 1:1 RTL-aligned Hardware Page Table Walker (PTW)
 * Mirrors rtl/src/main/scala/xiangshan/cache/mmu/PageTableWalker.scala (class PTW)
 * and synthesized rtl/build/rtl/PTW.sv (KMHv3 DefaultConfig: Sv39/Sv48, Sv39x4/Sv48x4,
 * HasBitmapCheck = true, HasMptCheck = false, SectorTLB contiguous = 8).
 */
class PTW {
public:
    static constexpr size_t SectorSize = 8;

    struct Stage1SectorEntry {
        uint64_t tag = 0;       // 35b
        uint16_t asid = 0;      // 16b
        uint16_t vmid = 0;      // 14b
        uint8_t n = 0;          // 1b
        uint8_t pbmt = 0;       // 2b
        uint8_t perm_d = 0;     // 1b
        uint8_t perm_a = 0;     // 1b
        uint8_t perm_g = 0;     // 1b
        uint8_t perm_u = 0;     // 1b
        uint8_t perm_x = 0;     // 1b
        uint8_t perm_w = 0;     // 1b
        uint8_t perm_r = 0;     // 1b
        uint8_t level = 0;      // 2b
        uint8_t v = 0;          // 1b
        uint64_t ppn = 0;       // 41b
        uint8_t ppn_low = 0;    // 3b
        uint8_t af = 0;         // 1b (resp only)
        uint8_t pf = 0;         // 1b
        uint8_t cf = 0;         // 1b
    };

    struct HptwRespBundle {
        uint64_t entry_tag = 0;    // 38b
        uint16_t entry_vmid = 0;   // 14b
        uint8_t entry_n = 0;       // 1b
        uint8_t entry_pbmt = 0;    // 2b
        uint64_t entry_ppn = 0;    // 38b
        uint8_t entry_perm_d = 0;  // 1b
        uint8_t entry_perm_a = 0;  // 1b
        uint8_t entry_perm_g = 0;  // 1b
        uint8_t entry_perm_u = 0;  // 1b
        uint8_t entry_perm_x = 0;  // 1b
        uint8_t entry_perm_w = 0;  // 1b
        uint8_t entry_perm_r = 0;  // 1b
        uint8_t entry_level = 0;   // 2b
        uint8_t gpf = 0;           // 1b
        uint8_t gaf = 0;           // 1b
    };

    struct PteDecoded {
        uint8_t n = 0;
        uint8_t pbmt = 0;
        uint8_t reserved = 0;
        uint8_t ppn_high = 0;
        uint64_t ppn = 0;
        uint8_t perm_d = 0;
        uint8_t perm_a = 0;
        uint8_t perm_g = 0;
        uint8_t perm_u = 0;
        uint8_t perm_x = 0;
        uint8_t perm_w = 0;
        uint8_t perm_r = 0;
        uint8_t perm_v = 0;

        static PteDecoded fromUInt64(uint64_t raw) noexcept {
            PteDecoded p;
            p.n        = static_cast<uint8_t>((raw >> 63) & 0x1ULL);
            p.pbmt     = static_cast<uint8_t>((raw >> 61) & 0x3ULL);
            p.reserved = static_cast<uint8_t>((raw >> 54) & 0x7FULL);
            p.ppn_high = static_cast<uint8_t>((raw >> 46) & 0xFFULL);
            p.ppn      = (raw >> 10) & 0x000FFFFFFFFFULL;
            p.perm_d   = static_cast<uint8_t>((raw >> 7) & 0x1ULL);
            p.perm_a   = static_cast<uint8_t>((raw >> 6) & 0x1ULL);
            p.perm_g   = static_cast<uint8_t>((raw >> 5) & 0x1ULL);
            p.perm_u   = static_cast<uint8_t>((raw >> 4) & 0x1ULL);
            p.perm_x   = static_cast<uint8_t>((raw >> 3) & 0x1ULL);
            p.perm_w   = static_cast<uint8_t>((raw >> 2) & 0x1ULL);
            p.perm_r   = static_cast<uint8_t>((raw >> 1) & 0x1ULL);
            p.perm_v   = static_cast<uint8_t>(raw & 0x1ULL);
            return p;
        }
    };

    // =====================================================================
    // Top-level IO pins (1:1 match with VPTW.h / PTWIO)
    // =====================================================================
    bool io_sfence_valid = false;

    uint8_t io_csr_satp_mode = 0;
    uint16_t io_csr_satp_asid = 0;
    uint64_t io_csr_satp_ppn = 0;
    bool io_csr_satp_changed = false;

    uint8_t io_csr_vsatp_mode = 0;
    uint16_t io_csr_vsatp_asid = 0;
    uint64_t io_csr_vsatp_ppn = 0;
    bool io_csr_vsatp_changed = false;

    uint8_t io_csr_hgatp_mode = 0;
    uint16_t io_csr_hgatp_vmid = 0;
    bool io_csr_hgatp_changed = false;

    bool io_csr_mbmc_BME = false;
    bool io_csr_mbmc_CMODE = false;
    bool io_csr_priv_mxr = false;
    bool io_csr_priv_virt_changed = false;
    bool io_csr_mPBMTE = false;
    bool io_csr_hPBMTE = false;

    // Request channel (from L2TLB PtwCache / MissQueue)
    bool io_req_ready = true;
    bool io_req_valid = false;
    uint64_t io_req_bits_req_info_vpn = 0;
    uint8_t io_req_bits_req_info_s2xlate = 0;
    uint8_t io_req_bits_req_info_source = 0;
    bool io_req_bits_l3Hit = false;
    bool io_req_bits_l2Hit = false;
    uint64_t io_req_bits_ppn = 0;
    bool io_req_bits_stage1Hit = false;
    std::array<Stage1SectorEntry, SectorSize> io_req_bits_stage1_entry{};
    std::array<uint8_t, SectorSize> io_req_bits_stage1_pteidx{};
    bool io_req_bits_stage1_not_super = false;
    bool io_req_bits_bitmapCheck_jmp_bitmap_check = false;
    uint64_t io_req_bits_bitmapCheck_pte = 0;
    uint8_t io_req_bits_bitmapCheck_SPlevel = 0;

    // Response channel (superpage leaf / fault / stage2 response)
    bool io_resp_ready = false;
    bool io_resp_valid = false;
    uint8_t io_resp_bits_source = 0;
    uint8_t io_resp_bits_s2xlate = 0;
    std::array<Stage1SectorEntry, SectorSize> io_resp_bits_resp_entry{};
    std::array<uint8_t, SectorSize> io_resp_bits_resp_pteidx{};
    bool io_resp_bits_resp_not_super = false;
    HptwRespBundle io_resp_bits_h_resp{};

    // LLPTW handoff channel (level 1 valid non-leaf PDE -> 4KB leaf walk)
    bool io_llptw_ready = false;
    bool io_llptw_valid = false;
    uint64_t io_llptw_bits_req_info_vpn = 0;
    uint8_t io_llptw_bits_req_info_s2xlate = 0;
    uint8_t io_llptw_bits_req_info_source = 0;

    // Hypervisor G-stage HPTW channel
    bool io_hptw_req_ready = false;
    bool io_hptw_req_valid = false;
    uint8_t io_hptw_req_bits_source = 0;
    uint64_t io_hptw_req_bits_gvpn = 0;
    bool io_hptw_resp_valid = false;
    HptwRespBundle io_hptw_resp_bits_h_resp{};

    // Memory walk channel
    bool io_mem_req_ready = false;
    bool io_mem_req_valid = false;
    uint64_t io_mem_req_bits_addr = 0;
    bool io_mem_resp_valid = false;
    uint64_t io_mem_resp_bits = 0;
    bool io_mem_mask = false;

    // Same-cycle PMP check channel
    uint64_t io_pmp_req_bits_addr = 0;
    bool io_pmp_resp_ld = false;
    bool io_pmp_resp_mmio = false;

    // PtwCache refill broadcast
    uint64_t io_refill_req_info_vpn = 0;
    uint8_t io_refill_req_info_s2xlate = 0;
    uint8_t io_refill_req_info_source = 0;
    uint8_t io_refill_level = 3;

    // Bitmap check channel
    bool io_bitmap_req_ready = false;
    bool io_bitmap_req_valid = false;
    uint64_t io_bitmap_req_bits_bmppn = 0;
    uint64_t io_bitmap_req_bits_vpn = 0;
    uint8_t io_bitmap_req_bits_level = 3;
    uint8_t io_bitmap_req_bits_s2xlate = 0;
    uint8_t io_bitmap_req_bits_n = 0;
    bool io_bitmap_resp_ready = false;
    bool io_bitmap_resp_valid = false;
    bool io_bitmap_resp_bits_cf = false;

    // Performance event outputs (2-cycle registered)
    std::array<uint8_t, 7> io_perf_value{};

private:
    bool in_reset = true;

    // RegInit registers (reset on rst)
    Reg<bool> idle{true};
    Reg<uint8_t> level{3};
    Reg<uint8_t> af_level{3};
    Reg<uint8_t> gpf_level{3};

    Reg<bool> s_pmp_check{true};
    Reg<bool> s_mem_req{true};
    Reg<bool> s_llptw_req{true};
    Reg<bool> w_mem_resp{true};
    Reg<bool> s_hptw_req{true};
    Reg<bool> w_hptw_resp{true};
    Reg<bool> s_last_hptw_req{true};
    Reg<bool> w_last_hptw_resp{true};
    Reg<bool> mem_addr_update{false};

    Reg<bool> s_bitmap_check{true};
    Reg<bool> w_bitmap_resp{true};
    Reg<bool> whether_need_bitmap_check{false};
    Reg<bool> bitmap_checkfailed{false};

    Reg<bool> hptw_pageFault{false};
    Reg<bool> hptw_accessFault{false};
    Reg<bool> need_last_s2xlate{false};
    Reg<bool> first_gvpn_check_fail{false};
    Reg<bool> pte_valid{false};
    Reg<bool> accessFault{false};
    Reg<bool> update_full_gvpn_mem_resp{false};
    ValidHold mem_cycle_stopwatch{false};

    // Un-reset data registers (Reg / RegEnable in Chisel)
    RegEnable<uint8_t> req_s2xlate{0};
    RegEnable<uint64_t> ppn{0};
    RegEnable<uint64_t> vpn{0};
    RegEnable<bool> l3Hit{false};
    RegEnable<bool> l2Hit{false};
    RegEnable<bool> jmp_bitmap_check_r{false};
    RegEnable<PteDecoded> cache_pte{};
    RegEnable<uint8_t> cache_level{0};
    RegEnable<uint8_t> source{0};

    RegEnable<bool> stage1Hit{false};
    RegEnable<std::array<Stage1SectorEntry, SectorSize>> stage1_entries{};
    RegEnable<std::array<uint8_t, SectorSize>> stage1_pteidx{};
    RegEnable<bool> stage1_not_super{false};

    Reg<bool> hptw_resp_stage2{false};
    RegEnable<HptwRespBundle> hptw_resp{};
    RegEnable<uint8_t> hptw_resp_gpf_reg{0};
    RegEnable<uint64_t> full_gvpn_reg{0};

    std::array<DelayN<uint8_t, 2>, 7> perf_pipes{};

    void resetSyncRegs();

public:
    PTW();
    ~PTW() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    [[nodiscard]] bool isIdle() const noexcept { return idle.read(); }
    [[nodiscard]] uint8_t getCurrentLevel() const noexcept { return level.read(); }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::PTW;
}

#endif // __CPU_KMHV3_MEM_PTW_HH__
