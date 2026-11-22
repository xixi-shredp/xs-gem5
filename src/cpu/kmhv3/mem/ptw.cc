#include "cpu/kmhv3/mem/ptw.hh"

namespace gem5::kmhv3 {

namespace {

constexpr uint64_t MASK_35 = (1ULL << 35) - 1ULL;
constexpr uint64_t MASK_36 = (1ULL << 36) - 1ULL;
constexpr uint64_t MASK_38 = (1ULL << 38) - 1ULL;
constexpr uint64_t MASK_41 = (1ULL << 41) - 1ULL;
constexpr uint64_t MASK_44 = (1ULL << 44) - 1ULL;
constexpr uint64_t MASK_48 = (1ULL << 48) - 1ULL;

} // namespace

PTW::PTW() {
    reset(true);
}

void PTW::resetSyncRegs() {
    idle.reset();
    level.reset();
    af_level.reset();
    gpf_level.reset();

    s_pmp_check.reset();
    s_mem_req.reset();
    s_llptw_req.reset();
    w_mem_resp.reset();
    s_hptw_req.reset();
    w_hptw_resp.reset();
    s_last_hptw_req.reset();
    w_last_hptw_resp.reset();
    mem_addr_update.reset();

    s_bitmap_check.reset();
    w_bitmap_resp.reset();
    whether_need_bitmap_check.reset();
    bitmap_checkfailed.reset();

    hptw_pageFault.reset();
    hptw_accessFault.reset();
    need_last_s2xlate.reset();
    first_gvpn_check_fail.reset();
    pte_valid.reset();
    accessFault.reset();
    update_full_gvpn_mem_resp.reset();
    mem_cycle_stopwatch.reset();
}

void PTW::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        resetSyncRegs();
    }
    evalComb();
}

void PTW::evalComb() {
    // ---------------------------------------------------------------------
    // 1. Read current architectural register states (.q)
    // ---------------------------------------------------------------------
    const bool q_idle = idle.read();
    const uint8_t q_req_s2xlate = req_s2xlate.read() & 0x3u;
    const uint8_t q_level = level.read() & 0x3u;
    const uint8_t q_af_level = af_level.read() & 0x3u;
    const uint8_t q_gpf_level = gpf_level.read() & 0x3u;
    const uint64_t q_ppn = ppn.read() & MASK_44;
    const uint64_t q_vpn = vpn.read() & MASK_38;
    const bool q_l3Hit = l3Hit.read();
    const bool q_l2Hit = l2Hit.read();
    const bool q_jmp_bitmap_r = jmp_bitmap_check_r.read();
    const PteDecoded q_cache_pte = cache_pte.read();
    const uint8_t q_cache_level = cache_level.read() & 0x3u;
    const uint8_t q_source = source.read() & 0x3u;

    const bool q_s_pmp_check = s_pmp_check.read();
    const bool q_s_mem_req = s_mem_req.read();
    const bool q_s_llptw_req = s_llptw_req.read();
    const bool q_w_mem_resp = w_mem_resp.read();
    const bool q_s_hptw_req = s_hptw_req.read();
    const bool q_w_hptw_resp = w_hptw_resp.read();
    const bool q_s_last_hptw_req = s_last_hptw_req.read();
    const bool q_w_last_hptw_resp = w_last_hptw_resp.read();
    const bool q_mem_addr_update = mem_addr_update.read();

    const bool q_s_bitmap_check = s_bitmap_check.read();
    const bool q_w_bitmap_resp = w_bitmap_resp.read();
    const bool q_whether_need_bitmap = whether_need_bitmap_check.read();
    const bool q_bitmap_cf = bitmap_checkfailed.read();

    const bool q_hptw_pf = hptw_pageFault.read();
    const bool q_hptw_af = hptw_accessFault.read();
    const bool q_need_last_s2xlate = need_last_s2xlate.read();
    const bool q_stage1Hit = stage1Hit.read();
    const auto& q_stage1_entries = stage1_entries.read();
    const auto& q_stage1_pteidx = stage1_pteidx.read();
    const bool q_stage1_not_super = stage1_not_super.read();
    const bool q_hptw_resp_stage2 = hptw_resp_stage2.read();
    const bool q_first_gvpn_fail = first_gvpn_check_fail.read();
    const bool q_pte_valid = pte_valid.read();
    const bool q_accessFault = accessFault.read();
    const HptwRespBundle q_hptw_resp = hptw_resp.read();
    const uint8_t q_hptw_resp_gpf = hptw_resp_gpf_reg.read() & 0x1u;
    const bool q_update_full_gvpn = update_full_gvpn_mem_resp.read();
    const uint64_t q_full_gvpn_reg = full_gvpn_reg.read() & MASK_44;

    // Default next-state (.d = .q) for Reg<T> registers
    idle.write(q_idle);
    level.write(q_level);
    af_level.write(q_af_level);
    gpf_level.write(q_gpf_level);
    s_pmp_check.write(q_s_pmp_check);
    s_mem_req.write(q_s_mem_req);
    s_llptw_req.write(q_s_llptw_req);
    w_mem_resp.write(q_w_mem_resp);
    s_hptw_req.write(q_s_hptw_req);
    w_hptw_resp.write(q_w_hptw_resp);
    s_last_hptw_req.write(q_s_last_hptw_req);
    w_last_hptw_resp.write(q_w_last_hptw_resp);
    mem_addr_update.write(q_mem_addr_update);
    s_bitmap_check.write(q_s_bitmap_check);
    w_bitmap_resp.write(q_w_bitmap_resp);
    whether_need_bitmap_check.write(q_whether_need_bitmap);
    bitmap_checkfailed.write(q_bitmap_cf);
    hptw_pageFault.write(q_hptw_pf);
    hptw_accessFault.write(q_hptw_af);
    need_last_s2xlate.write(q_need_last_s2xlate);
    first_gvpn_check_fail.write(q_first_gvpn_fail);
    pte_valid.write(q_pte_valid);
    accessFault.write(q_accessFault);
    update_full_gvpn_mem_resp.write(q_update_full_gvpn);
    hptw_resp_stage2.write(q_hptw_resp_stage2);

    // Clear RegEnable enables by default
    req_s2xlate.update(0, false);
    ppn.update(0, false);
    vpn.update(0, false);
    l3Hit.update(false, false);
    l2Hit.update(false, false);
    jmp_bitmap_check_r.update(false, false);
    cache_pte.update(PteDecoded{}, false);
    cache_level.update(0, false);
    source.update(0, false);
    stage1Hit.update(false, false);
    stage1_entries.update(q_stage1_entries, false);
    stage1_pteidx.update(q_stage1_pteidx, false);
    stage1_not_super.update(false, false);
    hptw_resp.update(q_hptw_resp, false);
    hptw_resp_gpf_reg.update(0, false);
    full_gvpn_reg.update(0, false);

    // ---------------------------------------------------------------------
    // 2. Combinational Wires (PageTableWalker.scala:107-402)
    // ---------------------------------------------------------------------
    const bool enableS2xlate = (q_req_s2xlate != 0u);
    const bool onlyS1xlate   = (q_req_s2xlate == 1u);
    const bool onlyS2xlate   = (q_req_s2xlate == 2u);
    const bool s2xlate       = enableS2xlate && !onlyS1xlate;

    const bool bitmap_enable = io_csr_mbmc_BME && !io_csr_mbmc_CMODE;

    const uint8_t in_s2xlate = io_req_bits_req_info_s2xlate & 0x3u;
    const uint8_t current_mode = (in_s2xlate != 0u) ? (io_csr_vsatp_mode & 0xFu) : (io_csr_satp_mode & 0xFu);
    const uint64_t current_satp_ppn = ((in_s2xlate != 0u) ? io_csr_vsatp_ppn : io_csr_satp_ppn) & MASK_44;

    const uint8_t satp_mode  = enableS2xlate ? (io_csr_vsatp_mode & 0xFu) : (io_csr_satp_mode & 0xFu);
    const uint16_t satp_asid = enableS2xlate ? io_csr_vsatp_asid : io_csr_satp_asid;
    const uint64_t satp_ppn  = (enableS2xlate ? io_csr_vsatp_ppn : io_csr_satp_ppn) & MASK_44;
    const bool s1Pbmte       = enableS2xlate ? io_csr_hPBMTE : io_csr_mPBMTE;
    const uint8_t hgatp_mode = io_csr_hgatp_mode & 0xFu;
    const uint16_t hgatp_vmid = io_csr_hgatp_vmid & 0x3FFFu;

    const bool flush = io_sfence_valid || io_csr_satp_changed || io_csr_vsatp_changed ||
                       io_csr_hgatp_changed || io_csr_priv_virt_changed;

    const bool jmp_bitmap_check_w = io_req_bits_bitmapCheck_jmp_bitmap_check && (in_s2xlate != 2u);

    const PteDecoded mem_pte = PteDecoded::fromUInt64(io_mem_resp_bits);
    const PteDecoded pte = q_jmp_bitmap_r ? q_cache_pte : mem_pte;

    const bool pte_raw_af = (pte.ppn_high != 0u) && (pte.perm_v != 0u);
    const bool pte_isAf = bitmap_enable ? (pte_raw_af || q_bitmap_cf) : pte_raw_af;
    const bool ppn_af = (!enableS2xlate || onlyS1xlate) && pte_isAf;

    const bool rwx = (pte.perm_r | pte.perm_w | pte.perm_x) != 0u;
    const bool is_leaf = rwx && (pte.perm_v != 0u);

    bool pte_pf_inner = false;
    if (!rwx && (pte.perm_v != 0u)) {
        // Valid non-leaf pointer: U/A/D/N/PBMT must be 0
        pte_pf_inner = (pte.perm_u | pte.perm_a | pte.perm_d | pte.n | pte.pbmt) != 0u;
    } else {
        const bool v_fail = (pte.perm_v == 0u);
        const bool w_no_r = (pte.perm_r == 0u) && (pte.perm_w != 0u);
        const bool napot_fail = (pte.n != 0u) && (((pte.ppn & 0xFULL) != 0x8ULL) || (q_level != 0u));
        const bool sp_aligned =
            (q_level == 0u) ||
            (q_level == 1u && (pte.ppn & 0x1FFULL) == 0ULL) ||
            (q_level == 2u && (pte.ppn & 0x3FFFFULL) == 0ULL) ||
            (q_level == 3u && (pte.ppn & 0x7FFFFFFULL) == 0ULL);
        const bool sp_fail = is_leaf && !sp_aligned;
        pte_pf_inner = v_fail || w_no_r || napot_fail || sp_fail;
    }
    const bool pageFault =
        (pte.reserved != 0u) ||
        (pte.pbmt == 3u) ||
        (!s1Pbmte && (pte.pbmt != 0u)) ||
        pte_pf_inner;

    const bool find_pte = is_leaf || ppn_af || pageFault;
    const bool to_find_pte = (q_level == 1u) && !find_pte;

    // Address generation
    const uint64_t full_gvpn_wire = ((static_cast<uint64_t>(pte.ppn_high) << 36) | pte.ppn) & MASK_44;
    const uint64_t l3addr = ((satp_ppn << 9) | ((q_vpn >> 27) & 0x1FFULL)) << 3;
    const uint64_t l2_base = (satp_mode == 9u) ? (q_l3Hit ? q_ppn : full_gvpn_wire) : satp_ppn;
    const uint64_t l2addr = ((l2_base << 9) | ((q_vpn >> 18) & 0x1FFULL)) << 3;
    const uint64_t l1_base = q_l2Hit ? q_ppn : full_gvpn_wire;
    const uint64_t l1addr = ((l1_base << 9) | ((q_vpn >> 9) & 0x1FFULL)) << 3;

    const uint64_t hptw_addr = (q_af_level == 3u) ? l3addr : ((q_af_level == 2u) ? l2addr : l1addr);
    const uint64_t mem_addr  = hptw_addr & MASK_48;

    const uint64_t full_gvpn = q_update_full_gvpn ? full_gvpn_wire : q_full_gvpn_reg;

    uint64_t gpaddr = hptw_addr;
    if (q_stage1Hit || onlyS2xlate) {
        gpaddr = full_gvpn << 12;
    } else if (!q_s_last_hptw_req) {
        uint64_t merged_low = pte.ppn;
        if (q_level == 3u) {
            merged_low = (pte.ppn & ~0x7FFFFFFULL) | (q_vpn & 0x7FFFFFFULL);
        } else if (q_level == 2u) {
            merged_low = (pte.ppn & ~0x3FFFFULL) | (q_vpn & 0x3FFFFULL);
        } else if (q_level == 1u) {
            merged_low = (pte.ppn & ~0x1FFULL) | (q_vpn & 0x1FFULL);
        }
        gpaddr = (((static_cast<uint64_t>(pte.ppn_high) << 36) | merged_low) & MASK_44) << 12;
    }

    const bool gvpn_high_fail =
        (s2xlate && hgatp_mode == 8u) ? ((full_gvpn >> 29) != 0ULL)
      : (s2xlate && hgatp_mode == 9u) ? ((full_gvpn >> 38) != 0ULL)
      : false;
    const bool gvpn_gpf =
        (!(q_hptw_pf || q_hptw_af || ((pageFault || ppn_af) && q_pte_valid)) && gvpn_high_fail) ||
        q_first_gvpn_fail;

    const bool guestFault = q_hptw_pf || q_hptw_af || gvpn_gpf;

    // Stage-2 physical address (hpaddr)
    const uint64_t gp_pn = (gpaddr >> 12) & MASK_38;
    const uint64_t h_ppn = q_hptw_resp.entry_ppn & MASK_38;
    uint64_t s2_ppn = h_ppn;
    if (q_hptw_resp.entry_level == 3u) {
        s2_ppn = (h_ppn & ~0x7FFFFFFULL) | (gp_pn & 0x7FFFFFFULL);
    } else if (q_hptw_resp.entry_level == 2u) {
        s2_ppn = (h_ppn & ~0x3FFFFULL) | (gp_pn & 0x3FFFFULL);
    } else if (q_hptw_resp.entry_level == 1u) {
        s2_ppn = (h_ppn & ~0x1FFULL) | (gp_pn & 0x1FFULL);
    } else {
        s2_ppn = (q_hptw_resp.entry_n != 0u) ? ((h_ppn & ~0xFULL) | (gp_pn & 0xFULL)) : h_ppn;
    }
    const uint64_t hpaddr = (((s2_ppn & MASK_36) << 12) | (gpaddr & 0xFFFULL)) & MASK_48;
    const uint64_t out_mem_addr = s2xlate ? hpaddr : mem_addr;

    // ---------------------------------------------------------------------
    // 3. Drive Output Ports
    // ---------------------------------------------------------------------
    io_req_ready = q_idle;

    const bool resp_pf = q_pte_valid && pageFault;
    const bool resp_af = (q_accessFault || ppn_af) && !(resp_pf || guestFault);
    const uint8_t resp_level = (q_accessFault && resp_af) ? q_af_level
                             : (guestFault ? q_gpf_level : q_level);

    const uint8_t resp_pte_pbmt = q_pte_valid ? pte.pbmt : 0u;
    const uint64_t resp_pte_ppn = q_pte_valid ? pte.ppn : (q_ppn & MASK_36);
    const uint64_t resp_pte_ppn_high = q_pte_valid ? static_cast<uint64_t>(pte.ppn_high) : ((q_ppn >> 36) & 0xFFULL);
    const uint64_t ptw_resp_ppn = ((resp_pte_ppn_high << 33) | (resp_pte_ppn >> 3)) & MASK_41;
    const uint8_t ptw_resp_ppn_low = static_cast<uint8_t>(resp_pte_ppn & 0x7ULL);
    const uint8_t ptw_resp_v = (q_pte_valid && (pte.perm_v != 0u)) ? 1u : 0u;
    const uint8_t ptw_resp_n = (q_pte_valid && (pte.n != 0u) && ((resp_pte_ppn & 0xFULL) == 0x8ULL) && (resp_level == 0u)) ? 1u : 0u;

    const bool normal_resp = q_mem_addr_update && !q_need_last_s2xlate &&
        (guestFault || (q_w_mem_resp && find_pte) || (q_s_pmp_check && q_accessFault) || onlyS2xlate);
    io_resp_valid = !q_idle && (q_stage1Hit ? q_hptw_resp_stage2 : normal_resp);
    io_resp_bits_source = q_source;
    io_resp_bits_s2xlate = q_req_s2xlate;

    const bool use_stage1_resp = q_stage1Hit || ((q_l3Hit || q_l2Hit) && guestFault && !q_pte_valid);
    const uint8_t sector_idx = static_cast<uint8_t>(q_vpn & 0x7ULL);
    for (size_t k = 0; k < SectorSize; ++k) {
        if (use_stage1_resp) {
            io_resp_bits_resp_entry[k] = q_stage1_entries[k];
            io_resp_bits_resp_entry[k].af = 0u;
            io_resp_bits_resp_pteidx[k] = q_stage1_pteidx[k] & 0x1u;
        } else {
            Stage1SectorEntry e;
            e.tag      = (q_vpn >> 3) & MASK_35;
            e.asid     = satp_asid;
            e.vmid     = hgatp_vmid;
            e.n        = ptw_resp_n;
            e.pbmt     = resp_pte_pbmt;
            e.perm_d   = q_pte_valid ? pte.perm_d : 0u;
            e.perm_a   = q_pte_valid ? pte.perm_a : 0u;
            e.perm_g   = q_pte_valid ? pte.perm_g : 0u;
            e.perm_u   = q_pte_valid ? pte.perm_u : 0u;
            e.perm_x   = q_pte_valid ? pte.perm_x : 0u;
            e.perm_w   = q_pte_valid ? pte.perm_w : 0u;
            e.perm_r   = q_pte_valid ? pte.perm_r : 0u;
            e.level    = resp_level;
            e.v        = ptw_resp_v;
            e.ppn      = ptw_resp_ppn;
            e.ppn_low  = ptw_resp_ppn_low;
            e.af       = resp_af ? 1u : 0u;
            e.pf       = resp_pf ? 1u : 0u;
            e.cf       = q_bitmap_cf ? 1u : 0u;
            io_resp_bits_resp_entry[k] = e;
            io_resp_bits_resp_pteidx[k] = (k == sector_idx) ? 1u : 0u;
        }
    }
    io_resp_bits_resp_not_super = use_stage1_resp && q_stage1_not_super;

    if (gvpn_gpf) {
        io_resp_bits_h_resp = HptwRespBundle{};
        io_resp_bits_h_resp.entry_tag  = (gpaddr >> 12) & MASK_38;
        io_resp_bits_h_resp.entry_vmid = hgatp_vmid;
        io_resp_bits_h_resp.gpf        = 1u;
        io_resp_bits_h_resp.gaf        = 0u;
    } else {
        io_resp_bits_h_resp     = q_hptw_resp;
        io_resp_bits_h_resp.gpf = q_hptw_resp_gpf;
    }

    io_llptw_valid = !q_s_llptw_req && to_find_pte && !q_accessFault && !guestFault;
    io_llptw_bits_req_info_vpn = q_vpn;
    io_llptw_bits_req_info_s2xlate = q_req_s2xlate;
    io_llptw_bits_req_info_source = q_source;

    io_hptw_req_valid = !q_s_hptw_req || !q_s_last_hptw_req;
    io_hptw_req_bits_source = q_source;
    io_hptw_req_bits_gvpn = (gpaddr >> 12) & MASK_44;

    io_mem_req_valid = !q_s_mem_req && !io_mem_mask && !q_accessFault && q_s_pmp_check;
    io_mem_req_bits_addr = out_mem_addr;
    io_pmp_req_bits_addr = out_mem_addr;

    io_refill_req_info_vpn = q_vpn;
    io_refill_req_info_s2xlate = q_req_s2xlate;
    io_refill_req_info_source = q_source;
    io_refill_level = q_level;

    io_bitmap_req_valid = !q_s_bitmap_check;
    io_bitmap_req_bits_bmppn = pte.ppn & MASK_36;
    io_bitmap_req_bits_vpn = q_vpn;
    io_bitmap_req_bits_level = q_jmp_bitmap_r ? q_cache_level : q_level;
    io_bitmap_req_bits_s2xlate = q_req_s2xlate;
    io_bitmap_req_bits_n = pte.n & 0x1u;
    io_bitmap_resp_ready = !q_w_bitmap_resp;

    // ---------------------------------------------------------------------
    // 4. Combinational Handshake Fires & Finish Wires
    // ---------------------------------------------------------------------
    const bool req_fire      = io_req_valid && io_req_ready;
    const bool resp_fire     = io_resp_valid && io_resp_ready;
    const bool llptw_fire    = io_llptw_valid && io_llptw_ready;
    const bool mem_req_fire  = io_mem_req_valid && io_mem_req_ready;
    const bool mem_resp_fire = io_mem_resp_valid;
    const bool hptw_req_fire = io_hptw_req_valid && io_hptw_req_ready;
    const bool hptw_resp_fire = io_hptw_resp_valid;
    const bool bitmap_req_fire = io_bitmap_req_valid && io_bitmap_req_ready;
    const bool bitmap_resp_fire = io_bitmap_resp_valid && io_bitmap_resp_ready;

    const bool cond_next_level = (q_level >= 2u) && !onlyS2xlate && !(guestFault || find_pte || q_accessFault);
    const bool vs_finish = q_mem_addr_update && cond_next_level && s2xlate;
    const bool finish = q_mem_addr_update && !cond_next_level &&
                        (io_llptw_valid || (!(s2xlate && q_need_last_s2xlate) && io_resp_valid));

    const bool sent_to_pmp = !q_idle && (!q_s_pmp_check || q_mem_addr_update) &&
                             !finish && !vs_finish && !q_first_gvpn_fail && !(find_pte && q_pte_valid);

    // ---------------------------------------------------------------------
    // 5. Next-State (.d) Updates in Exact Chisel Order
    // ---------------------------------------------------------------------
    if (req_fire) {
        jmp_bitmap_check_r.write(jmp_bitmap_check_w);
        cache_pte.write(PteDecoded::fromUInt64(io_req_bits_bitmapCheck_pte));
        cache_level.write(io_req_bits_bitmapCheck_SPlevel & 0x3u);
        stage1Hit.write(io_req_bits_stage1Hit);
        stage1_entries.write(io_req_bits_stage1_entry);
        stage1_pteidx.write(io_req_bits_stage1_pteidx);
        stage1_not_super.write(io_req_bits_stage1_not_super);
        source.write(io_req_bits_req_info_source & 0x3u);
    }

    if (sent_to_pmp) {
        accessFault.write(io_pmp_resp_ld || io_pmp_resp_mmio);
    }

    if (req_fire && jmp_bitmap_check_w) {
        idle.write(false);
        req_s2xlate.write(in_s2xlate);
        vpn.write(io_req_bits_req_info_vpn & MASK_38);
        s_bitmap_check.write(false);
        need_last_s2xlate.write(false);
        hptw_pageFault.write(false);
        hptw_accessFault.write(false);
        level.write(io_req_bits_bitmapCheck_SPlevel & 0x3u);
        pte_valid.write(true);
        accessFault.write(false);
    }

    if (req_fire && io_req_bits_stage1Hit && !jmp_bitmap_check_w) {
        idle.write(false);
        req_s2xlate.write(in_s2xlate);
        s_last_hptw_req.write(false);
        hptw_resp_stage2.write(false);
        need_last_s2xlate.write(false);
        hptw_pageFault.write(false);
        hptw_accessFault.write(false);

        const uint8_t p7 = io_req_bits_stage1_pteidx[7] & 1u;
        const uint8_t p6 = io_req_bits_stage1_pteidx[6] & 1u;
        const uint8_t p5 = io_req_bits_stage1_pteidx[5] & 1u;
        const uint8_t p4 = io_req_bits_stage1_pteidx[4] & 1u;
        const uint8_t p3 = io_req_bits_stage1_pteidx[3] & 1u;
        const uint8_t p2 = io_req_bits_stage1_pteidx[2] & 1u;
        const uint8_t p1 = io_req_bits_stage1_pteidx[1] & 1u;
        const uint8_t idx_hi = static_cast<uint8_t>((p7 | p6 | p5 | p4) ? 1u : 0u);
        const uint8_t t2 = static_cast<uint8_t>(((p7 << 2) | (p6 << 1) | p5) | ((p3 << 2) | (p2 << 1) | p1));
        const uint8_t idx_mid = static_cast<uint8_t>(((t2 >> 1) != 0u) ? 1u : 0u);
        const uint8_t idx_lo  = static_cast<uint8_t>(((t2 >> 2) & 1u) | (t2 & 1u));
        const uint8_t idx = static_cast<uint8_t>((idx_hi << 2) | (idx_mid << 1) | idx_lo);

        const auto& se = io_req_bits_stage1_entry[idx];
        const uint64_t se_ppn = se.ppn & MASK_41;
        const uint64_t se_tag = se.tag & MASK_35;
        const uint8_t se_lvl  = se.level & 0x3u;
        uint64_t gen_ppn = 0;
        if (se_lvl == 0u) {
            if (se.n & 1u) {
                gen_ppn = ((se_ppn >> 1) << 4) | ((se_tag & 1ULL) << 3) | idx;
            } else {
                gen_ppn = (se_ppn << 3) | (se.ppn_low & 0x7u);
            }
        } else if (se_lvl == 1u) {
            gen_ppn = ((se_ppn >> 6) << 9) | ((se_tag & 0x3FULL) << 3) | idx;
        } else if (se_lvl == 2u) {
            gen_ppn = ((se_ppn >> 15) << 18) | ((se_tag & 0x7FFFULL) << 3) | idx;
        } else {
            gen_ppn = ((se_ppn >> 24) << 27) | ((se_tag & 0xFFFFFFULL) << 3) | idx;
        }
        full_gvpn_reg.write(gen_ppn & MASK_44);
    }

    if (resp_fire && q_stage1Hit) {
        idle.write(true);
    }

    if (req_fire && !io_req_bits_stage1Hit && !jmp_bitmap_check_w) {
        const uint64_t in_ppn = io_req_bits_ppn & MASK_44;
        uint64_t gvpn_wire = 0;
        if (current_mode == 9u) {
            const uint8_t init_lvl = io_req_bits_l2Hit ? 1u : (io_req_bits_l3Hit ? 2u : 3u);
            const uint8_t init_gpf = io_req_bits_l2Hit ? 2u : (io_req_bits_l3Hit ? 3u : 0u);
            const uint64_t init_ppn = (io_req_bits_l2Hit || io_req_bits_l3Hit) ? in_ppn : current_satp_ppn;
            level.write(init_lvl);
            af_level.write(init_lvl);
            gpf_level.write(init_gpf);
            ppn.write(init_ppn);
            l3Hit.write(io_req_bits_l3Hit);
            gvpn_wire = init_ppn;
        } else {
            const uint8_t init_lvl = io_req_bits_l2Hit ? 1u : 2u;
            const uint8_t init_gpf = io_req_bits_l2Hit ? 2u : 0u;
            const uint64_t init_ppn = io_req_bits_l2Hit ? in_ppn : current_satp_ppn;
            level.write(init_lvl);
            af_level.write(init_lvl);
            gpf_level.write(init_gpf);
            ppn.write(init_ppn);
            l3Hit.write(false);
            gvpn_wire = init_ppn;
        }
        const uint64_t in_vpn = io_req_bits_req_info_vpn & MASK_38;
        vpn.write(in_vpn);
        l2Hit.write(io_req_bits_l2Hit);
        accessFault.write(false);
        idle.write(false);
        hptw_pageFault.write(false);
        hptw_accessFault.write(false);
        pte_valid.write(false);
        req_s2xlate.write(in_s2xlate);

        if (in_s2xlate == 2u) {
            full_gvpn_reg.write(in_vpn);
            const bool check_gpa_high_fail = (hgatp_mode == 8u) && ((in_vpn >> 29) != 0ULL);
            need_last_s2xlate.write(false);
            if (check_gpa_high_fail) {
                mem_addr_update.write(true);
                first_gvpn_check_fail.write(true);
            } else {
                s_last_hptw_req.write(false);
            }
        } else if (in_s2xlate == 3u) {
            full_gvpn_reg.write(0ULL);
            const bool check_gpa_high_fail =
                (hgatp_mode == 8u) ? ((gvpn_wire >> 29) != 0ULL)
              : (hgatp_mode == 9u) ? ((gvpn_wire >> 38) != 0ULL)
              : false;
            if (check_gpa_high_fail) {
                mem_addr_update.write(true);
                first_gvpn_check_fail.write(true);
            } else {
                need_last_s2xlate.write(true);
                s_hptw_req.write(false);
            }
        } else {
            full_gvpn_reg.write(0ULL);
            need_last_s2xlate.write(false);
            s_pmp_check.write(false);
        }
    }

    if (hptw_req_fire && !q_s_hptw_req) {
        s_hptw_req.write(true);
        w_hptw_resp.write(false);
    }

    if (hptw_resp_fire && !q_w_hptw_resp) {
        w_hptw_resp.write(true);
        const auto& hr = io_hptw_resp_bits_h_resp;
        const bool g_perm_fail = (hr.gaf == 0u) &&
            ((hr.entry_perm_r == 0u) && !(io_csr_priv_mxr && (hr.entry_perm_x != 0u)));
        const bool combined_gpf = (hr.gpf != 0u) || g_perm_fail;
        hptw_pageFault.write(combined_gpf);
        hptw_accessFault.write(hr.gaf != 0u);
        hptw_resp.write(hr);
        hptw_resp_gpf_reg.write(combined_gpf ? 1u : 0u);
        if (!(combined_gpf || (hr.gaf != 0u))) {
            s_pmp_check.write(false);
        } else {
            mem_addr_update.write(true);
            need_last_s2xlate.write(false);
        }
    }

    if (hptw_req_fire && !q_s_last_hptw_req) {
        w_last_hptw_resp.write(false);
        s_last_hptw_req.write(true);
    }

    if (hptw_resp_fire && !q_w_last_hptw_resp && q_stage1Hit) {
        w_last_hptw_resp.write(true);
        hptw_resp_stage2.write(true);
        hptw_resp.write(io_hptw_resp_bits_h_resp);
        hptw_resp_gpf_reg.write(io_hptw_resp_bits_h_resp.gpf & 1u);
    }

    if (hptw_resp_fire && !q_w_last_hptw_resp && !q_stage1Hit) {
        const auto& hr = io_hptw_resp_bits_h_resp;
        hptw_pageFault.write(hr.gpf != 0u);
        hptw_accessFault.write(hr.gaf != 0u);
        hptw_resp.write(hr);
        hptw_resp_gpf_reg.write(hr.gpf & 1u);
        w_last_hptw_resp.write(true);
        mem_addr_update.write(true);
    }

    if (sent_to_pmp && !q_mem_addr_update) {
        s_mem_req.write(false);
        s_pmp_check.write(true);
    }

    if (q_accessFault && !q_idle) {
        s_pmp_check.write(true);
        s_mem_req.write(true);
        w_mem_resp.write(true);
        s_llptw_req.write(true);
        s_hptw_req.write(true);
        w_hptw_resp.write(true);
        s_last_hptw_req.write(true);
        w_last_hptw_resp.write(true);
        mem_addr_update.write(true);
        need_last_s2xlate.write(false);
        s_bitmap_check.write(true);
        w_bitmap_resp.write(true);
        whether_need_bitmap_check.write(false);
        bitmap_checkfailed.write(false);
    }

    if (guestFault && !q_idle) {
        s_pmp_check.write(true);
        s_mem_req.write(true);
        w_mem_resp.write(true);
        s_llptw_req.write(true);
        s_hptw_req.write(true);
        w_hptw_resp.write(true);
        s_last_hptw_req.write(true);
        w_last_hptw_resp.write(true);
        mem_addr_update.write(true);
        need_last_s2xlate.write(false);
        s_bitmap_check.write(true);
        w_bitmap_resp.write(true);
        whether_need_bitmap_check.write(false);
        bitmap_checkfailed.write(false);
    }

    if (mem_req_fire) {
        s_mem_req.write(true);
        w_mem_resp.write(false);
    }

    if (mem_resp_fire && !q_w_mem_resp) {
        w_mem_resp.write(true);
        af_level.write((q_af_level - 1u) & 0x3u);
        const uint8_t next_gpf_lvl =
            ((satp_mode == 8u) && !q_pte_valid && !q_l2Hit)
                ? static_cast<uint8_t>((q_gpf_level - 2u) & 0x3u)
                : static_cast<uint8_t>((q_gpf_level - 1u) & 0x3u);
        gpf_level.write(next_gpf_lvl);
        pte_valid.write(true);
        update_full_gvpn_mem_resp.write(true);
        if (bitmap_enable) {
            whether_need_bitmap_check.write(true);
        } else {
            s_llptw_req.write(false);
            mem_addr_update.write(true);
            whether_need_bitmap_check.write(false);
        }
    }

    if (q_update_full_gvpn) {
        update_full_gvpn_mem_resp.write(false);
        full_gvpn_reg.write(full_gvpn_wire);
    }

    if (q_whether_need_bitmap) {
        if (bitmap_enable && (!enableS2xlate || onlyS1xlate) && is_leaf && !pageFault) {
            s_bitmap_check.write(false);
            whether_need_bitmap_check.write(false);
        } else {
            mem_addr_update.write(true);
            s_llptw_req.write(false);
            whether_need_bitmap_check.write(false);
        }
    }
    if (bitmap_req_fire) {
        s_bitmap_check.write(true);
        w_bitmap_resp.write(false);
    }
    if (bitmap_resp_fire) {
        w_bitmap_resp.write(true);
        mem_addr_update.write(true);
        bitmap_checkfailed.write(io_bitmap_resp_bits_cf);
    }

    if (q_mem_addr_update) {
        if (cond_next_level) {
            level.write((q_level - 1u) & 0x3u);
            if (s2xlate) {
                s_hptw_req.write(false);
            } else {
                s_mem_req.write(false);
            }
            s_llptw_req.write(true);
            mem_addr_update.write(false);
        } else if (io_llptw_valid) {
            if (llptw_fire) {
                idle.write(true);
                s_llptw_req.write(true);
                mem_addr_update.write(false);
                need_last_s2xlate.write(false);
            }
        } else if (s2xlate && q_need_last_s2xlate) {
            need_last_s2xlate.write(false);
            if (!(guestFault || q_accessFault || pageFault || ppn_af)) {
                s_last_hptw_req.write(false);
                mem_addr_update.write(false);
            }
        } else if (io_resp_valid) {
            if (resp_fire) {
                idle.write(true);
                s_llptw_req.write(true);
                mem_addr_update.write(false);
                accessFault.write(false);
                first_gvpn_check_fail.write(false);
                bitmap_checkfailed.write(false);
            }
        }
    }

    if (flush) {
        idle.write(true);
        s_pmp_check.write(true);
        s_mem_req.write(true);
        s_llptw_req.write(true);
        w_mem_resp.write(true);
        accessFault.write(false);
        mem_addr_update.write(false);
        first_gvpn_check_fail.write(false);
        s_hptw_req.write(true);
        w_hptw_resp.write(true);
        s_last_hptw_req.write(true);
        w_last_hptw_resp.write(true);
        s_bitmap_check.write(true);
        w_bitmap_resp.write(true);
        whether_need_bitmap_check.write(false);
        bitmap_checkfailed.write(false);
    }

    // Performance counters (BoolStopWatch + 2-stage DelayN)
    const bool sw_mem_cycle = mem_cycle_stopwatch.evalComb(mem_req_fire, mem_resp_fire, false);
    io_perf_value[0] = perf_pipes[0].evalComb(req_fire ? 1u : 0u);
    io_perf_value[1] = perf_pipes[1].evalComb((!q_idle) ? 1u : 0u);
    io_perf_value[2] = perf_pipes[2].evalComb(q_idle ? 1u : 0u);
    io_perf_value[3] = perf_pipes[3].evalComb((io_resp_valid && !io_resp_ready) ? 1u : 0u);
    io_perf_value[4] = perf_pipes[4].evalComb(mem_req_fire ? 1u : 0u);
    io_perf_value[5] = perf_pipes[5].evalComb(sw_mem_cycle ? 1u : 0u);
    io_perf_value[6] = perf_pipes[6].evalComb((io_mem_req_valid && !io_mem_req_ready) ? 1u : 0u);
}

void PTW::posedge() {
    evalComb();

    // Un-reset registers clock unconditionally on posedge clock
    req_s2xlate.posedge();
    ppn.posedge();
    vpn.posedge();
    l3Hit.posedge();
    l2Hit.posedge();
    jmp_bitmap_check_r.posedge();
    cache_pte.posedge();
    cache_level.posedge();
    source.posedge();
    stage1Hit.posedge();
    stage1_entries.posedge();
    stage1_pteidx.posedge();
    stage1_not_super.posedge();
    hptw_resp_stage2.posedge();
    hptw_resp.posedge();
    hptw_resp_gpf_reg.posedge();
    full_gvpn_reg.posedge();
    for (auto& p : perf_pipes) {
        p.posedge();
    }

    if (in_reset) {
        resetSyncRegs();
    } else {
        idle.posedge();
        level.posedge();
        af_level.posedge();
        gpf_level.posedge();

        s_pmp_check.posedge();
        s_mem_req.posedge();
        s_llptw_req.posedge();
        w_mem_resp.posedge();
        s_hptw_req.posedge();
        w_hptw_resp.posedge();
        s_last_hptw_req.posedge();
        w_last_hptw_resp.posedge();
        mem_addr_update.posedge();

        s_bitmap_check.posedge();
        w_bitmap_resp.posedge();
        whether_need_bitmap_check.posedge();
        bitmap_checkfailed.posedge();

        hptw_pageFault.posedge();
        hptw_accessFault.posedge();
        need_last_s2xlate.posedge();
        first_gvpn_check_fail.posedge();
        pte_valid.posedge();
        accessFault.posedge();
        update_full_gvpn_mem_resp.posedge();
        mem_cycle_stopwatch.posedge();
    }

    evalComb();
}

} // namespace gem5::kmhv3
