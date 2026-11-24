#ifndef __CPU_KMHV3_MEM_DTLB_HH__
#define __CPU_KMHV3_MEM_DTLB_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/mem/pmp.hh"

namespace gem5::kmhv3 {

/**
 * 8-PTE Sector Resp Bundle (1:1 match with PtwSectorResp & HptwResp in MMUBundle.scala / VMemBlock.h)
 */
struct PtwSectorRespBundle {
    uint8_t s2xlate = 0; // 0: noS2xlate, 1: onlyStage1, 2: onlyStage2, 3: allStage
    bool getGpa = false;

    // Stage 1 sector entry
    uint64_t s1_entry_tag = 0;  // 35b (vpn >> 3)
    uint16_t s1_entry_asid = 0; // 16b
    uint16_t s1_entry_vmid = 0; // 14b
    uint8_t s1_entry_n = 0;     // 1b
    uint8_t s1_entry_pbmt = 0;  // 2b
    uint8_t s1_entry_perm_d = 0;
    uint8_t s1_entry_perm_a = 0;
    uint8_t s1_entry_perm_g = 0;
    uint8_t s1_entry_perm_u = 0;
    uint8_t s1_entry_perm_x = 0;
    uint8_t s1_entry_perm_w = 0;
    uint8_t s1_entry_perm_r = 0;
    uint8_t s1_entry_level = 0; // 0: 4KB, 1: 2MB, 2: 1GB, 3: 512GB
    uint8_t s1_entry_v = 0;
    uint64_t s1_entry_ppn = 0;  // 41b (ppn >> 3)
    uint8_t s1_addr_low = 0;    // 3b (vpn & 7)
    std::array<uint8_t, 8> s1_ppn_low{};  // 3b each
    std::array<uint8_t, 8> s1_valididx{}; // 1b each
    std::array<uint8_t, 8> s1_pteidx{};   // 1b each (one-hot requested lane)
    bool s1_pf = false;
    bool s1_af = false;

    // Stage 2 HptwResp
    uint64_t s2_entry_tag = 0;  // 38b
    uint16_t s2_entry_vmid = 0; // 14b
    uint8_t s2_entry_n = 0;
    uint8_t s2_entry_pbmt = 0;
    uint64_t s2_entry_ppn = 0;  // 38b
    uint8_t s2_entry_perm_d = 0;
    uint8_t s2_entry_perm_a = 0;
    uint8_t s2_entry_perm_g = 0;
    uint8_t s2_entry_perm_u = 0;
    uint8_t s2_entry_perm_x = 0;
    uint8_t s2_entry_perm_w = 0;
    uint8_t s2_entry_perm_r = 0;
    uint8_t s2_entry_level = 0;
    bool s2_gpf = false;
    bool s2_gaf = false;

    // MemIdx metadata carried in PTWNewFilter
    bool memidx_is_ld = false;
    bool memidx_is_st = false;
    uint8_t memidx_idx = 0;

    [[nodiscard]] bool hit(uint64_t req_vpn, uint16_t satp_asid, uint16_t vsatp_asid, uint16_t hgatp_vmid,
                           bool ignore_asid = false) const noexcept {
        if (s2xlate == 2) { // onlyStage2
            if (!ignore_asid && s2_entry_vmid != (hgatp_vmid & 0x3FFFu)) return false;
            uint8_t lvl = s2_entry_level;
            uint64_t shift = (lvl == 0) ? 0 : ((lvl == 1) ? 9 : ((lvl == 2) ? 18 : 27));
            return (req_vpn >> shift) == (s2_entry_tag >> shift);
        }
        uint16_t cmp_asid = (s2xlate != 0) ? vsatp_asid : satp_asid;
        if (!ignore_asid) {
            if (!s1_entry_perm_g && s1_entry_asid != cmp_asid) return false;
            if (s2xlate != 0 && s1_entry_vmid != (hgatp_vmid & 0x3FFFu)) return false;
        }
        uint8_t lvl = s1_entry_level;
        if (lvl == 0) {
            uint64_t tag = req_vpn >> 3;
            if (s1_entry_n) {
                return (tag >> 1) == (s1_entry_tag >> 1);
            }
            uint8_t low = static_cast<uint8_t>(req_vpn & 0x7u);
            if (!s1_valididx[low]) return false;
            return tag == s1_entry_tag;
        } else {
            uint64_t shift = (lvl == 1) ? 9 : ((lvl == 2) ? 18 : 27);
            uint64_t full_tag = (s1_entry_tag << 3) | (s1_addr_low & 0x7u);
            return (req_vpn >> shift) == (full_tag >> shift);
        }
    }

    [[nodiscard]] uint64_t genS1PPN(uint64_t req_vpn) const noexcept {
        uint8_t low = static_cast<uint8_t>(req_vpn & 0x7u);
        uint64_t base_ppn = (s1_entry_ppn << 3) | (s1_ppn_low[low] & 0x7u);
        if (s1_entry_level == 0) {
            if (s1_entry_n) {
                return (base_ppn & ~0xFULL) | (req_vpn & 0xFULL);
            }
            return base_ppn;
        } else if (s1_entry_level == 1) {
            return (base_ppn & ~0x1FFULL) | (req_vpn & 0x1FFULL);
        } else if (s1_entry_level == 2) {
            return (base_ppn & ~0x3FFFFULL) | (req_vpn & 0x3FFFFULL);
        } else {
            return (base_ppn & ~0x7FFFFFFULL) | (req_vpn & 0x7FFFFFFULL);
        }
    }

    [[nodiscard]] uint64_t genS1GVPN(uint64_t req_vpn) const noexcept {
        bool is_non_leaf = !(s1_entry_perm_r || s1_entry_perm_x || s1_entry_perm_w) &&
                           s1_entry_v && !s1_pf && !s1_af;
        if (is_non_leaf) {
            uint8_t low = static_cast<uint8_t>(req_vpn & 0x7u);
            return ((s1_entry_ppn & 0x1FFFFFFFFFFULL) << 3) | (s1_ppn_low[low] & 0x7u);
        }
        return genS1PPN(req_vpn);
    }

    [[nodiscard]] bool s1IsLeaf() const noexcept {
        return (s1_entry_perm_r || s1_entry_perm_x || s1_entry_perm_w) && (s1_entry_v != 0);
    }

    [[nodiscard]] bool s1IsFakePte() const noexcept {
        return !s1_pf && !s1_entry_v && !s1_af;
    }

    [[nodiscard]] uint64_t genS2PPN(uint64_t gvpn) const noexcept {
        if (s2_entry_level == 0) {
            if (s2_entry_n) return (s2_entry_ppn & ~0xFULL) | (gvpn & 0xFULL);
            return s2_entry_ppn;
        } else if (s2_entry_level == 1) {
            return (s2_entry_ppn & ~0x1FFULL) | (gvpn & 0x1FFULL);
        } else if (s2_entry_level == 2) {
            return (s2_entry_ppn & ~0x3FFFFULL) | (gvpn & 0x3FFFFULL);
        } else {
            return (s2_entry_ppn & ~0x7FFFFFFULL) | (gvpn & 0x7FFFFFFULL);
        }
    }
};

struct L1TlbReq {
    bool valid = false;
    uint64_t vaddr = 0;    // 50b
    uint64_t fullva = 0;   // 64b
    bool checkfullva = false;
    uint8_t cmd = 0;       // 0: read, 1: write, 2: exec, 4+: amo
    bool hyperinst = false;
    bool hlvx = false;
    uint8_t size = 0;
    bool kill = false;
    bool isPrefetch = false;
    bool no_translate = false;
    uint64_t pmp_addr = 0;
    bool memidx_is_ld = false;
    bool memidx_is_st = false;
    uint8_t memidx_idx = 0;
    RobPtr352 robIdx{};
    bool isFirstIssue = false;
};

struct L1TlbResp {
    bool valid = false;
    uint64_t paddr = 0;  // 48b
    uint64_t gpaddr = 0; // 64b
    uint64_t fullva = 0; // 64b
    uint8_t pbmt = 0;    // 2b (0: PMA, 1: NC, 2: IO)
    bool miss = false;
    bool fastMiss = false;
    bool ptwBack = false;
    bool isForVSnonLeafPTE = false;
    bool vaNeedExt = true;
    bool isHyper = false;
    bool pf_ld = false, pf_st = false, pf_instr = false;
    bool gpf_ld = false, gpf_st = false, gpf_instr = false;
    bool af_ld = false, af_st = false, af_instr = false;
};

struct TlbToPtwReq {
    bool valid = false;
    bool ready = true;
    uint64_t vpn = 0; // 38b
    uint8_t s2xlate = 0;
    bool getGpa = false;
    bool memidx_is_ld = false;
    bool memidx_is_st = false;
    uint8_t memidx_idx = 0;
};

struct TlbHintReq {
    uint8_t id = 0;
    bool full = false;
};

struct TlbHintBundle {
    std::array<TlbHintReq, 3> req{};
    bool resp_valid = false;
    uint8_t resp_id = 0;
    bool resp_replay_all = false;
};

/**
 * TLBNonBlock<Width, FenceDelay>: Exact 1:1 48-way Sector-TLB matching TLB.scala & TLBStorage.scala.
 */
template <size_t Width, size_t FenceDelay = 2>
class TLBNonBlock {
public:
    static constexpr size_t NWays = 48;

    struct SectorWay {
        bool valid = false;
        PtwSectorRespBundle data{};
    };

private:
    std::array<SectorWay, NWays> ways{};
    std::array<SectorWay, NWays> next_ways{};
    MemPseudoLRU<NWays> plru{};

    DelayN<MemSfenceBundle, FenceDelay> sfence_delay{};
    DelayN<MemTlbCsrBundle, FenceDelay> csr_delay{};
    Reg<RedirectMemBundle> redirect_prev{};

    // Per-port S0->S1 pipeline state
    std::array<Reg<bool>, Width> s1_valid{};
    std::array<RegEnable<L1TlbReq>, Width> s1_req{};
    std::array<RegEnable<uint8_t>, Width> s1_s2xlate{};
    std::array<RegEnable<bool>, Width> s1_virt{};
    std::array<RegEnable<bool>, Width> s1_prepf{};
    std::array<RegEnable<bool>, Width> s1_pregpf{};
    std::array<RegEnable<bool>, Width> s1_preaf{};
    std::array<Reg<bool>, Width> s1_no_trans{};
    std::array<Reg<bool>, Width> s1_req_fired{};

    // Storage S1 read pipeline & ptw_resp_bypass (TLB.scala:703-734)
    std::array<RegEnable<uint64_t>, Width> s1_hit_vec{};
    std::array<Reg<bool>, Width> s1_bypass_hit{};
    std::array<RegEnable<PtwSectorRespBundle>, Width> s1_bypass_data{};
    std::array<RegEnable<uint64_t>, Width> s1_p_gvpn{};
    std::array<RegEnable<uint8_t>, Width> s1_p_s1_level{};
    std::array<RegEnable<bool>, Width> s1_p_s1_isLeaf{};
    std::array<RegEnable<bool>, Width> s1_p_s1_isFakePte{};

    // need_gpa & resp_gpa_* registers (TLB.scala:108-118, 320-344)
    Reg<bool> need_gpa{false};
    Reg<bool> need_clear_need_gpa{false};
    Reg<RobPtr352> need_gpa_robidx{};
    Reg<uint64_t> need_gpa_vpn{0};
    Reg<uint64_t> resp_gpa_gvpn{0};
    Reg<bool> resp_gpa_refill{false};
    Reg<uint8_t> resp_s1_level{0};
    Reg<bool> resp_s1_isLeaf{false};
    Reg<bool> resp_s1_isFakePte{false};

    // ptw_already_back & 1-cycle delayed refill PLRU touch (TLBStorage.scala:194-201)
    Reg<bool> ptw_already_back_v{false};
    RegEnable<PtwSectorRespBundle> ptw_resp_bits_reg{};
    Reg<bool> refill_v_prev{false};
    RegEnable<size_t> refill_way_prev{0};

    static constexpr int64_t signExt(uint64_t v, unsigned bits) noexcept {
        const unsigned shift = 64 - bits;
        return static_cast<int64_t>(v << shift) >> shift;
    }

public:
    std::array<L1TlbResp, Width> resp_out{};
    std::array<TlbToPtwReq, Width> ptw_req_out{};
    std::array<bool, Width> pmp_req_valid{};
    std::array<uint64_t, Width> pmp_req_addr{};
    std::array<uint8_t, Width> pmp_req_cmd{};
    std::array<bool, Width> tlbreplay_out{};

    void reset() {
        for (auto& w : ways) w = SectorWay{};
        next_ways = ways;
        plru.reset();
        sfence_delay.reset();
        csr_delay.reset();
        redirect_prev.reset();
        for (size_t i = 0; i < Width; ++i) {
            s1_valid[i].reset();
            s1_no_trans[i].reset();
            s1_req_fired[i].reset();
            s1_bypass_hit[i].reset();
        }
        need_gpa.reset();
        need_clear_need_gpa.reset();
        need_gpa_robidx.reset();
        need_gpa_vpn.reset();
        resp_gpa_gvpn.reset();
        resp_gpa_refill.reset();
        resp_s1_level.reset();
        resp_s1_isLeaf.reset();
        resp_s1_isFakePte.reset();
        ptw_already_back_v.reset();
        refill_v_prev.reset();
    }

    void evalComb(const std::array<L1TlbReq, Width>& req_in,
                  const std::array<bool, Width>& req_kill_s1,
                  bool ptw_resp_valid,
                  const PtwSectorRespBundle& ptw_resp_bits,
                  const MemSfenceBundle& sfence_in,
                  const MemTlbCsrBundle& csr_in,
                  const RedirectMemBundle& redirect_in) {
        const MemSfenceBundle sf = sfence_delay.evalComb(sfence_in);
        const MemTlbCsrBundle csr = csr_delay.evalComb(csr_in);

        const bool flush_mmu = sf.valid || csr.satp_changed || csr.vsatp_changed ||
                               csr.hgatp_changed || csr.priv_virt_changed;
        const bool sv39 = (csr.satp_mode == 8);
        const bool sv48 = (csr.satp_mode == 9);
        const bool sv39vs = (csr.vsatp_mode == 8);
        const bool sv48vs = (csr.vsatp_mode == 9);
        const bool sv39x4 = (csr.hgatp_mode == 8);
        const bool sv48x4 = (csr.hgatp_mode == 9);

        const bool do_refill = ptw_resp_valid && !ptw_resp_bits.getGpa && !flush_mmu;
        const size_t refill_way = plru.way();

        // ---------------- Stage 1 (Output & Permission Check) ----------------
        std::array<Valid<size_t>, Width> plru_touches{};
        for (size_t i = 0; i < Width; ++i) {
            L1TlbResp r{};
            TlbToPtwReq preq{};
            pmp_req_valid[i] = false;
            pmp_req_addr[i] = 0;
            pmp_req_cmd[i] = 0;
            tlbreplay_out[i] = false;

            const bool v = s1_valid[i].read();
            const L1TlbReq& qreq = s1_req[i].read();
            const uint8_t s2x = s1_s2xlate[i].read();
            const bool virt = s1_virt[i].read() || (v && qreq.hyperinst);
            const uint8_t mode = (v && qreq.hyperinst) ? (csr.priv_spvp ? 1 : 0) : csr.priv_dmode;
            const bool vm_en = !virt && (sv39 || sv48) && (mode < 3);
            const bool s2_en = virt && (sv39vs || sv48vs || sv39x4 || sv48x4) && (mode < 3);
            const bool no_trans = s1_no_trans[i].read();
            const bool trans_en = (vm_en || s2_en) && !no_trans;

            const uint64_t hv = s1_hit_vec[i].read();
            const bool e_hit = (hv != 0);
            const bool p_hit = s1_bypass_hit[i].read();
            const bool hit = e_hit || p_hit;
            const bool miss_vec = (!hit && trans_en);
            bool resp_miss = miss_vec;

            PtwSectorRespBundle e_sel{};
            if (e_hit) {
                size_t touch_w = 0;
                bool first = true;
                for (size_t w = 0; w < NWays; ++w) {
                    if ((hv >> w) & 1ULL) {
                        if (first) { e_sel = ways[w].data; first = false; }
                        touch_w |= w;
                    }
                }
                plru_touches[i] = Valid<size_t>(s1_req_fired[i].read(), touch_w);
            }
            const PtwSectorRespBundle sel = p_hit ? s1_bypass_data[i].read() : e_sel;

            const uint64_t req_vpn = (qreq.vaddr >> 12) & 0x3FFFFFFFFFULL;
            const uint64_t off = qreq.vaddr & 0xFFFULL;
            const uint64_t s1_ppn = sel.genS1PPN(req_vpn);
            const uint64_t s2_gvpn = (s2x == 2) ? req_vpn : s1_ppn;
            const uint64_t s2_ppn = sel.genS2PPN(s2_gvpn);
            const uint64_t s1_pa = ((s1_ppn << 12) | off) & 0xFFFFFFFFFFFFULL;
            const uint64_t s2_pa = ((s2_ppn << 12) | off) & 0xFFFFFFFFFFFFULL;
            const uint64_t trans_pa = (s2x == 2 || s2x == 3) ? s2_pa : s1_pa;
            const uint64_t vaddr_sext = static_cast<uint64_t>(signExt(qreq.vaddr & ((1ULL << 50) - 1ULL), 50)) & 0xFFFFFFFFFFFFULL;
            const uint64_t raw_pa = no_trans
                ? (req_in[i].pmp_addr & 0xFFFFFFFFFFFFULL)
                : vaddr_sext;

            // Exact gpaddr calculation (TLB.scala:375-404, GPAddrBits=50)
            const uint64_t gvpn_d = p_hit ? s1_p_gvpn[i].read() : resp_gpa_gvpn.read();
            const uint8_t level_d = p_hit ? s1_p_s1_level[i].read() : resp_s1_level.read();
            const bool isLeaf_d = p_hit ? s1_p_s1_isLeaf[i].read() : resp_s1_isLeaf.read();
            const bool isFakePte_d = p_hit ? s1_p_s1_isFakePte[i].read() : resp_s1_isFakePte.read();
            const uint8_t r_s2xlate_d = hit ? sel.s2xlate : 0;
            uint8_t vpn_idx = 0;
            if (isFakePte_d && csr.vsatp_mode == 8) vpn_idx = 2;
            else if (isFakePte_d && csr.vsatp_mode == 9) vpn_idx = 3;
            else if (!isFakePte_d) vpn_idx = static_cast<uint8_t>((level_d - 1u) & 0x3u);

            const bool is_itlb = (qreq.cmd == 2);
            const uint64_t cross_va = (is_itlb || (((qreq.fullva >> 12) & 1ULL) != ((vaddr_sext >> 12) & 1ULL)))
                ? (qreq.vaddr & ((1ULL << 50) - 1ULL))
                : qreq.fullva;
            const uint64_t cross_vpn = (cross_va >> 12) & 0x3FFFFFFFFFULL;
            const uint64_t vpnn_part = (cross_vpn >> (9u * (vpn_idx & 0x3u))) & 0x1FFULL;
            const uint64_t gpaddr_offset = isLeaf_d ? (cross_va & 0xFFFULL) : (vpnn_part << 3);
            const uint64_t gpaddr_calc = ((gvpn_d << 12) | gpaddr_offset) & ((1ULL << 50) - 1ULL);

            r.valid = v;
            r.paddr = trans_en ? trans_pa : raw_pa;
            r.gpaddr = ((r_s2xlate_d == 2) ? cross_va : gpaddr_calc) & ((1ULL << 50) - 1ULL);
            r.fullva = qreq.fullva;
            r.ptwBack = ptw_resp_valid;
            r.fastMiss = !hit && trans_en;
            r.isHyper = v && qreq.hyperinst;

            // PBMT
            uint8_t pbmt_res = 0;
            if (trans_en && hit) {
                if (s2x == 2) pbmt_res = sel.s2_entry_pbmt;
                else if (s2x == 3) pbmt_res = (sel.s1_entry_pbmt != 0) ? sel.s1_entry_pbmt : sel.s2_entry_pbmt;
                else pbmt_res = sel.s1_entry_pbmt;
            }
            r.pbmt = pbmt_res;

            // Permission & Exception Check (MMUBundle.scala:437-450 & TLB.scala:459-461)
            const bool cmd_is_read  = (qreq.cmd & 0x3u) == 0u;
            const bool cmd_is_write = (qreq.cmd & 0x3u) == 1u;
            const bool is_amo  = (qreq.cmd == 0x5u);
            const bool is_ld   = cmd_is_read && !is_amo;
            const bool is_st   = cmd_is_write || is_amo;
            const bool is_inst = (qreq.cmd & 0x3u) == 2u;

            const bool prepf = s1_prepf[i].read() && qreq.checkfullva;
            const bool pregpf = s1_pregpf[i].read() && qreq.checkfullva;
            const bool preaf = s1_preaf[i].read() && qreq.checkfullva;

            if (prepf || pregpf || preaf) {
                r.isForVSnonLeafPTE = false;
                r.vaNeedExt = false;
                r.pf_ld = prepf && is_ld;
                r.pf_st = prepf && is_st;
                r.pf_instr = prepf && is_inst;
                r.gpf_ld = pregpf && is_ld;
                r.gpf_st = pregpf && is_st;
                r.gpf_instr = pregpf && is_inst;
                r.af_ld = preaf && cmd_is_read;
                r.af_st = preaf && cmd_is_write;
                r.af_instr = preaf && is_inst;
                r.gpaddr = (is_inst ? (qreq.fullva & ((1ULL << 51) - 1ULL)) : qreq.fullva) & ((1ULL << 50) - 1ULL);
                resp_miss = false;
            } else if (trans_en && hit) {
                const bool only_s2 = (s2x == 2);
                const bool all_s2  = (s2x == 3);
                const bool af = (!only_s2 && sel.s1_af) || ((only_s2 || all_s2) && sel.s2_gaf);

                const bool sum = virt ? csr.priv_vsum : csr.priv_sum;
                const bool mxr = virt ? (csr.priv_vmxr || csr.priv_mxr) : csr.priv_mxr;
                const bool mode_ok = !((mode == 0 && !sel.s1_entry_perm_u) ||
                                       (mode == 1 && sel.s1_entry_perm_u && !sum));
                const bool ld_ok = mode_ok && (qreq.hlvx ? sel.s1_entry_perm_x
                                                         : (sel.s1_entry_perm_r || (mxr && sel.s1_entry_perm_x)));
                const bool st_ok = mode_ok && sel.s1_entry_perm_w;
                const bool in_ok = mode_ok && sel.s1_entry_perm_x;

                const bool ld_upd = !sel.s1_entry_perm_a && is_ld;
                const bool st_upd = (!sel.s1_entry_perm_a || !sel.s1_entry_perm_d) && is_st;
                const bool in_upd = !sel.s1_entry_perm_a && is_inst;

                const bool s1_v = !only_s2;
                const bool is_fake = !sel.s1_entry_v && !sel.s1_pf && !sel.s1_af && !only_s2;
                const bool is_nonleaf = !(sel.s1_entry_perm_r || sel.s1_entry_perm_w || sel.s1_entry_perm_x) &&
                                        sel.s1_entry_v && !sel.s1_pf && !sel.s1_af;
                const bool ld_pf = ((!ld_ok) || sel.s1_pf || ld_upd) && is_ld;
                const bool st_pf = ((!st_ok) || sel.s1_pf || st_upd) && is_st;
                const bool in_pf = ((!in_ok) || sel.s1_pf || in_upd) && is_inst;
                const bool has_pf = (ld_pf || st_pf || in_pf) && s1_v && !af && !is_fake && !is_nonleaf;

                const bool s2_v = only_s2 || all_s2;
                const bool g_ld_ok = qreq.hlvx ? sel.s2_entry_perm_x
                                               : (sel.s2_entry_perm_r || (csr.priv_mxr && sel.s2_entry_perm_x));
                const bool g_st_ok = sel.s2_entry_perm_w != 0;
                const bool g_in_ok = sel.s2_entry_perm_x != 0;
                const bool g_ld_upd = !sel.s2_entry_perm_a && is_ld;
                const bool g_st_upd = (!sel.s2_entry_perm_a || !sel.s2_entry_perm_d) && is_st;
                const bool g_in_upd = !sel.s2_entry_perm_a && is_inst;

                r.isForVSnonLeafPTE = is_nonleaf || is_fake;
                r.vaNeedExt = true;
                r.pf_ld = ld_pf && s1_v && !af && !is_fake && !is_nonleaf;
                r.pf_st = st_pf && s1_v && !af && !is_fake && !is_nonleaf;
                r.pf_instr = in_pf && s1_v && !af && !is_fake && !is_nonleaf;

                r.gpf_ld = ((!g_ld_ok) || sel.s2_gpf || g_ld_upd) && s2_v && !af && !has_pf && is_ld;
                r.gpf_st = ((!g_st_ok) || sel.s2_gpf || g_st_upd) && s2_v && !af && !has_pf && is_st;
                r.gpf_instr = ((!g_in_ok) || sel.s2_gpf || g_in_upd) && s2_v && !af && !has_pf && is_inst;

                r.af_ld = af && cmd_is_read;
                r.af_st = af && cmd_is_write;
                r.af_instr = af && is_inst;
            } else {
                const bool only_s2 = (s2x == 2);
                const bool is_fake = !sel.s1_entry_v && !sel.s1_pf && !sel.s1_af && !only_s2;
                const bool is_nonleaf = !(sel.s1_entry_perm_r || sel.s1_entry_perm_w || sel.s1_entry_perm_x) &&
                                        sel.s1_entry_v && !sel.s1_pf && !sel.s1_af;
                r.isForVSnonLeafPTE = is_nonleaf || is_fake;
                r.vaNeedExt = true;
            }

            r.miss = resp_miss;
            resp_out[i] = r;

            // PMP Check Request
            pmp_req_valid[i] = v || no_trans;
            pmp_req_addr[i] = r.paddr;
            pmp_req_cmd[i] = qreq.cmd;

            // Non-blocking Miss -> PTW Req or TLB Replay
            const bool ptw_just_back = ptw_resp_valid && (s2x == ptw_resp_bits.s2xlate) &&
                ptw_resp_bits.hit(req_vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
            const bool ptw_already_back = ptw_already_back_v.read() &&
                (s2x == ptw_resp_bits_reg.read().s2xlate) &&
                ptw_resp_bits_reg.read().hit(req_vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);

            preq.vpn = req_vpn;
            preq.s2xlate = s2x;
            preq.getGpa = false;
            preq.memidx_is_ld = qreq.memidx_is_ld;
            preq.memidx_is_st = qreq.memidx_is_st;
            preq.memidx_idx = qreq.memidx_idx;
            if (v && miss_vec) {
                if (ptw_just_back || ptw_already_back) {
                    tlbreplay_out[i] = true;
                } else {
                    preq.valid = true;
                }
            }
            if (req_kill_s1[i] && s1_req_fired[i].read()) {
                preq.valid = false;
                tlbreplay_out[i] = true;
            }
            ptw_req_out[i] = preq;
        }
        if (refill_v_prev.read()) {
            for (size_t i = 0; i < Width; ++i) {
                plru_touches[i] = Valid<size_t>(true, refill_way_prev.read());
            }
        }
        plru.evalCombAccess(plru_touches);

        // ---------------- Stage 0 (Lookup & Next-Cycle Latch) ----------------
        for (size_t i = 0; i < Width; ++i) {
            const L1TlbReq& in = req_in[i];
            const bool fire = in.valid;
            const bool virt_in = csr.priv_virt || in.hyperinst;
            uint8_t s2x_in = 0;
            if (virt_in) {
                if (csr.vsatp_mode != 0 && csr.hgatp_mode != 0) s2x_in = 3;
                else if (csr.vsatp_mode == 0) s2x_in = 2;
                else s2x_in = 1;
            }
            const uint8_t premode = in.hyperinst ? (csr.priv_spvp ? 1 : 0) : csr.priv_dmode;
            const bool prevm = !virt_in && (sv39 || sv48) && (premode < 3);
            const bool pres2 = virt_in && (sv39vs || sv48vs || sv39x4 || sv48x4) && (premode < 3);

            uint8_t pmm = 0;
            if (in.cmd == 2 || in.hlvx) {
                pmm = 0;
            } else if (premode == 3) {
                pmm = csr.pmm_mseccfg;
            } else if (virt_in ? (csr.priv_vmxr || csr.priv_mxr) : csr.priv_mxr) {
                pmm = 0;
            } else if (!virt_in && premode == 1) {
                pmm = csr.pmm_menvcfg;
            } else if (virt_in && premode == 1) {
                pmm = csr.pmm_henvcfg;
            } else if (in.hyperinst && csr.priv_imode == 0) {
                pmm = csr.pmm_hstatus;
            } else if (premode == 0) {
                pmm = csr.pmm_senvcfg;
            }
            uint64_t eff_va = in.fullva;
            if (prevm || (pres2 && csr.vsatp_mode != 0)) {
                if (pmm == 2U) eff_va = static_cast<uint64_t>(signExt(in.fullva & ((1ULL << 57) - 1ULL), 57));
                else if (pmm == 3U) eff_va = static_cast<uint64_t>(signExt(in.fullva & ((1ULL << 48) - 1ULL), 48));
            } else {
                if (pmm == 2U) eff_va = in.fullva & ((1ULL << 57) - 1ULL);
                else if (pmm == 3U) eff_va = in.fullva & ((1ULL << 48) - 1ULL);
            }
            bool prepf = false, pregpf = false, preaf = false;
            if (pres2) {
                if (csr.vsatp_mode == 8) prepf = (static_cast<uint64_t>(signExt(eff_va & ((1ULL << 39) - 1ULL), 39)) != eff_va);
                else if (csr.vsatp_mode == 9) prepf = (static_cast<uint64_t>(signExt(eff_va & ((1ULL << 48) - 1ULL), 48)) != eff_va);
                else if (csr.vsatp_mode == 0) {
                    if (sv39x4) pregpf = ((eff_va >> 41) != 0);
                    else if (sv48x4) pregpf = ((eff_va >> 50) != 0);
                }
            } else if (prevm) {
                if (sv48) prepf = (static_cast<uint64_t>(signExt(eff_va & ((1ULL << 48) - 1ULL), 48)) != eff_va);
                else if (sv39) prepf = (static_cast<uint64_t>(signExt(eff_va & ((1ULL << 39) - 1ULL), 39)) != eff_va);
            } else {
                preaf = ((eff_va >> 48) != 0);
            }

            const uint64_t vpn_in = (in.vaddr >> 12) & 0x3FFFFFFFFFULL;
            uint64_t hvec = 0;
            for (size_t w = 0; w < NWays; ++w) {
                if (do_refill && w == refill_way) continue; // !refill_mask(w)
                if (ways[w].valid && ways[w].data.s2xlate == s2x_in &&
                    ways[w].data.hit(vpn_in, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid)) {
                    hvec |= (1ULL << w);
                }
            }
            const bool p_hit_fast = ptw_resp_valid && (ptw_resp_bits.s2xlate == s2x_in) &&
                ptw_resp_bits.hit(vpn_in, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
            const uint64_t p_gvpn_in = (s2x_in == 2) ? ptw_resp_bits.s2_entry_tag : ptw_resp_bits.genS1GVPN(vpn_in);

            s1_valid[i].write(fire && !in.kill);
            s1_req_fired[i].write(fire);
            s1_no_trans[i].write(in.no_translate);
            L1TlbReq in_eff = in;
            in_eff.fullva = eff_va;
            s1_req[i].update(in_eff, fire);
            s1_s2xlate[i].update(s2x_in, fire);
            s1_virt[i].update(csr.priv_virt, fire);
            s1_prepf[i].update(prepf, fire);
            s1_pregpf[i].update(pregpf, fire);
            s1_preaf[i].update(preaf, fire);
            s1_hit_vec[i].update(hvec, fire);
            s1_bypass_hit[i].write(p_hit_fast);
            s1_bypass_data[i].update(ptw_resp_bits, ptw_resp_valid);
            s1_p_gvpn[i].update(p_gvpn_in, ptw_resp_valid);
            s1_p_s1_level[i].update(ptw_resp_bits.s1_entry_level, ptw_resp_valid);
            s1_p_s1_isLeaf[i].update(ptw_resp_bits.s1IsLeaf(), ptw_resp_valid);
            s1_p_s1_isFakePte[i].update(ptw_resp_bits.s1IsFakePte(), ptw_resp_valid);
        }

        // ---------------- Storage Refill & Sfence Flush ----------------
        next_ways = ways;
        if (do_refill) {
            next_ways[refill_way].valid = true;
            next_ways[refill_way].data = ptw_resp_bits;
        }
        if (sf.valid) {
            const uint64_t sf_vpn = (sf.addr >> 12) & 0x3FFFFFFFFFULL;
            const uint16_t cur_vmid = csr.hgatp_vmid & 0x3FFFu;
            for (size_t w = 0; w < NWays; ++w) {
                if (!next_ways[w].valid) continue;
                const auto& d = next_ways[w].data;
                const uint16_t ent_vmid = (d.s2xlate == 2) ? (d.s2_entry_vmid & 0x3FFFu) : (d.s1_entry_vmid & 0x3FFFu);
                if (sf.hg) {
                    if (d.s2xlate != 0 && (sf.rs2 || ent_vmid == (sf.id & 0x3FFFu))) {
                        next_ways[w].valid = false;
                    }
                } else if (sf.hv) {
                    if (d.s2xlate != 0 && ent_vmid == cur_vmid &&
                        (sf.rs2 || (!d.s1_entry_perm_g && d.s1_entry_asid == sf.id))) {
                        next_ways[w].valid = false;
                    }
                } else {
                    if (sf.rs1 || csr.priv_virt) {
                        bool domain_match = (!csr.priv_virt && d.s2xlate == 0) ||
                                            (csr.priv_virt && d.s2xlate != 0 && ent_vmid == cur_vmid);
                        if (domain_match && (sf.rs2 || (!d.s1_entry_perm_g && d.s1_entry_asid == sf.id))) {
                            next_ways[w].valid = false;
                        }
                    } else if (d.s2xlate == 0) {
                        if (sf.rs2) {
                            if (d.hit(sf_vpn, sf.id, sf.id, cur_vmid, true)) next_ways[w].valid = false;
                        } else {
                            if (!d.s1_entry_perm_g && d.hit(sf_vpn, sf.id, sf.id, cur_vmid, false)) {
                                next_ways[w].valid = false;
                            }
                        }
                    }
                }
            }
        }

        ptw_already_back_v.write(ptw_resp_valid);
        ptw_resp_bits_reg.update(ptw_resp_bits, ptw_resp_valid);
        refill_v_prev.write(do_refill);
        refill_way_prev.update(refill_way, do_refill);
        redirect_prev.write(redirect_in);
    }

    void posedge(bool in_reset = false) {
        sfence_delay.posedge();
        csr_delay.posedge();
        for (size_t i = 0; i < Width; ++i) {
            s1_req[i].posedge();
            s1_s2xlate[i].posedge();
            s1_virt[i].posedge();
            s1_prepf[i].posedge();
            s1_pregpf[i].posedge();
            s1_preaf[i].posedge();
            s1_hit_vec[i].posedge();
            s1_bypass_hit[i].posedge();
            s1_bypass_data[i].posedge();
            s1_p_gvpn[i].posedge();
            s1_p_s1_level[i].posedge();
            s1_p_s1_isLeaf[i].posedge();
            s1_p_s1_isFakePte[i].posedge();
            s1_no_trans[i].posedge();
        }
        ptw_resp_bits_reg.posedge();
        refill_way_prev.posedge();

        if (in_reset) {
            for (auto& w : ways) w.valid = false;
            plru.reset();
            for (size_t i = 0; i < Width; ++i) {
                s1_valid[i].reset();
                s1_req_fired[i].reset();
            }
            ptw_already_back_v.reset();
            refill_v_prev.reset();
            redirect_prev.reset();
        } else {
            ways = next_ways;
            plru.posedge(false);
            for (size_t i = 0; i < Width; ++i) {
                s1_valid[i].posedge();
                s1_req_fired[i].posedge();
            }
            need_gpa.posedge();
        need_clear_need_gpa.posedge();
        need_gpa_robidx.posedge();
        need_gpa_vpn.posedge();
        resp_gpa_gvpn.posedge();
        resp_gpa_refill.posedge();
        resp_s1_level.posedge();
        resp_s1_isLeaf.posedge();
        resp_s1_isFakePte.posedge();
        ptw_already_back_v.posedge();
            refill_v_prev.posedge();
            redirect_prev.posedge();
        }
    }
};

/**
 * DTLB Subsystem Wrapper (dtlb_ld x4, dtlb_st x2, dtlb_prefetch x3 + 9 PMPCheckers).
 * Preserves legacy translate/insert/flush helpers while running genuine 1:1 RTL TLBs.
 */
class DTLB {
public:
    static constexpr size_t Entries = 48;
    static constexpr size_t LdPorts = 4; // 0..2 LoadUnits, 3 StreamPF
    static constexpr size_t StPorts = 2; // 0..1 StoreUnits
    static constexpr size_t PfPorts = 3; // 0 L2toL1DTLB, 1..2 Prefetchers
    static constexpr size_t TotalPorts = LdPorts + StPorts + PfPorts; // 9

    TLBNonBlock<LdPorts, 2> dtlb_ld{};
    TLBNonBlock<StPorts, 2> dtlb_st{};
    TLBNonBlock<PfPorts, 2> dtlb_pf{};

    PMPModule pmp{};
    std::array<RegisteredPMPChecker, TotalPorts> pmp_checkers{};

    // Registered PTW response fanout (MemBlock.scala: ptw_resp_next, ptw_resp_v)
    Reg<bool> ptw_resp_v{false};
    RegEnable<PtwSectorRespBundle> ptw_resp_data_reg{};
    RegEnable<uint16_t> ptw_resp_vec_reg{0};
    RegEnable<uint16_t> ptw_resp_gpa_reg{0};

    std::array<Reg<bool>, 3> tlbreplay_reg{};
    std::array<Reg<bool>, 3> dtlb_ld0_tlbreplay_reg{};

    // Outputs to PTWNewFilter (9 ports)
    std::array<TlbToPtwReq, TotalPorts> ptw_reqs{};

private:
    bool in_reset = true;

public:
    DTLB();
    ~DTLB() = default;

    void reset(bool rst);
    void evalComb();
    void evalComb(const std::array<L1TlbReq, LdPorts>& ld_reqs,
                  const std::array<bool, LdPorts>& ld_kills,
                  const std::array<L1TlbReq, StPorts>& st_reqs,
                  const std::array<bool, StPorts>& st_kills,
                  const std::array<L1TlbReq, PfPorts>& pf_reqs,
                  bool filter_resp_valid,
                  const PtwSectorRespBundle& filter_resp_data,
                  uint16_t filter_resp_vec,
                  uint16_t filter_resp_gpa,
                  const std::array<bool, TotalPorts>& filter_req_ready,
                  const MemSfenceBundle& sfence_delayed,
                  const MemTlbCsrBundle& tlbcsr_delayed,
                  const CustomCsrCtrlBundle& csrCtrl_delayed,
                  const RedirectMemBundle& redirect_reg);
    void posedge();

    [[nodiscard]] bool getTlbReplayHint(size_t ldu_idx) const noexcept {
        return tlbreplay_reg[ldu_idx].read() || dtlb_ld0_tlbreplay_reg[ldu_idx].read();
    }

    // Legacy compatibility helpers
    bool translate(uint64_t vaddr, uint64_t& paddr, uint8_t asid = 0);
    void insert(uint64_t vpn, uint64_t ppn, uint8_t asid, uint8_t perm);
    void flush();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::DTLB;
}

#endif // __CPU_KMHV3_MEM_DTLB_HH__
