#include "cpu/kmhv3/frontend/itlb.hh"
#include <algorithm>

namespace gem5::kmhv3 {

namespace {
constexpr size_t kVpnLen = 38;        // 50 - 12
constexpr size_t kVpnnLen = 9;
constexpr size_t kSectorWidth = 3;    // log2(8)
constexpr size_t kSectorVpnLen = 35;  // 38 - 3
constexpr size_t kPpnLen = 36;        // 48 - 12
constexpr size_t kSectorPpnLen = 33;  // 36 - 3
constexpr size_t kNapotBits = 4;

constexpr uint8_t kNoS2xlate   = 0;
constexpr uint8_t kOnlyStage1  = 1;
constexpr uint8_t kOnlyStage2  = 2;
constexpr uint8_t kAllStage    = 3;

constexpr uint8_t kModeU = 0;
constexpr uint8_t kModeS = 1;
constexpr uint8_t kModeM = 3;

constexpr uint64_t kPlatformGrain = 12;
constexpr uint64_t kPmpOffBits = 2;
constexpr uint64_t kDebugStart = 0x38020000ULL;
constexpr uint64_t kDebugEnd   = 0x38020fffULL;

inline uint64_t computePmpMask(uint64_t addr46, uint8_t cfg) noexcept {
    uint64_t a0 = (cfg >> 3) & 1ULL;
    uint64_t match_mask_c = ((addr46 << 1) | a0 | (((1ULL << kPlatformGrain) - 1ULL) >> kPmpOffBits)) & maskBits(47);
    uint64_t low = (match_mask_c & ~(match_mask_c + 1ULL)) & maskBits(46);
    return (low << kPmpOffBits) | ((1ULL << kPmpOffBits) - 1ULL);
}

inline uint8_t pteidxToUInt(const std::array<bool, 8>& pteidx) noexcept {
    uint8_t res = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (pteidx[i]) res |= i;
    }
    return res;
}
} // namespace

uint64_t ItlbPtwRespBundle::s1GenPPN(uint64_t vpn) const noexcept {
    uint64_t ep = s1_ppn & maskBits(41); // sectorptePPNLen = 41
    switch (s1_level & 3u) {
        case 3u:
            return (((ep >> 24) << 27) | (vpn & maskBits(27))) & maskBits(kPpnLen);
        case 2u:
            return (((ep >> 15) << 18) | (vpn & maskBits(18))) & maskBits(kPpnLen);
        case 1u:
            return (((ep >> 6) << 9) | (vpn & maskBits(9))) & maskBits(kPpnLen);
        default:
            if (!s1_n) {
                return ((ep << 3) | (s1_ppn_low[vpn & 7u] & 7u)) & maskBits(kPpnLen);
            }
            return (((ep >> 1) << 4) | (vpn & 0xfULL)) & maskBits(kPpnLen);
    }
}

uint64_t ItlbPtwRespBundle::s1GenGVPN(uint64_t vpn) const noexcept {
    bool is_non_leaf = !(s1_perm_r || s1_perm_w || s1_perm_x) && s1_v && !s1_pf && !s1_af;
    if (is_non_leaf) {
        return (((s1_ppn & maskBits(41)) << 3) | (s1_ppn_low[vpn & 7u] & 7u)) & maskBits(44);
    }
    uint64_t ep = s1_ppn & maskBits(41);
    switch (s1_level & 3u) {
        case 3u:
            return (((ep >> 24) << 27) | (vpn & maskBits(27))) & maskBits(44);
        case 2u:
            return (((ep >> 15) << 18) | (vpn & maskBits(18))) & maskBits(44);
        case 1u:
            return (((ep >> 6) << 9) | (vpn & maskBits(9))) & maskBits(44);
        default:
            if (!s1_n) {
                return ((ep << 3) | (s1_ppn_low[vpn & 7u] & 7u)) & maskBits(44);
            }
            return (((ep >> 1) << 4) | (vpn & 0xfULL)) & maskBits(44);
    }
}

uint64_t ItlbPtwRespBundle::s2GenPPNS2(uint64_t gvpn) const noexcept {
    uint64_t ep = s2_ppn & maskBits(kPpnLen);
    switch (s2_level & 3u) {
        case 3u:
            return (((ep >> 27) << 27) | (gvpn & maskBits(27))) & maskBits(kPpnLen);
        case 2u:
            return (((ep >> 18) << 18) | (gvpn & maskBits(18))) & maskBits(kPpnLen);
        case 1u:
            return (((ep >> 9) << 9) | (gvpn & maskBits(9))) & maskBits(kPpnLen);
        default:
            if (!s2_n) {
                return ep;
            }
            return (((ep >> 4) << 4) | (gvpn & 0xfULL)) & maskBits(kPpnLen);
    }
}

uint64_t ItlbPtwRespBundle::getVpn(uint64_t vpn) const noexcept {
    uint8_t lvl = s1_level;
    if (s2xlate == kOnlyStage2) lvl = s2_level;
    else if (s2xlate == kAllStage) lvl = std::min(s1_level, s2_level);

    bool all_n = (s1_n && s2_level != 0u) || (s2_n && s1_level != 0u) || (s1_n && s2_n);
    bool inner_n = s1_n;
    if (s2xlate == kOnlyStage2) inner_n = s2_n;
    else if (s2xlate == kAllStage) inner_n = all_n;

    if (s2xlate == kOnlyStage2) {
        uint64_t st = s2_tag & maskBits(kVpnLen);
        switch (lvl & 3u) {
            case 3u: return ((st & ~maskBits(27)) | (vpn & maskBits(27))) & maskBits(kVpnLen);
            case 2u: return ((st & ~maskBits(18)) | (vpn & maskBits(18))) & maskBits(kVpnLen);
            case 1u: return ((st & ~maskBits(9))  | (vpn & maskBits(9)))  & maskBits(kVpnLen);
            default:
                return inner_n ? (((st & ~0xfULL) | (vpn & 0xfULL)) & maskBits(kVpnLen)) : st;
        }
    } else {
        uint64_t s1tag = ((s1_tag & maskBits(kSectorVpnLen)) << 3) | pteidxToUInt(s1_pteidx);
        switch (lvl & 3u) {
            case 3u: return ((((s1_tag >> 24) << 27) | (vpn & maskBits(27)))) & maskBits(kVpnLen);
            case 2u: return ((((s1_tag >> 15) << 18) | (vpn & maskBits(18)))) & maskBits(kVpnLen);
            case 1u: return ((((s1_tag >> 6)  << 9)  | (vpn & maskBits(9))))  & maskBits(kVpnLen);
            default:
                return inner_n
                    ? (((((s1_tag >> 1) << 4) | (vpn & 0xfULL))) & maskBits(kVpnLen))
                    : (s1tag & maskBits(kVpnLen));
        }
    }
}

bool ItlbPtwRespBundle::hit(uint64_t vpn, uint16_t asid, uint16_t vasid, uint16_t vmid,
                        bool ignore_asid) const noexcept {
    vpn &= maskBits(kVpnLen);
    if (s2xlate == kNoS2xlate) {
        bool asid_hit = ignore_asid || (s1_asid == asid) || s1_perm_g;
        bool tm3 = ((s1_tag >> 24) & maskBits(11)) == ((vpn >> 27) & maskBits(11));
        bool tm2 = ((s1_tag >> 15) & maskBits(9))  == ((vpn >> 18) & maskBits(9));
        bool tm1 = ((s1_tag >> 6)  & maskBits(9))  == ((vpn >> 9)  & maskBits(9));
        bool tm0 = !s1_n
            ? ((s1_tag & maskBits(6)) == ((vpn >> 3) & maskBits(6)))
            : (((s1_tag >> 1) & maskBits(5)) == ((vpn >> 4) & maskBits(5)));
        bool lvl_match = false;
        switch (s1_level & 3u) {
            case 3u: lvl_match = tm3; break;
            case 2u: lvl_match = tm3 && tm2; break;
            case 1u: lvl_match = tm3 && tm2 && tm1; break;
            default: lvl_match = tm3 && tm2 && tm1 && tm0; break;
        }
        bool is_super = (s1_level != 0u) || s1_n;
        bool low_hit = is_super ? true : s1_valididx[vpn & 7u];
        return asid_hit && lvl_match && low_hit;
    }

    if (s2xlate == kOnlyStage2) {
        bool vmid_hit = (s2_vmid == vmid);
        uint64_t st = s2_tag & maskBits(kVpnLen);
        bool tm3 = ((st >> 27) & maskBits(11)) == ((vpn >> 27) & maskBits(11));
        bool tm2 = ((st >> 18) & maskBits(9))  == ((vpn >> 18) & maskBits(9));
        bool tm1 = ((st >> 9)  & maskBits(9))  == ((vpn >> 9)  & maskBits(9));
        bool tm0 = !s2_n
            ? ((st & maskBits(9)) == (vpn & maskBits(9)))
            : (((st >> 4) & maskBits(5)) == ((vpn >> 4) & maskBits(5)));
        bool lvl_match = false;
        switch (s2_level & 3u) {
            case 3u: lvl_match = tm3; break;
            case 2u: lvl_match = tm3 && tm2; break;
            case 1u: lvl_match = tm3 && tm2 && tm1; break;
            default: lvl_match = tm3 && tm2 && tm1 && tm0; break;
        }
        return vmid_hit && lvl_match;
    }

    uint64_t s1vpn = ((s1_tag & maskBits(kSectorVpnLen)) << 3) | (s1_addr_low & 7u);
    uint8_t lvl = (s2xlate == kOnlyStage1) ? s1_level : std::min(s1_level, s2_level);
    bool all_n = (s1_n && s2_level != 0u) || (s2_n && s1_level != 0u) || (s1_n && s2_n);
    bool n = (s2xlate == kOnlyStage1) ? s1_n : all_n;

    bool tm3 = ((vpn >> 27) & maskBits(11)) == ((s1vpn >> 27) & maskBits(11));
    bool tm2 = ((vpn >> 18) & maskBits(9))  == ((s1vpn >> 18) & maskBits(9));
    bool tm1 = ((vpn >> 9)  & maskBits(9))  == ((s1vpn >> 9)  & maskBits(9));
    bool tm0 = !n
        ? ((vpn & maskBits(9)) == (s1vpn & maskBits(9)))
        : (((vpn >> 4) & maskBits(5)) == ((s1vpn >> 4) & maskBits(5)));
    bool lvl_match = false;
    switch (lvl & 3u) {
        case 3u: lvl_match = tm3; break;
        case 2u: lvl_match = tm3 && tm2; break;
        case 1u: lvl_match = tm3 && tm2 && tm1; break;
        default: lvl_match = tm3 && tm2 && tm1 && tm0; break;
    }
    bool vmid_hit = (s1_vmid == vmid);
    bool vasid_hit = ignore_asid || (s1_asid == vasid) || s1_perm_g;
    return lvl_match && vmid_hit && vasid_hit;
}

bool ITLB::SectorEntry::hit(uint64_t vpn, uint16_t req_asid, uint16_t req_vmid,
                            bool ignore_asid, bool has_s2xlate, bool only_s2, bool only_s1) const noexcept {
    vpn &= maskBits(kVpnLen);
    bool asid_hit = (has_s2xlate && only_s2) ? true : (ignore_asid ? true : (asid == req_asid || perm.g));
    bool addr_low_hit = valididx[vpn & 7u];
    bool vmid_hit = has_s2xlate ? (vmid == req_vmid) : true;
    bool is_super = (level != 0u);
    bool pteidx_hit = (has_s2xlate && !is_super && !only_s1 && !n) ? pteidx[vpn & 7u] : true;

    bool tm0 = !n
        ? ((tag & maskBits(6)) == ((vpn >> 3) & maskBits(6)))
        : (((tag >> 1) & maskBits(5)) == ((vpn >> 4) & maskBits(5)));
    bool tm1 = ((tag >> 6)  & maskBits(9))  == ((vpn >> 9)  & maskBits(9));
    bool tm2 = ((tag >> 15) & maskBits(9))  == ((vpn >> 18) & maskBits(9));
    bool tm3 = ((tag >> 24) & maskBits(11)) == ((vpn >> 27) & maskBits(11));

    bool lm0 = tm0 || (level >= 1u);
    bool lm1 = tm1 || (level >= 2u);
    bool lm2 = tm2 || (level >= 3u);
    bool lm3 = tm3;

    return asid_hit && lm0 && lm1 && lm2 && lm3 && addr_low_hit && vmid_hit && pteidx_hit;
}

uint64_t ITLB::SectorEntry::genPPN(uint64_t vpn) const noexcept {
    vpn &= maskBits(kVpnLen);
    uint64_t hi  = (ppn >> 24) & maskBits(9);
    uint64_t m2  = (level >= 3u) ? ((vpn >> 18) & maskBits(9)) : ((ppn >> 15) & maskBits(9));
    uint64_t m1  = (level >= 2u) ? ((vpn >> 9)  & maskBits(9)) : ((ppn >> 6)  & maskBits(9));
    uint64_t low = 0;
    if (level >= 1u) {
        low = vpn & maskBits(9);
    } else if (!n) {
        low = ((ppn & maskBits(6)) << 3) | (ppn_low[vpn & 7u] & 7u);
    } else {
        low = (((ppn >> 1) & maskBits(5)) << (kNapotBits)) | (vpn & 0xfULL);
    }
    return ((hi << 27) | (m2 << 18) | (m1 << 9) | low) & maskBits(kPpnLen);
}

void ITLB::SectorEntry::refillFrom(const ItlbPtwRespBundle& item) noexcept {
    asid = item.s1_asid;
    uint8_t merge_level = item.s1_level;
    if (item.s2xlate == kOnlyStage2) merge_level = item.s2_level;
    else if (item.s2xlate == kAllStage) merge_level = std::min(item.s1_level, item.s2_level);

    bool s1_valid = !item.s1IsFakePte();
    bool s1_excp  = (item.s1_pf || item.s1_af) && s1_valid;
    bool s2_excp  = item.s2_gpf || item.s2_gaf;
    bool s1_leaf  = item.s1IsLeaf();
    uint8_t all_lvl = (s1_excp || (s2_excp && !s1_leaf)) ? item.s1_level
                    : ((s2_excp && !s1_valid) ? 3u : merge_level);
    level = (item.s2xlate != kAllStage) ? merge_level : all_lvl;

    perm.pf = item.s1_pf;
    perm.af = item.s1_af;
    perm.v  = item.s1_v;
    perm.d  = item.s1_perm_d;
    perm.a  = item.s1_perm_a;
    perm.g  = item.s1_perm_g;
    perm.u  = item.s1_perm_u;
    perm.x  = item.s1_perm_x;
    perm.w  = item.s1_perm_w;
    perm.r  = item.s1_perm_r;
    pbmt    = item.s1_pbmt;

    uint64_t s1tag = item.s1_tag & maskBits(kSectorVpnLen);
    uint64_t s2tag = (item.s2_tag >> kSectorWidth) & maskBits(kSectorVpnLen);
    tag = (item.s2xlate == kOnlyStage2) ? s2tag : s1tag;

    uint64_t s1ppn = item.s1_ppn & maskBits(kSectorPpnLen);
    uint64_t s2p   = item.s2_ppn & maskBits(kPpnLen);
    uint64_t s2t   = item.s2_tag & maskBits(kVpnLen);
    uint64_t s2ppn_tmp = s2p;
    switch (item.s2_level & 3u) {
        case 3u: s2ppn_tmp = ((s2p >> 27) << 27) | (s2t & maskBits(27)); break;
        case 2u: s2ppn_tmp = ((s2p >> 18) << 18) | (s2t & maskBits(18)); break;
        case 1u: s2ppn_tmp = ((s2p >> 9)  << 9)  | (s2t & maskBits(9));  break;
        default:
            s2ppn_tmp = !item.s2_n ? s2p : (((s2p >> 4) << 4) | (s2t & 0xfULL));
            break;
    }
    uint64_t s2ppn = (s2ppn_tmp >> kSectorWidth) & maskBits(kSectorPpnLen);

    bool use_s1 = (item.s2xlate == kNoS2xlate || item.s2xlate == kOnlyStage1);
    ppn = use_s1 ? s1ppn : s2ppn;
    for (size_t k = 0; k < 8; ++k) {
        ppn_low[k] = use_s1 ? (item.s1_ppn_low[k] & 7u) : static_cast<uint8_t>(s2ppn_tmp & 7u);
    }

    bool all_n = (item.s1_n && item.s2_level != 0u) ||
                 (item.s2_n && item.s1_level != 0u) ||
                 (item.s1_n && item.s2_n);
    if (item.s2xlate == kOnlyStage2) n = item.s2_n;
    else if (item.s2xlate == kAllStage) n = all_n;
    else n = item.s1_n;

    bool is_super = (level != 0u) || n;
    for (size_t k = 0; k < 8; ++k) {
        if (is_super) {
            valididx[k] = true;
        } else if (item.s2xlate == kOnlyStage2) {
            valididx[k] = ((item.s2_tag & 7u) == k);
        } else {
            valididx[k] = item.s1_valididx[k];
        }
        pteidx[k] = (item.s2xlate == kOnlyStage2) ? ((item.s2_tag & 7u) == k) : item.s1_pteidx[k];
    }

    vmid = (item.s2xlate == kOnlyStage2) ? item.s2_vmid : item.s1_vmid;
    g_pbmt = item.s2_pbmt;
    g_perm.pf = item.s2_gpf;
    g_perm.af = item.s2_gaf;
    g_perm.v  = true;
    g_perm.d  = item.s2_perm_d;
    g_perm.a  = item.s2_perm_a;
    g_perm.g  = item.s2_perm_g;
    g_perm.u  = item.s2_perm_u;
    g_perm.x  = item.s2_perm_x;
    g_perm.w  = item.s2_perm_w;
    g_perm.r  = item.s2_perm_r;
    s2xlate   = item.s2xlate;
}

ITLB::ITLB() {
    reset(true);
}

void ITLB::initDefaultPma() noexcept {
    // Exact 16-entry PMA init table matching SoC.scala PMAConfigs reversed in PMA.scala:pma_init()
    struct RawPma {
        uint64_t base;
        uint64_t range;
        uint8_t a;
        bool c;
        bool atomic;
        bool x;
        bool w;
        bool r;
    };
    static constexpr std::array<RawPma, 16> kInit = {{
        {0x0ULL,            0ULL,               0, false, false, false, false, false},
        {0x0ULL,            0ULL,               0, false, false, false, false, false},
        {0x0ULL,            0ULL,               0, false, false, false, false, false},
        {0x10000000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x20000000ULL,     0ULL,               1, false, false, true,  true,  true},
        {0x30010000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x30050000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x38020000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x38021000ULL,     0ULL,               1, false, false, true,  true,  true},
        {0x38022000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x39000000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x39002000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x3A000000ULL,     0ULL,               1, false, false, false, false, false},
        {0x80000000ULL,     0ULL,               1, false, false, false, true,  true},
        {0x80000000000ULL,  0ULL,               1, true,  true,  true,  true,  true},
        {0x0ULL,            0x1000000000000ULL, 3, false, false, false, false, false},
    }};

    for (size_t i = 0; i < NumPma; ++i) {
        const auto& c = kInit[i];
        uint8_t cfg = static_cast<uint8_t>(
            (c.c ? 0x40u : 0u) |
            (c.atomic ? 0x20u : 0u) |
            ((c.a & 3u) << 3) |
            (c.x ? 0x04u : 0u) |
            (c.w ? 0x02u : 0u) |
            (c.r ? 0x01u : 0u));
        uint64_t addr46 = (c.a < 2u)
            ? ((c.base >> 2) & maskBits(46))
            : (((c.base + (c.range / 2ULL - 1ULL)) >> 2) & maskBits(46));
        pma_reg[i].cfg  = cfg;
        pma_reg[i].addr = addr46;
        pma_reg[i].mask = computePmpMask(addr46, cfg);
    }
    pma_next = pma_reg;

    for (size_t i = 0; i < NumPmp; ++i) {
        pmp_reg[i].cfg  = 0;
        pmp_reg[i].addr = 0;
        pmp_reg[i].mask = computePmpMask(0, 0);
    }
    pmp_next = pmp_reg;
}

void ITLB::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        ptw_ready = false;
        tlb_entries.fill(TLBEntry{});
        initDefaultPma();

        tlb_sfence_delay.reset(SfenceState{});
        tlb_csr_delay.reset(TlbCsrState{});
        filter_flush_delay.reset(false);
        repeater_flush_delay.reset(false);

        fa_v_q.fill(false);
        fa_v_d.fill(false);
        fa_plru_q = 0;
        fa_plru_d = 0;

        fa_resp_valid_q = fa_resp_valid_d = false;
        fa_hit_vec_q = fa_hit_vec_d = 0;
        fa_req_vpn_q = fa_req_vpn_d = 0;
        fa_refill_valid_q = fa_refill_valid_d = false;
        fa_refill_vpn_q = fa_refill_vpn_d = 0;
        fa_refill_way_q = fa_refill_way_d = 0;

        req_out_v_q = req_out_v_d = false;
        virt_out_q = virt_out_d = false;
        use_req_s1_paddr_q = use_req_s1_paddr_d = false;
        prepf_q = prepf_d = false;
        pregpf_q = pregpf_d = false;
        preaf_q = preaf_d = false;
        result_ok_q = result_ok_d = false;
        req_fire_next_q = req_fire_next_d = false;

        need_gpa_q = need_gpa_d = false;
        need_gpa_vpn_q = need_gpa_vpn_d = 0;
        resp_gpa_refill_q = resp_gpa_refill_d = false;
        resp_gpa_gvpn_q = resp_gpa_gvpn_d = 0;
        resp_s1_level_q = resp_s1_level_d = 0;
        resp_s1_is_leaf_q = resp_s1_is_leaf_d = false;
        resp_s1_is_fake_q = resp_s1_is_fake_d = false;

        p_hit_q = p_hit_d = false;
        ptw_already_back_v_q = ptw_already_back_v_d = false;

        flt_v_q.fill(false);
        flt_v_d.fill(false);
        flt_enqPtr_q = flt_enqPtr_d = 0;
        flt_deqPtr_q = flt_deqPtr_d = 0;
        flt_issPtr_q = flt_issPtr_d = 0;
        flt_mayFullDeq_q = flt_mayFullDeq_d = false;
        flt_mayFullIss_q = flt_mayFullIss_d = false;
        flt_counter_q = flt_counter_d = 0;
        flt_inflight_q = flt_inflight_d = 0;
        flt_ptwResp_valid_q = flt_ptwResp_valid_d = false;
        flt_tlb_req_valid_q = flt_tlb_req_valid_d = false;
        flt_oldMatch_q = flt_oldMatch_d = false;
        flt_oldMatch2_q.fill(false);
        flt_oldMatch2_d.fill(false);

        rep_sent_q = rep_sent_d = false;
        rep_req_vpn_q = rep_req_vpn_d = 0;
        rep_req_s2xlate_q = rep_req_s2xlate_d = 0;
        rep_recv_q = rep_recv_d = false;

        cur_itlb_resp = ItlbRespBundle{};
        cur_ptw_req_valid = false;
        cur_ptw_req_vpn = 0;
        cur_ptw_req_s2xlate = 0;
        cur_ptw_resp_ready = true;
    } else {
        ptw_ready = !rep_recv_q;
        cur_ptw_resp_ready = !rep_recv_q;
    }
}

void ITLB::evalComb() {
    ptw_ready = !in_reset && !rep_recv_q;
}

void ITLB::evalCsrAndPmp(const TlbCsrState& /*delayed_tlb_csr*/,
                         bool dist_csr_w_valid, uint16_t dist_csr_w_addr, uint64_t dist_csr_w_data) {
    pmp_next = pmp_reg;
    pma_next = pma_reg;
    if (!dist_csr_w_valid) return;

    auto updateCfg64 = [](std::array<PmpEntry, 16>& arr, size_t base_idx, uint64_t wdata) {
        for (size_t k = 0; k < 8; ++k) {
            size_t idx = base_idx + k;
            if (!arr[idx].locked()) {
                uint8_t raw = static_cast<uint8_t>((wdata >> (k * 8)) & 0xffULL);
                bool r = (raw & 0x01u) != 0;
                bool w = ((raw & 0x02u) != 0) && r;
                uint8_t a_in = static_cast<uint8_t>((raw >> 3) & 0x3u);
                // CoarserGrain = true (PlatformGrain 12 > 2): cfg.a = Cat(a(1), a.orR)
                uint8_t a_out = static_cast<uint8_t>(((a_in & 2u) | ((a_in != 0u) ? 1u : 0u)));
                uint8_t new_cfg = static_cast<uint8_t>((raw & 0xe4u) | (a_out << 3) | (w ? 0x02u : 0u) | (r ? 0x01u : 0u));
                arr[idx].cfg = new_cfg;
                if ((a_out & 2u) != 0u) {
                    arr[idx].mask = computePmpMask(arr[idx].addr, new_cfg);
                }
            }
        }
    };

    auto updateAddr = [](std::array<PmpEntry, 16>& arr, size_t idx, uint64_t wdata) {
        bool locked = arr[idx].locked() || (idx + 1 < 16 && arr[idx + 1].locked() && arr[idx + 1].a() == 1u);
        if (!locked) {
            uint64_t paddr46 = wdata & maskBits(46);
            arr[idx].addr = paddr46;
            arr[idx].mask = computePmpMask(paddr46, arr[idx].cfg);
        }
    };

    // CSRs.pmpcfg0 = 0x3A0, pmpcfg2 = 0x3A2; pmpaddr0..15 = 0x3B0..0x3BF
    if (dist_csr_w_addr == 0x3A0u) updateCfg64(pmp_next, 0, dist_csr_w_data);
    else if (dist_csr_w_addr == 0x3A2u) updateCfg64(pmp_next, 8, dist_csr_w_data);
    else if (dist_csr_w_addr >= 0x3B0u && dist_csr_w_addr < 0x3C0u) {
        updateAddr(pmp_next, dist_csr_w_addr - 0x3B0u, dist_csr_w_data);
    }
    // PmacfgBase = 0x7C0, 0x7C2; PmaaddrBase = 0x7C8..0x7D7
    else if (dist_csr_w_addr == 0x7C0u) updateCfg64(pma_next, 0, dist_csr_w_data);
    else if (dist_csr_w_addr == 0x7C2u) updateCfg64(pma_next, 8, dist_csr_w_data);
    else if (dist_csr_w_addr >= 0x7C8u && dist_csr_w_addr < 0x7D8u) {
        updateAddr(pma_next, dist_csr_w_addr - 0x7C8u, dist_csr_w_data);
    }
}

PmpResp ITLB::checkPmp(uint64_t paddr, uint8_t /*lg_size*/, uint8_t cmd,
                       uint8_t imode, bool debug_mode, bool /*cmode*/) const noexcept {
    paddr &= maskBits(FrontendParams::PAddrBits);

    auto matchEntries = [&](const std::array<PmpEntry, 16>& entries, bool is_pma) -> uint8_t {
        bool pass_through = is_pma ? false : (imode > 1u);
        uint8_t def_cfg = pass_through ? 0x07u : 0x00u; // r, w, x = pass_through

        for (size_t i = 0; i < 16; ++i) {
            const PmpEntry& cur = entries[i];
            uint64_t prev_cmp = (i == 0) ? 0ULL : ((entries[i - 1].addr << kPmpOffBits) & ~maskBits(kPlatformGrain));
            uint64_t cur_cmp  = (cur.addr << kPmpOffBits) & ~maskBits(kPlatformGrain);
            uint8_t a = cur.a();
            bool is_match = false;
            if ((a & 2u) != 0u) {
                is_match = ((paddr & ~cur.mask) == (cur_cmp & ~cur.mask));
            } else if (a == 1u) {
                is_match = (paddr >= prev_cmp) && (paddr < cur_cmp);
            }
            if (!is_pma && paddr >= kDebugStart && paddr <= kDebugEnd && !debug_mode) {
                is_match = false;
            }
            if (is_match) {
                bool ignore = !is_pma && pass_through && !cur.locked();
                uint8_t out_cfg = cur.cfg;
                if (ignore) out_cfg |= 0x07u;
                return out_cfg;
            }
        }
        return def_cfg;
    };

    uint8_t pmp_cfg = matchEntries(pmp_reg, false);
    uint8_t pma_cfg = matchEntries(pma_reg, true);

    bool is_exec = (cmd & 0x3u) == 0x2u;
    bool is_read = (cmd & 0x3u) == 0x0u;
    bool is_write = (cmd & 0x3u) == 0x1u;
    bool is_amo = (cmd == 0x5u);

    PmpResp r{};
    r.ld = (is_read && !is_amo && ((pmp_cfg & 0x01u) == 0u)) || (is_read && ((pma_cfg & 0x01u) == 0u));
    r.st = ((is_write || is_amo) && ((pmp_cfg & 0x02u) == 0u)) ||
           (is_amo ? (((pma_cfg & 0x20u) == 0u) || ((pma_cfg & 0x02u) == 0u))
                   : (is_write && ((pma_cfg & 0x02u) == 0u)));
    r.instr = is_exec && (((pmp_cfg & 0x04u) == 0u) || ((pma_cfg & 0x04u) == 0u));
    r.mmio = (pma_cfg & 0x40u) == 0u;
    r.atomic = (pma_cfg & 0x20u) != 0u;
    return r;
}

void ITLB::evalRespPhase(const TlbCsrState& delayed_tlb_csr,
                         const SfenceState& /*delayed_sfence*/,
                         bool flush_pipe,
                         bool /*ptw_req_ready*/,
                         bool /*ptw_resp_valid*/,
                         const ItlbPtwRespBundle& /*ptw_resp_bits*/) {
    // Use current .q of internal DelayN(2) registers (updated in evalReqPhase)
    const TlbCsrState& csr = tlb_csr_delay.read();

    // PTWRepeaterNB external outputs (purely registered)
    cur_ptw_req_valid   = rep_sent_q;
    cur_ptw_req_vpn     = rep_req_vpn_q;
    cur_ptw_req_s2xlate = rep_req_s2xlate_q;
    cur_ptw_resp_ready  = !rep_recv_q;
    ptw_ready           = !in_reset && cur_ptw_resp_ready;

    // PTWFilter -> TLB response wire (purely registered from flt_ptwResp_valid_q / flt_ptwResp_q)
    bool tlb_ptw_resp_fire = flt_ptwResp_valid_q; // io.ptw.resp.ready in TLB is always true

    // Evaluate TLB S1 translation response
    cur_itlb_resp = ItlbRespBundle{};
    cur_itlb_resp.valid   = req_out_v_q;
    cur_itlb_resp.fullva  = req_out_q.fullva;
    cur_itlb_resp.ptwBack = tlb_ptw_resp_fire;

    bool is_hyper = req_out_v_q && req_out_q.hyperinst;
    uint8_t mode  = is_hyper ? (csr.priv_spvp ? 1u : 0u) : csr.priv_imode;
    uint8_t req_out_s2xlate = kNoS2xlate;
    if (virt_out_q || is_hyper) {
        if (csr.vsatp_mode != 0u && csr.hgatp_mode != 0u) req_out_s2xlate = kAllStage;
        else if (csr.vsatp_mode == 0u) req_out_s2xlate = kOnlyStage2;
        else if (csr.hgatp_mode == 0u) req_out_s2xlate = kOnlyStage1;
    }

    bool sv39 = (csr.satp_mode == 8u);
    bool sv48 = (csr.satp_mode == 9u);
    bool sv39vs = (csr.vsatp_mode == 8u);
    bool sv48vs = (csr.vsatp_mode == 9u);
    bool sv39x4 = (csr.hgatp_mode == 8u);
    bool sv48x4 = (csr.hgatp_mode == 9u);

    bool vm_enable = !(is_hyper || virt_out_q) && (sv39 || sv48) && (mode < kModeM);
    bool s2_enable = (is_hyper || virt_out_q) && (sv39vs || sv48vs || sv39x4 || sv48x4) && (mode < kModeM);
    bool port_translate_enable = (vm_enable || s2_enable) && !use_req_s1_paddr_q;

    // TLBFA read result
    bool e_hit = (fa_hit_vec_q != 0ULL);
    uint64_t e_ppn = 0;
    uint8_t e_pbmt = 0, e_g_pbmt = 0, e_s2xlate = 0;
    PermBundle e_perm{}, e_g_perm{};
    for (size_t w = 0; w < Entries; ++w) {
        if ((fa_hit_vec_q >> w) & 1ULL) {
            const auto& ent = fa_entries_q[w];
            e_ppn    |= ent.genPPN(fa_req_vpn_q);
            e_pbmt   |= ent.pbmt;
            e_g_pbmt |= ent.g_pbmt;
            e_s2xlate |= ent.s2xlate;
            e_perm.pf = e_perm.pf || ent.perm.pf;
            e_perm.af = e_perm.af || ent.perm.af;
            e_perm.v  = e_perm.v  || ent.perm.v;
            e_perm.d  = e_perm.d  || ent.perm.d;
            e_perm.a  = e_perm.a  || ent.perm.a;
            e_perm.g  = e_perm.g  || ent.perm.g;
            e_perm.u  = e_perm.u  || ent.perm.u;
            e_perm.x  = e_perm.x  || ent.perm.x;
            e_perm.w  = e_perm.w  || ent.perm.w;
            e_perm.r  = e_perm.r  || ent.perm.r;

            e_g_perm.pf = e_g_perm.pf || ent.g_perm.pf;
            e_g_perm.af = e_g_perm.af || ent.g_perm.af;
            e_g_perm.v  = e_g_perm.v  || ent.g_perm.v;
            e_g_perm.d  = e_g_perm.d  || ent.g_perm.d;
            e_g_perm.a  = e_g_perm.a  || ent.g_perm.a;
            e_g_perm.g  = e_g_perm.g  || ent.g_perm.g;
            e_g_perm.u  = e_g_perm.u  || ent.g_perm.u;
            e_g_perm.x  = e_g_perm.x  || ent.g_perm.x;
            e_g_perm.w  = e_g_perm.w  || ent.g_perm.w;
            e_g_perm.r  = e_g_perm.r  || ent.g_perm.r;
        }
    }

    bool hit = e_hit || p_hit_q;
    uint64_t ppn       = p_hit_q ? p_ppn_q       : e_ppn;
    uint8_t pbmt       = p_hit_q ? p_pbmt_q      : e_pbmt;
    PermBundle perm    = p_hit_q ? p_perm_q      : e_perm;
    uint64_t gvpn      = p_hit_q ? p_gvpn_q      : resp_gpa_gvpn_q;
    uint8_t s1_lvl     = p_hit_q ? p_s1_level_q  : resp_s1_level_q;
    bool s1_is_leaf    = p_hit_q ? p_s1_is_leaf_q: resp_s1_is_leaf_q;
    bool s1_is_fake    = p_hit_q ? p_s1_is_fake_q: resp_s1_is_fake_q;
    uint8_t g_pbmt     = p_hit_q ? p_g_pbmt_q    : e_g_pbmt;
    PermBundle g_perm  = p_hit_q ? p_g_perm_q    : e_g_perm;
    uint8_t r_s2xlate  = p_hit_q ? p_s2xlate_q   : e_s2xlate;

    // Permission check (isInst = true, ifetch = true)
    bool only_s1 = (r_s2xlate == kOnlyStage1); (void)only_s1;
    bool only_s2 = (r_s2xlate == kOnlyStage2);
    bool all_s2  = (r_s2xlate == kAllStage);
    bool af = (!only_s2 && perm.af) || ((only_s2 || all_s2) && g_perm.af);

    bool mode_check = !((mode == kModeU && !perm.u) || (mode == kModeS && perm.u));
    bool instr_pf = (!(mode_check && perm.x) || perm.pf || !perm.a);
    bool is_fake_pte = !perm.v && !perm.pf && !perm.af && !only_s2;
    bool is_non_leaf = !(perm.r || perm.w || perm.x) && perm.v && !perm.pf && !perm.af;
    bool s1_valid = port_translate_enable && !only_s2;

    bool instr_gpf = (!g_perm.x || g_perm.pf || !g_perm.a);
    bool s2_valid = port_translate_enable && (only_s2 || all_s2);
    bool fault_valid = s1_valid || s2_valid;

    bool has_pf = instr_pf && s1_valid && !af && !is_fake_pte && !is_non_leaf;
    bool out_pf = false, out_gpf = false, out_af = false;
    bool out_nonleaf = false;

    bool pre_excp = prepf_q || pregpf_q || preaf_q;
    if (pre_excp) {
        out_nonleaf = false;
        out_pf  = prepf_q;
        out_gpf = pregpf_q;
        out_af  = preaf_q;
    } else {
        out_nonleaf = is_non_leaf || is_fake_pte;
        out_pf  = has_pf;
        out_gpf = instr_gpf && s2_valid && !af && !has_pf;
        out_af  = af && fault_valid;
    }

    uint64_t req_vpn = (req_out_q.vaddr >> 12) & maskBits(kVpnLen);
    bool need_gpa_vpn_hit = (need_gpa_vpn_q == req_vpn);
    bool is_only_s2 = (req_out_s2xlate == kOnlyStage2);

    bool has_gpf_hit = hit && out_gpf;
    cur_miss_vec = (!hit && port_translate_enable) ||
                   (has_gpf_hit && !p_hit_q && !(resp_gpa_refill_q && need_gpa_vpn_hit) && !is_only_s2 && !req_out_q.isPrefetch);
    bool miss = pre_excp ? false : cur_miss_vec;

    uint64_t vaddr_sext48 = signExt64(req_out_q.vaddr, FrontendParams::VAddrBits) & maskBits(FrontendParams::PAddrBits);
    uint64_t not_trans_paddr = use_req_s1_paddr_q ? (req_out_q.pmp_addr & maskBits(48)) : vaddr_sext48;

    cur_itlb_resp.miss     = miss;
    cur_itlb_resp.fastMiss = !hit && port_translate_enable;
    cur_itlb_resp.paddr    = port_translate_enable
        ? (((ppn & maskBits(kPpnLen)) << 12) | (req_out_q.vaddr & 0xfffULL))
        : not_trans_paddr;

    uint8_t merged_pbmt = pbmt;
    if (r_s2xlate == kOnlyStage2) merged_pbmt = g_pbmt;
    else if (r_s2xlate == kAllStage) merged_pbmt = (pbmt != 0u) ? pbmt : g_pbmt;
    cur_itlb_resp.pbmt = port_translate_enable ? merged_pbmt : 0u;

    uint64_t gpaddr_leaf = ((gvpn << 12) | (req_out_q.vaddr & 0xfffULL)) & maskBits(56);
    uint8_t idx_sel = (sv48 && s1_lvl == 3u) ? 3u : ((s1_lvl == 2u) ? 2u : ((s1_lvl == 1u) ? 1u : 0u));
    uint64_t vpnn_part = (req_vpn >> (idx_sel * kVpnnLen)) & maskBits(kVpnnLen);
    uint64_t gpaddr_ptw = ((gvpn << 12) | (vpnn_part << 3)) & maskBits(56);
    uint64_t gpaddr = (!s1_is_fake)
        ? (s1_is_leaf ? gpaddr_leaf : gpaddr_ptw)
        : ((csr.vsatp_ppn << 12) & maskBits(56));
    cur_itlb_resp.gpaddr = (r_s2xlate == kOnlyStage2)
        ? (req_out_q.vaddr & maskBits(FrontendParams::VAddrBits))
        : gpaddr;

    cur_itlb_resp.isForVSnonLeafPTE = out_nonleaf;
    cur_itlb_resp.pf_instr  = out_pf;
    cur_itlb_resp.gpf_instr = out_gpf;
    cur_itlb_resp.af_instr  = out_af;

    (void)delayed_tlb_csr;
    (void)flush_pipe;
}

void ITLB::evalReqPhase(const ItlbReqBundle& req,
                        const TlbCsrState& delayed_tlb_csr,
                        const SfenceState& delayed_sfence,
                        bool flush_pipe,
                        bool ptw_req_ready,
                        bool ptw_resp_valid,
                        const ItlbPtwRespBundle& ptw_resp_bits) {
    // Advance DelayN(2) inputs for internal TLB, PTWFilter, and PTWRepeaterNB
    const SfenceState& sfence = tlb_sfence_delay.evalComb(delayed_sfence);
    const TlbCsrState& csr    = tlb_csr_delay.evalComb(delayed_tlb_csr);

    bool raw_mmu_flush = delayed_sfence.valid ||
                         delayed_tlb_csr.satp_changed ||
                         delayed_tlb_csr.vsatp_changed ||
                         delayed_tlb_csr.hgatp_changed ||
                         delayed_tlb_csr.priv_virt_changed;
    bool flt_flush = filter_flush_delay.evalComb(raw_mmu_flush);
    bool rep_flush = repeater_flush_delay.evalComb(raw_mmu_flush);

    bool flush_mmu = sfence.valid || csr.satp_changed || csr.vsatp_changed || csr.hgatp_changed || csr.priv_virt_changed;

    // -------------------------------------------------------------------------
    // 1. PTWRepeaterNB (Width = 1, passReady = false)
    // -------------------------------------------------------------------------
    // Input from PTWFilter: flt_ptw_req_valid, flt_ptw_req_vpn, flt_ptw_req_s2xlate
    bool flt_is_empty_iss = (flt_enqPtr_q == flt_issPtr_q) && !flt_mayFullIss_q;
    bool flt_issue_valid = !flt_is_empty_iss && flt_v_q[flt_issPtr_q] && !(flt_inflight_q == FilterSize);
    uint64_t flt_iss_vpn = flt_vpn_q[flt_issPtr_q];
    uint8_t flt_iss_s2xlate = flt_s2xlate_q[flt_issPtr_q];
    bool flt_issue_filtered = flt_ptwResp_valid_q &&
                              (flt_iss_s2xlate == flt_ptwResp_q.s2xlate) &&
                              flt_ptwResp_q.hit(flt_iss_vpn, delayed_tlb_csr.satp_asid,
                                                delayed_tlb_csr.vsatp_asid, delayed_tlb_csr.hgatp_vmid);

    bool flt_to_rep_req_valid = flt_issue_valid && !flt_issue_filtered;
    bool rep_to_flt_req_ready = !rep_sent_q; // passReady = false
    bool flt_to_rep_req_fire  = flt_to_rep_req_valid && rep_to_flt_req_ready;
    bool ext_ptw_req_fire     = rep_sent_q && ptw_req_ready;

    rep_req_vpn_d     = flt_to_rep_req_fire ? flt_iss_vpn     : rep_req_vpn_q;
    rep_req_s2xlate_d = flt_to_rep_req_fire ? flt_iss_s2xlate : rep_req_s2xlate_q;
    // BoolStopWatch(req_in.fire, ptw.req(0).fire || flush): set wins unless flush? In XS BoolStopWatch(start, stop, startHighPriority=false):
    // when (stop) { r := false } .elsewhen (start) { r := true } -> when passReady=false, start (req_in.fire) requires !sent, so start and ptw.req.fire are mutually exclusive; flush clears!
    rep_sent_d = rep_sent_q;
    if (flt_to_rep_req_fire) rep_sent_d = true;
    if (ext_ptw_req_fire || rep_flush) rep_sent_d = false;

    bool ext_ptw_resp_fire    = ptw_resp_valid && !rep_recv_q;
    bool rep_to_flt_resp_fire = rep_recv_q; // PTWFilter io.ptw.resp.ready is always true!

    rep_resp_d = ext_ptw_resp_fire ? ptw_resp_bits : rep_resp_q;
    rep_recv_d = rep_recv_q;
    if (ext_ptw_resp_fire) rep_recv_d = true;
    if (rep_to_flt_resp_fire || rep_flush) rep_recv_d = false;

    // -------------------------------------------------------------------------
    // 2. TLB Non-Blocking Port -> PTWFilter Request Wire
    // -------------------------------------------------------------------------
    bool is_hyper_out = req_out_v_q && req_out_q.hyperinst;
    uint8_t req_out_s2xlate = kNoS2xlate;
    if (virt_out_q || is_hyper_out) {
        if (csr.vsatp_mode != 0u && csr.hgatp_mode != 0u) req_out_s2xlate = kAllStage;
        else if (csr.vsatp_mode == 0u) req_out_s2xlate = kOnlyStage2;
        else if (csr.hgatp_mode == 0u) req_out_s2xlate = kOnlyStage1;
    }

    uint64_t req_out_vpn = (req_out_q.vaddr >> 12) & maskBits(kVpnLen);
    bool tlb_ptw_resp_fire = flt_ptwResp_valid_q;
    const ItlbPtwRespBundle& tlb_ptw_resp_bits = flt_ptwResp_q;

    bool ptw_just_back = tlb_ptw_resp_fire &&
                         (req_out_s2xlate == tlb_ptw_resp_bits.s2xlate) &&
                         tlb_ptw_resp_bits.hit(req_out_vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
    bool ptw_already_back = ptw_already_back_v_q &&
                            (req_out_s2xlate == ptw_resp_bits_reg_q.s2xlate) &&
                            ptw_resp_bits_reg_q.hit(req_out_vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
    bool need_gpa_vpn_hit = (need_gpa_vpn_q == req_out_vpn);

    bool tlb_to_flt_req_valid = false;
    if (req_out_v_q && cur_miss_vec) {
        if (!(ptw_just_back || ptw_already_back) && !(need_gpa_q && !need_gpa_vpn_hit && !resp_gpa_refill_q)) {
            tlb_to_flt_req_valid = true;
        }
    }
    bool tlb_to_flt_getGpa = cur_itlb_resp.gpf_instr && !cur_itlb_resp.fastMiss;

    ptw_already_back_v_d = tlb_ptw_resp_fire;
    ptw_resp_bits_reg_d  = tlb_ptw_resp_fire ? tlb_ptw_resp_bits : ptw_resp_bits_reg_q;

    // -------------------------------------------------------------------------
    // 3. PTWFilter Next-State Logic
    // -------------------------------------------------------------------------
    flt_v_d       = flt_v_q;
    flt_vpn_d     = flt_vpn_q;
    flt_s2xlate_d = flt_s2xlate_q;
    flt_getGpa_d  = flt_getGpa_q;
    flt_enqPtr_d  = flt_enqPtr_q;
    flt_deqPtr_d  = flt_deqPtr_q;
    flt_issPtr_d  = flt_issPtr_q;
    flt_mayFullDeq_d = flt_mayFullDeq_q;
    flt_mayFullIss_d = flt_mayFullIss_q;
    flt_counter_d  = flt_counter_q;
    flt_inflight_d = flt_inflight_q;
    flt_ptwResp_d  = rep_to_flt_resp_fire ? rep_resp_q : flt_ptwResp_q;

    auto fltRespHit = [&](uint64_t v_vpn, uint8_t v_s2, const ItlbPtwRespBundle& r_bits) -> bool {
        return (v_s2 == r_bits.s2xlate) &&
               r_bits.hit(v_vpn, delayed_tlb_csr.satp_asid, delayed_tlb_csr.vsatp_asid, delayed_tlb_csr.hgatp_vmid);
    };

    bool any_old_resp_match = false;
    std::array<bool, FilterSize> old_resp_match_vec{};
    for (size_t i = 0; i < FilterSize; ++i) {
        old_resp_match_vec[i] = flt_v_q[i] && fltRespHit(flt_vpn_q[i], flt_s2xlate_q[i], rep_resp_q);
        if (old_resp_match_vec[i]) any_old_resp_match = true;
    }
    flt_ptwResp_valid_d = rep_to_flt_resp_fire && any_old_resp_match;

    // Check merge/enqueue for buffered flt_tlb_req_*_q (from previous cycle)
    bool ptwResp_newMatch = flt_ptwResp_valid_q && fltRespHit(flt_tlb_req_vpn_q, flt_tlb_req_s2xlate_q, flt_ptwResp_q);
    bool can_merge = ptwResp_newMatch || flt_oldMatch_q;
    bool flt_req_enq_valid = !can_merge && flt_tlb_req_valid_q;
    uint8_t enq_num = flt_req_enq_valid ? 1u : 0u;
    bool can_enqueue = (flt_counter_q + enq_num) <= FilterSize;

    bool tlb_req_flushed = rep_to_flt_resp_fire && fltRespHit(flt_tlb_req_vpn_q, flt_tlb_req_s2xlate_q, rep_resp_q);

    // Early match vectors for incoming tlb_to_flt_req
    bool old_match_early = false;
    for (size_t i = 0; i < FilterSize; ++i) {
        bool m = flt_v_q[i] && (flt_vpn_q[i] == req_out_vpn) && (flt_s2xlate_q[i] == req_out_s2xlate);
        flt_oldMatch2_d[i] = m;
        if (m) old_match_early = true;
    }
    flt_oldMatch_d = old_match_early;

    bool last_req_match_early = flt_tlb_req_valid_q && can_enqueue &&
                                (flt_tlb_req_vpn_q == req_out_vpn) &&
                                (flt_tlb_req_s2xlate_q == req_out_s2xlate);

    flt_tlb_req_valid_d = tlb_to_flt_req_valid &&
                          !(flt_ptwResp_valid_q && fltRespHit(req_out_vpn, req_out_s2xlate, flt_ptwResp_q)) &&
                          !last_req_match_early;
    flt_tlb_req_vpn_d     = tlb_to_flt_req_valid ? req_out_vpn     : flt_tlb_req_vpn_q;
    flt_tlb_req_s2xlate_d = tlb_to_flt_req_valid ? req_out_s2xlate : flt_tlb_req_s2xlate_q;
    flt_tlb_req_getGpa_d  = tlb_to_flt_req_valid ? tlb_to_flt_getGpa : flt_tlb_req_getGpa_q;

    if (flt_req_enq_valid && can_enqueue) {
        flt_v_d[flt_enqPtr_q]       = !tlb_req_flushed;
        flt_vpn_d[flt_enqPtr_q]     = flt_tlb_req_vpn_q;
        flt_s2xlate_d[flt_enqPtr_q] = flt_tlb_req_s2xlate_q;
        flt_getGpa_d[flt_enqPtr_q]  = flt_tlb_req_getGpa_q;
    }

    bool is_empty_deq = (flt_enqPtr_q == flt_deqPtr_q) && !flt_mayFullDeq_q;
    bool issue_fire_fake = flt_issue_valid && rep_to_flt_req_ready;
    bool do_enq = can_enqueue && flt_req_enq_valid;
    bool do_deq = !flt_v_q[flt_deqPtr_q] && !is_empty_deq;
    bool do_iss = issue_fire_fake || (!flt_v_q[flt_issPtr_q] && !flt_is_empty_iss);

    if (do_enq) flt_enqPtr_d = static_cast<uint8_t>((flt_enqPtr_q + 1u) & 7u);
    if (do_deq) flt_deqPtr_d = static_cast<uint8_t>((flt_deqPtr_q + 1u) & 7u);
    if (do_iss) flt_issPtr_d = static_cast<uint8_t>((flt_issPtr_q + 1u) & 7u);
    if (issue_fire_fake && flt_issue_filtered) {
        flt_v_d[flt_issPtr_q] = false;
    }
    if (do_enq != do_deq) flt_mayFullDeq_d = do_enq;
    if (do_enq != do_iss) flt_mayFullIss_d = do_enq;

    if (rep_to_flt_resp_fire) {
        for (size_t i = 0; i < FilterSize; ++i) {
            if (old_resp_match_vec[i]) flt_v_d[i] = false;
        }
    }

    if (flt_to_rep_req_fire != rep_to_flt_resp_fire) {
        flt_inflight_d = flt_to_rep_req_fire
            ? static_cast<uint8_t>(flt_inflight_q + 1u)
            : static_cast<uint8_t>(flt_inflight_q - 1u);
    }

    flt_counter_d = static_cast<uint8_t>(flt_counter_q - (do_deq ? 1u : 0u) + (do_enq ? 1u : 0u));

    if (flt_flush) {
        flt_v_d.fill(false);
        flt_deqPtr_d = 0;
        flt_enqPtr_d = 0;
        flt_issPtr_d = 0;
        flt_ptwResp_valid_d = false;
        flt_mayFullDeq_d = false;
        flt_mayFullIss_d = false;
        flt_counter_d = 0;
        flt_inflight_d = 0;
    }

    // -------------------------------------------------------------------------
    // 4. TLB & TLBFA S0 Request + Refill + SFENCE Next-State Logic
    // -------------------------------------------------------------------------
    uint8_t req_in_s2xlate = kNoS2xlate;
    if (csr.priv_virt || req.hyperinst) {
        if (csr.vsatp_mode != 0u && csr.hgatp_mode != 0u) req_in_s2xlate = kAllStage;
        else if (csr.vsatp_mode == 0u) req_in_s2xlate = kOnlyStage2;
        else if (csr.hgatp_mode == 0u) req_in_s2xlate = kOnlyStage1;
    }

    uint64_t req_in_vpn = (req.vaddr >> 12) & maskBits(kVpnLen);

    // Check ptw_resp_bypass against incoming S0 request
    bool s2_hit_fast = (req_in_s2xlate == tlb_ptw_resp_bits.s2xlate);
    bool resp_hit_fast = tlb_ptw_resp_bits.hit(req_in_vpn, csr.satp_asid, csr.vsatp_asid, csr.hgatp_vmid);
    bool p_hit_fast = resp_hit_fast && tlb_ptw_resp_fire && s2_hit_fast;

    p_hit_d = p_hit_fast;
    p_ppn_d = p_ppn_q;
    p_pbmt_d = p_pbmt_q;
    p_perm_d = p_perm_q;
    p_gvpn_d = p_gvpn_q;
    p_g_pbmt_d = p_g_pbmt_q;
    p_g_perm_d = p_g_perm_q;
    p_s2xlate_d = p_s2xlate_q;
    p_s1_level_d = p_s1_level_q;
    p_s1_is_leaf_d = p_s1_is_leaf_q;
    p_s1_is_fake_d = p_s1_is_fake_q;
    if (tlb_ptw_resp_fire) {
        uint64_t ppn_s1 = tlb_ptw_resp_bits.s1GenPPN(req_in_vpn);
        uint64_t gvpn   = (req_in_s2xlate == kOnlyStage2) ? req_in_vpn : ppn_s1;
        uint64_t ppn_s2 = tlb_ptw_resp_bits.s2GenPPNS2(gvpn);
        p_ppn_d  = (req_in_s2xlate == kOnlyStage2 || req_in_s2xlate == kAllStage) ? ppn_s2 : ppn_s1;
        p_pbmt_d = tlb_ptw_resp_bits.s1_pbmt;
        p_perm_d.pf = tlb_ptw_resp_bits.s1_pf;
        p_perm_d.af = tlb_ptw_resp_bits.s1_af;
        p_perm_d.v  = tlb_ptw_resp_bits.s1_v;
        p_perm_d.d  = tlb_ptw_resp_bits.s1_perm_d;
        p_perm_d.a  = tlb_ptw_resp_bits.s1_perm_a;
        p_perm_d.g  = tlb_ptw_resp_bits.s1_perm_g;
        p_perm_d.u  = tlb_ptw_resp_bits.s1_perm_u;
        p_perm_d.x  = tlb_ptw_resp_bits.s1_perm_x;
        p_perm_d.w  = tlb_ptw_resp_bits.s1_perm_w;
        p_perm_d.r  = tlb_ptw_resp_bits.s1_perm_r;
        p_gvpn_d    = (req_in_s2xlate == kOnlyStage2) ? tlb_ptw_resp_bits.s2_tag : tlb_ptw_resp_bits.s1GenGVPN(req_in_vpn);
        p_g_pbmt_d  = tlb_ptw_resp_bits.s2_pbmt;
        p_g_perm_d.pf = tlb_ptw_resp_bits.s2_gpf;
        p_g_perm_d.af = tlb_ptw_resp_bits.s2_gaf;
        p_g_perm_d.v  = true;
        p_g_perm_d.d  = tlb_ptw_resp_bits.s2_perm_d;
        p_g_perm_d.a  = tlb_ptw_resp_bits.s2_perm_a;
        p_g_perm_d.g  = tlb_ptw_resp_bits.s2_perm_g;
        p_g_perm_d.u  = tlb_ptw_resp_bits.s2_perm_u;
        p_g_perm_d.x  = tlb_ptw_resp_bits.s2_perm_x;
        p_g_perm_d.w  = tlb_ptw_resp_bits.s2_perm_w;
        p_g_perm_d.r  = tlb_ptw_resp_bits.s2_perm_r;
        p_s2xlate_d   = tlb_ptw_resp_bits.s2xlate;
        p_s1_level_d  = tlb_ptw_resp_bits.s1_level;
        p_s1_is_leaf_d = tlb_ptw_resp_bits.s1IsLeaf();
        p_s1_is_fake_d = tlb_ptw_resp_bits.s1IsFakePte();
    }

    // GPA tracking state
    need_gpa_d        = need_gpa_q;
    need_gpa_vpn_d    = need_gpa_vpn_q;
    resp_gpa_refill_d = resp_gpa_refill_q;
    resp_gpa_gvpn_d   = resp_gpa_gvpn_q;
    resp_s1_level_d   = resp_s1_level_q;
    resp_s1_is_leaf_d = resp_s1_is_leaf_q;
    resp_s1_is_fake_d = resp_s1_is_fake_q;
    bool maybe_need_gpa_no_refill = false;

    if (flush_pipe) {
        need_gpa_d = false;
        resp_gpa_refill_d = false;
        need_gpa_vpn_d = 0;
    } else if (req_out_v_q && !p_hit_q && !(resp_gpa_refill_q && need_gpa_vpn_hit) &&
               (req_out_s2xlate != kOnlyStage2) && cur_itlb_resp.gpf_instr && !need_gpa_q && !req_out_q.isPrefetch) {
        maybe_need_gpa_no_refill = true;
        if (p_hit_fast) {
            need_gpa_d = false;
            resp_gpa_refill_d = false;
            need_gpa_vpn_d = 0;
        } else {
            need_gpa_d = true;
            need_gpa_vpn_d = req_out_vpn;
            resp_gpa_refill_d = false;
        }
    } else if (tlb_ptw_resp_fire && need_gpa_q && (need_gpa_vpn_q == tlb_ptw_resp_bits.getVpn(need_gpa_vpn_q))) {
        resp_gpa_gvpn_d = (tlb_ptw_resp_bits.s2xlate == kOnlyStage2)
            ? tlb_ptw_resp_bits.s2_tag
            : tlb_ptw_resp_bits.s1GenGVPN(need_gpa_vpn_q);
        resp_s1_level_d   = tlb_ptw_resp_bits.s1_level;
        resp_s1_is_leaf_d = tlb_ptw_resp_bits.s1IsLeaf();
        resp_s1_is_fake_d = tlb_ptw_resp_bits.s1IsFakePte();
        resp_gpa_refill_d = true;
    }
    if (req_out_v_q && cur_itlb_resp.gpf_instr && resp_gpa_refill_q && need_gpa_vpn_hit) {
        need_gpa_d = false;
    }

    bool do_refill = tlb_ptw_resp_fire && !tlb_ptw_resp_bits.getGpa && !need_gpa_q && !maybe_need_gpa_no_refill && !flush_mmu;
    uint32_t refill_way = PseudoLRU::getReplaceWay(fa_plru_q, Entries);

    // TLBFA S0 lookup (suppressing way currently being refilled!)
    uint64_t s0_hit_vec = 0;
    bool has_s2_in  = (req_in_s2xlate != kNoS2xlate);
    bool only_s2_in = (req_in_s2xlate == kOnlyStage2);
    bool only_s1_in = (req_in_s2xlate == kOnlyStage1);
    uint16_t req_asid = has_s2_in ? csr.vsatp_asid : csr.satp_asid;
    for (size_t w = 0; w < Entries; ++w) {
        bool refilling_this = do_refill && (w == refill_way);
        if (fa_v_q[w] && !refilling_this && (fa_entries_q[w].s2xlate == req_in_s2xlate)) {
            if (fa_entries_q[w].hit(req_in_vpn, req_asid, csr.hgatp_vmid, false, has_s2_in, only_s2_in, only_s1_in)) {
                s0_hit_vec |= (1ULL << w);
            }
        }
    }

    fa_resp_valid_d = req.valid;
    fa_hit_vec_d    = req.valid ? s0_hit_vec : fa_hit_vec_q;
    fa_req_vpn_d    = req_in_vpn;

    // PseudoLRU update on S1 hit or 1-cycle-delayed refill
    fa_plru_d = fa_plru_q;
    bool touch_valid = false;
    uint32_t touch_way = 0;
    if (fa_refill_valid_q) {
        touch_valid = true;
        touch_way = fa_refill_way_q;
    } else if (fa_resp_valid_q && (fa_hit_vec_q != 0ULL)) {
        touch_valid = true;
        for (uint32_t w = 0; w < Entries; ++w) {
            if ((fa_hit_vec_q >> w) & 1ULL) touch_way |= w;
        }
    }
    if (touch_valid) {
        fa_plru_d = PseudoLRU::getNextState(fa_plru_q, touch_way, Entries);
    }

    fa_refill_valid_d = do_refill;
    fa_refill_vpn_d   = do_refill ? tlb_ptw_resp_bits.s1_tag : fa_refill_vpn_q;
    fa_refill_way_d   = do_refill ? static_cast<uint8_t>(refill_way) : fa_refill_way_q;

    // TLBFA write & SFENCE invalidation
    fa_v_d       = fa_v_q;
    fa_entries_d = fa_entries_q;
    if (do_refill) {
        fa_v_d[refill_way] = true;
        fa_entries_d[refill_way].refillFrom(tlb_ptw_resp_bits);
    }

    if (sfence.valid && !sfence.hg && !sfence.hv) {
        uint64_t sf_vpn = (sfence.addr >> 12) & maskBits(kVpnLen);
        bool flush_all_vaddr = sfence.rs1 || csr.priv_virt || (csr.mbmc_BME && !csr.mbmc_CMODE);
        for (size_t w = 0; w < Entries; ++w) {
            const auto& ent = fa_entries_q[w];
            if (flush_all_vaddr) {
                if (sfence.rs2) {
                    if (ent.s2xlate == kNoS2xlate || csr.priv_virt) fa_v_d[w] = false;
                } else {
                    if (csr.priv_virt) {
                        if (ent.s2xlate != kNoS2xlate && !ent.perm.g && ent.asid == sfence.id && ent.vmid == csr.hgatp_vmid) {
                            fa_v_d[w] = false;
                        }
                    } else {
                        if (ent.s2xlate == kNoS2xlate && !ent.perm.g && ent.asid == sfence.id) {
                            fa_v_d[w] = false;
                        }
                    }
                }
            } else {
                if (sfence.rs2) {
                    if (ent.hit(sf_vpn, sfence.id, csr.hgatp_vmid, true, csr.priv_virt, false, false) &&
                        ((csr.priv_virt && ent.s2xlate != kNoS2xlate) || (!csr.priv_virt && ent.s2xlate == kNoS2xlate))) {
                        fa_v_d[w] = false;
                    }
                } else {
                    if (!ent.perm.g &&
                        ent.hit(sf_vpn, sfence.id, csr.hgatp_vmid, false, csr.priv_virt, false, false) &&
                        ((csr.priv_virt && ent.s2xlate != kNoS2xlate) || (!csr.priv_virt && ent.s2xlate == kNoS2xlate))) {
                        fa_v_d[w] = false;
                    }
                }
            }
        }
    }
    if (sfence.valid && sfence.hv) {
        for (size_t w = 0; w < Entries; ++w) {
            if (fa_entries_q[w].s2xlate != kNoS2xlate) fa_v_d[w] = false;
        }
    }
    if (sfence.valid && sfence.hg) {
        for (size_t w = 0; w < Entries; ++w) {
            if (fa_entries_q[w].s2xlate != kNoS2xlate && (sfence.rs2 || fa_entries_q[w].vmid == sfence.id)) {
                fa_v_d[w] = false;
            }
        }
    }

    // S0 pre-fault check (ifetch = true -> pmm = 0, EffectiveVa = req.fullva)
    uint64_t eff_va = req.fullva;
    uint8_t premode = req.hyperinst ? (csr.priv_spvp ? 1u : 0u) : csr.priv_imode;
    bool sv39 = (csr.satp_mode == 8u);
    bool sv48 = (csr.satp_mode == 9u);
    bool sv39vs = (csr.vsatp_mode == 8u);
    bool sv48vs = (csr.vsatp_mode == 9u);
    bool sv39x4 = (csr.hgatp_mode == 8u);
    bool sv48x4 = (csr.hgatp_mode == 9u);
    bool prevm = !(csr.priv_virt || req.hyperinst) && (sv39 || sv48) && (premode < kModeM);
    bool pres2 = (csr.priv_virt || req.hyperinst) && (sv39vs || sv48vs || sv39x4 || sv48x4) && (premode < kModeM);

    bool pf48 = signExt64(eff_va, 48) != eff_va;
    bool pf39 = signExt64(eff_va, 39) != eff_va;
    bool gpf48 = ((eff_va >> 50) != 0ULL) && (((eff_va >> 49) & 1ULL) == 0ULL);
    bool gpf39 = (eff_va >> 41) != 0ULL;
    bool af_pre = (eff_va >> FrontendParams::PAddrBits) != 0ULL;

    prepf_d  = false;
    pregpf_d = false;
    preaf_d  = false;
    if (req.valid && req.checkfullva) {
        if (prevm || pres2) {
            if (req_in_s2xlate == kOnlyStage2) {
                if (sv48x4) pregpf_d = gpf48;
                else if (sv39x4) pregpf_d = gpf39;
            } else if (req_in_s2xlate == kOnlyStage1 || req_in_s2xlate == kAllStage) {
                if (sv48vs) prepf_d = pf48;
                else if (sv39vs) prepf_d = pf39;
            } else {
                if (sv48) prepf_d = pf48;
                else if (sv39) prepf_d = pf39;
            }
        } else {
            preaf_d = af_pre;
        }
    }

    // ValidHold(req_in.fire && !kill, resp.fire, flush_pipe)
    // In XS ValidHold(infire, outfire, flush):
    // when (flush) { valid := false } .elsewhen (infire) { valid := true } .elsewhen (outfire) { valid := false }
    // Wait: let us verify ValidHold priority: in ICachePrefetchPipe, io.itlb.resp.ready := true.B, so outfire = req_out_v_q!
    // When req.valid=1 and flush_pipe=0: req_out_v_d = true; when flush_pipe=1: req_out_v_d = false; else req_out_v_d = false!
    if (flush_pipe) {
        req_out_v_d = false;
    } else if (req.valid) {
        req_out_v_d = true;
    } else {
        req_out_v_d = false;
    }

    req_out_d = req.valid ? req : req_out_q;
    if (req.valid) req_out_d.fullva = eff_va;
    virt_out_d = req.valid ? csr.priv_virt : virt_out_q;
    use_req_s1_paddr_d = req.no_translate;
    result_ok_d = req.valid;
    req_fire_next_d = req.valid;
}

void ITLB::posedge() {
    if (in_reset) return;

    pmp_reg = pmp_next;
    pma_reg = pma_next;

    tlb_sfence_delay.posedge();
    tlb_csr_delay.posedge();
    filter_flush_delay.posedge();
    repeater_flush_delay.posedge();

    fa_v_q       = fa_v_d;
    fa_entries_q = fa_entries_d;
    fa_plru_q    = fa_plru_d;

    fa_resp_valid_q   = fa_resp_valid_d;
    fa_hit_vec_q      = fa_hit_vec_d;
    fa_req_vpn_q      = fa_req_vpn_d;
    fa_refill_valid_q = fa_refill_valid_d;
    fa_refill_vpn_q   = fa_refill_vpn_d;
    fa_refill_way_q   = fa_refill_way_d;

    req_out_v_q        = req_out_v_d;
    req_out_q          = req_out_d;
    virt_out_q         = virt_out_d;
    use_req_s1_paddr_q = use_req_s1_paddr_d;
    prepf_q            = prepf_d;
    pregpf_q           = pregpf_d;
    preaf_q            = preaf_d;
    result_ok_q        = result_ok_d;
    req_fire_next_q    = req_fire_next_d;

    need_gpa_q        = need_gpa_d;
    need_gpa_vpn_q    = need_gpa_vpn_d;
    resp_gpa_refill_q = resp_gpa_refill_d;
    resp_gpa_gvpn_q   = resp_gpa_gvpn_d;
    resp_s1_level_q   = resp_s1_level_d;
    resp_s1_is_leaf_q = resp_s1_is_leaf_d;
    resp_s1_is_fake_q = resp_s1_is_fake_d;

    p_hit_q        = p_hit_d;
    p_ppn_q        = p_ppn_d;
    p_pbmt_q       = p_pbmt_d;
    p_perm_q       = p_perm_d;
    p_gvpn_q       = p_gvpn_d;
    p_g_pbmt_q     = p_g_pbmt_d;
    p_g_perm_q     = p_g_perm_d;
    p_s2xlate_q    = p_s2xlate_d;
    p_s1_level_q   = p_s1_level_d;
    p_s1_is_leaf_q = p_s1_is_leaf_d;
    p_s1_is_fake_q = p_s1_is_fake_d;

    ptw_already_back_v_q = ptw_already_back_v_d;
    ptw_resp_bits_reg_q  = ptw_resp_bits_reg_d;

    flt_v_q            = flt_v_d;
    flt_vpn_q          = flt_vpn_d;
    flt_s2xlate_q      = flt_s2xlate_d;
    flt_getGpa_q       = flt_getGpa_d;
    flt_enqPtr_q       = flt_enqPtr_d;
    flt_deqPtr_q       = flt_deqPtr_d;
    flt_issPtr_q       = flt_issPtr_d;
    flt_mayFullDeq_q   = flt_mayFullDeq_d;
    flt_mayFullIss_q   = flt_mayFullIss_d;
    flt_counter_q      = flt_counter_d;
    flt_inflight_q     = flt_inflight_d;
    flt_ptwResp_q      = flt_ptwResp_d;
    flt_ptwResp_valid_q = flt_ptwResp_valid_d;
    flt_tlb_req_valid_q = flt_tlb_req_valid_d;
    flt_tlb_req_vpn_q   = flt_tlb_req_vpn_d;
    flt_tlb_req_s2xlate_q = flt_tlb_req_s2xlate_d;
    flt_tlb_req_getGpa_q  = flt_tlb_req_getGpa_d;
    flt_oldMatch_q     = flt_oldMatch_d;
    flt_oldMatch2_q    = flt_oldMatch2_d;

    rep_sent_q        = rep_sent_d;
    rep_req_vpn_q     = rep_req_vpn_d;
    rep_req_s2xlate_q = rep_req_s2xlate_d;
    rep_recv_q        = rep_recv_d;
    rep_resp_q        = rep_resp_d;

    ptw_ready = !rep_recv_q;
}

bool ITLB::translate(uint64_t vaddr, uint64_t& paddr, uint8_t asid) {
    if (in_reset) return false;
    uint64_t vpn = vaddr >> 12;
    uint64_t offset = vaddr & 0xfffULL;
    for (const auto& entry : tlb_entries) {
        if (entry.valid && entry.vpn == vpn && entry.asid == asid) {
            paddr = (entry.ppn << 12) | offset;
            return true;
        }
    }
    paddr = vaddr;
    return true;
}

void ITLB::insert(uint64_t vpn, uint64_t ppn, uint8_t asid, uint8_t perm) {
    for (auto& entry : tlb_entries) {
        if (!entry.valid) {
            entry = {vpn, ppn, asid, perm, true};
            return;
        }
    }
    tlb_entries[0] = {vpn, ppn, asid, perm, true};
}

void ITLB::flush() {
    for (auto& entry : tlb_entries) {
        entry.valid = false;
    }
    fa_v_q.fill(false);
    fa_v_d.fill(false);
}

} // namespace gem5::kmhv3
