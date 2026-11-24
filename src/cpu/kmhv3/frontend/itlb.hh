#ifndef __CPU_KMHV3_FRONTEND_ITLB_HH__
#define __CPU_KMHV3_FRONTEND_ITLB_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct TlbCsrState {
    uint8_t satp_mode = 0;
    uint16_t satp_asid = 0;
    uint64_t satp_ppn = 0;
    bool satp_changed = false;

    uint8_t vsatp_mode = 0;
    uint16_t vsatp_asid = 0;
    uint64_t vsatp_ppn = 0;
    bool vsatp_changed = false;

    uint8_t hgatp_mode = 0;
    uint16_t hgatp_vmid = 0;
    uint64_t hgatp_ppn = 0;
    bool hgatp_changed = false;

    bool mbmc_BME = false;
    bool mbmc_CMODE = false;
    bool mbmc_BCLEAR = false;
    uint64_t mbmc_BMA = 0;

    bool priv_mxr = false;
    bool priv_sum = false;
    bool priv_vmxr = false;
    bool priv_vsum = false;
    bool priv_virt = false;
    bool priv_virt_changed = false;
    bool priv_spvp = false;
    uint8_t priv_imode = 3;
    uint8_t priv_dmode = 3;
    bool priv_debug = false;

    bool mPBMTE = false;
    bool hPBMTE = false;
    uint8_t pmm_mseccfg = 0;
    uint8_t pmm_menvcfg = 0;
    uint8_t pmm_henvcfg = 0;
    uint8_t pmm_hstatus = 0;
    uint8_t pmm_senvcfg = 0;
};

struct SfenceState {
    bool valid = false;
    bool rs1 = false;
    bool rs2 = false;
    uint64_t addr = 0;
    uint16_t id = 0;
    bool flushPipe = false;
    bool hv = false;
    bool hg = false;
};

struct ItlbPtwRespBundle {
    uint8_t s2xlate = 0;

    // Stage 1 sector response
    uint64_t s1_tag = 0; // 35-bit sectorvpnLen (38 - 3)
    uint16_t s1_asid = 0;
    uint16_t s1_vmid = 0;
    bool s1_n = false;
    uint8_t s1_pbmt = 0;
    bool s1_perm_d = false;
    bool s1_perm_a = false;
    bool s1_perm_g = false;
    bool s1_perm_u = false;
    bool s1_perm_x = false;
    bool s1_perm_w = false;
    bool s1_perm_r = false;
    uint8_t s1_level = 0;
    bool s1_v = false;
    uint64_t s1_ppn = 0; // 41-bit sectorptePPNLen (44 - 3)
    uint8_t s1_addr_low = 0;
    std::array<uint8_t, 8> s1_ppn_low{};
    std::array<bool, 8> s1_valididx{};
    std::array<bool, 8> s1_pteidx{};
    bool s1_pf = false;
    bool s1_af = false;

    // Stage 2 HPTW response
    uint64_t s2_tag = 0; // 38-bit gvpnLen
    uint16_t s2_vmid = 0;
    bool s2_n = false;
    uint8_t s2_pbmt = 0;
    bool s2_perm_d = false;
    bool s2_perm_a = false;
    bool s2_perm_g = false;
    bool s2_perm_u = false;
    bool s2_perm_x = false;
    bool s2_perm_w = false;
    bool s2_perm_r = false;
    uint8_t s2_level = 0;
    uint64_t s2_ppn = 0; // 36-bit ppnLen
    bool s2_gpf = false;
    bool s2_gaf = false;

    bool getGpa = false;

    [[nodiscard]] bool s1IsLeaf() const noexcept {
        return (s1_perm_r || s1_perm_w || s1_perm_x) && s1_v;
    }
    [[nodiscard]] bool s1IsFakePte() const noexcept {
        return !s1_pf && !s1_v && !s1_af;
    }
    [[nodiscard]] uint64_t s1GenPPN(uint64_t vpn) const noexcept;
    [[nodiscard]] uint64_t s1GenGVPN(uint64_t vpn) const noexcept;
    [[nodiscard]] uint64_t s2GenPPNS2(uint64_t gvpn) const noexcept;
    [[nodiscard]] uint64_t getVpn(uint64_t vpn) const noexcept;
    [[nodiscard]] bool hit(uint64_t vpn, uint16_t asid, uint16_t vasid, uint16_t vmid,
                           bool ignore_asid = false) const noexcept;
};

struct ItlbReqBundle {
    bool valid = false;
    uint64_t vaddr = 0;   // 50-bit
    uint64_t fullva = 0;  // 64-bit
    bool checkfullva = true;
    bool hyperinst = false;
    bool hlvx = false;
    bool isPrefetch = false;
    bool no_translate = false;
    uint64_t pmp_addr = 0;
    uint8_t cmd = 2; // TlbCmd.exec = 2
    uint8_t size = 3;
};

struct ItlbRespBundle {
    bool valid = false;
    uint64_t paddr = 0;
    uint64_t gpaddr = 0;
    uint64_t fullva = 0;
    uint8_t pbmt = 0;
    bool miss = false;
    bool fastMiss = false;
    bool isForVSnonLeafPTE = false;
    bool pf_instr = false;
    bool gpf_instr = false;
    bool af_instr = false;
    bool ptwBack = false;
};

struct PmpEntry {
    uint8_t cfg = 0; // bit7:L, bit6:C, bit5:Atomic, bit4..3:A, bit2:X, bit1:W, bit0:R
    uint64_t addr = 0; // (PAddrBits - 2) = 46 bits
    uint64_t mask = 0; // 48 bits

    [[nodiscard]] bool locked() const noexcept { return (cfg & 0x80u) != 0; }
    [[nodiscard]] bool c() const noexcept { return (cfg & 0x40u) != 0; }
    [[nodiscard]] bool atomic() const noexcept { return (cfg & 0x20u) != 0; }
    [[nodiscard]] uint8_t a() const noexcept { return static_cast<uint8_t>((cfg >> 3) & 0x3u); }
    [[nodiscard]] bool x() const noexcept { return (cfg & 0x04u) != 0; }
    [[nodiscard]] bool w() const noexcept { return (cfg & 0x02u) != 0; }
    [[nodiscard]] bool r() const noexcept { return (cfg & 0x01u) != 0; }
};

struct PmpResp {
    bool ld = false;
    bool st = false;
    bool instr = false;
    bool mmio = false;
    bool atomic = false;

    [[nodiscard]] ExceptionType toException() const noexcept {
        return instr ? ExceptionType{ExceptionType::Af} : ExceptionType{ExceptionType::None};
    }
};

/**
 * ITLB + PMP + PTWFilter + PTWRepeaterNB (1:1 RTL-accurate for KMHv3 Frontend)
 */
class ITLB {
public:
    static constexpr size_t Entries = 48;
    static constexpr size_t NumPmp = 16;
    static constexpr size_t NumPma = 16;
    static constexpr size_t FilterSize = 8;

    // Legacy entry struct preserved for standalone tests
    struct TLBEntry {
        uint64_t vpn = 0;
        uint64_t ppn = 0;
        uint8_t asid = 0;
        uint8_t perm = 0;
        bool valid = false;
    };

    struct PermBundle {
        bool pf = false;
        bool af = false;
        bool v = false;
        bool d = false;
        bool a = false;
        bool g = false;
        bool u = false;
        bool x = false;
        bool w = false;
        bool r = false;
    };

    struct SectorEntry {
        uint64_t tag = 0;       // 35-bit sectorvpnLen
        uint16_t asid = 0;
        uint8_t level = 0;
        uint64_t ppn = 0;       // 33-bit sectorppnLen
        bool n = false;
        uint8_t pbmt = 0;
        uint8_t g_pbmt = 0;
        PermBundle perm{};
        std::array<bool, 8> valididx{};
        std::array<bool, 8> pteidx{};
        std::array<uint8_t, 8> ppn_low{};
        PermBundle g_perm{};
        uint16_t vmid = 0;
        uint8_t s2xlate = 0;

        [[nodiscard]] bool hit(uint64_t vpn, uint16_t req_asid, uint16_t req_vmid,
                               bool ignore_asid, bool has_s2xlate, bool only_s2, bool only_s1) const noexcept;
        [[nodiscard]] uint64_t genPPN(uint64_t vpn) const noexcept;
        void refillFrom(const ItlbPtwRespBundle& item) noexcept;
    };

private:
    bool in_reset = true;
    bool ptw_ready = true;

    // Legacy array for standalone unit test
    std::array<TLBEntry, Entries> tlb_entries{};

    // PMP & PMA registers
    std::array<PmpEntry, NumPmp> pmp_reg{};
    std::array<PmpEntry, NumPmp> pmp_next{};
    std::array<PmpEntry, NumPma> pma_reg{};
    std::array<PmpEntry, NumPma> pma_next{};

    // Internal DelayN(2) inside TLB, PTWFilter, PTWRepeaterNB
    DelayN<SfenceState, 2> tlb_sfence_delay{};
    DelayN<TlbCsrState, 2> tlb_csr_delay{};
    DelayN<bool, 2> filter_flush_delay{false};
    DelayN<bool, 2> repeater_flush_delay{false};

    // 48-way FA Sector TLB storage + 48-way PseudoLRU state (47 bits)
    std::array<bool, Entries> fa_v_q{};
    std::array<bool, Entries> fa_v_d{};
    std::array<SectorEntry, Entries> fa_entries_q{};
    std::array<SectorEntry, Entries> fa_entries_d{};
    uint64_t fa_plru_q = 0;
    uint64_t fa_plru_d = 0;

    // TLBFA 1-cycle read pipeline registers
    bool fa_resp_valid_q = false, fa_resp_valid_d = false;
    uint64_t fa_hit_vec_q = 0, fa_hit_vec_d = 0;
    uint64_t fa_req_vpn_q = 0, fa_req_vpn_d = 0;
    bool fa_refill_valid_q = false, fa_refill_valid_d = false;
    uint64_t fa_refill_vpn_q = 0, fa_refill_vpn_d = 0;
    uint8_t fa_refill_way_q = 0, fa_refill_way_d = 0;

    // TLB S0->S1 pipeline registers
    bool req_out_v_q = false, req_out_v_d = false;
    ItlbReqBundle req_out_q{}, req_out_d{};
    bool virt_out_q = false, virt_out_d = false;
    bool use_req_s1_paddr_q = false, use_req_s1_paddr_d = false;
    bool prepf_q = false, prepf_d = false;
    bool pregpf_q = false, pregpf_d = false;
    bool preaf_q = false, preaf_d = false;
    bool result_ok_q = false, result_ok_d = false;
    bool req_fire_next_q = false, req_fire_next_d = false;

    // TLB GPA & ptw_resp_bypass registers
    bool need_gpa_q = false, need_gpa_d = false;
    uint64_t need_gpa_vpn_q = 0, need_gpa_vpn_d = 0;
    bool resp_gpa_refill_q = false, resp_gpa_refill_d = false;
    uint64_t resp_gpa_gvpn_q = 0, resp_gpa_gvpn_d = 0;
    uint8_t resp_s1_level_q = 0, resp_s1_level_d = 0;
    bool resp_s1_is_leaf_q = false, resp_s1_is_leaf_d = false;
    bool resp_s1_is_fake_q = false, resp_s1_is_fake_d = false;

    bool p_hit_q = false, p_hit_d = false;
    uint64_t p_ppn_q = 0, p_ppn_d = 0;
    uint8_t p_pbmt_q = 0, p_pbmt_d = 0;
    PermBundle p_perm_q{}, p_perm_d{};
    uint64_t p_gvpn_q = 0, p_gvpn_d = 0;
    uint8_t p_g_pbmt_q = 0, p_g_pbmt_d = 0;
    PermBundle p_g_perm_q{}, p_g_perm_d{};
    uint8_t p_s2xlate_q = 0, p_s2xlate_d = 0;
    uint8_t p_s1_level_q = 0, p_s1_level_d = 0;
    bool p_s1_is_leaf_q = false, p_s1_is_leaf_d = false;
    bool p_s1_is_fake_q = false, p_s1_is_fake_d = false;

    bool ptw_already_back_v_q = false, ptw_already_back_v_d = false;
    ItlbPtwRespBundle ptw_resp_bits_reg_q{}, ptw_resp_bits_reg_d{};

    // PTWFilter (Width = 1, Size = 8)
    std::array<bool, FilterSize> flt_v_q{}, flt_v_d{};
    std::array<uint64_t, FilterSize> flt_vpn_q{}, flt_vpn_d{};
    std::array<uint8_t, FilterSize> flt_s2xlate_q{}, flt_s2xlate_d{};
    std::array<bool, FilterSize> flt_getGpa_q{}, flt_getGpa_d{};
    uint8_t flt_enqPtr_q = 0, flt_enqPtr_d = 0;
    uint8_t flt_deqPtr_q = 0, flt_deqPtr_d = 0;
    uint8_t flt_issPtr_q = 0, flt_issPtr_d = 0;
    bool flt_mayFullDeq_q = false, flt_mayFullDeq_d = false;
    bool flt_mayFullIss_q = false, flt_mayFullIss_d = false;
    uint8_t flt_counter_q = 0, flt_counter_d = 0;
    uint8_t flt_inflight_q = 0, flt_inflight_d = 0;
    ItlbPtwRespBundle flt_ptwResp_q{}, flt_ptwResp_d{};
    bool flt_ptwResp_valid_q = false, flt_ptwResp_valid_d = false;
    bool flt_tlb_req_valid_q = false, flt_tlb_req_valid_d = false;
    uint64_t flt_tlb_req_vpn_q = 0, flt_tlb_req_vpn_d = 0;
    uint8_t flt_tlb_req_s2xlate_q = 0, flt_tlb_req_s2xlate_d = 0;
    bool flt_tlb_req_getGpa_q = false, flt_tlb_req_getGpa_d = false;
    bool flt_oldMatch_q = false, flt_oldMatch_d = false;
    std::array<bool, FilterSize> flt_oldMatch2_q{}, flt_oldMatch2_d{};

    // PTWRepeaterNB (Width = 1, passReady = false)
    bool rep_sent_q = false, rep_sent_d = false;
    uint64_t rep_req_vpn_q = 0, rep_req_vpn_d = 0;
    uint8_t rep_req_s2xlate_q = 0, rep_req_s2xlate_d = 0;
    bool rep_recv_q = false, rep_recv_d = false;
    ItlbPtwRespBundle rep_resp_q{}, rep_resp_d{};

    // Cached current-cycle outputs
    ItlbRespBundle cur_itlb_resp{};
    bool cur_miss_vec = false;
    bool cur_ptw_req_valid = false;
    uint64_t cur_ptw_req_vpn = 0;
    uint8_t cur_ptw_req_s2xlate = 0;
    bool cur_ptw_resp_ready = true;

    void initDefaultPma() noexcept;

public:
    ITLB();
    ~ITLB() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // 1:1 RTL evaluation methods
    void evalCsrAndPmp(const TlbCsrState& delayed_tlb_csr,
                       bool dist_csr_w_valid, uint16_t dist_csr_w_addr, uint64_t dist_csr_w_data);

    [[nodiscard]] PmpResp checkPmp(uint64_t paddr, uint8_t lg_size, uint8_t cmd,
                                   uint8_t imode, bool debug_mode, bool cmode) const noexcept;

    // Step 1 of ITLB in cycle: compute S1 translation response & PTW external outputs from .q state
    void evalRespPhase(const TlbCsrState& delayed_tlb_csr,
                       const SfenceState& delayed_sfence,
                       bool flush_pipe,
                       bool ptw_req_ready,
                       bool ptw_resp_valid,
                       const ItlbPtwRespBundle& ptw_resp_bits);

    // Step 2 of ITLB in cycle: accept S0 request from ICachePrefetchPipe & compute all .d next states
    void evalReqPhase(const ItlbReqBundle& req,
                      const TlbCsrState& delayed_tlb_csr,
                      const SfenceState& delayed_sfence,
                      bool flush_pipe,
                      bool ptw_req_ready,
                      bool ptw_resp_valid,
                      const ItlbPtwRespBundle& ptw_resp_bits);

    [[nodiscard]] const ItlbRespBundle& getItlbResp() const noexcept { return cur_itlb_resp; }
    [[nodiscard]] bool getItlbReqReady() const noexcept { return true; }
    [[nodiscard]] bool getPtwReqValid() const noexcept { return cur_ptw_req_valid; }
    [[nodiscard]] uint64_t getPtwReqVpn() const noexcept { return cur_ptw_req_vpn; }
    [[nodiscard]] uint8_t getPtwReqS2xlate() const noexcept { return cur_ptw_req_s2xlate; }
    [[nodiscard]] bool getPtwRespReady() const noexcept { return cur_ptw_resp_ready; }
    [[nodiscard]] bool isPtwReady() const noexcept { return ptw_ready; }

    // Legacy standalone methods
    bool translate(uint64_t vaddr, uint64_t& paddr, uint8_t asid = 0);
    void insert(uint64_t vpn, uint64_t ppn, uint8_t asid, uint8_t perm);
    void flush();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::ITLB;
}

#endif // __CPU_KMHV3_FRONTEND_ITLB_HH__
