#pragma once

#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/mem/pmp.hh"
#include "cpu/kmhv3/mem/atomics.hh" 
#include <array>
#include <cstdint>
#include <cstring>

namespace gem5::kmhv3 {

// ============================================================================
// Coherence Metadata (ClientStates: Nothing=0, Branch=1, Trunk=2, Dirty=3)
// ============================================================================
enum CohState : uint8_t {
    COH_NOTHING = 0,
    COH_BRANCH  = 1,
    COH_TRUNK   = 2,
    COH_DIRTY   = 3,
};

namespace TLPerm {
    constexpr uint8_t NtoB = 0;
    constexpr uint8_t NtoT = 1;
    constexpr uint8_t BtoT = 2;

    constexpr uint8_t toT  = 0;
    constexpr uint8_t toB  = 1;
    constexpr uint8_t toN  = 2;

    constexpr uint8_t TtoB = 0;
    constexpr uint8_t TtoN = 1;
    constexpr uint8_t BtoN = 2;
    constexpr uint8_t TtoT = 3;
    constexpr uint8_t BtoB = 4;
    constexpr uint8_t NtoN = 5;
}

struct CohTransition {
    bool has_perm = false;
    uint8_t param = 0;
    uint8_t next_coh = COH_NOTHING;
    bool has_data = false;
};

inline bool isAmoCasCmd(uint8_t cmd) {
    return cmd == MemOpCmd::M_XA_CASQ ||
           (cmd >= MemOpCmd::M_XA_CASW && cmd <= MemOpCmd::M_XA_CASB);
}

inline bool isAmoArithOrSwapCmd(uint8_t cmd) {
    return cmd == MemOpCmd::M_XA_SWAP ||
           (cmd >= MemOpCmd::M_XA_ADD && cmd <= MemOpCmd::M_XA_MAXU);
}

inline bool isWriteIntentCmd(uint8_t cmd) {
    return cmd == MemOpCmd::M_XWR || cmd == MemOpCmd::M_PWR ||
           cmd == MemOpCmd::M_PFW || cmd == MemOpCmd::M_XLR ||
           cmd == MemOpCmd::M_XSC || isAmoArithOrSwapCmd(cmd) ||
           isAmoCasCmd(cmd);
}

inline bool isDirtyOnHitCmd(uint8_t cmd) {
    return cmd == MemOpCmd::M_XWR || cmd == MemOpCmd::M_PWR ||
           cmd == MemOpCmd::M_XSC || isAmoArithOrSwapCmd(cmd) ||
           isAmoCasCmd(cmd);
}

inline CohTransition cohOnAccess(uint8_t coh, uint8_t cmd) {
    CohTransition r{};
    if (isWriteIntentCmd(cmd)) {
        uint8_t hit_next = isDirtyOnHitCmd(cmd) ? COH_DIRTY : COH_TRUNK;
        switch (coh) {
            case COH_NOTHING: return {false, TLPerm::NtoT, hit_next, false};
            case COH_BRANCH:  return {false, TLPerm::BtoT, hit_next, false};
            case COH_TRUNK:   return {true,  0,            hit_next, false};
            case COH_DIRTY:   return {true,  0,            COH_DIRTY, false};
        }
    } else {
        switch (coh) {
            case COH_NOTHING: return {false, TLPerm::NtoB, COH_BRANCH, false};
            case COH_BRANCH:  return {true,  0,            COH_BRANCH, false};
            case COH_TRUNK:   return {true,  0,            COH_TRUNK,  false};
            case COH_DIRTY:   return {true,  0,            COH_DIRTY,  false};
        }
    }
    return r;
}

inline uint8_t cohOnGrant(uint8_t cmd, uint8_t grant_param) {
    if (grant_param == TLPerm::toT) {
        return isDirtyOnHitCmd(cmd) ? COH_DIRTY : COH_TRUNK;
    } else if (grant_param == TLPerm::toB) {
        return COH_BRANCH;
    }
    return COH_NOTHING;
}

inline CohTransition cohOnEvict(uint8_t coh) {
    switch (coh) {
        case COH_DIRTY:  return {true, TLPerm::TtoN, COH_NOTHING, true};
        case COH_TRUNK:  return {true, TLPerm::TtoN, COH_NOTHING, false};
        case COH_BRANCH: return {true, TLPerm::BtoN, COH_NOTHING, false};
        default:         return {false, TLPerm::NtoN, COH_NOTHING, false};
    }
}

inline CohTransition cohOnProbe(uint8_t coh, uint8_t cap_param) {
    // cap_param: toT=0, toB=1, toN=2
    switch (coh) {
        case COH_DIRTY:
            if (cap_param == TLPerm::toT) return {true, TLPerm::TtoT, COH_DIRTY, true};
            if (cap_param == TLPerm::toB) return {true, TLPerm::TtoB, COH_BRANCH, true};
            return {true, TLPerm::TtoN, COH_NOTHING, true};
        case COH_TRUNK:
            if (cap_param == TLPerm::toT) return {true, TLPerm::TtoT, COH_TRUNK, false};
            if (cap_param == TLPerm::toB) return {true, TLPerm::TtoB, COH_BRANCH, false};
            return {true, TLPerm::TtoN, COH_NOTHING, false};
        case COH_BRANCH:
            if (cap_param == TLPerm::toN) return {true, TLPerm::BtoN, COH_NOTHING, false};
            return {true, TLPerm::BtoB, COH_BRANCH, false};
        default:
            return {true, TLPerm::NtoN, COH_NOTHING, false};
    }
}

// ============================================================================
// DCache Request / Response Bundles (1:1 with LoadPipe / MainPipe / DCacheIO)
// ============================================================================
struct DcacheLoadReq {
    uint8_t  cmd        = MemOpCmd::M_XRD;
    uint64_t vaddr      = 0;
    uint64_t vaddr_dup  = 0;
    uint16_t mask       = 0xFFFFU;
    uint8_t  instrtype  = 0; // LOAD_SOURCE=0, DCACHE_PREFETCH_SOURCE=2
    bool     isFirstIssue = true;
    LqPtr120 lqIdx      = {};
    bool     is128Req   = false;
    RobPtr352 debug_robIdx = {};
};

struct DcacheLoadResp {
    uint64_t data_lo       = 0;
    uint64_t data_hi       = 0;
    bool     miss          = false;
    uint8_t  mshr_id       = 0;
    uint8_t  meta_prefetch = 0;
    bool     handled       = false;
    bool     error_delayed = false;
    bool     replay        = false;
    bool     bank_conflict = false;
    bool     rr_bank_conflict = false;
};

struct DCacheLoadPortIO {
    // S0
    bool          req_valid = false;
    bool          req_ready = false;
    DcacheLoadReq req_bits  = {};
    // S1 inputs from LoadUnit
    uint64_t      s1_paddr_dup_lsu    = 0;
    uint64_t      s1_paddr_dup_dcache = 0;
    bool          s1_kill             = false;
    bool          s1_kill_data_read   = false;
    // S1 outputs to LoadUnit
    bool          s1_disable_fast_wakeup = false;
    bool          s1_bank_conflict       = false;
    // S2 inputs from LoadUnit
    bool          s2_kill        = false;
    bool          s2_pc_valid    = false;
    uint64_t      s2_pc          = 0;
    // S2 outputs to LoadUnit
    bool           resp_valid        = false;
    DcacheLoadResp resp_bits         = {};
    bool           s2_hit            = false;
    bool           s2_bank_conflict  = false;
    bool           s2_mq_nack        = false;
    bool           s2_wpu_pred_fail  = false;
};

struct DCacheStorePortIO {
    bool     req_valid = false;
    bool     req_ready = false; // false when StorePrefetchL1Enabled == false
    uint8_t  cmd       = MemOpCmd::M_XWR;
    uint64_t vaddr     = 0;
    uint64_t s1_paddr  = 0;
    bool     s1_kill   = false;
    bool     s2_kill   = false;
    bool     resp_valid = false;
    bool     resp_miss  = false;
};

// SBuffer -> DCache MainPipe store port
struct DCacheLineStoreReq {
    uint64_t vaddr = 0;
    uint64_t addr  = 0;
    std::array<uint8_t, 64> data = {};
    uint64_t mask  = 0;
    uint8_t  id    = 0;
};

// Forward query from LoadUnit (S0 mshrId -> S1 paddr -> S2 128b forwardData + 16b forwardMask)
struct MainPipeAmoReq {
    uint8_t  cmd        = 0;
    uint64_t vaddr      = 0;
    uint64_t addr       = 0;
    uint8_t  word_idx   = 0;
    uint64_t amo_data   = 0;
    uint64_t amo_data_hi = 0;
    uint16_t amo_mask   = 0;
    uint64_t amo_cmp    = 0;
    uint64_t amo_cmp_hi = 0;
};

struct MainPipeAmoResp {
    uint64_t data    = 0;
    uint64_t data_hi = 0;
    uint8_t  id      = 0;
    bool     miss    = false;
    bool     error   = false;
    bool     replay  = false;
    bool     isAMO   = false;
};

struct DCacheForwardQueryIO {
    bool     s0_valid  = false;
    uint8_t  s0_mshrId = 0;
    uint64_t s1_paddr  = 0;

    bool     s2_valid  = false;
    uint16_t s2_forwardMask = 0;
    std::array<uint8_t, 16> s2_forwardData = {};
    bool     s2_corrupt = false;
    bool     s2_denied  = false;
};

// TileLink Channel Bundles (256-bit data bus, Dual-Channel L1D <-> CoupledL2)
struct DCacheTLA {
    uint8_t  opcode  = 0;
    uint8_t  param   = 0;
    uint8_t  size    = 6;
    uint8_t  source  = 0; // 0..15 MSHR
    uint64_t address = 0;
    uint8_t  user_alias     = 0;
    uint64_t user_vaddr     = 0; // 44b: vaddr[49:6]
    uint8_t  user_reqSource = 0;
    bool     user_needHint  = true;
    uint32_t mask    = 0xFFFFFFFFU;
    std::array<uint64_t, 4> data = {};
    bool     corrupt = false;
};

struct DCacheTLB {
    uint8_t  opcode  = 6; // Probe
    uint8_t  param   = 0; // toT/toB/toN
    uint8_t  size    = 6;
    uint8_t  source  = 0;
    uint64_t address = 0;
    uint32_t mask    = 0xFFFFFFFFU;
    std::array<uint64_t, 4> data = {}; // data[0][2:1] = alias, data[0][0] = needData
    bool     corrupt = false;
};

struct DCacheTLC {
    uint8_t  opcode  = 0; // ProbeAck(4), ProbeAckData(5), Release(6), ReleaseData(7)
    uint8_t  param   = 0;
    uint8_t  size    = 6;
    uint8_t  source  = 0; // 17..34 WritebackQueue
    uint64_t address = 0;
    uint8_t  user_alias     = 0;
    uint64_t user_vaddr     = 0;
    uint8_t  user_reqSource = 0;
    bool     echo_blockisdirty = false;
    std::array<uint64_t, 4> data = {};
    bool     corrupt = false;
};

struct DCacheTLD {
    uint8_t  opcode  = 0; // Grant(4), GrantData(5), ReleaseAck(6)
    uint8_t  param   = 0; // toT(0), toB(1), toN(2)
    uint8_t  size    = 6;
    uint8_t  source  = 0;
    uint16_t sink    = 0;
    bool     denied  = false;
    bool     echo_blockisdirty = false;
    std::array<uint64_t, 4> data = {};
    bool     corrupt = false;
};

struct DCacheTLE {
    uint16_t sink = 0;
};

struct DCacheTLChannelIO {
    bool      a_valid = false;
    bool      a_ready = false;
    DCacheTLA a_bits  = {};

    bool      b_valid = false;
    bool      b_ready = false;
    DCacheTLB b_bits  = {};

    bool      c_valid = false;
    bool      c_ready = false;
    DCacheTLC c_bits  = {};

    bool      d_valid = false;
    bool      d_ready = false;
    DCacheTLD d_bits  = {};

    bool      e_valid = false;
    bool      e_ready = false;
    DCacheTLE e_bits  = {};
};

// ============================================================================
// DCache 1:1 Hardware Class (64KB, 256 sets, 4 ways, 32x2B BankedDataArray,
// LoadPipe x3, StorePipe x2, MainPipe, 16-MSHR MissQueue, 8-entry ProbeQueue,
// 18-entry WritebackQueue, Dual-Channel TLBuffer_7)
// ============================================================================
class DCache {
public:
    static constexpr unsigned NSets        = 256;
    static constexpr unsigned NWays        = 4;
    static constexpr unsigned NBanks       = 32; // 32 x 2B sub-banks = 64B line
    static constexpr unsigned NMshr        = 16;
    static constexpr unsigned NMaxPrefetch = 14;  // ids 12..15 accept L1 prefetch
    static constexpr unsigned NProbe       = 8;
    static constexpr unsigned NWbq         = 18;
    static constexpr unsigned ReleaseIdBase = 17; // 17..34
    static constexpr unsigned NChannels    = 2;

    static constexpr uint8_t LOAD_SOURCE            = 0;
    static constexpr uint8_t STORE_SOURCE           = 1;
    static constexpr uint8_t AMO_SOURCE             = 2;
    static constexpr uint8_t DCACHE_PREFETCH_SOURCE = 3;

    // Indexing & Aliasing (modeId = 1 in DefaultConfig)
    static uint8_t hashBitPairs(uint64_t addr) {
        uint8_t acc = 0;
        for (int b = 12; b <= 46; b += 2) {
            acc ^= static_cast<uint8_t>((addr >> b) & 0x3ULL);
        }
        return acc & 0x3;
    }
    static uint8_t getIdx(uint64_t vaddr) {
        return static_cast<uint8_t>(((hashBitPairs(vaddr) & 0x3U) << 6) | ((vaddr >> 6) & 0x3FU));
    }
    static uint8_t getAlias(uint64_t vaddr) {
        return hashBitPairs(vaddr) & 0x3U;
    }
    static uint64_t getTag(uint64_t paddr) {
        return (paddr >> 12) & 0xFFFFFFFFFULL;
    }
    static uint64_t getBlockAddr(uint64_t paddr) {
        return paddr & ~63ULL;
    }
    static uint8_t getChannel(uint64_t paddr) {
        return static_cast<uint8_t>((paddr >> 6) & 1ULL);
    }
    static uint32_t getLoadBankMask(uint64_t vaddr, uint16_t byte_mask, bool is128) {
        uint8_t bank_offset = static_cast<uint8_t>(((vaddr >> 4) & 0x3ULL) << 3);
        if (is128) {
            return 0xFFU << bank_offset;
        }
        uint32_t m_vword = 0;
        for (int i = 0; i < 8; ++i) {
            if (((byte_mask >> (2 * i)) & 0x3U) != 0) m_vword |= (1U << i);
        }
        return m_vword << bank_offset;
    }

    struct IO {
        // 3 LoadPipe ports
        std::array<DCacheLoadPortIO, 3> load = {};
        // 2 StorePipe ports
        std::array<DCacheStorePortIO, 2> sta = {};
        // SBuffer -> MainPipe store port
        bool               store_req_valid = false;
        bool               store_req_ready = false;
        DCacheLineStoreReq store_req_bits  = {};
        bool               force_write     = false;
        bool               store_main_pipe_hit_resp_valid = false;
        uint8_t            store_main_pipe_hit_resp_id    = 0;
        bool               store_replay_resp_valid        = false;
        uint8_t            store_replay_resp_id           = 0;

        // AtomicsUnit <-> MainPipe
        bool               amo_req_valid = false;
        bool               amo_req_ready = false;
        MainPipeAmoReq     amo_req_bits  = {};
        bool               amo_resp_valid = false;
        MainPipeAmoResp    amo_resp_bits  = {};
        bool               amo_block_lr   = false;

        // L1 Hardware Prefetch -> MainPipe
        bool               pf_req_valid  = false;
        bool               pf_req_ready  = false;
        uint64_t           pf_req_paddr  = 0;
        uint64_t           pf_req_vaddr  = 0;
        uint8_t            pf_req_alias  = 0;
        uint8_t            pf_req_source = 0;

        // Forwarding to LoadUnit x3
        std::array<std::array<DCacheForwardQueryIO, NChannels>, 3> forward_D = {};
        std::array<DCacheForwardQueryIO, 3> forward_mshr = {};
        std::array<DCacheForwardQueryIO, 3> forward_mshrStData = {};

        // Wakeup to LoadQueueReplay (from D channel before TLBuffer -> after TLBuffer inside DCacheWrapper)
        std::array<bool, NChannels>    loadWakeup_valid  = {};
        std::array<uint8_t, NChannels> loadWakeup_mshrId = {};

        // Early hint from CoupledL2 (via 1-cycle RegNext in MemBlock, plus 1-cycle RegNext in DCacheWrapper)
        std::array<L2ToL1HintBundle, NChannels> l2_hint = {};

        // Release notification to LoadQueueRAR/LSQ (1-cycle registered wb.req.fire)
        bool     release_valid = false;
        uint64_t release_paddr = 0;

        // Status
        bool     lqEmpty          = true;
        bool     l2_pf_store_only = false;
        bool     wfiReq           = false;
        bool     wfiSafe          = false;
        bool     sms_agt_evict_valid = false;
        uint64_t sms_agt_evict_vaddr = 0;
        bool     mshrFull         = false;
        bool     mshr_store_empty = true;

        // CMO (Zicbom) interface from LSQ (MemBlock.scala:988-989, MissQueue.scala:1797-1806)
        bool     cmo_req_valid    = false;
        bool     cmo_req_ready    = false;
        uint8_t  cmo_req_opcode   = 0;
        uint64_t cmo_req_address  = 0;
        bool     cmo_resp_valid   = false;
        bool     cmo_resp_ready   = false;
        bool     cmo_resp_denied  = false;
        bool     cmo_resp_corrupt = false;

        // Outer TileLink ports (after l1d_to_l2_buffer Queue2 per channel, matching VMemBlock dcache_client_0/1)
        std::array<DCacheTLChannelIO, NChannels> tl_out = {};
    } io;

    DCache() { reset(); }

    void reset();
    void evalComb();
    void posedge();

    // Legacy compatibility helpers for top/kmhv3_cpu.cc (zero magic cycle formulas!)
    bool read(uint64_t paddr, uint64_t &data, size_t size, uint64_t cur_cycle = 0);
    bool write(uint64_t paddr, uint64_t data, uint64_t byte_mask);
    void refill(uint64_t paddr, uint64_t complete_cycle = 0);
    uint64_t getRefillCycle(uint64_t paddr) const;
    void flush();

private:
    // Arrays: 256 sets x 4 ways
    struct SetArrays {
        std::array<uint64_t, NWays> tags   = {};
        std::array<uint8_t, NWays>  coh    = {};
        std::array<uint8_t, NWays>  pf_src = {};
        std::array<bool, NWays>     access = {};
        std::array<std::array<uint8_t, 64>, NWays> data = {};
    };
    std::array<SetArrays, NSets> sets_{};
    std::array<MemPseudoLRU<NWays>, NSets> plru_{};

    // BankedDataArray 1-cycle write hazard registers (MainPipe S3 write -> cycle T+1 SRAM write)
    bool     bda_write_valid_reg_ = false;
    uint32_t bda_write_mask_reg_  = 0;
    uint8_t  bda_write_set_reg_   = 0;
    uint8_t  bda_write_way_en_reg_ = 0;
    std::array<uint8_t, 64> bda_write_data_reg_{};

    bool     bda_write_valid_next_ = false;
    uint32_t bda_write_mask_next_  = 0;
    uint8_t  bda_write_set_next_   = 0;
    uint8_t  bda_write_way_en_next_ = 0;
    std::array<uint8_t, 64> bda_write_data_next_{};

    // LoadPipe x3 registers (S1, S2)
    struct LoadPipeS1 {
        bool          valid = false;
        DcacheLoadReq req   = {};
        uint8_t       idx   = 0;
        std::array<uint64_t, NWays> tag_resp = {};
        std::array<uint8_t, NWays>  coh_resp = {};
        std::array<uint8_t, NWays>  pf_resp  = {};
    };
    struct LoadPipeS2 {
        bool          valid         = false;
        DcacheLoadReq req           = {};
        uint64_t      paddr         = 0;
        uint8_t       idx           = 0;
        uint8_t       way_en        = 0;
        bool          tag_match     = false;
        uint8_t       hit_coh       = 0;
        uint8_t       hit_pf        = 0;
        bool          real_hit      = false;
        bool          bank_conflict = false;
        bool          rr_bank_conflict = false;
        bool          nack_no_mshr  = false;
        uint64_t      data_lo       = 0;
        uint64_t      data_hi       = 0;
    };
    struct LoadPipeS3 {
        bool    touch_valid = false;
        uint8_t idx         = 0;
        uint8_t way         = 0;
        bool    set_access  = false;
        bool    clear_pf    = false;
    };
    std::array<LoadPipeS1, 3> lp_s1_{}, lp_s1_next_{};
    std::array<LoadPipeS2, 3> lp_s2_{}, lp_s2_next_{};
    std::array<LoadPipeS3, 3> lp_s3_{}, lp_s3_next_{};

    // MainPipe request bundle
    struct MainPipeReq {
        bool     miss      = false;
        uint8_t  miss_id   = 0;
        bool     probe     = false;
        uint8_t  probe_param = 0;
        bool     probe_need_data = false;
        bool     replace   = false;
        uint8_t  source    = STORE_SOURCE; // STORE_SOURCE=1, AMO_SOURCE=2, PREFETCH=2(isPrefetch)
        bool     isStore   = false;
        bool     isAMO     = false;
        bool     isPrefetch = false;
        uint8_t  cmd       = 0;
        uint64_t vaddr     = 0;
        uint64_t addr      = 0;
        std::array<uint8_t, 64> store_data = {};
        uint64_t store_mask = 0;
        uint8_t  word_idx  = 0;
        uint64_t amo_data  = 0;
        uint64_t amo_data_hi = 0;
        uint16_t amo_mask  = 0;
        uint64_t amo_cmp   = 0;
        uint64_t amo_cmp_hi = 0;
        uint8_t  id        = 0; // SBuffer / ProbeEntry id
        uint8_t  pf_source = 0;
        bool     access    = false;
        uint8_t  occupy_way = 0;
    };

    struct MainPipeS1 {
        bool        valid = false;
        MainPipeReq req   = {};
        bool        need_data = false;
        bool        first_s1  = false;
        uint8_t     latched_repl_way = 0;
        uint32_t    rmask = 0;
        std::array<uint64_t, NWays> tag_resp = {};
        std::array<uint8_t, NWays>  coh_resp = {};
        std::array<uint8_t, NWays>  pf_resp  = {};
    };
    struct MainPipeS2 {
        bool        valid = false;
        MainPipeReq req   = {};
        bool        tag_match        = false;
        uint8_t     way_en           = 0;
        uint8_t     way              = 0;
        uint64_t    tag              = 0;
        uint64_t    repl_tag         = 0;
        uint8_t     coh              = 0;
        uint8_t     hit_coh          = 0;
        bool        has_permission   = false;
        uint8_t     new_hit_coh      = 0;
        bool        need_replacement = false;
        bool        need_eviction    = false;
        bool        need_data        = false;
        bool        can_go_to_mq     = false;
        std::array<uint8_t, 64> readline_data = {};
    };
    struct MainPipeS3 {
        bool        valid = false;
        MainPipeReq req   = {};
        bool        tag_match        = false;
        bool        s2_hit           = false;
        uint8_t     way_en           = 0;
        uint8_t     way              = 0;
        uint64_t    evict_tag        = 0;
        uint8_t     coh              = 0; // victim or old coh
        uint8_t     new_hit_coh      = 0;
        uint8_t     grant_param      = 0;
        bool        need_replacement = false;
        bool        refill_resp_pulse = false;
        bool        plru_touch_pulse  = false;
        bool        s_amoalu         = false;
        uint64_t    amo_old_lo       = 0;
        uint64_t    amo_old_hi       = 0;
        bool        sc_fail          = false;
        bool        cas_fail         = false;
        std::array<uint8_t, 64> old_line    = {};
        std::array<uint8_t, 64> merged_line = {};
        std::array<uint8_t, 64> amo_line_reg = {};
    };

    MainPipeS1 mp_s1_{}, mp_s1_next_{};
    MainPipeS2 mp_s2_{}, mp_s2_next_{};
    MainPipeS3 mp_s3_{}, mp_s3_next_{};

    bool    mshr_handled_store_miss_s3_ = false, mshr_handled_store_miss_s3_next_ = false;
    uint8_t mshr_handled_store_id_s3_   = 0,     mshr_handled_store_id_s3_next_   = 0;

    bool    store_replay_reg_valid_ = false, store_replay_reg_valid_next_ = false;
    uint8_t store_replay_reg_id_    = 0,     store_replay_reg_id_next_    = 0;

    bool            amo_resp_reg_valid_ = false, amo_resp_reg_valid_next_ = false;
    MainPipeAmoResp amo_resp_reg_bits_{},        amo_resp_reg_bits_next_{};

    // LR/SC reservation set (MainPipe.sv:1793-1794, 3521-3528: 6-bit lrsc_count, LRSCCycles=64, LRSCBackOff=8)
    static constexpr uint8_t LRSCCycles  = 64;
    static constexpr uint8_t LRSCBackOff = 8;
    uint8_t  lrsc_count_ = 0, lrsc_count_next_ = 0;
    bool     lrsc_valid_ = false, lrsc_valid_next_ = false;
    uint64_t lrsc_addr_  = 0, lrsc_addr_next_  = 0;
    bool     amo_block_lr_reg_ = false, amo_block_lr_next_ = false;
    bool     invalid_resv_set_reg_ = false, invalid_resv_set_reg_next_ = false;
    bool     mp_s3_sc_fail_comb_  = false;
    bool     mp_s3_cas_fail_comb_ = false;

    // MissQueue (16 MSHRs + 4 parallel_pipe_regs: 0=MainPipe, 1..3=LoadPipe 0..2)
    struct MissQueryReq {
        bool     valid      = false;
        uint8_t  source     = 0; // 0=Load, 1=Store, 2=AMO/PF
        bool     isFromLoad = false;
        bool     isFromStore = false;
        bool     isFromAMO  = false;
        bool     isFromPrefetch = false;
        uint8_t  pf_source  = 0;
        uint8_t  cmd        = 0;
        uint64_t addr       = 0; // block-aligned paddr
        uint64_t vaddr      = 0;
        uint8_t  req_coh    = 0;
        bool     isBtoT     = false;
        uint8_t  occupy_way = 0;
        bool     full_overwrite = false;
        uint8_t  word_idx   = 0;
        uint64_t amo_data   = 0;
        uint64_t amo_data_hi = 0;
        uint16_t amo_mask   = 0;
        uint64_t amo_cmp    = 0;
        uint64_t amo_cmp_hi = 0;
        uint8_t  id         = 0;
        std::array<uint8_t, 64> store_data = {};
        uint64_t store_mask = 0;
        bool     cancel     = false;
    };

    struct MissPipeReg {
        bool         alloc   = false;
        bool         merge   = false;
        bool         cancel  = false;
        uint8_t      mshr_id = 0;
        MissQueryReq req     = {};
    };
    std::array<MissPipeReg, 4> mq_pipe_regs_{}, mq_pipe_regs_next_{};
    std::array<bool, NMshr>    mq_primary_fire_prev_{}, mq_primary_fire_prev_next_{};

    struct MissEntry {
        bool         valid          = false;
        MissQueryReq req            = {};
        bool         alloc_is_store = false;
        bool         hasStore       = false;
        bool         full_overwrite = false;
        bool         prefetch       = false;
        bool         access         = false;
        bool         secondary_fired = false;

        bool         s_acquire      = true;
        bool         s_grantack     = true;
        bool         s_mainpipe_req = true;
        bool         w_grantfirst   = true;
        bool         w_grantlast    = true;
        bool         w_mainpipe_resp = true;
        bool         w_refill_resp  = true;
        bool         w_l2hint       = true;

        uint8_t      grant_beat     = 0;
        uint8_t      grant_param    = 0;
        uint16_t     grant_sink     = 0;
        bool         corrupt        = false;
        bool         denied         = false;

        uint64_t     store_mask     = 0;
        std::array<uint8_t, 64> refill_and_store_data = {};
    };
    std::array<MissEntry, NMshr> mshrs_{}, mshrs_next_{};

    // ProbeQueue (8 entries + 1-cycle selected_req register)
    struct ProbeEntry {
        uint8_t  state = 0; // 0=invalid, 1=pipe_req, 2=wait_resp
        uint8_t  source = 0;
        uint8_t  opcode = 6;
        uint8_t  param  = 0;
        uint64_t addr   = 0;
        uint64_t vaddr  = 0;
        bool     needData = false;
        bool     lrsc_blocked_reg = false;
    };
    std::array<ProbeEntry, NProbe> probe_q_{}, probe_q_next_{};
    bool        probe_sel_valid_ = false, probe_sel_valid_next_ = false;
    MainPipeReq probe_sel_bits_{},        probe_sel_bits_next_{};
    bool        resvset_probe_block_ = false, resvset_probe_block_next_ = false;

    // WritebackQueue (18 entries, id = 17..34)
    struct WbqEntry {
        uint8_t  state     = 0; // 0=invalid, 1=release_req, 2=release_resp
        uint8_t  remain    = 0; // 2-bit beat bitmap (0x3 for 2 beats, 0x1 for 1 beat)
        bool     s_data_override = true;
        uint64_t addr      = 0;
        uint64_t vaddr     = 0;
        uint8_t  param     = 0;
        bool     voluntary = true;
        bool     hasData   = false;
        bool     dirty     = false;
        bool     corrupt   = false;
        std::array<uint8_t, 64> data = {};
    };
    std::array<WbqEntry, NWbq> wbq_{}, wbq_next_{};
    std::array<uint8_t, 64> wbq_req_data_reg_{}, wbq_req_data_reg_next_{};
    bool     release_valid_reg_ = false, release_valid_reg_next_ = false;
    uint64_t release_paddr_reg_ = 0,     release_paddr_reg_next_ = 0;

    // Grant beat counters on internal D channel (per channel)
    std::array<uint8_t, NChannels> d_beat_cnt_{}, d_beat_cnt_next_{};

    // Forwarding pipeline registers (S0 -> S1 -> S2)
    struct ForwardPipeS1 {
        bool    valid  = false;
        uint8_t mshrId = 0;
    };
    struct ForwardPipeS2 {
        bool     valid = false;
        uint16_t mask  = 0;
        std::array<uint8_t, 16> data = {};
        bool     corrupt = false;
        bool     denied  = false;
    };
    std::array<std::array<ForwardPipeS1, NChannels>, 3> fwd_d_s1_{}, fwd_d_s1_next_{};
    std::array<std::array<ForwardPipeS2, NChannels>, 3> fwd_d_s2_{}, fwd_d_s2_next_{};
    std::array<ForwardPipeS1, 3> fwd_mshr_s1_{}, fwd_mshr_s1_next_{};
    std::array<ForwardPipeS2, 3> fwd_mshr_s2_{}, fwd_mshr_s2_next_{};
    std::array<ForwardPipeS1, 3> fwd_st_s1_{},   fwd_st_s1_next_{};
    std::array<ForwardPipeS2, 3> fwd_st_s2_{},   fwd_st_s2_next_{};

    // Dual-Channel TLBuffer_7 (Queue2 on A, B, C, D, E)
    struct TLChannelBuffers {
        ChiselQueue<DCacheTLA, 2> a;
        ChiselQueue<DCacheTLB, 2> b;
        ChiselQueue<DCacheTLC, 2> c;
        ChiselQueue<DCacheTLD, 2> d;
        ChiselQueue<DCacheTLE, 2> e;
        void reset() { a.reset(); b.reset(); c.reset(); d.reset(); e.reset(); }
        void posedge() { a.posedge(); b.posedge(); c.posedge(); d.posedge(); e.posedge(); }
    };
    std::array<TLChannelBuffers, NChannels> tl_buf_{};
    bool l2_pf_store_only_reg_ = false, l2_pf_store_only_reg_next_ = false;
    std::array<bool, NMshr> wfi_safe_entries_{}, wfi_safe_entries_next_{};
    bool sms_agt_evict_valid_ = false, sms_agt_evict_valid_next_ = false;
    uint64_t sms_agt_evict_vaddr_ = 0, sms_agt_evict_vaddr_next_ = 0;
    uint16_t tag_rst_cnt_ = 0, tag_rst_cnt_next_ = 0;
    bool mp_s3_fire_next_ = false;
    std::array<L2ToL1HintBundle, NChannels> l2_hint_reg_{}, l2_hint_next_{};
    bool mp_s2_no_data_waited_reg_ = false, mp_s2_no_data_waited_next_ = false;

    // WritebackQueue Channel-C TLArbiter.lowest multi-beat packet lock (WritebackQueue.sv:530-565, 990-1066)
    std::array<bool, NChannels>     wbq_c_beats_left_{}, wbq_c_beats_left_next_{};
    std::array<uint32_t, NChannels> wbq_c_state_oh_{},   wbq_c_state_oh_next_{};

    // MissQueue CMOUnit (CMOUnit.sv:64-215)
    uint8_t  cmo_state_ = 0, cmo_state_next_ = 0; // 0=s_idle, 1=s_sreq, 2=s_wresp, 3=s_lsq_resp
    uint8_t  cmo_req_opcode_ = 0, cmo_req_opcode_next_ = 0;
    uint64_t cmo_req_address_ = 0, cmo_req_address_next_ = 0;
    bool     cmo_denied_ = false, cmo_denied_next_ = false;
    bool     cmo_corrupt_ = false, cmo_corrupt_next_ = false;
    bool     cmo_no_pending_ = true, cmo_no_pending_next_ = true;
    bool     cmo_chan_sel_reg_ = false, cmo_chan_sel_reg_next_ = false;
    bool     cmo_wfi_safe_reg_ = false, cmo_wfi_safe_reg_next_ = false;
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::DCache;
}
