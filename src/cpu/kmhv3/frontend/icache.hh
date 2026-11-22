#ifndef __CPU_KMHV3_FRONTEND_ICACHE_HH__
#define __CPU_KMHV3_FRONTEND_ICACHE_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include "cpu/kmhv3/frontend/frontend_bundles.hh"
#include "cpu/kmhv3/frontend/itlb.hh"
#include "cpu/kmhv3/primitives/circular_queue_ptr.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"

namespace gem5::kmhv3 {

struct ICachePerfInfo {
    std::array<bool, 2> hits{false, false};
    bool isDoubleLine = false;
    ExceptionType exception{};

    [[nodiscard]] bool hit0() const noexcept { return hits[0]; }
    [[nodiscard]] bool hit1() const noexcept { return hits[1]; }
    [[nodiscard]] bool hit() const noexcept { return hits[0] && (!isDoubleLine || hits[1]); }
    [[nodiscard]] bool except() const noexcept { return exception.hasException(); }
};

struct ICacheTopdownInfo {
    bool iCacheMissBubble = false;
    bool itlbMissBubble = false;
};

struct ICacheToIfuOut {
    bool fetchReady = false;
    bool reqValid = false;
    std::array<MainPipeToIfuReq, 2> reqBits{};
    std::array<std::array<bool, 2>, 2> corrupt{};
    ICachePerfInfo perf{};
    ICacheTopdownInfo topdown{};
};

/**
 * ICache (1:1 RTL-accurate for KMHv3 DefaultConfig):
 *   - ICacheMetaArray (2 interleaved banks x 128 sets x 4 ways, 128-cycle reset)
 *   - ICacheDataArray (8 banks x 256 sets x 4 ways, 256-cycle reset)
 *   - ICacheReplacer  (2 interleaved banks x 128 sets x 4-way PseudoLRU)
 *   - ICachePrefetchPipe (S0/S1 5-state FSM/S2 + softPrefetch)
 *   - ICacheWayLookup (32-entry circular queue)
 *   - ICacheMainPipe  (S0/S1/S2 + 1-cycle registered MSHR bypass + parity check)
 *   - ICacheMissUnit  (4 Fetch MSHRs + 10 Prefetch MSHRs + FIFOReg + 2-beat 256b TileLink D)
 *   - ICacheCtrlUnit  (TileLink RegMapper Queue1 + ECC control/inject FSM)
 */
class ICache {
public:
    static constexpr size_t TotalSize = 64 * 1024;
    static constexpr size_t Ways = 4;
    static constexpr size_t Sets = 256;
    static constexpr size_t InterleavedBanks = 2;
    static constexpr size_t InterleavedSets = Sets / InterleavedBanks; // 128
    static constexpr size_t DataBanks = 8;
    static constexpr size_t BlockSize = 64;
    static constexpr size_t WayLookupSize = 32;
    static constexpr size_t NumFetchMshr = 4;
    static constexpr size_t NumPrefetchMshr = 10;
    static constexpr size_t NumAllMshr = 14;

    using WayLookupPtr = CircularQueuePtr<WayLookupSize>;
    using PrioFifoPtr  = CircularQueuePtr<NumPrefetchMshr>;

    // Legacy structs preserved for standalone unit tests & kmhv3_cpu
    struct TagEntry {
        uint64_t tag = 0;
        bool valid = false;
    };

    struct CacheLine {
        std::array<uint8_t, BlockSize> data{};
        uint64_t refill_cycle = 0;
    };

    // Internal RTL structs
    struct MetaSramCell {
        uint64_t phyTag = 0;      // 36 bits
        uint32_t maybeRvcMap = 0; // 32 bits
        uint8_t code = 0;         // 1-bit parity
    };

    struct DataSramCell {
        uint64_t data = 0;        // 64 bits
        uint8_t code = 0;         // 1-bit parity
    };

    struct MetaInfo {
        uint8_t waymask = 0;
        uint32_t maybeRvcMap = 0;
        uint8_t metaCodes = 0;
    };

    struct WayLookupEntry {
        std::array<uint8_t, 2> vSetIdx{0, 0};
        std::array<uint8_t, 2> waymask{0, 0};
        uint64_t pTag = 0;
        std::array<uint32_t, 2> maybeRvcMap{0, 0};
        std::array<uint8_t, 2> metaCodes{0, 0};
        bool isMmio = false;
        uint8_t itlbPbmt = 0;
    };

    struct WayLookupExcpEntry {
        ExceptionType itlbException{};
        uint64_t gpAddr = 0;
        bool isForVSnonLeafPTE = false;
    };

    struct MissResp {
        bool valid = false;
        uint64_t blkPAddr = 0; // 42 bits (PAddrBits - 6)
        uint8_t vSetIdx = 0;
        uint8_t waymask = 0;
        std::array<uint64_t, DataBanks> data{};
        uint32_t maybeRvcMap = 0;
        bool corrupt = false;
        bool denied = false;
    };

    struct MshrReg {
        bool valid = false;
        bool flush = false;
        bool fencei = false;
        bool issue = false;
        uint64_t blkPAddr = 0;
        uint8_t vSetIdx = 0;
        uint8_t way = 0;
    };

private:
    bool in_reset = true;
    bool ctrl_ready = true;

    // Legacy Tag & Data SRAMs for standalone unit tests
    SRAMTemplate<TagEntry, Sets, Ways> tag_array;
    SRAMTemplate<CacheLine, Sets, Ways> data_array;
    std::array<size_t, Sets> repl_way{};

    // -------------------------------------------------------------------------
    // 1. ICacheCtrlUnit state
    // -------------------------------------------------------------------------
    bool ctrl_q_full_q = false, ctrl_q_full_d = false;
    bool ctrl_q_read_q = false, ctrl_q_read_d = false;
    uint8_t ctrl_q_index_q = 0, ctrl_q_index_d = 0;
    uint64_t ctrl_q_data_q = 0, ctrl_q_data_d = 0;
    uint8_t ctrl_q_mask_q = 0, ctrl_q_mask_d = 0;
    uint8_t ctrl_q_source_q = 0, ctrl_q_source_d = 0;
    uint8_t ctrl_q_size_q = 0, ctrl_q_size_d = 0;

    bool ecc_enable_q = true, ecc_enable_d = true;
    uint8_t ecc_itarget_q = 0, ecc_itarget_d = 0;
    uint8_t ecc_istatus_q = 0, ecc_istatus_d = 0;
    uint8_t ecc_ierror_q = 0, ecc_ierror_d = 0;
    uint64_t ecc_iaddr_q = 0, ecc_iaddr_d = 0;
    uint8_t ctrl_iwaymask_q = 0, ctrl_iwaymask_d = 0;
    uint8_t ctrl_istate_q = 0, ctrl_istate_d = 0;

    // -------------------------------------------------------------------------
    // 2. ICacheMetaArray state (2 interleaved banks x 128 sets x 4 ways)
    // -------------------------------------------------------------------------
    bool meta_rst_state_q = true, meta_rst_state_d = true;
    uint8_t meta_rst_set_q = 0, meta_rst_set_d = 0;
    std::array<std::array<std::array<MetaSramCell, Ways>, InterleavedSets>, InterleavedBanks> meta_sram{};
    std::array<std::array<uint8_t, InterleavedSets>, InterleavedBanks> meta_valid_q{};
    std::array<std::array<uint8_t, InterleavedSets>, InterleavedBanks> meta_valid_d{};
    std::array<std::array<MetaSramCell, Ways>, InterleavedBanks> meta_rdata_q{}, meta_rdata_d{};
    std::array<uint8_t, InterleavedBanks> meta_rset_q{0, 0}, meta_rset_d{0, 0};
    uint8_t meta_r1_rot_q = 0, meta_r1_rot_d = 0; // 0 or 1
    bool meta_wen_d = false;
    uint8_t meta_wbank_d = 0;
    uint8_t meta_wset_d = 0;
    uint8_t meta_wwaymask_d = 0;
    MetaSramCell meta_wentry_d{};

    // -------------------------------------------------------------------------
    // 3. ICacheDataArray state (8 banks x 256 sets x 4 ways)
    // -------------------------------------------------------------------------
    bool data_rst_state_q = true, data_rst_state_d = true;
    uint8_t data_rst_set_q = 0, data_rst_set_d = 0;
    std::array<std::array<std::array<DataSramCell, Ways>, Sets>, DataBanks> data_sram{};
    std::array<std::array<DataSramCell, Ways>, DataBanks> data_rdata_q{}, data_rdata_d{};
    std::array<std::array<uint8_t, DataBanks>, 2> data_r1_waymask_q{}, data_r1_waymask_d{};
    bool data_wen_d = false;
    uint8_t data_wset_d = 0;
    uint8_t data_wwaymask_d = 0;
    std::array<DataSramCell, DataBanks> data_wentries_d{};

    // -------------------------------------------------------------------------
    // 4. ICacheReplacer state (2 interleaved banks x 128 sets x 3-bit PLRU)
    // -------------------------------------------------------------------------
    std::array<std::array<uint8_t, InterleavedSets>, InterleavedBanks> repl_state_q{};
    std::array<std::array<uint8_t, InterleavedSets>, InterleavedBanks> repl_state_d{};
    bool repl_victim_valid_q = false, repl_victim_valid_d = false;
    uint8_t repl_victim_vset_q = 0, repl_victim_vset_d = 0;
    uint8_t repl_victim_way_q = 0, repl_victim_way_d = 0;

    // -------------------------------------------------------------------------
    // 5. SoftPrefetch latch
    // -------------------------------------------------------------------------
    bool soft_pf_valid_q = false, soft_pf_valid_d = false;
    PrefetchReqBundle soft_pf_req_q{}, soft_pf_req_d{};

    // -------------------------------------------------------------------------
    // 6. ICachePrefetchPipe state
    // -------------------------------------------------------------------------
    static constexpr uint8_t PF_S1_Idle       = 0;
    static constexpr uint8_t PF_S1_ItlbResend = 1;
    static constexpr uint8_t PF_S1_MetaResend = 2;
    static constexpr uint8_t PF_S1_EnqWay     = 3;
    static constexpr uint8_t PF_S1_EnterS2    = 4;

    bool pf_s1_valid_q = false, pf_s1_valid_d = false;
    std::array<PrefetchReqBundle, 2> pf_s1_req_q{}, pf_s1_req_d{};
    bool pf_s1_isSoft_q = false, pf_s1_isSoft_d = false;
    FtqPtr pf_s1_ftqIdx_q{}, pf_s1_ftqIdx_d{};
    ExceptionType pf_s1_backExcp_q{}, pf_s1_backExcp_d{};
    uint8_t pf_s1_twoCase_q = 0, pf_s1_twoCase_d = 0;
    std::array<uint64_t, 2> pf_s1_metaVAddr_q{0, 0}, pf_s1_metaVAddr_d{0, 0};
    std::array<uint8_t, 2> pf_s1_metaSetIdx_q{0, 0}, pf_s1_metaSetIdx_d{0, 0};
    bool pf_s1_doubleLine_q = false, pf_s1_doubleLine_d = false;
    uint8_t pf_s1_state_q = PF_S1_Idle, pf_s1_state_d = PF_S1_Idle;
    bool pf_s0_fire_next_q = false, pf_s0_fire_next_d = false;
    bool pf_s1_meta_resend_next_q = false, pf_s1_meta_resend_next_d = false;
    bool pf_s1_waitItlb_q = false, pf_s1_waitItlb_d = false;
    bool pf_tlb_latch_q = false, pf_tlb_latch_d = false;

    uint64_t pf_hold_pTag_q = 0, pf_hold_pTag_d = 0;
    ExceptionType pf_hold_excp_q{}, pf_hold_excp_d{};
    uint8_t pf_hold_pbmt_q = 0, pf_hold_pbmt_d = 0;
    std::array<uint64_t, 2> pf_hold_gpAddr_q{0, 0}, pf_hold_gpAddr_d{0, 0};
    bool pf_hold_vsNonLeaf_q = false, pf_hold_vsNonLeaf_d = false;
    std::array<MetaInfo, 2> pf_s1_metaReg_q{}, pf_s1_metaReg_d{};

    bool pf_s2_valid_q = false, pf_s2_valid_d = false;
    bool pf_s2_isSoft_q = false, pf_s2_isSoft_d = false;
    bool pf_s2_doubleLine_q = false, pf_s2_doubleLine_d = false;
    uint64_t pf_s2_pTag_q = 0, pf_s2_pTag_d = 0;
    ExceptionType pf_s2_excp_q{}, pf_s2_excp_d{};
    bool pf_s2_isMmio_q = false, pf_s2_isMmio_d = false;
    std::array<bool, 2> pf_s2_sramHits_q{false, false}, pf_s2_sramHits_d{false, false};
    std::array<uint64_t, 2> pf_s2_metaVAddr_q{0, 0}, pf_s2_metaVAddr_d{0, 0};
    std::array<uint8_t, 2> pf_s2_metaSetIdx_q{0, 0}, pf_s2_metaSetIdx_d{0, 0};
    std::array<bool, 2> pf_s2_mshrHits_q{false, false}, pf_s2_mshrHits_d{false, false};
    std::array<bool, 2> pf_s2_hasSend_q{false, false}, pf_s2_hasSend_d{false, false};

    // -------------------------------------------------------------------------
    // 7. ICacheWayLookup state (32 entries)
    // -------------------------------------------------------------------------
    std::array<WayLookupEntry, WayLookupSize> wl_entries_q{}, wl_entries_d{};
    WayLookupPtr wl_readPtr_q{}, wl_readPtr_d{};
    WayLookupPtr wl_writePtr_q{}, wl_writePtr_d{};
    FtqPtr wl_tailFtqIdx_q{}, wl_tailFtqIdx_d{};
    bool wl_excpValid_q = false, wl_excpValid_d = false;
    WayLookupExcpEntry wl_excpBits_q{}, wl_excpBits_d{};
    WayLookupPtr wl_excpPtr_q{}, wl_excpPtr_d{};

    // -------------------------------------------------------------------------
    // 8. ICacheMainPipe state
    // -------------------------------------------------------------------------
    bool mp_s1_valid_q = false, mp_s1_valid_d = false;
    std::array<FtqFetchRequest, 2> mp_s1_req_q{}, mp_s1_req_d{};
    std::array<WayLookupEntry, 2> mp_s1_wl_q{}, mp_s1_wl_d{};
    std::array<WayLookupExcpEntry, 2> mp_s1_excp_q{}, mp_s1_excp_d{};
    bool mp_s0_fire_next_q = false, mp_s0_fire_next_d = false;

    std::array<std::array<bool, 2>, 2> mp_s1_mshrValidReg_q{}, mp_s1_mshrValidReg_d{};
    std::array<uint8_t, 2> mp_s1_bankMshrValidReg_q{0, 0}, mp_s1_bankMshrValidReg_d{0, 0};
    std::array<uint64_t, DataBanks> mp_s1_mshrDatasReg_q{}, mp_s1_mshrDatasReg_d{};
    uint32_t mp_s1_mshrRvcReg_q = 0, mp_s1_mshrRvcReg_d = 0;

    std::array<std::array<bool, 2>, 2> mp_hold_hits_q{}, mp_hold_hits_d{};
    std::array<std::array<uint64_t, DataBanks>, 2> mp_hold_data_q{}, mp_hold_data_d{};
    std::array<uint32_t, 2> mp_hold_rvc_q{0, 0}, mp_hold_rvc_d{0, 0};
    std::array<std::array<bool, 2>, 2> mp_tl_corrupt_q{}, mp_tl_corrupt_d{};
    std::array<std::array<bool, 2>, 2> mp_tl_denied_q{}, mp_tl_denied_d{};
    std::array<bool, 4> mp_s1_hasSend_q{}, mp_s1_hasSend_d{};

    bool mp_s2_valid_q = false, mp_s2_valid_d = false;
    bool mp_s1_fire_next_q = false, mp_s1_fire_next_d = false;
    std::array<WayLookupEntry, 2> mp_s2_wl_q{}, mp_s2_wl_d{};
    uint64_t mp_s2_pTag_q = 0, mp_s2_pTag_d = 0;
    std::array<std::array<uint8_t, 2>, 2> mp_s2_wayMask_q{}, mp_s2_wayMask_d{};
    std::array<std::array<uint64_t, 2>, 2> mp_s2_vAddr_q{}, mp_s2_vAddr_d{};
    std::array<std::array<uint64_t, DataBanks>, 2> mp_s2_sramDatas_q{}, mp_s2_sramDatas_d{};
    std::array<uint8_t, 2> mp_s2_sramCodes_q{0, 0}, mp_s2_sramCodes_d{0, 0};
    std::array<uint8_t, 2> mp_s2_offset_q{0, 0}, mp_s2_offset_d{0, 0};
    std::array<uint8_t, 2> mp_s2_bankSramValid_q{0, 0}, mp_s2_bankSramValid_d{0, 0};
    std::array<std::array<bool, 2>, 2> mp_s2_sramHits_q{}, mp_s2_sramHits_d{};
    std::array<bool, 2> mp_s2_isCross_q{false, false}, mp_s2_isCross_d{false, false};
    std::array<uint8_t, 2> mp_s2_endPos_q{0, 0}, mp_s2_endPos_d{0, 0};

    // ICacheImp RegNextWithEnable(mainPipe.io.error)
    bool ic_err_valid_q = false, ic_err_valid_d = false;
    uint64_t ic_err_paddr_q = 0, ic_err_paddr_d = 0;
    bool ic_err_tag_q = false, ic_err_tag_d = false;
    bool ic_err_data_q = false, ic_err_data_d = false;

    // -------------------------------------------------------------------------
    // 9. ICacheMissUnit state
    // -------------------------------------------------------------------------
    std::array<MshrReg, NumAllMshr> mshrs_q{}, mshrs_d{};
    std::array<uint8_t, NumPrefetchMshr> prio_fifo_q{}, prio_fifo_d{};
    PrioFifoPtr prio_enq_q{}, prio_enq_d{};
    PrioFifoPtr prio_deq_q{}, prio_deq_d{};

    uint8_t mu_beatCnt_q = 0, mu_beatCnt_d = 0;
    std::array<uint64_t, DataBanks> mu_respData_q{}, mu_respData_d{};
    bool mu_lastFireNext_q = false, mu_lastFireNext_d = false;
    uint8_t mu_idNext_q = 0, mu_idNext_d = 0;
    bool mu_corrupt_q = false, mu_corrupt_d = false;
    bool mu_denied_q = false, mu_denied_d = false;
    uint64_t mu_info_blkPAddr_q = 0, mu_info_blkPAddr_d = 0;
    uint8_t mu_info_vSetIdx_q = 0, mu_info_vSetIdx_d = 0;
    uint8_t mu_info_way_q = 0, mu_info_way_d = 0;

    // Cached current-cycle outputs
    ICacheToIfuOut cur_to_ifu{};
    ItlbReqBundle cur_itlb_req{};
    bool cur_itlb_flush_pipe = false;
    bool cur_to_pf_ready = false;
    bool cur_to_mp_ready = false;
    bool cur_real_two_fetch = false;
    bool cur_wfi_safe = true;
    MissResp cur_miss_resp{};

    // Saved intermediate wires between Phase 1 (toIfu.req) and Phase 2 (after Ifu.ready)
    bool p1_mp_s1_flush = false;
    bool p1_mp_s1_fetchFinish = false;
    bool p1_mp_miss_valid = false;
    uint64_t p1_mp_miss_blk = 0;
    uint8_t p1_mp_miss_vset = 0;
    uint8_t p1_mp_miss_chosen = 0;

    bool p1_pf_miss_valid = false;
    uint64_t p1_pf_miss_blk = 0;
    uint8_t p1_pf_miss_vset = 0;
    uint8_t p1_pf_miss_chosen = 0;

    bool p1_pf_meta_valid = false;
    bool p1_pf_meta_double = false;
    std::array<uint8_t, 2> p1_pf_meta_vset{0, 0};
    bool p1_csr_pf_enable = false;
    bool p1_itlb_miss = false;
    uint64_t p1_pf_s1_pTag = 0;
    ExceptionType p1_pf_s1_excpOut{};
    bool p1_pf_s1_isMmio = false;
    std::array<bool, 2> p1_pf_s1_sramHits{false, false};

public:
    ICache();
    ~ICache() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Phase 1: evaluate CtrlUnit, Meta/Data read responses, MissUnit resp, WayLookup,
    // PrefetchPipe (producing ITLB req), and MainPipe S1/S2 (producing toIfu.req.valid/bits/corrupt).
    void evalPhase1(FrontendPortIO& io,
                    ITLB& itlb,
                    const TlbCsrState& delayed_tlb_csr,
                    bool redirect_flush,
                    const BpuFlushInfo& bpu_flush,
                    bool ftq_to_pf_valid,
                    const FtqToPrefetchBundle& ftq_to_pf_bits,
                    bool ftq_to_mp_valid,
                    const FtqToMainPipeBundle& ftq_to_mp_bits,
                    bool csr_pf_enable,
                    bool fencei,
                    bool wfi_req);

    // Phase 2: given ifu_req_ready, finalize MainPipe S1/S0, MissUnit TileLink A/D, Replacer,
    // WayLookup pointers, and Meta/Data SRAM reads/writes.
    void evalPhase2(FrontendPortIO& io,
                    bool ifu_req_ready,
                    bool redirect_flush,
                    const BpuFlushInfo& bpu_flush,
                    bool ftq_to_pf_valid,
                    const FtqToPrefetchBundle& ftq_to_pf_bits,
                    bool ftq_to_mp_valid,
                    const FtqToMainPipeBundle& ftq_to_mp_bits,
                    bool fencei,
                    bool wfi_req);

    [[nodiscard]] const ICacheToIfuOut& getToIfu() const noexcept { return cur_to_ifu; }
    [[nodiscard]] const ItlbReqBundle& getItlbReq() const noexcept { return cur_itlb_req; }
    [[nodiscard]] bool getItlbFlushPipe() const noexcept { return cur_itlb_flush_pipe; }
    [[nodiscard]] bool getToPrefetchReady() const noexcept { return cur_to_pf_ready; }
    [[nodiscard]] bool getToMainPipeReady() const noexcept { return cur_to_mp_ready; }
    [[nodiscard]] bool getRealTwoFetchValid() const noexcept { return cur_real_two_fetch; }
    [[nodiscard]] bool getWfiSafe() const noexcept { return cur_wfi_safe; }
    [[nodiscard]] bool getErrorValid() const noexcept { return ic_err_valid_q; }
    [[nodiscard]] uint64_t getErrorBits() const noexcept {
        // L1BusErrorUnitInfo: ecc_error = valid && report_to_beu; here return paddr or 1 bit
        return ic_err_paddr_q;
    }
    [[nodiscard]] bool isCtrlReady() const noexcept { return ctrl_ready; }

    // Legacy standalone methods
    bool lookup(uint64_t paddr, CacheLine& out_line);
    void refill(uint64_t paddr, const CacheLine& in_line);
    void invalidate();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::ICache;
}

#endif // __CPU_KMHV3_FRONTEND_ICACHE_HH__
