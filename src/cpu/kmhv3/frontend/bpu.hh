#ifndef __CPU_KMHV3_FRONTEND_BPU_HH__
#define __CPU_KMHV3_FRONTEND_BPU_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/frontend/bpu_s3_predictors.hh"
#include "cpu/kmhv3/primitives/reg.hh"
#include "cpu/kmhv3/primitives/sram_template.hh"

namespace gem5::kmhv3 {

struct BpuCtrlState {
    bool ubtbEnable = false;
    bool abtbEnable = false;
    bool mbtbEnable = false;
    bool tageEnable = false;
    bool scEnable = false;
    bool ittageEnable = false;
};

class BPU {
public:
    static constexpr size_t BpuResetCycles = 512;
    static constexpr size_t MicroBTBEntries = 32;
    static constexpr size_t MainBTBEntries = 8192;
    static constexpr size_t MainBTBWays = 4;
    static constexpr size_t MainBTBAlignBanks = 2;
    static constexpr size_t MainBTBInternalBanks = 4;
    static constexpr size_t MainBTBBanks = MainBTBAlignBanks * MainBTBInternalBanks;
    static constexpr size_t MainBTBSets = MainBTBEntries / (MainBTBWays * MainBTBBanks);
    static constexpr size_t MainBTBReplacerSets = 256;

    static constexpr size_t TageTableCount = 4;
    static constexpr std::array<size_t, 4> TageHistLengths = {6, 9, 17, 31};

    static constexpr size_t RasCommitStackSize = 16;
    static constexpr size_t RasSpecQueueSize = 32;

    struct BranchPrediction {
        bool taken = false;
        uint64_t target = 0;
        uint64_t pc = 0;
        bool is_jal = false;
        bool is_jalr = false;
        bool is_call = false;
        bool is_ret = false;
        uint8_t tage_table_hit = 0;
    };

    struct MicroBTBEntry {
        uint32_t tag = 0;
        uint64_t cfi_pc = 0;
        uint64_t target = 0;
        uint8_t useful_cnt = 0;
    };

    struct BTBEntry {
        uint64_t tag = 0;
        uint64_t target = 0;
        uint8_t position = 0;
        bool valid = false;
        bool is_rvc = false;
        bool is_jal = false;
        bool is_ret = false;
        int8_t ctr = 0;
    };

    struct TageEntry {
        uint32_t tag = 0;
        int8_t ctr = 0;
        uint8_t useful = 0;
    };

private:
    // Legacy standalone state (kept for top/kmhv3_cpu.cc compatibility)
    bool in_reset = true;
    size_t reset_scan_idx = 0;
    uint64_t ghr = 0;
    std::array<MicroBTBEntry, MicroBTBEntries> ubtb_entries{};
    std::array<uint8_t, MicroBTBEntries> ubtb_lru{};
    std::array<SRAMTemplate<BTBEntry, MainBTBSets, MainBTBWays>, MainBTBBanks> btb_banks{};
    std::array<std::array<std::array<uint8_t, MainBTBWays>, MainBTBReplacerSets>, MainBTBAlignBanks> mbtb_lru{};
    std::array<std::vector<TageEntry>, TageTableCount> tage_tables{};
    std::array<uint64_t, RasCommitStackSize> ras_commit_stack{};
    size_t ras_commit_sp = 0;
    std::array<uint64_t, RasSpecQueueSize> ras_spec_queue{};
    std::array<size_t, RasSpecQueueSize> ras_spec_nos{};
    size_t ras_tosw = 0;
    size_t ras_tosr = RasSpecQueueSize - 1;
    size_t ras_bos = 0;

    // -------------------------------------------------------------------------
    // 1:1 Cycle-Exact RTL Bpu Submodules & Pipeline Registers (Bpu.scala)
    // -------------------------------------------------------------------------
    FallThroughPredictor fallThrough{};
    PhrPredictor phr{};
    CommonHRPredictor commonHR{};
    RasPredictor ras{};
    MicroRasPredictor uras{};
    MicroBtbPredictor ubtb{};
    AheadBtbPredictor abtb{};
    MicroTagePredictor utage{};
    MainBtbPredictor mbtb{};
    TagePredictor tage{};
    ScPredictor sc{};
    IttagePredictor ittage{};

    DelayN<BpuCtrlState, 2> ctrlDelay{};

    // Reset synchronizers & SRAM reset scan counter
    bool reset_d1_q = true;
    bool reset_d2_q = true;
    uint64_t resetVector_in = 0x10000000ULL;
    bool sramResetDone_q = false, sramResetDone_d = false;

    // Pipeline valid & PC registers
    bool s1_valid_q = false, s1_valid_d = false;
    bool s2_valid_q = false, s2_valid_d = false;
    bool s3_valid_q = false, s3_valid_d = false;

    uint64_t s0_startPcReg_q = 0, s0_startPcReg_d = 0;
    uint64_t s1_startPc_q = 0, s1_startPc_d = 0;
    uint64_t s2_startPc_q = 0, s2_startPc_d = 0;
    uint64_t s3_startPc_q = 0, s3_startPc_d = 0;

    // Inter-stage metadata & prediction registers
    AheadBtbMetaBundle s2_abtbMeta_q{}, s2_abtbMeta_d{};
    AheadBtbMetaBundle s3_abtbMeta_q{}, s3_abtbMeta_d{};
    MicroTageMetaBundle s2_utageMeta_q{}, s2_utageMeta_d{};
    MicroTageMetaBundle s3_utageMeta_q{}, s3_utageMeta_d{};

    BpuPred s2_s1Pred_q{}, s2_s1Pred_d{};
    BpuPred s3_s1Pred_q{}, s3_s1Pred_d{};

    BpuPred s2_fallThrough_q{}, s2_fallThrough_d{};
    BpuPred s3_fallThrough_q{}, s3_fallThrough_d{};

    PhrMeta s2_phrMeta_q{}, s2_phrMeta_d{};
    PhrMeta s3_phrMeta_q{}, s3_phrMeta_d{};

    FtqPtr s2_ftqPtr_q{}, s2_ftqPtr_d{};
    FtqPtr s3_ftqPtr_q{}, s3_ftqPtr_d{};

    std::array<Valid<BpuPred>, 8> s3_mbtbResult_q{}, s3_mbtbResult_d{};
    std::array<Valid<bool>, 8> s3_tagePred_q{}, s3_tagePred_d{};
    std::array<bool, 8> s3_scUsed_q{}, s3_scUsed_d{};
    std::array<bool, 8> s3_scTaken_q{}, s3_scTaken_d{};
    std::array<bool, 8> s3_jumpTaken_q{}, s3_jumpTaken_d{};
    std::array<bool, 8> s3_isBr_q{}, s3_isBr_d{};

    std::array<std::array<MainBtbMetaEntry, 4>, 2> s3_mbtbMeta_q{}, s3_mbtbMeta_d{};
    std::array<TageMetaEntry, 8> s3_tageMeta_q{}, s3_tageMeta_d{};

    // Current-cycle combinational outputs to FTQ
    bool cur_pred_valid = false;
    BpuPredictionBundle cur_pred_bits{};
    FtqPtr cur_s3_ftq_ptr{};
    bool cur_meta_valid = false;
    BpuRedirectMeta cur_redir_meta{};
    BpuResolveMeta cur_resolve_meta{};
    BpuCommitMeta cur_commit_meta{};
    bool cur_train_ready = true;
    FrontendTopDownBundle cur_topdown{};

public:
    BPU();
    ~BPU() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Full 1:1 RTL BPU combinational evaluation & posedge with reset tracking
    void evalPipeline(uint64_t reset_vector_byte,
                      const BpuCtrlState& ctrl_in,
                      bool pred_ready,
                      const FtqPtr& bpu_ptr,
                      bool redirect_valid,
                      const BpuRedirectBundle& redirect_bits,
                      bool train_valid,
                      const BpuTrainBundle& train_bits,
                      bool commit_valid,
                      const BpuCommitBundle& commit_bits) noexcept;
    void posedgeWithReset(bool rst, uint64_t reset_vector_byte) noexcept;

    [[nodiscard]] bool getPredValid() const noexcept { return cur_pred_valid; }
    [[nodiscard]] const BpuPredictionBundle& getPredBits() const noexcept { return cur_pred_bits; }
    [[nodiscard]] FtqPtr getS3FtqPtr() const noexcept { return cur_s3_ftq_ptr; }
    [[nodiscard]] bool getMetaValid() const noexcept { return cur_meta_valid; }
    [[nodiscard]] const BpuRedirectMeta& getRedirectMeta() const noexcept { return cur_redir_meta; }
    [[nodiscard]] const BpuResolveMeta& getResolveMeta() const noexcept { return cur_resolve_meta; }
    [[nodiscard]] const BpuCommitMeta& getCommitMeta() const noexcept { return cur_commit_meta; }
    [[nodiscard]] bool getTrainReady() const noexcept { return cur_train_ready; }
    [[nodiscard]] const FrontendTopDownBundle& getTopdown() const noexcept { return cur_topdown; }

    // Legacy standalone API
    [[nodiscard]] bool isReady() const noexcept { return !in_reset && (reset_scan_idx >= BpuResetCycles); }

    BranchPrediction predict(uint64_t pc);
    BranchPrediction predictUbtb(uint64_t start_pc);
    void updateUbtb(uint64_t start_pc, bool taken, uint64_t cfi_pc, uint64_t target);
    uint8_t evalRedirectS3Penalty(uint64_t target_pc);
    [[nodiscard]] uint64_t peekRAS() const noexcept;
    BranchPrediction predictBlock(uint64_t start_pc);
    void update(uint64_t pc, bool taken, uint64_t target, bool mispredict, bool is_call, bool is_ret,
                bool is_jal = false, uint64_t ret_addr = 0, uint64_t meta_tosw = 0, uint64_t start_pc = 0);
    void commitRAS(bool is_call, bool is_ret, uint64_t ret_addr, uint64_t meta_tosw);

    [[nodiscard]] size_t getTosw() const noexcept { return ras_tosw; }
    [[nodiscard]] size_t getTosr() const noexcept { return ras_tosr; }
    void restoreRas(size_t tosw, size_t tosr) noexcept {
        ras_tosw = tosw;
        ras_tosr = tosr;
    }
    [[nodiscard]] size_t getSpecSP() const noexcept { return ras_tosw; }
    void setSpecSP(size_t sp) noexcept { ras_tosw = sp; }
    void pushRAS(uint64_t return_addr);
    uint64_t popRAS();
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::BPU;
}

#endif // __CPU_KMHV3_FRONTEND_BPU_HH__
