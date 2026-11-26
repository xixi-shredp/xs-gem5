// 1:1 Cycle-Exact Chisel-to-C++ Vector Scheduler/DataPath/EXU Region
// Mirrors rtl/src/main/scala/xiangshan/backend/Region.scala (VecScheduler / Region_2.sv)
#ifndef __CPU_KMHV3_BACKEND_VEC_REGION_HH__
#define __CPU_KMHV3_BACKEND_VEC_REGION_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/datapath.hh"
#include "cpu/kmhv3/backend/exu_block.hh"
#include "cpu/kmhv3/backend/issue_queue.hh"
#include "cpu/kmhv3/common/bundles.hh"

namespace gem5::kmhv3 {

class VecRegion : public XSModule {
public:
    static constexpr size_t VfPregCount = DefaultConfigParams::VfPhyRegs; // 128
    static constexpr size_t V0PregCount = DefaultConfigParams::V0PhyRegs; // 22
    static constexpr size_t VlPregCount = DefaultConfigParams::VlPhyRegs; // 32

    using VecIQ = IssueQueue<16, 2, 2, 12, 1>;

    struct VecOg1Entry {
        bool valid = false;
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuType = 0;
        std::array<uint8_t, 4> dataSources{0, 0, 0, 0};
        uint8_t pdestVl = 0;
        bool vlWen = false;
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    struct VecOg2Entry {
        bool valid = false;
        DynInstUop uop{};
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuType = 0;
        std::array<uint8_t, 4> dataSources{0, 0, 0, 0};
        uint8_t pdestVl = 0;
        bool vlWen = false;
        std::array<Vec128, 3> vfData{};
        Vec128 v0Data{};
        uint8_t vlData = 0;
        std::array<uint8_t, 3> loadDependency{0, 0, 0};
    };

    struct VecPipePayload {
        ExuInputBundle exuIn{};
        uint64_t src1Hi = 0;
        BackendDispatchUop disp{};
        bool hasDisp = false;
        uint64_t fuTypeOH = 0;
        uint8_t pdestVl = 0;
        bool vlWen = false;
    };

    // 1:1 VldMergeUnit.sv (1-cycle wbReg + VldMgu + ByteMaskTailGen + MaskExtractor)
    struct VldMguLatch {
        bool vma = false;
        bool vta = false;
        uint8_t vsew = 0;
        bool vm = false;
        uint8_t vstart = 0;
        uint64_t vmask_lo = 0;
        uint64_t vmask_hi = 0;
        uint8_t vl = 0;
        uint8_t veew = 0;
        uint8_t vdIdxInField = 0;
        bool isIndexed = false;
        bool isMasked = false;
        uint8_t pdest = 0;
        uint8_t pdestVl = 0;
        bool vecWen = false;
        Vec128 vecData{};
        bool v0Wen = false;
        bool vlWen = false;
        uint8_t vlData = 0;
    };

    struct VldMergeUnit {
        Reg<bool> valid_reg{false};
        RegEnable<VldMguLatch> bits_reg{};

        bool out_valid = false;
        uint8_t out_pdest = 0;
        uint8_t out_pdestVl = 0;
        bool out_vecWen = false;
        Vec128 out_vecData{};
        bool out_v0Wen = false;
        Vec128 out_v0Data{};
        bool out_vlWen = false;
        uint8_t out_vlData = 0;

        void reset() {
            valid_reg.reset();
            bits_reg.reset();
            out_valid = false;
            out_vecWen = false;
            out_v0Wen = false;
            out_vlWen = false;
        }
        void posedge() {
            valid_reg.posedge();
            bits_reg.posedge();
        }
        void evalComb(const VecMemWritebackBundle& wb, uint8_t csrVstart,
                      const Valid<BackendRedirect>& flush);
    };

private:
    bool in_reset = true;
    bool vec_ready = true;
    bool active_q_ = true;
    bool eval_dirty_ = false;
    bool idle_skipped_comb_ = false;
    bool outputs_clean_ = false;

    [[nodiscard]] bool computeActiveQ() const noexcept;
    [[nodiscard]] bool hasActiveInputs() const noexcept;

    std::array<VecIQ, 4> iqs_vec{};
    VfPregFile vfRegFile{};
    V0PregFile v0RegFile{};
    VlPregFile vlRegFile{};

    // 1-cycle DataPath_2.sv write-port registers (REG_0..5, REG_10..13, REG_14..17)
    std::array<Reg<VfPregFile::WritePort>, 6> vfWbDelay_regs{};
    std::array<Reg<V0PregFile::WritePort>, 4> v0WbDelay_regs{};
    std::array<Reg<VlPregFile::WritePort>, 4> vlWbDelay_regs{};

    // 1-cycle flushCopyReg (Region.scala:163) + 1-cycle s1/s2_flush_next (DataPath_2 / Og2ForVector)
    Reg<bool> flushCopyValid_reg{false};
    RegEnable<BackendRedirect> flushCopyBits_reg{};
    Reg<bool> flushCopyDelayValid_reg{false};
    RegEnable<BackendRedirect> flushCopyDelayBits_reg{};

    // OG0 -> OG1 (DataPath_2) + OG1 -> OG2 (Og2ForVector)
    std::array<Reg<VecOg1Entry>, 4> vecOg1_regs{};
    std::array<Reg<VecOg2Entry>, 4> vecOg2_regs{};

    // OG2 -> E0 (pipeToVFEX0..1) and OG2 -> S0 (toMem_0..1_0_valid_REG)
    std::array<NewPipelineConnect<VecPipePayload>, 2> pipeToVFEX{};
    std::array<Reg<bool>, 2> toMemVecValid_regs{Reg<bool>(false), Reg<bool>(false)};
    std::array<RegEnable<VecMemIssueBundle>, 2> toMemVecBits_regs{};

    std::array<VIAluFu, 2> vialuFus{};
    std::array<VldMergeUnit, 2> vldMgus{};

    // 1-cycle cross-region VFEX0 -> IntRegion move register
    Reg<bool> vfToIntValid_reg{false};
    RegEnable<ExuOutputBundle> vfToIntBits_reg{};

public:
    Valid<RedirectBundle> io_flush{}; // legacy compatibility
    Valid<BackendRedirect> io_toIssueBlock_flush{};
    Valid<BackendRedirect> io_toExuBlock_flush{};
    std::array<LoadCancelBundle, 3> io_ldCancel{};

    LqPtr io_lqDeqPtr{};
    uint8_t io_sqDeqPtr_value = 0;
    uint8_t io_frm = 0;
    uint8_t io_vxrm = 0;
    uint64_t io_vstart = 0;
    uint8_t io_diffVlRat_0 = 0;

    // 8-channel Dispatch -> VecRegion IssueBlocks
    std::array<bool, 8> io_fromDispatch_valid{};
    std::array<BackendDispatchUop, 8> io_fromDispatch_bits{};
    std::array<bool, 8> io_fromDispatch_ready{};
    bool io_useDispatchPorts = false;
    bool io_requireMemFeedback = false;

    // Cross-region writebacks & vlWriteBackInfo from IntRegion / FpRegion
    VlPregFile::WritePort io_fromIntVlWb{};
    Valid<ExuOutputBundle> io_fromIntI2VWb{};
    Valid<ExuOutputBundle> io_fromFpF2VWb{};
    bool io_vlFromIntIsZero = false;
    bool io_vlFromIntIsVlmax = false;

    // Vector LSU <-> VecRegion (S0 issue, Sn feedback, WbDataPath_2 full writeback + legacy port)
    std::array<VecMemIssueBundle, 2> io_toMemVecExu{};
    std::array<bool, 2> io_toMemVecExuReady{true, true};
    std::array<VecMemIqFeedbackBundle, 2> io_vstuIqFeedback{};
    std::array<VecMemWritebackBundle, 2> io_fromMemVecWbFull{};
    std::array<BackendMemWritebackPort, 2> io_fromVecMemWb{};

    // Writeback ports & CtrlBlock / Dispatch outputs
    std::array<VfPregFile::WritePort, 6> io_toVfPreg{};
    std::array<V0PregFile::WritePort, 4> io_toV0Preg{};
    std::array<VlPregFile::WritePort, 4> io_toVlPreg{};

    Valid<ExuOutputBundle> io_toIntWb{};
    std::array<Valid<ExuOutputBundle>, 2> io_toFpWb{};

    Valid<uint64_t> io_vsetVType{};
    bool io_vlIsZero = false;
    bool io_vlIsVlmax = false;
    uint8_t io_diffVl = 0;

    std::array<BackendWriteBackRobPort, 4> io_wbToCtrlFull{}; // Backend wbToCtrl[20..23]
    std::array<uint8_t, 4> io_IQValidNumVec{};

    VecRegion();
    ~VecRegion() override = default;

    void reset(bool rst) override;
    void preEvalCrossWb();
    void evalComb() override;
    void posedge() override;

    [[nodiscard]] bool isReady() const noexcept { return vec_ready; }
    bool enqueueUop(const DynInstUop& uop, size_t iqIdx = 0);
    void flush();

    [[nodiscard]] Vec128 readVfPreg(uint8_t p) const noexcept { return vfRegFile.directRead(p); }
    [[nodiscard]] Vec128 readV0Preg(uint8_t p) const noexcept { return v0RegFile.directRead(p); }
    [[nodiscard]] uint8_t readVlPreg(uint8_t p) const noexcept { return vlRegFile.directRead(p); }
    void writeVfPreg(uint8_t p, const Vec128& v) noexcept { vfRegFile.directWrite(p, v); }
    void writeV0Preg(uint8_t p, const Vec128& v) noexcept { v0RegFile.directWrite(p, v); }
    void writeVlPreg(uint8_t p, uint8_t v) noexcept { vlRegFile.directWrite(p, v); }

    [[nodiscard]] VfPregFile* getVfPregFile() noexcept { return &vfRegFile; }
    [[nodiscard]] V0PregFile* getV0PregFile() noexcept { return &v0RegFile; }
    [[nodiscard]] VlPregFile* getVlPregFile() noexcept { return &vlRegFile; }
    [[nodiscard]] VecIQ* getVecIQ(size_t i) noexcept { return &iqs_vec[i & 3u]; }
    [[nodiscard]] VIAluFu* getVIAluFu(size_t i = 0) noexcept { return &vialuFus[i & 1u]; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::VecRegion;
}

#endif // __CPU_KMHV3_BACKEND_VEC_REGION_HH__
