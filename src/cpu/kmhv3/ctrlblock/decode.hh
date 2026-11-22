#ifndef __CPU_KMHV3_CTRLBLOCK_DECODE_HH__
#define __CPU_KMHV3_CTRLBLOCK_DECODE_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/mem_ctrl.hh"
#include "cpu/kmhv3/frontend/ibuffer.hh"

namespace gem5::kmhv3 {

struct CSRToDecode {
    bool illegalInst_sfenceVMA = false;
    bool illegalInst_sfencePart = false;
    bool illegalInst_hfenceGVMA = false;
    bool illegalInst_hfenceVVMA = false;
    bool illegalInst_hlsv = false;
    bool illegalInst_fsIsOff = false;
    bool illegalInst_vsIsOff = false;
    bool illegalInst_wfi = false;
    bool illegalInst_wrs_nto = false;
    bool illegalInst_frm = false;
    bool illegalInst_cboZ = false;
    bool illegalInst_cboCF = false;
    bool illegalInst_cboI = false;

    bool virtualInst_sfenceVMA = false;
    bool virtualInst_sfencePart = false;
    bool virtualInst_hfence = false;
    bool virtualInst_hlsv = false;
    bool virtualInst_wfi = false;
    bool virtualInst_wrs_nto = false;
    bool virtualInst_cboZ = false;
    bool virtualInst_cboCF = false;
    bool virtualInst_cboI = false;

    bool special_cboI2F = false;
};

struct TrapInstInfo {
    uint32_t instr = 0;
    FtqPtr ftqPtr{};
    uint8_t ftqOffset = 0;
};

struct RatReadPort {
    bool hold = false;
    uint8_t addr = 0;
    uint8_t data = 0;
};

struct RtlUopInfo {
    uint8_t numOfWB = 1;
    uint8_t lmul = 1;
};

/**
 * 1:1 Chisel DecodeUnitComp matching
 * rtl/src/main/scala/xiangshan/backend/decode/DecodeUnitComp.scala
 */
class DecodeUnitComp {
public:
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t MaxUopSize = 64;

    enum State : uint8_t { S_IDLE = 0, S_ACTIVE = 1 };

    bool io_redirect = false;
    CustomCSRCtrl io_csrCtrl{};
    bool io_in_valid = false;
    bool io_in_ready = true;
    DecodeOutUop io_in_simpleDecodedInst{};
    RtlUopInfo io_in_uopInfo{};

    std::array<bool, RenameWidth> io_out_valid{};
    std::array<bool, RenameWidth> io_out_ready{};
    std::array<DecodeOutUop, RenameWidth> io_out_bits{};
    uint8_t io_complexNum = 0;

    Reg<State> state_reg{S_IDLE};
    Reg<uint8_t> uopRes_reg{0};
    Reg<uint8_t> count_reg{0};
    RegEnable<DecodeOutUop> latchedInst_reg{};
    RegEnable<RtlUopInfo> latchedUopInfo_reg{};

    void reset();
    void evalComb();
    void posedge();
};

/**
 * 1:1 Chisel DecodeStage + DecodeUnit matching
 * rtl/src/main/scala/xiangshan/backend/decode/{DecodeStage,DecodeUnit}.scala
 */
class Decode {
public:
    static constexpr size_t DecodeWidth = DefaultConfigParams::DecodeWidth;
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;

    // Legacy compatibility enum & MicroOp struct (used by backend/*, mem/*, test_kmhv3_pipeline)
    enum class FuType : uint8_t {
        ALU,
        BJU,
        LDU,
        STA,
        STD,
        CSR,
        FMA,
        FDIV,
        VEC
    };

    struct MicroOp {
        uint64_t pc = 0;
        uint32_t raw_inst = 0;
        uint8_t lsrc1 = 0;
        uint8_t lsrc2 = 0;
        uint8_t lsrc3 = 0;
        uint8_t ldest = 0;
        uint8_t psrc1 = 0;
        uint8_t psrc2 = 0;
        uint8_t psrc3 = 0;
        uint8_t pdest = 0;
        uint8_t old_pdest = 0;
        uint64_t imm = 0;
        FuType fu_type = FuType::ALU;
        uint8_t uop_code = 0;
        bool rf_wen = false;
        bool fp_wen = false;
        bool vec_wen = false;
        bool is_load = false;
        bool is_store = false;
        bool is_branch = false;
        bool is_rvc = false;
        bool is_fused = false;
        uint16_t rob_idx = 0;
        uint8_t ftq_idx = 0;
        bool valid = false;
    };

    // 1:1 DecodeStage Hardware IO ports
    Valid<RtlRedirect> io_redirect{};
    bool io_canAccept = true;

    std::array<bool, DecodeWidth> io_in_valid{};
    std::array<bool, DecodeWidth> io_in_ready{};
    std::array<DecodeInUop, DecodeWidth> io_in_bits{};

    std::array<bool, DecodeWidth> io_out_valid{};
    std::array<bool, DecodeWidth> io_out_ready{};
    std::array<DecodeOutUop, DecodeWidth> io_out_bits{};

    // RAT read address/hold outputs to Rename
    std::array<std::array<RatReadPort, 2>, RenameWidth> io_intRat{};
    std::array<std::array<RatReadPort, 3>, RenameWidth> io_fpRat{};
    std::array<std::array<RatReadPort, 3>, RenameWidth> io_vecRat{};
    std::array<RatReadPort, RenameWidth> io_v0Rat{};
    std::array<RatReadPort, RenameWidth> io_vlRat{};

    CustomCSRCtrl io_csrCtrl{};
    CSRToDecode io_fromCSR{};
    std::array<bool, DecodeWidth - 1> io_fusion{};
    bool io_backendCanAccept = true;
    bool io_fromRob_isResumeVType = false;
    uint8_t io_vstart = 0;

    Valid<TrapInstInfo> io_toCSR_trapInstInfo{};

    // Sequential components
    DecodeUnitComp decoderComp{};
    Reg<bool> trapInstValid_reg{false};
    Reg<TrapInstInfo> trapInstBits_reg{};
    Reg<bool> recoveryFlag_reg{false};

    // Pure combinational single-instruction decoder matching DecodeUnit.scala
    static void decodeOneRtl(const DecodeInUop& in,
                             const CustomCSRCtrl& csrCtrl,
                             const CSRToDecode& fromCSR,
                             uint8_t vstart,
                             DecodeOutUop& outInst,
                             bool& isComplex,
                             RtlUopInfo& uopInfo);

private:
    bool in_reset = true;
    std::array<MicroOp, DecodeWidth> decoded_uops{};

public:
    Decode();
    ~Decode() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Legacy standalone helper API
    size_t decodeBundle(const std::array<IBuffer::Instruction, DecodeWidth>& insts, size_t count);
    [[nodiscard]] const std::array<MicroOp, DecodeWidth>& getDecodedUops() const noexcept { return decoded_uops; }

private:
    MicroOp decodeInst(const IBuffer::Instruction& inst);
    void detectFusion(size_t count);
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::Decode;
}

#endif // __CPU_KMHV3_CTRLBLOCK_DECODE_HH__
