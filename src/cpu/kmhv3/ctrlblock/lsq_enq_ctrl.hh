#ifndef __CPU_KMHV3_CTRLBLOCK_LSQ_ENQ_CTRL_HH__
#define __CPU_KMHV3_CTRLBLOCK_LSQ_ENQ_CTRL_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/decode.hh"

namespace gem5::kmhv3 {

struct LsqPreCalcReq {
    uint64_t fuType = 0;
    uint8_t num = 1;
};

struct LsqEnqReqBits {
    uint64_t uop_fuType = 0;
    uint8_t uop_uopIdx = 0;
    RobPtr uop_robIdx{};
    uint8_t uop_numLsElem = 1;
    LSIdx reqStartPtr{};
    LSIdx reqEndPtr{};
};

/**
 * 1:1 Chisel LsqEnqCtrl matching
 * rtl/src/main/scala/xiangshan/mem/lsqueue/LSQWrapper.scala:351-535
 */
class LsqEnqCtrl {
public:
    static constexpr size_t VlqSize = 120;
    static constexpr size_t SqSize = 64;
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;

    enum State : uint8_t { S_IDLE = 0, S_WAIT_LSQ_RECOVER = 1 };

    // 1:1 Hardware IO ports
    Valid<RtlRedirect> io_redirect{};

    // fromRename (LsqPtrPreCalculateIO)
    std::array<Valid<LsqPreCalcReq>, RenameWidth> io_fromRename_req{};
    std::array<LSIdx, RenameWidth> io_fromRename_respStartPtr{};
    std::array<LSIdx, RenameWidth> io_fromRename_respEndPtr{};
    bool io_fromRename_canAccept = true;

    // fromDispatch (LsqEnqIO)
    std::array<uint8_t, RenameWidth> io_fromDispatch_needAlloc{};
    std::array<Valid<LsqEnqReqBits>, RenameWidth> io_fromDispatch_req{};
    std::array<bool, RenameWidth> io_fromDispatch_iqAccept{};
    std::array<LSIdx, RenameWidth> io_fromDispatch_resp{};
    bool io_fromDispatch_canAccept = true;
    bool io_fromDispatch_recoverStall = false;

    // fromMemBlock
    Valid<uint8_t> io_lqDeq{};
    Valid<uint8_t> io_sqDeq{};
    Valid<LqPtr> io_lqRedirectPtr{};
    Valid<SqPtr> io_sqRedirectPtr{};
    bool io_lqRecoverStall = false;
    bool io_sqRecoverStall = false;

    // toDispatch
    LSIdx io_toDispatch{};

    // enqLsq (toMem.lsqEnqIO)
    std::array<uint8_t, RenameWidth> io_enqLsq_needAlloc{};
    std::array<bool, RenameWidth> io_enqLsq_iqAccept{};
    std::array<Valid<LsqEnqReqBits>, RenameWidth> io_enqLsq_req{};

    // 1:1 Sequential registers
    Reg<LqPtr> lqHeadPtr_reg{LqPtr(false, 0)};
    Reg<SqPtr> sqHeadPtr_reg{SqPtr(false, 0)};
    Reg<LqPtr> lqTailPtr_reg{LqPtr(false, 0)};
    Reg<SqPtr> sqTailPtr_reg{SqPtr(false, 0)};
    Reg<State> state_reg{S_IDLE};
    Reg<bool> redirectValid_d1_reg{false};

    Reg<bool> fromDispatch_canAccept_reg{true};
    Reg<bool> fromDispatch_recoverStall_reg{false};

    Reg<std::array<uint8_t, RenameWidth>> enqLsq_needAlloc_reg{};
    Reg<std::array<bool, RenameWidth>> enqLsq_iqAccept_reg{};
    std::array<Reg<bool>, RenameWidth> enqLsq_valid_reg{};
    std::array<RegEnable<LsqEnqReqBits>, RenameWidth> enqLsq_bits_reg{};

private:
    bool in_reset = true;
    size_t allocated_loads = 0;
    size_t allocated_stores = 0;

public:
    LsqEnqCtrl();
    ~LsqEnqCtrl() = default;

    void reset(bool rst);
    void evalComb();
    void posedge();

    // Legacy standalone helper API
    [[nodiscard]] bool canAccept(size_t load_count, size_t store_count) const noexcept {
        return (allocated_loads + load_count <= VlqSize) &&
               (allocated_stores + store_count <= SqSize);
    }

    bool allocate(bool is_load, bool is_store);
    void deallocate(bool is_load, bool is_store);
    void flush();

    [[nodiscard]] size_t getLoadCount() const noexcept { return allocated_loads; }
    [[nodiscard]] size_t getStoreCount() const noexcept { return allocated_stores; }
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::LsqEnqCtrl;
}

#endif // __CPU_KMHV3_CTRLBLOCK_LSQ_ENQ_CTRL_HH__
