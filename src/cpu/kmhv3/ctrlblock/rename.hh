#ifndef __CPU_KMHV3_CTRLBLOCK_RENAME_HH__
#define __CPU_KMHV3_CTRLBLOCK_RENAME_HH__

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cpu/kmhv3/ctrlblock/ctrlblock_types.hh"
#include "cpu/kmhv3/ctrlblock/decode.hh"
#include "cpu/kmhv3/ctrlblock/fusion_decoder.hh"
#include "cpu/kmhv3/ctrlblock/lsq_enq_ctrl.hh"
#include "cpu/kmhv3/ctrlblock/mem_ctrl.hh"

namespace gem5::kmhv3 {

struct RatWritePort {
    bool wen = false;
    uint8_t addr = 0;
    uint8_t data = 0;
};

/**
 * 1:1 Chisel CompressUnit matching
 * rtl/src/main/scala/xiangshan/backend/rename/CompressUnit.scala
 */
class CompressUnit {
public:
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;

    static void eval(const std::array<Valid<DecodeOutUop>, RenameWidth>& in,
                     const std::array<bool, RenameWidth>& oddFtqVec,
                     std::array<bool, RenameWidth>& needRobFlags,
                     std::array<uint8_t, RenameWidth>& instrSizes,
                     std::array<uint8_t, RenameWidth>& masks,
                     std::array<bool, RenameWidth>& canCompressVec) noexcept;
};

/**
 * 1:1 Chisel RenameTable matching
 * rtl/src/main/scala/xiangshan/backend/rename/RenameTable.scala
 */
template <size_t NumLogicRegs, size_t PortsPerUop, bool InitZero>
class RtlRenameTable {
public:
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t RabCommitWidth = DefaultConfigParams::RabCommitWidth;
    static constexpr size_t TotalReadPorts = PortsPerUop * RenameWidth;

    bool io_redirect = false;
    std::array<RatReadPort, TotalReadPorts> io_readPorts{};
    std::array<RatWritePort, RabCommitWidth> io_specWritePorts{};
    std::array<RatWritePort, RabCommitWidth> io_archWritePorts{};
    std::array<uint8_t, RabCommitWidth> io_old_pdest{};
    std::array<bool, RabCommitWidth> io_need_free{};
    SnapshotPort io_snpt{};

    RegInit<std::array<uint8_t, NumLogicRegs>> spec_table_reg{};
    RegInit<std::array<uint8_t, NumLogicRegs>> arch_table_reg{};
    Reg<std::array<uint8_t, RabCommitWidth>> old_pdest_reg{};
    Reg<std::array<bool, RabCommitWidth>> need_free_reg{};

    Reg<bool> t1_redirect_reg{false};
    Reg<bool> t2_redirect_reg{false};
    std::array<RegEnable<uint8_t>, TotalReadPorts> t1_raddr_reg{};
    Reg<std::array<RatWritePort, RabCommitWidth>> t1_wSpec_reg{};
    Reg<SnapshotPort> t1_snpt_reg{};
    Reg<SnapshotPort> t2_snpt_reg{};
    Reg<std::array<uint8_t, TotalReadPorts>> t1_bypass_reg{};
    SnapshotGenerator<std::array<uint8_t, NumLogicRegs>> snapshots{};

    RtlRenameTable() { reset(); }

    void reset() {
        std::array<uint8_t, NumLogicRegs> initTbl{};
        for (size_t i = 0; i < NumLogicRegs; ++i) {
            initTbl[i] = InitZero ? 0u : static_cast<uint8_t>(i);
        }
        spec_table_reg.init_val = initTbl;
        arch_table_reg.init_val = initTbl;
        spec_table_reg.reset();
        arch_table_reg.reset();
        old_pdest_reg.reset();
        need_free_reg.reset();

        t1_redirect_reg.reset();
        t2_redirect_reg.reset();
        for (auto& r : t1_raddr_reg) r.reset();
        t1_wSpec_reg.reset();
        t1_snpt_reg.reset();
        t2_snpt_reg.reset();
        t1_bypass_reg.reset();
        snapshots.reset();

        io_redirect = false;
        io_readPorts.fill(RatReadPort{});
        io_specWritePorts.fill(RatWritePort{});
        io_archWritePorts.fill(RatWritePort{});
        io_old_pdest.fill(0);
        io_need_free.fill(false);
        io_snpt = SnapshotPort{};
    }

    void evalComb() {
        const auto& spec = spec_table_reg.read();
        const auto& arch = arch_table_reg.read();
        const auto& oldP = old_pdest_reg.read();
        const auto& needF = need_free_reg.read();
        bool t1_red = t1_redirect_reg.read();
        bool t2_red = t2_redirect_reg.read();
        const auto& t1_wSpec = t1_wSpec_reg.read();
        const auto& t1_snpt = t1_snpt_reg.read();
        const auto& t2_snpt = t2_snpt_reg.read();
        const auto& t1_byp = t1_bypass_reg.read();

        snapshots.evalComb(t1_snpt.snptEnq, spec, t1_snpt.snptDeq, t1_red, t1_snpt.flushVec);

        // Read outputs at T1
        std::array<uint8_t, TotalReadPorts> next_t1_byp{};
        for (size_t p = 0; p < TotalReadPorts; ++p) {
            uint8_t t1_ra = t1_raddr_reg[p].read() % NumLogicRegs;
            uint8_t rdata = spec[t1_ra];
            uint8_t bm = t1_byp[p];
            if (bm != 0) {
                for (int w = static_cast<int>(RabCommitWidth) - 1; w >= 0; --w) {
                    if ((bm >> w) & 1u) {
                        rdata = t1_wSpec[w].data;
                        break;
                    }
                }
            }
            io_readPorts[p].data = rdata;

            uint8_t cur_addr = (io_readPorts[p].hold ? t1_ra : (io_readPorts[p].addr % NumLogicRegs));
            uint8_t t0_bm = 0;
            if (!io_redirect) {
                for (size_t w = 0; w < RabCommitWidth; ++w) {
                    if (io_specWritePorts[w].wen && (io_specWritePorts[w].addr % NumLogicRegs) == cur_addr) {
                        t0_bm |= static_cast<uint8_t>(1u << w);
                    }
                }
            }
            next_t1_byp[p] = t0_bm;
            t1_raddr_reg[p].update(io_readPorts[p].addr % NumLogicRegs, !io_readPorts[p].hold);
        }
        t1_bypass_reg.write(next_t1_byp);

        // Speculative table update
        std::array<uint8_t, NumLogicRegs> next_spec = spec;
        if (t2_red) {
            if (t2_snpt.useSnpt) {
                next_spec = snapshots.snapshots()[t2_snpt.snptSelect & 3u];
            } else {
                next_spec = arch;
            }
        } else {
            for (size_t w = 0; w < RabCommitWidth; ++w) {
                if (t1_wSpec[w].wen) {
                    next_spec[t1_wSpec[w].addr % NumLogicRegs] = t1_wSpec[w].data;
                }
            }
        }
        spec_table_reg.write(next_spec);

        // Arch table + old_pdest + need_free update
        std::array<uint8_t, NumLogicRegs> next_arch = arch;
        std::array<uint8_t, RabCommitWidth> next_oldP{};
        for (size_t i = 0; i < RabCommitWidth; ++i) {
            uint8_t wa = io_archWritePorts[i].addr % NumLogicRegs;
            if (io_archWritePorts[i].wen) {
                next_arch[wa] = io_archWritePorts[i].data;
            }
            uint8_t mask = io_archWritePorts[i].wen ? 0xFFu : 0x00u;
            uint8_t prev = arch[wa] & mask;
            for (int j = static_cast<int>(i) - 1; j >= 0; --j) {
                if (io_archWritePorts[j].wen && (io_archWritePorts[j].addr % NumLogicRegs) == wa) {
                    prev = io_archWritePorts[j].data & mask;
                    break;
                }
            }
            next_oldP[i] = prev;
        }
        arch_table_reg.write(next_arch);
        old_pdest_reg.write(next_oldP);

        std::array<bool, RabCommitWidth> next_needF{};
        for (size_t i = 0; i < RabCommitWidth; ++i) {
            uint8_t oldVal = oldP[i];
            bool dup = false;
            for (size_t j = 0; j < i; ++j) {
                if (oldP[j] == oldVal) dup = true;
            }
            bool inArch = false;
            for (size_t k = 0; k < NumLogicRegs; ++k) {
                if (arch[k] == oldVal) {
                    inArch = true;
                    break;
                }
            }
            next_needF[i] = !inArch && !dup;
        }
        need_free_reg.write(next_needF);

        io_old_pdest = oldP;
        io_need_free = needF;

        t1_redirect_reg.write(io_redirect);
        t2_redirect_reg.write(t1_red);
        std::array<RatWritePort, RabCommitWidth> zeroW{};
        t1_wSpec_reg.write(io_redirect ? zeroW : io_specWritePorts);
        t1_snpt_reg.write(io_snpt);
        t2_snpt_reg.write(t1_snpt);
    }

    void posedge() {
        spec_table_reg.posedge();
        arch_table_reg.posedge();
        old_pdest_reg.posedge();
        need_free_reg.posedge();
        t1_redirect_reg.posedge();
        t2_redirect_reg.posedge();
        for (auto& r : t1_raddr_reg) r.posedge();
        t1_wSpec_reg.posedge();
        t1_snpt_reg.posedge();
        t2_snpt_reg.posedge();
        t1_bypass_reg.posedge();
        snapshots.posedge();
    }
};

/**
 * 1:1 Chisel MEFreeList & StdFreeList matching
 * rtl/src/main/scala/xiangshan/backend/rename/freelist/{BaseFreeList,MEFreeList,StdFreeList}.scala
 */
template <size_t ListSize, size_t OffsetReg, bool IsMoveElim>
class RtlFreeList {
public:
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t CommitWidth = DefaultConfigParams::RabCommitWidth;
    using Ptr = CircularQueuePtr<ListSize>;

    bool io_redirect = false;
    bool io_walk = false;
    std::array<bool, RenameWidth> io_allocateReq{};
    std::array<bool, CommitWidth> io_walkReq{};
    std::array<uint8_t, RenameWidth> io_allocatePhyReg{};
    bool io_canAllocate = false;
    bool io_doAllocate = false;

    std::array<bool, CommitWidth> io_freeReq{};
    std::array<uint8_t, CommitWidth> io_freePhyReg{};

    bool io_commit_doCommit = false;
    std::array<bool, CommitWidth> io_commit_archAlloc{};
    SnapshotPort io_snpt{};

    RegInit<std::array<uint8_t, ListSize>> freeList_reg{};
    Reg<Ptr> headPtr_reg{Ptr(false, 0)};
    Reg<Ptr> archHeadPtr_reg{Ptr(false, 0)};
    Reg<Ptr> tailPtr_reg{};
    // MEFreeList uses RegNext(freeRegCnt) => true after 5-cycle reset;
    // StdFreeList uses GatedValidRegNext(freeRegCnt >= 8) => false at Cycle 1!
    Reg<bool> canAllocate_reg{IsMoveElim};

    Reg<bool> redirect_d1_reg{false};
    Reg<bool> redirect_d2_reg{false};
    Reg<SnapshotPort> snpt_d1_reg{};
    Reg<SnapshotPort> snpt_d2_reg{};
    SnapshotGenerator<Ptr> snapshots{};

    RtlFreeList() { reset(); }

    void reset() {
        std::array<uint8_t, ListSize> initList{};
        if constexpr (IsMoveElim) {
            for (size_t i = 0; i + 1 < ListSize; ++i) {
                initList[i] = static_cast<uint8_t>(i + 1);
            }
            initList[ListSize - 1] = 0;
            tailPtr_reg.init_val = Ptr(false, static_cast<uint32_t>(ListSize - 1));
        } else {
            for (size_t i = 0; i < ListSize; ++i) {
                initList[i] = static_cast<uint8_t>(i + OffsetReg);
            }
            tailPtr_reg.init_val = Ptr(true, 0);
        }
        freeList_reg.init_val = initList;
        freeList_reg.reset();
        headPtr_reg.reset();
        archHeadPtr_reg.reset();
        tailPtr_reg.reset();
        canAllocate_reg.init_val = IsMoveElim;
        canAllocate_reg.reset();

        redirect_d1_reg.reset();
        redirect_d2_reg.reset();
        snpt_d1_reg.reset();
        snpt_d2_reg.reset();
        snapshots.reset();

        io_redirect = false;
        io_walk = false;
        io_allocateReq.fill(false);
        io_walkReq.fill(false);
        io_allocatePhyReg.fill(0);
        io_canAllocate = IsMoveElim;
        io_doAllocate = false;
        io_freeReq.fill(false);
        io_freePhyReg.fill(0);
        io_commit_doCommit = false;
        io_commit_archAlloc.fill(false);
        io_snpt = SnapshotPort{};
    }

    // Phase A: expose current io_canAllocate and io_allocatePhyReg from current registers
    void evalOutputs() {
        const auto& fl = freeList_reg.read();
        Ptr headPtr = headPtr_reg.read();
        io_canAllocate = canAllocate_reg.read();

        uint32_t prefix = 0;
        for (size_t i = 0; i < RenameWidth; ++i) {
            uint32_t slot = (headPtr.value + prefix) % ListSize;
            io_allocatePhyReg[i] = fl[slot];
            if (io_allocateReq[i]) ++prefix;
        }
    }

    // Phase B: update next-state registers after doAllocate / freeReq / snpt are finalized
    void evalUpdates() {
        const auto& fl = freeList_reg.read();
        Ptr headPtr = headPtr_reg.read();
        Ptr archHeadPtr = archHeadPtr_reg.read();
        Ptr tailPtr = tailPtr_reg.read();
        bool lastCycleRedirect = redirect_d2_reg.read();
        const auto& lastCycleSnpt = snpt_d2_reg.read();

        snapshots.evalComb(io_snpt.snptEnq, headPtr, io_snpt.snptDeq, io_redirect, io_snpt.flushVec);

        // Free committed old_pdest into tail
        auto nextFl = fl;
        uint32_t freeCnt = 0;
        for (size_t i = 0; i < CommitWidth; ++i) {
            if (io_freeReq[i]) {
                Ptr fp = tailPtr + freeCnt;
                nextFl[fp.value] = io_freePhyReg[i];
                ++freeCnt;
            }
        }
        freeList_reg.write(nextFl);
        Ptr tailPtrNext = tailPtr + freeCnt;
        tailPtr_reg.write(tailPtrNext);

        // Arch head update
        uint32_t archAllocCnt = 0;
        for (size_t i = 0; i < CommitWidth; ++i) {
            if (io_commit_archAlloc[i]) ++archAllocCnt;
        }
        archHeadPtr_reg.write(io_commit_doCommit ? (archHeadPtr + archAllocCnt) : archHeadPtr);

        // Speculative head & freeRegCnt update
        uint32_t walkCnt = 0;
        uint32_t allocCnt = 0;
        for (size_t i = 0; i < CommitWidth; ++i) if (io_walkReq[i]) ++walkCnt;
        for (size_t i = 0; i < RenameWidth; ++i) if (io_allocateReq[i]) ++allocCnt;

        Ptr baseRedirectPtr = lastCycleSnpt.useSnpt
            ? snapshots.snapshots()[lastCycleSnpt.snptSelect & 3u]
            : archHeadPtr;
        Ptr redirectedHeadPtr = baseRedirectPtr + walkCnt;

        uint32_t numAllocate = io_walk ? walkCnt : allocCnt;
        Ptr headPtrAllocate = lastCycleRedirect ? redirectedHeadPtr : (headPtr + numAllocate);

        bool doWalkAlloc = io_walk && io_doAllocate && (!IsMoveElim || !io_redirect);
        bool doNormalAlloc = io_canAllocate && io_doAllocate && (!IsMoveElim || !io_redirect);
        bool realDoAllocate = !io_redirect && ((io_walk && io_doAllocate) || (io_canAllocate && io_doAllocate));
        headPtr_reg.write(realDoAllocate ? headPtrAllocate : headPtr);

        uint32_t dist = Ptr::distanceBetween(tailPtrNext, headPtr);
        uint32_t freeRegCnt = dist;
        if (doWalkAlloc && !lastCycleRedirect) {
            freeRegCnt = dist - walkCnt;
        } else if (doNormalAlloc) {
            freeRegCnt = dist - allocCnt;
        }
        canAllocate_reg.write(freeRegCnt >= RenameWidth);

        redirect_d1_reg.write(io_redirect);
        redirect_d2_reg.write(redirect_d1_reg.read());
        snpt_d1_reg.write(io_snpt);
        snpt_d2_reg.write(snpt_d1_reg.read());
    }

    void posedge() {
        freeList_reg.posedge();
        headPtr_reg.posedge();
        archHeadPtr_reg.posedge();
        tailPtr_reg.posedge();
        canAllocate_reg.posedge();
        redirect_d1_reg.posedge();
        redirect_d2_reg.posedge();
        snpt_d1_reg.posedge();
        snpt_d2_reg.posedge();
        snapshots.posedge();
    }
};

/**
 * 1:1 Chisel Rename Stage matching
 * rtl/src/main/scala/xiangshan/backend/rename/Rename.scala
 */
class Rename {
public:
    static constexpr size_t IntPregCount = 224;
    static constexpr size_t IntPregBanks = 4;
    static constexpr size_t FpPregCount = 256;
    static constexpr size_t ArchRegCount = 32;
    static constexpr size_t SnapshotCount = 4;
    static constexpr size_t RenameWidth = DefaultConfigParams::RenameWidth;
    static constexpr size_t RabCommitWidth = DefaultConfigParams::RabCommitWidth;

    struct Snapshot {
        std::array<uint8_t, ArchRegCount> rat{};
        std::vector<uint8_t> free_list{};
        bool valid = false;
    };

    // 1:1 Hardware IO ports
    uint8_t io_hartId = 0;
    Valid<RtlRedirect> io_redirect{};
    RabCommitIO io_rabCommits{};
    VlCommitIO io_vlCommits{};

    std::array<bool, RenameWidth> io_in_valid{};
    std::array<bool, RenameWidth> io_in_ready{};
    std::array<DecodeOutUop, RenameWidth> io_in_bits{};
    std::array<bool, RenameWidth> io_validVec{};
    std::array<FusionDecodeInfo, RenameWidth - 1> io_fusionInfo{};
    std::array<bool, RenameWidth> io_isFusionVec{};
    std::array<bool, RenameWidth> io_fusionCross2FtqVec{};

    std::array<SSITEntry, RenameWidth> io_ssit{};
    std::array<bool, RenameWidth> io_waittable{};

    // RAT read ports connected from DecodeStage
    std::array<std::array<RatReadPort, 2>, RenameWidth> io_intReadPorts{};
    std::array<std::array<RatReadPort, 3>, RenameWidth> io_fpReadPorts{};
    std::array<std::array<RatReadPort, 3>, RenameWidth> io_vecReadPorts{};
    std::array<RatReadPort, RenameWidth> io_v0ReadPorts{};
    std::array<RatReadPort, RenameWidth> io_vlReadPorts{};

    // To LsqEnqCtrl
    std::array<Valid<LsqPreCalcReq>, RenameWidth> io_toLsqEnqCtrl_req{};
    std::array<LSIdx, RenameWidth> io_toLsqEnqCtrl_respStartPtr{};
    std::array<LSIdx, RenameWidth> io_toLsqEnqCtrl_respEndPtr{};
    bool io_toLsqEnqCtrl_canAccept = true;

    // To Dispatch
    std::array<bool, RenameWidth> io_out_valid{};
    std::array<bool, RenameWidth> io_out_ready{};
    std::array<RenameOutUop, RenameWidth> io_out_bits{};

    bool io_singleStep = false;
    SnapshotPort io_snpt{};
    SnapshotPort io_ratSnpt{};
    Valid<RobPtr> io_snptLastEnq{};
    bool io_snptIsFull = false;

    std::array<Valid<uint8_t>, RabCommitWidth> io_ratOldPdest_v0{};
    std::array<Valid<uint8_t>, RabCommitWidth> io_ratOldPdest_vec{};

    // 1:1 Submodules & Sequential Registers
    RtlRenameTable<32, 2, true> intRat{};
    RtlRenameTable<34, 3, false> fpRat{};
    RtlRenameTable<47, 3, false> vecRat{};
    RtlRenameTable<1, 1, false> v0Rat{};
    RtlRenameTable<1, 1, false> vlRat{};

    RtlFreeList<224, 0, true> intFreeList{};
    RtlFreeList<222, 34, false> fpFreeList{};
    RtlFreeList<81, 47, false> vecFreeList{};
    RtlFreeList<21, 1, false> v0FreeList{};
    RtlFreeList<31, 1, false> vlFreeList{};

    Reg<RobPtr> robIdxHead_reg{RobPtr(false, 0)};
    Reg<bool> lastCycleMisprediction_reg{false};
    Reg<bool> lastCycleCreateSnpt_reg{false};
    Reg<bool> notInSameSnpt_reg{false};

    Reg<std::array<uint8_t, RabCommitWidth>> int_old_pdest_d1_reg{};
    Reg<std::array<bool, RabCommitWidth>> fp_free_req_reg{};
    Reg<std::array<bool, RabCommitWidth>> vec_free_req_reg{};
    Reg<std::array<bool, RabCommitWidth>> v0_free_req_reg{};
    Reg<std::array<bool, RabCommitWidth>> vl_free_req_reg{};

    std::array<Reg<bool>, RabCommitWidth> v0OldValid_d1_reg{};
    std::array<Reg<bool>, RabCommitWidth> v0OldValid_d2_reg{};
    std::array<RegEnable<uint8_t>, RabCommitWidth> v0OldBits_reg{};
    std::array<Reg<bool>, RabCommitWidth> vecOldValid_d1_reg{};
    std::array<Reg<bool>, RabCommitWidth> vecOldValid_d2_reg{};
    std::array<RegEnable<uint8_t>, RabCommitWidth> vecOldBits_reg{};

private:
    bool in_reset = true;

    // Legacy standalone state
    std::array<uint8_t, ArchRegCount> int_rat{};
    std::array<uint8_t, ArchRegCount> fp_rat{};
    std::array<uint8_t, ArchRegCount> committed_int_rat{};
    std::vector<uint8_t> int_freelist;
    std::vector<uint8_t> fp_freelist;
    std::array<Snapshot, SnapshotCount> snapshots{};
    size_t snpt_enq_ptr = 0;
    size_t snpt_deq_ptr = 0;
    size_t snpt_count = 0;

public:
    Rename();
    ~Rename() = default;

    void reset(bool rst);
    void evalComb();
    // Phase 1/2 split used by CtrlBlock when wiring LsqEnqCtrl combinational precalc loop
    void evalPreLsq();
    void evalPostLsq();
    void posedge();

    // Legacy standalone helper API
    bool canAllocate(size_t int_count, size_t fp_count) const noexcept;
    bool renameUop(Decode::MicroOp& uop);
    uint8_t takeSnapshot();
    void restoreSnapshot(uint8_t snap_idx);
    void freeSnapshot(uint8_t snap_idx);
    void commitUop(const Decode::MicroOp& uop);
};

} // namespace gem5::kmhv3

namespace kmhv3 {
    using gem5::kmhv3::Rename;
}

#endif // __CPU_KMHV3_CTRLBLOCK_RENAME_HH__
