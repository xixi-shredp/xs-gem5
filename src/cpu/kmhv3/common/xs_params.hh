// Mirrors rtl/src/main/scala/xiangshan/Parameters.scala & top/Configs.scala (DefaultConfig)
#ifndef __CPU_KMHV3_COMMON_XS_PARAMS_HH__
#define __CPU_KMHV3_COMMON_XS_PARAMS_HH__

#include <cstddef>
#include <cstdint>

namespace gem5::kmhv3 {

struct DefaultConfigParams {
    // ISA & Address Widths
    static constexpr size_t XLEN = 64;
    static constexpr size_t VLEN = 128;
    static constexpr size_t ELEN = 64;
    static constexpr size_t PAddrBits = 48;
    static constexpr size_t PAddrBitsMax = 56;
    static constexpr size_t VAddrBitsSv39 = 39;
    static constexpr size_t VAddrBitsSv48 = 48;
    static constexpr size_t CacheLineBytes = 64;
    static constexpr size_t CacheLineBits = 512;

    // Frontend (FrontendParameters.scala)
    static constexpr size_t FetchBlockBytes = 64;
    static constexpr size_t FetchPorts = 2;
    static constexpr size_t FtqSize = 64;
    static constexpr size_t IBufferSize = 48;
    static constexpr size_t ICacheSets = 256;
    static constexpr size_t ICacheWays = 4;

    // CtrlBlock & Rename & ROB (Parameters.scala)
    static constexpr size_t DecodeWidth = 8;
    static constexpr size_t RenameWidth = 8;
    static constexpr size_t CommitWidth = 8;
    static constexpr size_t RobCommitWidth = 8;
    static constexpr size_t RabCommitWidth = 8;
    static constexpr size_t RenameSnapshotNum = 4;
    static constexpr size_t RobSize = 352;
    static constexpr size_t RabSize = 352;
    static constexpr size_t VTypeBufferSize = 64;

    // Backend Register Files, RegCache & IssueQueues (Parameters.scala)
    static constexpr size_t IntPhyRegs = 224;
    static constexpr size_t IntPregBanks = 4;
    static constexpr size_t FpPhyRegs = 256;
    static constexpr size_t VfPhyRegs = 128;
    static constexpr size_t V0PhyRegs = 22;
    static constexpr size_t VlPhyRegs = 32;
    static constexpr size_t IntRegCacheSize = 24;
    static constexpr size_t MemRegCacheSize = 12;
    static constexpr size_t IssueQueueSize = 20;
    static constexpr size_t IssueQueueCompEntrySize = 12;

    // MemBlock & Cache Hierarchy (Parameters.scala & Configs.scala DefaultConfig)
    static constexpr size_t LoadPipelineWidth = 3;
    static constexpr size_t StorePipelineWidth = 2;
    static constexpr size_t StdPipelineWidth = 2;
    static constexpr size_t VirtualLoadQueueSize = 120;
    static constexpr size_t LoadQueueRARSize = 96;
    static constexpr size_t LoadQueueRAWSize = 56;
    static constexpr size_t LoadQueueReplaySize = 120;
    static constexpr size_t StoreQueueSize = 128; // StoreQueuePhysicalSize(64) * StoreQueueMultiple(2)
    static constexpr size_t StoreBufferSize = 16;
    static constexpr size_t StoreBufferThreshold = 9;
    static constexpr size_t EnsbufferWidth = 2;
    static constexpr size_t L1DCacheSets = 256; // 64KB, 4-way, 64B line
    static constexpr size_t L1DCacheWays = 4;
    static constexpr size_t L1DCacheBanks = 8;
    static constexpr size_t L1DMshrEntries = 16;

    // Uncore & SoC (DefaultConfig: 2MB 4-bank 8-way L2, 16MB 4-bank 16-way OpenLLC)
    static constexpr size_t L2Slices = 4;
    static constexpr size_t L2Ways = 8;
    static constexpr size_t LLCSlices = 4;
    static constexpr size_t LLCWays = 16;
    static constexpr size_t MemChannels = 2;
    static constexpr size_t ResetGenStages = 3;
    static constexpr uint64_t RtcClockDiv = 100;
    static constexpr uint64_t FlashResetVector = 0x10000000ULL;
    static constexpr uint64_t RamBaseAddr = 0x80000000ULL;
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_COMMON_XS_PARAMS_HH__
