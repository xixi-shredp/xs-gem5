#ifndef __CPU_KMHV3_TOP_AXI4_RAM_HH__
#define __CPU_KMHV3_TOP_AXI4_RAM_HH__

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gem5 {
namespace kmhv3 {

/**
 * AXI4RAM: Main system memory slave mapped at 0x80000000.
 * Supports sparse memory allocation via mmap and direct .zstd checkpoint restoration.
 */
class AXI4RAM {
public:
    static constexpr uint64_t DefaultBaseAddr = 0x80000000ULL;
    static constexpr size_t   DefaultSize     = 0x200000000ULL; // 8GB default (matches EMU_RAM_SIZE)

    struct MemSegment {
        uint64_t offset = 0;
        size_t   size   = 0;
    };

private:
    uint64_t base_addr = DefaultBaseAddr;
    size_t   capacity  = DefaultSize;
    size_t   loaded_extent = 0;
    uint8_t* memory_ptr = nullptr;
    bool     owns_memory = false;
    std::vector<MemSegment> non_zero_segments_;
    bool     segments_tracked_ = false;

    void recordNonZeroSegment(uint64_t off, size_t len);

public:
    explicit AXI4RAM(size_t size = DefaultSize, uint64_t base = DefaultBaseAddr);
    ~AXI4RAM();

    // Disable copy, allow move
    AXI4RAM(const AXI4RAM&) = delete;
    AXI4RAM& operator=(const AXI4RAM&) = delete;
    AXI4RAM(AXI4RAM&& other) noexcept;
    AXI4RAM& operator=(AXI4RAM&& other) noexcept;

    void reset();

    [[nodiscard]] bool contains(uint64_t addr) const noexcept {
        return addr >= base_addr && addr < (base_addr + capacity);
    }

    [[nodiscard]] uint64_t getBaseAddr() const noexcept { return base_addr; }
    [[nodiscard]] size_t   getCapacity() const noexcept { return capacity; }
    [[nodiscard]] size_t   getLoadedExtent() const noexcept { return loaded_extent; }
    [[nodiscard]] const std::vector<MemSegment>& getNonZeroSegments() const noexcept {
        return non_zero_segments_;
    }
    [[nodiscard]] bool hasTrackedSegments() const noexcept { return segments_tracked_; }
    [[nodiscard]] uint8_t* getRawPtr() noexcept { return memory_ptr; }
    [[nodiscard]] const uint8_t* getRawPtr() const noexcept { return memory_ptr; }

    [[nodiscard]] uint8_t  read8(uint64_t addr) const;
    [[nodiscard]] uint16_t read16(uint64_t addr) const;
    [[nodiscard]] uint32_t read32(uint64_t addr) const;
    [[nodiscard]] uint64_t read64(uint64_t addr) const;

    void write8(uint64_t addr, uint8_t val);
    void write16(uint64_t addr, uint16_t val);
    void write32(uint64_t addr, uint32_t val);
    void write64(uint64_t addr, uint64_t val);

    bool read(uint64_t addr, void* dst, size_t len) const;
    bool write(uint64_t addr, const void* src, size_t len);

    /**
     * Restore physical memory image directly from a .zstd compressed checkpoint file.
     * References xs-gem5/src/mem/physical.cc:unserializeFromZstd.
     */
    bool loadZstdMemory(const std::string& filepath, uint64_t offset = 0);

    /**
     * Load raw binary image into memory.
     */
    bool loadRawBinary(const std::string& filepath, uint64_t offset = 0);
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_TOP_AXI4_RAM_HH__
