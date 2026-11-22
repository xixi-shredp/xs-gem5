#ifndef __CPU_KMHV3_TOP_AXI4_FLASH_HH__
#define __CPU_KMHV3_TOP_AXI4_FLASH_HH__

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gem5 {
namespace kmhv3 {

/**
 * AXI4Flash: Read-only memory mapped at 0x10000000 - 0x1fffffff.
 * Houses the XiangShan boot springboard jumping to main memory at 0x80000000.
 */
class AXI4Flash {
public:
    static constexpr uint64_t BaseAddr = 0x10000000ULL;
    static constexpr uint64_t Size     = 0x10000000ULL; // 256MB window

    static constexpr uint64_t DefaultJumpTarget = 0x80000000ULL;

private:
    std::vector<uint8_t> storage;

    void installDefaultSpringboard(uint64_t target_addr = DefaultJumpTarget);

public:
    explicit AXI4Flash(size_t capacity = 1024 * 1024); // 1MB default physical backing

    void reset();

    [[nodiscard]] bool contains(uint64_t addr) const noexcept {
        return addr >= BaseAddr && addr < (BaseAddr + Size);
    }

    [[nodiscard]] uint8_t  read8(uint64_t addr) const;
    [[nodiscard]] uint16_t read16(uint64_t addr) const;
    [[nodiscard]] uint32_t read32(uint64_t addr) const;
    [[nodiscard]] uint64_t read64(uint64_t addr) const;

    bool read(uint64_t addr, void* dst, size_t len) const;
    bool write(uint64_t addr, const void* src, size_t len);

    bool loadImage(const void* data, size_t len, uint64_t offset = 0);
    bool loadFromFile(const std::string& path, uint64_t offset = 0);
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_TOP_AXI4_FLASH_HH__
