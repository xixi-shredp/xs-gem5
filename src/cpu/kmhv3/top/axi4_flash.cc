#include "cpu/kmhv3/top/axi4_flash.hh"

#include <cassert>
#include <cstring>
#include <fstream>
#include <iostream>

namespace gem5 {
namespace kmhv3 {

AXI4Flash::AXI4Flash(size_t capacity) : storage(capacity, 0) {
    installDefaultSpringboard(DefaultJumpTarget);
}

void AXI4Flash::reset() {
    bool has_data = false;
    for (size_t i = 0; i < std::min<size_t>(storage.size(), 64); ++i) {
        if (storage[i] != 0) { has_data = true; break; }
    }
    if (!has_data) {
        installDefaultSpringboard(DefaultJumpTarget);
    }
}

void AXI4Flash::installDefaultSpringboard(uint64_t target_addr) {
    (void)target_addr;
    // XiangShan boot springboard:
    // 0x10000000: csrrsi x0, mnstatus, 8     # 0x74446073
    // 0x10000004: addiw  t0, zero, 1         # 0x0010029b
    // 0x10000008: slli   t1, t0, 42          # 0x02a29313
    // 0x1000000c: csrrc  x0, mstatus, t1     # 0x30033073
    // 0x10000010: slli   t0, t0, 31          # 0x01f29293 (t0 = 0x80000000)
    // 0x10000014: jr     t0                  # 0x00028067
    const uint32_t instrs[6] = {
        0x74446073u,
        0x0010029bu,
        0x02a29313u,
        0x30033073u,
        0x01f29293u,
        0x00028067u
    };

    assert(storage.size() >= sizeof(instrs));
    std::memcpy(storage.data(), instrs, sizeof(instrs));
}

uint8_t AXI4Flash::read8(uint64_t addr) const {
    if (!contains(addr)) return 0;
    uint64_t offset = addr - BaseAddr;
    if (offset < storage.size()) {
        return storage[offset];
    }
    return 0;
}

uint16_t AXI4Flash::read16(uint64_t addr) const {
    uint16_t val = 0;
    read(addr, &val, sizeof(val));
    return val;
}

uint32_t AXI4Flash::read32(uint64_t addr) const {
    uint32_t val = 0;
    read(addr, &val, sizeof(val));
    return val;
}

uint64_t AXI4Flash::read64(uint64_t addr) const {
    uint64_t val = 0;
    read(addr, &val, sizeof(val));
    return val;
}

bool AXI4Flash::read(uint64_t addr, void* dst, size_t len) const {
    if (!contains(addr)) return false;
    uint64_t offset = addr - BaseAddr;
    if (offset + len <= storage.size()) {
        std::memcpy(dst, storage.data() + offset, len);
        return true;
    }
    std::memset(dst, 0, len);
    if (offset < storage.size()) {
        size_t available = storage.size() - offset;
        std::memcpy(dst, storage.data() + offset, available);
    }
    return true;
}

bool AXI4Flash::write(uint64_t addr, const void* src, size_t len) {
    if (!contains(addr)) return false;
    uint64_t offset = addr - BaseAddr;
    if (offset + len <= storage.size()) {
        std::memcpy(storage.data() + offset, src, len);
        return true;
    }
    return false;
}

bool AXI4Flash::loadImage(const void* data, size_t len, uint64_t offset) {
    if (offset + len > storage.size()) {
        storage.resize(offset + len);
    }
    std::memcpy(storage.data() + offset, data, len);
    return true;
}

bool AXI4Flash::loadFromFile(const std::string& path, uint64_t offset) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) return false;
    std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    if (offset + size > storage.size()) {
        storage.resize(offset + size);
    }
    return file.read(reinterpret_cast<char*>(storage.data() + offset), size).good();
}

} // namespace kmhv3
} // namespace gem5
