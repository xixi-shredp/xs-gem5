#include "cpu/kmhv3/top/axi4_ram.hh"

#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <zstd.h>

#include <fstream>
#include <iostream>

namespace gem5 {
namespace kmhv3 {

AXI4RAM::AXI4RAM(size_t size, uint64_t base)
    : base_addr(base), capacity(size), owns_memory(true) {
    int flags = MAP_ANON | MAP_PRIVATE;
#ifdef MAP_NORESERVE
    flags |= MAP_NORESERVE;
#endif
    void* ptr = mmap(nullptr, capacity, PROT_READ | PROT_WRITE, flags, -1, 0);
    if (ptr == MAP_FAILED) {
        // Fallback to calloc if mmap fails
        ptr = std::calloc(1, capacity);
        assert(ptr && "Failed to allocate memory for AXI4RAM");
    }
    memory_ptr = static_cast<uint8_t*>(ptr);
}

AXI4RAM::~AXI4RAM() {
    if (owns_memory && memory_ptr) {
        munmap(memory_ptr, capacity);
        memory_ptr = nullptr;
    }
}

AXI4RAM::AXI4RAM(AXI4RAM&& other) noexcept
    : base_addr(other.base_addr),
      capacity(other.capacity),
      loaded_extent(other.loaded_extent),
      memory_ptr(other.memory_ptr),
      owns_memory(other.owns_memory) {
    other.memory_ptr = nullptr;
    other.owns_memory = false;
}

AXI4RAM& AXI4RAM::operator=(AXI4RAM&& other) noexcept {
    if (this != &other) {
        if (owns_memory && memory_ptr) {
            munmap(memory_ptr, capacity);
        }
        base_addr = other.base_addr;
        capacity = other.capacity;
        loaded_extent = other.loaded_extent;
        memory_ptr = other.memory_ptr;
        owns_memory = other.owns_memory;
        other.memory_ptr = nullptr;
        other.owns_memory = false;
    }
    return *this;
}

void AXI4RAM::reset() {
    // Physical RAM content persists across CPU reset. Do not memset to zero.
}

uint8_t AXI4RAM::read8(uint64_t addr) const {
    uint8_t v = 0;
    read(addr, &v, sizeof(v));
    return v;
}

uint16_t AXI4RAM::read16(uint64_t addr) const {
    uint16_t v = 0;
    read(addr, &v, sizeof(v));
    return v;
}

uint32_t AXI4RAM::read32(uint64_t addr) const {
    uint32_t v = 0;
    read(addr, &v, sizeof(v));
    return v;
}

uint64_t AXI4RAM::read64(uint64_t addr) const {
    uint64_t v = 0;
    read(addr, &v, sizeof(v));
    return v;
}

void AXI4RAM::write8(uint64_t addr, uint8_t val) {
    write(addr, &val, sizeof(val));
}

void AXI4RAM::write16(uint64_t addr, uint16_t val) {
    write(addr, &val, sizeof(val));
}

void AXI4RAM::write32(uint64_t addr, uint32_t val) {
    write(addr, &val, sizeof(val));
}

void AXI4RAM::write64(uint64_t addr, uint64_t val) {
    write(addr, &val, sizeof(val));
}

bool AXI4RAM::read(uint64_t addr, void* dst, size_t len) const {
    if (!contains(addr) || !memory_ptr) return false;
    uint64_t offset = addr - base_addr;
    if (offset + len > capacity) return false;
    std::memcpy(dst, memory_ptr + offset, len);
    return true;
}

bool AXI4RAM::write(uint64_t addr, const void* src, size_t len) {
    if (!contains(addr) || !memory_ptr) return false;
    uint64_t offset = addr - base_addr;
    if (offset + len > capacity) return false;
    std::memcpy(memory_ptr + offset, src, len);
    return true;
}

bool AXI4RAM::loadRawBinary(const std::string& filepath, uint64_t offset) {
    if (!memory_ptr) return false;
    std::ifstream file(filepath, std::ios::binary | std::ios::ate);
    if (!file.is_open()) return false;
    std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    if (offset + static_cast<size_t>(size) > capacity) {
        return false;
    }
    bool ok = file.read(reinterpret_cast<char*>(memory_ptr + offset), size).good();
    if (ok && offset + static_cast<size_t>(size) > loaded_extent) loaded_extent = offset + static_cast<size_t>(size);
    return ok;
}

bool AXI4RAM::loadZstdMemory(const std::string& filepath, uint64_t offset) {
    if (!memory_ptr) return false;

    int fd = open(filepath.c_str(), O_RDONLY);
    if (fd < 0) {
        return false;
    }

    off_t file_size = lseek(fd, 0, SEEK_END);
    if (file_size <= 0) {
        close(fd);
        return false;
    }
    lseek(fd, 0, SEEK_SET);

    const size_t in_buf_size = ZSTD_DStreamInSize();
    auto in_buf = static_cast<uint8_t*>(std::malloc(in_buf_size));
    if (!in_buf) {
        close(fd);
        return false;
    }

    const size_t out_buf_size = 16384 * sizeof(uint64_t);
    auto out_buf = static_cast<uint8_t*>(std::malloc(out_buf_size));
    if (!out_buf) {
        std::free(in_buf);
        close(fd);
        return false;
    }

    ZSTD_DStream* dstream = ZSTD_createDStream();
    if (!dstream) {
        std::free(in_buf);
        std::free(out_buf);
        close(fd);
        return false;
    }

    size_t init_res = ZSTD_initDStream(dstream);
    if (ZSTD_isError(init_res)) {
        ZSTD_freeDStream(dstream);
        std::free(in_buf);
        std::free(out_buf);
        close(fd);
        return false;
    }

    ZSTD_inBuffer input = {in_buf, 0, 0};
    uint64_t total_written = 0;
    size_t last_res = 1;

    while (true) {
        ssize_t bytes_read = 0;
        do {
            bytes_read = ::read(fd, in_buf, in_buf_size);
        } while (bytes_read < 0 && errno == EINTR);

        if (bytes_read < 0) {
            ZSTD_freeDStream(dstream);
            std::free(in_buf);
            std::free(out_buf);
            close(fd);
            return false;
        }
        if (bytes_read == 0) break;

        input.src = in_buf;
        input.size = static_cast<size_t>(bytes_read);
        input.pos = 0;

        while (input.pos < input.size) {
            ZSTD_outBuffer output = {out_buf, out_buf_size, 0};
            last_res = ZSTD_decompressStream(dstream, &output, &input);
            if (ZSTD_isError(last_res)) {
                ZSTD_freeDStream(dstream);
                std::free(in_buf);
                std::free(out_buf);
                close(fd);
                return false;
            }

            if (offset + total_written + output.pos > capacity) {
                ZSTD_freeDStream(dstream);
                std::free(in_buf);
                std::free(out_buf);
                close(fd);
                return false;
            }

            bool non_zero = false;
            const size_t n64 = output.pos / sizeof(uint64_t);
            const auto* p64 = reinterpret_cast<const uint64_t*>(out_buf);
            for (size_t k = 0; k < n64; ++k) {
                if (p64[k] != 0ULL) { non_zero = true; break; }
            }
            if (!non_zero) {
                for (size_t k = n64 * sizeof(uint64_t); k < output.pos; ++k) {
                    if (out_buf[k] != 0u) { non_zero = true; break; }
                }
            }
            if (non_zero) {
                std::memcpy(memory_ptr + offset + total_written, out_buf, output.pos);
                if (offset + total_written + output.pos > loaded_extent) {
                    loaded_extent = static_cast<size_t>(offset + total_written + output.pos);
                }
            }
            total_written += output.pos;
        }
    }
    ZSTD_freeDStream(dstream);
    std::free(in_buf);
    std::free(out_buf);
    close(fd);
    return true;
}

} // namespace kmhv3
} // namespace gem5
