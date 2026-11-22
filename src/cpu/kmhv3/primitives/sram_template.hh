#ifndef __CPU_KMHV3_PRIMITIVES_SRAM_TEMPLATE_HH__
#define __CPU_KMHV3_PRIMITIVES_SRAM_TEMPLATE_HH__

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

namespace gem5 {
namespace kmhv3 {

enum class SRAMConflictPolicy {
    CorruptReadWay = 0,
    BypassWrite    = 1
};

/**
 * SRAMTemplate model.
 * Matches Chisel SRAMTemplate.scala:168-480.
 * Models synchronous read memory with configurable Sets, Ways, and Latency (default 1).
 * Supports per-way write masking and conflict resolution policies.
 */
template <typename T, size_t Sets, size_t Ways, size_t Latency = 1>
class SRAMTemplate {
    static_assert(Sets > 0, "SRAMTemplate requires Sets > 0");
    static_assert(Ways > 0, "SRAMTemplate requires Ways > 0");
    static_assert(Latency >= 1, "SRAMTemplate requires Latency >= 1");

public:
    using WayArray = std::array<T, Ways>;

private:
    std::array<WayArray, Sets> ram{};

    struct ReadStage {
        bool valid = false;
        size_t set_idx = 0;
        WayArray data{};
    };

    std::array<ReadStage, Latency> read_pipeline{};
    ReadStage next_stage0{};

public:
    SRAMTemplate() = default;

    void reset() {
        for (auto& row : ram) {
            row.fill(T{});
        }
        for (auto& stage : read_pipeline) {
            stage.valid = false;
            stage.set_idx = 0;
            stage.data.fill(T{});
        }
        next_stage0.valid = false;
        next_stage0.set_idx = 0;
        next_stage0.data.fill(T{});
    }

    /**
     * Combinational evaluation phase.
     * Evaluates read request, resolves conflicts against concurrent write,
     * and presents output data from the final latency stage.
     */
    void evalComb(bool ren, size_t rset,
                  bool wen, size_t wset, uint32_t waymask, const WayArray& wdata,
                  WayArray& rdata_out, bool& rdata_valid,
                  SRAMConflictPolicy policy = SRAMConflictPolicy::BypassWrite) {
        assert(!ren || rset < Sets);
        assert(!wen || wset < Sets);

        next_stage0.valid = ren;
        next_stage0.set_idx = rset;

        if (ren) {
            for (size_t w = 0; w < Ways; ++w) {
                bool conflict = wen && (rset == wset) && ((waymask >> w) & 1u);
                if (conflict) {
                    if (policy == SRAMConflictPolicy::BypassWrite) {
                        next_stage0.data[w] = wdata[w];
                    } else { // CorruptReadWay
                        next_stage0.data[w] = T{}; // Corrupted representation
                    }
                } else {
                    next_stage0.data[w] = ram[rset][w];
                }
            }
        } else {
            next_stage0.data.fill(T{});
        }

        rdata_out = read_pipeline[Latency - 1].data;
        rdata_valid = read_pipeline[Latency - 1].valid;
    }

    /**
     * Sequential state update phase on rising clock edge.
     * Performs SRAM cell writes for enabled ways, and advances the read latency pipeline.
     */
    void posedge(bool wen, size_t wset, uint32_t waymask, const WayArray& wdata) {
        if (wen) {
            assert(wset < Sets);
            for (size_t w = 0; w < Ways; ++w) {
                if ((waymask >> w) & 1u) {
                    ram[wset][w] = wdata[w];
                }
            }
        }

        // Advance read latency pipeline
        for (size_t i = Latency - 1; i > 0; --i) {
            read_pipeline[i] = read_pipeline[i - 1];
        }
        read_pipeline[0] = next_stage0;
    }

    // Direct access helper methods
    [[nodiscard]] const T& directRead(size_t set_idx, size_t way_idx) const {
        assert(set_idx < Sets && way_idx < Ways);
        return ram[set_idx][way_idx];
    }

    void directWrite(size_t set_idx, size_t way_idx, const T& val) {
        assert(set_idx < Sets && way_idx < Ways);
        ram[set_idx][way_idx] = val;
    }

    [[nodiscard]] const WayArray& getReadData() const noexcept {
        return read_pipeline[Latency - 1].data;
    }

    [[nodiscard]] bool getReadValid() const noexcept {
        return read_pipeline[Latency - 1].valid;
    }
};

} // namespace kmhv3
} // namespace gem5

#endif // __CPU_KMHV3_PRIMITIVES_SRAM_TEMPLATE_HH__
