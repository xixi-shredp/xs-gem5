// 1:1 Cycle-Exact Chisel-to-C++ CSR Module (NewCSR.scala & wrapper/CSR.scala)
// Supports M/S/U privilege modes, Sv39/Sv48 satp, Custom CSRs 0x5c0..0x5c4/0x7c0..,
// PMP, FCSR, Vector CSRs, Smrnmi, 2c robio_exception delay, & 1c xret / 4c CSR rw pipeline
#ifndef __CPU_KMHV3_BACKEND_CSR_MODULE_HH__
#define __CPU_KMHV3_BACKEND_CSR_MODULE_HH__

#include <array>
#include <cstddef>
#include <cstdint>

#include "cpu/kmhv3/backend/backend_bundles.hh"
#include "cpu/kmhv3/backend/reg_cache.hh"
#include "cpu/kmhv3/common/bundles.hh"
#include "cpu/kmhv3/common/xs_params.hh"
#include "cpu/kmhv3/primitives/reg.hh"

namespace gem5::kmhv3 {

struct CsrAddr {
    // Floating-Point CSRs
    static constexpr uint16_t FFLAGS     = 0x001;
    static constexpr uint16_t FRM        = 0x002;
    static constexpr uint16_t FCSR       = 0x003;

    // Vector CSRs
    static constexpr uint16_t VSTART     = 0x008;
    static constexpr uint16_t VXSAT      = 0x009;
    static constexpr uint16_t VXRM       = 0x00A;
    static constexpr uint16_t VCSR       = 0x00F;
    static constexpr uint16_t VL         = 0xC20;
    static constexpr uint16_t VTYPE      = 0xC21;
    static constexpr uint16_t VLENB      = 0xC22;

    // Unprivileged Counters
    static constexpr uint16_t CYCLE      = 0xC00;
    static constexpr uint16_t TIME       = 0xC01;
    static constexpr uint16_t INSTRET    = 0xC02;

    // Supervisor CSRs
    static constexpr uint16_t SSTATUS    = 0x100;
    static constexpr uint16_t SIE        = 0x104;
    static constexpr uint16_t STVEC      = 0x105;
    static constexpr uint16_t SCOUNTEREN = 0x106;
    static constexpr uint16_t SENVCFG    = 0x10A;
    static constexpr uint16_t SSCRATCH   = 0x140;
    static constexpr uint16_t SEPC       = 0x141;
    static constexpr uint16_t SCAUSE     = 0x142;
    static constexpr uint16_t STVAL      = 0x143;
    static constexpr uint16_t SIP        = 0x144;
    static constexpr uint16_t STIMECMP   = 0x14D;
    static constexpr uint16_t SATP       = 0x180;
    static constexpr uint16_t SCONTEXT   = 0x5A8;

    // Custom Supervisor Control CSRs (S*ctlModule.sv)
    static constexpr uint16_t SBPCTL     = 0x5C0;
    static constexpr uint16_t SPFCTL     = 0x5C1;
    static constexpr uint16_t SLVPREDCTL = 0x5C2;
    static constexpr uint16_t SMBLOCKCTL = 0x5C3;
    static constexpr uint16_t SRNCTL     = 0x5C4;

    // Hypervisor / VS CSRs
    static constexpr uint16_t VSSTATUS   = 0x200;
    static constexpr uint16_t VSIE       = 0x204;
    static constexpr uint16_t VSTVEC     = 0x205;
    static constexpr uint16_t VSSCRATCH  = 0x240;
    static constexpr uint16_t VSEPC      = 0x241;
    static constexpr uint16_t VSCAUSE    = 0x242;
    static constexpr uint16_t VSTVAL     = 0x243;
    static constexpr uint16_t VSIP       = 0x244;
    static constexpr uint16_t VSTIMECMP  = 0x24D;
    static constexpr uint16_t VSATP      = 0x280;
    static constexpr uint16_t HSTATUS    = 0x600;
    static constexpr uint16_t HEDELEG    = 0x602;
    static constexpr uint16_t HIDELEG    = 0x603;
    static constexpr uint16_t HIE        = 0x604;
    static constexpr uint16_t HTIMEDELTA = 0x605;
    static constexpr uint16_t HCOUNTEREN = 0x606;
    static constexpr uint16_t HGEIE      = 0x607;
    static constexpr uint16_t HENVCFG    = 0x60A;
    static constexpr uint16_t HTVAL      = 0x643;
    static constexpr uint16_t HIP        = 0x644;
    static constexpr uint16_t HVIP       = 0x645;
    static constexpr uint16_t HTINST     = 0x64A;
    static constexpr uint16_t HGATP      = 0x680;
    static constexpr uint16_t HCONTEXT   = 0x6A8;

    // Machine CSRs
    static constexpr uint16_t MSTATUS    = 0x300;
    static constexpr uint16_t MISA       = 0x301;
    static constexpr uint16_t MEDELEG    = 0x302;
    static constexpr uint16_t MIDELEG    = 0x303;
    static constexpr uint16_t MIE        = 0x304;
    static constexpr uint16_t MTVEC      = 0x305;
    static constexpr uint16_t MCOUNTEREN = 0x306;
    static constexpr uint16_t MENVCFG    = 0x30A;
    static constexpr uint16_t MCOUNTINHIBIT = 0x320;
    static constexpr uint16_t MSCRATCH   = 0x340;
    static constexpr uint16_t MEPC       = 0x341;
    static constexpr uint16_t MCAUSE     = 0x342;
    static constexpr uint16_t MTVAL      = 0x343;
    static constexpr uint16_t MIP        = 0x344;

    // PMP & Security CSRs
    static constexpr uint16_t PMPCFG0    = 0x3A0;
    static constexpr uint16_t PMPCFG2    = 0x3A2;
    static constexpr uint16_t PMPCFG4    = 0x3A4;
    static constexpr uint16_t PMPCFG6    = 0x3A6;
    static constexpr uint16_t PMPADDR0   = 0x3B0; // .. 0x3CF (PMPADDR31)
    static constexpr uint16_t MSECCFG    = 0x747;

    // Smrnmi CSRs (used by Flash reset springboard at 0x10000000)
    static constexpr uint16_t MNSCRATCH  = 0x740;
    static constexpr uint16_t MNEPC      = 0x741;
    static constexpr uint16_t MNCAUSE    = 0x742;
    static constexpr uint16_t MNSTATUS   = 0x744;

    // Debug / Trigger CSRs
    static constexpr uint16_t TSELECT    = 0x7A0;
    static constexpr uint16_t TDATA1     = 0x7A1;
    static constexpr uint16_t TDATA2     = 0x7A2;
    static constexpr uint16_t MCONTEXT   = 0x7A8;

    // Machine Counters & Info
    static constexpr uint16_t MCYCLE     = 0xB00;
    static constexpr uint16_t MINSTRET   = 0xB02;
    static constexpr uint16_t MVENDORID  = 0xF11;
    static constexpr uint16_t MARCHID    = 0xF12;
    static constexpr uint16_t MIMPID     = 0xF13;
    static constexpr uint16_t MHARTID    = 0xF14;
    static constexpr uint16_t MCONFIGPTR = 0xF15;
};

struct CsrOpEnc {
    // Matches CSROpType in package.scala
    static constexpr uint16_t JMP  = 0b010000;
    static constexpr uint16_t WFI  = 0b100000;
    static constexpr uint16_t WRT  = 0b001001;
    static constexpr uint16_t SET  = 0b001010;
    static constexpr uint16_t CLR  = 0b001011;
    static constexpr uint16_t WRTI = 0b001101;
    static constexpr uint16_t SETI = 0b001110;
    static constexpr uint16_t CLRI = 0b001111;

    static constexpr uint16_t PRIV_ECALL  = 0x000;
    static constexpr uint16_t PRIV_EBREAK = 0x001;
    static constexpr uint16_t PRIV_SRET   = 0x102;
    static constexpr uint16_t PRIV_MRET   = 0x302;
    static constexpr uint16_t PRIV_MNRET  = 0x702;
    static constexpr uint16_t PRIV_DRET   = 0x7B2;
};

class CsrModule : public XSModule {
public:
    enum class PrivMode : uint8_t { U = 0, S = 1, M = 3 };

    static constexpr uint64_t MSTATUS_SIE  = (1ULL << 1);
    static constexpr uint64_t MSTATUS_MIE  = (1ULL << 3);
    static constexpr uint64_t MSTATUS_SPIE = (1ULL << 5);
    static constexpr uint64_t MSTATUS_MPIE = (1ULL << 7);
    static constexpr uint64_t MSTATUS_SPP  = (1ULL << 8);
    static constexpr uint64_t MSTATUS_VS   = (3ULL << 9);
    static constexpr uint64_t MSTATUS_MPP  = (3ULL << 11);
    static constexpr uint64_t MSTATUS_FS   = (3ULL << 13);
    static constexpr uint64_t MSTATUS_MPRV = (1ULL << 17);
    static constexpr uint64_t MSTATUS_SUM  = (1ULL << 18);
    static constexpr uint64_t MSTATUS_MXR  = (1ULL << 19);
    static constexpr uint64_t MSTATUS_TVM  = (1ULL << 20);
    static constexpr uint64_t MSTATUS_TW   = (1ULL << 21);
    static constexpr uint64_t MSTATUS_TSR  = (1ULL << 22);
    static constexpr uint64_t MSTATUS_UXL  = (2ULL << 32);
    static constexpr uint64_t MSTATUS_SXL  = (2ULL << 34);
    static constexpr uint64_t MSTATUS_MPV  = (1ULL << 39);
    static constexpr uint64_t MSTATUS_SD   = (1ULL << 63);
    static constexpr uint64_t VSSTATUS_SDT = (1ULL << 24);

    static constexpr uint64_t SSTATUS_MASK =
        MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP | MSTATUS_VS | MSTATUS_FS |
        MSTATUS_SUM | MSTATUS_MXR | MSTATUS_UXL | MSTATUS_SD;

    static constexpr uint64_t VSSTATUS_WR_MASK =
        MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP | MSTATUS_VS | MSTATUS_FS |
        MSTATUS_SUM | MSTATUS_MXR | VSSTATUS_SDT;

    // RV64GCBVHSU MISA: MXL=2, B(1), C(2), D(3), F(5), H(7), I(8), M(12), S(18), U(20), V(21)
    static constexpr uint64_t DEFAULT_MISA     = (2ULL << 62) | 0x003411AFULL;
    // Smrnmi reset state: NMIE=0 (bit 3=0 until mnret sets bit 3=1), MNPP=3 (bits 12:11 = 3)
    static constexpr uint64_t DEFAULT_MNSTATUS = 0ULL; // Exact MnstatusModule.sv:66-69 reset (NMIE=0, MNPV=0, MNPP=0)

    // Exact custom CSR reset defaults from S*ctlModule.sv
    static constexpr uint64_t RESET_SBPCTL     = 0x000000000000007FULL;
    static constexpr uint64_t RESET_SPFCTL     = 0x00000007003D7B37ULL;
    static constexpr uint64_t RESET_SLVPREDCTL = 0x0000000000000030ULL;
    static constexpr uint64_t RESET_SMBLOCKCTL = 0x0000000040000377ULL;
    static constexpr uint64_t RESET_SRNCTL     = 0x0000000000000005ULL;
    // Exact MenvcfgModule.sv / SenvcfgModule.sv / HenvcfgModule.sv reset defaults
    static constexpr uint64_t RESET_MENVCFG    = (1ULL << 63) | 0xF0ULL;
    static constexpr uint64_t RESET_SENVCFG    = 0xF0ULL;
    static constexpr uint64_t RESET_HENVCFG    = (1ULL << 63) | 0xF0ULL;

    enum class ExecState : uint8_t { Idle = 0, Finish = 1 };

    struct DelayedCsrPipePayload {
        ExuOutputBundle out{};
        bool satpFlush = false;
        uint32_t exceptionVec = 0;
        bool isPerfCnt = false;
    };

    struct TrapTargetBundle {
        uint64_t pc = 0;
        bool raiseIPF = false;
        bool raiseIAF = false;
        bool raiseIGPF = false;
    };

private:
    bool in_reset = true;

    // Architectural CSR Registers (Reg<T>)
    Reg<uint8_t>  priv_reg{static_cast<uint8_t>(PrivMode::M)};
    Reg<uint64_t> mstatus_reg{MSTATUS_UXL | MSTATUS_SXL};
    Reg<uint64_t> misa_reg{DEFAULT_MISA};
    Reg<uint64_t> medeleg_reg{0};
    Reg<uint64_t> mideleg_reg{0};
    Reg<uint64_t> mie_reg{0};
    Reg<uint64_t> mip_reg{0};
    Reg<uint64_t> mtvec_reg{0};
    Reg<uint64_t> mcounteren_reg{0};
    Reg<uint64_t> menvcfg_reg{RESET_MENVCFG};
    Reg<uint64_t> mcountinhibit_reg{0};
    Reg<uint64_t> mscratch_reg{0};
    Reg<uint64_t> mepc_reg{0};
    Reg<uint64_t> mcause_reg{0};
    Reg<uint64_t> mtval_reg{0};

    Reg<uint64_t> stvec_reg{0};
    Reg<uint64_t> scounteren_reg{0};
    Reg<uint64_t> senvcfg_reg{RESET_SENVCFG};
    Reg<uint64_t> sscratch_reg{0};
    Reg<uint64_t> sepc_reg{0};
    Reg<uint64_t> scause_reg{0};
    Reg<uint64_t> stval_reg{0};
    Reg<uint64_t> stimecmp_reg{0xFFFFFFFFFFFFFFFFULL};
    Reg<uint64_t> satp_reg{0};
    Reg<uint64_t> scontext_reg{0};

    // Hypervisor / VS CSRs
    Reg<bool>     virt_reg{false};
    Reg<uint64_t> vsstatus_reg{MSTATUS_UXL};
    Reg<uint64_t> vstvec_reg{0};
    Reg<uint64_t> vsscratch_reg{0};
    Reg<uint64_t> vsepc_reg{0};
    Reg<uint64_t> vscause_reg{0};
    Reg<uint64_t> vstval_reg{0};
    Reg<uint64_t> vstimecmp_reg{0xFFFFFFFFFFFFFFFFULL};
    Reg<uint64_t> vsatp_reg{0};
    Reg<uint64_t> hstatus_reg{2ULL << 32};
    Reg<uint64_t> hedeleg_reg{0};
    Reg<uint64_t> hideleg_reg{0};
    Reg<uint64_t> htimedelta_reg{0};
    Reg<uint64_t> hcounteren_reg{0};
    Reg<uint64_t> hgeie_reg{0};
    Reg<uint64_t> henvcfg_reg{RESET_HENVCFG};
    Reg<uint64_t> htval_reg{0};
    Reg<uint64_t> hvip_reg{0};
    Reg<uint64_t> htinst_reg{0};
    Reg<uint64_t> hgatp_reg{0};
    Reg<uint64_t> hcontext_reg{0};

    // Smrnmi CSRs
    Reg<uint64_t> mnscratch_reg{0};
    Reg<uint64_t> mnepc_reg{0};
    Reg<uint64_t> mncause_reg{0};
    Reg<uint64_t> mnstatus_reg{DEFAULT_MNSTATUS};

    // Custom Supervisor & Machine CSRs (0x5c0..0x5c4, 0x7c0..0x7ff)
    Reg<uint64_t> sbpctl_reg{RESET_SBPCTL};
    Reg<uint64_t> spfctl_reg{RESET_SPFCTL};
    Reg<uint64_t> slvpredctl_reg{RESET_SLVPREDCTL};
    Reg<uint64_t> smblockctl_reg{RESET_SMBLOCKCTL};
    Reg<uint64_t> srnctl_reg{RESET_SRNCTL};
    std::array<Reg<uint64_t>, 64> mcustom_regs{}; // 0x7c0..0x7ff (gcpt.bin)
    std::array<Reg<uint64_t>, 32> mhpmcounter_regs{}; // 0xb03..0xb1f / 0x323..0x33f

    // Trigger / Debug CSRs
    Reg<uint64_t> tselect_reg{0};
    Reg<uint64_t> tdata1_reg{0};
    Reg<uint64_t> tdata2_reg{0};
    Reg<uint64_t> mcontext_reg{0};

    // PMP & Security CSRs
    Reg<uint64_t> mseccfg_reg{0};
    std::array<Reg<uint64_t>, 4> pmpcfg_regs{};
    std::array<Reg<uint64_t>, 32> pmpaddr_regs{};

    // FP & Vector CSRs
    Reg<uint8_t>  fflags_reg{0};
    Reg<uint8_t>  frm_reg{0};
    Reg<uint64_t> vstart_reg{0};
    Reg<uint8_t>  vxsat_reg{0};
    Reg<uint8_t>  vxrm_reg{0};
    Reg<uint64_t> vl_reg{0};
    Reg<uint64_t> vtype_reg{1ULL << 63}; // vill=1 on reset

    // Counters & Time
    Reg<uint64_t> mcycle_reg{0};
    Reg<uint64_t> minstret_reg{0};
    Reg<uint64_t> clintTime_reg{0};

    // Change-detect pulses (1-cycle Delay of previous ASID/VMID/virt)
    Reg<bool> satpChanged_reg{false};
    Reg<bool> vsatpChanged_reg{false};
    Reg<bool> hgatpChanged_reg{false};
    Reg<bool> distributedWenLegal_reg{false};
    struct TlbPmmRegBundle {
        bool mPBMTE = false;
        bool hPBMTE = false;
        uint8_t pmm_mseccfg = 0;
        uint8_t pmm_menvcfg = 0;
        uint8_t pmm_henvcfg = 0;
        uint8_t pmm_hstatus = 0;
        uint8_t pmm_senvcfg = 0;
    };
    static constexpr BackendCsrToDecodeOut makeResetCsrToDecode() noexcept {
        BackendCsrToDecodeOut d{};
        d.illegalInst_fsIsOff = true;
        d.illegalInst_vsIsOff = true;
        return d;
    }
    RegInit<BackendCsrToDecodeOut> csrToDecode_reg{makeResetCsrToDecode()};
    Reg<TlbPmmRegBundle> tlbPmm_reg{};

    // 1:1 ExeUnitImp.sv:1844,1942 2-cycle DelayN on robio.exception and robDeqPtr
    DelayN<BackendRobExceptionIn, 2> robException_delay{};
    DelayN<RobPtr, 2> robDeqPtr_delay{};

    // 1:1 NewCSR.scala:1190-1208 delayedPcFromXtvec + trapTargetUpdate + DataHoldBypass
    RegEnable<uint64_t> delayedPcFromXtvec_reg{0};
    Reg<bool> trapTargetUpdate_reg{false};
    struct DiffArchEventLatch {
        bool isInterrupt = false;
        uint64_t causeNo = 0;
        bool irToHS = false;
        bool irToVS = false;
    };
    RegEnable<DiffArchEventLatch> diffArchEvent_reg{};
    RegEnable<TrapTargetBundle> heldTrapTarget_reg{};

    // 1:1 NewCSR (1c s_idle -> s_finish) + wrapper/CSR.scala 3-cycle non-xret tail DelayN
    Reg<ExecState> state_reg{ExecState::Idle};
    RegEnable<DelayedCsrPipePayload> pending_reg{};
    RegEnable<BackendRedirect> pendingRedirect_reg{};
    RegEnable<bool> isXRet_reg{false};
    RegEnable<uint16_t> waddr_reg{0};
    RegEnable<uint64_t> wdata_reg{0};
    RegEnable<bool> wen_reg{false};
    RegEnable<uint8_t> retOp_reg{0}; // 0=none, 1=mret, 2=sret, 3=mnret, 4=dret

    DelayN<bool, 3> outValid_delay3{false};
    DelayN<DelayedCsrPipePayload, 3> outPayload_delay3{};

    static uint64_t canonicalizeMstatus(uint64_t raw) noexcept {
        uint64_t v = (raw & ~((3ULL << 32) | (3ULL << 34) | MSTATUS_SD)) | MSTATUS_UXL | MSTATUS_SXL;
        bool fsDirty = ((v & MSTATUS_FS) == MSTATUS_FS);
        bool vsDirty = ((v & MSTATUS_VS) == MSTATUS_VS);
        if (fsDirty || vsDirty) v |= MSTATUS_SD;
        return v;
    }

    static uint64_t canonicalizeMenvcfg(uint64_t w, uint64_t cur) noexcept {
        constexpr uint64_t directMask = (1ULL << 63) | (1ULL << 62) | (1ULL << 60) |
                                        (1ULL << 59) | (1ULL << 7)  | (1ULL << 6);
        uint64_t v = w & directMask;
        uint8_t pmm = static_cast<uint8_t>((w >> 32) & 0x3u);
        v |= ((pmm == 0u || pmm == 2u || pmm == 3u) ? (w & (3ULL << 32)) : (cur & (3ULL << 32)));
        uint8_t cbie = static_cast<uint8_t>((w >> 4) & 0x3u);
        v |= ((cbie == 0u || cbie == 1u || cbie == 3u) ? (w & (3ULL << 4)) : (cur & (3ULL << 4)));
        return v;
    }

    static uint64_t canonicalizeSenvcfg(uint64_t w, uint64_t cur) noexcept {
        constexpr uint64_t directMask = (1ULL << 7) | (1ULL << 6);
        uint64_t v = w & directMask;
        uint8_t pmm = static_cast<uint8_t>((w >> 32) & 0x3u);
        v |= ((pmm == 0u || pmm == 2u || pmm == 3u) ? (w & (3ULL << 32)) : (cur & (3ULL << 32)));
        uint8_t cbie = static_cast<uint8_t>((w >> 4) & 0x3u);
        v |= ((cbie == 0u || cbie == 1u || cbie == 3u) ? (w & (3ULL << 4)) : (cur & (3ULL << 4)));
        return v;
    }

    static uint64_t canonicalizeHenvcfg(uint64_t w, uint64_t cur) noexcept {
        constexpr uint64_t directMask = (1ULL << 63) | (1ULL << 62) | (1ULL << 59) |
                                        (1ULL << 7)  | (1ULL << 6);
        uint64_t v = w & directMask;
        uint8_t pmm = static_cast<uint8_t>((w >> 32) & 0x3u);
        v |= ((pmm == 0u || pmm == 2u || pmm == 3u) ? (w & (3ULL << 32)) : (cur & (3ULL << 32)));
        uint8_t cbie = static_cast<uint8_t>((w >> 4) & 0x3u);
        v |= ((cbie == 0u || cbie == 1u || cbie == 3u) ? (w & (3ULL << 4)) : (cur & (3ULL << 4)));
        return v;
    }

    void initDefaultMcustomPMA() noexcept {
        for (auto& r : mcustom_regs) r.q = r.d = 0ULL;
        // Exact PMP.sv:1388-1423 & PMAEntryHandleModule.sv:381-415 reset values for 0x7C0..0x7E7
        mcustom_regs[0x7C4 - 0x7C0].q = mcustom_regs[0x7C4 - 0x7C0].d = 0x0B0B0B0F0B000000ULL;
        mcustom_regs[0x7C6 - 0x7C0].q = mcustom_regs[0x7C6 - 0x7C0].d = 0x186F0B080B0B0B0FULL;
        static constexpr std::array<uint64_t, 13> kPmaAddr19To31 = {
            0x4000000ULL, 0x8000000ULL, 0xC004000ULL, 0xC014000ULL,
            0xE008000ULL, 0xE008400ULL, 0xE008800ULL, 0xE400000ULL,
            0xE400800ULL, 0xE800000ULL, 0x20000000ULL, 0x20000000000ULL,
            0x1FFFFFFFFFFFULL
        };
        for (size_t i = 0; i < kPmaAddr19To31.size(); ++i) {
            size_t slot = (0x7C8 - 0x7C0) + 19 + i;
            mcustom_regs[slot].q = mcustom_regs[slot].d = kPmaAddr19To31[i];
        }
    }

    [[nodiscard]] BackendCsrToDecodeOut computeCombToDecode() const noexcept {
        // Exact 1:1 NewCSR.scala:1579-1617 combinational equations
        const uint64_t mst     = mstatus_reg.read();
        const uint64_t hst     = hstatus_reg.read();
        const uint64_t vst     = readVsstatus();
        const uint64_t menvcfg = menvcfg_reg.read();
        const uint64_t senvcfg = senvcfg_reg.read();
        const uint64_t henvcfg = henvcfg_reg.read();
        const uint8_t  priv    = priv_reg.read();
        const bool     vmode   = isVirtMode();

        const bool isModeM  = (priv == 3u);
        const bool isModeHS = !vmode && (priv == 1u);
        const bool isModeHU = !vmode && (priv == 0u);
        const bool isModeVS = vmode && (priv == 1u);
        const bool isModeVU = vmode && (priv == 0u);

        const bool tvm  = (mst & MSTATUS_TVM) != 0;
        const bool tw   = (mst & MSTATUS_TW) != 0;
        const bool vtvm = ((hst >> 20) & 1u) != 0;
        const bool vtw  = ((hst >> 21) & 1u) != 0;
        const bool hu   = ((hst >> 9)  & 1u) != 0;

        const bool m_cbze  = ((menvcfg >> 7) & 1u) != 0;
        const bool m_cbcfe = ((menvcfg >> 6) & 1u) != 0;
        const uint8_t m_cbie = static_cast<uint8_t>((menvcfg >> 4) & 0x3u);

        const bool s_cbze  = ((senvcfg >> 7) & 1u) != 0;
        const bool s_cbcfe = ((senvcfg >> 6) & 1u) != 0;
        const uint8_t s_cbie = static_cast<uint8_t>((senvcfg >> 4) & 0x3u);

        const bool h_cbze  = ((henvcfg >> 7) & 1u) != 0;
        const bool h_cbcfe = ((henvcfg >> 6) & 1u) != 0;
        const uint8_t h_cbie = static_cast<uint8_t>((henvcfg >> 4) & 0x3u);

        const uint8_t frm = frm_reg.read();

        BackendCsrToDecodeOut d{};
        d.illegalInst_sfenceVMA  = (isModeHS && tvm) || isModeHU;
        d.virtualInst_sfenceVMA  = (isModeVS && vtvm) || isModeVU;
        d.illegalInst_sfencePart = isModeHU;
        d.virtualInst_sfencePart = isModeVU;
        d.illegalInst_hfenceGVMA = (isModeHS && tvm) || isModeHU;
        d.illegalInst_hfenceVVMA = isModeHU;
        d.virtualInst_hfence     = isModeVS || isModeVU;
        d.illegalInst_hlsv       = isModeHU && !hu;
        d.virtualInst_hlsv       = isModeVS || isModeVU;
        d.illegalInst_fsIsOff    = ((mst & MSTATUS_FS) == 0) || ((isModeVS || isModeVU) && ((vst & MSTATUS_FS) == 0));
        d.illegalInst_vsIsOff    = ((mst & MSTATUS_VS) == 0) || ((isModeVS || isModeVU) && ((vst & MSTATUS_VS) == 0));
        d.illegalInst_wfi        = isModeHU || (!isModeM && tw);
        d.virtualInst_wfi        = (isModeVS && !tw && vtw) || (isModeVU && !tw);
        d.illegalInst_wrs_nto    = !isModeM && tw;
        d.virtualInst_wrs_nto    = vmode && !tw && vtw;
        d.illegalInst_frm        = (frm >= 5u && frm != 7u);

        d.illegalInst_cboZ  = (!isModeM && !m_cbze) || (isModeHU && !s_cbze);
        d.virtualInst_cboZ  = m_cbze && ((isModeVS && !h_cbze) || (isModeVU && !(h_cbze && s_cbze)));
        d.illegalInst_cboCF = (!isModeM && !m_cbcfe) || (isModeHU && !s_cbcfe);
        d.virtualInst_cboCF = m_cbcfe && ((isModeVS && !h_cbcfe) || (isModeVU && !(h_cbcfe && s_cbcfe)));
        d.illegalInst_cboI  = (!isModeM && m_cbie == 0u) || (isModeHU && s_cbie == 0u);
        d.virtualInst_cboI  = (m_cbie != 0u) &&
                              ((isModeVS && h_cbie == 0u) || (isModeVU && (h_cbie == 0u || s_cbie == 0u)));
        d.special_cboI2F    = !d.illegalInst_cboI && !d.virtualInst_cboI &&
                              ((m_cbie == 1u && !isModeM) ||
                               (s_cbie == 1u && (isModeHU || isModeVU)) ||
                               (h_cbie == 1u && (isModeVS || isModeVU)));
        return d;
    }

    [[nodiscard]] TlbPmmRegBundle computeCombTlbPmm() const noexcept {
        const uint64_t menv = menvcfg_reg.read();
        const uint64_t henv = henvcfg_reg.read();
        TlbPmmRegBundle p{};
        p.mPBMTE = ((menv >> 62) & 1u) != 0;
        p.hPBMTE = (((menv >> 62) & 1u) != 0) && (((henv >> 62) & 1u) != 0);
        p.pmm_mseccfg = static_cast<uint8_t>((mseccfg_reg.read() >> 32) & 0x3u);
        p.pmm_menvcfg = static_cast<uint8_t>((menv >> 32) & 0x3u);
        p.pmm_henvcfg = static_cast<uint8_t>((henv >> 32) & 0x3u);
        p.pmm_hstatus = static_cast<uint8_t>((hstatus_reg.read() >> 48) & 0x3u);
        p.pmm_senvcfg = static_cast<uint8_t>((senvcfg_reg.read() >> 32) & 0x3u);
        return p;
    }

    // 1:1 VSstatusModule.sv: writable mask + UXL=2 + DTE-gated SDT->SIE clear + SD=(FS==3 || VS==3)
    static uint64_t canonicalizeVsstatus(uint64_t raw, uint64_t menvcfg, uint64_t henvcfg) noexcept {
        bool dteEn = (((menvcfg >> 59) & 1u) != 0) && (((henvcfg >> 59) & 1u) != 0);
        uint64_t v = (raw & VSSTATUS_WR_MASK) | MSTATUS_UXL;
        if (dteEn && ((raw & VSSTATUS_SDT) != 0)) {
            v &= ~MSTATUS_SIE;
        }
        bool fsDirty = ((v & MSTATUS_FS) == MSTATUS_FS);
        bool vsDirty = ((v & MSTATUS_VS) == MSTATUS_VS);
        if (fsDirty || vsDirty) v |= MSTATUS_SD;
        return v;
    }

    [[nodiscard]] bool isVirtMode() const noexcept {
        return virt_reg.read() && (priv_reg.read() < 3u);
    }
    [[nodiscard]] bool isModeVS() const noexcept {
        return virt_reg.read() && (priv_reg.read() == 1u);
    }
    [[nodiscard]] uint64_t readVsstatus() const noexcept {
        uint64_t v = vsstatus_reg.read();
        bool dteEn = (((menvcfg_reg.read() >> 59) & 1u) != 0) && (((henvcfg_reg.read() >> 59) & 1u) != 0);
        if (!dteEn) v &= ~VSSTATUS_SDT;
        v = (v & ~MSTATUS_SD) | MSTATUS_UXL;
        if (((v & MSTATUS_FS) == MSTATUS_FS) || ((v & MSTATUS_VS) == MSTATUS_VS)) {
            v |= MSTATUS_SD;
        }
        return v;
    }

    static uint64_t canonicalizeSatp(uint64_t raw, uint64_t oldVal) noexcept {
        uint8_t mode = static_cast<uint8_t>((raw >> 60) & 0xFu);
        if (mode == 0 || mode == 8 || mode == 9) {
            return raw;
        }
        return oldVal;
    }

    static uint64_t computeTrapVecTarget(uint64_t tvec, bool isInterrupt, uint64_t causeCode) noexcept {
        uint64_t base = tvec & ~3ULL;
        uint8_t mode = static_cast<uint8_t>(tvec & 3ULL);
        if (mode == 1 && isInterrupt) {
            return base + (causeCode << 2);
        }
        return base;
    }

    void unpackCustomCSRCtrl() noexcept {
        uint64_t sbp = sbpctl_reg.read();
        io_customCtrl.ubtb_enable   = (sbp >> 0) & 1u;
        io_customCtrl.abtb_enable   = (sbp >> 1) & 1u;
        io_customCtrl.mbtb_enable   = (sbp >> 2) & 1u;
        io_customCtrl.tage_enable   = (sbp >> 3) & 1u;
        io_customCtrl.sc_enable     = (sbp >> 4) & 1u;
        io_customCtrl.ittage_enable = (sbp >> 5) & 1u;
        io_customCtrl.ras_enable    = (sbp >> 6) & 1u;

        uint64_t spf = spfctl_reg.read();
        io_customCtrl.l1I_pf_enable           = (spf >> 0) & 1u;
        io_customCtrl.l2_pf_enable            = (spf >> 1) & 1u;
        io_customCtrl.l1D_pf_enable           = (spf >> 2) & 1u;
        io_customCtrl.l1D_pf_train_on_hit     = (spf >> 3) & 1u;
        io_customCtrl.l1D_pf_enable_agt       = (spf >> 4) & 1u;
        io_customCtrl.l1D_pf_enable_pht       = (spf >> 5) & 1u;
        io_customCtrl.l1D_pf_active_threshold = static_cast<uint8_t>((spf >> 6) & 0xFu);
        io_customCtrl.l1D_pf_active_stride    = static_cast<uint8_t>((spf >> 10) & 0x3Fu);
        io_customCtrl.l1D_pf_enable_stride    = (spf >> 16) & 1u;
        io_customCtrl.l2_pf_store_only        = (spf >> 17) & 1u;
        io_customCtrl.l2_pf_recv_enable       = (spf >> 18) & 1u;
        io_customCtrl.l2_pf_pbop_enable       = (spf >> 19) & 1u;
        io_customCtrl.l2_pf_vbop_enable       = (spf >> 20) & 1u;
        io_customCtrl.l2_pf_tp_enable         = (spf >> 21) & 1u;
        io_customCtrl.l2_pf_delay_latency     = static_cast<uint16_t>((spf >> 22) & 0x3FFu);
        io_customCtrl.l1D_pf_berti_enable     = (spf >> 32) & 1u;
        io_customCtrl.l1D_pf_stream_enable    = (spf >> 33) & 1u;
        io_customCtrl.l2_pf_cdp_enable        = (spf >> 34) & 1u;

        uint64_t slv = slvpredctl_reg.read();
        io_customCtrl.lvpred_disable          = (slv >> 0) & 1u;
        io_customCtrl.no_spec_load            = (slv >> 1) & 1u;
        io_customCtrl.storeset_wait_store     = (slv >> 2) & 1u;
        io_customCtrl.storeset_no_fast_wakeup = (slv >> 3) & 1u;
        io_customCtrl.lvpred_timeout          = static_cast<uint8_t>((slv >> 4) & 0x1Fu);

        uint64_t smb = smblockctl_reg.read();
        io_customCtrl.sbuffer_threshold                = static_cast<uint8_t>(smb & 0xFu);
        io_customCtrl.ldld_vio_check_enable            = (smb >> 4) & 1u;
        io_customCtrl.soft_prefetch_enable             = (smb >> 5) & 1u;
        io_customCtrl.cache_error_enable               = (smb >> 6) & 1u;
        io_customCtrl.uncache_write_outstanding_enable = (smb >> 7) & 1u;
        io_customCtrl.hd_misalign_st_enable            = (smb >> 8) & 1u;
        io_customCtrl.hd_misalign_ld_enable            = (smb >> 9) & 1u;
        io_customCtrl.sbuffer_timeout                  = static_cast<uint32_t>((smb >> 10) & 0x3FFFFFu);

        uint64_t srn = srnctl_reg.read();
        io_customCtrl.fusion_enable = (srn >> 0) & 1u;
        io_customCtrl.wfi_enable    = (srn >> 2) & 1u;

        // wrapper/CSR.scala:411-413: distribute_csr driven directly by distributedWenLegal & waddrReg/wdataReg
        io_customCtrl.distribute_csr_w_valid = distributedWenLegal_reg.read();
        io_customCtrl.distribute_csr_w_addr  = waddr_reg.read();
        io_customCtrl.distribute_csr_w_data  = wdata_reg.read();

        // wrapper/CSR.scala:421: custom.fsIsOff := csrMod.io.toDecode.illegalInst.fsIsOff (combinational!)
        const auto combDec = computeCombToDecode();
        io_customCtrl.fsIsOff = combDec.illegalInst_fsIsOff;
        io_customCtrl.vsIsOff = combDec.illegalInst_vsIsOff;
        io_customCtrl.singlestep = false;
    }

    void unpackTlbAndDecode() noexcept {
        uint64_t satp  = satp_reg.read();
        uint64_t vsatp = vsatp_reg.read();
        uint64_t hgatp = hgatp_reg.read();
        uint64_t mst   = mstatus_reg.read();
        uint8_t  priv  = priv_reg.read();

        io_tlbCsr.satp_changed = satpChanged_reg.read();
        io_tlbCsr.satp_mode    = static_cast<uint8_t>((satp >> 60) & 0xFu);
        io_tlbCsr.satp_asid    = static_cast<uint16_t>((satp >> 44) & 0xFFFFu);
        io_tlbCsr.satp_ppn     = satp & ((1ULL << 44) - 1ULL);

        io_tlbCsr.vsatp_changed = vsatpChanged_reg.read();
        io_tlbCsr.vsatp_mode    = static_cast<uint8_t>((vsatp >> 60) & 0xFu);
        io_tlbCsr.vsatp_asid    = static_cast<uint16_t>((vsatp >> 44) & 0xFFFFu);
        io_tlbCsr.vsatp_ppn     = vsatp & ((1ULL << 44) - 1ULL);

        io_tlbCsr.hgatp_changed = hgatpChanged_reg.read();
        io_tlbCsr.hgatp_mode    = static_cast<uint8_t>((hgatp >> 60) & 0xFu);
        io_tlbCsr.hgatp_vmid    = static_cast<uint16_t>((hgatp >> 44) & 0xFFFFu);
        io_tlbCsr.hgatp_ppn     = hgatp & ((1ULL << 44) - 1ULL);

        bool vmode = isVirtMode();
        uint64_t vst = readVsstatus();
        io_tlbCsr.priv_mxr   = ((mst & MSTATUS_MXR) != 0);
        io_tlbCsr.priv_sum   = ((mst & MSTATUS_SUM) != 0);
        io_tlbCsr.priv_vmxr  = ((vst & MSTATUS_MXR) != 0);
        io_tlbCsr.priv_vsum  = ((vst & MSTATUS_SUM) != 0);
        io_tlbCsr.priv_spvp  = ((hstatus_reg.read() >> 8) & 1u) != 0;
        io_tlbCsr.priv_virt  = vmode;
        io_tlbCsr.priv_imode = priv;
        // NewCSR.scala:1557-1566: NMIE==0 forces MPRV to behave as 0!
        bool nmieEn = ((mnstatus_reg.read() >> 3) & 1u) != 0;
        io_tlbCsr.priv_dmode = (((mst & MSTATUS_MPRV) != 0) && nmieEn)
            ? static_cast<uint8_t>((mst >> 11) & 0x3u)
            : priv;
        const auto pmmReg = tlbPmm_reg.read();
        io_tlbCsr.mPBMTE      = pmmReg.mPBMTE;
        io_tlbCsr.hPBMTE      = pmmReg.hPBMTE;
        io_tlbCsr.pmm_mseccfg = pmmReg.pmm_mseccfg;
        io_tlbCsr.pmm_menvcfg = pmmReg.pmm_menvcfg;
        io_tlbCsr.pmm_henvcfg = pmmReg.pmm_henvcfg;
        io_tlbCsr.pmm_hstatus = pmmReg.pmm_hstatus;
        io_tlbCsr.pmm_senvcfg = pmmReg.pmm_senvcfg;

        uint8_t effItlbMode = vmode ? io_tlbCsr.vsatp_mode : io_tlbCsr.satp_mode;
        io_instrAddrTransType_sv39 = (priv < 3) && (effItlbMode == 8);
        io_instrAddrTransType_sv48 = (priv < 3) && (effItlbMode == 9);

        // wrapper/CSR.scala:426: csrToDecode := RegNext(csrMod.io.toDecode)
        io_csrToDecode = csrToDecode_reg.read();
    }

public:
    // Top / ROB / MemBlock / External Interrupt Inputs
    uint8_t io_hartId = 0;
    Valid<uint64_t> io_clintTime{};
    BackendExternalInterruptIn io_extIntr{};
    BackendRobExceptionIn io_robException{};
    BackendRobCommitCsrIn io_robCommit{};
    Valid<uint64_t> io_vpuVl{};
    uint64_t io_memExceptionVAddr = 0;
    uint64_t io_memExceptionGPAddr = 0;
    bool io_memExceptionIsForVSnonLeafPTE = false;

    // Legacy compatibility inputs (still wired into commit logic)
    uint8_t io_retiredCount = 0;
    uint8_t io_fflagsSet = 0;
    bool io_fpuDirty = false;
    Valid<RedirectBundle> io_flush{};

    // ExeUnit E0 <-> CSR Decoupled Interface
    Decoupled<ExuInputBundle> io_in{};
    Decoupled<ExuOutputBundle> io_out{};

    // Outputs to IssueQueue / WbDataPath / CtrlBlock / MemBlock / Frontend
    bool io_outValidAhead3Cycle = false;
    bool io_outRfWenAhead3Cycle = false;
    uint8_t io_outPdestAhead3Cycle = 0;
    RobPtr io_outRobIdxAhead3Cycle{};
    Valid<BackendRedirect> io_redirectOut{};
    bool io_satpFlushOut = false;
    uint32_t io_exceptionVecOut = 0;
    bool io_isPerfCntOut = false;

    bool io_satpChanged = false;
    bool io_intrBitSet = false;
    bool io_wfiEvent = false;
    bool io_criticalErrorState = false;
    uint64_t io_trapTargetPc = 0;
    bool io_trapTargetRaiseIPF = false;
    bool io_trapTargetRaiseIAF = false;
    bool io_trapTargetRaiseIGPF = false;
    bool io_instrAddrTransType_sv39 = false;
    bool io_instrAddrTransType_sv48 = false;

    BackendCustomCSRCtrl io_customCtrl{};
    BackendTlbCsrBundle io_tlbCsr{};
    BackendCsrToDecodeOut io_csrToDecode{};

    CsrModule() {
        for (auto& r : pmpaddr_regs) r = Reg<uint64_t>(0);
        for (auto& r : mcustom_regs) r = Reg<uint64_t>(0);
        for (auto& r : mhpmcounter_regs) r = Reg<uint64_t>(0);
        io_out.ready = true;
        reset(true);
    }

    void reset(bool rst) override {
        in_reset = rst;
        if (rst) {
            priv_reg.reset();
            mstatus_reg.reset();
            misa_reg.reset();
            medeleg_reg.reset();
            mideleg_reg.reset();
            mie_reg.reset();
            mip_reg.reset();
            mtvec_reg.reset();
            mcounteren_reg.reset();
            menvcfg_reg.reset();
            mcountinhibit_reg.reset();
            mscratch_reg.reset();
            mepc_reg.reset();
            mcause_reg.reset();
            mtval_reg.reset();

            stvec_reg.reset();
            scounteren_reg.reset();
            senvcfg_reg.reset();
            sscratch_reg.reset();
            sepc_reg.reset();
            scause_reg.reset();
            stval_reg.reset();
            stimecmp_reg.reset();
            satp_reg.reset();
            scontext_reg.reset();

            virt_reg.reset();
            vsstatus_reg.reset();
            vstvec_reg.reset();
            vsscratch_reg.reset();
            vsepc_reg.reset();
            vscause_reg.reset();
            vstval_reg.reset();
            vstimecmp_reg.reset();
            vsatp_reg.reset();
            hstatus_reg.reset();
            hedeleg_reg.reset();
            hideleg_reg.reset();
            htimedelta_reg.reset();
            hcounteren_reg.reset();
            hgeie_reg.reset();
            henvcfg_reg.reset();
            htval_reg.reset();
            hvip_reg.reset();
            htinst_reg.reset();
            hgatp_reg.reset();
            hcontext_reg.reset();

            mnscratch_reg.reset();
            mnepc_reg.reset();
            mncause_reg.reset();
            mnstatus_reg.reset();

            sbpctl_reg.reset();
            spfctl_reg.reset();
            slvpredctl_reg.reset();
            smblockctl_reg.reset();
            srnctl_reg.reset();
            initDefaultMcustomPMA();
            for (auto& r : mhpmcounter_regs) r.reset();

            tselect_reg.reset();
            tdata1_reg.reset();
            tdata2_reg.reset();
            mcontext_reg.reset();

            mseccfg_reg.reset();
            for (auto& r : pmpcfg_regs) r.reset();
            for (auto& r : pmpaddr_regs) r.reset();

            fflags_reg.reset();
            frm_reg.reset();
            vstart_reg.reset();
            vxsat_reg.reset();
            vxrm_reg.reset();
            vl_reg.reset();
            vtype_reg.reset();

            mcycle_reg.reset();
            minstret_reg.reset();
            clintTime_reg.reset();

            satpChanged_reg.reset();
            vsatpChanged_reg.reset();
            hgatpChanged_reg.reset();
            distributedWenLegal_reg.reset();
            csrToDecode_reg.reset();
            tlbPmm_reg.reset();

            robException_delay.reset();
            robDeqPtr_delay.reset();
            delayedPcFromXtvec_reg.reset();
            trapTargetUpdate_reg.reset();
            diffArchEvent_reg.reset();
            heldTrapTarget_reg.reset();

            state_reg.reset();
            pending_reg.reset();
            pendingRedirect_reg.reset();
            isXRet_reg.reset();
            waddr_reg.reset();
            wdata_reg.reset();
            wen_reg.reset();
            retOp_reg.reset();

            outValid_delay3.reset(false);
            outPayload_delay3.reset(DelayedCsrPipePayload{});
        }
        evalComb();
    }

    [[nodiscard]] uint64_t readCsr(uint16_t addr) const noexcept {
        switch (addr) {
        case CsrAddr::FFLAGS:     return fflags_reg.read() & 0x1Fu;
        case CsrAddr::FRM:        return frm_reg.read() & 0x7u;
        case CsrAddr::FCSR:       return ((static_cast<uint64_t>(frm_reg.read() & 0x7u) << 5) |
                                          (fflags_reg.read() & 0x1Fu));
        case CsrAddr::VSTART:     return vstart_reg.read();
        case CsrAddr::VXSAT:      return vxsat_reg.read() & 0x1u;
        case CsrAddr::VXRM:       return vxrm_reg.read() & 0x3u;
        case CsrAddr::VCSR:       return ((static_cast<uint64_t>(vxrm_reg.read() & 0x3u) << 1) |
                                          (vxsat_reg.read() & 0x1u));
        case CsrAddr::VL:         return io_vpuVl.valid ? io_vpuVl.bits : vl_reg.read();
        case CsrAddr::VTYPE:      return vtype_reg.read();
        case CsrAddr::VLENB:      return DefaultConfigParams::VLEN / 8; // 16 bytes (128b)
        case CsrAddr::CYCLE:
        case CsrAddr::MCYCLE:     return mcycle_reg.read();
        case CsrAddr::TIME:       return clintTime_reg.read();
        case CsrAddr::INSTRET:
        case CsrAddr::MINSTRET:   return minstret_reg.read();

        case CsrAddr::SSTATUS:    return isModeVS() ? readVsstatus() : (mstatus_reg.read() & SSTATUS_MASK);
        case CsrAddr::SIE:        return isModeVS() ? ((mie_reg.read() & hideleg_reg.read()) >> 1)
                                                    : (mie_reg.read() & mideleg_reg.read());
        case CsrAddr::STVEC:      return isModeVS() ? vstvec_reg.read()    : stvec_reg.read();
        case CsrAddr::SCOUNTEREN: return scounteren_reg.read();
        case CsrAddr::SENVCFG:    return senvcfg_reg.read();
        case CsrAddr::SSCRATCH:   return isModeVS() ? vsscratch_reg.read() : sscratch_reg.read();
        case CsrAddr::SEPC:       return isModeVS() ? vsepc_reg.read()     : sepc_reg.read();
        case CsrAddr::SCAUSE:     return isModeVS() ? vscause_reg.read()   : scause_reg.read();
        case CsrAddr::STVAL:      return isModeVS() ? vstval_reg.read()    : stval_reg.read();
        case CsrAddr::SIP:        return isModeVS() ? (((effectiveMip() | hvip_reg.read()) & hideleg_reg.read()) >> 1)
                                                    : (effectiveMip() & mideleg_reg.read());
        case CsrAddr::STIMECMP:   return isModeVS() ? vstimecmp_reg.read() : stimecmp_reg.read();
        case CsrAddr::SATP:       return isModeVS() ? vsatp_reg.read()     : satp_reg.read();
        case CsrAddr::SCONTEXT:   return scontext_reg.read();

        case CsrAddr::SBPCTL:     return sbpctl_reg.read();
        case CsrAddr::SPFCTL:     return spfctl_reg.read();
        case CsrAddr::SLVPREDCTL: return slvpredctl_reg.read();
        case CsrAddr::SMBLOCKCTL: return smblockctl_reg.read();
        case CsrAddr::SRNCTL:     return srnctl_reg.read();

        case CsrAddr::VSSTATUS:   return readVsstatus();
        case CsrAddr::VSIE:       return (mie_reg.read() & hideleg_reg.read()) >> 1;
        case CsrAddr::VSTVEC:     return vstvec_reg.read();
        case CsrAddr::VSSCRATCH:  return vsscratch_reg.read();
        case CsrAddr::VSEPC:      return vsepc_reg.read();
        case CsrAddr::VSCAUSE:    return vscause_reg.read();
        case CsrAddr::VSTVAL:     return vstval_reg.read();
        case CsrAddr::VSIP:       return ((effectiveMip() | hvip_reg.read()) & hideleg_reg.read()) >> 1;
        case CsrAddr::VSTIMECMP:  return vstimecmp_reg.read();
        case CsrAddr::VSATP:      return vsatp_reg.read();
        case CsrAddr::HSTATUS:    return hstatus_reg.read();
        case CsrAddr::HEDELEG:    return hedeleg_reg.read();
        case CsrAddr::HIDELEG:    return hideleg_reg.read();
        case CsrAddr::HIE:        return mie_reg.read() & 0x1444ULL;
        case CsrAddr::HTIMEDELTA: return htimedelta_reg.read();
        case CsrAddr::HCOUNTEREN: return hcounteren_reg.read();
        case CsrAddr::HGEIE:      return hgeie_reg.read();
        case CsrAddr::HENVCFG: {
            constexpr uint64_t mMask = (1ULL << 63) | (1ULL << 62) | (1ULL << 59);
            uint64_t h = henvcfg_reg.read();
            return (h & ~mMask) | (h & menvcfg_reg.read() & mMask);
        }
        case CsrAddr::HTVAL:      return htval_reg.read();
        case CsrAddr::HIP:        return (effectiveMip() | hvip_reg.read()) & 0x1444ULL;
        case CsrAddr::HVIP:       return hvip_reg.read();
        case CsrAddr::HTINST:     return htinst_reg.read();
        case CsrAddr::HGATP:      return hgatp_reg.read();
        case CsrAddr::HCONTEXT:   return hcontext_reg.read();

        case CsrAddr::MSTATUS:    return mstatus_reg.read();
        case CsrAddr::MISA:       return misa_reg.read();
        case CsrAddr::MEDELEG:    return medeleg_reg.read();
        case CsrAddr::MIDELEG:    return mideleg_reg.read();
        case CsrAddr::MIE:        return mie_reg.read();
        case CsrAddr::MTVEC:      return mtvec_reg.read();
        case CsrAddr::MCOUNTEREN: return mcounteren_reg.read();
        case CsrAddr::MENVCFG:    return menvcfg_reg.read();
        case CsrAddr::MCOUNTINHIBIT: return mcountinhibit_reg.read();
        case CsrAddr::MSCRATCH:   return mscratch_reg.read();
        case CsrAddr::MEPC:       return mepc_reg.read();
        case CsrAddr::MCAUSE:     return mcause_reg.read();
        case CsrAddr::MTVAL:      return mtval_reg.read();
        case CsrAddr::MIP:        return effectiveMip();

        case CsrAddr::PMPCFG0:    return pmpcfg_regs[0].read();
        case CsrAddr::PMPCFG2:    return pmpcfg_regs[1].read();
        case CsrAddr::PMPCFG4:    return pmpcfg_regs[2].read();
        case CsrAddr::PMPCFG6:    return pmpcfg_regs[3].read();

        case CsrAddr::MNSCRATCH:  return mnscratch_reg.read();
        case CsrAddr::MNEPC:      return mnepc_reg.read();
        case CsrAddr::MNCAUSE:    return mncause_reg.read();
        case CsrAddr::MNSTATUS:   return mnstatus_reg.read();
        case CsrAddr::MSECCFG:    return mseccfg_reg.read();

        case CsrAddr::TSELECT:    return tselect_reg.read();
        case CsrAddr::TDATA1:     return tdata1_reg.read();
        case CsrAddr::TDATA2:     return tdata2_reg.read();
        case CsrAddr::MCONTEXT:   return mcontext_reg.read();

        case CsrAddr::MVENDORID:  return 0ULL;
        case CsrAddr::MARCHID:    return 25ULL;
        case CsrAddr::MIMPID:     return 0ULL;
        case CsrAddr::MHARTID:    return static_cast<uint64_t>(io_hartId);
        case CsrAddr::MCONFIGPTR: return 0ULL;
        default:
            if (addr >= CsrAddr::PMPADDR0 && addr < CsrAddr::PMPADDR0 + 32) {
                return pmpaddr_regs[addr - CsrAddr::PMPADDR0].read();
            }
            if (addr >= 0x7C0u && addr <= 0x7FFu) {
                return mcustom_regs[addr - 0x7C0u].read();
            }
            if (addr >= 0xB03u && addr <= 0xB1Fu) {
                return mhpmcounter_regs[addr - 0xB00u].read();
            }
            if (addr >= 0xC03u && addr <= 0xC1Fu) {
                return mhpmcounter_regs[addr - 0xC00u].read();
            }
            return 0ULL;
        }
    }

    [[nodiscard]] uint64_t effectiveMip() const noexcept {
        uint64_t mip = mip_reg.read();
        if (io_extIntr.meip) mip |= (1ULL << 11);
        if (io_extIntr.seip) mip |= (1ULL << 9);
        if (io_extIntr.mtip) mip |= (1ULL << 7);
        if (io_extIntr.msip) mip |= (1ULL << 3);
        // Sstc stimecmp timer interrupt (bit 5 STIP) when menvcfg.STCE (bit 63) enabled
        if (((menvcfg_reg.read() >> 63) & 1u) != 0 && clintTime_reg.read() >= stimecmp_reg.read()) {
            mip |= (1ULL << 5);
        }
        return mip;
    }

    void evalComb() override {
        unpackCustomCSRCtrl();
        unpackTlbAndDecode();

        // 1. Snapshot current CSR state into next-cycle wires
        uint8_t  nextPriv     = priv_reg.read();
        bool     nextVirt     = virt_reg.read();
        uint64_t nextMstatus  = mstatus_reg.read();
        uint64_t nextMisa     = misa_reg.read();
        uint64_t nextMedeleg  = medeleg_reg.read();
        uint64_t nextMideleg  = mideleg_reg.read();
        uint64_t nextMie      = mie_reg.read();
        uint64_t nextMip      = mip_reg.read();
        uint64_t nextMtvec    = mtvec_reg.read();
        uint64_t nextMcntEn   = mcounteren_reg.read();
        uint64_t nextMenvcfg  = menvcfg_reg.read();
        uint64_t nextMcntInh  = mcountinhibit_reg.read();
        uint64_t nextMscratch = mscratch_reg.read();
        uint64_t nextMepc     = mepc_reg.read();
        uint64_t nextMcause   = mcause_reg.read();
        uint64_t nextMtval    = mtval_reg.read();

        uint64_t nextStvec    = stvec_reg.read();
        uint64_t nextScntEn   = scounteren_reg.read();
        uint64_t nextSenvcfg  = senvcfg_reg.read();
        uint64_t nextSscratch = sscratch_reg.read();
        uint64_t nextSepc     = sepc_reg.read();
        uint64_t nextScause   = scause_reg.read();
        uint64_t nextStval    = stval_reg.read();
        uint64_t nextStimecmp = stimecmp_reg.read();
        uint64_t nextSatp     = satp_reg.read();
        uint64_t nextScontext = scontext_reg.read();

        uint64_t nextVsstatus   = vsstatus_reg.read();
        uint64_t nextVstvec     = vstvec_reg.read();
        uint64_t nextVsscratch  = vsscratch_reg.read();
        uint64_t nextVsepc      = vsepc_reg.read();
        uint64_t nextVscause    = vscause_reg.read();
        uint64_t nextVstval     = vstval_reg.read();
        uint64_t nextVstimecmp  = vstimecmp_reg.read();
        uint64_t nextVsatp      = vsatp_reg.read();
        uint64_t nextHstatus    = hstatus_reg.read();
        uint64_t nextHedeleg    = hedeleg_reg.read();
        uint64_t nextHideleg    = hideleg_reg.read();
        uint64_t nextHtimedelta = htimedelta_reg.read();
        uint64_t nextHcounteren = hcounteren_reg.read();
        uint64_t nextHgeie      = hgeie_reg.read();
        uint64_t nextHenvcfg    = henvcfg_reg.read();
        uint64_t nextHtval      = htval_reg.read();
        uint64_t nextHvip       = hvip_reg.read();
        uint64_t nextHtinst     = htinst_reg.read();
        uint64_t nextHgatp      = hgatp_reg.read();
        uint64_t nextHcontext   = hcontext_reg.read();

        uint64_t nextMnscratch = mnscratch_reg.read();
        uint64_t nextMnepc     = mnepc_reg.read();
        uint64_t nextMncause   = mncause_reg.read();
        uint64_t nextMnstatus  = mnstatus_reg.read();

        uint64_t nextSbpctl     = sbpctl_reg.read();
        uint64_t nextSpfctl     = spfctl_reg.read();
        uint64_t nextSlvpredctl = slvpredctl_reg.read();
        uint64_t nextSmblockctl = smblockctl_reg.read();
        uint64_t nextSrnctl     = srnctl_reg.read();

        uint64_t nextTselect  = tselect_reg.read();
        uint64_t nextTdata1   = tdata1_reg.read();
        uint64_t nextTdata2   = tdata2_reg.read();
        uint64_t nextMcontext = mcontext_reg.read();

        uint64_t nextMseccfg = mseccfg_reg.read();
        std::array<uint64_t, 4> nextPmpcfg{};
        for (size_t i = 0; i < 4; ++i) nextPmpcfg[i] = pmpcfg_regs[i].read();
        std::array<uint64_t, 32> nextPmpaddr{};
        for (size_t i = 0; i < 32; ++i) nextPmpaddr[i] = pmpaddr_regs[i].read();
        std::array<uint64_t, 64> nextMcustom{};
        for (size_t i = 0; i < 64; ++i) nextMcustom[i] = mcustom_regs[i].read();

        uint8_t nextFflags = fflags_reg.read() | (io_fflagsSet & 0x1Fu);
        if (io_robCommit.fflags.valid) {
            nextFflags |= (io_robCommit.fflags.bits & 0x1Fu);
        }
        uint8_t  nextFrm    = frm_reg.read();
        uint64_t nextVstart = vstart_reg.read();
        if (io_robCommit.vstart.valid) nextVstart = io_robCommit.vstart.bits;
        uint8_t  nextVxsat  = vxsat_reg.read();
        if (io_robCommit.vxsat.valid && io_robCommit.vxsat.bits) nextVxsat = 1u;
        uint8_t  nextVxrm   = vxrm_reg.read();
        uint64_t nextVl     = vl_reg.read();
        uint64_t nextVtype  = vtype_reg.read();
        if (io_robCommit.vtype.valid) {
            nextVtype = io_robCommit.vtype.bits;
            nextVl    = io_robCommit.vl;
        }

        if (io_fpuDirty || io_fflagsSet != 0 || io_robCommit.dirty_fs || io_robCommit.fflags.valid) {
            nextMstatus = canonicalizeMstatus(nextMstatus | MSTATUS_FS);
            if (isVirtMode()) {
                nextVsstatus = canonicalizeVsstatus(nextVsstatus | MSTATUS_FS, nextMenvcfg, nextHenvcfg);
            }
        }
        if (io_robCommit.dirty_vs || (io_robCommit.vstart.valid && io_robCommit.vstart.bits != 0)) {
            if (io_robCommit.dirty_vs) {
                nextMstatus = canonicalizeMstatus(nextMstatus | MSTATUS_VS);
            }
            if (isVirtMode()) {
                nextVsstatus = canonicalizeVsstatus(nextVsstatus | MSTATUS_VS, nextMenvcfg, nextHenvcfg);
            }
        }

        uint64_t nextClintTime = io_clintTime.valid ? io_clintTime.bits : clintTime_reg.read();
        clintTime_reg.write(nextClintTime);

        bool cycInh = (mcountinhibit_reg.read() & 0x1u) != 0;
        bool irInh  = (mcountinhibit_reg.read() & 0x4u) != 0;
        uint8_t retired = io_robCommit.retiredInstr + io_retiredCount;
        mcycle_reg.write(mcycle_reg.read() + (cycInh ? 0ULL : 1ULL));
        minstret_reg.write(minstret_reg.read() + (irInh ? 0ULL : static_cast<uint64_t>(retired)));

        // Interrupt evaluation (M-mode & S-mode)
        uint64_t mipEff = effectiveMip();
        uint64_t pendingAndEnabled = mipEff & mie_reg.read();
        bool nmie = ((mnstatus_reg.read() >> 3) & 1u) != 0;
        uint64_t mInts = pendingAndEnabled & ~mideleg_reg.read();
        uint64_t sInts = pendingAndEnabled & mideleg_reg.read();
        bool mIntEn = (priv_reg.read() < 3) || ((mstatus_reg.read() & MSTATUS_MIE) != 0);
        bool sIntEn = (priv_reg.read() < 1) || (priv_reg.read() == 1 && ((mstatus_reg.read() & MSTATUS_SIE) != 0));
        io_intrBitSet = nmie && ((mInts != 0 && mIntEn) || (sInts != 0 && sIntEn));
        io_wfiEvent   = (pendingAndEnabled != 0) || io_extIntr.nmi_31 || io_extIntr.nmi_43 || io_extIntr.debug;

        // 2-cycle delayed ROB exception / trap entry (ExeUnitImp.sv:1844)
        const auto& excp = robException_delay.evalComb(io_robException);
        (void)robDeqPtr_delay.evalComb(io_robCommit.robDeqPtr);

        bool nextSatpChanged  = false;
        bool nextVsatpChanged = false;
        bool nextHgatpChanged = false;
        bool nextDistWenLegal = false;
        io_satpChanged = satpChanged_reg.read();

        // 1:1 NewCSR.scala:1190-1208: evaluate T4/T5+ trapTargetPc DataHoldBypass from post-trap privState
        TrapTargetBundle curTrapTarget = heldTrapTarget_reg.read();
        if (trapTargetUpdate_reg.read()) {
            uint64_t dpc = delayedPcFromXtvec_reg.read();
            bool isM = (priv_reg.read() == 3u);
            bool isV = isVirtMode();
            uint8_t satpMode  = static_cast<uint8_t>((satp_reg.read()  >> 60) & 0xFu);
            uint8_t vsatpMode = static_cast<uint8_t>((vsatp_reg.read() >> 60) & 0xFu);
            uint8_t hgatpMode = static_cast<uint8_t>((hgatp_reg.read() >> 60) & 0xFu);

            bool bare   = isM || (!isV && satpMode == 0u) || (isV && vsatpMode == 0u && hgatpMode == 0u);
            bool sv39   = (!isM && !isV && satpMode == 8u) || (isV && vsatpMode == 8u);
            bool sv48   = (!isM && !isV && satpMode == 9u) || (isV && vsatpMode == 9u);
            bool sv39x4 = isV && (vsatpMode == 0u) && (hgatpMode == 8u);
            bool sv48x4 = isV && (vsatpMode == 0u) && (hgatpMode == 9u);

            uint64_t sext39 = ((dpc >> 38) & 1ULL) ? (~0ULL << 39) : 0ULL;
            uint64_t sext48 = ((dpc >> 47) & 1ULL) ? (~0ULL << 48) : 0ULL;

            TrapTargetBundle nxtTgt{};
            nxtTgt.pc        = dpc;
            nxtTgt.raiseIPF  = (sv39 && ((dpc & (~0ULL << 39)) != sext39)) ||
                               (sv48 && ((dpc & (~0ULL << 48)) != sext48));
            nxtTgt.raiseIAF  = bare && ((dpc >> DefaultConfigParams::PAddrBits) != 0ULL);
            nxtTgt.raiseIGPF = (sv39x4 && ((dpc >> 41) != 0ULL)) ||
                               (sv48x4 && ((dpc >> 50) != 0ULL));
            curTrapTarget = nxtTgt;
            heldTrapTarget_reg.update(nxtTgt, true);
        } else {
            heldTrapTarget_reg.update(heldTrapTarget_reg.read(), false);
        }
        io_trapTargetPc        = curTrapTarget.pc;
        io_trapTargetRaiseIPF  = curTrapTarget.raiseIPF;
        io_trapTargetRaiseIAF  = curTrapTarget.raiseIAF;
        io_trapTargetRaiseIGPF = curTrapTarget.raiseIGPF;

        if (excp.valid) {
            bool isInt = excp.isInterrupt;
            uint64_t causeCode = 0;
            if (isInt && excp.exceptionVec == 0u) {
                static constexpr std::array<uint8_t, 11> kIntrPrio = {
                    11, 3, 7, 9, 1, 5, 12, 10, 2, 6, 13
                };
                uint64_t candInts = (mInts != 0 && mIntEn) ? mInts : pendingAndEnabled;
                for (uint8_t ic : kIntrPrio) {
                    if ((candInts >> ic) & 1ULL) {
                        causeCode = ic;
                        break;
                    }
                }
            } else if (excp.singleStep) {
                causeCode = 3ULL;
            } else {
                static constexpr std::array<uint8_t, 19> kExcpPrio = {
                    3, 12, 20, 1, 2, 22, 0, 8, 9, 10, 11, 4, 6, 13, 15, 21, 23, 5, 7
                };
                for (uint8_t c : kExcpPrio) {
                    if ((excp.exceptionVec >> c) & 1u) {
                        causeCode = c;
                        break;
                    }
                }
            }
            uint64_t fullCause = (isInt ? (1ULL << 63) : 0ULL) | causeCode;
            uint64_t deleg  = isInt ? mideleg_reg.read() : medeleg_reg.read();
            uint64_t hdeleg = isInt ? hideleg_reg.read() : hedeleg_reg.read();
            bool toS  = (priv_reg.read() <= 1) && (((deleg >> causeCode) & 1u) != 0);
            bool toVS = toS && isVirtMode() && (((hdeleg >> causeCode) & 1u) != 0);

            // Determine trap tval
            uint64_t tval = 0;
            if (!isInt) {
                if (causeCode == 4 || causeCode == 5 || causeCode == 6 || causeCode == 7 ||
                    causeCode == 13 || causeCode == 15 || causeCode == 21 || causeCode == 23) {
                    tval = io_memExceptionVAddr;
                } else if (causeCode == 1 || causeCode == 12 || causeCode == 20 || causeCode == 3) {
                    tval = excp.pc + (excp.crossPageIPFFix ? 2ULL : 0ULL);
                } else if (causeCode == 2 || causeCode == 22) {
                    tval = excp.instr;
                }
            }

            uint64_t pcFromXtvec = 0;
            if (toVS) {
                uint64_t vsCauseCode = (isInt && (causeCode == 2 || causeCode == 6 || causeCode == 10))
                    ? (causeCode - 1ULL)
                    : causeCode;
                nextVsepc   = excp.pc;
                nextVscause = (isInt ? (1ULL << 63) : 0ULL) | vsCauseCode;
                nextVstval  = tval;
                bool vsie = (nextVsstatus & MSTATUS_SIE) != 0;
                nextVsstatus &= ~(MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP);
                if (vsie) nextVsstatus |= MSTATUS_SPIE;
                if (priv_reg.read() == 1) nextVsstatus |= MSTATUS_SPP;
                nextVsstatus = canonicalizeVsstatus(nextVsstatus, nextMenvcfg, nextHenvcfg);
                nextVirt = true;
                nextPriv = static_cast<uint8_t>(PrivMode::S);
                pcFromXtvec = computeTrapVecTarget(vstvec_reg.read(), isInt, vsCauseCode);
            } else if (toS) {
                nextSepc   = excp.pc;
                nextScause = fullCause;
                nextStval  = tval;
                bool sie = (nextMstatus & MSTATUS_SIE) != 0;
                nextMstatus &= ~(MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP);
                if (sie) nextMstatus |= MSTATUS_SPIE;
                if (priv_reg.read() == 1) nextMstatus |= MSTATUS_SPP;
                nextMstatus = canonicalizeMstatus(nextMstatus);
                if (isVirtMode()) {
                    nextHstatus |= (1ULL << 7); // SPV = 1
                    if (priv_reg.read() == 1) nextHstatus |= (1ULL << 8); // SPVP = 1
                    else                      nextHstatus &= ~(1ULL << 8);
                } else {
                    nextHstatus &= ~(1ULL << 7);
                }
                nextVirt = false;
                nextPriv = static_cast<uint8_t>(PrivMode::S);
                pcFromXtvec = computeTrapVecTarget(stvec_reg.read(), isInt, causeCode);
            } else {
                nextMepc   = excp.pc;
                nextMcause = fullCause;
                nextMtval  = tval;
                bool mie = (nextMstatus & MSTATUS_MIE) != 0;
                nextMstatus &= ~(MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPP | MSTATUS_MPV);
                if (mie) nextMstatus |= MSTATUS_MPIE;
                if (isVirtMode()) nextMstatus |= MSTATUS_MPV;
                nextMstatus |= (static_cast<uint64_t>(priv_reg.read() & 0x3u) << 11);
                nextMstatus = canonicalizeMstatus(nextMstatus);
                nextVirt = false;
                nextPriv = static_cast<uint8_t>(PrivMode::M);
                pcFromXtvec = computeTrapVecTarget(mtvec_reg.read(), isInt, causeCode);
            }
            delayedPcFromXtvec_reg.update(pcFromXtvec, true);
            trapTargetUpdate_reg.write(true);
            diffArchEvent_reg.update(DiffArchEventLatch{isInt, causeCode, isInt && toS && !toVS, isInt && toVS}, true);
        } else {
            delayedPcFromXtvec_reg.update(delayedPcFromXtvec_reg.read(), false);
            trapTargetUpdate_reg.write(false);
            diffArchEvent_reg.update(diffArchEvent_reg.read(), false);
        }

        // 2. NewCSR FSM (1c s_idle -> s_finish) + 3-cycle non-xret DelayN
        ExecState curState  = state_reg.read();
        ExecState nextState = curState;

        io_in.ready = (!in_reset) && (curState == ExecState::Idle);
        io_outValidAhead3Cycle = false;
        io_outRfWenAhead3Cycle = false;
        io_outPdestAhead3Cycle = 0;
        io_outRobIdxAhead3Cycle = RobPtr{};

        bool sFinishValid = false;
        DelayedCsrPipePayload sFinishPayload{};
        io_redirectOut = {};

        if (curState == ExecState::Idle) {
            if (io_in.fire()) {
                const auto& inB = io_in.bits;
                // wrapper/CSR.scala:102-103: waddrReg/wdataReg latch on io.in.fire regardless of flush/doWen
                {
                    uint16_t f0 = inB.uop.fuOpType & 0x3Fu;
                    uint32_t rawImm0 = inB.uop.imm;
                    uint16_t addr0 = static_cast<uint16_t>(rawImm0 & 0xFFFu);
                    uint8_t  zimm0 = static_cast<uint8_t>((rawImm0 >> 12) & 0x1Fu);
                    if (rawImm0 == 0 && ((inB.uop.instr & 0x7Fu) == 0x73u)) {
                        addr0 = static_cast<uint16_t>((inB.uop.instr >> 20) & 0xFFFu);
                        zimm0 = static_cast<uint8_t>((inB.uop.instr >> 15) & 0x1Fu);
                    }
                    bool isAcc0  = (f0 & 0x08u) != 0;
                    bool useImm0 = (f0 & 0x04u) != 0;
                    uint8_t sub0 = static_cast<uint8_t>(f0 & 0x03u);
                    uint64_t src0 = useImm0 ? static_cast<uint64_t>(zimm0) : inB.src[0];
                    uint64_t regOut0 = readCsr(addr0);
                    uint64_t wd0 = 0ULL;
                    if (isAcc0) {
                        if (sub0 == 1u) wd0 = src0;
                        else if (sub0 == 2u) wd0 = regOut0 | src0;
                        else if (sub0 == 3u) wd0 = regOut0 & ~src0;
                    }
                    waddr_reg.write(addr0);
                    wdata_reg.write(wd0);
                }
                bool flushed = io_flush.valid && robNeedFlush(inB.uop.robIdx, io_flush.bits);
                if (!flushed) {
                    uint16_t func = inB.uop.fuOpType & 0x3Fu;
                    uint32_t rawImm = inB.uop.imm;
                    uint16_t csrAddr = static_cast<uint16_t>(rawImm & 0xFFFu);
                    uint8_t  rs1Idx  = static_cast<uint8_t>((rawImm >> 12) & 0x1Fu);
                    uint8_t  zimm5   = rs1Idx;
                    if (rawImm == 0 && ((inB.uop.instr & 0x7Fu) == 0x73u)) {
                        csrAddr = static_cast<uint16_t>((inB.uop.instr >> 20) & 0xFFFu);
                        rs1Idx  = static_cast<uint8_t>((inB.uop.instr >> 15) & 0x1Fu);
                        zimm5   = rs1Idx;
                    }

                    bool isSys  = (func == CsrOpEnc::JMP);
                    bool isWfi  = (func == CsrOpEnc::WFI);
                    bool isAcc  = (func & 0x08u) != 0;
                    bool useImm = (func & 0x04u) != 0;
                    uint8_t subOp = static_cast<uint8_t>(func & 0x03u); // 1=RW, 2=RS, 3=RC

                    DelayedCsrPipePayload pay{};
                    pay.out.uop = inB.uop;
                    BackendRedirect redir{};
                    bool isXRet = false;
                    bool doWen = false;
                    uint64_t wdata = 0;
                    uint8_t retOp = 0;

                    if (isSys) {
                        if (csrAddr == CsrOpEnc::PRIV_ECALL) {
                            pay.out.exceptionValid = true;
                            uint8_t pm = priv_reg.read();
                            uint64_t c = (pm == 0) ? 8ULL : (pm == 1) ? 9ULL : 11ULL;
                            pay.out.exceptionCause = c;
                            pay.exceptionVec = (1u << c);
                        } else if (csrAddr == CsrOpEnc::PRIV_EBREAK) {
                            pay.out.exceptionValid = true;
                            pay.out.exceptionCause = 3ULL;
                            pay.out.exceptionTval = inB.uop.pc;
                            pay.exceptionVec = (1u << 3);
                        } else if ((csrAddr == CsrOpEnc::PRIV_MRET && priv_reg.read() == 3) ||
                                   (csrAddr == CsrOpEnc::PRIV_SRET &&
                                    (priv_reg.read() == 3 ||
                                     (priv_reg.read() == 1 && ((mstatus_reg.read() & MSTATUS_TSR) == 0)))) ||
                                   (csrAddr == CsrOpEnc::PRIV_MNRET && priv_reg.read() == 3)) {
                            // wrapper/CSR.scala:336-348 & MretEvent/SretEvent/MNretEvent:
                            // redirect := 0.U.asTypeOf(redirect) -> redirect.pc === 0.U,
                            // redirect.backendIPF/IAF/IGPF := csrMod.io.xretTargetPc.bits.raiseIPF/IAF/IGPF
                            isXRet = true;
                            uint64_t epcTgt = 0ULL;
                            uint8_t outPriv = 0u;
                            bool outVirt = false;
                            if (csrAddr == CsrOpEnc::PRIV_MRET) {
                                retOp = 1;
                                epcTgt = mepc_reg.read();
                                outPriv = static_cast<uint8_t>((mstatus_reg.read() >> 11) & 0x3u);
                                outVirt = (outPriv < 3u) && ((mstatus_reg.read() & MSTATUS_MPV) != 0);
                            } else if (csrAddr == CsrOpEnc::PRIV_SRET) {
                                retOp = 2;
                                if (isModeVS()) {
                                    epcTgt = vsepc_reg.read();
                                    outPriv = (vsstatus_reg.read() & MSTATUS_SPP) ? 1u : 0u;
                                    outVirt = true;
                                } else {
                                    epcTgt = sepc_reg.read();
                                    outPriv = (mstatus_reg.read() & MSTATUS_SPP) ? 1u : 0u;
                                    outVirt = ((hstatus_reg.read() >> 7) & 1u) != 0;
                                }
                            } else {
                                retOp = 3;
                                epcTgt = mnepc_reg.read();
                                outPriv = static_cast<uint8_t>((mnstatus_reg.read() >> 11) & 0x3u);
                                outVirt = (outPriv < 3u) && (((mnstatus_reg.read() >> 7) & 1u) != 0);
                            }
                            bool isM = (outPriv == 3u);
                            uint8_t satpMode  = static_cast<uint8_t>((satp_reg.read()  >> 60) & 0xFu);
                            uint8_t vsatpMode = static_cast<uint8_t>((vsatp_reg.read() >> 60) & 0xFu);
                            uint8_t hgatpMode = static_cast<uint8_t>((hgatp_reg.read() >> 60) & 0xFu);
                            bool bare   = isM || (!outVirt && satpMode == 0u) || (outVirt && vsatpMode == 0u && hgatpMode == 0u);
                            bool xSv39  = (!isM && !outVirt && satpMode == 8u) || (outVirt && vsatpMode == 8u);
                            bool xSv48  = (!isM && !outVirt && satpMode == 9u) || (outVirt && vsatpMode == 9u);
                            bool xSv39x4 = outVirt && (vsatpMode == 0u) && (hgatpMode == 8u);
                            bool xSv48x4 = outVirt && (vsatpMode == 0u) && (hgatpMode == 9u);
                            uint64_t sext39 = ((epcTgt >> 38) & 1ULL) ? (~0ULL << 39) : 0ULL;
                            uint64_t sext48 = ((epcTgt >> 47) & 1ULL) ? (~0ULL << 48) : 0ULL;

                            redir.robIdx = inB.uop.robIdx;
                            redir.ftqIdx = inB.uop.ftqPtr;
                            redir.ftqOffset = inB.uop.ftqOffset;
                            redir.level = RedirectLevel::FlushAfter;
                            redir.taken = true;
                            redir.isMisPred = false;
                            redir.pc = 0ULL;
                            redir.target = epcTgt;
                            redir.fullTarget = epcTgt;
                            redir.backendIPF  = (xSv39 && ((epcTgt & (~0ULL << 39)) != sext39)) ||
                                                (xSv48 && ((epcTgt & (~0ULL << 48)) != sext48));
                            redir.backendIAF  = bare && ((epcTgt >> DefaultConfigParams::PAddrBits) != 0ULL);
                            redir.backendIGPF = (xSv39x4 && ((epcTgt >> 41) != 0ULL)) ||
                                                (xSv48x4 && ((epcTgt >> 50) != 0ULL));
                            pay.out.redirect.valid = true;
                            pay.out.redirect.bits = redir.toRedirectBundle();
                        } else if (csrAddr == CsrOpEnc::PRIV_DRET) {
                            isXRet = true;
                            retOp = 4;
                        } else {
                            pay.out.exceptionValid = true;
                            pay.out.exceptionCause = 2ULL;
                            pay.exceptionVec = (1u << 2);
                        }
                    } else if (isAcc) {
                        uint8_t reqPriv = static_cast<uint8_t>((csrAddr >> 8) & 0x3u);
                        bool hsAccessHV = (reqPriv == 2u) && (priv_reg.read() == 1u) && !virt_reg.read();
                        bool vsTrapHV   = (reqPriv == 2u) && isVirtMode();
                        bool tvmTrap = (csrAddr == CsrAddr::SATP) && (priv_reg.read() == 1) &&
                                       (!virt_reg.read() ? ((mstatus_reg.read() & MSTATUS_TVM) != 0)
                                                         : (((hstatus_reg.read() >> 20) & 1u) != 0));
                        // Allow 0x5c0..0x5c4 in M/S mode (reqPriv == 1) and H/VS CSRs in HS-mode
                        if ((priv_reg.read() < reqPriv && !hsAccessHV) || vsTrapHV || tvmTrap) {
                            pay.out.exceptionValid = true;
                            uint64_t excCause = vsTrapHV ? 22ULL : 2ULL;
                            pay.out.exceptionCause = excCause;
                            pay.exceptionVec = (1u << excCause);
                        } else {
                            uint64_t oldVal = readCsr(csrAddr);
                            uint64_t srcVal = useImm ? static_cast<uint64_t>(zimm5) : inB.src[0];
                            pay.out.data = oldVal;
                            pay.isPerfCnt = (csrAddr == CsrAddr::CYCLE || csrAddr == CsrAddr::MCYCLE ||
                                             csrAddr == CsrAddr::INSTRET || csrAddr == CsrAddr::MINSTRET ||
                                             (csrAddr >= 0xB03u && csrAddr <= 0xB1Fu) ||
                                             (csrAddr >= 0xC03u && csrAddr <= 0xC1Fu));

                            if (subOp == 1) { // CSRRW / CSRRWI
                                doWen = true;
                                wdata = srcVal;
                            } else if (subOp == 2) { // CSRRS / CSRRSI
                                doWen = (rs1Idx != 0) || (!useImm && inB.uop.imm == 0 && srcVal != 0);
                                wdata = oldVal | srcVal;
                            } else if (subOp == 3) { // CSRRC / CSRRCI
                                doWen = (rs1Idx != 0) || (!useImm && inB.uop.imm == 0 && srcVal != 0);
                                wdata = oldVal & ~srcVal;
                            }

                            // 1:1 NewCSR.scala:998-1043 & Debug.scala:111-113 flushPipe & satpFlush conditions
                            if (doWen) {
                                bool resetSatp = (csrAddr == CsrAddr::SATP ||
                                                  csrAddr == CsrAddr::VSATP ||
                                                  csrAddr == CsrAddr::HGATP);
                                bool isStatusCsr = (csrAddr == CsrAddr::MSTATUS ||
                                                    csrAddr == CsrAddr::SSTATUS ||
                                                    csrAddr == CsrAddr::VSSTATUS);
                                bool fsOnOff = isStatusCsr &&
                                    (((oldVal & MSTATUS_FS) == 0) != ((wdata & MSTATUS_FS) == 0));
                                bool vsOnOff = isStatusCsr &&
                                    (((oldVal & MSTATUS_VS) == 0) != ((wdata & MSTATUS_VS) == 0));
                                bool vstartChg = (csrAddr == CsrAddr::VSTART) &&
                                    ((oldVal == 0) != (wdata == 0));
                                bool frmOldRes = (frm_reg.read() >= 5 && frm_reg.read() != 7);
                                uint8_t frmNew = (csrAddr == CsrAddr::FRM)
                                    ? static_cast<uint8_t>(wdata & 0x7u)
                                    : static_cast<uint8_t>((wdata >> 5) & 0x7u);
                                bool frmNewRes = (frmNew >= 5 && frmNew != 7);
                                bool frmChg = (csrAddr == CsrAddr::FRM || csrAddr == CsrAddr::FCSR) &&
                                              (frmOldRes != frmNewRes);
                                auto isFetchTrig = [](uint64_t td1) noexcept -> bool {
                                    return ((td1 >> 60) == 6ULL) &&
                                           (((td1 >> 19) & 1ULL) == 0ULL) &&
                                           (((td1 >> 2)  & 1ULL) != 0ULL);
                                };
                                bool trigFeChg =
                                    (csrAddr == CsrAddr::TDATA1 && (isFetchTrig(wdata) || isFetchTrig(tdata1_reg.read()))) ||
                                    (csrAddr == CsrAddr::TDATA2 && isFetchTrig(tdata1_reg.read()));
                                bool writeCtx = (csrAddr == CsrAddr::MCONTEXT ||
                                                 csrAddr == CsrAddr::SCONTEXT ||
                                                 csrAddr == CsrAddr::HCONTEXT);

                                pay.out.uop.flushPipe = resetSatp || trigFeChg || fsOnOff || vsOnOff ||
                                                        vstartChg || frmChg || writeCtx;
                                pay.satpFlush = (csrAddr == CsrAddr::SATP || csrAddr == CsrAddr::VSATP);
                            } else {
                                pay.out.uop.flushPipe = false;
                                pay.satpFlush = false;
                            }
                        }
                    } else if (isWfi) {
                        pay.out.uop.flushPipe = false;
                    }

                    uint8_t rop = retOp;
                    if (rop == 1) { // MRET
                        uint8_t mpp = static_cast<uint8_t>((nextMstatus >> 11) & 0x3u);
                        bool mpv  = ((nextMstatus & MSTATUS_MPV) != 0);
                        bool mpie = (nextMstatus & MSTATUS_MPIE) != 0;
                        nextMstatus = (nextMstatus & ~(MSTATUS_MIE | MSTATUS_MPP | MSTATUS_MPV |
                                                               (mpp < 3 ? MSTATUS_MPRV : 0ULL))) |
                                          (mpie ? MSTATUS_MIE : 0ULL) | MSTATUS_MPIE;
                        nextMstatus = canonicalizeMstatus(nextMstatus);
                        nextVirt = (mpp < 3) && mpv;
                        nextPriv = mpp;
                    } else if (rop == 2) { // SRET
                        if (isModeVS()) {
                            uint8_t spp = (nextVsstatus & MSTATUS_SPP) ? 1u : 0u;
                            bool spie = (nextVsstatus & MSTATUS_SPIE) != 0;
                            nextVsstatus = (nextVsstatus & ~(MSTATUS_SIE | MSTATUS_SPP)) |
                                               (spie ? MSTATUS_SIE : 0ULL) | MSTATUS_SPIE;
                            nextVsstatus = canonicalizeVsstatus(nextVsstatus, nextMenvcfg, nextHenvcfg);
                            nextVirt = true;
                            nextPriv = spp;
                        } else {
                            uint8_t spp = (nextMstatus & MSTATUS_SPP) ? 1u : 0u;
                            bool spie = (nextMstatus & MSTATUS_SPIE) != 0;
                            bool spv  = ((nextHstatus >> 7) & 1u) != 0;
                            nextMstatus = (nextMstatus & ~(MSTATUS_SIE | MSTATUS_SPP | MSTATUS_MPRV)) |
                                              (spie ? MSTATUS_SIE : 0ULL) | MSTATUS_SPIE;
                            nextMstatus = canonicalizeMstatus(nextMstatus);
                            nextHstatus &= ~(1ULL << 7);
                            nextVirt = spv;
                            nextPriv = spp;
                        }
                    } else if (rop == 3) { // MNRET
                        uint8_t mnpp = static_cast<uint8_t>((nextMnstatus >> 11) & 0x3u);
                        bool mnpv = ((nextMnstatus >> 7) & 1u) != 0;
                        nextMnstatus |= (1ULL << 3); // set NMIE=1
                        if (mnpp < 3) nextMstatus &= ~MSTATUS_MPRV;
                        nextVirt = (mnpp < 3) && mnpv;
                        nextPriv = mnpp;
                    }

                    pending_reg.write(pay);
                    pendingRedirect_reg.write(redir);
                    isXRet_reg.write(isXRet);
                    bool legalWen = doWen && !pay.out.exceptionValid && ((csrAddr >> 10) != 0x3u);
                    if (doWen && ((csrAddr >> 10) == 0x3u) && !pay.out.exceptionValid) {
                        pay.out.exceptionValid = true;
                        pay.out.exceptionCause = 2ULL;
                        pay.exceptionVec = (1u << 2);
                        pending_reg.write(pay);
                    }
                    wen_reg.write(legalWen);
                    nextDistWenLegal = legalWen;
                    retOp_reg.write(retOp);
                    nextState = ExecState::Finish;
                }
            }
        } else if (curState == ExecState::Finish) {
            const auto& pay = pending_reg.read();
            bool flushed = io_flush.valid && robNeedFlush(pay.out.uop.robIdx, io_flush.bits);
            bool xret = isXRet_reg.read();

            if (!flushed) {
                io_outValidAhead3Cycle = !xret;
                io_outRfWenAhead3Cycle = pay.out.uop.rfWen;
                io_outPdestAhead3Cycle = pay.out.uop.pdest;
                io_outRobIdxAhead3Cycle = pay.out.uop.robIdx;

                if (wen_reg.read()) {
                    uint16_t a = waddr_reg.read();
                    uint64_t w = wdata_reg.read();
                    switch (a) {
                    case CsrAddr::FFLAGS:     nextFflags = static_cast<uint8_t>(w & 0x1Fu); break;
                    case CsrAddr::FRM:        nextFrm    = static_cast<uint8_t>(w & 0x7u);  break;
                    case CsrAddr::FCSR:
                        nextFflags = static_cast<uint8_t>(w & 0x1Fu);
                        nextFrm    = static_cast<uint8_t>((w >> 5) & 0x7u);
                        break;
                    case CsrAddr::VSTART:     nextVstart = w & 0x7Fu; break;
                    case CsrAddr::VXSAT:      nextVxsat  = static_cast<uint8_t>(w & 0x1u); break;
                    case CsrAddr::VXRM:       nextVxrm   = static_cast<uint8_t>(w & 0x3u); break;
                    case CsrAddr::VCSR:
                        nextVxsat = static_cast<uint8_t>(w & 0x1u);
                        nextVxrm  = static_cast<uint8_t>((w >> 1) & 0x3u);
                        break;
                    case CsrAddr::SSTATUS: {
                        if (isModeVS()) {
                            nextVsstatus = canonicalizeVsstatus(w, nextMenvcfg, nextHenvcfg);
                        } else {
                            uint64_t merged = (nextMstatus & ~SSTATUS_MASK) | (w & SSTATUS_MASK);
                            nextMstatus = canonicalizeMstatus(merged);
                        }
                        break;
                    }
                    case CsrAddr::SIE:
                        if (isModeVS()) {
                            uint64_t vsmask = nextHideleg & 0x1444ULL;
                            nextMie = (nextMie & ~vsmask) | ((w << 1) & vsmask);
                        } else {
                            nextMie = (nextMie & ~nextMideleg) | (w & nextMideleg);
                        }
                        break;
                    case CsrAddr::STVEC:
                        if (isModeVS()) nextVstvec = w & ~2ULL;
                        else            nextStvec  = w & ~2ULL;
                        break;
                    case CsrAddr::SCOUNTEREN: nextScntEn     = w; break;
                    case CsrAddr::SENVCFG:    nextSenvcfg    = canonicalizeSenvcfg(w, nextSenvcfg); break;
                    case CsrAddr::SSCRATCH:
                        if (isModeVS()) nextVsscratch = w;
                        else            nextSscratch  = w;
                        break;
                    case CsrAddr::SEPC:
                        if (isModeVS()) nextVsepc = w & ~1ULL;
                        else            nextSepc  = w & ~1ULL;
                        break;
                    case CsrAddr::SCAUSE:
                        if (isModeVS()) nextVscause = w;
                        else            nextScause  = w;
                        break;
                    case CsrAddr::STVAL:
                        if (isModeVS()) nextVstval = w;
                        else            nextStval  = w;
                        break;
                    case CsrAddr::SIP: {
                        if (isModeVS()) {
                            uint64_t vsmask = nextHideleg & 0x4ULL;
                            nextHvip = (nextHvip & ~vsmask) | ((w << 1) & vsmask);
                        } else {
                            uint64_t smask = nextMideleg & 0x2ULL;
                            nextMip = (nextMip & ~smask) | (w & smask);
                        }
                        break;
                    }
                    case CsrAddr::STIMECMP:
                        if (isModeVS()) nextVstimecmp = w;
                        else            nextStimecmp  = w;
                        break;
                    case CsrAddr::SATP: {
                        if (isModeVS()) {
                            uint64_t cand = canonicalizeSatp(w, nextVsatp);
                            nextVsatpChanged = (((cand >> 44) & 0xFFFFu) != ((nextVsatp >> 44) & 0xFFFFu)) ||
                                               (((cand >> 60) & 0xFu) != ((nextVsatp >> 60) & 0xFu));
                            nextVsatp = cand;
                        } else {
                            uint64_t cand = canonicalizeSatp(w, nextSatp);
                            nextSatpChanged = (((cand >> 44) & 0xFFFFu) != ((nextSatp >> 44) & 0xFFFFu)) ||
                                              (((cand >> 60) & 0xFu) != ((nextSatp >> 60) & 0xFu));
                            nextSatp = cand;
                        }
                        break;
                    }
                    case CsrAddr::SCONTEXT:   nextScontext   = w; break;

                    case CsrAddr::SBPCTL:     nextSbpctl     = w & 0x7FULL; break;
                    case CsrAddr::SPFCTL:     nextSpfctl     = w & ((1ULL << 35) - 1ULL); break;
                    case CsrAddr::SLVPREDCTL: nextSlvpredctl = w & 0x1FFULL; break;
                    case CsrAddr::SMBLOCKCTL: nextSmblockctl = w & 0xFFFFFFFFULL; break;
                    case CsrAddr::SRNCTL:     nextSrnctl     = w & 0x5ULL; break;

                    case CsrAddr::VSSTATUS:   nextVsstatus   = canonicalizeVsstatus(w, nextMenvcfg, nextHenvcfg); break;
                    case CsrAddr::VSIE: {
                        uint64_t vsmask = nextHideleg & 0x1444ULL;
                        nextMie = (nextMie & ~vsmask) | ((w << 1) & vsmask);
                        break;
                    }
                    case CsrAddr::VSTVEC:     nextVstvec     = w & ~2ULL; break;
                    case CsrAddr::VSSCRATCH:  nextVsscratch  = w; break;
                    case CsrAddr::VSEPC:      nextVsepc      = w & ~1ULL; break;
                    case CsrAddr::VSCAUSE:    nextVscause    = w; break;
                    case CsrAddr::VSTVAL:     nextVstval     = w; break;
                    case CsrAddr::VSIP: {
                        uint64_t vsmask = nextHideleg & 0x4ULL;
                        nextHvip = (nextHvip & ~vsmask) | ((w << 1) & vsmask);
                        break;
                    }
                    case CsrAddr::VSTIMECMP:  nextVstimecmp  = w; break;
                    case CsrAddr::VSATP: {
                        uint64_t cand = canonicalizeSatp(w, nextVsatp);
                        nextVsatpChanged = (((cand >> 44) & 0xFFFFu) != ((nextVsatp >> 44) & 0xFFFFu)) ||
                                           (((cand >> 60) & 0xFu) != ((nextVsatp >> 60) & 0xFu));
                        nextVsatp = cand;
                        break;
                    }
                    case CsrAddr::HSTATUS:    nextHstatus    = (w & ~(3ULL << 32)) | (2ULL << 32); break;
                    case CsrAddr::HEDELEG:    nextHedeleg    = w; break;
                    case CsrAddr::HIDELEG:    nextHideleg    = w; break;
                    case CsrAddr::HIE:        nextMie        = (nextMie & ~0x1444ULL) | (w & 0x1444ULL); break;
                    case CsrAddr::HTIMEDELTA: nextHtimedelta = w; break;
                    case CsrAddr::HCOUNTEREN: nextHcounteren = w; break;
                    case CsrAddr::HGEIE:      nextHgeie      = w; break;
                    case CsrAddr::HENVCFG:    nextHenvcfg    = canonicalizeHenvcfg(w, nextHenvcfg); break;
                    case CsrAddr::HTVAL:      nextHtval      = w; break;
                    case CsrAddr::HIP:        nextHvip       = (nextHvip & ~0x4ULL) | (w & 0x4ULL); break;
                    case CsrAddr::HVIP:       nextHvip       = w & 0x444ULL; break;
                    case CsrAddr::HTINST:     nextHtinst     = w; break;
                    case CsrAddr::HGATP:
                        nextHgatpChanged = (w != nextHgatp);
                        nextHgatp = w;
                        break;
                    case CsrAddr::HCONTEXT:   nextHcontext   = w; break;

                    case CsrAddr::MSTATUS:    nextMstatus    = canonicalizeMstatus(w); break;
                    case CsrAddr::MEDELEG:    nextMedeleg    = w; break;
                    case CsrAddr::MIDELEG:    nextMideleg    = w; break;
                    case CsrAddr::MIE:        nextMie        = w; break;
                    case CsrAddr::MTVEC:      nextMtvec      = w & ~2ULL; break;
                    case CsrAddr::MCOUNTEREN: nextMcntEn     = w; break;
                    case CsrAddr::MENVCFG:    nextMenvcfg    = canonicalizeMenvcfg(w, nextMenvcfg); break;
                    case CsrAddr::MCOUNTINHIBIT: nextMcntInh = w; break;
                    case CsrAddr::MSCRATCH:   nextMscratch   = w; break;
                    case CsrAddr::MEPC:       nextMepc       = w & ~1ULL; break;
                    case CsrAddr::MCAUSE:     nextMcause     = w; break;
                    case CsrAddr::MTVAL:      nextMtval      = w; break;
                    case CsrAddr::MIP: {
                        constexpr uint64_t writableMip = (1ULL << 1) | (1ULL << 5) | (1ULL << 9);
                        nextMip = (nextMip & ~writableMip) | (w & writableMip);
                        break;
                    }
                    case CsrAddr::PMPCFG0:    nextPmpcfg[0]  = w; break;
                    case CsrAddr::PMPCFG2:    nextPmpcfg[1]  = w; break;
                    case CsrAddr::PMPCFG4:    nextPmpcfg[2]  = w; break;
                    case CsrAddr::PMPCFG6:    nextPmpcfg[3]  = w; break;
                    case CsrAddr::MSECCFG:    nextMseccfg    = w & ((3ULL << 32) | 0x7ULL); break;
                    case CsrAddr::MNSCRATCH:  nextMnscratch  = w; break;
                    case CsrAddr::MNEPC:      nextMnepc      = w & ~1ULL; break;
                    case CsrAddr::MNCAUSE:    nextMncause    = w; break;
                    case CsrAddr::MNSTATUS: {
                        // Exact MnstatusModule.sv:72-84: NMIE sticky-1 on write, MNPV=w[7], MNPP=w[12:11] if != 2
                        bool curNmie = ((nextMnstatus >> 3) & 1u) != 0;
                        bool newNmie = curNmie || (((w >> 3) & 1u) != 0);
                        uint64_t mnpv = w & (1ULL << 7);
                        uint8_t candMnpp = static_cast<uint8_t>((w >> 11) & 0x3u);
                        uint64_t mnpp = (candMnpp != 2u) ? (static_cast<uint64_t>(candMnpp) << 11)
                                                         : (nextMnstatus & (3ULL << 11));
                        nextMnstatus = mnpp | mnpv | (newNmie ? (1ULL << 3) : 0ULL);
                        break;
                    }
                    case CsrAddr::TSELECT:    nextTselect    = w; break;
                    case CsrAddr::TDATA1:     nextTdata1     = w; break;
                    case CsrAddr::TDATA2:     nextTdata2     = w; break;
                    case CsrAddr::MCONTEXT:   nextMcontext   = w; break;
                    case CsrAddr::MCYCLE:     mcycle_reg.write(w); break;
                    case CsrAddr::MINSTRET:   minstret_reg.write(w); break;
                    default:
                        if (a >= CsrAddr::PMPADDR0 && a < CsrAddr::PMPADDR0 + 32) {
                            nextPmpaddr[a - CsrAddr::PMPADDR0] = w & ((1ULL << 46) - 1ULL);
                        } else if (a >= 0x7C0u && a <= 0x7FFu) {
                            nextMcustom[a - 0x7C0u] = w;
                        }
                        break;
                    }
                }

                // MRET/SRET/MNRET state updated in E0 (NewCSR.sv hasLegalMret/Sret/MNret)

                if (!xret) {
                    sFinishValid = true;
                    sFinishPayload = pay;
                }
            }

            if (flushed || io_out.ready) {
                nextState = ExecState::Idle;
            }
        }

        // Advance 3-cycle non-xret tail pipeline (wrapper/CSR.scala:322-329)
        bool tailValid = outValid_delay3.evalComb(sFinishValid);
        const auto& tailPayload = outPayload_delay3.evalComb(sFinishPayload);
        bool tailFlushed = tailValid && io_flush.valid &&
                           robNeedFlush(tailPayload.out.uop.robIdx, io_flush.bits);

        bool xretOutValid = (curState == ExecState::Finish) && isXRet_reg.read() &&
                            !(io_flush.valid && robNeedFlush(pending_reg.read().out.uop.robIdx, io_flush.bits));

        if (xretOutValid) {
            io_out.valid       = true;
            io_out.bits        = pending_reg.read().out;
            io_redirectOut.valid = true;
            io_redirectOut.bits  = pendingRedirect_reg.read();
            io_satpFlushOut    = false;
            io_exceptionVecOut = 0;
            io_isPerfCntOut    = false;
        } else {
            io_out.valid       = tailValid && !tailFlushed;
            io_out.bits        = tailPayload.out;
            io_satpFlushOut    = io_out.valid && tailPayload.satpFlush;
            io_exceptionVecOut = io_out.valid ? tailPayload.exceptionVec : 0u;
            io_isPerfCntOut    = io_out.valid && tailPayload.isPerfCnt;
        }

        // Write next values to registers
        priv_reg.write(nextPriv);
        virt_reg.write(nextVirt);
        mstatus_reg.write(nextMstatus);
        misa_reg.write(nextMisa);
        medeleg_reg.write(nextMedeleg);
        mideleg_reg.write(nextMideleg);
        mie_reg.write(nextMie);
        mip_reg.write(nextMip);
        mtvec_reg.write(nextMtvec);
        mcounteren_reg.write(nextMcntEn);
        menvcfg_reg.write(nextMenvcfg);
        mcountinhibit_reg.write(nextMcntInh);
        mscratch_reg.write(nextMscratch);
        mepc_reg.write(nextMepc);
        mcause_reg.write(nextMcause);
        mtval_reg.write(nextMtval);

        stvec_reg.write(nextStvec);
        scounteren_reg.write(nextScntEn);
        senvcfg_reg.write(nextSenvcfg);
        sscratch_reg.write(nextSscratch);
        sepc_reg.write(nextSepc);
        scause_reg.write(nextScause);
        stval_reg.write(nextStval);
        stimecmp_reg.write(nextStimecmp);
        satp_reg.write(nextSatp);
        scontext_reg.write(nextScontext);

        vsstatus_reg.write(nextVsstatus);
        vstvec_reg.write(nextVstvec);
        vsscratch_reg.write(nextVsscratch);
        vsepc_reg.write(nextVsepc);
        vscause_reg.write(nextVscause);
        vstval_reg.write(nextVstval);
        vstimecmp_reg.write(nextVstimecmp);
        vsatp_reg.write(nextVsatp);
        hstatus_reg.write(nextHstatus);
        hedeleg_reg.write(nextHedeleg);
        hideleg_reg.write(nextHideleg);
        htimedelta_reg.write(nextHtimedelta);
        hcounteren_reg.write(nextHcounteren);
        hgeie_reg.write(nextHgeie);
        henvcfg_reg.write(nextHenvcfg);
        htval_reg.write(nextHtval);
        hvip_reg.write(nextHvip);
        htinst_reg.write(nextHtinst);
        hgatp_reg.write(nextHgatp);
        hcontext_reg.write(nextHcontext);

        mnscratch_reg.write(nextMnscratch);
        mnepc_reg.write(nextMnepc);
        mncause_reg.write(nextMncause);
        mnstatus_reg.write(nextMnstatus);

        sbpctl_reg.write(nextSbpctl);
        spfctl_reg.write(nextSpfctl);
        slvpredctl_reg.write(nextSlvpredctl);
        smblockctl_reg.write(nextSmblockctl);
        srnctl_reg.write(nextSrnctl);

        tselect_reg.write(nextTselect);
        tdata1_reg.write(nextTdata1);
        tdata2_reg.write(nextTdata2);
        mcontext_reg.write(nextMcontext);

        mseccfg_reg.write(nextMseccfg);
        for (size_t i = 0; i < 4; ++i) pmpcfg_regs[i].write(nextPmpcfg[i]);
        for (size_t i = 0; i < 32; ++i) pmpaddr_regs[i].write(nextPmpaddr[i]);
        for (size_t i = 0; i < 64; ++i) mcustom_regs[i].write(nextMcustom[i]);

        fflags_reg.write(nextFflags);
        frm_reg.write(nextFrm);
        vstart_reg.write(nextVstart);
        vxsat_reg.write(nextVxsat);
        vxrm_reg.write(nextVxrm);
        vl_reg.write(nextVl);
        vtype_reg.write(nextVtype);

        satpChanged_reg.write(nextSatpChanged);
        vsatpChanged_reg.write(nextVsatpChanged);
        hgatpChanged_reg.write(nextHgatpChanged);
        distributedWenLegal_reg.write(nextDistWenLegal);
        csrToDecode_reg.write(computeCombToDecode());
        tlbPmm_reg.write(computeCombTlbPmm());

        state_reg.write(nextState);
    }

    void posedge() override {
        if (in_reset) {
            reset(true);
            return;
        }
        priv_reg.posedge();
        mstatus_reg.posedge();
        misa_reg.posedge();
        medeleg_reg.posedge();
        mideleg_reg.posedge();
        mie_reg.posedge();
        mip_reg.posedge();
        mtvec_reg.posedge();
        mcounteren_reg.posedge();
        menvcfg_reg.posedge();
        mcountinhibit_reg.posedge();
        mscratch_reg.posedge();
        mepc_reg.posedge();
        mcause_reg.posedge();
        mtval_reg.posedge();

        stvec_reg.posedge();
        scounteren_reg.posedge();
        senvcfg_reg.posedge();
        sscratch_reg.posedge();
        sepc_reg.posedge();
        scause_reg.posedge();
        stval_reg.posedge();
        stimecmp_reg.posedge();
        satp_reg.posedge();
        scontext_reg.posedge();

        virt_reg.posedge();
        vsstatus_reg.posedge();
        vstvec_reg.posedge();
        vsscratch_reg.posedge();
        vsepc_reg.posedge();
        vscause_reg.posedge();
        vstval_reg.posedge();
        vstimecmp_reg.posedge();
        vsatp_reg.posedge();
        hstatus_reg.posedge();
        hedeleg_reg.posedge();
        hideleg_reg.posedge();
        htimedelta_reg.posedge();
        hcounteren_reg.posedge();
        hgeie_reg.posedge();
        henvcfg_reg.posedge();
        htval_reg.posedge();
        hvip_reg.posedge();
        htinst_reg.posedge();
        hgatp_reg.posedge();
        hcontext_reg.posedge();

        mnscratch_reg.posedge();
        mnepc_reg.posedge();
        mncause_reg.posedge();
        mnstatus_reg.posedge();

        sbpctl_reg.posedge();
        spfctl_reg.posedge();
        slvpredctl_reg.posedge();
        smblockctl_reg.posedge();
        srnctl_reg.posedge();

        tselect_reg.posedge();
        tdata1_reg.posedge();
        tdata2_reg.posedge();
        mcontext_reg.posedge();

        mseccfg_reg.posedge();
        for (auto& r : pmpcfg_regs) r.posedge();
        for (auto& r : pmpaddr_regs) r.posedge();
        for (auto& r : mcustom_regs) r.posedge();
        for (auto& r : mhpmcounter_regs) r.posedge();

        fflags_reg.posedge();
        frm_reg.posedge();
        vstart_reg.posedge();
        vxsat_reg.posedge();
        vxrm_reg.posedge();
        vl_reg.posedge();
        vtype_reg.posedge();

        mcycle_reg.posedge();
        minstret_reg.posedge();
        clintTime_reg.posedge();

        satpChanged_reg.posedge();
        vsatpChanged_reg.posedge();
        hgatpChanged_reg.posedge();
        distributedWenLegal_reg.posedge();
        csrToDecode_reg.posedge();
        tlbPmm_reg.posedge();

        robException_delay.posedge();
        robDeqPtr_delay.posedge();
        delayedPcFromXtvec_reg.posedge();
        trapTargetUpdate_reg.posedge();
        diffArchEvent_reg.posedge();
        heldTrapTarget_reg.posedge();

        state_reg.posedge();
        pending_reg.posedge();
        pendingRedirect_reg.posedge();
        isXRet_reg.posedge();
        waddr_reg.posedge();
        wdata_reg.posedge();
        wen_reg.posedge();
        retOp_reg.posedge();

        outValid_delay3.posedge();
        outPayload_delay3.posedge();
    }

    // Direct Trap / Initialization Helpers
    void writeCsrDirect(uint16_t addr, uint64_t val) noexcept {
        switch (addr) {
        case CsrAddr::MSTATUS:   mstatus_reg.q = mstatus_reg.d = canonicalizeMstatus(val); break;
        case CsrAddr::VSSTATUS:  vsstatus_reg.q = vsstatus_reg.d = canonicalizeVsstatus(val, menvcfg_reg.q, henvcfg_reg.q); break;
        case CsrAddr::SATP:      satp_reg.q = satp_reg.d = canonicalizeSatp(val, satp_reg.q); break;
        case CsrAddr::MTVEC:     mtvec_reg.q = mtvec_reg.d = val & ~2ULL; break;
        case CsrAddr::STVEC:     stvec_reg.q = stvec_reg.d = val & ~2ULL; break;
        case CsrAddr::MEPC:      mepc_reg.q = mepc_reg.d = val & ~1ULL; break;
        case CsrAddr::SEPC:      sepc_reg.q = sepc_reg.d = val & ~1ULL; break;
        case CsrAddr::MCAUSE:    mcause_reg.q = mcause_reg.d = val; break;
        case CsrAddr::SCAUSE:    scause_reg.q = scause_reg.d = val; break;
        case CsrAddr::MTVAL:     mtval_reg.q = mtval_reg.d = val; break;
        case CsrAddr::STVAL:     stval_reg.q = stval_reg.d = val; break;
        case CsrAddr::MEDELEG:   medeleg_reg.q = medeleg_reg.d = val; break;
        case CsrAddr::MIDELEG:   mideleg_reg.q = mideleg_reg.d = val; break;
        case CsrAddr::MIE:       mie_reg.q = mie_reg.d = val; break;
        case CsrAddr::MIP:       mip_reg.q = mip_reg.d = val; break;
        case CsrAddr::MSCRATCH:  mscratch_reg.q = mscratch_reg.d = val; break;
        case CsrAddr::SSCRATCH:  sscratch_reg.q = sscratch_reg.d = val; break;
        case CsrAddr::MNEPC:     mnepc_reg.q = mnepc_reg.d = val & ~1ULL; break;
        case CsrAddr::MNSTATUS:  mnstatus_reg.q = mnstatus_reg.d = val; break;
        case CsrAddr::MNSCRATCH: mnscratch_reg.q = mnscratch_reg.d = val; break;
        case CsrAddr::MNCAUSE:   mncause_reg.q = mncause_reg.d = val; break;
        case CsrAddr::SBPCTL:    sbpctl_reg.q = sbpctl_reg.d = val & 0x7FULL; break;
        case CsrAddr::SPFCTL:    spfctl_reg.q = spfctl_reg.d = val & ((1ULL << 35) - 1ULL); break;
        case CsrAddr::SLVPREDCTL:slvpredctl_reg.q = slvpredctl_reg.d = val & 0x1FFULL; break;
        case CsrAddr::SMBLOCKCTL:smblockctl_reg.q = smblockctl_reg.d = val & 0xFFFFFFFFULL; break;
        case CsrAddr::SRNCTL:    srnctl_reg.q = srnctl_reg.d = val & 0x5ULL; break;
        case CsrAddr::MENVCFG:   menvcfg_reg.q = menvcfg_reg.d = canonicalizeMenvcfg(val, menvcfg_reg.q); break;
        case CsrAddr::SENVCFG:   senvcfg_reg.q = senvcfg_reg.d = canonicalizeSenvcfg(val, senvcfg_reg.q); break;
        case CsrAddr::HENVCFG:   henvcfg_reg.q = henvcfg_reg.d = canonicalizeHenvcfg(val, henvcfg_reg.q); break;
        case CsrAddr::PMPCFG0:   pmpcfg_regs[0].q = pmpcfg_regs[0].d = val; break;
        case CsrAddr::PMPCFG2:   pmpcfg_regs[1].q = pmpcfg_regs[1].d = val; break;
        case CsrAddr::PMPCFG4:   pmpcfg_regs[2].q = pmpcfg_regs[2].d = val; break;
        case CsrAddr::PMPCFG6:   pmpcfg_regs[3].q = pmpcfg_regs[3].d = val; break;
        case CsrAddr::MSECCFG:   mseccfg_reg.q = mseccfg_reg.d = val & ((3ULL << 32) | 0x7ULL); break;
        case CsrAddr::VL:        vl_reg.q = vl_reg.d = val; break;
        case CsrAddr::VTYPE:     vtype_reg.q = vtype_reg.d = val; break;
        default:
            if (addr >= CsrAddr::PMPADDR0 && addr < CsrAddr::PMPADDR0 + 32) {
                pmpaddr_regs[addr - CsrAddr::PMPADDR0].q =
                pmpaddr_regs[addr - CsrAddr::PMPADDR0].d = val & ((1ULL << 46) - 1ULL);
            } else if (addr >= 0x7C0u && addr <= 0x7FFu) {
                mcustom_regs[addr - 0x7C0u].q = mcustom_regs[addr - 0x7C0u].d = val;
            }
            break;
        }
        csrToDecode_reg.q = csrToDecode_reg.d = computeCombToDecode();
        tlbPmm_reg.q = tlbPmm_reg.d = computeCombTlbPmm();
    }

    void setPrivModeDirect(PrivMode m) noexcept {
        priv_reg.q = priv_reg.d = static_cast<uint8_t>(m);
        csrToDecode_reg.q = csrToDecode_reg.d = computeCombToDecode();
        tlbPmm_reg.q = tlbPmm_reg.d = computeCombTlbPmm();
    }

    [[nodiscard]] PrivMode getPrivMode() const noexcept {
        return static_cast<PrivMode>(priv_reg.read());
    }
    [[nodiscard]] bool readCsrRaw(uint16_t addr, uint64_t& val) const noexcept {
        val = readCsr(addr);
        return true;
    }
    [[nodiscard]] uint64_t getSatp() const noexcept { return satp_reg.read(); }
    [[nodiscard]] uint64_t getMstatus() const noexcept { return mstatus_reg.read(); }
    [[nodiscard]] uint64_t getMtvec() const noexcept { return mtvec_reg.read(); }
    [[nodiscard]] uint64_t getStvec() const noexcept { return stvec_reg.read(); }
    [[nodiscard]] uint64_t getMepc() const noexcept { return mepc_reg.read(); }
    [[nodiscard]] uint64_t getSepc() const noexcept { return sepc_reg.read(); }
    [[nodiscard]] uint8_t getFrm() const noexcept { return frm_reg.read() & 0x7u; }
    [[nodiscard]] uint8_t getVxrm() const noexcept { return vxrm_reg.read() & 0x3u; }
    [[nodiscard]] uint64_t getVstart() const noexcept { return vstart_reg.read(); }
    [[nodiscard]] uint64_t getVl() const noexcept { return io_vpuVl.valid ? io_vpuVl.bits : vl_reg.read(); }
    [[nodiscard]] uint64_t getVtype() const noexcept { return vtype_reg.read(); }

    [[nodiscard]] BackendDifftestCSRState getDifftestCSRState() const noexcept {
        BackendDifftestCSRState s{};
        s.privilegeMode = priv_reg.read();
        s.mstatus  = mstatus_reg.read();
        s.sstatus  = mstatus_reg.read() & SSTATUS_MASK;
        s.mepc     = mepc_reg.read();
        s.sepc     = sepc_reg.read();
        s.mtval    = mtval_reg.read();
        s.stval    = stval_reg.read();
        s.mtvec    = mtvec_reg.read();
        s.stvec    = stvec_reg.read();
        s.mcause   = mcause_reg.read();
        s.scause   = scause_reg.read();
        s.satp     = satp_reg.read();
        s.mip      = effectiveMip();
        s.mie      = mie_reg.read();
        s.mscratch = mscratch_reg.read();
        s.sscratch = sscratch_reg.read();
        s.htval    = htval_reg.read();
        s.vstval   = vstval_reg.read();
        s.archEventValid  = trapTargetUpdate_reg.read();
        s.archIsInterrupt = diffArchEvent_reg.read().isInterrupt;
        s.archCauseNo     = diffArchEvent_reg.read().causeNo;
        s.archIrToHS      = diffArchEvent_reg.read().irToHS;
        s.archIrToVS      = diffArchEvent_reg.read().irToVS;
        s.platformIRPMeip = io_extIntr.meip;
        s.platformIRPMtip = io_extIntr.mtip;
        s.platformIRPMsip = io_extIntr.msip;
        s.platformIRPSeip = io_extIntr.seip;
        const bool stce   = ((menvcfg_reg.read() >> 63) & 1u) != 0;
        const bool vstce  = stce && (((henvcfg_reg.read() >> 63) & 1u) != 0);
        s.platformIRPStip  = stce && (clintTime_reg.read() >= stimecmp_reg.read());
        s.platformIRPVseip = false;
        s.platformIRPVstip = vstce && ((clintTime_reg.read() + htimedelta_reg.read()) >= vstimecmp_reg.read());
        s.localCounterOverflowInterruptReq = ((mip_reg.read() >> 13) & 1u) != 0;
        s.mideleg  = mideleg_reg.read();
        s.medeleg  = medeleg_reg.read();
        s.fcsr     = readCsr(CsrAddr::FCSR);
        s.vstart   = vstart_reg.read();
        s.vxsat    = vxsat_reg.read() & 0x1u;
        s.vxrm     = vxrm_reg.read() & 0x3u;
        s.vcsr     = readCsr(CsrAddr::VCSR);
        s.vl       = io_vpuVl.valid ? io_vpuVl.bits : vl_reg.read();
        s.vtype    = vtype_reg.read();
        s.vlenb    = DefaultConfigParams::VLEN / 8;
        s.mcycle   = mcycle_reg.read();
        s.minstret = minstret_reg.read();
        s.mnstatus = mnstatus_reg.read();
        s.mnepc    = mnepc_reg.read();
        s.mncause  = mncause_reg.read();
        s.mnscratch = mnscratch_reg.read();
        s.pmpcfg[0] = pmpcfg_regs[0].read();
        s.pmpcfg[2] = pmpcfg_regs[1].read();
        for (size_t i = 0; i < 16; ++i) {
            s.pmpaddr[i] = pmpaddr_regs[i].read();
        }
        return s;
    }
};

} // namespace gem5::kmhv3

#endif // __CPU_KMHV3_BACKEND_CSR_MODULE_HH__
