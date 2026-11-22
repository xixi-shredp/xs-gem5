#include "cpu/kmhv3/mem/dtlb.hh"

namespace gem5::kmhv3 {

DTLB::DTLB() {
    reset(true);
}

void DTLB::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        dtlb_ld.reset();
        dtlb_st.reset();
        dtlb_pf.reset();
        pmp.reset();
        for (auto& c : pmp_checkers) c.reset();
        ptw_resp_v.reset();
        for (size_t i = 0; i < 3; ++i) {
            tlbreplay_reg[i].reset();
            dtlb_ld0_tlbreplay_reg[i].reset();
        }
        for (auto& r : ptw_reqs) r = TlbToPtwReq{};
    }
}

void DTLB::evalComb() {
    std::array<L1TlbReq, LdPorts> ld{};
    std::array<bool, LdPorts> ldk{};
    std::array<L1TlbReq, StPorts> st{};
    std::array<bool, StPorts> stk{};
    std::array<L1TlbReq, PfPorts> pf{};
    std::array<bool, TotalPorts> rdy{};
    rdy.fill(true);
    evalComb(ld, ldk, st, stk, pf, false, PtwSectorRespBundle{}, 0, 0, rdy,
             MemSfenceBundle{}, MemTlbCsrBundle{}, CustomCsrCtrlBundle{}, RedirectMemBundle{});
}

void DTLB::evalComb(const std::array<L1TlbReq, LdPorts>& ld_reqs,
                    const std::array<bool, LdPorts>& ld_kills,
                    const std::array<L1TlbReq, StPorts>& st_reqs,
                    const std::array<bool, StPorts>& st_kills,
                    const std::array<L1TlbReq, PfPorts>& pf_reqs,
                    bool filter_resp_valid,
                    const PtwSectorRespBundle& filter_resp_data,
                    uint16_t filter_resp_vec,
                    uint16_t filter_resp_gpa,
                    const std::array<bool, TotalPorts>& filter_req_ready,
                    const MemSfenceBundle& sfence_delayed,
                    const MemTlbCsrBundle& tlbcsr_delayed,
                    const CustomCsrCtrlBundle& csrCtrl_delayed,
                    const RedirectMemBundle& redirect_reg) {
    pmp.evalComb(csrCtrl_delayed.distribute_csr_w_valid,
                 csrCtrl_delayed.distribute_csr_w_addr,
                 csrCtrl_delayed.distribute_csr_w_data);

    const bool resp_v = ptw_resp_v.read();
    const uint16_t vec = ptw_resp_vec_reg.read();
    const uint16_t gpa_vec = ptw_resp_gpa_reg.read();
    const bool ld_vec_hit = (vec & 0x0Fu) != 0;
    const bool st_vec_hit = (vec & 0x30u) != 0;
    const bool pf_vec_hit = (vec & 0x1C0u) != 0;

    PtwSectorRespBundle ld_resp_data = ptw_resp_data_reg.read();
    ld_resp_data.getGpa = (gpa_vec & 0x0Fu) != 0;
    PtwSectorRespBundle st_resp_data = ptw_resp_data_reg.read();
    st_resp_data.getGpa = (gpa_vec & 0x30u) != 0;
    PtwSectorRespBundle pf_resp_data = ptw_resp_data_reg.read();
    pf_resp_data.getGpa = (gpa_vec & 0x1C0u) != 0;

    std::array<bool, PfPorts> pf_kills{};
    pf_kills.fill(false);

    dtlb_ld.evalComb(ld_reqs, ld_kills, resp_v && ld_vec_hit, ld_resp_data,
                     sfence_delayed, tlbcsr_delayed, redirect_reg);
    dtlb_st.evalComb(st_reqs, st_kills, resp_v && st_vec_hit, st_resp_data,
                     sfence_delayed, tlbcsr_delayed, redirect_reg);
    dtlb_pf.evalComb(pf_reqs, pf_kills, resp_v && pf_vec_hit, pf_resp_data,
                     sfence_delayed, tlbcsr_delayed, redirect_reg);

    // Connect 9 PMPCheckers (MemBlock.scala: pmp_check zip dtlb_pmps)
    for (size_t i = 0; i < LdPorts; ++i) {
        pmp_checkers[i].evalComb(pmp, dtlb_ld.pmp_req_valid[i], dtlb_ld.pmp_req_addr[i],
                                 dtlb_ld.pmp_req_cmd[i], tlbcsr_delayed.priv_dmode, tlbcsr_delayed.priv_debug);
    }
    for (size_t i = 0; i < StPorts; ++i) {
        pmp_checkers[LdPorts + i].evalComb(pmp, dtlb_st.pmp_req_valid[i], dtlb_st.pmp_req_addr[i],
                                           dtlb_st.pmp_req_cmd[i], tlbcsr_delayed.priv_dmode, tlbcsr_delayed.priv_debug);
    }
    for (size_t i = 0; i < PfPorts; ++i) {
        pmp_checkers[LdPorts + StPorts + i].evalComb(pmp, dtlb_pf.pmp_req_valid[i], dtlb_pf.pmp_req_addr[i],
                                                     dtlb_pf.pmp_req_cmd[i], tlbcsr_delayed.priv_dmode, tlbcsr_delayed.priv_debug);
    }

    // Build 9 PTW requests to PTWNewFilter (MemBlock.scala:650-675)
    for (size_t i = 0; i < TotalPorts; ++i) {
        TlbToPtwReq raw_req{};
        bool v_hit = false;
        if (i < LdPorts) {
            raw_req = dtlb_ld.ptw_req_out[i];
            v_hit = ld_vec_hit;
        } else if (i < LdPorts + StPorts) {
            raw_req = dtlb_st.ptw_req_out[i - LdPorts];
            v_hit = st_vec_hit;
        } else {
            raw_req = dtlb_pf.ptw_req_out[i - LdPorts - StPorts];
            v_hit = pf_vec_hit;
        }
        bool filtered_by_resp = resp_v && v_hit &&
            ptw_resp_data_reg.read().hit(raw_req.vpn, tlbcsr_delayed.satp_asid,
                                         tlbcsr_delayed.vsatp_asid, tlbcsr_delayed.hgatp_vmid, true);
        ptw_reqs[i] = raw_req;
        ptw_reqs[i].ready = filter_req_ready[i];
        ptw_reqs[i].valid = raw_req.valid && !filtered_by_resp;
    }

    for (size_t i = 0; i < 3; ++i) {
        bool tr = dtlb_ld.ptw_req_out[i].valid && ((vec & 0x1u) != 0) && resp_v &&
                  ptw_resp_data_reg.read().hit(dtlb_ld.ptw_req_out[i].vpn, tlbcsr_delayed.satp_asid,
                                               tlbcsr_delayed.vsatp_asid, tlbcsr_delayed.hgatp_vmid, true);
        tlbreplay_reg[i].write(tr);
        dtlb_ld0_tlbreplay_reg[i].write(dtlb_ld.tlbreplay_out[i]);
    }

    const bool flush = sfence_delayed.valid || tlbcsr_delayed.satp_changed ||
                       tlbcsr_delayed.vsatp_changed || tlbcsr_delayed.hgatp_changed ||
                       tlbcsr_delayed.priv_virt_changed;
    ptw_resp_v.write(filter_resp_valid && !flush);
    ptw_resp_data_reg.update(filter_resp_data, filter_resp_valid);
    ptw_resp_vec_reg.update(filter_resp_vec, filter_resp_valid);
    ptw_resp_gpa_reg.update(filter_resp_gpa, filter_resp_valid);
}

void DTLB::posedge() {
    dtlb_ld.posedge(in_reset);
    dtlb_st.posedge(in_reset);
    dtlb_pf.posedge(in_reset);
    pmp.posedge(in_reset);
    for (auto& c : pmp_checkers) c.posedge();
    ptw_resp_data_reg.posedge();
    ptw_resp_vec_reg.posedge();
    ptw_resp_gpa_reg.posedge();

    if (in_reset) {
        ptw_resp_v.reset();
        for (size_t i = 0; i < 3; ++i) {
            tlbreplay_reg[i].reset();
            dtlb_ld0_tlbreplay_reg[i].reset();
        }
    } else {
        ptw_resp_v.posedge();
        for (size_t i = 0; i < 3; ++i) {
            tlbreplay_reg[i].posedge();
            dtlb_ld0_tlbreplay_reg[i].posedge();
        }
    }
}

bool DTLB::translate(uint64_t vaddr, uint64_t& paddr, uint8_t /*asid*/) {
    paddr = vaddr & 0xFFFFFFFFFFFFULL;
    return true;
}

void DTLB::insert(uint64_t /*vpn*/, uint64_t /*ppn*/, uint8_t /*asid*/, uint8_t /*perm*/) {}

void DTLB::flush() {
    dtlb_ld.reset();
    dtlb_st.reset();
    dtlb_pf.reset();
}

} // namespace gem5::kmhv3
