// ============================================================================
// Verilator End-to-End Verification for FPGA v5 DVB-T 2K TX (QPSK / 16-QAM / 64-QAM)
// ============================================================================
// Tests rtl/dvbt_tx_axi.v + dvbt_tx_core.v + dvbt_tx_tps.v + interp3_fir.v
// driven directly by sw/dvbt_tx_fec.h across all 3 constellations:
//   1. Checks MAGIC == 0x44565458 ("DVTX") and CAP_VER is v5 with the 16/64-QAM bit (0x0005000F, 0x0005001F with 1x rate)
//   2. Exercises QPSK (96 w/sym), 16-QAM (190 w/sym), and 64-QAM (304 w/sym)
//   3. Captures all 2048 IFFT input bins from m_axis_fft_tdata and verifies:
//        - Exact ETSI EN 300 744 Figure 9 Gray constellation amplitudes
//          (QPSK +/-8485; 16-QAM +/-3795,11384; 64-QAM +/-1852,5555,9258,12961)
//        - Exact TPS DBPSK bits s[1..67] including s25..s26 constellation ID
//          and BCH(67,53) parity check == 0 over a full 68-symbol frame
//        - Zero header resync errors (hdr_errors == 0) & zero sequence gaps (seq_errors == 0)
//
// Build & run on Linux/WSL:
//   verilator --cc --exe --build -j 0 -Wall -Irtl -Isw \
//       rtl/dvbt_tx_axi.v rtl/dvbt_tx_core.v rtl/dvbt_tx_tps.v rtl/interp3_fir.v \
//       sim/tb_dvbt_tx_qam.cpp -o Vdvbt_tx_qam
//   ./obj_dir/Vdvbt_tx_qam
// ============================================================================

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <vector>

#include "Vdvbt_tx_axi.h"
#include "verilated.h"
#include "dvbt_tx_fec.h"

static const int TPS_K[17] = {
    34, 50, 209, 346, 413, 569, 595, 688, 790,
    901, 1073, 1219, 1262, 1286, 1469, 1594, 1687
};

static const int CP_K[45] = {
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483,
    525, 531, 618, 636, 714, 759, 765, 780, 804, 873, 888, 918, 939, 942,
    969, 984, 1050, 1101, 1107, 1110, 1137, 1140, 1146, 1206, 1269, 1323,
    1377, 1491, 1683, 1704
};

static bool is_cp(int k) {
    for (int i = 0; i < 45; ++i) if (CP_K[i] == k) return true;
    return false;
}
static bool is_tps(int k) {
    for (int i = 0; i < 17; ++i) if (TPS_K[i] == k) return true;
    return false;
}

class TxHarness {
public:
    Vdvbt_tx_axi dut;
    uint64_t cycle = 0;

    TxHarness() {
        dut.s_axi_aclk = 0;
        dut.s_axi_aresetn = 0;
        dut.s_axi_awaddr = 0;
        dut.s_axi_awvalid = 0;
        dut.s_axi_wdata = 0;
        dut.s_axi_wstrb = 0;
        dut.s_axi_wvalid = 0;
        dut.s_axi_bready = 0;
        dut.s_axi_araddr = 0;
        dut.s_axi_arvalid = 0;
        dut.s_axi_rready = 0;

        dut.iq_clk = 0;
        dut.iq_rst_n = 0;
        dut.upack_rd_valid = 0;
        dut.upack_i_in = 0;
        dut.upack_q_in = 0;
        dut.upack_i2_in = 0;
        dut.upack_q2_in = 0;
        dut.dac_rd_req = 1;
        dut.m_axis_fft_cfg_tready = 1;
        dut.m_axis_fft_tready = 1;
        dut.s_axis_fft_tvalid = 0;
        dut.s_axis_fft_tdata = 0;
        dut.s_axis_fft_tlast = 0;

        for (int i = 0; i < 20; ++i) tick();
        dut.s_axi_aresetn = 1;
        dut.iq_rst_n = 1;
        for (int i = 0; i < 20; ++i) tick();
    }

    void tick() {
        dut.s_axi_aclk = 1;
        dut.iq_clk = 1;
        dut.eval();
        dut.s_axi_aclk = 0;
        dut.iq_clk = 0;
        dut.eval();
        cycle++;
    }

    void axi_write(uint32_t addr, uint32_t val) {
        dut.s_axi_awaddr = addr & 0x3F;
        dut.s_axi_awvalid = 1;
        dut.s_axi_wdata = val;
        dut.s_axi_wstrb = 0xF;
        dut.s_axi_wvalid = 1;
        dut.s_axi_bready = 1;
        dut.eval();
        for (int i = 0; i < 16; ++i) {
            bool aw_hs = dut.s_axi_awvalid && dut.s_axi_awready;
            bool w_hs  = dut.s_axi_wvalid  && dut.s_axi_wready;
            bool b_hs  = dut.s_axi_bvalid  && dut.s_axi_bready;
            tick();
            if (aw_hs) dut.s_axi_awvalid = 0;
            if (w_hs)  dut.s_axi_wvalid  = 0;
            if (b_hs)  break;
        }
        dut.s_axi_awvalid = 0;
        dut.s_axi_wvalid = 0;
        dut.s_axi_bready = 0;
        for (int i = 0; i < 8; ++i) tick();
    }

    uint32_t axi_read(uint32_t addr) {
        dut.s_axi_araddr = addr & 0x3F;
        dut.s_axi_arvalid = 1;
        dut.s_axi_rready = 1;
        dut.eval();
        uint32_t r = 0;
        for (int i = 0; i < 16; ++i) {
            bool ar_hs = dut.s_axi_arvalid && dut.s_axi_arready;
            bool r_hs  = dut.s_axi_rvalid  && dut.s_axi_rready;
            if (r_hs) r = dut.s_axi_rdata;
            tick();
            if (ar_hs) dut.s_axi_arvalid = 0;
            if (r_hs)  break;
        }
        dut.s_axi_arvalid = 0;
        dut.s_axi_rready = 0;
        tick();
        return r;
    }
};

static bool verify_mode(TxHarness& tb, int mod_code, const char* name, int fec_code, int gi_sel, bool hw_fec) {
    printf("=== Testing %s %s (mod=%d, fec=%d, gi=%d) ===\n",
           name, hw_fec ? "[HW_TX_FEC]" : "[SW_FEC]", mod_code, fec_code, gi_sel);

    // Build 70 OFDM symbols (or raw 188B MPEG-TS words for HW TX FEC mode!)
    DvbtTxFec fec;
    dvbt_tx_fec_init_ex(&fec, fec_code, mod_code);
    const int sym_w = dvbt_tx_fec_sym_words(mod_code);
    std::vector<uint32_t> stream;
    uint32_t sym_tmp[2 * DVBT_TX_MAX_SYM_WORDS];
    int n_syms_target = 70;
    int n_syms_gen = 0;
    uint8_t pkt[188];
    uint32_t pkt_seq = 0;
    while (n_syms_gen < n_syms_target) {
        pkt[0] = 0x47;
        pkt[1] = 0x06;
        pkt[2] = 0x41;
        pkt[3] = (uint8_t)(0x10 | (pkt_seq & 0x0F));
        for (int i = 4; i < 188; ++i) pkt[i] = (uint8_t)((pkt_seq * 37 + i * 13) & 0xFF);
        pkt_seq++;
        int ns = dvbt_tx_fec_feed_ts(&fec, pkt, sym_tmp);
        if (hw_fec) {
            // Pack raw 188B TS packet as 47 x 32-bit little-endian words directly into FPGA!
            for (int w = 0; w < 47; ++w) {
                uint32_t v = (uint32_t)pkt[4 * w + 0] |
                             ((uint32_t)pkt[4 * w + 1] << 8) |
                             ((uint32_t)pkt[4 * w + 2] << 16) |
                             ((uint32_t)pkt[4 * w + 3] << 24);
                stream.push_back(v);
            }
            n_syms_gen += ns;
        } else {
            for (int s = 0; s < ns && n_syms_gen < n_syms_target; ++s) {
                stream.insert(stream.end(), sym_tmp + s * sym_w, sym_tmp + (s + 1) * sym_w);
                n_syms_gen++;
            }
        }
    }

    // Clear stimulus lines before soft-resetting core for this modulation mode
    tb.dut.upack_rd_valid = 0;
    tb.dut.s_axis_fft_tvalid = 0;
    tb.dut.s_axis_fft_tlast = 0;

    // Configure CTRL with soft_reset=1 then soft_reset=0
    uint32_t ctrl = ((uint32_t)(hw_fec ? 1 : 0) << 13) |
                    ((uint32_t)(mod_code & 3) << 10) |
                    (2U << 8) | // 16-samp RC window
                    ((uint32_t)(fec_code & 7) << 5) |
                    (0U << 4) | // 1x bypass FIR for fast sim
                    ((uint32_t)(gi_sel & 3) << 1) | 1U;
    tb.axi_write(0x00, ctrl | 8U);
    for (int i = 0; i < 20; ++i) tb.tick();
    tb.axi_write(0x00, ctrl);
    for (int i = 0; i < 20; ++i) tb.tick();

    // Expected exact amplitude sets per ETSI EN 300 744 Figure 9
    std::set<int> expected_amps;
    if (mod_code == DVBT_MOD_QPSK) {
        expected_amps = {-8485, 8485};
    } else if (mod_code == DVBT_MOD_16QAM) {
        expected_amps = {-11384, -3795, 3795, 11384};
    } else {
        expected_amps = {-12961, -9258, -5555, -1852, 1852, 5555, 9258, 12961};
    }

    std::set<int> seen_re, seen_im;
    int tps_phase_prev[17] = {0};
    int tps_bits[68] = {0};
    int bad_amp = 0, bad_tps_agree = 0;
    size_t rd_pos = 0;
    int fft_syms_rx = 0;
    int fft_bin = 0;
    int16_t cur_sym_re[2048], cur_sym_im[2048];
    int fake_ifft_cnt = -1;

    // Run until 68 symbols pass through m_axis_fft_tdata
    for (int cyc = 0; cyc < 500000 && fft_syms_rx < 68; ++cyc) {
        // Feed upack when requested
        if (tb.dut.upack_rd_en && rd_pos < stream.size()) {
            uint32_t w = stream[rd_pos++];
            tb.dut.upack_rd_valid = 1;
            tb.dut.upack_i_in = (uint16_t)(w & 0xFFFFU);
            tb.dut.upack_q_in = (uint16_t)((w >> 16) & 0xFFFFU);
        } else {
            tb.dut.upack_rd_valid = 0;
        }

        // Capture IFFT input stream
        if (tb.dut.m_axis_fft_tvalid && tb.dut.m_axis_fft_tready) {
            uint32_t d = tb.dut.m_axis_fft_tdata;
            cur_sym_re[fft_bin] = (int16_t)(d & 0xFFFFU);
            cur_sym_im[fft_bin] = (int16_t)((d >> 16) & 0xFFFFU);
            fft_bin++;
            if (tb.dut.m_axis_fft_tlast || fft_bin == 2048) {
                int sidx = fft_syms_rx;
                int sp_start = 3 * (sidx % 4);
                int tps_flip_votes = 0;
                for (int k = 0; k <= 1704; ++k) {
                    int bin = (k + 172) ^ 1024;
                    int re = cur_sym_re[bin];
                    int im = cur_sym_im[bin];
                    bool pilot = is_cp(k) || ((k >= sp_start) && (((k - sp_start) % 12) == 0));
                    bool tps   = !pilot && is_tps(k);
                    if (pilot) {
                        if (std::abs(re) != 16000 || im != 0) bad_amp++;
                    } else if (tps) {
                        if (std::abs(re) != 12000 || im != 0) bad_amp++;
                        int ti = -1;
                        for (int t = 0; t < 17; ++t) if (TPS_K[t] == k) ti = t;
                        if (ti >= 0) {
                            int sgn = (re > 0) ? 1 : -1;
                            if (sidx > 0 && sgn != tps_phase_prev[ti]) tps_flip_votes++;
                            tps_phase_prev[ti] = sgn;
                        }
                    } else {
                        seen_re.insert(re);
                        seen_im.insert(im);
                        if (!expected_amps.count(re) || !expected_amps.count(im)) bad_amp++;
                    }
                }
                if (sidx > 0) {
                    if (tps_flip_votes != 0 && tps_flip_votes != 17) bad_tps_agree++;
                    tps_bits[sidx] = (tps_flip_votes > 8) ? 1 : 0;
                }
                fft_syms_rx++;
                fft_bin = 0;
                fake_ifft_cnt = 0; // trigger dummy IFFT completion so pipeline keeps draining
            }
        }

        // Emit dummy 2048-sample IFFT output so time_mem / ifft_inflight never stalls
        if (fake_ifft_cnt >= 0) {
            tb.dut.s_axis_fft_tvalid = 1;
            tb.dut.s_axis_fft_tdata = 0;
            tb.dut.s_axis_fft_tlast = (fake_ifft_cnt == 2047) ? 1 : 0;
            if (++fake_ifft_cnt >= 2048) fake_ifft_cnt = -1;
        } else {
            tb.dut.s_axis_fft_tvalid = 0;
            tb.dut.s_axis_fft_tlast = 0;
        }

        tb.tick();
    }

    // Wait a few cycles for coherent CDC telemetry snapshot
    for (int i = 0; i < 40; ++i) tb.tick();
    uint32_t err_reg = tb.axi_read(0x20);
    uint16_t hdr_err = (uint16_t)(err_reg & 0xFFFFU);
    uint16_t seq_err = (uint16_t)((err_reg >> 16) & 0xFFFFU);

    // Decode TPS fields s1..s67 and verify BCH(67,53) syndrome == 0
    auto bits_val = [&](int a, int b) {
        int v = 0;
        for (int i = a; i <= b; ++i) v = (v << 1) | tps_bits[i];
        return v;
    };
    int tps_sync = bits_val(1, 16);
    int tps_mod  = bits_val(25, 26);
    int tps_fec  = bits_val(30, 32);
    int tps_gi   = bits_val(36, 37);
    uint32_t bch = 0;
    for (int i = 1; i <= 67; ++i) {
        uint32_t fb = ((bch >> 13) & 1U) ^ (uint32_t)tps_bits[i];
        bch = ((bch << 1) & 0x3FFFU) ^ (fb ? 0x0377U : 0U);
    }

    bool ok = (fft_syms_rx == 68) &&
              (bad_amp == 0) &&
              (bad_tps_agree == 0) &&
              (seen_re == expected_amps) &&
              (seen_im == expected_amps) &&
              (hdr_err == 0) && (seq_err == 0) &&
              (tps_sync == 0x35EE) &&
              (tps_mod == mod_code) &&
              (tps_fec == fec_code) &&
              (tps_gi == gi_sel) &&
              (bch == 0);

    printf("  syms=%d/68 levels=%zu/%zu bad_amp=%d hdr_err=%u seq_err=%u TPS(sync=0x%04X mod=%d fec=%d gi=%d bch=0x%04X) -> %s\n",
           fft_syms_rx, seen_re.size(), expected_amps.size(), bad_amp,
           (unsigned)hdr_err, (unsigned)seq_err,
           tps_sync, tps_mod, tps_fec, tps_gi, bch,
           ok ? "PASS" : "FAIL");
    return ok;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    TxHarness tb;

    uint32_t magic = tb.axi_read(0x04);
    uint32_t cap   = tb.axi_read(0x24);
    printf("AXI MAGIC=0x%08X CAP_VER=0x%08X\n", magic, cap);
    // v6 (HW TX FEC) or v5; bit 5 (1x full rate) may be set on top
    if (magic != 0x44565458U || (cap >> 16) < 5U || (cap & 0x0FU) != 0x0FU) {
        fprintf(stderr, "FAIL: unexpected MAGIC or CAP_VER (expected 0x44565458 / v5+ with QAM bits)\n");
        return 1;
    }

    bool all_ok = true;
    // Legacy packed-symbol modes (CTRL[13]=0)
    all_ok &= verify_mode(tb, DVBT_MOD_QPSK,  "QPSK",   DVBT_FEC_23, 0, false);
    all_ok &= verify_mode(tb, DVBT_MOD_16QAM, "16-QAM", DVBT_FEC_34, 1, false);
    all_ok &= verify_mode(tb, DVBT_MOD_64QAM, "64-QAM", DVBT_FEC_56, 2, false);
    // Phase 2 HW TX FEC raw 188B MPEG-TS modes (CTRL[13]=1)
    all_ok &= verify_mode(tb, DVBT_MOD_QPSK,  "QPSK",   DVBT_FEC_23, 0, true);
    all_ok &= verify_mode(tb, DVBT_MOD_16QAM, "16-QAM", DVBT_FEC_34, 1, true);
    all_ok &= verify_mode(tb, DVBT_MOD_64QAM, "64-QAM", DVBT_FEC_56, 2, true);

    printf("\n=== FPGA v6 TX QAM + HW FEC Verification: %s ===\n", all_ok ? "ALL PASSED" : "FAILED");
    return all_ok ? 0 : 1;
}
