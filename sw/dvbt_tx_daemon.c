// ============================================================================
// LibreSDR Standalone Onboard FPGA DVB-T 2K QPSK TX Daemon & Web Panel (:8089)
// ============================================================================
// Runs 100% onboard the LibreSDR ARM Cortex-A9 (<1.5% CPU!) driving our FPGA
// rtl/dvbt_tx_axi.v core at 0x43C40000 (MAGIC="DVTX") via standard local
// `iio_writedev cf-ad9361-dds-core-lpc voltage0 voltage1` (axi_ad9361_dac_dma):
//   - Input sources (ZERO PC SDR software / ZERO GNU Radio needed!):
//       1. Standalone SD-card MPEG-TS file loop (/boot/dvbt/test_pattern.ts)
//       2. Live UDP MPEG-TS ingest (udp://<sdr-ip>:5000) w/ Auto-Key VOX
//       3. Live TCP MPEG-TS ingest (tcp://<sdr-ip>:9002) w/ Auto-Key VOX
//   - Automatic null-packet (PID 0x1FFF) stuffing paced cleanly by FPGA DAC DMA
//   - Never touches shared AD9363A sampling_frequency (keeps 6.857143 MSPS
//     locked for simultaneous full-duplex 1255 MHz RX!)
//   - Strict RF safety: always mutes AD9363A (-89 dB + TX_LO powerdown=1) on
//     startup, stop, inhibit, VOX timeout, or SIGINT/SIGTERM!
//
// Cross-compile for LibreSDR:
//   arm-linux-gnueabihf-gcc -O3 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard
//       -static -Wall -Wextra -Werror sw/dvbt_tx_daemon.c -lm -lpthread -o sw/dvbt_tx_daemon_arm
// ============================================================================

#define _GNU_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "dvbt_tx_fec.h"
#include "dvbt2_tx.h"
#include "dvbt_auth.h"
#include "dvbt_devname.h"
#include "dvbt_stream_key.h"
#include "iio_dma.h"
#include "dvbt_tls.h"
#include "dvbt_perf.h"
#include "dvbt_mux.h"
#include "dvbt_ws_pacer.h"
#include "dvbt_fpga_cores.h"
#include "dvbt_core_arbiter.h"
#include "ntsc_tx_core.h"
#include "ad9361_fir.h"

// Repeater multiplexer (mux mode): source 0 = the main input (RTMP / UDP :5000 / TCP :9002 / WS, via the
// ring below), sources 1..3 = extra programs over UDP (e.g. the repeater PC's spectrum + IAX feed).
static Mux g_mux;
#define MUX_CFG_FILE "/boot/dvbt/mux.json"

static volatile sig_atomic_t g_stop = 0;
static volatile sig_atomic_t g_emer_inhibit = 0;
static void on_sig(int sig) { (void)sig; g_stop = 1; }
static void on_sigusr1(int sig) { (void)sig; g_emer_inhibit = 1; }

static uint16_t iq_gain_db_to_q12(double db) {
    if (db < -12.0) db = -12.0;
    if (db > 20.0)  db = 20.0;
    double lin = 4096.0 * pow(10.0, db / 20.0);
    if (lin < 1024.0)  lin = 1024.0;
    if (lin > 40960.0) lin = 40960.0;
    return (uint16_t)(lin + 0.5);
}

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

// ============================================================================
// AD9361 Local Sysfs RF Control (/sys/bus/iio/devices/iio:device0)
// ============================================================================
#define AD9361_SYSFS "/sys/bus/iio/devices/iio:device0"

static int sysfs_read_str(const char* attr, char* out, size_t len) {
    char path[256];
    snprintf(path, sizeof(path), "%s/%s", AD9361_SYSFS, attr);
    FILE* f = fopen(path, "r");
    if (!f) return -1;
    if (!fgets(out, (int)len, f)) { fclose(f); return -1; }
    fclose(f);
    size_t n = strlen(out);
    while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r')) out[--n] = '\0';
    return 0;
}

static int sysfs_write_str(const char* attr, const char* val) {
    char path[256];
    snprintf(path, sizeof(path), "%s/%s", AD9361_SYSFS, attr);
    FILE* f = fopen(path, "w");
    if (!f) return -1;
    int rc = (fputs(val, f) == EOF) ? -1 : 0;
    if (fclose(f) != 0) rc = -1;
    return rc;
}

static int sysfs_read_ll(const char* attr, long long* out) {
    char b[64];
    if (sysfs_read_str(attr, b, sizeof(b)) != 0) return -1;
    char* end = NULL;
    long long v = strtoll(b, &end, 10);
    if (end == b) return -1;
    *out = v;
    return 0;
}

static int iio_dev_read_ll(const char* dev_name, const char* attr, long long* out) {
    int idx = iio_dma_find_device(dev_name);
    if (idx < 0) return -1;
    char p[160], b[64];
    snprintf(p, sizeof(p), "/sys/bus/iio/devices/iio:device%d/%s", idx, attr);
    if (iio_dma_read_sysfs(p, b, sizeof(b)) != 0) return -1;
    char* end = NULL;
    long long v = strtoll(b, &end, 10);
    if (end == b) return -1;
    *out = v;
    return 0;
}

static void iio_dev_set_rate(const char* dev_name, const char* attr, long rate_hz) {
    int idx = iio_dma_find_device(dev_name);
    if (idx < 0) return;
    char p[160], v[32];
    snprintf(p, sizeof(p), "/sys/bus/iio/devices/iio:device%d/%s", idx, attr);
    snprintf(v, sizeof(v), "%ld", rate_hz);
    (void)iio_dma_write_sysfs(p, v);
}

// ============================================================================
// FPGA TX AXI4-Lite Control/Telemetry (/dev/mem, 0x43C40000, MAGIC="DVTX")
// ============================================================================
#define TX_REG_CTRL       (0x00 / 4)
#define TX_REG_MAGIC      (0x04 / 4)
#define TX_REG_STATUS     (0x08 / 4)
#define TX_REG_SYM_COUNT  (0x0C / 4)
#define TX_REG_UNDERRUNS  (0x10 / 4)
#define TX_REG_TX_GAIN    (0x14 / 4)
#define TX_REG_FFT_CFG    (0x18 / 4)
#define TX_REG_CLIP_COUNT (0x1C / 4)
#define TX_REG_ERR_COUNT  (0x20 / 4)
#define TX_REG_CAP_VER    (0x24 / 4)
#define TX_REG_T2_CFG     (0x28 / 4)
#define TX_REG_T2_L1_ADDR (0x2C / 4)
#define TX_REG_T2_L1_DATA (0x30 / 4)
#define TX_REG_T2_FRAMES  (0x34 / 4)
#define TX_REG_CFR_CFG    (0x38 / 4)
#define TX_REG_CFR_CLIPS  (0x3C / 4)
#define TX_REG_DPD_ADDR   (0x40 / 4)
#define TX_REG_DPD_DATA   (0x44 / 4)
#define TX_REG_DPD_CLIPS  (0x48 / 4)
#define DVBT_TX_MAGIC     0x44565458U // "DVTX"

typedef struct {
    int fd;
    volatile uint32_t* regs;
    uint32_t base;
    uint32_t cap_ver; // 0 on v3, 0x00040007 on v4, 0x0005000F on v5 (16-QAM/64-QAM)
    int chan_sel_ok;  // bitstream has CTRL[12] (TX1/TX2 channel select): read-back probe
    int cfr_ok;       // bitstream has 0x38 radial OFDM CFR register: read-back probe
    int nb_hb_ok;     // bitstream has CTRL[17:16] 2x/4x/8x narrowband HB interpolator: read-back probe
    int nb_div;       // active CTRL[17:16] value (0=1x, 1=2x, 2=4x, 3=8x)
    int dpd_ok;       // bitstream has CTRL[18] + 0x40..0x48 PA DPD LUT: read-back probe
    int dpd_en;       // active CTRL[18] state
} TxFpga;
static volatile int g_tx_nb_hb_ok = 0;

static int tx_fpga_has_v5(const TxFpga* f) {
    return (f && f->regs && (((f->cap_ver >> 16) >= 5U) || ((f->cap_ver & 8U) != 0U))) ? 1 : 0;
}

static int tx_fpga_has_full_rate(const TxFpga* f) {
    // Bit 5 (0x20) = 1x full-rate (3..8 MHz). Hybrid Core v1 (0x000900DF) has full 1x pipeline
    // and sets bit 6 (0x40 = t2_ok) with bit 5 accidentally cleared in CAP_VER, so treat 0x40 as 1x-capable.
    return (f && f->regs && ((f->cap_ver & 0x20U) || (f->cap_ver & 0x40U))) ? 1 : 0;
}

static int tx_fpga_has_hw_fec(const TxFpga* f) {
    // v6 and bit 4: a v5 image never has the HW TX FEC; Dedicated HW-FEC T2 core (bit 8 only) omits DVB-T HW TX FEC;
    // Unified Core (bit 9 = 0x200, CAP_VER=0x000B037F) includes BOTH DVB-T HW TX FEC and DVB-T2 HW TX FEC!
    return (f && f->regs && ((f->cap_ver >> 16) >= 6U) && ((f->cap_ver & 16U) != 0U) &&
            (((f->cap_ver & 0x100U) == 0U) || ((f->cap_ver & 0x200U) != 0U))) ? 1 : 0;
}

static int tx_fpga_has_t2(const TxFpga* f) {
    // Hybrid Core v1+: major version >= 9 AND bit 6 (0x000900DF / 0x0009007F / 0x0009006F).
    // Note: v8/v9.0 TX reports 0x0008007F (bit 6 already set, major version 8 -> NOT T2 capable!).
    return (f && f->regs && ((f->cap_ver >> 16) >= 9U) && ((f->cap_ver & 0x40U) != 0U)) ? 1 : 0;
}

static int tx_fpga_has_t2_hw_fec(const TxFpga* f) {
    // Bit 8 (0x100) = Dedicated FPGA Hardware DVB-T2 TX FEC (raw 188B TS DMA, full 1-8 MHz QPSK..256-QAM)
    return (f && f->regs && ((f->cap_ver & 0x100U) != 0U)) ? 1 : 0;
}

// RF output port: 1 = TX1 (default), 2 = TX2 (needs chan_sel_ok). Takes effect at key-up.
static volatile int g_tx_rf_port = 1;
static int tx_rf_port_active(const TxFpga* f) { return (g_tx_rf_port == 2 && f && f->chan_sel_ok) ? 2 : 1; }
// Port latched at key-up: the FPGA CTRL[12], the DMA channel pair and the
// attenuation all follow this one value, so a mid-air request cannot split them.
static int g_tx_port_live = 1;

// Reference clock (LibreSDR vctcxo_lock IP at 0x43C00000, driven by Tezuka's gpsdo_boot.sh):
static volatile int g_fpga_swapping = 0;
// read-only view for /api/tx/status. 0x08 live DAC setpoint, 0x0C [1:0] source select
// (0 = 10 MHz, 1/2 = PPS, 3 = none), 0x10 [0] locked, [1] reference present.
#define VCXO_BASE 0x43C00000U
#define VCXO_DT_NODE "/sys/firmware/devicetree/base/amba_pl@0/vcxoctrl@43c00000"
static volatile uint32_t* g_vcxo = NULL;

static void vcxo_open(void) {
    if (access(VCXO_DT_NODE, F_OK) != 0) return;      // not a board with the IP (e.g. Pluto+)
    int fd = open("/dev/mem", O_RDONLY | O_SYNC | O_CLOEXEC);
    if (fd < 0) return;
    void* p = mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, fd, VCXO_BASE);
    close(fd);
    if (p != MAP_FAILED) g_vcxo = (volatile uint32_t*)p;
}

static void vcxo_status_json(char* out, size_t sz) {
    if (!g_vcxo) { snprintf(out, sz, "{\"hw\":false}"); return; }
    uint32_t sel = g_vcxo[0x0C / 4] & 3U, st = g_vcxo[0x10 / 4], dac = g_vcxo[0x08 / 4] & 0xFFFFU;
    const char* src = (sel == 0U) ? "10mhz" : (sel == 3U) ? "none" : "pps";
    snprintf(out, sz, "{\"hw\":true,\"source\":\"%s\",\"ref_present\":%s,\"locked\":%s,\"dac\":%u}",
             src, (st & 2U) ? "true" : "false", (st & 1U) ? "true" : "false", (unsigned)dac);
}

static int tx_fpga_open(TxFpga* f, uint32_t base) {
    memset(f, 0, sizeof(*f));
    f->fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (f->fd < 0) { perror("[tx_fpga] open /dev/mem"); return -1; }
    void* p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, f->fd, base);
    if (p == MAP_FAILED) { perror("[tx_fpga] mmap"); close(f->fd); f->fd = -1; return -1; }
    f->regs = (volatile uint32_t*)p;
    f->base = base;
    uint32_t magic = f->regs[TX_REG_MAGIC];
    if (magic != DVBT_TX_MAGIC) {
        fprintf(stderr, "[tx_fpga] Expected MAGIC 0x%08X at 0x%08X, got 0x%08X\n",
                DVBT_TX_MAGIC, base, magic);
        munmap((void*)f->regs, 0x1000);
        close(f->fd);
        f->regs = NULL; f->fd = -1;
        return -1;
    }
    f->cap_ver = f->regs[TX_REG_CAP_VER];
    // Channel-select probe (enable=0: bypass is unaffected by CTRL[12]; v5 mod_sel uses CTRL[11:10])
    f->regs[TX_REG_CTRL] = 1U << 12;
    f->chan_sel_ok = ((f->regs[TX_REG_CTRL] >> 12) & 1U) ? 1 : 0;
    // Narrowband 2x/4x/8x HB interpolator probe: CTRL[17:16] read back on Pass 2B+ bitstreams
    f->regs[TX_REG_CTRL] = 3U << 16;
    f->nb_hb_ok = (((f->regs[TX_REG_CTRL] >> 16) & 3U) == 3U) ? 1 : 0;
    __atomic_store_n(&g_tx_nb_hb_ok, f->nb_hb_ok, __ATOMIC_RELEASE);
    // PA Pre-Distortion (DPD) LUT probe: CTRL[18] read back on Phase 3+ bitstreams
    f->regs[TX_REG_CTRL] = 1U << 18;
    f->dpd_ok = ((f->regs[TX_REG_CTRL] >> 18) & 1U) ? 1 : 0;
    f->dpd_en = 0;
    f->regs[TX_REG_CTRL] = 0U; // Boot safe in bypass/off
    f->regs[TX_REG_TX_GAIN] = 12128U; // 2.961x Q12 -> 6000 LSB RMS (-14.7 dBFS, exact match to sw/dvbt_tx.py)
    // Radial CFR probe (0x38 returns 0 on older bitstreams, readback matches on CFR-enabled cores)
    f->regs[TX_REG_CFR_CFG] = 1U;
    f->cfr_ok = ((f->regs[TX_REG_CFR_CFG] & 0xFFFFU) == 1U) ? 1 : 0;
    f->regs[TX_REG_CFR_CFG] = 0U; // Default CFR bypassed until explicitly configured
    const char* ver_tag = (tx_fpga_has_hw_fec(f) && tx_fpga_has_t2_hw_fec(f)) ? " Unified 100% HW-FEC DVB-T + DVB-T2 Core v1.0" :
                          tx_fpga_has_t2_hw_fec(f) ? " Dedicated HW-FEC DVB-T2 Core v1.0" :
                          tx_fpga_has_t2(f) ? " Hybrid DVB-T/T2 Core v1.0" :
                          tx_fpga_has_hw_fec(f) ? " v6 (QPSK/16/64-QAM + HW TX FEC)" :
                          tx_fpga_has_v5(f) ? " v5 (QPSK/16-QAM/64-QAM)" :
                          ((f->cap_ver != 0U) ? " v4" : " v3");
    fprintf(stderr, "[tx_fpga] Found DVB-T TX core at 0x%08X (MAGIC=DVTX, cap=0x%08X%s%s%s%s%s)\n",
            base, f->cap_ver, ver_tag, f->chan_sel_ok ? ", TX1/TX2 select" : "",
            f->cfr_ok ? ", Radial CFR" : "", f->nb_hb_ok ? ", NB-HB 2x/4x/8x" : "",
            f->dpd_ok ? ", PA DPD LUT" : "");
    return 0;
}

static void tx_fpga_load_dpd_rapp(TxFpga* f, int enable, double comp_db, double p_knee, double pm_deg) {
    if (!f || !f->regs || !f->dpd_ok) return;
    if (comp_db < 0.0) comp_db = 0.0;
    if (comp_db > 6.5) comp_db = 6.5;
    if (p_knee < 1.2)  p_knee = 1.2;
    if (p_knee > 6.0)  p_knee = 6.0;
    if (pm_deg < -35.0) pm_deg = -35.0;
    if (pm_deg >  35.0) pm_deg =  35.0;

    int active = (enable && (comp_db > 0.05 || fabs(pm_deg) > 0.2)) ? 1 : 0;
    f->regs[TX_REG_DPD_ADDR] = 0U;
    if (!active) {
        for (int k = 0; k < 128; ++k) f->regs[TX_REG_DPD_DATA] = 0x00002000U; // identity Q13: 1.0 + j0
    } else {
        const double r_max = 31000.0;
        double lin_target = pow(10.0, -comp_db / 20.0);
        double asat = 1e9;
        if (comp_db > 0.05) {
            double term = pow(10.0, (p_knee * comp_db) / 10.0) - 1.0;
            if (term < 1e-6) term = 1e-6;
            asat = r_max / pow(term, 1.0 / (2.0 * p_knee));
        }
        const double pm_rad = pm_deg * 3.14159265358979323846 / 180.0;
        for (int k = 0; k < 128; ++k) {
            double r_in = ((double)k + 0.5) * 256.0;
            double y_des = r_in * lin_target;
            double r_pre = y_des;
            if (comp_db > 0.05) {
                if (y_des > asat * 0.96) y_des = asat * 0.96;
                double denom = 1.0 - pow(y_des / asat, 2.0 * p_knee);
                if (denom < 0.04) denom = 0.04;
                r_pre = y_des / pow(denom, 1.0 / (2.0 * p_knee));
            }
            double g_mag = r_pre / r_in;
            if (g_mag > 3.5) g_mag = 3.5;
            double u = (comp_db > 0.05) ? (r_pre / asat) : (r_in / r_max);
            double phi_pre = -pm_rad * (u * u) / (1.0 + u * u);
            int gi = (int)llround(g_mag * cos(phi_pre) * 8192.0);
            int gq = (int)llround(g_mag * sin(phi_pre) * 8192.0);
            if (gi > 32767) gi = 32767; else if (gi < -32768) gi = -32768;
            if (gq > 32767) gq = 32767; else if (gq < -32768) gq = -32768;
            uint32_t w = (((uint32_t)(uint16_t)(int16_t)gq) << 16) | (uint16_t)(int16_t)gi;
            f->regs[TX_REG_DPD_DATA] = w;
        }
    }
    f->dpd_en = active;
    uint32_t cur = f->regs[TX_REG_CTRL];
    if (active) cur |=  (1U << 18);
    else        cur &= ~(1U << 18);
    f->regs[TX_REG_CTRL] = cur;
}

static void tx_fpga_enable_ex(TxFpga* f, int gi_sel, int interp3, int nb_div, int fec_code, int mod_code, uint16_t gain_q12, int hw_fec_en, int t2_mode) {
    if (!f->regs) return;
    f->regs[TX_REG_TX_GAIN] = gain_q12;
    f->nb_div = (f->nb_hb_ok && interp3) ? (nb_div & 3) : 0;
    uint32_t nb_bits  = ((uint32_t)(f->nb_div & 3) << 16);
    uint32_t dpd_bit  = (f->dpd_ok && f->dpd_en) ? (1U << 18) : 0U;
    uint32_t port_bit = (uint32_t)(g_tx_port_live == 2 && f->chan_sel_ok) << 12;
    uint32_t ctrl;
    if (t2_mode && tx_fpga_has_t2(f)) {
        // DVB-T2 2K mode: CTRL[18]=dpd, CTRL[17:16]=nb_div, CTRL[14]=1, CTRL[15]=hw_fec_en, CTRL[9:8]=RC win, CTRL[4]=interp3, CTRL[12]=chan2, CTRL[0]=enable
        uint32_t win_sel = (f->cap_ver & 1U) ? ((gi_sel == 4) ? 1U : 2U) : 0U;
        uint32_t t2_hw_bit = (hw_fec_en && tx_fpga_has_t2_hw_fec(f)) ? (1U << 15) : 0U;
        ctrl = dpd_bit | nb_bits | t2_hw_bit | (1U << 14) | port_bit | (win_sel << 8) | ((uint32_t)(interp3 ? 1 : 0) << 4) | 1U;
    } else {
        // On v4+ bitstream (cap_ver bit 0 = RC windowing), enable 16-sample raised-cosine edge window (CTRL[9:8]=2)
        uint32_t win_sel  = (f->cap_ver & 1U) ? 2U : 0U;
        // On v5+ bitstream (cap_ver bit 3 = QAM16/64), set CTRL[11:10] = mod_sel (0=QPSK, 1=16QAM, 2=64QAM)
        uint32_t mod_bits = tx_fpga_has_v5(f) ? ((uint32_t)(mod_code & 3) << 10) : 0U;
        uint32_t fec_bit  = (uint32_t)(hw_fec_en && tx_fpga_has_hw_fec(f)) << 13;
        ctrl = dpd_bit | nb_bits | fec_bit | port_bit | mod_bits |
               (win_sel << 8) |
               ((uint32_t)(fec_code & 7) << 5) |
               ((uint32_t)(interp3 ? 1 : 0) << 4) |
               ((uint32_t)(gi_sel & 3) << 1) | 1U;
    }
    // Cleanly reset both dvbt_tx_core AND xfft_dvbt_tx_2k before starting!
    f->regs[TX_REG_CTRL] = ctrl | 8U;
    struct timespec ts = {0, 2000000L}; // 2 ms
    nanosleep(&ts, NULL);
    f->regs[TX_REG_CTRL] = ctrl;
}

// Compute 32,400-cell (99.1% fill) on-chip TI BRAM frame parameters for Dedicated HW-FEC DVB-T2 TX
static void dvbt2_hwfec_frame_params(uint8_t mod, uint8_t gi_code, uint8_t pp_in,
                                     uint16_t* out_ldata, uint16_t* out_nfec) {
    uint8_t pp = (pp_in >= 1 && pp_in <= 7) ? pp_in : dvbt2_auto_pp(gi_code);
    const dvbt2_pp_info_t* ppi = &DVBT2_2K_PP[pp];
    static const uint16_t k_nfec[4] = { 4, 8, 12, 16 }; // 4*8100 = 8*4050 = 12*2700 = 16*2025 = 32400 <= 32768!
    uint16_t nf = k_nfec[mod & 3];
    uint32_t need_cells = 32400U;
    uint32_t p2_cells = 8U * 794U;
    uint32_t rem = (need_cells > p2_cells) ? (need_cells - p2_cells) : 0U;
    uint32_t ld = 0;
    if (ppi->has_fc) {
        if (rem <= (uint32_t)ppi->c_fc) ld = 1;
        else ld = 1U + ((rem - (uint32_t)ppi->c_fc + (uint32_t)ppi->c_data - 1U) / (uint32_t)ppi->c_data);
    } else {
        ld = (rem + (uint32_t)ppi->c_data - 1U) / (uint32_t)ppi->c_data;
    }
    if (ld < 8U) ld = 8U;
    if (ld > 240U) ld = 240U;
    if (out_ldata) *out_ldata = (uint16_t)ld;
    if (out_nfec)  *out_nfec  = nf;
}

static void tx_fpga_load_t2_hwfec_cfg(TxFpga* f, const dvbt2_tx_t* t2) {
    if (!f || !f->regs || !t2 || !tx_fpga_has_t2_hw_fec(f)) return;
    // Write T2_TX_CFG (0x28): [2:0]=rate (1..6), [4:3]=mod, [7:5]=gi_code, [10:8]=pp, [18:11]=l_data, [26:19]=n_fec
    uint32_t cfg_w = ((uint32_t)(t2->fp.rate_idx & 7U)) |
                     ((uint32_t)(t2->fp.mod      & 3U) << 3) |
                     ((uint32_t)(t2->fp.gi_code  & 7U) << 5) |
                     ((uint32_t)(t2->fp.pp       & 7U) << 8) |
                     ((uint32_t)(t2->fp.l_data   & 0xFFU) << 11) |
                     ((uint32_t)(t2->fp.n_fec    & 0xFFU) << 19);
    f->regs[TX_REG_T2_CFG] = cfg_w;
    // Load 5,184 compact 2-bit L1-pre/post symbols (2 frame indices x 8 P2 syms x 324 cells)
    f->regs[TX_REG_T2_L1_ADDR] = 0U;
    for (int fi = 0; fi < 2; ++fi) {
        for (int sym = 0; sym < 8; ++sym) {
            for (int c = 0; c < 324; ++c) {
                uint32_t w = t2->l1_p2_iq[fi][sym * 324 + c];
                int16_t re = (int16_t)(w & 0xFFFFU);
                int16_t im = (int16_t)((w >> 16) & 0xFFFFU);
                uint32_t code = (c < 230)
                    ? ((re < 0) ? 1U : 0U)
                    : (((re < 0) ? 2U : 0U) | ((im < 0) ? 1U : 0U));
                f->regs[TX_REG_T2_L1_DATA] = code;
            }
        }
    }
}

static void tx_fpga_enable(TxFpga* f, int gi_sel, int interp3, int nb_div, int fec_code, int mod_code, uint16_t gain_q12, int hw_fec_en) {
    tx_fpga_enable_ex(f, gi_sel, interp3, nb_div, fec_code, mod_code, gain_q12, hw_fec_en, 0);
}

#define DVBT_RX_BASE      0x43C30000U
#define DVBT_RX_MAGIC     0x44564254U // "DVBT"

static int is_pluto_board(void) {
    char buf[128] = {0};
    int fd = open("/proc/device-tree/model", O_RDONLY);
    if (fd < 0) return 0;
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return 0;
    for (ssize_t i = 0; i < n; ++i) if (buf[i] == '\0') buf[i] = ' ';
    // PlutoSky R2 ("PlutoSky Rev.2", xc7z020) HAS the DVB-T RX core at 0x43C30000;
    // only Pluto/Pluto+ (xc7z010) is TX-only!
    return (strstr(buf, "Pluto") != NULL && strstr(buf, "PlutoSky") == NULL) ? 1 : 0;
}

static int fpga_read_ctrl_phys(uint32_t phys_base, uint32_t expected_magic, uint32_t* out_val) {
    int fd = open("/dev/mem", O_RDONLY | O_SYNC | O_CLOEXEC);
    if (fd < 0) return -1;
    void* map = mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, fd, phys_base);
    close(fd);
    if (map == MAP_FAILED) return -1;
    volatile uint32_t* regs = (volatile uint32_t*)map;
    uint32_t magic = regs[1];
    int rc = -1;
    if (magic == expected_magic) {
        if (out_val) *out_val = regs[0];
        rc = 0;
    }
    munmap(map, 0x1000);
    return rc;
}

static int fpga_write_bypass_phys(uint32_t phys_base, uint32_t expected_magic) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) return -1;
    void* map = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, phys_base);
    close(fd);
    if (map == MAP_FAILED) return -1;
    volatile uint32_t* regs = (volatile uint32_t*)map;
    uint32_t magic = regs[1];
    int rc = -1;
    if (magic == expected_magic) {
        regs[0] = 0U; // CTRL[0]=0 -> raw I/Q bypass
        rc = 0;
    }
    munmap(map, 0x1000);
    return rc;
}

static void tx_fpga_disable(TxFpga* f) {
    if (f && f->regs) f->regs[TX_REG_CTRL] = 0U;
}

static void tx_fpga_close(TxFpga* f) {
    if (f->regs) {
        f->regs[TX_REG_CTRL] = 0U;
        munmap((void*)f->regs, 0x1000);
        f->regs = NULL;
    }
    if (f->fd >= 0) { close(f->fd); f->fd = -1; }
}

// ============================================================================
// RF Safety: Mute & Ordered Power-Up (NEVER touches sampling_frequency!)
// ============================================================================
static void rf_tx_mute(void) {
    // Mute BOTH TX ports: on a 2R2T AD9363 the unused port is otherwise left at
    // whatever attenuation it had (stock boot: TX2 at -10 dB).
    (void)sysfs_write_str("out_voltage0_hardwaregain", "-89.00");
    (void)sysfs_write_str("out_voltage1_hardwaregain", "-89.00");
    (void)sysfs_write_str("out_altvoltage1_TX_LO_powerdown", "1");
}

static void rf_tx_set_atten(double atten_db) {
    if (atten_db > 0.0) atten_db = -atten_db;
    if (atten_db < -89.0) atten_db = -89.0;
    char buf[32];
    snprintf(buf, sizeof(buf), "%.2f", atten_db);
    if (g_tx_port_live == 2) {
        (void)sysfs_write_str("out_voltage0_hardwaregain", "-89.00");
        (void)sysfs_write_str("out_voltage1_hardwaregain", buf);
    } else {
        (void)sysfs_write_str("out_voltage1_hardwaregain", "-89.00");
        (void)sysfs_write_str("out_voltage0_hardwaregain", buf);
    }
}

// ============================================================================
// ETSI EN 300 744 DVB-T Standard & Amateur Narrowband Parameters (0.25..8 MHz, FEC 1/2..7/8, GI 1/32..1/4)
// ============================================================================
static double normalize_bw_mhz(double bw) {
    static const double valid[] = { 0.25, 0.333, 0.5, 0.75, 1.0, 1.7, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0 };
    double best = 2.0, best_d = 1e9;
    for (size_t i = 0; i < sizeof(valid) / sizeof(valid[0]); ++i) {
        double d = fabs(bw - valid[i]);
        if (d < best_d) { best_d = d; best = valid[i]; }
    }
    return best;
}

static int dvbt_bw_uses_interp3(double bw_mhz) {
    // 0.25..2.0 MHz use FPGA 3x 57-tap -67.6 dB FIR (keeps 0.75..2.0 MHz >= 2.57 MSPS without AD9361 FIR,
    // enables 0.25..0.5 MHz via AD9361 4x hardware FIR, and locks 2.0 MHz to 6.857143 MSPS for full-duplex).
    return (bw_mhz <= 2.1) ? 1 : 0;
}

static int dvbt_bw_is_duplex(double bw_mhz) {
    return dvbt_bw_is_duplex_nb(bw_mhz, __atomic_load_n(&g_tx_nb_hb_ok, __ATOMIC_ACQUIRE));
}

static long dvbt_bw_target_fs_hz(double bw_mhz) {
    return dvbt_bw_target_fs_hz_nb(bw_mhz, dvbt_bw_uses_interp3(bw_mhz), __atomic_load_n(&g_tx_nb_hb_ok, __ATOMIC_ACQUIRE));
}

static int parse_fec_code(const char* s, int def_code) {
    if (!s || !s[0]) return def_code;
    if (strcmp(s, "1/2") == 0) return DVBT_FEC_12;
    if (strcmp(s, "2/3") == 0) return DVBT_FEC_23;
    if (strcmp(s, "3/4") == 0) return DVBT_FEC_34;
    if (strcmp(s, "5/6") == 0) return DVBT_FEC_56;
    if (strcmp(s, "7/8") == 0) return DVBT_FEC_78;
    return def_code;
}

static const char* fec_code_to_str(int fec_code) {
    switch (fec_code) {
        case DVBT_FEC_12: return "1/2";
        case DVBT_FEC_23: return "2/3";
        case DVBT_FEC_34: return "3/4";
        case DVBT_FEC_56: return "5/6";
        case DVBT_FEC_78: return "7/8";
        default:          return "2/3";
    }
}

static int parse_gi_sel(const char* s, int def_gi) {
    if (!s || !s[0]) return def_gi;
    if (strcmp(s, "1/32") == 0 || strcmp(s, "0") == 0) return 0;
    if (strcmp(s, "1/16") == 0 || strcmp(s, "1") == 0) return 1;
    if (strcmp(s, "1/8")  == 0 || strcmp(s, "2") == 0) return 2;
    if (strcmp(s, "1/4")  == 0 || strcmp(s, "3") == 0) return 3;
    return def_gi;
}

static const char* gi_sel_to_str(int gi_sel) {
    switch (gi_sel & 3) {
        case 0:  return "1/32";
        case 1:  return "1/16";
        case 2:  return "1/8";
        default: return "1/4";
    }
}

static int parse_mod_code(const char* s, int def_mod) {
    if (!s || !s[0]) return def_mod;
    if (strcasecmp(s, "QPSK") == 0 || strcmp(s, "0") == 0) return DVBT_MOD_QPSK;
    if (strcasecmp(s, "16QAM") == 0 || strcasecmp(s, "16-QAM") == 0 || strcmp(s, "1") == 0) return DVBT_MOD_16QAM;
    if (strcasecmp(s, "64QAM") == 0 || strcasecmp(s, "64-QAM") == 0 || strcmp(s, "2") == 0) return DVBT_MOD_64QAM;
    return def_mod;
}

static const char* mod_code_to_str(int mod_code) {
    switch (mod_code) {
        case DVBT_MOD_16QAM: return "16QAM";
        case DVBT_MOD_64QAM: return "64QAM";
        case 3:              return "256QAM";
        default:             return "QPSK";
    }
}

static int parse_t2_fec_code(const char* s, int def_cod) {
    if (!s || !s[0]) return def_cod;
    if (strcmp(s, "1/2") == 0) return 0;
    if (strcmp(s, "3/5") == 0) return 1;
    if (strcmp(s, "2/3") == 0) return 2;
    if (strcmp(s, "3/4") == 0) return 3;
    if (strcmp(s, "4/5") == 0) return 4;
    if (strcmp(s, "5/6") == 0) return 5;
    if (strcmp(s, "7/8") == 0) return 5; /* map DVB-T 7/8 -> highest T2 rate 5/6 */
    return def_cod;
}

static const char* t2_fec_code_to_str(int cod) {
    static const char* tbl[6] = { "1/2", "3/5", "2/3", "3/4", "4/5", "5/6" };
    return (cod >= 0 && cod <= 5) ? tbl[cod] : "2/3";
}

static int parse_t2_gi_sel(const char* s, int def_gi) {
    if (!s || !s[0]) return def_gi;
    if (strcmp(s, "1/32")   == 0 || strcmp(s, "0") == 0) return 0;
    if (strcmp(s, "1/16")   == 0 || strcmp(s, "1") == 0) return 1;
    if (strcmp(s, "1/8")    == 0 || strcmp(s, "2") == 0) return 2;
    if (strcmp(s, "1/4")    == 0 || strcmp(s, "3") == 0) return 3;
    if (strcmp(s, "1/128")  == 0 || strcmp(s, "4") == 0) return 4;
    if (strcmp(s, "19/256") == 0 || strcmp(s, "5") == 0) return 5;
    if (strcmp(s, "19/128") == 0 || strcmp(s, "6") == 0) return 6;
    return def_gi;
}

static const char* t2_gi_sel_to_str(int gi) {
    static const char* tbl[7] = { "1/32", "1/16", "1/8", "1/4", "1/128", "19/256", "19/128" };
    return (gi >= 0 && gi <= 6) ? tbl[gi] : "1/32";
}

static int parse_t2_mod_code(const char* s, int def_mod) {
    if (!s || !s[0]) return def_mod;
    if (strcasecmp(s, "QPSK") == 0 || strcmp(s, "0") == 0) return 0;
    if (strcasecmp(s, "16QAM") == 0 || strcasecmp(s, "16-QAM") == 0 || strcmp(s, "1") == 0) return 1;
    if (strcasecmp(s, "64QAM") == 0 || strcasecmp(s, "64-QAM") == 0 || strcmp(s, "2") == 0) return 2;
    if (strcasecmp(s, "256QAM") == 0 || strcasecmp(s, "256-QAM") == 0 || strcmp(s, "3") == 0) return 3;
    return def_mod;
}

static int dvbt2_muxrate_bps(double bw_mhz, int t2_cod, int t2_gi, int t2_mod, int t2_pp) {
    dvbt2_tx_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bw_hz   = bw_mhz * 1e6;
    cfg.mod     = (uint8_t)(t2_mod & 3);
    cfg.cod     = (uint8_t)((t2_cod >= 0 && t2_cod <= 5) ? t2_cod : 2);
    cfg.gi_code = (uint8_t)((t2_gi >= 0 && t2_gi <= 6) ? t2_gi : 0);
    cfg.pp      = (uint8_t)((t2_pp >= 1 && t2_pp <= 7) ? t2_pp : 0);
    // Use standard 32,400-cell (n_fec = 4/8/12/16) ETSI EN 302 755 2K frames on all cores so
    // Hybrid v1/v2 SW-TX is 100% interoperable with Hybrid v2 & Dedicated HW-FEC T2 RX!
    dvbt2_hwfec_frame_params(cfg.mod, cfg.gi_code, cfg.pp, &cfg.force_ldata, &cfg.force_nfec);
    dvbt2_frame_params_t fp;
    dvbt2_tx_calc_frame(&cfg, &fp);
    return (int)(fp.ts_bitrate_bps + 0.5);
}

static int dvbt_muxrate_bps(double bw_mhz, int fec_code, int gi_sel, int mod_code) {
    // Exact ETSI EN 300 744 2K (QPSK/16-QAM/64-QAM) net MPEG-TS bitrate:
    //   fs_sym = bw_mhz * (8/7) MHz,  sym_len = 2048 + gi_len
    //   R_ts   = (fs_sym / sym_len) * (1512 * bits_per_carrier) * (fec_num / fec_den) * (188 / 204)
    static const int fnum[5] = { 1, 2, 3, 5, 7 };
    static const int fden[5] = { 2, 3, 4, 6, 8 };
    static const int glen[4] = { 64, 128, 256, 512 };
    int fc = (fec_code >= 0 && fec_code <= 4) ? fec_code : DVBT_FEC_23;
    int gi = gi_sel & 3;
    double fs_sym = bw_mhz * (8000000.0 / 7.0);
    double sym_rate = fs_sym / (2048.0 + (double)glen[gi]);
    double bits_per_sym = 1512.0 * (double)dvbt_tx_fec_bits_per_carrier(mod_code);
    double r = sym_rate * bits_per_sym * ((double)fnum[fc] / (double)fden[fc]) * (188.0 / 204.0);
    return (int)(r + 0.5);
}

static volatile int g_tx_clock_custom = 0;

// Bulletproof AD9361 clock + FIR restore (works from ANY starting sample rate
// 521 kSPS..61.44 MSPS and ANY 1x/2x/4x RX or TX FIR left by 3rd-party SDR apps).
// Disabling a 2x/4x AD9361 FIR while Fs < 2.083334 MSPS fails with -EINVAL, and
// writing 6.857143 MSPS while a 128-tap 4x FIR is active can fail or leave RX/TX
// clocks mismatched (stretching 2 MHz TX -> 4-6 MHz). Stepping through 3.072 MSPS
// is valid for all FIR modes (1x/2x/4x) and > 2.083334 MSPS so FIR disable always succeeds.
static int rf_ensure_ad9361_clock(long target_fs_hz, int force_reset) {
    long long in_fs = 0, out_fs = 0, in_fir = 0, out_fir = 0, dac_fs = 0, adc_fs = 0;
    int got_in   = (sysfs_read_ll("in_voltage_sampling_frequency", &in_fs) == 0);
    int got_out  = (sysfs_read_ll("out_voltage_sampling_frequency", &out_fs) == 0);
    int got_ifir = (sysfs_read_ll("in_voltage_filter_fir_en", &in_fir) == 0);
    int got_ofir = (sysfs_read_ll("out_voltage_filter_fir_en", &out_fir) == 0);
    int got_dac  = (iio_dev_read_ll("cf-ad9361-dds-core-lpc", "out_voltage_sampling_frequency", &dac_fs) == 0);
    int got_adc  = (iio_dev_read_ll("cf-ad9361-lpc",          "in_voltage_sampling_frequency",  &adc_fs) == 0);
    if (!got_in && !got_out) return -1; // No AD9361 sysfs (host workstation)

    int want_fir4 = ad9361_needs_fir4(target_fs_hz);
    if (want_fir4 && target_fs_hz < AD9361_FIR4_MIN_FS_HZ) target_fs_hz = AD9361_FIR4_MIN_FS_HZ;

    int fir_active  = (got_ifir && in_fir != 0) || (got_ofir && out_fir != 0);
    int fir_both_on = (got_ifir && in_fir != 0) && (got_ofir && out_fir != 0);
    int fs_mismatch = (got_in  && llabs(in_fs  - (long long)target_fs_hz) > 50LL) ||
                      (got_out && llabs(out_fs - (long long)target_fs_hz) > 50LL) ||
                      (got_dac && llabs(dac_fs - (long long)target_fs_hz) > 50LL) ||
                      (got_adc && llabs(adc_fs - (long long)target_fs_hz) > 50LL);
    if (!force_reset && !fs_mismatch && (want_fir4 ? fir_both_on : !fir_active)) {
        return 0; // Already locked to target_fs_hz with matching FIR state (zero SPI disturbance)
    }

    (void)sysfs_write_str("ensm_mode", "fdd");
    (void)sysfs_write_str("trx_rate_governor", "nominal");

    char buf[32];
    snprintf(buf, sizeof(buf), "%ld", target_fs_hz);
    int rc_in = -1, rc_out = -1;

    if (want_fir4) {
        // Sub-2.083 MSPS narrowband mode: load 64-tap symmetric Blackman DEC 4 / INT 4 FIR
        if (fir_both_on && !force_reset) {
            rc_in  = sysfs_write_str("in_voltage_sampling_frequency", buf);
            rc_out = sysfs_write_str("out_voltage_sampling_frequency", buf);
        }
        if (rc_in != 0 || rc_out != 0) {
            // Step through 3.072 MSPS to cleanly unload any incompatible FIR before loading 4x FIR
            (void)sysfs_write_str("in_voltage_sampling_frequency", "3072000");
            (void)sysfs_write_str("out_voltage_sampling_frequency", "3072000");
            (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
            (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
            (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
            char fir_cfg[2048];
            if (ad9361_build_fir4_config(fir_cfg, sizeof(fir_cfg)) > 0) {
                (void)sysfs_write_str("filter_fir_config", fir_cfg);
                (void)sysfs_write_str("in_out_voltage_filter_fir_en", "1");
            }
            rc_in  = sysfs_write_str("in_voltage_sampling_frequency", buf);
            rc_out = sysfs_write_str("out_voltage_sampling_frequency", buf);
        }
    } else {
        if (fir_active || force_reset || (got_in && in_fs < 2500000LL) || (got_out && out_fs < 2500000LL)) {
            // Step through 3.072 MSPS first so AD9361 allows disabling any 2x/4x FIR cleanly
            (void)sysfs_write_str("in_voltage_sampling_frequency", "3072000");
            (void)sysfs_write_str("out_voltage_sampling_frequency", "3072000");
            (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
            (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
            (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
        }
        rc_in  = sysfs_write_str("in_voltage_sampling_frequency", buf);
        rc_out = sysfs_write_str("out_voltage_sampling_frequency", buf);
        (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
        (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
        (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
    }

    // Force Tezuka FPGA 8x TX interpolator / RX decimator back to 1x bypass
    iio_dev_set_rate("cf-ad9361-dds-core-lpc", "out_voltage_sampling_frequency", target_fs_hz);
    iio_dev_set_rate("cf-ad9361-lpc",          "in_voltage_sampling_frequency",  target_fs_hz);

    in_fs = out_fs = in_fir = out_fir = -1;
    (void)sysfs_read_ll("in_voltage_sampling_frequency", &in_fs);
    (void)sysfs_read_ll("out_voltage_sampling_frequency", &out_fs);
    (void)sysfs_read_ll("in_voltage_filter_fir_en", &in_fir);
    (void)sysfs_read_ll("out_voltage_filter_fir_en", &out_fir);
    char rx_pr[128] = "", tx_pr[128] = "";
    (void)sysfs_read_str("rx_path_rates", rx_pr, sizeof(rx_pr));
    (void)sysfs_read_str("tx_path_rates", tx_pr, sizeof(tx_pr));
    fprintf(stderr, "[tx_rf] AD9361 clock restore -> target=%ld Hz (in_fs=%lld out_fs=%lld in_fir=%lld out_fir=%lld want_fir4=%d rc=%d/%d)\n",
            target_fs_hz, in_fs, out_fs, in_fir, out_fir, want_fir4, rc_in, rc_out);
    if (rx_pr[0] || tx_pr[0]) {
        fprintf(stderr, "[tx_rf]   rx_path_rates: %s | tx_path_rates: %s\n", rx_pr, tx_pr);
    }
    int fir_ok = want_fir4 ? (in_fir != 0 && out_fir != 0) : (in_fir == 0 && out_fir == 0);
    return (llabs(in_fs - (long long)target_fs_hz) <= 50LL &&
            llabs(out_fs - (long long)target_fs_hz) <= 50LL && fir_ok) ? 0 : -1;
}

static void rf_tx_restore_duplex_clock(void) {
    if (g_tx_clock_custom) {
        (void)rf_ensure_ad9361_clock(6857143L, 0);
        g_tx_clock_custom = 0;
        fprintf(stderr, "[tx_rf] Restored shared AD9363A clock -> 6.857143 MSPS (full-duplex)\n");
    }
}

static int rf_tx_prepare_muted(double freq_mhz, double bw_mhz) {
    // 1. Stay muted while tuning TX LO, TX RF bandwidth, and (for non-duplex BWs) sampling_frequency!
    rf_tx_mute();
    char buf[64];
    long target_fs = dvbt_bw_target_fs_hz(bw_mhz);
    if (target_fs != 6857143L) {
        (void)rf_ensure_ad9361_clock(target_fs, 0);
        g_tx_clock_custom = 1;
        fprintf(stderr, "[tx_rf] Simplex TX clock -> %.6f MSPS (BW %.3g MHz, 3xFIR=%d, 4xAD9361FIR=%d)\n",
                target_fs / 1e6, bw_mhz, dvbt_bw_uses_interp3(bw_mhz), ad9361_needs_fir4(target_fs));
    } else {
        // Duplex 2 MHz / 6 MHz: zero writes when already locked at 6.857143 MSPS + FIR off,
        // but automatically heals if an external SDR app left a different clock or FIR active!
        (void)rf_ensure_ad9361_clock(6857143L, 0);
        g_tx_clock_custom = 0;
    }
    long bw_hz = ad9361_rf_bw_for_channel_hz(bw_mhz);
    long long freq_hz = (long long)(freq_mhz * 1e6 + 0.5);
    snprintf(buf, sizeof(buf), "%ld", bw_hz);
    (void)sysfs_write_str("out_voltage_rf_bandwidth", buf);
    // While TX is still muted at -89 dB, widen RX analog filter if narrower than TX channel (e.g. 7/8 MHz!)
    // so local same-LO RX monitoring never gets outer carriers clipped by a 6.5 MHz RX analog filter.
    long long cur_in_bw = 0;
    if (bw_hz > 6500000L && sysfs_read_ll("in_voltage_rf_bandwidth", &cur_in_bw) == 0 && cur_in_bw < bw_hz) {
        (void)sysfs_write_str("in_voltage_rf_bandwidth", buf);
    }
    snprintf(buf, sizeof(buf), "%lld", freq_hz);
    if (sysfs_write_str("out_altvoltage1_TX_LO_frequency", buf) != 0) return -1;
    // 2. Power up TX LO while still at -89 dB and let PLL settle 80 ms (caller unmutes only after FPGA modulation active)
    if (sysfs_write_str("out_altvoltage1_TX_LO_powerdown", "0") != 0) return -1;
    struct timespec ts = {0, 80000000L}; // 80 ms
    nanosleep(&ts, NULL);
    return 0;
}

static int rf_tx_prepare_ntsc_muted(double freq_mhz, int is_fm) {
    rf_tx_mute();
    char buf[64];
    long target_fs = is_fm ? (long)NTSC_FM_FS_HZ : (long)NTSC_AM_FS_HZ;
    (void)rf_ensure_ad9361_clock(target_fs, 0);
    g_tx_clock_custom = 1;
    fprintf(stderr, "[tx_rf] NTSC %s TX clock -> %.3f MSPS (LO %.3f MHz)\n",
            is_fm ? "FM-ATV" : "AM-VSB", target_fs / 1e6, freq_mhz);
    snprintf(buf, sizeof(buf), "%ld", is_fm ? 14000000L : 6400000L);
    (void)sysfs_write_str("out_voltage_rf_bandwidth", buf);
    long long lo_hz = is_fm ? (long long)(freq_mhz * 1e6 + 0.5)
                            : (long long)(freq_mhz * 1e6 + NTSC_AM_CARRIER_OFF_HZ + 0.5);
    snprintf(buf, sizeof(buf), "%lld", lo_hz);
    if (sysfs_write_str("out_altvoltage1_TX_LO_frequency", buf) != 0) return -1;
    if (sysfs_write_str("out_altvoltage1_TX_LO_powerdown", "0") != 0) return -1;
    struct timespec ts = {0, 80000000L}; // 80 ms PLL settle
    nanosleep(&ts, NULL);
    return 0;
}

static inline const char* tx_standard_str(int s) {
    if (s == 1) return "dvbt2";
    if (s == 2) return "ntsc_am";
    if (s == 3) return "ntsc_fm";
    return "dvbt";
}

// ============================================================================
// Thread-Safe 188-Byte MPEG-TS Ring Buffer (for UDP/TCP Ingest + Auto-Key VOX)
// ============================================================================
#define TS_RING_PKTS 4096 // ~770 KB (~3.0 s @ 2 Mbps, ~195 ms @ 31.7 Mbps 8M 64-QAM 7/8)

typedef struct {
    pthread_mutex_t mtx;
    uint8_t pkts[TS_RING_PKTS][188];
    int64_t tns[TS_RING_PKTS];   // arrival time (CLOCK_MONOTONIC ns), used by mux mode
    int rd, wr, count;
    double last_rx_time;
    uint64_t total_in_pkts;
    uint64_t total_payload_pkts; // non-null (PID != 0x1FFF) packets ingested across UDP/TCP/WS
    uint64_t total_null_pkts;
    uint64_t total_drops;
    // Latency telemetry / fast unkey (all protected by mtx)
    int      src_from_tcp;     // 1 = most recent input came from TCP :9002 (eligible for fast EOF unkey)
    int      src_eof;          // 1 = live TCP source closed; unkey once the ring + FEC/DMA drain
    int      awaiting_first;   // 1 = idle; next push stamps first_rx_time (key-up timer start)
    double   first_rx_time;
    uint64_t catchup_drops;    // null packets shed at ingest to catch a live source up to real time
    int      tcp_queued_bytes; // bytes waiting in the :9002 socket receive queue (FIONREAD)
    int      peak_backlog_bytes; // high-water mark of (count*188 + tcp_queued_bytes) during current session
    int      tcp_client;       // 1 = a TCP :9002 client is connected
    int      tcp_live;         // 1 = that client is local (RTMP / browser remuxer): live catch-up on
    int      payload_pct;      // non-null share of the last second of ingest (0..100, -1 = n/a)
} TsInRing;

static void ts_ring_init(TsInRing* r) {
    memset(r, 0, sizeof(*r));
    pthread_mutex_init(&r->mtx, NULL);
    r->awaiting_first = 1;
    r->payload_pct = -1;
}

static void ts_ring_clear(TsInRing* r) {
    pthread_mutex_lock(&r->mtx);
    r->rd = r->wr = r->count = 0;
    r->awaiting_first = 1;
    pthread_mutex_unlock(&r->mtx);
}

static void ts_ring_reset_vox(TsInRing* r) {
    pthread_mutex_lock(&r->mtx);
    r->rd = r->wr = r->count = 0;
    r->last_rx_time = 0.0;
    r->src_from_tcp = 0;
    r->src_eof = 0;
    r->awaiting_first = 1;
    r->peak_backlog_bytes = 0;
    pthread_mutex_unlock(&r->mtx);
}

static int ts_ring_count(TsInRing* r) {
    pthread_mutex_lock(&r->mtx);
    int c = r->count;
    pthread_mutex_unlock(&r->mtx);
    return c;
}

static void ts_ring_push_batch_capped_src(TsInRing* r, const uint8_t* pkts, int n_pkts, int max_pkts, int count_drop, int from_tcp) {
    if (n_pkts <= 0) return;
    if (max_pkts < 16) max_pkts = 16;
    if (max_pkts > TS_RING_PKTS) max_pkts = TS_RING_PKTS;
    pthread_mutex_lock(&r->mtx);
    int64_t t_arr = mux_now_ns();
    for (int i = 0; i < n_pkts; ++i) {
        const uint8_t* p = pkts + (size_t)i * 188;
        while (r->count >= max_pkts) {
            r->rd = (r->rd + 1) % TS_RING_PKTS;
            r->count--;
            if (count_drop) r->total_drops++;
        }
        memcpy(r->pkts[r->wr], p, 188);
        r->tns[r->wr] = t_arr;
        r->wr = (r->wr + 1) % TS_RING_PKTS;
        r->count++;
        r->total_in_pkts++;
        uint16_t pid = (uint16_t)(((p[1] & 0x1F) << 8) | p[2]);
        if (pid != 0x1FFF) r->total_payload_pkts++;
    }
    int cur_backlog = r->count * 188 + r->tcp_queued_bytes;
    if (cur_backlog > r->peak_backlog_bytes) r->peak_backlog_bytes = cur_backlog;
    r->last_rx_time = now_sec();
    if (r->awaiting_first) { r->first_rx_time = r->last_rx_time; r->awaiting_first = 0; }
    r->src_from_tcp = from_tcp ? 1 : 0;
    r->src_eof = 0;
    pthread_mutex_unlock(&r->mtx);
}

static void ts_ring_push_batch_capped(TsInRing* r, const uint8_t* pkts, int n_pkts, int max_pkts, int count_drop) {
    ts_ring_push_batch_capped_src(r, pkts, n_pkts, max_pkts, count_drop, 0);
}

static inline void ts_ring_push_capped(TsInRing* r, const uint8_t pkt[188], int max_pkts, int count_drop) {
    ts_ring_push_batch_capped(r, pkt, 1, max_pkts, count_drop);
}

static void ts_ring_trim_newest(TsInRing* r, int keep_pkts) {
    if (keep_pkts < 0) keep_pkts = 0;
    pthread_mutex_lock(&r->mtx);
    while (r->count > keep_pkts) {
        r->rd = (r->rd + 1) % TS_RING_PKTS;
        r->count--;
    }
    pthread_mutex_unlock(&r->mtx);
}

static inline void ts_ring_push(TsInRing* r, const uint8_t pkt[188], int count_drop) {
    ts_ring_push_capped(r, pkt, TS_RING_PKTS, count_drop);
}

// pop with the packet's arrival time (mux mode)
static int ts_ring_pop_t(TsInRing* r, uint8_t out[188], int64_t* t_ns) {
    pthread_mutex_lock(&r->mtx);
    if (r->count == 0) {
        pthread_mutex_unlock(&r->mtx);
        return 0;
    }
    memcpy(out, r->pkts[r->rd], 188);
    *t_ns = r->tns[r->rd];
    r->rd = (r->rd + 1) % TS_RING_PKTS;
    r->count--;
    pthread_mutex_unlock(&r->mtx);
    return 1;
}

static int ts_ring_pop(TsInRing* r, uint8_t out[188]) {
    pthread_mutex_lock(&r->mtx);
    if (r->count == 0) {
        pthread_mutex_unlock(&r->mtx);
        return 0;
    }
    memcpy(out, r->pkts[r->rd], 188);
    r->rd = (r->rd + 1) % TS_RING_PKTS;
    r->count--;
    pthread_mutex_unlock(&r->mtx);
    return 1;
}

// ============================================================================
// Repeater-Compliant 32-Byte NUL-Padded SDT (PID 0x0011) & PAT Sniffer
// ============================================================================
static uint32_t mpeg2_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= ((uint32_t)data[i] << 24);
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x80000000U) crc = (crc << 1) ^ 0x04C11DB7U;
            else                   crc <<= 1;
        }
    }
    return crc;
}

static void build_nul_padded_sdt_packet(uint8_t out[188], const char* callsign,
                                        uint16_t sid, uint16_t tsid, uint16_t onid,
                                        uint8_t cc, uint8_t version) {
    memset(out, 0xFF, 188);
    uint8_t padded[32];
    memset(padded, 0, sizeof(padded));
    if (callsign) {
        for (size_t i = 0; i < 31 && callsign[i]; ++i) {
            unsigned char c = (unsigned char)callsign[i];
            padded[i] = (c >= 0x20 && c <= 0x7E) ? c : '_';
        }
    }
    // Service descriptor (tag 0x48): type=0x01, provider_len=32, provider[32], name_len=32, name[32]
    uint8_t desc[69];
    desc[0] = 0x48;
    desc[1] = 67;
    desc[2] = 0x01;
    desc[3] = 32;
    memcpy(&desc[4], padded, 32);
    desc[36] = 32;
    memcpy(&desc[37], padded, 32);

    // SDT section (table_id 0x42)
    uint8_t sec[128];
    size_t pos = 0;
    size_t sec_len = 8 + 5 + sizeof(desc) + 4; // header_after_len(8) + svc_entry(5+69) + crc(4) = 86
    sec[pos++] = 0x42;
    sec[pos++] = (uint8_t)(0xF0 | ((sec_len >> 8) & 0x0F));
    sec[pos++] = (uint8_t)(sec_len & 0xFF);
    sec[pos++] = (uint8_t)(tsid >> 8);
    sec[pos++] = (uint8_t)(tsid & 0xFF);
    sec[pos++] = (uint8_t)(0xC1 | ((version & 0x1F) << 1)); // version_number + current_next=1
    sec[pos++] = 0x00; // section_number
    sec[pos++] = 0x00; // last_section_number
    sec[pos++] = (uint8_t)(onid >> 8);
    sec[pos++] = (uint8_t)(onid & 0xFF);
    sec[pos++] = 0xFF; // reserved_future_use
    sec[pos++] = (uint8_t)(sid >> 8);
    sec[pos++] = (uint8_t)(sid & 0xFF);
    sec[pos++] = 0xFC; // reserved + EIT
    sec[pos++] = (uint8_t)(0x80 | ((sizeof(desc) >> 8) & 0x0F)); // running_status=4
    sec[pos++] = (uint8_t)(sizeof(desc) & 0xFF);
    memcpy(&sec[pos], desc, sizeof(desc));
    pos += sizeof(desc);
    uint32_t crc = mpeg2_crc32(sec, pos);
    sec[pos++] = (uint8_t)((crc >> 24) & 0xFF);
    sec[pos++] = (uint8_t)((crc >> 16) & 0xFF);
    sec[pos++] = (uint8_t)((crc >> 8) & 0xFF);
    sec[pos++] = (uint8_t)(crc & 0xFF);

    out[0] = 0x47;
    out[1] = 0x40; // PUSI=1, PID=0x0011
    out[2] = 0x11;
    out[3] = (uint8_t)(0x10 | (cc & 0x0F));
    out[4] = 0x00; // pointer_field
    memcpy(&out[5], sec, pos);
}

static void sniff_pat_ids(const uint8_t pkt[188], uint16_t* out_tsid, uint16_t* out_sid) {
    if (pkt[0] != 0x47 || !(pkt[1] & 0x40)) return;
    int afc = (pkt[3] >> 4) & 3;
    int off = 4;
    if (afc == 3) off += 1 + pkt[4];
    else if (afc != 1) return;
    if (off >= 187) return;
    off += 1 + pkt[off]; // pointer_field
    if (off + 12 >= 188) return;
    if (pkt[off] != 0x00) return; // table_id 0 = PAT
    int slen = ((pkt[off + 1] & 0x0F) << 8) | pkt[off + 2];
    int end = off + 3 + slen - 4;
    if (end > 188) end = 188;
    *out_tsid = (uint16_t)((pkt[off + 3] << 8) | pkt[off + 4]);
    for (int p = off + 8; p + 4 <= end; p += 4) {
        uint16_t prog = (uint16_t)((pkt[p] << 8) | pkt[p + 1]);
        if (prog != 0) { *out_sid = prog; return; }
    }
}

// ============================================================================
// Global TX State & Manager
// ============================================================================
typedef struct {
    pthread_mutex_t lock;
    TxFpga*  fpga;
    TsInRing ring;

    // Config
    int      standard;     // 0 = DVB-T, 1 = DVB-T2, 2 = NTSC AM-VSB, 3 = NTSC FM-ATV
    double   ntsc_audio_mhz; // FM sound subcarrier (4.5 MHz AM-VSB, 6.0 MHz FM-ATV)
    int      t2_pp;        // 0 = auto legal PP, 1..7 = PP1..PP7
    int      t2_cod;       // 0=1/2, 1=3/5, 2=2/3, 3=3/4, 4=4/5, 5=5/6
    int      t2_gi;        // 0=1/32, 1=1/16, 2=1/8, 3=1/4, 4=1/128, 5=19/256, 6=19/128
    int      t2_mod;       // 0=QPSK, 1=16QAM, 2=64QAM, 3=256QAM
    double   freq_mhz;
    double   bw_mhz;       // 1.0, 1.7, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0
    int      fec_code;     // 0=1/2, 1=2/3, 2=3/4, 3=5/6, 4=7/8
    int      gi_sel;       // 0=1/32, 1=1/16, 2=1/8, 3=1/4
    int      mod_code;     // 0=QPSK, 1=16QAM (FPGA v5), 2=64QAM (FPGA v5)
    double   atten_db;     // -89 .. 0 (persisted in /boot/dvbt/tx_rf.json)
    double   iq_gain_db;   // -12 .. +20 dB digital IQ drive (maps to Q12 TX_REG_GAIN)
    uint16_t tx_gain_q12;  // default 12128 (+9.42 dB)
    uint16_t cfr_thresh;   // 0 = bypassed, 1..32767 = radial CFR ceiling in DAC LSBs
    int      cfr_soft;     // 0 = hard radial limit (optimal before FIR), 1 = soft knee
    int      dpd_en;       // 0 = bypassed, 1 = hardware PA DPD LUT active
    char     dpd_preset[16]; // "off", "mild", "kh6htv", "strong", "custom"
    double   dpd_comp_db;  // Rapp AM-AM peak compression compensation (0..6.5 dB)
    double   dpd_p;        // Rapp knee smoothness (default 2.5)
    double   dpd_pm_deg;   // Peak AM-PM phase pre-compensation (-35..+35 deg)
    int      allow_remote_gain; // 0 = block Cloudflare non-admin gain changes (amp protection, default OFF)
    char     rtmp_key[48];      // Configurable OBS RTMP stream key (CSPRNG on first boot, persisted in tx_rf.json)
    int      rtmp_key_generated; // 1 if auto-generated on first boot / via generator
    char     source[32];   // "file", "udp", "tcp"
    char     ts_file[256]; // /boot/dvbt/test_pattern.ts
    char     callsign[32]; // Station SDT Service Name (admin-owned, persisted in /boot/dvbt/operator.json & tx_callsign.txt)
    char     active_tx_callsign[32]; // Per-session active TX SDT callsign (locked to user's verified callsign for non-admins)
    char     op_name[64];  // Operator display name
    char     op_locator[16]; // Maidenhead grid locator (e.g. CN87)
    int      op_configured;  // 0 until first-run setup completed or tx_callsign.txt exists
    int      udp_port;     // default 5000
    int      tcp_port;     // default 9002
    int      rtmp_port;    // default 1935
    int      rx_port;      // default 8088 (local reverse-proxy target for /rx/*)
    int      maia_port;    // default 80 (local reverse-proxy target for Maia SDR /waterfall/*)
    int      rtmp_ready;   // 1 if ffmpeg_remux is running
    pid_t    rtmp_pid;

    // Live state
    int      want_run;     // 1 = active (either transmitting or armed)
    int      restart_req;  // 1 = tear down and re-key with new bw/fec/source
    int      retune_req;   // 1 = seamless live TX LO frequency hop (no FPGA/DMA teardown!)
    int      auto_key;     // 1 = Auto-Key on incoming UDP/TCP stream
    int      on_air;       // 1 = RF physically keyed
    int      inhibit;      // 1 = maintenance lockout (RF forced off)
    int      sdr_disarmed; // 1 = DVB-T RX+TX disarmed & FPGA cores in raw IQ bypass for external SDR apps
    uint64_t syms_pushed;
    char     dma_mode[24];
    int      dma_block_syms;
    char     cam_claim_id[48];
    char     status_msg[160];

    // Latency telemetry
    int      unkey_idle_ms;    // unkey after this long with no input (default 2000; -U)
    int      catchup_ms;       // live catch-up: shed nulls only above this backlog (default 50; -C; 0 = off)
    double   keyup_ms;         // last key-up: first input packet -> RF unmuted
    double   last_unkey_ms;    // last unkey: last input packet -> RF muted
    char     unkey_reason[16]; // eof | idle | stop | inhibit | restart | dma_error | underrun | deadman | tot
    double   keyup_t0;
    double   prekey_until;     // now_sec() up to which an armed live source keys up before its first input (prekey_s, default 0)
    uint64_t prekey_in0;       // ring.total_in_pkts at that start request
    int      keyup_prekey;     // last key-up was a pre-key (no input yet in this session)
    int      prekey_keep_pkts; // pre-roll kept when the input starts after a pre-key
    double   prekey_trim_t;    // when to trim the input's start-up burst (0 = not yet, -1 = done)

    // RF Safety: Control-Link Deadman's Switch (browser/app disconnect) & Max TX Time-Out Timer (TOT)
    int      deadman_sec;      // drop TX if browser/control session heartbeat drops > N s (default 15; 5..180, 0=off on LAN only)
    int      max_tx_sec;       // hard max continuous TX time-out timer in seconds (default 180 = 3 min; 0=off, or 10..3600)
    int      ctrl_hb_required; // 1 when TX was started/armed from browser/app/remote control session
    int      ctrl_is_remote;   // 1 when TX was started via Cloudflare/remote proxy (deadman always enforced <=180s)
    double   last_ctrl_hb_ts;  // now_sec() of last operator/admin heartbeat, TX start, or WS frame
    int      safety_tripped;   // 1 = deadman tripped, 2 = TOT tripped (cleared on explicit TX start/stop)

    // Per-transmission summary (key-up to unkey), kept after unkey until the next key-up
    struct {
        int      valid, active;
        double   t0, t1, freq, atten, iqg;
        char     mod[8], fec[8], gi[8];
        uint64_t in0, null0, drop0, catch0;          // ring totals at key-up
        uint64_t in, nulls, drops, catchups;         // deltas at unkey
        uint32_t syms, underruns, clips, hdr_err, seq_err;
        double   pl_sum, backlog_max_ms;
        int      pl_n, pl_max, cur_mux;
    } sess;

    // WebSocket (/ws/tx) ingest telemetry
    uint64_t ws_sessions;
    uint64_t ws_bytes;
    uint64_t ws_frames;
    int      ws_active;
    int      ws_remux_active;
    int      ws_direct_pacer;
    uint32_t ws_pacer_gen;
    int      ws_remux_exits;
    int      ws_last_muxrate;

    // Auth rate-limiting & connection caps
    DvbtRateTable login_rl;
    DvbtRateTable reg_rl;
    DvbtRateTable pair_rl;
    int           rx_proxy_active;

    // Built-in SNTP time sync (persisted in /boot/dvbt/ntp.json, default pool.ntp.org)
    int           ntp_enabled;
    char          ntp_server[96];
    int           ntp_synced;
    long long     ntp_last_sync;
    char          ntp_status[128];
} TxDaemon;

// Per-transmission summary. sess_begin_locked runs with d->lock held, at key-up; sess_end runs before
// the FPGA core is disabled (its counters reset with it); sess_sample runs once a second in the ingest thread.
static void sess_begin_locked(TxDaemon* d, double freq, int mod_c, int fec_c, int gi) {
    memset(&d->sess, 0, sizeof(d->sess));
    d->sess.valid = 1; d->sess.active = 1; d->sess.t0 = now_sec();
    d->sess.freq = freq; d->sess.atten = d->atten_db; d->sess.iqg = d->iq_gain_db; d->sess.pl_max = -1;
    if (d->standard == 1) {
        d->sess.cur_mux = dvbt2_muxrate_bps(d->bw_mhz, fec_c, gi, mod_c, d->t2_pp);
        snprintf(d->sess.mod, sizeof(d->sess.mod), "%s", mod_code_to_str(mod_c));
        snprintf(d->sess.fec, sizeof(d->sess.fec), "%s", t2_fec_code_to_str(fec_c));
        snprintf(d->sess.gi, sizeof(d->sess.gi), "%s", t2_gi_sel_to_str(gi));
    } else {
        d->sess.cur_mux = dvbt_muxrate_bps(d->bw_mhz, fec_c, gi, mod_c);
        snprintf(d->sess.mod, sizeof(d->sess.mod), "%s", mod_code_to_str(mod_c));
        snprintf(d->sess.fec, sizeof(d->sess.fec), "%s", fec_code_to_str(fec_c));
        snprintf(d->sess.gi, sizeof(d->sess.gi), "%s", gi_sel_to_str(gi));
    }
    pthread_mutex_lock(&d->ring.mtx);
    d->sess.in0 = d->ring.total_in_pkts; d->sess.null0 = d->ring.total_null_pkts;
    d->sess.drop0 = d->ring.total_drops; d->sess.catch0 = d->ring.catchup_drops;
    d->ring.peak_backlog_bytes = d->ring.count * 188 + d->ring.tcp_queued_bytes;
    pthread_mutex_unlock(&d->ring.mtx);
}

static void sess_fill_counters(TxDaemon* d) {   // d->lock held
    int peak_bytes = 0;
    pthread_mutex_lock(&d->ring.mtx);
    d->sess.in = d->ring.total_in_pkts - d->sess.in0;
    d->sess.nulls = d->ring.total_null_pkts - d->sess.null0;
    d->sess.drops = d->ring.total_drops - d->sess.drop0;
    d->sess.catchups = d->ring.catchup_drops - d->sess.catch0;
    peak_bytes = d->ring.peak_backlog_bytes;
    pthread_mutex_unlock(&d->ring.mtx);
    if (d->sess.cur_mux > 0) {
        double pk_ms = (double)peak_bytes * 8000.0 / (double)d->sess.cur_mux;
        if (pk_ms > d->sess.backlog_max_ms) d->sess.backlog_max_ms = pk_ms;
    }
    if (!g_fpga_swapping && d->fpga && d->fpga->regs) {
        d->sess.syms = d->fpga->regs[TX_REG_SYM_COUNT];
        d->sess.underruns = d->fpga->regs[TX_REG_UNDERRUNS];
        if (d->fpga->cap_ver != 0U) {
            uint32_t ec = d->fpga->regs[TX_REG_ERR_COUNT];
            d->sess.clips = d->fpga->regs[TX_REG_CLIP_COUNT];
            d->sess.hdr_err = ec & 0xFFFFU; d->sess.seq_err = (ec >> 16) & 0xFFFFU;
        }
    }
}

static void sess_end(TxDaemon* d) {
    pthread_mutex_lock(&d->lock);
    if (d->sess.active) {
        sess_fill_counters(d);
        d->sess.t1 = now_sec();
        d->sess.active = 0;
    }
    pthread_mutex_unlock(&d->lock);
}

static void sess_sample(TxDaemon* d, int payload_pct, int cur_mux) {
    int peak_bytes = 0;
    pthread_mutex_lock(&d->ring.mtx);
    int cur_bytes = d->ring.count * 188 + d->ring.tcp_queued_bytes;
    if (cur_bytes > d->ring.peak_backlog_bytes) d->ring.peak_backlog_bytes = cur_bytes;
    peak_bytes = d->ring.peak_backlog_bytes;
    pthread_mutex_unlock(&d->ring.mtx);
    double backlog = cur_mux > 0 ? (double)peak_bytes * 8000.0 / (double)cur_mux : 0.0;
    pthread_mutex_lock(&d->lock);
    if (d->sess.active) {
        if (payload_pct >= 0) {
            d->sess.pl_sum += payload_pct; d->sess.pl_n++;
            if (payload_pct > d->sess.pl_max) d->sess.pl_max = payload_pct;
        }
        if (backlog > d->sess.backlog_max_ms) d->sess.backlog_max_ms = backlog;
    }
    pthread_mutex_unlock(&d->lock);
}

static void sess_json(TxDaemon* d, char* out, size_t sz) {   // d->lock held
    if (!d->sess.valid) { snprintf(out, sz, "{\"valid\":false}"); return; }
    if (d->sess.active) sess_fill_counters(d);
    double now = now_sec();
    double dur = (d->sess.active ? now : d->sess.t1) - d->sess.t0;
    snprintf(out, sz,
             "{\"valid\":true,\"active\":%s,\"duration_s\":%.1f,\"ended_ago_s\":%.0f,"
             "\"freq_mhz\":%.3f,\"modulation\":\"%s\",\"fec_rate\":\"%s\",\"gi_str\":\"%s\",\"atten_db\":%.1f,\"iq_gain_db\":%.1f,"
             "\"keyup_ms\":%.0f,\"unkey_reason\":\"%s\",\"unkey_ms\":%.0f,"
             "\"in_pkts\":%llu,\"null_pkts\":%llu,\"catchup_drops\":%llu,\"ring_drops\":%llu,"
             "\"payload_avg_pct\":%.0f,\"payload_max_pct\":%d,\"backlog_max_ms\":%.0f,"
             "\"symbols\":%u,\"underruns\":%u,\"clips\":%u,\"clips_per_s\":%.0f,\"hdr_errors\":%u,\"seq_errors\":%u}",
             d->sess.active ? "true" : "false", dur, d->sess.active ? -1.0 : now - d->sess.t1,
             d->sess.freq, d->sess.mod, d->sess.fec, d->sess.gi, d->sess.atten, d->sess.iqg,
             d->keyup_ms, d->sess.active ? "" : (d->unkey_reason[0] ? d->unkey_reason : "none"),
             d->sess.active ? -1.0 : d->last_unkey_ms,
             (unsigned long long)d->sess.in, (unsigned long long)d->sess.nulls,
             (unsigned long long)d->sess.catchups, (unsigned long long)d->sess.drops,
             d->sess.pl_n ? d->sess.pl_sum / d->sess.pl_n : -1.0, d->sess.pl_max, d->sess.backlog_max_ms,
             d->sess.syms, d->sess.underruns, d->sess.clips, dur > 0 ? d->sess.clips / dur : 0.0,
             d->sess.hdr_err, d->sess.seq_err);
}

static TxDaemon g_tx;

static int tx_active_muxrate_bps_locked(const TxDaemon* d) {
    if (d->standard == 1) {
        return dvbt2_muxrate_bps(d->bw_mhz, d->t2_cod, d->t2_gi, d->t2_mod, d->t2_pp);
    }
    return dvbt_muxrate_bps(d->bw_mhz, d->fec_code, d->gi_sel, d->mod_code);
}

// UDP (:5000) + TCP (:9002) MPEG-TS ingest thread (always listening when running)
static void* net_ingest_thread(void* arg) {
    TxDaemon* d = (TxDaemon*)arg;
    int ufd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    int tfd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    if (ufd >= 0) {
        setsockopt(ufd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        int rcvbuf = 2 * 1024 * 1024;
        setsockopt(ufd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
        struct sockaddr_in ua = {0};
        ua.sin_family = AF_INET;
        ua.sin_addr.s_addr = INADDR_ANY;
        ua.sin_port = htons((uint16_t)d->udp_port);
        if (bind(ufd, (struct sockaddr*)&ua, sizeof(ua)) < 0) {
            perror("[net_tx] udp bind"); close(ufd); ufd = -1;
        }
    }
    if (tfd >= 0) {
        setsockopt(tfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        struct sockaddr_in ta = {0};
        ta.sin_family = AF_INET;
        ta.sin_addr.s_addr = INADDR_ANY;
        ta.sin_port = htons((uint16_t)d->tcp_port);
        if (bind(tfd, (struct sockaddr*)&ta, sizeof(ta)) < 0 || listen(tfd, 2) < 0) {
            perror("[net_tx] tcp bind/listen"); close(tfd); tfd = -1;
        }
    }

    int tcp_cli = -1;
    int tcp_live = 0;     // client is the local RTMP/browser remuxer: shed nulls to stay live
    uint8_t tcp_acc[188];
    int tcp_acc_len = 0;
    uint8_t udp_buf[4096];
    double pl_t0 = now_sec();
    uint64_t pl_prev_payload = 0, pl_prev_in = 0, pl_prev_catch = 0;
    static uint8_t tcp_tmp[188 * 128];
    static uint8_t batch_pkts[128 * 188];

    while (!g_stop) {
        pthread_mutex_lock(&d->lock);
        int is_on_air = d->on_air;
        int cur_mux = tx_active_muxrate_bps_locked(d);
        pthread_mutex_unlock(&d->lock);
        // Ultra-low-latency live TS queue bounds scaled to active DVB-T muxrate:
        //   - TCP: lossless backpressure (~60 ms) locks CBR 1:1 to AD9363A crystal
        //   - UDP: shed incoming PID 0x1FFF null padding (~75 ms) with burst ceiling
        int pkts_per_s   = cur_mux / (188 * 8);
        int tcp_cap      = (pkts_per_s * 60) / 1000;
        if (tcp_cap < 16)   tcp_cap = 16;
        if (tcp_cap > 2048) tcp_cap = 2048;
        int udp_soft_cap = (tcp_cap * 5) / 4;
        int udp_hard_cap = (tcp_cap * 8 > 512) ? (tcp_cap * 8) : 512;
        if (udp_hard_cap > TS_RING_PKTS) udp_hard_cap = TS_RING_PKTS;
        // Live catch-up (local remuxer only): shed null packets only while more than catchup_ms is
        // queued, so the normal frame-by-frame bursts from OBS pass untouched and only a real
        // backlog (the start-up burst, a clock drift) is removed; allow 2x that before falling back
        // to backpressure. catchup_ms = 0 turns it off (plain backpressure, as for external TCP). External
        // TCP senders keep lossless backpressure, which paces an unpaced file sender.
        int catchup_ms = d->catchup_ms;
        int live_on = tcp_live && catchup_ms > 0;
        int catchup_pkts = (int)(((long long)pkts_per_s * catchup_ms) / 1000);
        if (catchup_pkts < 1) catchup_pkts = 1;
        if (catchup_pkts > TS_RING_PKTS / 2) catchup_pkts = TS_RING_PKTS / 2;
        int live_hard_cap = catchup_pkts * 2;
        if (live_hard_cap < 16) live_hard_cap = 16;
        if (live_hard_cap > TS_RING_PKTS) live_hard_cap = TS_RING_PKTS;

        int q = 0;
        if (tcp_cli >= 0) {
            if (ioctl(tcp_cli, FIONREAD, &q) != 0) q = 0;
        }
        pthread_mutex_lock(&d->ring.mtx);
        int rcnt = d->ring.count;
        d->ring.tcp_queued_bytes = q;
        int cur_backlog = rcnt * 188 + q;
        if (cur_backlog > d->ring.peak_backlog_bytes) d->ring.peak_backlog_bytes = cur_backlog;
        uint64_t cur_pl = d->ring.total_payload_pkts;
        uint64_t cur_in = d->ring.total_in_pkts;
        uint64_t cur_ca = d->ring.catchup_drops;
        pthread_mutex_unlock(&d->ring.mtx);

        int poll_tcp = (tcp_cli >= 0) && (!is_on_air || rcnt < (live_on ? live_hard_cap : tcp_cap));

        double pl_now = now_sec();
        if (pl_now - pl_t0 >= 1.0) {
            double dt = pl_now - pl_t0;
            uint64_t d_pl = cur_pl - pl_prev_payload;
            uint64_t d_net = (cur_in - pl_prev_in) + (cur_ca - pl_prev_catch);
            pl_prev_payload = cur_pl;
            pl_prev_in = cur_in;
            pl_prev_catch = cur_ca;
            double cap_pps = (double)cur_mux / (188.0 * 8.0);
            int pct = -1;
            if (d_net > 0 && cap_pps > 0.0) {
                pct = (int)(100.0 * (double)d_pl / (dt * cap_pps) + 0.5);
                if (pct < 0) pct = 0;
            }
            pthread_mutex_lock(&d->ring.mtx);
            d->ring.payload_pct = pct;
            pthread_mutex_unlock(&d->ring.mtx);
            if (is_on_air) sess_sample(d, pct, cur_mux);
            pl_t0 = pl_now;
        }

        struct pollfd pfds[3];
        int nfds = 0;
        int idx_u = -1, idx_t = -1, idx_c = -1;
        if (ufd >= 0) { idx_u = nfds; pfds[nfds].fd = ufd; pfds[nfds++].events = POLLIN; }
        if (tfd >= 0) { idx_t = nfds; pfds[nfds].fd = tfd; pfds[nfds++].events = POLLIN; }
        if (poll_tcp) { idx_c = nfds; pfds[nfds].fd = tcp_cli; pfds[nfds++].events = POLLIN; }

        // 1 ms cadence when TCP is backpressured keeps high-rate 16/64-QAM fed without stalls
        if (poll(pfds, (nfds_t)nfds, (tcp_cli >= 0 && !poll_tcp) ? 1 : 50) <= 0) continue;

        if (idx_u >= 0 && (pfds[idx_u].revents & POLLIN)) {
            int bn = 0;
            int cur_rcnt = ts_ring_count(&d->ring);
            for (int dg = 0; dg < 16; ++dg) {
                ssize_t n = recv(ufd, udp_buf, sizeof(udp_buf), (dg == 0) ? 0 : MSG_DONTWAIT);
                if (n <= 0) break;
                for (ssize_t off = 0; off + 188 <= n; ) {
                    if (udp_buf[off] == 0x47) {
                        uint16_t pid = (uint16_t)(((udp_buf[off + 1] & 0x1F) << 8) | udp_buf[off + 2]);
                        if (pid == 0x1FFF && (cur_rcnt + bn) >= udp_soft_cap) {
                            off += 188;
                            continue;
                        }
                        memcpy(batch_pkts + (size_t)bn * 188, &udp_buf[off], 188);
                        bn++;
                        if (bn >= 128) {
                            ts_ring_push_batch_capped(&d->ring, batch_pkts, bn, udp_hard_cap, is_on_air);
                            cur_rcnt = ts_ring_count(&d->ring);
                            bn = 0;
                        }
                        off += 188;
                    } else {
                        off++;
                    }
                }
            }
            if (bn > 0) {
                ts_ring_push_batch_capped(&d->ring, batch_pkts, bn, udp_hard_cap, is_on_air);
            }
        }
        if (idx_t >= 0 && (pfds[idx_t].revents & POLLIN)) {
            int c = accept(tfd, NULL, NULL);
            if (c >= 0) {
                (void)fcntl(c, F_SETFD, FD_CLOEXEC);
                if (tcp_cli >= 0) close(tcp_cli);
                int nd = 1;
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
                struct sockaddr_in pa;
                socklen_t pl = sizeof(pa);
                tcp_live = (getpeername(c, (struct sockaddr*)&pa, &pl) == 0 &&
                            pa.sin_family == AF_INET &&
                            ntohl(pa.sin_addr.s_addr) == INADDR_LOOPBACK);
                if (!tcp_live) {
                    // Backpressure mode: keep the kernel queue to ~60 ms of mux so it can't hide a backlog
                    int rb = (int)(((long long)cur_mux / 8) * 60 / 1000 / 2); // kernel doubles it
                    if (rb < 4096) rb = 4096;
                    setsockopt(c, SOL_SOCKET, SO_RCVBUF, &rb, sizeof(rb));
                }
                tcp_cli = c;
                tcp_acc_len = 0;
                pthread_mutex_lock(&d->ring.mtx);
                d->ring.tcp_client = 1;
                d->ring.tcp_live = tcp_live;
                pthread_mutex_unlock(&d->ring.mtx);
                fprintf(stderr, "[net_tx] TCP :%d client connected (%s)\n", d->tcp_port,
                        tcp_live ? "local remuxer, live catch-up" : "external, backpressure");
            }
        }
        if (idx_c >= 0 && (pfds[idx_c].revents & (POLLIN | POLLHUP | POLLERR))) {
            // Limit each TCP read to available headroom (at least 32 pkts) so ring stays low-latency
            int cur_cap = live_on ? live_hard_cap : tcp_cap;
            int want_pkts = is_on_air ? (cur_cap - rcnt) : 128;
            if (want_pkts < 32)  want_pkts = 32;
            if (want_pkts > 128) want_pkts = 128;
            ssize_t n = recv(tcp_cli, tcp_tmp, (size_t)want_pkts * 188, 0);
            if (n <= 0) {
                close(tcp_cli);
                tcp_cli = -1;
                tcp_acc_len = 0;
                tcp_live = 0;
                pthread_mutex_lock(&d->ring.mtx);
                if (d->ring.src_from_tcp)
                    d->ring.src_eof = 1;   // TCP source gone: unkey once ring + FEC/DMA drain
                d->ring.tcp_client = 0;
                d->ring.tcp_live = 0;
                d->ring.tcp_queued_bytes = 0;
                pthread_mutex_unlock(&d->ring.mtx);
            } else {
                int bn = 0;
                for (ssize_t i = 0; i < n; ) {
                    if (tcp_acc_len == 0) {
                        if (tcp_tmp[i] != 0x47) { i++; continue; }
                        if (i + 188 <= n) {
                            uint16_t pid = (uint16_t)(((tcp_tmp[i + 1] & 0x1F) << 8) | tcp_tmp[i + 2]);
                            if (live_on && is_on_air && pid == 0x1FFF && ts_ring_count(&d->ring) + bn >= catchup_pkts) {
                                pthread_mutex_lock(&d->ring.mtx);
                                d->ring.catchup_drops++;
                                d->ring.last_rx_time = now_sec();
                                d->ring.src_from_tcp = 1;
                                d->ring.src_eof = 0;
                                pthread_mutex_unlock(&d->ring.mtx);
                            } else {
                                memcpy(batch_pkts + (size_t)bn * 188, &tcp_tmp[i], 188);
                                bn++;
                            }
                            i += 188;
                            if (bn >= 128) {
                                ts_ring_push_batch_capped_src(&d->ring, batch_pkts, bn, TS_RING_PKTS, is_on_air, 1);
                                bn = 0;
                            }
                            continue;
                        }
                    }
                    tcp_acc[tcp_acc_len++] = tcp_tmp[i++];
                    if (tcp_acc_len == 188) {
                        uint16_t pid = (uint16_t)(((tcp_acc[1] & 0x1F) << 8) | tcp_acc[2]);
                        if (live_on && is_on_air && pid == 0x1FFF && ts_ring_count(&d->ring) + bn >= catchup_pkts) {
                            pthread_mutex_lock(&d->ring.mtx);
                            d->ring.catchup_drops++;
                            d->ring.last_rx_time = now_sec();
                            d->ring.src_from_tcp = 1;
                            d->ring.src_eof = 0;
                            pthread_mutex_unlock(&d->ring.mtx);
                        } else {
                            memcpy(batch_pkts + (size_t)bn * 188, tcp_acc, 188);
                            bn++;
                        }
                        tcp_acc_len = 0;
                        if (bn >= 128) {
                            ts_ring_push_batch_capped_src(&d->ring, batch_pkts, bn, TS_RING_PKTS, is_on_air, 1);
                            bn = 0;
                        }
                    }
                }
                if (bn > 0) {
                    ts_ring_push_batch_capped_src(&d->ring, batch_pkts, bn, TS_RING_PKTS, is_on_air, 1);
                }
            }
        }
    }
    if (tcp_cli >= 0) close(tcp_cli);
    if (ufd >= 0) close(ufd);
    if (tfd >= 0) close(tfd);
    return NULL;
}

// Helper: spawn `iio_writedev -b 16384 cf-ad9361-dds-core-lpc voltage0 voltage1` (zero-underrun DMA blocks)
static int spawn_iio_writer(pid_t* out_pid) {
    int pfd[2];
    if (pipe(pfd) != 0) return -1;
    pid_t pid = fork();
    if (pid < 0) { close(pfd[0]); close(pfd[1]); return -1; }
    if (pid == 0) {
        dup2(pfd[0], STDIN_FILENO);
        close(pfd[0]); close(pfd[1]);
        int dn = open("/dev/null", O_WRONLY);
        if (dn >= 0) { dup2(dn, STDOUT_FILENO); dup2(dn, STDERR_FILENO); close(dn); }
        if (g_tx_port_live == 2)
            execlp("iio_writedev", "iio_writedev", "-b", "16384",
                   "cf-ad9361-dds-core-lpc", "voltage2", "voltage3", (char*)NULL);
        else
            execlp("iio_writedev", "iio_writedev", "-b", "16384",
                   "cf-ad9361-dds-core-lpc", "voltage0", "voltage1", (char*)NULL);
        _exit(127);
    }
    close(pfd[0]);
#ifdef F_SETPIPE_SZ
    (void)fcntl(pfd[1], F_SETPIPE_SZ, 131072);
#endif
    *out_pid = pid;
    return pfd[1];
}

static void stop_iio_writer(int* wfd, pid_t* pid) {
    if (*pid > 0) kill(*pid, SIGTERM);
    if (*wfd >= 0) { close(*wfd); *wfd = -1; }
    if (*pid > 0) {
        int st = 0;
        for (int i = 0; i < 20; ++i) {
            if (waitpid(*pid, &st, WNOHANG) == *pid) { *pid = -1; return; }
            struct timespec ts = {0, 10000000L}; // 10 ms
            nanosleep(&ts, NULL);
        }
        kill(*pid, SIGKILL);
        waitpid(*pid, &st, 0);
        *pid = -1;
    }
}

static int tx_eff_deadman_sec_locked(const TxDaemon* d) {
    int dm = d->deadman_sec;
    if (d->ctrl_is_remote) {
        if (dm <= 0) dm = 15;
        if (dm > 180) dm = 180;
    }
    return dm;
}

static int tx_safety_check_locked(const TxDaemon* d, int* out_limit_sec) {
    double now = now_sec();
    int eff_dm = tx_eff_deadman_sec_locked(d);
    if (d->on_air && d->ctrl_hb_required && eff_dm > 0 && d->last_ctrl_hb_ts > 0.0) {
        if ((now - d->last_ctrl_hb_ts) > (double)eff_dm) {
            if (out_limit_sec) *out_limit_sec = eff_dm;
            return 1;
        }
    }
    if (d->on_air && d->sess.active && d->max_tx_sec > 0 && d->sess.t0 > 0.0) {
        if ((now - d->sess.t0) >= (double)d->max_tx_sec) {
            if (out_limit_sec) *out_limit_sec = d->max_tx_sec;
            return 2;
        }
    }
    return 0;
}

static int write_all_checked(int fd, const void* buf, size_t len, TxDaemon* d) {
    const uint8_t* p = (const uint8_t*)buf;
    while (len > 0 && !g_stop) {
        if (g_emer_inhibit || access("/tmp/dvbt_tx_inhibit", F_OK) == 0) {
            rf_tx_mute();
            pthread_mutex_lock(&d->lock);
            d->inhibit = 1;
            d->want_run = 0;
            pthread_mutex_unlock(&d->lock);
            return -2;
        }
        pthread_mutex_lock(&d->lock);
        int keep = d->want_run && !d->inhibit && !d->sdr_disarmed && !d->restart_req;
        int trip = keep ? tx_safety_check_locked(d, NULL) : 0;
        pthread_mutex_unlock(&d->lock);
        if (!keep) return -2;
        if (trip == 1) return -3;
        if (trip == 2) return -4;

        struct pollfd pfd = {.fd = fd, .events = POLLOUT};
        int pr = poll(&pfd, 1, 50);
        if (pr == 0) continue; // re-check stop/inhibit/deadman every 50 ms!
        if (pr < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;

        ssize_t n = write(fd, p, len);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN) continue;
            return -1;
        }
        p += n;
        len -= (size_t)n;
    }
    return (len == 0) ? 0 : -1;
}

static int tx_dma_push_checked(IioDma* dma, const void* buf, uint32_t len, TxDaemon* d) {
    while (!g_stop) {
        if (g_emer_inhibit || access("/tmp/dvbt_tx_inhibit", F_OK) == 0) {
            rf_tx_mute();
            pthread_mutex_lock(&d->lock);
            d->inhibit = 1;
            d->want_run = 0;
            pthread_mutex_unlock(&d->lock);
            return -2;
        }
        pthread_mutex_lock(&d->lock);
        int keep = d->want_run && !d->inhibit && !d->sdr_disarmed && !d->restart_req;
        int trip = keep ? tx_safety_check_locked(d, NULL) : 0;
        pthread_mutex_unlock(&d->lock);
        if (!keep) return -2;
        if (trip == 1) return -3;
        if (trip == 2) return -4;

        int rc = iio_dma_tx_push(dma, buf, len, 50);
        if (rc == 0) return 0;
        if (rc == 1) continue; // 50 ms poll timeout — re-check stop/inhibit/deadman
        return -1;
    }
    return -1;
}

static void stop_tx_output(int* use_direct_dma, IioDma* dma, int* wfd, pid_t* wpid) {
    if (*use_direct_dma) {
        iio_dma_close(dma);
        *use_direct_dma = 0;
    }
    stop_iio_writer(wfd, wpid);
}

// Dedicated SCHED_FIFO DVB-T2 TX DMA feeder ring: decouples 64 KB DMA pushes from
// 17-BBFrame LDPC/BCH/TI/FI frame bursts so axi_ad9361_dac_dma NEVER starves under full-duplex load!
#define T2_TX_RING_CHUNKS 32
#define T2_TX_CHUNK_WORDS 16384

typedef struct {
    TxDaemon*       d;
    IioDma*         dma;
    int             use_direct_dma;
    int             wfd;
    pthread_t       thr;
    int             started;
    pthread_mutex_t mtx;
    pthread_cond_t  cv_data;
    pthread_cond_t  cv_space;
    int             stop;
    int             err_rc;
    int             rd, wr, count;
    uint32_t*       chunks; // T2_TX_RING_CHUNKS * T2_TX_CHUNK_WORDS (~2.0 MB)
} T2TxPusher;

static int t2_dma_push_checked(IioDma* dma, const void* buf, uint32_t len, TxDaemon* d) {
    uint32_t last_syms = (d->fpga && d->fpga->regs) ? d->fpga->regs[TX_REG_SYM_COUNT] : 0U;
    double   stall_t0 = 0.0;
    while (!g_stop) {
        pthread_mutex_lock(&d->lock);
        int keep = d->want_run && !d->inhibit && !d->restart_req && !d->sdr_disarmed;
        int trip = keep ? tx_safety_check_locked(d, NULL) : 0;
        pthread_mutex_unlock(&d->lock);
        if (!keep) return -2;
        if (trip == 1) return -3;
        if (trip == 2) return -4;

        int rc = iio_dma_tx_push(dma, buf, len, 50);
        if (rc == 0) return 0;
        if (rc == 1) {
            if (d->fpga && d->fpga->regs) {
                uint32_t cur_syms = d->fpga->regs[TX_REG_SYM_COUNT];
                double tnow = now_sec();
                if (cur_syms != last_syms || stall_t0 == 0.0) {
                    last_syms = cur_syms;
                    stall_t0 = tnow;
                } else if (cur_syms > 0 && (tnow - stall_t0) >= 0.5) {
                    return -5; // FPGA TX pipeline stalled (e.g. after transient underrun)
                }
            }
            continue;
        }
        return -1;
    }
    return -1;
}

static void* t2_tx_pusher_fn(void* arg) {
    T2TxPusher* p = (T2TxPusher*)arg;
    (void)iio_dma_pin_cpu(1);
    iio_dma_set_realtime(55);
    const uint32_t cb = T2_TX_CHUNK_WORDS * (uint32_t)sizeof(uint32_t);
    int primed = 0;
    for (;;) {
        pthread_mutex_lock(&p->mtx);
        int need = primed ? 1 : 4; // Pre-buffer 4 chunks (256 KB ~38 ms) before first DMA push
        while (p->count < need && !p->stop && !g_stop) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 50000000L;
            if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
            pthread_cond_timedwait(&p->cv_data, &p->mtx, &ts);
            if (p->count < need && !p->stop && !g_stop) {
                pthread_mutex_lock(&p->d->lock);
                int bad = (!p->d->want_run || p->d->inhibit || p->d->restart_req || p->d->sdr_disarmed);
                pthread_mutex_unlock(&p->d->lock);
                if (bad) { p->err_rc = -2; p->stop = 1; pthread_cond_broadcast(&p->cv_space); break; }
            }
        }
        if (p->stop || g_stop) {
            pthread_mutex_unlock(&p->mtx);
            break;
        }
        primed = 1;
        int slot = p->rd;
        pthread_mutex_unlock(&p->mtx);

        const uint32_t* buf = p->chunks + (size_t)slot * T2_TX_CHUNK_WORDS;
        int wrc = p->use_direct_dma
            ? t2_dma_push_checked(p->dma, buf, cb, p->d)
            : write_all_checked(p->wfd, buf, cb, p->d);

        pthread_mutex_lock(&p->mtx);
        if (wrc == 0) {
            __atomic_fetch_add(&g_perf_tx_dma_bytes, (uint64_t)cb, __ATOMIC_RELAXED);
            p->rd = (p->rd + 1) % T2_TX_RING_CHUNKS;
            p->count--;
            pthread_cond_signal(&p->cv_space);
            pthread_mutex_unlock(&p->mtx);
        } else {
            p->err_rc = wrc;
            p->stop = 1;
            pthread_cond_broadcast(&p->cv_space);
            pthread_mutex_unlock(&p->mtx);
            break;
        }
    }
    return NULL;
}

static int t2_tx_pusher_start(T2TxPusher* p, TxDaemon* d, IioDma* dma, int use_direct_dma, int wfd) {
    memset(p, 0, sizeof(*p));
    p->chunks = (uint32_t*)malloc((size_t)T2_TX_RING_CHUNKS * T2_TX_CHUNK_WORDS * sizeof(uint32_t));
    if (!p->chunks) return -1;
    p->d = d;
    p->dma = dma;
    p->use_direct_dma = use_direct_dma;
    p->wfd = wfd;
    pthread_mutex_init(&p->mtx, NULL);
    pthread_cond_init(&p->cv_data, NULL);
    pthread_cond_init(&p->cv_space, NULL);
    if (pthread_create(&p->thr, NULL, t2_tx_pusher_fn, p) != 0) {
        pthread_cond_destroy(&p->cv_space);
        pthread_cond_destroy(&p->cv_data);
        pthread_mutex_destroy(&p->mtx);
        free(p->chunks);
        p->chunks = NULL;
        return -1;
    }
    p->started = 1;
    return 0;
}

static void t2_tx_pusher_stop(T2TxPusher* p) {
    if (!p) return;
    if (p->started) {
        pthread_mutex_lock(&p->mtx);
        p->stop = 1;
        pthread_cond_broadcast(&p->cv_data);
        pthread_cond_broadcast(&p->cv_space);
        pthread_mutex_unlock(&p->mtx);
        pthread_join(p->thr, NULL);
        p->started = 0;
        pthread_cond_destroy(&p->cv_space);
        pthread_cond_destroy(&p->cv_data);
        pthread_mutex_destroy(&p->mtx);
    }
    if (p->chunks) { free(p->chunks); p->chunks = NULL; }
}

static int t2_tx_pusher_enqueue(T2TxPusher* p, const uint32_t* chunk_words) {
    pthread_mutex_lock(&p->mtx);
    while (p->count >= T2_TX_RING_CHUNKS && !p->stop && !g_stop) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 50000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&p->cv_space, &p->mtx, &ts);
        if (p->count >= T2_TX_RING_CHUNKS && !p->stop && !g_stop) {
            pthread_mutex_lock(&p->d->lock);
            int bad = (!p->d->want_run || p->d->inhibit || p->d->restart_req || p->d->sdr_disarmed);
            pthread_mutex_unlock(&p->d->lock);
            if (bad) { p->err_rc = -2; p->stop = 1; pthread_cond_broadcast(&p->cv_data); break; }
        }
    }
    if (p->stop || g_stop) {
        int rc = p->err_rc ? p->err_rc : -2;
        pthread_mutex_unlock(&p->mtx);
        return rc;
    }
    memcpy(p->chunks + (size_t)p->wr * T2_TX_CHUNK_WORDS, chunk_words, T2_TX_CHUNK_WORDS * sizeof(uint32_t));
    p->wr = (p->wr + 1) % T2_TX_RING_CHUNKS;
    p->count++;
    pthread_cond_signal(&p->cv_data);
    pthread_mutex_unlock(&p->mtx);
    return 0;
}

// Main TX modulator worker thread (feeds 96-word symbols / 188B HW-FEC TS into FPGA via direct IIO MMAP DMA)
static void* tx_mod_thread(void* arg) {
    TxDaemon* d = (TxDaemon*)arg;
    // Pin modulator to CPU 1 (dedicated from RX DMA on CPU 0) at SCHED_FIFO 50 so DMA never underruns
    (void)iio_dma_pin_cpu(1);
    iio_dma_set_realtime(50);

    static DvbtTxFec fec;
    static dvbt2_tx_t* t2_tx = NULL;
    T2TxPusher t2_pusher;
    memset(&t2_pusher, 0, sizeof(t2_pusher));
    int      std_live = 0; // 0 = DVB-T, 1 = DVB-T2 (latched at key-up)
    uint32_t t2_chunk_words = T2_TX_CHUNK_WORDS; // 64 KB x 8 = 512 KB DMA ring fed by 32-chunk async pusher
    size_t   t2_chunk_fill = 0;
    uint32_t t2_last_syms = 0;
    double   t2_last_syms_ts = 0.0;
    uint8_t null_pkt[188];
    memset(null_pkt, 0xFF, sizeof(null_pkt));
    null_pkt[0] = 0x47; null_pkt[1] = 0x1F; null_pkt[2] = 0xFF; null_pkt[3] = 0x10;

    int wfd = -1;
    pid_t wpid = -1;
    IioDma tx_dma;
    memset(&tx_dma, 0, sizeof(tx_dma));
    tx_dma.fd = -1;
    int use_direct_dma = 0;
    int batch_target = 34;
    FILE* f_ts = NULL;

    // Up to 68 symbols/batch x 304 words/sym (64-QAM) = 82,688 B (static BSS avoids stack bloat)
    static uint32_t batch[68 * DVBT_TX_MAX_SYM_WORDS];
    int batch_syms = 0;
    int cur_sym_words = DVBT_TX_SYM_WORDS;
    uint32_t sym_tmp[2 * DVBT_TX_MAX_SYM_WORDS];
    uint16_t cur_tsid = 435, cur_sid = 435;
    uint8_t  sdt_cc = 0;
    uint8_t  sdt_ver = 0;
    char     last_sdt_call[32] = "";
    int      pkts_since_sdt = 400;
    int      rf_unmuted = 0;
    int      retune_mute_batches = 0;
    int      mux_on = 0;          // mux mode latched at key-up
    int64_t  mux_t0 = 0, mux_k = 0;  // CBR slot clock: slot k leaves at mux_t0 + k * 1504 / muxrate
    static WsTsPacer ws_pacer;
    uint32_t ws_pacer_last_gen = 0;
    FILE*    mux_file = NULL;     // test card in mux mode: paced by its own bit rate into source 0
    double   mux_file_bps = 0.0;
    int64_t  mux_file_t0 = 0;
    long     mux_file_pushed = 0;
    uint32_t und_win_base = 0;
    double   und_win_t0 = 0.0;
    int      emer_logged = 0;
    int16_t* ntsc_iq_buf = NULL;
    size_t   ntsc_iq_n = 0;
    size_t   ntsc_iq_pos = 0;
    int      ntsc_live = 0; // 0 = OFDM, 1 = NTSC AM-VSB, 2 = NTSC FM-ATV
    static int16_t ntsc_blk[16384 * 2]; // 65536 B DMA chunk

    while (!g_stop) {
        // Out-of-band emergency stop: SIGUSR1 or `touch /tmp/dvbt_tx_inhibit`
        if (g_emer_inhibit || access("/tmp/dvbt_tx_inhibit", F_OK) == 0) {
            pthread_mutex_lock(&d->lock);
            int is_disarmed = d->sdr_disarmed;
            int need_mute = (!is_disarmed && (g_emer_inhibit || !emer_logged)) || d->on_air || use_direct_dma || wfd >= 0;
            g_emer_inhibit = 0;
            d->inhibit = 1;
            d->want_run = 0;
            d->auto_key = 0;
            d->restart_req = 0;
            if (!is_disarmed) {
                snprintf(d->status_msg, sizeof(d->status_msg), "EMERGENCY TX INHIBIT (muted)");
            }
            pthread_mutex_unlock(&d->lock);
            if (need_mute) rf_tx_mute();
            if (!emer_logged) {
                dvbt_access_log("local", "system", "system", "EMERGENCY_INHIBIT", "Out-of-band SIGUSR1 or /tmp/dvbt_tx_inhibit");
                emer_logged = 1;
            }
        } else {
            emer_logged = 0;
        }

        pthread_mutex_lock(&d->lock);
        int disarmed = d->sdr_disarmed;
        int want = d->want_run && !d->inhibit && !disarmed;
        int safety_limit = 0;
        int safety_trip = want ? tx_safety_check_locked(d, &safety_limit) : 0;
        if (safety_trip != 0) {
            d->want_run = 0;
            d->auto_key = 0;
            d->ctrl_hb_required = 0;
            d->ctrl_is_remote = 0;
            d->safety_tripped = safety_trip;
            want = 0;
        }
        int restart = d->restart_req;
        if (restart) d->restart_req = 0;
        int do_retune = d->retune_req;
        if (do_retune) d->retune_req = 0;
        int vox  = d->auto_key;
        int is_file = (strcmp(d->source, "file") == 0);
        int is_ntsc_card = (d->standard >= 2 && strcmp(d->source, "ntsc_card") == 0);
        double freq = d->freq_mhz;
        double bw   = d->bw_mhz;
        int fec_c   = d->fec_code;
        int gi      = d->gi_sel;
        int mod_c   = d->mod_code;
        int std_req = d->standard;
        double ntsc_aud_req = d->ntsc_audio_mhz;
        int t2_cod  = d->t2_cod;
        int t2_gi   = d->t2_gi;
        int t2_mod  = d->t2_mod;
        int t2_pp   = d->t2_pp;
        uint16_t gn = d->tx_gain_q12;
        char fpath[256];
        strncpy(fpath, d->ts_file, sizeof(fpath) - 1);
        fpath[sizeof(fpath) - 1] = '\0';
        pthread_mutex_unlock(&d->lock);
        if (safety_trip != 0) {
            ts_ring_reset_vox(&d->ring);
            char dt[128];
            if (safety_trip == 1) {
                snprintf(dt, sizeof(dt), "Control/browser session lost (>%ds deadman timeout) — TX muted & disarmed", safety_limit);
                dvbt_access_log("local", "system", "system", "TX_DEADMAN_MUTE", dt);
            } else {
                snprintf(dt, sizeof(dt), "Max TX time-out timer reached (%ds) — TX muted & disarmed", safety_limit);
                dvbt_access_log("local", "system", "system", "TX_TOT_MUTE", dt);
            }
        }

        // Check incoming-stream auto-key trigger if armed on RTMP/UDP/TCP.
        // Unkey when the source has been silent for unkey_idle_ms, or once a TCP
        // source closes (RTMP publisher gone) and ring + FEC interleaver + queued DMA blocks drain.
        static int eof_drain_batches = 0;
        int out_open = (use_direct_dma && tx_dma.fd >= 0) || (wfd >= 0);
        int eof_draining_now = 0;
        int should_key = 0;
        const char* unkey_why = "stop";
        double last_rx = 0.0;
        if (!want) {
            unkey_why = (safety_trip == 1) ? "deadman" :
                        (safety_trip == 2) ? "tot" :
                        disarmed ? "disarm" : (d->inhibit ? "inhibit" : "stop");
            eof_drain_batches = 0;
        } else if (is_file || !vox || is_ntsc_card) {
            should_key = 1;
            eof_drain_batches = 0;
        } else {
            // in mux mode the ring is moved into the main source's mux queue every batch: the source is
            // drained only when that queue is empty too (read before the ring lock: no nested locking)
            int mux_main_q = 0;
            if (mux_on) {
                pthread_mutex_lock(&g_mux.src[0].lock);
                mux_main_q = g_mux.src[0].q_count;
                pthread_mutex_unlock(&g_mux.src[0].lock);
            }
            pthread_mutex_lock(&d->ring.mtx);
            double idle_s = (d->unkey_idle_ms > 0 ? d->unkey_idle_ms : 2000) / 1000.0;
            last_rx = d->ring.last_rx_time;
            double age = now_sec() - last_rx;
            int eof_empty = d->ring.src_eof && d->ring.count == 0 && mux_main_q == 0;
            int eof_drained = 0;
            if (eof_empty) {
                // Flush the 12-pkt Forney interleaver + 3 queued DMA blocks (~60 ms) before muting
                if (out_open && age < idle_s && eof_drain_batches < 4) {
                    eof_draining_now = 1;
                } else {
                    eof_drained = 1;
                    eof_drain_batches = 0;
                }
            } else {
                eof_drain_batches = 0;
            }
            int has_data = (d->ring.total_in_pkts > 0) && (age < idle_s) && !eof_drained;
            double prekey_until = want ? d->prekey_until : 0.0;
            uint64_t prekey_in0 = d->prekey_in0;
            int prekey = (d->ring.total_in_pkts == prekey_in0) && (now_sec() < prekey_until);
            if (d->keyup_prekey && d->prekey_trim_t >= 0.0 && d->ring.total_in_pkts != prekey_in0) {
                if (d->prekey_trim_t == 0.0) {
                    d->prekey_trim_t = now_sec() + 0.1;
                } else if (now_sec() >= d->prekey_trim_t) {
                    int keep = d->prekey_keep_pkts > 0 ? d->prekey_keep_pkts : 44;
                    while (d->ring.count > keep) {
                        d->ring.rd = (d->ring.rd + 1) % TS_RING_PKTS;
                        d->ring.count--;
                    }
                    d->prekey_trim_t = -1.0;
                }
            }
            pthread_mutex_unlock(&d->ring.mtx);
            should_key = has_data || prekey;
            // last_rx_time 0 with input seen before: /api/tx/stop cleared the ring (a stop, not an idle)
            unkey_why = eof_drained ? "eof" : (last_rx <= 0.0 ? "stop" : "idle");
        }
        if (restart && should_key) {
            unkey_why = "restart";
            eof_drain_batches = 0;
        }

        if (!should_key || (restart && out_open)) {
            if (out_open || d->on_air) {
                rf_tx_mute();
                double t_mute = now_sec();
                pthread_mutex_lock(&d->lock);
                snprintf(d->unkey_reason, sizeof(d->unkey_reason), "%s", unkey_why);
                d->last_unkey_ms = (last_rx > 0.0) ? (t_mute - last_rx) * 1000.0 : -1.0;
                pthread_mutex_unlock(&d->lock);
                fprintf(stderr, "[tx] unkey (%s) %.0f ms after last input\n", unkey_why,
                        last_rx > 0.0 ? (t_mute - last_rx) * 1000.0 : -1.0);
                pthread_mutex_lock(&d->ring.mtx);
                d->ring.awaiting_first = 1;   // next input starts the key-up timer
                pthread_mutex_unlock(&d->ring.mtx);
                sess_end(d);
                t2_tx_pusher_stop(&t2_pusher);
                tx_fpga_disable(d->fpga);
                stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
                out_open = 0;
                if (f_ts) { fclose(f_ts); f_ts = NULL; }
                if (ntsc_iq_buf) { free(ntsc_iq_buf); ntsc_iq_buf = NULL; ntsc_iq_n = 0; ntsc_iq_pos = 0; }
                ntsc_live = 0;
                rf_unmuted = 0;
                if (!should_key && !disarmed) rf_tx_restore_duplex_clock();
                pthread_mutex_lock(&d->lock);
                d->on_air = 0;
                snprintf(d->dma_mode, sizeof(d->dma_mode), "idle");
                d->dma_block_syms = 0;
                snprintf(d->status_msg, sizeof(d->status_msg),
                         d->sdr_disarmed ? "SDR Disarmed — External SDR / Raw IQ Bypass" :
                         d->inhibit ? "TX INHIBITED (muted)" :
                         (d->safety_tripped == 1) ? "Auto-muted: browser/control session lost (deadman timeout)" :
                         (d->safety_tripped == 2) ? "Auto-muted: max TX time-out timer reached" :
                         (want && vox ? "Standby (Armed) — waiting for RTMP :1935 / UDP :5000 / TCP :9002..." : "Idle (TX muted)"));
                pthread_mutex_unlock(&d->lock);
            } else if (safety_trip != 0) {
                pthread_mutex_lock(&d->lock);
                snprintf(d->unkey_reason, sizeof(d->unkey_reason), "%s", safety_trip == 1 ? "deadman" : "tot");
                snprintf(d->status_msg, sizeof(d->status_msg),
                         safety_trip == 1
                             ? "Disarmed: browser/control session lost (deadman timeout)"
                             : "Disarmed: max TX time-out timer reached");
                pthread_mutex_unlock(&d->lock);
            } else if (!should_key && want && vox) {
                pthread_mutex_lock(&d->lock);
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "Standby (Armed) — waiting for RTMP :1935 / UDP :5000 / TCP :9002...");
                pthread_mutex_unlock(&d->lock);
            }
            if (!should_key) {
                struct timespec slp = {0, 50000000L}; // 50 ms
                nanosleep(&slp, NULL);
                continue;
            }
        }

        // Transition OFF -> ON AIR (no bare carrier: stay muted until FPGA confirms modulation!)
        if (!out_open) {
            // Analog NTSC AM-VSB / FM-ATV SMPTE Color-Bar + 1 kHz FM Audio TX (works on ALL FPGA cores!)
            if (std_req >= 2) {
                int is_fm = (std_req == 3);
                double fs_hz = is_fm ? NTSC_FM_FS_HZ : NTSC_AM_FS_HZ;
                double aud_mhz = (ntsc_aud_req >= 0.0 && ntsc_aud_req <= 7.0) ? ntsc_aud_req : (is_fm ? 6.0 : 4.5);
                rf_tx_prepare_ntsc_muted(freq, is_fm);
                tx_fpga_disable(d->fpga); // raw IQ bypass (CTRL = 0)
                g_tx_port_live = tx_rf_port_active(d->fpga);
                if (ntsc_iq_buf) { free(ntsc_iq_buf); ntsc_iq_buf = NULL; }
                ntsc_iq_n = 0;
                ntsc_iq_pos = 0;
                ntsc_iq_buf = ntsc_build_iq_buffer(is_fm ? NTSC_MODE_FM_ATV : NTSC_MODE_AM_VSB,
                                                   fs_hz, aud_mhz, 1000.0, &ntsc_iq_n);
                if (!ntsc_iq_buf || ntsc_iq_n == 0) {
                    rf_tx_restore_duplex_clock();
                    pthread_mutex_lock(&d->lock);
                    d->want_run = 0;
                    snprintf(d->status_msg, sizeof(d->status_msg), "Error: failed to allocate NTSC TX IQ buffer");
                    pthread_mutex_unlock(&d->lock);
                    continue;
                }
                iio_dma_set_realtime(50);
                if (iio_dma_open_ch(&tx_dma, "cf-ad9361-dds-core-lpc", 1, sizeof(ntsc_blk), 12U,
                                    g_tx_port_live == 2 ? 2 : 0) != 0) {
                    free(ntsc_iq_buf); ntsc_iq_buf = NULL; ntsc_iq_n = 0;
                    rf_tx_restore_duplex_clock();
                    pthread_mutex_lock(&d->lock);
                    d->want_run = 0;
                    snprintf(d->status_msg, sizeof(d->status_msg), "Error: cannot open AD9361 TX DMA for NTSC");
                    pthread_mutex_unlock(&d->lock);
                    continue;
                }
                use_direct_dma = 1;
                out_open = 1;
                ntsc_live = is_fm ? 2 : 1;
                rf_unmuted = 0;
                retune_mute_batches = 0;
                std_live = 0;
                pthread_mutex_lock(&d->lock);
                d->on_air = 1;
                d->safety_tripped = 0;
                d->syms_pushed = 0;
                if (d->ctrl_hb_required) d->last_ctrl_hb_ts = now_sec();
                snprintf(d->dma_mode, sizeof(d->dma_mode), "ntsc_raw_iq");
                d->dma_block_syms = 16384;
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "ON AIR NTSC %s %.3f MHz (SMPTE Color Bars + %.1f MHz FM Audio)",
                         is_fm ? "FM-ATV" : "AM-VSB", freq, aud_mhz);
                pthread_mutex_unlock(&d->lock);
                fprintf(stderr, "[tx_ntsc] ON AIR %s %.3f MHz (fs=%.1f MSPS, audio=%.1f MHz, TX%d, buf=%zu IQ)\n",
                        is_fm ? "FM-ATV" : "AM-VSB", freq, fs_hz / 1e6, aud_mhz, g_tx_port_live, ntsc_iq_n);
                do_retune = 0;
            } else {
            // 3..8 MHz run the FPGA core at 1x (one iq_clk per output sample). Bitstreams without
            // CAP_VER bit 5 cannot sustain that rate (IFFT pipeline too shallow): they underrun
            // and auto-mute at once, so refuse with a clear reason instead of keying up.
            if (d->fpga && d->fpga->regs && !dvbt_bw_uses_interp3(bw) && !tx_fpga_has_full_rate(d->fpga)) {
                rf_tx_restore_duplex_clock();
                pthread_mutex_lock(&d->lock);
                d->want_run = 0;
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "Error: this FPGA bitstream cannot transmit %.0f MHz (only 1-2 MHz); update the bitstream", bw);
                pthread_mutex_unlock(&d->lock);
                continue;
            }
            pthread_mutex_lock(&d->ring.mtx);
            d->keyup_prekey = !is_file && vox && (d->ring.total_in_pkts == d->prekey_in0) && (now_sec() < d->prekey_until);
            d->prekey_trim_t = 0.0;
            d->keyup_t0 = (!is_file && vox && !d->keyup_prekey && d->ring.first_rx_time > 0.0) ? d->ring.first_rx_time : now_sec();
            pthread_mutex_unlock(&d->ring.mtx);
            if (is_file) {
                f_ts = fopen(fpath, "rb");
                if (!f_ts) {
                    pthread_mutex_lock(&d->lock);
                    d->want_run = 0;
                    snprintf(d->status_msg, sizeof(d->status_msg), "Error: cannot open %.120s", fpath);
                    pthread_mutex_unlock(&d->lock);
                    continue;
                }
            } else {
                // Pre-buffer ~20 ms of TS packets scaled to active muxrate for smooth CBR start
                int cur_mux = dvbt_muxrate_bps(bw, fec_c, gi, mod_c);
                int pre_pkts = ((cur_mux / (188 * 8)) * 20) / 1000;
                if (pre_pkts < 28)  pre_pkts = 28;
                if (pre_pkts > 400) pre_pkts = 400;
                d->prekey_keep_pkts = pre_pkts + 16;
                if (!d->keyup_prekey) {
                    for (int w = 0; w < 10 && !g_stop; ++w) {
                        if (ts_ring_count(&d->ring) >= pre_pkts) break;
                        struct timespec slp = {0, 10000000L}; // 10 ms
                        nanosleep(&slp, NULL);
                    }
                    // Discard any stale standby backlog before keying
                    ts_ring_trim_newest(&d->ring, pre_pkts + 16);
                }
            }
            cur_sym_words = dvbt_tx_fec_sym_words(mod_c);
            dvbt_tx_fec_init_ex(&fec, fec_c, mod_c);
            batch_syms = 0;
            rf_unmuted = 0;
            retune_mute_batches = 0;
            pthread_mutex_lock(&g_mux.lock);
            mux_on = g_mux.enabled;
            pthread_mutex_unlock(&g_mux.lock);
            mux_t0 = 0; mux_k = 0;
            if (mux_on && is_file && f_ts) {        // test card: find its bit rate from its PCRs
                mux_file = f_ts;
                mux_file_bps = mux_ts_file_bitrate(f_ts);
                mux_file_t0 = 0; mux_file_pushed = 0;
            } else {
                mux_file = NULL;
            }
            if (mux_on) fprintf(stderr, "[mux] key-up in mux mode (%d services)\n", mux_enabled_count(&g_mux));

            // 1. Tune clock/LO while muted BEFORE enabling FPGA so divclk is stable
            rf_tx_prepare_muted(freq, bw);

            // 2. Latch the RF port & standard, then enable FPGA TX core
            std_live = (std_req == 1 && tx_fpga_has_t2(d->fpga)) ? 1 : 0;
            int use_hw_t2_tx = (std_live && tx_fpga_has_t2_hw_fec(d->fpga)) ? 1 : 0;
            // Software DVB-T2 FEC (BCH+LDPC+interleaver) must run SCHED_OTHER so high QAM/BW
            // can NEVER starve /sbin/watchdog or HTTP workers; Hardware-FEC DVB-T & Dedicated
            // HW-FEC DVB-T2 (<1% ARM CPU) keep SCHED_FIFO 50 for deterministic DMA cadence.
            if (std_live && !use_hw_t2_tx) iio_dma_set_normal();
            else                           iio_dma_set_realtime(50);
            int use_hw_tx_fec = ((!std_live && tx_fpga_has_hw_fec(d->fpga)) || use_hw_t2_tx) ? 1 : 0;
            g_tx_port_live = tx_rf_port_active(d->fpga);
            if (std_live) {
                if (!t2_tx) t2_tx = (dvbt2_tx_t*)calloc(1, sizeof(dvbt2_tx_t));
                dvbt2_tx_cfg_t t2c;
                memset(&t2c, 0, sizeof(t2c));
                t2c.bw_hz   = bw * 1e6;
                t2c.mod     = (uint8_t)(t2_mod & 3);
                t2c.cod     = (uint8_t)((t2_cod >= 0 && t2_cod <= 5) ? t2_cod : 2);
                t2c.gi_code = (uint8_t)((t2_gi >= 0 && t2_gi <= 6) ? t2_gi : 0);
                t2c.pp      = (uint8_t)((t2_pp >= 1 && t2_pp <= 7) ? t2_pp : 0);
                t2c.freq_hz = (uint32_t)(freq * 1e6 + 0.5);
                // Standard 32,400-cell (n_fec = 4/8/12/16) frame sizing ensures 100% interoperability
                // between Hybrid v1/v2 SW-TX and Hybrid v2 / Dedicated HW-FEC DVB-T2 RX!
                dvbt2_hwfec_frame_params(t2c.mod, t2c.gi_code, t2c.pp, &t2c.force_ldata, &t2c.force_nfec);
                dvbt2_tx_init(t2_tx, &t2c);
                t2_chunk_fill = 0;
                // Keep FPGA TX core in reset (CTRL=0) until cf-ad9361-dds-core-lpc DMA is opened so
                // any stale upack words drain cleanly before word 0 enters in_fifo.
                tx_fpga_disable(d->fpga);
                if (use_hw_t2_tx) {
                    tx_fpga_load_t2_hwfec_cfg(d->fpga, t2_tx);
                }
            } else {
                int i3 = dvbt_bw_uses_interp3(bw);
                int nbd = i3 ? dvbt_nb_div_for_bw(bw, d->fpga ? d->fpga->nb_hb_ok : 0) : 0;
                tx_fpga_enable(d->fpga, gi, i3, nbd, fec_c, mod_c, gn, use_hw_tx_fec);
            }
            und_win_base = 0;
            und_win_t0 = 0.0;
            // 3. Open direct zero-copy FPGA TX DMA (~15 ms per block across all 1..8 MHz BWs & QPSK/16/64/256-QAM!)
            static const int gi_samps[4] = { 64, 128, 256, 512 };
            double sym_rate = (bw * (8000000.0 / 7.0)) / (2048.0 + (double)gi_samps[gi & 3]);
            int want_syms = (int)(sym_rate * 0.015 + 0.5);
            if (want_syms < 8)  want_syms = 8;
            if (want_syms > 68) want_syms = 68;
            uint32_t blk_bytes;
            if (std_live && !use_hw_t2_tx) {
                batch_target = (int)t2_chunk_words;
                blk_bytes = t2_chunk_words * (uint32_t)sizeof(uint32_t);
            } else if (use_hw_tx_fec) {
                // HW TX FEC (DVB-T or Dedicated HW-FEC DVB-T2): DMA raw 188B MPEG-TS blocks scaled to ~15 ms/blk
                int net_bps = use_hw_t2_tx ? (int)(t2_tx->fp.ts_bitrate_bps + 0.5)
                                           : dvbt_muxrate_bps(bw, fec_c, gi, mod_c);
                int want_pkts = (int)(((double)net_bps / (188.0 * 8.0)) * 0.015 + 0.5);
                int min_pkts = (net_bps < 600000) ? 8 : 16;
                want_pkts = ((want_pkts + min_pkts - 1) / min_pkts) * min_pkts;
                if (want_pkts < min_pkts) want_pkts = min_pkts;
                if (want_pkts > 256) want_pkts = 256;
                batch_target = want_pkts;
                blk_bytes = (uint32_t)(want_pkts * 188);
            } else {
                batch_target = want_syms;
                blk_bytes = (uint32_t)(want_syms * cur_sym_words * (int)sizeof(uint32_t));
            }
            uint32_t dma_blks = (std_live && !use_hw_t2_tx) ? 8U : 4U;
            if (iio_dma_open_ch(&tx_dma, "cf-ad9361-dds-core-lpc", 1, blk_bytes, dma_blks,
                                g_tx_port_live == 2 ? 2 : 0) == 0) {
                use_direct_dma = 1;
                out_open = 1;
                if (use_hw_t2_tx) {
                    fprintf(stderr, "[tx_dma] Dedicated HW-FEC DVB-T2 raw 188B TS DMA active: %u x %d pkts (%u B/blk, %s %s GI %s PP%u L=%u N=%u, %.2f Mbps)\n",
                            tx_dma.num_blocks, batch_target, tx_dma.block_size, mod_code_to_str(t2_tx->fp.mod),
                            t2_fec_code_to_str(t2_tx->fp.cod), t2_gi_sel_to_str(t2_tx->fp.gi_code),
                            (unsigned)t2_tx->fp.pp, (unsigned)t2_tx->fp.l_data, (unsigned)t2_tx->fp.n_fec,
                            t2_tx->fp.ts_bitrate_bps / 1e6);
                } else if (std_live) {
                    fprintf(stderr, "[tx_dma] DVB-T2 2K FPGA TX DMA active: %u x %u B (%s %s GI %s PP%u, %.2f Mbps)\n",
                            tx_dma.num_blocks, tx_dma.block_size, mod_code_to_str(t2_tx->fp.mod),
                            t2_fec_code_to_str(t2_tx->fp.cod), t2_gi_sel_to_str(t2_tx->fp.gi_code),
                            (unsigned)t2_tx->fp.pp, t2_tx->fp.ts_bitrate_bps / 1e6);
                } else if (use_hw_tx_fec) {
                    fprintf(stderr, "[tx_dma] FPGA HW-TX-FEC raw 188B TS DMA active: %u x %d pkts (%u B/blk, %s %s)\n",
                            tx_dma.num_blocks, batch_target, tx_dma.block_size, mod_code_to_str(mod_c), fec_code_to_str(fec_c));
                } else {
                    fprintf(stderr, "[tx_dma] Direct zero-copy FPGA TX DMA active: %u x %d syms (%u B/blk, %s %d w/sym)\n",
                            tx_dma.num_blocks, batch_target, tx_dma.block_size, mod_code_to_str(mod_c), cur_sym_words);
                }
            } else {
                fprintf(stderr, "[tx_dma] Direct MMAP open unavailable (errno=%d), falling back to iio_writedev\n", errno);
                use_direct_dma = 0;
                batch_target = (std_live && !use_hw_t2_tx) ? (int)t2_chunk_words : (use_hw_tx_fec ? 32 : 34);
                wfd = spawn_iio_writer(&wpid);
                if (wfd < 0) {
                    tx_fpga_disable(d->fpga);
                    if (f_ts) { fclose(f_ts); f_ts = NULL; }
                    struct timespec slp = {0, 200000000L};
                    nanosleep(&slp, NULL);
                    continue;
                }
                out_open = 1;
            }
            if (std_live) {
                // Enable FPGA TX core AFTER DMA open so soft_rst clears in_fifo & hdr_err_count cleanly
                {
                    int i3 = dvbt_bw_uses_interp3(bw);
                    int nbd = i3 ? dvbt_nb_div_for_bw(bw, d->fpga ? d->fpga->nb_hb_ok : 0) : 0;
                    tx_fpga_enable_ex(d->fpga, t2_gi, i3, nbd, t2_cod, t2_mod, gn, use_hw_t2_tx, 1);
                }
                t2_tx_pusher_stop(&t2_pusher);
                if (!use_hw_t2_tx) {
                    if (t2_tx_pusher_start(&t2_pusher, d, &tx_dma, use_direct_dma, wfd) != 0) {
                        fprintf(stderr, "[tx_dma] Warning: T2 async pusher unavailable, using inline DMA push\n");
                    }
                }
                t2_last_syms = 0;
                t2_last_syms_ts = now_sec();
            }
            pthread_mutex_lock(&d->lock);
            if (!d->on_air) {
                sess_begin_locked(d, freq, std_live ? t2_mod : mod_c, std_live ? t2_cod : fec_c, std_live ? t2_gi : gi);
                d->safety_tripped = 0;
                if (d->ctrl_hb_required) d->last_ctrl_hb_ts = now_sec();
            }
            d->on_air = 1;
            snprintf(d->dma_mode, sizeof(d->dma_mode), "%s", use_direct_dma ? "direct_mmap" : "iio_writedev");
            d->dma_block_syms = batch_target;
            if (std_live) {
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "ON AIR DVB-T2 %.3f MHz (%.2g MHz, %s %s GI %s PP%u, %s)",
                         freq, bw, mod_code_to_str(t2_tx->fp.mod), t2_fec_code_to_str(t2_tx->fp.cod),
                         t2_gi_sel_to_str(t2_tx->fp.gi_code), (unsigned)t2_tx->fp.pp,
                         is_file ? "SD Test Card" : "Live TS");
            } else {
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "ON AIR %.3f MHz (%.2g MHz, %s %s GI %s, %s)",
                         freq, bw, mod_code_to_str(mod_c), fec_code_to_str(fec_c), gi_sel_to_str(gi),
                         is_file ? "SD Test Card" : "Live TS");
            }
            pthread_mutex_unlock(&d->lock);
            do_retune = 0;
            }
        }

        // Seamless live TX LO frequency hop while on air (mutes -89 dB for ~44 ms PLL settle,
        // keeps FPGA & Direct DMA streaming continuously with 0 underruns and 0 hdr_errors!)
        if (out_open && do_retune) {
            rf_tx_set_atten(-89.0);
            char fbuf[48];
            long long lo_hz = (ntsc_live == 1)
                ? (long long)(freq * 1e6 + NTSC_AM_CARRIER_OFF_HZ + 0.5)
                : (long long)(freq * 1e6 + 0.5);
            snprintf(fbuf, sizeof(fbuf), "%lld", lo_hz);
            (void)sysfs_write_str("out_altvoltage1_TX_LO_frequency", fbuf);
            retune_mute_batches = ntsc_live ? 26 : 3; // ~45 ms PLL lock settle while muted
            pthread_mutex_lock(&d->lock);
            if (ntsc_live) {
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "ON AIR NTSC %s %.3f MHz (SMPTE Color Bars + %.1f MHz FM Audio)",
                         ntsc_live == 2 ? "FM-ATV" : "AM-VSB", freq,
                         (ntsc_aud_req > 0.5 && ntsc_aud_req <= 7.0) ? ntsc_aud_req : (ntsc_live == 2 ? 6.0 : 4.5));
            } else {
                snprintf(d->status_msg, sizeof(d->status_msg),
                         "ON AIR %.3f MHz (%.2g MHz, %s %s GI %s, %s)",
                         freq, bw, mod_code_to_str(mod_c), fec_code_to_str(fec_c), gi_sel_to_str(gi),
                         is_file ? "SD Test Card" : "Live TS");
            }
            pthread_mutex_unlock(&d->lock);
            fprintf(stderr, "[tx_rf] Seamless live TX LO retune -> %.3f MHz\n", freq);
        }

        // Native Analog NTSC AM-VSB / FM-ATV circular IQ DMA streaming loop (<3% ARM CPU)
        if (out_open && ntsc_live && ntsc_iq_buf && ntsc_iq_n > 0) {
            pthread_mutex_lock(&d->lock);
            double cur_iq_db = d->iq_gain_db;
            pthread_mutex_unlock(&d->lock);
            // Clamped software IQ gain for NTSC raw-IQ mode:
            //   0.0 dB = 15000 peak (-6.8 dBFS calibrated PA-safe baseline)
            //   Clamped [-12.0, +4.3] dB -> max peak ~24600 (-2.5 dBFS, zero AD9363A DAC clip!)
            if (cur_iq_db < -12.0) cur_iq_db = -12.0;
            if (cur_iq_db > 4.3)   cur_iq_db = 4.3;
            int32_t q12_sc = (int32_t)lrint(4096.0 * pow(10.0, cur_iq_db / 20.0));
            const size_t blk_iq = 16384U;
            size_t rem = blk_iq;
            size_t dst_off = 0;
            while (rem > 0) {
                size_t avail = ntsc_iq_n - ntsc_iq_pos;
                size_t chunk = (avail < rem) ? avail : rem;
                const int16_t* src = &ntsc_iq_buf[ntsc_iq_pos * 2];
                int16_t* dst = &ntsc_blk[dst_off * 2];
                if (q12_sc == 4096) {
                    memcpy(dst, src, chunk * 2 * sizeof(int16_t));
                } else {
                    size_t n_s = chunk * 2;
                    for (size_t k = 0; k < n_s; ++k) {
                        int32_t v = ((int32_t)src[k] * q12_sc) >> 12;
                        if (v > 32760) v = 32760;
                        else if (v < -32760) v = -32760;
                        dst[k] = (int16_t)v;
                    }
                }
                ntsc_iq_pos += chunk;
                if (ntsc_iq_pos >= ntsc_iq_n) ntsc_iq_pos = 0;
                dst_off += chunk;
                rem -= chunk;
            }
            int wrc = tx_dma_push_checked(&tx_dma, ntsc_blk, sizeof(ntsc_blk), d);
            if (wrc == 0) {
                __atomic_fetch_add(&g_perf_tx_dma_bytes, (uint64_t)sizeof(ntsc_blk), __ATOMIC_RELAXED);
                pthread_mutex_lock(&d->lock);
                d->syms_pushed++;
                int still_ok = d->want_run && !d->inhibit && !d->sdr_disarmed;
                double cur_att = d->atten_db;
                pthread_mutex_unlock(&d->lock);
                if (!rf_unmuted && still_ok && d->syms_pushed >= 2) {
                    rf_tx_set_atten(cur_att);
                    rf_unmuted = 1;
                    fprintf(stderr, "[tx_ntsc] RF unmuted (TX%d %.1f dB)\n", g_tx_port_live, cur_att);
                } else if (retune_mute_batches > 0 && still_ok) {
                    if (--retune_mute_batches == 0) rf_tx_set_atten(cur_att);
                }
            } else {
                rf_tx_mute();
                int is_dm = (wrc == -3);
                int is_tot = (wrc == -4);
                pthread_mutex_lock(&d->lock);
                if (is_dm || is_tot) {
                    d->want_run = 0;
                    d->auto_key = 0;
                    d->ctrl_hb_required = 0;
                    d->ctrl_is_remote = 0;
                    d->safety_tripped = is_dm ? 1 : 2;
                }
                snprintf(d->unkey_reason, sizeof(d->unkey_reason), "%s",
                         is_dm ? "deadman" : is_tot ? "tot" :
                         wrc != -2 ? "dma_error" : d->sdr_disarmed ? "disarm" :
                         d->inhibit ? "inhibit" : d->restart_req ? "restart" : "stop");
                pthread_mutex_unlock(&d->lock);
                stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
                out_open = 0;
                free(ntsc_iq_buf); ntsc_iq_buf = NULL; ntsc_iq_n = 0; ntsc_iq_pos = 0;
                ntsc_live = 0;
                rf_unmuted = 0;
                if (!disarmed) rf_tx_restore_duplex_clock();
                pthread_mutex_lock(&d->lock);
                d->on_air = 0;
                snprintf(d->dma_mode, sizeof(d->dma_mode), "idle");
                d->dma_block_syms = 0;
                snprintf(d->status_msg, sizeof(d->status_msg),
                         is_dm ? "Auto-muted: browser/control session lost (deadman timeout)" :
                         is_tot ? "Auto-muted: max TX time-out timer reached" :
                         d->sdr_disarmed ? "SDR Disarmed — External SDR / Raw IQ Bypass" :
                         d->inhibit ? "TX INHIBITED (muted)" : "Idle (TX muted)");
                pthread_mutex_unlock(&d->lock);
            }
            continue;
        }

        // Grab current active TX callsign snapshot for SDT stamping; bump SDT version_number on change
        char cur_call[32];
        pthread_mutex_lock(&d->lock);
        snprintf(cur_call, sizeof(cur_call), "%.31s",
                 d->active_tx_callsign[0] ? d->active_tx_callsign : d->callsign);
        pthread_mutex_unlock(&d->lock);
        if (mux_on) {
            pthread_mutex_lock(&g_mux.lock);
            g_mux.muxrate_bps = dvbt_muxrate_bps(bw, fec_c, gi, mod_c);
            g_mux.dv.freq_hz = (uint32_t)(freq * 1e6 + 0.5);
            g_mux.dv.bw_mhz = bw; g_mux.dv.mod_code = mod_c; g_mux.dv.fec_code = fec_c; g_mux.dv.gi_sel = gi;
            snprintf(g_mux.callsign, sizeof(g_mux.callsign), "%s", cur_call);
            pthread_mutex_unlock(&g_mux.lock);
        }
        if (strcmp(cur_call, last_sdt_call) != 0) {
            if (last_sdt_call[0]) sdt_ver = (uint8_t)((sdt_ver + 1) & 0x1F);
            snprintf(last_sdt_call, sizeof(last_sdt_call), "%.31s", cur_call);
            pkts_since_sdt = 400; // emit updated SDT right away
        }

        // Fill ONE batch (16 syms = 14.8 ms direct DMA @ 2 MHz, or 34 syms @ 6 MHz/fallback) and push
        uint8_t pkt[188];
        int frame_done = 0;
        while (!frame_done && !g_stop) {
            int got_pkt = 0;
            if (mux_on) {
                // CBR slot clock (re-anchored if it ever drifts far from real time)
                int mr = dvbt_muxrate_bps(bw, fec_c, gi, mod_c);
                int64_t now_ns = mux_now_ns();
                if (!mux_t0) { mux_t0 = now_ns + 30000000LL; mux_k = 0; }
                int64_t t_slot = mux_t0 + (int64_t)((double)mux_k * 1504.0e9 / (double)(mr > 0 ? mr : 1));
                if (t_slot < now_ns - 300000000LL || t_slot > now_ns + 1000000000LL) {
                    fprintf(stderr, "[mux] slot clock re-anchored (%.0f ms off)\n", (double)(t_slot - now_ns) / 1e6);
                    mux_t0 = now_ns + 30000000LL; mux_k = 0; t_slot = mux_t0;
                }
                mux_k++;
                if (mux_file) {                     // test card: paced by its own bit rate
                    if (!mux_file_t0) mux_file_t0 = now_ns;
                    long due = (long)((double)(now_ns - mux_file_t0) * 1e-9 * mux_file_bps / 1504.0);
                    uint8_t fp[188];
                    while (mux_file_pushed < due) {
                        if (fread(fp, 1, 188, mux_file) != 188) { fseek(mux_file, 0, SEEK_SET); if (fread(fp, 1, 188, mux_file) != 188) break; }
                        mux_source_push(&g_mux, 0, fp, 1, now_ns);
                        mux_file_pushed++;
                    }
                } else {                            // live main input: the ring, with arrival times
                    uint8_t ip[188];
                    int64_t ti;
                    while (ts_ring_pop_t(&d->ring, ip, &ti)) mux_source_push(&g_mux, 0, ip, 1, ti);
                }
                mux_next(&g_mux, pkt, t_slot, time(NULL));
                if (pkt[1] == 0x1F && pkt[2] == 0xFF) d->ring.total_null_pkts++;
                got_pkt = 2;                        // already final: skip the legacy PAT sniff / SDT rewrite
            } else if (is_file && f_ts) {
                if (fread(pkt, 1, 188, f_ts) != 188) {
                    fseek(f_ts, 0, SEEK_SET);
                    if (fread(pkt, 1, 188, f_ts) == 188) got_pkt = 1;
                } else {
                    got_pkt = 1;
                }
            } else {
                int ws_direct = __atomic_load_n(&d->ws_direct_pacer, __ATOMIC_ACQUIRE);
                if (ws_direct) {
                    uint32_t wgen = __atomic_load_n(&d->ws_pacer_gen, __ATOMIC_ACQUIRE);
                    if (!ws_pacer.active || wgen != ws_pacer_last_gen) {
                        ws_pacer_reset(&ws_pacer, wgen);
                        ws_pacer.active = 1;
                        ws_pacer_last_gen = wgen;
                    }
                    int cur_mr = (std_live && t2_tx) ? (int)(t2_tx->fp.ts_bitrate_bps + 0.5)
                                                     : dvbt_muxrate_bps(bw, fec_c, gi, mod_c);
                    int64_t t_slot = ws_pacer_advance_slot(&ws_pacer, cur_mr, mux_now_ns());
                    int due = ws_pacer_step_due(&ws_pacer, pkt, t_slot);
                    if (due == 1) {
                        got_pkt = 2;
                    } else if (due == 2) {
                        build_nul_padded_sdt_packet(pkt, cur_call, ws_pacer.sid, ws_pacer.tsid, ws_pacer.tsid, sdt_cc++, sdt_ver);
                        ws_pacer_stamp_cc(&ws_pacer, pkt);
                        got_pkt = 2;
                    } else if (ts_ring_pop(&d->ring, pkt)) {
                        if (pkt[0] == 0x47) {
                            uint16_t pid = (uint16_t)(((pkt[1] & 0x1F) << 8) | pkt[2]);
                            if (pid == 0x0011) {
                                build_nul_padded_sdt_packet(pkt, cur_call, ws_pacer.sid, ws_pacer.tsid, ws_pacer.tsid, sdt_cc++, sdt_ver);
                                ws_pacer_stamp_cc(&ws_pacer, pkt);
                            } else {
                                ws_pacer_process_pkt(&ws_pacer, pkt, t_slot);
                                cur_tsid = ws_pacer.tsid;
                                cur_sid  = ws_pacer.sid;
                            }
                        }
                        got_pkt = 2;
                    } else {
                        memcpy(pkt, null_pkt, 188);
                        pthread_mutex_lock(&d->ring.mtx);
                        d->ring.total_null_pkts++;
                        pthread_mutex_unlock(&d->ring.mtx);
                        got_pkt = 2;
                    }
                } else {
                    if (ws_pacer.active) ws_pacer.active = 0;
                    got_pkt = ts_ring_pop(&d->ring, pkt);
                }
            }
            if (got_pkt == 2) {
                // mux mode: the multiplexer produced this packet (PSI/SI, media or null)
            } else if (got_pkt && pkt[0] == 0x47) {
                uint16_t pid = (uint16_t)(((pkt[1] & 0x1F) << 8) | pkt[2]);
                if (pid == 0x0000) {
                    sniff_pat_ids(pkt, &cur_tsid, &cur_sid);
                } else if (pid == 0x0011) {
                    build_nul_padded_sdt_packet(pkt, cur_call, cur_sid, cur_tsid, cur_tsid, sdt_cc++, sdt_ver);
                    pkts_since_sdt = 0;
                }
                pkts_since_sdt++;
            } else {
                if (pkts_since_sdt >= 400) {
                    build_nul_padded_sdt_packet(pkt, cur_call, cur_sid, cur_tsid, cur_tsid, sdt_cc++, sdt_ver);
                    pkts_since_sdt = 0;
                } else {
                    memcpy(pkt, null_pkt, 188);
                    pthread_mutex_lock(&d->ring.mtx);
                    d->ring.total_null_pkts++;
                    pthread_mutex_unlock(&d->ring.mtx);
                    pkts_since_sdt++;
                }
            }
            int use_hw_t2_tx  = (std_live && tx_fpga_has_t2_hw_fec(d->fpga)) ? 1 : 0;
            int use_hw_tx_fec = ((!std_live && tx_fpga_has_hw_fec(d->fpga)) || use_hw_t2_tx) ? 1 : 0;
            int push_ready = 0;
            uint32_t push_bytes = 0;
            int ns = 0;
            size_t t2_nw = 0, t2_off = 0;
            if (std_live && !use_hw_t2_tx && t2_tx) {
                t2_nw = dvbt2_tx_push_ts(t2_tx, pkt);
                ns = (t2_nw > 0) ? 1 : 0;
            } else if (use_hw_tx_fec) {
                // HW TX FEC (DVB-T or Dedicated HW-FEC DVB-T2): copy raw 188B TS packet straight into DMA batch (<1% ARM CPU!)
                uint8_t* ts_batch = (uint8_t*)batch;
                memcpy(ts_batch + batch_syms * 188, pkt, 188);
                batch_syms++;
                if (batch_syms >= batch_target) {
                    push_ready = 1;
                    push_bytes = (uint32_t)(batch_target * 188);
                }
                ns = 1; // single iteration below
            } else {
                ns = dvbt_tx_fec_feed_ts(&fec, pkt, sym_tmp);
            }
            for (int s = 0; s < ns; ++s) {
                if (std_live && !use_hw_t2_tx && t2_tx) {
                    int t2_err = 0;
                    while (t2_off < t2_nw) {
                        size_t space = (size_t)t2_chunk_words - t2_chunk_fill;
                        size_t take = (t2_nw - t2_off < space) ? (t2_nw - t2_off) : space;
                        memcpy(batch + t2_chunk_fill, t2_tx->dma_buf + t2_off, take * sizeof(uint32_t));
                        t2_chunk_fill += take;
                        t2_off += take;
                        if (t2_chunk_fill >= (size_t)t2_chunk_words) {
                            uint32_t cb = t2_chunk_words * (uint32_t)sizeof(uint32_t);
                            int wrc;
                            if (t2_pusher.started) {
                                wrc = t2_tx_pusher_enqueue(&t2_pusher, batch);
                            } else {
                                wrc = use_direct_dma
                                    ? tx_dma_push_checked(&tx_dma, batch, cb, d)
                                    : write_all_checked(wfd, batch, cb, d);
                                if (wrc == 0) __atomic_fetch_add(&g_perf_tx_dma_bytes, (uint64_t)cb, __ATOMIC_RELAXED);
                            }
                            t2_chunk_fill = 0;
                            if (wrc != 0) {
                                t2_err = wrc;
                                break;
                            }
                        }
                    }
                    if (!t2_err) {
                        frame_done = 1;
                        if (eof_draining_now) eof_drain_batches++;
                        uint32_t cur_syms = (d->fpga && d->fpga->regs) ? d->fpga->regs[TX_REG_SYM_COUNT] : 0U;
                        pthread_mutex_lock(&d->lock);
                        if (d->fpga && d->fpga->regs) d->syms_pushed = (uint64_t)cur_syms;
                        int still_ok = d->want_run && !d->inhibit && !d->sdr_disarmed;
                        double cur_att = d->atten_db;
                        pthread_mutex_unlock(&d->lock);
                        if (!rf_unmuted && still_ok) {
                            int fpga_mod = (!d->fpga || !d->fpga->regs) || (d->fpga->regs[TX_REG_STATUS] & 1U);
                            if (fpga_mod) {
                                rf_tx_set_atten(cur_att);
                                rf_unmuted = 1;
                                t2_last_syms = cur_syms;
                                t2_last_syms_ts = now_sec();
                                fprintf(stderr, "[tx_rf] DVB-T2 RF unmuted at %.1f dB\n", cur_att);
                            }
                        } else if (retune_mute_batches > 0 && still_ok) {
                            if (--retune_mute_batches == 0) rf_tx_set_atten(cur_att);
                        } else if (rf_unmuted && still_ok && d->fpga && d->fpga->regs) {
                            double tnow = now_sec();
                            if (cur_syms != t2_last_syms) {
                                t2_last_syms = cur_syms;
                                t2_last_syms_ts = tnow;
                            } else if ((tnow - t2_last_syms_ts) >= 0.8) {
                                // Self-heal FPGA TX core if an underrun ever stalls P1/IFFT pipeline
                                fprintf(stderr, "[tx_rf] DVB-T2 FPGA sym_count stalled at %u — clean core restart\n", cur_syms);
                                rf_tx_set_atten(-89.0);
                                t2_tx_pusher_stop(&t2_pusher);
                                tx_fpga_disable(d->fpga);
                                if (use_direct_dma) {
                                    iio_dma_close(&tx_dma);
                                    uint32_t cb_reopen = t2_chunk_words * (uint32_t)sizeof(uint32_t);
                                    (void)iio_dma_open_ch(&tx_dma, "cf-ad9361-dds-core-lpc", 1, cb_reopen, 8U,
                                                          g_tx_port_live == 2 ? 2 : 0);
                                    {
                                        int i3 = dvbt_bw_uses_interp3(bw);
                                        int nbd = i3 ? dvbt_nb_div_for_bw(bw, d->fpga ? d->fpga->nb_hb_ok : 0) : 0;
                                        tx_fpga_enable_ex(d->fpga, t2_gi, i3, nbd, t2_cod, t2_mod, gn, 0, 1);
                                    }
                                } else {
                                    int i3 = dvbt_bw_uses_interp3(bw);
                                    int nbd = i3 ? dvbt_nb_div_for_bw(bw, d->fpga ? d->fpga->nb_hb_ok : 0) : 0;
                                    tx_fpga_enable_ex(d->fpga, t2_gi, i3, nbd, t2_cod, t2_mod, gn, 0, 1);
                                }
                                t2_chunk_fill = 0;
                                (void)t2_tx_pusher_start(&t2_pusher, d, &tx_dma, use_direct_dma, wfd);
                                rf_unmuted = 0;
                                t2_last_syms = 0;
                                t2_last_syms_ts = tnow;
                            }
                        }
                        continue;
                    }
                    if (t2_err == -5) {
                        // Pusher detected FPGA TX sym_count stall: clean mute -> reset -> reopen DMA -> resume
                        fprintf(stderr, "[tx_rf] DVB-T2 pusher detected FPGA stall — self-healing TX pipeline\n");
                        rf_tx_set_atten(-89.0);
                        t2_tx_pusher_stop(&t2_pusher);
                        tx_fpga_disable(d->fpga);
                        if (use_direct_dma) {
                            iio_dma_close(&tx_dma);
                            uint32_t cb_reopen = t2_chunk_words * (uint32_t)sizeof(uint32_t);
                            (void)iio_dma_open_ch(&tx_dma, "cf-ad9361-dds-core-lpc", 1, cb_reopen, 8U,
                                                  g_tx_port_live == 2 ? 2 : 0);
                        }
                        {
                            int i3 = dvbt_bw_uses_interp3(bw);
                            int nbd = i3 ? dvbt_nb_div_for_bw(bw, d->fpga ? d->fpga->nb_hb_ok : 0) : 0;
                            tx_fpga_enable_ex(d->fpga, t2_gi, i3, nbd, t2_cod, t2_mod, gn, 0, 1);
                        }
                        t2_chunk_fill = 0;
                        (void)t2_tx_pusher_start(&t2_pusher, d, &tx_dma, use_direct_dma, wfd);
                        rf_unmuted = 0;
                        t2_last_syms = 0;
                        t2_last_syms_ts = now_sec();
                        frame_done = 1;
                        continue;
                    }
                    int wrc = t2_err;
                    rf_tx_mute();
                    int is_dm = (wrc == -3);
                    int is_tot = (wrc == -4);
                    pthread_mutex_lock(&d->lock);
                    if (is_dm || is_tot) {
                        d->want_run = 0; d->auto_key = 0; d->ctrl_hb_required = 0; d->ctrl_is_remote = 0;
                        d->safety_tripped = is_dm ? 1 : 2;
                    }
                    snprintf(d->unkey_reason, sizeof(d->unkey_reason), "%s",
                             is_dm ? "deadman" : is_tot ? "tot" :
                             wrc != -2 ? "dma_error" : d->sdr_disarmed ? "disarm" :
                             d->inhibit ? "inhibit" : d->restart_req ? "restart" : "stop");
                    d->last_unkey_ms = -1.0;
                    const char* t2_why = d->unkey_reason;
                    pthread_mutex_unlock(&d->lock);
                    fprintf(stderr, "[tx] unkey DVB-T2 (%s)\n", t2_why);
                    pthread_mutex_lock(&d->ring.mtx);
                    d->ring.awaiting_first = 1;
                    pthread_mutex_unlock(&d->ring.mtx);
                    sess_end(d);
                    t2_tx_pusher_stop(&t2_pusher);
                    tx_fpga_disable(d->fpga);
                    stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
                    out_open = 0;
                    if (f_ts) { fclose(f_ts); f_ts = NULL; }
                    rf_unmuted = 0;
                    pthread_mutex_lock(&d->lock);
                    d->on_air = 0;
                    snprintf(d->dma_mode, sizeof(d->dma_mode), "idle");
                    d->dma_block_syms = 0;
                    snprintf(d->status_msg, sizeof(d->status_msg),
                             d->sdr_disarmed ? "SDR Disarmed — External SDR / Raw IQ Bypass" :
                             d->inhibit ? "TX INHIBITED (muted)" : "Idle (TX muted)");
                    pthread_mutex_unlock(&d->lock);
                    frame_done = 1;
                    break;
                }
                if (!use_hw_tx_fec) {
                    memcpy(&batch[batch_syms * cur_sym_words],
                           &sym_tmp[s * cur_sym_words],
                           (size_t)cur_sym_words * sizeof(uint32_t));
                    batch_syms++;
                    if (batch_syms >= batch_target) {
                        push_ready = 1;
                        push_bytes = (uint32_t)(batch_target * cur_sym_words * (int)sizeof(uint32_t));
                    }
                }
                if (push_ready) {
                    push_ready = 0;
                    int wrc = use_direct_dma
                        ? tx_dma_push_checked(&tx_dma, batch, push_bytes, d)
                        : write_all_checked(wfd, batch, push_bytes, d);
                    if (wrc == 0) __atomic_fetch_add(&g_perf_tx_dma_bytes, (uint64_t)push_bytes, __ATOMIC_RELAXED);
                    batch_syms = 0;
                    frame_done = 1;
                    if (eof_draining_now) eof_drain_batches++;
                    if (wrc != 0) {
                        rf_tx_mute();
                        int is_dm = (wrc == -3);
                        int is_tot = (wrc == -4);
                        pthread_mutex_lock(&d->lock);
                        int dm_lim = tx_eff_deadman_sec_locked(d);
                        int tot_lim = d->max_tx_sec;
                        if (is_dm || is_tot) {
                            d->want_run = 0;
                            d->auto_key = 0;
                            d->ctrl_hb_required = 0;
                            d->ctrl_is_remote = 0;
                            d->safety_tripped = is_dm ? 1 : 2;
                        }
                        snprintf(d->unkey_reason, sizeof(d->unkey_reason), "%s",
                                 is_dm ? "deadman" : is_tot ? "tot" :
                                 wrc != -2 ? "dma_error" : d->sdr_disarmed ? "disarm" :
                                 d->inhibit ? "inhibit" : d->restart_req ? "restart" : "stop");
                        d->last_unkey_ms = -1.0;
                        pthread_mutex_unlock(&d->lock);
                        if (is_dm || is_tot) {
                            ts_ring_reset_vox(&d->ring);
                            char dt[128];
                            if (is_dm) {
                                snprintf(dt, sizeof(dt), "Control/browser session lost (>%ds deadman timeout) — TX muted & disarmed", dm_lim);
                                dvbt_access_log("local", "system", "system", "TX_DEADMAN_MUTE", dt);
                            } else {
                                snprintf(dt, sizeof(dt), "Max TX time-out timer reached (%ds) — TX muted & disarmed", tot_lim);
                                dvbt_access_log("local", "system", "system", "TX_TOT_MUTE", dt);
                            }
                        }
                        pthread_mutex_lock(&d->ring.mtx);
                        d->ring.awaiting_first = 1;
                        pthread_mutex_unlock(&d->ring.mtx);
                        sess_end(d);
                        tx_fpga_disable(d->fpga);
                        stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
                        out_open = 0;
                        if (f_ts) { fclose(f_ts); f_ts = NULL; }
                        rf_unmuted = 0;
                        pthread_mutex_lock(&d->lock);
                        d->on_air = 0;
                        snprintf(d->dma_mode, sizeof(d->dma_mode), "idle");
                        d->dma_block_syms = 0;
                        snprintf(d->status_msg, sizeof(d->status_msg),
                                 is_dm ? "Auto-muted: browser/control session lost (deadman timeout)" :
                                 is_tot ? "Auto-muted: max TX time-out timer reached" :
                                 d->sdr_disarmed ? "SDR Disarmed — External SDR / Raw IQ Bypass" :
                                 d->inhibit ? "TX INHIBITED (muted)" : "Idle (TX muted)");
                        pthread_mutex_unlock(&d->lock);
                        break;
                    }
                    pthread_mutex_lock(&d->lock);
                    if (use_hw_tx_fec && d->fpga && d->fpga->regs) {
                        d->syms_pushed = (uint64_t)d->fpga->regs[TX_REG_SYM_COUNT];
                    } else {
                        d->syms_pushed += (uint64_t)batch_target;
                    }
                    int still_ok = d->want_run && !d->inhibit && !d->sdr_disarmed;
                    double cur_att = d->atten_db;
                    pthread_mutex_unlock(&d->lock);

                    // Unmute RF only after FPGA confirms modulated symbols are active (no bare carrier!)
                    if (!rf_unmuted && still_ok) {
                        int fpga_mod = (!d->fpga || !d->fpga->regs) || (d->fpga->regs[TX_REG_STATUS] & 1U);
                        if (fpga_mod) {
                            rf_tx_set_atten(cur_att);
                            rf_unmuted = 1;
                            pthread_mutex_lock(&d->lock);
                            d->keyup_ms = (now_sec() - d->keyup_t0) * 1000.0;
                            pthread_mutex_unlock(&d->lock);
                            fprintf(stderr, "[tx] key-up: RF unmuted %.0f ms after first input\n", d->keyup_ms);
                            retune_mute_batches = 0;
                            und_win_base = (d->fpga && d->fpga->regs) ? d->fpga->regs[TX_REG_UNDERRUNS] : 0;
                            und_win_t0 = now_sec();
                        }
                    } else if (retune_mute_batches > 0 && still_ok) {
                        if (--retune_mute_batches == 0) {
                            rf_tx_set_atten(cur_att);
                        }
                    }

                    // Sustained FPGA underrun auto-mute safety interlock (sliding 10 s window: >=15 underruns)
                    if (rf_unmuted && d->fpga && d->fpga->regs) {
                        uint32_t u_now = d->fpga->regs[TX_REG_UNDERRUNS];
                        double t_now = now_sec();
                        if ((t_now - und_win_t0) >= 10.0) {
                            und_win_base = u_now;
                            und_win_t0 = t_now;
                        } else if ((uint32_t)(u_now - und_win_base) >= 15U) {
                            rf_tx_mute();
                            double t_mute = now_sec();
                            pthread_mutex_lock(&d->ring.mtx);
                            double lr = d->ring.last_rx_time;
                            d->ring.awaiting_first = 1;
                            pthread_mutex_unlock(&d->ring.mtx);
                            pthread_mutex_lock(&d->lock);
                            snprintf(d->unkey_reason, sizeof(d->unkey_reason), "underrun");
                            d->last_unkey_ms = (lr > 0.0) ? (t_mute - lr) * 1000.0 : -1.0;
                            pthread_mutex_unlock(&d->lock);
                            sess_end(d);
                            tx_fpga_disable(d->fpga);
                            stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
                            out_open = 0;
                            if (f_ts) { fclose(f_ts); f_ts = NULL; }
                            rf_unmuted = 0;
                            pthread_mutex_lock(&d->lock);
                            d->on_air = 0;
                            d->want_run = 0;
                            snprintf(d->dma_mode, sizeof(d->dma_mode), "idle");
                            d->dma_block_syms = 0;
                            snprintf(d->status_msg, sizeof(d->status_msg), "Auto-muted: sustained FPGA TX underruns");
                            pthread_mutex_unlock(&d->lock);
                            dvbt_access_log("local", "system", "system", "TX_UNDERRUN_MUTE", "Auto-muted after >=15 FPGA TX underruns in 10s");
                            break;
                        }
                    }
                }
            }
            if (!out_open) break;
        }
    }

    rf_tx_mute();
    t2_tx_pusher_stop(&t2_pusher);
    tx_fpga_disable(d->fpga);
    stop_tx_output(&use_direct_dma, &tx_dma, &wfd, &wpid);
    if (f_ts) fclose(f_ts);
    if (ntsc_iq_buf) free(ntsc_iq_buf);
    return NULL;
}

static void sanitize_callsign(const char* in, char* out, size_t sz) {
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j + 1 < sz && j < 31; ++i) {
        unsigned char c = (unsigned char)in[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '-' || c == '_' || c == ' ') {
            if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 'a' + 'A');
            out[j++] = (char)c;
        }
    }
    while (j > 0 && out[j - 1] == ' ') j--;
    out[j] = '\0';
    if (j == 0) snprintf(out, sz, "TEZUKA");
}

static void sanitize_safe_text(const char* in, char* out, size_t sz) {
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j + 1 < sz; ++i) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0x20 && c <= 0x7E && c != '"' && c != '\\' && c != '<' && c != '>') {
            out[j++] = (char)c;
        }
    }
    while (j > 0 && out[j - 1] == ' ') j--;
    out[j] = '\0';
}

static void save_callsign(const char* cs) {
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "%s\n", cs);
    if (n > 0 && (size_t)n < sizeof(buf)) {
        (void)dvbt_atomic_write_file("/boot/dvbt/tx_callsign.txt", 0644, buf, (size_t)n);
    }
}

static void save_operator_profile(const TxDaemon* d) {
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
                     "{\"configured\":%s,\"name\":\"%s\",\"callsign\":\"%s\",\"locator\":\"%s\"}\n",
                     d->op_configured ? "true" : "false",
                     d->op_name,
                     d->op_configured ? d->callsign : "",
                     d->op_locator);
    if (n > 0 && (size_t)n < sizeof(buf)) {
        (void)dvbt_atomic_write_file("/boot/dvbt/operator.json", 0644, buf, (size_t)n);
    }
}

static int json_get_bool(const char* b, const char* k, int* out);
static int json_get_str(const char* b, const char* k, char* out, size_t len);

static void load_operator_profile(TxDaemon* d) {
    snprintf(d->callsign, sizeof(d->callsign), "TEZUKA");
    d->op_name[0] = '\0';
    d->op_locator[0] = '\0';
    d->op_configured = 0;

    FILE* jf = fopen("/boot/dvbt/operator.json", "r");
    if (jf) {
        char buf[512] = {0};
        size_t n = fread(buf, 1, sizeof(buf) - 1, jf);
        fclose(jf);
        buf[n] = '\0';
        int cfg = 0;
        char nm[64] = "", cs[32] = "", loc[16] = "";
        if (json_get_bool(buf, "configured", &cfg) == 0) d->op_configured = cfg ? 1 : 0;
        if (json_get_str(buf, "name", nm, sizeof(nm)) == 0) sanitize_safe_text(nm, d->op_name, sizeof(d->op_name));
        if (json_get_str(buf, "locator", loc, sizeof(loc)) == 0) sanitize_safe_text(loc, d->op_locator, sizeof(d->op_locator));
        if (json_get_str(buf, "callsign", cs, sizeof(cs)) == 0 && cs[0]) {
            sanitize_callsign(cs, d->callsign, sizeof(d->callsign));
            d->op_configured = 1;
        }
        return;
    }

    FILE* f = fopen("/boot/dvbt/tx_callsign.txt", "r");
    if (!f) return;
    char tmp[64] = {0};
    if (fgets(tmp, sizeof(tmp), f)) {
        size_t n = strlen(tmp);
        while (n > 0 && (tmp[n - 1] == '\n' || tmp[n - 1] == '\r' || tmp[n - 1] == ' ')) tmp[--n] = '\0';
        if (n > 0) {
            sanitize_callsign(tmp, d->callsign, sizeof(d->callsign));
            d->op_configured = 1;
        }
    }
    fclose(f);
}

static void build_operator_json(TxDaemon* d, char* out, size_t sz) {
    pthread_mutex_lock(&d->lock);
    snprintf(out, sz,
             "{\"ok\":true,\"configured\":%s,\"name\":\"%s\",\"callsign\":\"%s\",\"locator\":\"%s\",\"tx_callsign\":\"%s\"}",
             d->op_configured ? "true" : "false",
             d->op_name,
             d->op_configured ? d->callsign : "",
             d->op_locator,
             d->callsign);
    pthread_mutex_unlock(&d->lock);
}

static int json_get_double(const char* b, const char* k, double* out);

static const char* tx_rf_prefs_path(void) {
    return (dvbt_boot_sd_mounted() && access("/boot/dvbt", W_OK) == 0) ? "/boot/dvbt/tx_rf.json" : "/tmp/dvbt_tx_rf.json";
}

static void sanitize_rtmp_key(const char* in, char* out, size_t out_sz) {
    size_t j = 0;
    if (in && out && out_sz > 0) {
        for (size_t i = 0; in[i] && j + 1 < out_sz && j < 32; ++i) {
            unsigned char c = (unsigned char)in[i];
            if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                (c >= '0' && c <= '9') || c == '_' || c == '-') {
                out[j++] = (char)c;
            }
        }
    }
    if (out && out_sz > 0) out[j] = '\0';
}

static void tx_rf_prefs_save(const TxDaemon* d) {
    char buf[768];
    const char* rk = d->rtmp_key;
    int n = snprintf(buf, sizeof(buf),
                     "{\"atten_db\":%.2f,\"iq_gain_db\":%.2f,\"cfr_thresh\":%u,\"cfr_soft\":%s,"
                     "\"dpd_en\":%s,\"dpd_preset\":\"%s\",\"dpd_comp_db\":%.2f,\"dpd_p\":%.2f,\"dpd_pm_deg\":%.1f,"
                     "\"allow_remote_gain\":%s,\"rtmp_key\":\"%s\",\"rf_port\":%d,\"deadman_sec\":%d,\"max_tx_sec\":%d}\n",
                     d->atten_db, d->iq_gain_db, (unsigned)d->cfr_thresh, d->cfr_soft ? "true" : "false",
                     d->dpd_en ? "true" : "false", d->dpd_preset[0] ? d->dpd_preset : "off",
                     d->dpd_comp_db, d->dpd_p > 0.5 ? d->dpd_p : 2.5, d->dpd_pm_deg,
                     d->allow_remote_gain ? "true" : "false", rk,
                     g_tx_rf_port == 2 ? 2 : 1, d->deadman_sec, d->max_tx_sec);
    if (n > 0 && (size_t)n < sizeof(buf)) {
        (void)dvbt_atomic_write_file(tx_rf_prefs_path(), 0600, buf, (size_t)n);
    }
}

static void tx_rf_prefs_load(TxDaemon* d) {
    FILE* f = fopen("/boot/dvbt/tx_rf.json", "r");
    if (!f) f = fopen("/tmp/dvbt_tx_rf.json", "r");
    if (!f) return;
    char buf[768] = {0};
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    double att = d->atten_db, iqg = d->iq_gain_db, cfr_t = (double)d->cfr_thresh;
    double dpd_c = d->dpd_comp_db, dpd_p = d->dpd_p, dpd_pm = d->dpd_pm_deg;
    int rem = d->allow_remote_gain, cfr_s = d->cfr_soft, dpd_e = d->dpd_en;
    char rk[48] = "", dpd_pr[16] = "";
    if (json_get_double(buf, "atten_db", &att) == 0) {
        if (att > 0.0) att = -att;
        if (att < -89.0) att = -89.0;
        d->atten_db = att;
    }
    if (json_get_double(buf, "iq_gain_db", &iqg) == 0) {
        if (iqg < -12.0) iqg = -12.0;
        if (iqg > 20.0)  iqg = 20.0;
        d->iq_gain_db  = iqg;
        d->tx_gain_q12 = iq_gain_db_to_q12(iqg);
    }
    if (json_get_double(buf, "cfr_thresh", &cfr_t) == 0 && isfinite(cfr_t)) {
        if (cfr_t < 0.0) cfr_t = 0.0;
        if (cfr_t > 32767.0) cfr_t = 32767.0;
        d->cfr_thresh = (uint16_t)(cfr_t + 0.5);
    }
    if (json_get_bool(buf, "cfr_soft", &cfr_s) == 0) {
        d->cfr_soft = cfr_s ? 1 : 0;
    }
    if (json_get_bool(buf, "dpd_en", &dpd_e) == 0) d->dpd_en = dpd_e ? 1 : 0;
    if (json_get_str(buf, "dpd_preset", dpd_pr, sizeof(dpd_pr)) == 0 && dpd_pr[0]) {
        snprintf(d->dpd_preset, sizeof(d->dpd_preset), "%s", dpd_pr);
    }
    if (json_get_double(buf, "dpd_comp_db", &dpd_c) == 0 && isfinite(dpd_c)) d->dpd_comp_db = dpd_c;
    if (json_get_double(buf, "dpd_p", &dpd_p) == 0 && isfinite(dpd_p) && dpd_p >= 1.2) d->dpd_p = dpd_p;
    if (json_get_double(buf, "dpd_pm_deg", &dpd_pm) == 0 && isfinite(dpd_pm)) d->dpd_pm_deg = dpd_pm;
    if (json_get_bool(buf, "allow_remote_gain", &rem) == 0) {
        d->allow_remote_gain = rem ? 1 : 0;
    }
    if (json_get_str(buf, "rtmp_key", rk, sizeof(rk)) == 0 && rk[0]) {
        sanitize_rtmp_key(rk, d->rtmp_key, sizeof(d->rtmp_key));
    }
    double port_d = 0.0;
    if (json_get_double(buf, "rf_port", &port_d) == 0 && (port_d == 1.0 || port_d == 2.0)) {
        g_tx_rf_port = (int)port_d;
    }
    double dm = 0.0;
    if (json_get_double(buf, "deadman_sec", &dm) == 0) {
        int idm = (int)(dm + 0.5);
        if (idm == 0 || (idm >= 5 && idm <= 180)) d->deadman_sec = idm;
    }
    double tot = 0.0;
    if (json_get_double(buf, "max_tx_sec", &tot) == 0) {
        int itot = (int)(tot + 0.5);
        if (itot == 0 || (itot >= 10 && itot <= 3600)) d->max_tx_sec = itot;
    }
}

// ============================================================================
// Persistent RX & TX Frequency Preset Pills (/boot/dvbt/presets.json)
// Shared across RX, TX, Browser Webcam, and desktop dvbt-cam apps.
// ============================================================================
#define DVBT_MAX_PRESETS 24
typedef struct {
    char   label[48];
    double freq_mhz;
    double bw_mhz;
    char   fec_rate[8];
    int    gi_sel;
    char   modulation[12];
    char   standard[12];
} DvbtPreset;

static DvbtPreset g_rx_presets[DVBT_MAX_PRESETS];
static int        g_rx_preset_cnt = 0;
static DvbtPreset g_tx_presets[DVBT_MAX_PRESETS];
static int        g_tx_preset_cnt = 0;

static const char* presets_store_path(void) {
    struct stat st;
    if (stat("/boot/dvbt", &st) == 0 && S_ISDIR(st.st_mode)) return "/boot/dvbt/presets.json";
    return "/tmp/dvbt_presets.json";
}

static int presets_parse_array(const char* body, const char* key, DvbtPreset* dst, int* out_cnt) {
    if (!body || !key || !dst || !out_cnt) return 0;
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(body, pat);
    if (!p) return 0;
    p = strchr(p + strlen(pat), ':');
    if (!p) return 0;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != '[') return 0;
    p++;

    int cnt = 0;
    while (*p && cnt < DVBT_MAX_PRESETS) {
        while (*p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ',')) p++;
        if (*p == ']' || *p == '\0') break;
        if (*p != '{') break;
        const char* obj_start = p;
        int depth = 0, in_str = 0, esc = 0;
        while (*p) {
            char c = *p++;
            if (in_str) {
                if (esc) { esc = 0; }
                else if (c == '\\') { esc = 1; }
                else if (c == '"') { in_str = 0; }
            } else {
                if (c == '"') in_str = 1;
                else if (c == '{') depth++;
                else if (c == '}') { depth--; if (depth == 0) break; }
            }
        }
        size_t olen = (size_t)(p - obj_start);
        if (olen < 2 || olen >= 512) continue;
        char obuf[512];
        memcpy(obuf, obj_start, olen);
        obuf[olen] = '\0';

        double fm = 0.0;
        if (json_get_double(obuf, "freq_mhz", &fm) != 0 || !isfinite(fm) || fm < 70.0 || fm > 6000.0) continue;

        DvbtPreset pr;
        memset(&pr, 0, sizeof(pr));
        pr.freq_mhz = fm;

        double bw = 2.0;
        if (json_get_double(obuf, "bw_mhz", &bw) == 0 && isfinite(bw) && bw >= 0.2 && bw <= 8.0) pr.bw_mhz = normalize_bw_mhz(bw);
        else pr.bw_mhz = (strcmp(key, "rx") == 0) ? 6.0 : 2.0;

        char fec_raw[16] = "";
        if (json_get_str(obuf, "fec_rate", fec_raw, sizeof(fec_raw)) == 0 && fec_raw[0]) {
            if (strcmp(fec_raw, "3/5") == 0) {
                snprintf(pr.fec_rate, sizeof(pr.fec_rate), "3/5");
            } else if (strcmp(fec_raw, "4/5") == 0) {
                snprintf(pr.fec_rate, sizeof(pr.fec_rate), "4/5");
            } else {
                int fc = parse_fec_code(fec_raw, (strcmp(key, "rx") == 0) ? DVBT_FEC_12 : DVBT_FEC_23);
                snprintf(pr.fec_rate, sizeof(pr.fec_rate), "%s", fec_code_to_str(fc));
            }
        } else {
            snprintf(pr.fec_rate, sizeof(pr.fec_rate), "%s", (strcmp(key, "rx") == 0) ? "1/2" : "2/3");
        }

        double gi_d = 0.0;
        if (json_get_double(obuf, "gi_sel", &gi_d) == 0 && isfinite(gi_d)) {
            int gv = (int)gi_d;
            pr.gi_sel = (gv >= 0 && gv <= 6) ? gv : 0;
        } else {
            pr.gi_sel = 0;
        }

        char mod_raw[16] = "";
        if (json_get_str(obuf, "modulation", mod_raw, sizeof(mod_raw)) == 0 && mod_raw[0]) {
            if (strcasecmp(mod_raw, "256QAM") == 0 || strcasecmp(mod_raw, "256-QAM") == 0 || strcmp(mod_raw, "3") == 0) {
                snprintf(pr.modulation, sizeof(pr.modulation), "256QAM");
            } else {
                int mc = parse_mod_code(mod_raw, DVBT_MOD_QPSK);
                snprintf(pr.modulation, sizeof(pr.modulation), "%s", mod_code_to_str(mc));
            }
        } else {
            snprintf(pr.modulation, sizeof(pr.modulation), "QPSK");
        }

        char std_raw[16] = "";
        if (json_get_str(obuf, "standard", std_raw, sizeof(std_raw)) == 0 && strcasecmp(std_raw, "dvbt2") == 0) {
            snprintf(pr.standard, sizeof(pr.standard), "dvbt2");
        } else if (strcmp(pr.modulation, "256QAM") == 0 || strcmp(pr.fec_rate, "3/5") == 0 || strcmp(pr.fec_rate, "4/5") == 0 || pr.gi_sel > 3) {
            snprintf(pr.standard, sizeof(pr.standard), "dvbt2");
        } else {
            snprintf(pr.standard, sizeof(pr.standard), "dvbt");
        }

        char lbl_raw[64] = "";
        if (json_get_str(obuf, "label", lbl_raw, sizeof(lbl_raw)) == 0 && lbl_raw[0]) {
            sanitize_safe_text(lbl_raw, pr.label, sizeof(pr.label));
        }
        if (!pr.label[0]) {
            snprintf(pr.label, sizeof(pr.label), "%.2f MHz", pr.freq_mhz);
        }
        dst[cnt++] = pr;
    }
    *out_cnt = cnt;
    return 1;
}

static size_t presets_build_json_locked(char* out, size_t sz) {
    size_t pos = (size_t)snprintf(out, sz, "{\"ok\":true,\"rx\":[");
    for (int i = 0; i < g_rx_preset_cnt && pos + 200 < sz; ++i) {
        const DvbtPreset* p = &g_rx_presets[i];
        pos += (size_t)snprintf(out + pos, sz - pos,
                                "%s{\"label\":\"%s\",\"freq_mhz\":%.3f,\"bw_mhz\":%.3g,\"fec_rate\":\"%s\",\"gi_sel\":%d}",
                                (i > 0) ? "," : "", p->label, p->freq_mhz, p->bw_mhz, p->fec_rate, p->gi_sel);
    }
    pos += (size_t)snprintf(out + pos, sz - pos, "],\"tx\":[");
    for (int i = 0; i < g_tx_preset_cnt && pos + 240 < sz; ++i) {
        const DvbtPreset* p = &g_tx_presets[i];
        pos += (size_t)snprintf(out + pos, sz - pos,
                                "%s{\"label\":\"%s\",\"freq_mhz\":%.3f,\"bw_mhz\":%.3g,\"fec_rate\":\"%s\",\"gi_sel\":%d,\"modulation\":\"%s\",\"standard\":\"%s\"}",
                                (i > 0) ? "," : "", p->label, p->freq_mhz, p->bw_mhz, p->fec_rate, p->gi_sel,
                                p->modulation[0] ? p->modulation : "QPSK",
                                p->standard[0] ? p->standard : "dvbt");
    }
    pos += (size_t)snprintf(out + pos, sz - pos, "]}");
    return pos;
}

static void presets_save_locked(void) {
    char* buf = (char*)malloc(16384);
    if (!buf) return;
    size_t n = presets_build_json_locked(buf, 16384);
    if (n > 0 && n + 1 < 16384) {
        buf[n++] = '\n';
        buf[n] = '\0';
        (void)dvbt_atomic_write_file(presets_store_path(), 0644, buf, n);
    }
    free(buf);
}

static void presets_load(void) {
    FILE* f = fopen("/boot/dvbt/presets.json", "r");
    if (!f) f = fopen("/tmp/dvbt_presets.json", "r");
    if (!f) return;
    char* buf = (char*)malloc(16384);
    if (!buf) { fclose(f); return; }
    size_t n = fread(buf, 1, 16383, f);
    fclose(f);
    buf[n] = '\0';
    pthread_mutex_lock(&g_tx.lock);
    (void)presets_parse_array(buf, "rx", g_rx_presets, &g_rx_preset_cnt);
    (void)presets_parse_array(buf, "tx", g_tx_presets, &g_tx_preset_cnt);
    pthread_mutex_unlock(&g_tx.lock);
    free(buf);
}

// ============================================================================
// Pure-C Static-Safe DNS A-Record Lookup + RFC 4330 SNTP Client (Port 123)
// Avoids glibc NSS getaddrinfo() issues in static ARM binaries!
// ============================================================================
static int validate_ntp_server(const char* in, char* out, size_t out_sz) {
    if (!in || !out || out_sz < 4) return 0;
    size_t j = 0;
    int has_alnum = 0;
    for (size_t i = 0; in[i]; ++i) {
        unsigned char c = (unsigned char)in[i];
        if (c == ' ' || c == '\t') continue;
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
            has_alnum = 1;
        } else if (c != '.' && c != '-') {
            return 0;
        }
        if (j + 1 >= out_sz || j >= 92) return 0;
        out[j++] = (char)c;
    }
    out[j] = '\0';
    return (j >= 3 && has_alnum && out[0] != '-' && out[0] != '.' && out[j - 1] != '-') ? 1 : 0;
}

static void ntp_config_load(TxDaemon* d) {
    d->ntp_enabled = 1;
    snprintf(d->ntp_server, sizeof(d->ntp_server), "pool.ntp.org");
    d->ntp_synced = (time(NULL) >= 1700000000L) ? 1 : 0;
    d->ntp_last_sync = 0;
    snprintf(d->ntp_status, sizeof(d->ntp_status), "%s", d->ntp_synced ? "System clock valid" : "Waiting for NTP sync");

    FILE* f = fopen(dvbt_ntp_file_path(), "r");
    if (!f) return;
    char buf[512] = {0};
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    int en = 1;
    char srv[96] = "", clean[96] = "";
    if (dvbt_auth_jbool(buf, "enabled", &en) == 0) d->ntp_enabled = en ? 1 : 0;
    if (dvbt_auth_jstr(buf, "server", srv, sizeof(srv)) == 0 && validate_ntp_server(srv, clean, sizeof(clean))) {
        snprintf(d->ntp_server, sizeof(d->ntp_server), "%s", clean);
    }
}

static int ntp_config_save(int enabled, const char* server) {
    char buf[192];
    int n = snprintf(buf, sizeof(buf), "{\"enabled\":%s,\"server\":\"%s\"}\n", enabled ? "true" : "false", server);
    if (n <= 0 || (size_t)n >= sizeof(buf)) return -1;
    return dvbt_atomic_write_file(dvbt_ntp_file_path(), 0644, buf, (size_t)n);
}

static int dns_resolve_ipv4_single(const char* dns_ip, const char* host, struct in_addr* out_addr) {
    uint8_t q[512];
    memset(q, 0, sizeof(q));
    uint16_t txid = (uint16_t)((time(NULL) ^ getpid() ^ 0x5A3CU) & 0xFFFFU);
    q[0] = (uint8_t)(txid >> 8); q[1] = (uint8_t)(txid & 0xFF);
    q[2] = 0x01; q[3] = 0x00;
    q[4] = 0x00; q[5] = 0x01;
    size_t pos = 12;
    const char* p = host;
    while (*p) {
        const char* dot = strchr(p, '.');
        size_t lab = dot ? (size_t)(dot - p) : strlen(p);
        if (lab == 0 || lab > 63 || pos + lab + 6 >= sizeof(q)) return -1;
        q[pos++] = (uint8_t)lab;
        memcpy(q + pos, p, lab);
        pos += lab;
        p = dot ? (dot + 1) : (p + lab);
    }
    q[pos++] = 0x00;
    q[pos++] = 0x00; q[pos++] = 0x01;
    q[pos++] = 0x00; q[pos++] = 0x01;

    int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (s < 0) return -1;
    struct timeval tv = {2, 0};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_in da = {0};
    da.sin_family = AF_INET;
    da.sin_port = htons(53);
    if (inet_pton(AF_INET, dns_ip, &da.sin_addr) != 1) { close(s); return -1; }
    if (sendto(s, q, pos, 0, (struct sockaddr*)&da, sizeof(da)) < 0) { close(s); return -1; }

    uint8_t resp[512];
    ssize_t rn = recvfrom(s, resp, sizeof(resp), 0, NULL, NULL);
    close(s);
    if (rn < 12 || resp[0] != q[0] || resp[1] != q[1]) return -1;
    uint16_t ancount = (uint16_t)((resp[6] << 8) | resp[7]);
    if (ancount == 0) return -1;

    size_t off = 12;
    while (off < (size_t)rn && resp[off] != 0) {
        if ((resp[off] & 0xC0) == 0xC0) { off += 2; goto q_done; }
        off += 1 + resp[off];
    }
    if (off >= (size_t)rn) return -1;
    off++;
q_done:
    off += 4;

    for (uint16_t i = 0; i < ancount && off + 10 <= (size_t)rn; ++i) {
        while (off < (size_t)rn && resp[off] != 0) {
            if ((resp[off] & 0xC0) == 0xC0) { off += 2; goto name_done; }
            off += 1 + resp[off];
        }
        if (off < (size_t)rn) off++;
name_done:
        if (off + 10 > (size_t)rn) break;
        uint16_t rtype  = (uint16_t)((resp[off] << 8) | resp[off + 1]);
        uint16_t rclass = (uint16_t)((resp[off + 2] << 8) | resp[off + 3]);
        uint16_t rdlen  = (uint16_t)((resp[off + 8] << 8) | resp[off + 9]);
        off += 10;
        if (off + rdlen > (size_t)rn) break;
        if (rtype == 1 && rclass == 1 && rdlen == 4) {
            memcpy(&out_addr->s_addr, resp + off, 4);
            return 0;
        }
        off += rdlen;
    }
    return -1;
}

static void get_dns_and_gw_info(char* dns_out, size_t dns_sz, char* gw_out, size_t gw_sz, int* has_gw) {
    dns_out[0] = '\0';
    gw_out[0] = '\0';
    *has_gw = 0;
    FILE* f = fopen("/etc/resolv.conf", "r");
    if (f) {
        char line[160];
        size_t pos = 0;
        while (fgets(line, sizeof(line), f)) {
            char ip[48] = "";
            if (sscanf(line, "nameserver %47s", ip) == 1) {
                struct in_addr tmp;
                if (inet_pton(AF_INET, ip, &tmp) == 1) {
                    pos += (size_t)snprintf(dns_out + pos, dns_sz - pos, "%s%s", pos ? ", " : "", ip);
                    if (pos + 2 >= dns_sz) break;
                }
            }
        }
        fclose(f);
    }
    FILE* rf = fopen("/proc/net/route", "r");
    if (rf) {
        char line[256];
        if (fgets(line, sizeof(line), rf)) {
            while (fgets(line, sizeof(line), rf)) {
                char iface[32];
                unsigned long dest = 1, gw = 0;
                if (sscanf(line, "%31s %lx %lx", iface, &dest, &gw) == 3 && dest == 0 && gw != 0) {
                    struct in_addr ga;
                    ga.s_addr = (in_addr_t)gw;
                    inet_ntop(AF_INET, &ga, gw_out, (socklen_t)gw_sz);
                    *has_gw = 1;
                    break;
                }
            }
        }
        fclose(rf);
    }
}

static int resolve_host_ipv4(const char* host, struct in_addr* out_addr) {
    if (inet_pton(AF_INET, host, out_addr) == 1) return 0;
    char ns_list[6][48];
    int ns_cnt = 0;
    FILE* f = fopen("/etc/resolv.conf", "r");
    if (f) {
        char line[160];
        while (fgets(line, sizeof(line), f) && ns_cnt < 3) {
            char ip[48] = "";
            if (sscanf(line, "nameserver %47s", ip) == 1) {
                struct in_addr tmp;
                if (inet_pton(AF_INET, ip, &tmp) == 1) {
                    snprintf(ns_list[ns_cnt++], sizeof(ns_list[0]), "%s", ip);
                }
            }
        }
        fclose(f);
    }
    // Always append public DNS fallbacks in case /etc/resolv.conf is empty or points to an unreachable server
    const char* fallbacks[2] = {"1.1.1.1", "8.8.8.8"};
    for (int j = 0; j < 2 && ns_cnt < 6; ++j) {
        int dup = 0;
        for (int i = 0; i < ns_cnt; ++i) if (strcmp(ns_list[i], fallbacks[j]) == 0) dup = 1;
        if (!dup) snprintf(ns_list[ns_cnt++], sizeof(ns_list[0]), "%s", fallbacks[j]);
    }
    for (int i = 0; i < ns_cnt; ++i) {
        if (dns_resolve_ipv4_single(ns_list[i], host, out_addr) == 0) return 0;
    }
    return -1;
}

static int sntp_apply_epoch(TxDaemon* d, time_t unix_sec, long unix_nsec, const char* source_label) {
    time_t before = time(NULL);
    struct timespec ts = {.tv_sec = unix_sec, .tv_nsec = unix_nsec};
    int set_rc = clock_settime(CLOCK_REALTIME, &ts);
    int set_err = errno;
    if (set_rc == 0) {
        long long delta = (long long)unix_sec - (long long)before;
        if (delta > 86400LL) dvbt_auth_sessions_shift_from_epoch(delta);
    }
    pthread_mutex_lock(&d->lock);
    d->ntp_synced = (set_rc == 0 || time(NULL) >= 1700000000L) ? 1 : 0;
    d->ntp_last_sync = (long long)unix_sec;
    if (set_rc == 0) {
        snprintf(d->ntp_status, sizeof(d->ntp_status), "Synced with %.96s", source_label);
    } else if (set_err == EPERM) {
        snprintf(d->ntp_status, sizeof(d->ntp_status), "Reached %.72s — clock unchanged", source_label);
    } else {
        snprintf(d->ntp_status, sizeof(d->ntp_status), "Clock set failed (%d)", set_err);
    }
    pthread_mutex_unlock(&d->lock);
    return (set_rc == 0 || set_err == EPERM) ? 0 : -1;
}

static int sntp_query_ip(TxDaemon* d, struct in_addr dst_ip, const char* label, char* err_out, size_t err_sz) {
    int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (s < 0) {
        if (err_out) snprintf(err_out, err_sz, "UDP socket error");
        return -1;
    }
    struct timeval tv = {2, 0};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    uint8_t pkt[48];
    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x23;

    struct sockaddr_in sa = {0};
    sa.sin_family = AF_INET;
    sa.sin_port = htons(123);
    sa.sin_addr = dst_ip;
    if (sendto(s, pkt, sizeof(pkt), 0, (struct sockaddr*)&sa, sizeof(sa)) != (ssize_t)sizeof(pkt)) {
        close(s);
        if (err_out) snprintf(err_out, err_sz, "No route to %.64s:123", label);
        return -1;
    }
    uint8_t resp[48];
    ssize_t rn = recvfrom(s, resp, sizeof(resp), 0, NULL, NULL);
    close(s);
    if (rn < 48) {
        if (err_out) snprintf(err_out, err_sz, "No NTP response from %.64s", label);
        return -1;
    }
    uint8_t mode = resp[0] & 0x07;
    uint8_t stratum = resp[1];
    if ((mode != 4 && mode != 5) || stratum == 0 || stratum > 15) {
        if (err_out) snprintf(err_out, err_sz, "Invalid NTP reply from %.64s", label);
        return -1;
    }
    uint32_t tx_sec = ((uint32_t)resp[40] << 24) | ((uint32_t)resp[41] << 16) |
                      ((uint32_t)resp[42] << 8)  |  (uint32_t)resp[43];
    uint32_t tx_frc = ((uint32_t)resp[44] << 24) | ((uint32_t)resp[45] << 16) |
                      ((uint32_t)resp[46] << 8)  |  (uint32_t)resp[47];
    const uint32_t NTP_EPOCH_DELTA = 2208988800U;
    if (tx_sec < NTP_EPOCH_DELTA + 1700000000U) {
        if (err_out) snprintf(err_out, err_sz, "Out-of-range NTP timestamp from %.64s", label);
        return -1;
    }
    time_t unix_sec = (time_t)(tx_sec - NTP_EPOCH_DELTA);
    long unix_nsec = (long)(((uint64_t)tx_frc * 1000000000ULL) >> 32);

    char ip_str[48] = "", src_lbl[112];
    inet_ntop(AF_INET, &dst_ip, ip_str, sizeof(ip_str));
    snprintf(src_lbl, sizeof(src_lbl), "%.60s (%.40s)", label, ip_str);
    return sntp_apply_epoch(d, unix_sec, unix_nsec, src_lbl);
}

static int sntp_sync_once(TxDaemon* d, const char* server, char* err_out, size_t err_sz) {
    if (err_out && err_sz > 0) err_out[0] = '\0';
    struct in_addr dst_ip;
    int resolved = (resolve_host_ipv4(server, &dst_ip) == 0);
    if (resolved) {
        if (sntp_query_ip(d, dst_ip, server, err_out, err_sz) == 0) return 0;
    } else if (err_out) {
        snprintf(err_out, err_sz, "DNS lookup failed for %.64s", server);
    }

    // Direct IPv4 anycast NTP fallbacks (works with zero DNS when using default pool.ntp.org or DNS failure)
    if (strcasecmp(server, "pool.ntp.org") == 0 || !resolved) {
        static const char* fallback_ips[4] = {
            "162.159.200.1",   // Cloudflare anycast NTP
            "216.239.35.0",    // Google Public NTP
            "162.159.200.123", // Cloudflare anycast NTP 2
            "129.6.15.28"      // NIST NTP
        };
        for (int i = 0; i < 4; ++i) {
            struct in_addr fb_ip;
            if (inet_pton(AF_INET, fallback_ips[i], &fb_ip) == 1) {
                char fb_err[128] = "";
                if (sntp_query_ip(d, fb_ip, fallback_ips[i], fb_err, sizeof(fb_err)) == 0) return 0;
            }
        }
        char dns_s[96], gw_s[48];
        int has_gw = 0;
        get_dns_and_gw_info(dns_s, sizeof(dns_s), gw_s, sizeof(gw_s), &has_gw);
        if (!has_gw && err_out) {
            snprintf(err_out, err_sz, "No default gateway on SDR — use LAN NTP IP or Sync from Browser");
        } else if (err_out) {
            snprintf(err_out, err_sz, "NTP unreachable (UDP 123 blocked or offline) — try LAN NTP IP or Sync from Browser");
        }
    }
    return -1;
}

static void* ntp_sync_thread(void* arg) {
    TxDaemon* d = (TxDaemon*)arg;
    for (int i = 0; i < 15 && !g_stop; ++i) {
        struct timespec sl = {0, 100000000L};
        nanosleep(&sl, NULL);
    }
    while (!g_stop) {
        int en = 0;
        char srv[96] = "";
        pthread_mutex_lock(&d->lock);
        en = d->ntp_enabled;
        snprintf(srv, sizeof(srv), "%s", d->ntp_server);
        pthread_mutex_unlock(&d->lock);

        int wait_sec = 21600;
        if (en && srv[0]) {
            char err[128] = "";
            if (sntp_sync_once(d, srv, err, sizeof(err)) == 0) {
                char dt[128];
                snprintf(dt, sizeof(dt), "Time synced with %.80s", srv);
                dvbt_access_log("system", "ntp", "system", "NTP_SYNC", dt);
                fprintf(stderr, "[ntp] %s\n", d->ntp_status);
            } else {
                pthread_mutex_lock(&d->lock);
                snprintf(d->ntp_status, sizeof(d->ntp_status), "%s", err[0] ? err : "NTP sync failed");
                pthread_mutex_unlock(&d->lock);
                wait_sec = (time(NULL) < 1700000000L) ? 15 : 300;
            }
        } else {
            wait_sec = 30;
        }
        for (int s = 0; s < wait_sec && !g_stop; ++s) {
            struct timespec sl = {1, 0};
            nanosleep(&sl, NULL);
        }
    }
    return NULL;
}

static void build_ntp_json(TxDaemon* d, char* out, size_t sz) {
    char dns_s[96], gw_s[48];
    int has_gw = 0;
    get_dns_and_gw_info(dns_s, sizeof(dns_s), gw_s, sizeof(gw_s), &has_gw);
    pthread_mutex_lock(&d->lock);
    int en = d->ntp_enabled;
    int synced = d->ntp_synced || (time(NULL) >= 1700000000L);
    long long last_s = d->ntp_last_sync;
    char srv[96], st[128];
    snprintf(srv, sizeof(srv), "%s", d->ntp_server);
    snprintf(st, sizeof(st), "%s", d->ntp_status);
    pthread_mutex_unlock(&d->lock);
    snprintf(out, sz,
             "{\"ok\":true,\"enabled\":%s,\"server\":\"%s\",\"synced\":%s,"
             "\"last_sync\":%lld,\"device_time\":%lld,\"status\":\"%s\","
             "\"dns_servers\":\"%s\",\"has_gateway\":%s,\"gateway\":\"%s\"}",
             en ? "true" : "false", srv, synced ? "true" : "false",
             last_s, (long long)time(NULL), st,
             dns_s, has_gw ? "true" : "false", gw_s);
}

// Lightweight zero-transcode CBR RTMP (:1935) -> local TCP (:9002) MPEG-TS remux supervisor
static void* rtmp_remux_thread(void* arg) {
    TxDaemon* d = (TxDaemon*)arg;
    const char* bin = NULL;
    if (access("/usr/bin/ffmpeg_remux", X_OK) == 0) bin = "/usr/bin/ffmpeg_remux";
    else if (access("/boot/dvbt/ffmpeg_remux", X_OK) == 0) bin = "/boot/dvbt/ffmpeg_remux";
    if (!bin) {
        fprintf(stderr, "[rtmp] ffmpeg_remux not found; RTMP :1935 listener disabled (UDP :%d / TCP :%d active)\n",
                d->udp_port, d->tcp_port);
        return NULL;
    }

    char rtmp_url[160], tcp_url[128], cur_key[48];
    snprintf(tcp_url, sizeof(tcp_url), "tcp://127.0.0.1:%d", d->tcp_port);

    pthread_mutex_lock(&d->lock);
    d->rtmp_ready = 1;
    if (!d->rtmp_key[0]) {
        dvbt_stream_key_generate(d->rtmp_key, sizeof(d->rtmp_key));
        d->rtmp_key_generated = 1;
        tx_rf_prefs_save(d);
    }
    snprintf(cur_key, sizeof(cur_key), "%s", d->rtmp_key);
    pthread_mutex_unlock(&d->lock);
    fprintf(stderr, "[rtmp] Onboard zero-transcode CBR RTMP remuxer listening on rtmp://0.0.0.0:%d/live/<key> -> %s\n",
            d->rtmp_port, tcp_url);

    while (!g_stop) {
        pthread_mutex_lock(&d->lock);
        int disarmed = d->sdr_disarmed;
        int cur_mux = tx_active_muxrate_bps_locked(d);
        snprintf(cur_key, sizeof(cur_key), "%s", d->rtmp_key);
        d->rtmp_ready = disarmed ? 0 : 1;
        pthread_mutex_unlock(&d->lock);
        if (disarmed) {
            struct timespec slp = {0, 100000000L}; // 100 ms idle while SDR disarmed
            nanosleep(&slp, NULL);
            continue;
        }
        snprintf(rtmp_url, sizeof(rtmp_url), "rtmp://0.0.0.0:%d/live/%s", d->rtmp_port, cur_key);
        int cur_mux_mode = g_mux.enabled;
        char mux_str[32];
        snprintf(mux_str, sizeof(mux_str), "%d", cur_mux);

        pid_t pid = fork();
        if (pid == 0) {
            int dn = open("/dev/null", O_RDONLY);
            if (dn >= 0) { dup2(dn, STDIN_FILENO); close(dn); }
            int dnw = open("/dev/null", O_WRONLY);
            if (dnw >= 0) { dup2(dnw, STDOUT_FILENO); dup2(dnw, STDERR_FILENO); close(dnw); }
            execl(bin, "ffmpeg_remux",
                  "-hide_banner", "-nostats", "-loglevel", "error",
                  "-listen", "1", "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
                  "-probesize", "131072", "-analyzeduration", "200000",
                  "-i", rtmp_url,
                  "-map", "0:v:0", "-map", "0:a:0?",
                  "-c:v", "copy", "-c:a", "copy",
                  "-bsf:v", "h264_mp4toannexb,h264_metadata=aud=insert:tick_rate=60000/1001:fixed_frame_rate_flag=1",
                  "-flush_packets", "1", "-muxdelay", "0.35", "-muxpreload", "0.35", "-max_interleave_delta", "200000",
                  "-f", "mpegts", "-mpegts_flags", "+resend_headers",
                  "-mpegts_transport_stream_id", "435",
                  "-mpegts_original_network_id", "435",
                  "-mpegts_service_id", "435",
                  "-mpegts_pmt_start_pid", "0x0640",
                  "-mpegts_start_pid", "0x0641",
                  // mux mode: VBR (the multiplexer schedules the channel; CBR null padding would fill it)
                  cur_mux_mode ? "-pcr_period" : "-muxrate", cur_mux_mode ? "20" : mux_str,
                  "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
                  tcp_url, (char*)NULL);
            _exit(127);
        }
        if (pid > 0) {
            pthread_mutex_lock(&d->lock);
            d->rtmp_pid = pid;
            pthread_mutex_unlock(&d->lock);
            int st = 0;
            while (!g_stop) {
                pid_t r = waitpid(pid, &st, WNOHANG);
                if (r == pid || r < 0) break;
                pthread_mutex_lock(&d->lock);
                int disarmed_now = d->sdr_disarmed;
                int want_mux = tx_active_muxrate_bps_locked(d);
                int key_changed = (strcmp(cur_key, d->rtmp_key) != 0);
                pthread_mutex_unlock(&d->lock);
                if (disarmed_now || want_mux != cur_mux || key_changed || g_mux.enabled != cur_mux_mode) {
                    kill(pid, SIGTERM);
                    waitpid(pid, &st, 0);
                    break;
                }
                struct timespec slp = {0, 100000000L}; // 100 ms
                nanosleep(&slp, NULL);
            }
            if (g_stop) {
                kill(pid, SIGTERM);
                waitpid(pid, &st, 0);
            }
            pthread_mutex_lock(&d->lock);
            d->rtmp_pid = -1;
            pthread_mutex_unlock(&d->lock);
        }
        if (!g_stop) {
            struct timespec slp = {0, 200000000L}; // 200 ms before re-arming RTMP listener
            nanosleep(&slp, NULL);
        }
    }
    return NULL;
}

// ============================================================================
// Lightweight HTTP Control Server on :8089 (Standalone Onboard TX Web UI)
// ============================================================================
static void send_all_fd(int fd, const void* buf, size_t len) {
    const uint8_t* p = (const uint8_t*)buf;
    while (len > 0) {
        ssize_t n = send(fd, p, len, MSG_NOSIGNAL);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            break;
        }
        p += n; len -= (size_t)n;
    }
}

static void send_all(DvbtConn* c, const void* buf, size_t len) {
    (void)dvbt_conn_send_all(c, buf, len);
}

static int json_get_double(const char* b, const char* k, double* out) {
    char pat[64]; snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat); if (!p) return -1;
    p = strchr(p + strlen(pat), ':'); if (!p) return -1;
    *out = strtod(p + 1, NULL); return 0;
}

static int json_get_bool(const char* b, const char* k, int* out) {
    char pat[64]; snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat); if (!p) return -1;
    p = strchr(p + strlen(pat), ':'); if (!p) return -1;
    while (*p == ':' || *p == ' ') p++;
    if (strncmp(p, "true", 4) == 0 || *p == '1') { *out = 1; return 0; }
    if (strncmp(p, "false", 5) == 0 || *p == '0') { *out = 0; return 0; }
    return -1;
}

static int json_get_str(const char* b, const char* k, char* out, size_t len) {
    char pat[64]; snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat); if (!p) return -1;
    p = strchr(p + strlen(pat), ':'); if (!p) return -1;
    p = strchr(p, '"'); if (!p) return -1; p++;
    const char* q = strchr(p, '"'); if (!q) return -1;
    size_t n = (size_t)(q - p); if (n >= len) n = len - 1;
    memcpy(out, p, n); out[n] = '\0'; return 0;
}

// Like json_get_str, but finds the real closing quote and decodes the JSON escapes (\" \\ \/ \b \f \n \r
// \t, \uXXXX: ASCII kept, anything else becomes '?'). Control characters are dropped. Used for free text.
static int json_get_str_dec(const char* b, const char* k, char* out, size_t len) {
    char pat[64]; snprintf(pat, sizeof(pat), "\"%s\"", k);
    const char* p = strstr(b, pat); if (!p) return -1;
    p = strchr(p + strlen(pat), ':'); if (!p) return -1;
    p = strchr(p, '"'); if (!p) return -1; p++;
    size_t o = 0;
    for (; *p && *p != '"'; ++p) {
        char c = *p;
        if (c == '\\') {
            ++p;
            switch (*p) {
            case '"': c = '"'; break;   case '\\': c = '\\'; break; case '/': c = '/'; break;
            case 'b': case 'f': case 'n': case 'r': case 't': c = ' '; break;
            case 'u': {
                unsigned v = 0; int ok = 1;
                for (int i = 1; i <= 4; ++i) {
                    char h = p[i];
                    if (h >= '0' && h <= '9') v = v * 16 + (unsigned)(h - '0');
                    else if (h >= 'a' && h <= 'f') v = v * 16 + (unsigned)(h - 'a' + 10);
                    else if (h >= 'A' && h <= 'F') v = v * 16 + (unsigned)(h - 'A' + 10);
                    else { ok = 0; break; }
                }
                if (!ok) return -1;
                p += 4;
                c = (v >= 0x20 && v < 0x7F) ? (char)v : '?';
                break;
            }
            default: return -1;
            }
        }
        if ((unsigned char)c < 0x20) continue;
        if (o + 1 < len) out[o++] = c;
    }
    if (*p != '"') return -1;
    out[o] = '\0';
    return 0;
}


// ============================================================================
// Repeater multiplexer: configuration, persistence and extra-source ingest
// ============================================================================
// Flat JSON keys (POST /api/mux/config merges only the keys it gets):
//   enabled, default_service (0..3), default_audio, network_name,
//   s<i>_enabled, s<i>_port (UDP, sources 1..3), s<i>_name, s<i>_provider, s<i>_lcn, s<i>_cap_kbps,
//   s<i>_lang, s<i>_label (first audio), s<i>_event, s<i>_event_text
static void mux_defaults(Mux* m) {
    m->n_src = MUX_MAX_SRC;
    m->enabled = 0;
    m->default_src = 0;
    m->default_audio = 0;
    for (int i = 0; i < MUX_MAX_SRC; ++i) {
        MuxSource* s = &m->src[i];
        s->enabled = (i <= 1);
        snprintf(s->kind, sizeof(s->kind), "%s", i == 0 ? "main" : "udp");
        s->port = (i == 0) ? 0 : 5001 + i;              // 5002, 5003, 5004
        s->cap_kbps = (i == 0) ? 0 : 800;
        snprintf(s->audio_lang[0], sizeof(s->audio_lang[0]), "eng");
        snprintf(s->audio_label[0], sizeof(s->audio_label[0]), "%s", i == 0 ? "RTMP" : (i == 1 ? "IAX" : ""));
    }
}

static void mux_config_apply(Mux* m, const char* b) {
    int iv;
    double dv;
    char sv[96], key[32];
    pthread_mutex_lock(&m->lock);
    if (json_get_bool(b, "enabled", &iv) == 0) m->enabled = iv;
    if (json_get_double(b, "default_service", &dv) == 0 && dv >= 0 && dv < MUX_MAX_SRC) m->default_src = (int)dv;
    if (json_get_double(b, "default_audio", &dv) == 0 && dv >= 0 && dv < 4) m->default_audio = (int)dv;
    if (json_get_str_dec(b, "network_name", sv, sizeof(sv)) == 0) snprintf(m->network_name, sizeof(m->network_name), "%.32s", sv);
    for (int i = 0; i < MUX_MAX_SRC; ++i) {
        MuxSource* s = &m->src[i];
        pthread_mutex_lock(&s->lock);
#define MUXK(name) (snprintf(key, sizeof(key), "s%d_" name, i), key)
        if (json_get_bool(b, MUXK("enabled"), &iv) == 0) s->enabled = iv;
        if (i > 0 && json_get_double(b, MUXK("port"), &dv) == 0 && dv >= 1024 && dv < 65536) s->port = (int)dv;
        if (json_get_str_dec(b, MUXK("name"), sv, sizeof(sv)) == 0) snprintf(s->name, sizeof(s->name), "%.32s", sv);
        if (json_get_str_dec(b, MUXK("provider"), sv, sizeof(sv)) == 0) snprintf(s->provider, sizeof(s->provider), "%.32s", sv);
        if (json_get_double(b, MUXK("lcn"), &dv) == 0 && dv >= 1 && dv <= 999) s->lcn = (uint16_t)dv;
        if (json_get_double(b, MUXK("cap_kbps"), &dv) == 0 && dv >= 0 && dv <= 20000) s->cap_kbps = (int)dv;
        if (json_get_str_dec(b, MUXK("lang"), sv, sizeof(sv)) == 0) snprintf(s->audio_lang[0], sizeof(s->audio_lang[0]), "%.3s", sv);
        if (json_get_str_dec(b, MUXK("label"), sv, sizeof(sv)) == 0) snprintf(s->audio_label[0], sizeof(s->audio_label[0]), "%.12s", sv);
        if (json_get_str_dec(b, MUXK("event"), sv, sizeof(sv)) == 0) snprintf(s->ev_name, sizeof(s->ev_name), "%.47s", sv);
        if (json_get_str_dec(b, MUXK("event_text"), sv, sizeof(sv)) == 0) snprintf(s->ev_text, sizeof(s->ev_text), "%.95s", sv);
#undef MUXK
        if (i == 0) s->enabled = 1;                      // the main input is always service 1
        pthread_mutex_unlock(&s->lock);
    }
    pthread_mutex_unlock(&m->lock);
}

static int mux_config_json(Mux* m, char* out, size_t sz) {
    size_t pos = 0;
#define MJ(...) do { if (pos + 1 < sz) { int _n = snprintf(out + pos, sz - pos, __VA_ARGS__); if (_n > 0) pos = (pos + (size_t)_n < sz) ? pos + (size_t)_n : sz - 1; } } while (0)
    pthread_mutex_lock(&m->lock);
    char e0[200], e1[200], e2[200], e3[32], e4[64], e5[200], e6[400], e7[32];
    MJ("{\"enabled\":%s,\"default_service\":%d,\"default_audio\":%d,\"network_name\":\"%s\"",
       m->enabled ? "true" : "false", m->default_src, m->default_audio, mux_json_esc(m->network_name, e0, sizeof(e0)));
    for (int i = 0; i < MUX_MAX_SRC; ++i) {
        MuxSource* s = &m->src[i];
        pthread_mutex_lock(&s->lock);
        MJ(",\"s%d_enabled\":%s,\"s%d_kind\":\"%s\",\"s%d_port\":%d,\"s%d_name\":\"%s\",\"s%d_provider\":\"%s\","
           "\"s%d_lcn\":%u,\"s%d_cap_kbps\":%d,\"s%d_lang\":\"%s\",\"s%d_label\":\"%s\",\"s%d_event\":\"%s\","
           "\"s%d_event_text\":\"%s\",\"s%d_service_id\":%u,\"s%d_pmt_pid\":%u",
           i, s->enabled ? "true" : "false", i, mux_json_esc(s->kind, e7, sizeof(e7)), i, s->port,
           i, mux_json_esc(s->name, e1, sizeof(e1)), i, mux_json_esc(s->provider, e2, sizeof(e2)), i, s->lcn,
           i, s->cap_kbps, i, mux_json_esc(s->audio_lang[0], e3, sizeof(e3)),
           i, mux_json_esc(s->audio_label[0], e4, sizeof(e4)), i, mux_json_esc(s->ev_name, e5, sizeof(e5)),
           i, mux_json_esc(s->ev_text, e6, sizeof(e6)),
           i, s->sid, i, s->pid_base);
        pthread_mutex_unlock(&s->lock);
    }
    MJ("}");
    pthread_mutex_unlock(&m->lock);
#undef MJ
    return (int)pos;
}

static const char* mux_cfg_path(void) {
    return (dvbt_boot_sd_mounted() && access("/boot/dvbt", W_OK) == 0) ? MUX_CFG_FILE : "/tmp/dvbt_mux.json";
}

static void mux_config_save(Mux* m) {
    char j[4096];
    int n = mux_config_json(m, j, sizeof(j));
    if (n <= 0 || (size_t)n >= sizeof(j)) return;
    (void)dvbt_atomic_write_file(mux_cfg_path(), 0644, j, (size_t)n);
}

static void mux_config_load(Mux* m) {
    const char* paths[2] = {MUX_CFG_FILE, "/tmp/dvbt_mux.json"};
    for (int i = 0; i < 2; ++i) {
        FILE* f = fopen(paths[i], "r");
        if (!f) continue;
        char b[4096];
        size_t n = fread(b, 1, sizeof(b) - 1, f);
        fclose(f);
        b[n] = '\0';
        mux_config_apply(m, b);
        fprintf(stderr, "[mux] config loaded from %s (mux mode %s)\n", paths[i], m->enabled ? "ON" : "off");
        return;
    }
}

// UDP ingest for extra source i (1..3): binds s<i>_port while the source is enabled, re-binds on change
static void* mux_udp_ingest_thread(void* arg) {
    int si = (int)(intptr_t)arg;
    int fd = -1, bound = 0;
    uint8_t buf[65536];
    while (!g_stop) {
        pthread_mutex_lock(&g_mux.lock);
        int want = g_mux.enabled && g_mux.src[si].enabled ? g_mux.src[si].port : 0;
        pthread_mutex_unlock(&g_mux.lock);
        if (want != bound) {
            if (fd >= 0) { close(fd); fd = -1; }
            bound = 0;
            if (want > 0) {
                fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
                int one = 1, rb = 1 << 20;
                setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
                setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rb, sizeof(rb));
                struct sockaddr_in a;
                memset(&a, 0, sizeof(a));
                a.sin_family = AF_INET; a.sin_port = htons((uint16_t)want); a.sin_addr.s_addr = htonl(INADDR_ANY);
                if (bind(fd, (struct sockaddr*)&a, sizeof(a)) == 0) {
                    bound = want;
                    fprintf(stderr, "[mux] source %d: UDP TS on :%d\n", si, want);
                } else {
                    fprintf(stderr, "[mux] source %d: bind :%d failed (errno %d)\n", si, want, errno);
                    close(fd); fd = -1;
                }
            }
        }
        if (fd < 0) { struct timespec sl = {0, 500000000L}; nanosleep(&sl, NULL); continue; }
        struct pollfd pf = {.fd = fd, .events = POLLIN, .revents = 0};
        if (poll(&pf, 1, 500) <= 0) continue;
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n < 188) continue;
        int64_t t = mux_now_ns();
        ssize_t off = 0;
        while (off + 188 <= n && buf[off] != 0x47) off++;     // resync
        int np = (int)((n - off) / 188);
        if (np > 0) mux_source_push(&g_mux, si, buf + off, np, t);
    }
    if (fd >= 0) close(fd);
    return NULL;
}

// MiSTer-Style Plugin FPGA Core Hot-Swap State
static pthread_mutex_t g_fpga_swap_mu = PTHREAD_MUTEX_INITIALIZER;
static int             g_fpga_has_rx_axi = 1;
static int             g_fpga_has_tx_axi = 1;
static int             g_fpga_has_maia   = 1;
static int             g_fpga_hybrid_v2  = 0;

static int probe_rx_fpga_hybrid_v2(void) {
    if (!g_fpga_has_rx_axi) return 0;
    int fd = open("/dev/mem", O_RDONLY | O_SYNC | O_CLOEXEC);
    if (fd < 0) return 0;
    volatile uint32_t* regs = (volatile uint32_t*)mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, fd, 0x43C30000UL);
    close(fd);
    if (regs == MAP_FAILED) return 0;
    uint32_t magic = regs[0x04 / 4];
    uint32_t cap   = regs[0x20 / 4];
    munmap((void*)regs, 0x1000);
    return (magic == 0x44564254U && (cap & (1U << 9))) ? 1 : 0;
}
static uint32_t        g_tx_fpga_base = 0x43C40000U;
static char            g_active_fpga_core_id[48] = "";
static char            g_fpga_swap_last_err[192] = "";

static void build_tx_status_json_ex(TxDaemon* d, char* out, size_t sz, int can_adjust_gain) {
    char hw_atten[32] = "-89.00", hw_fs[32] = "6857143", hw_pd[16] = "1";
    int st_port = tx_rf_port_active(d->fpga);
    int st_port_sel = (d->fpga && d->fpga->regs && d->fpga->chan_sel_ok) ? 1 : 0;
    pthread_mutex_lock(&d->lock);
    int is_disarmed = d->sdr_disarmed;
    pthread_mutex_unlock(&d->lock);
    if (!is_disarmed) {
        (void)sysfs_read_str(st_port == 2 ? "out_voltage1_hardwaregain" : "out_voltage0_hardwaregain",
                             hw_atten, sizeof(hw_atten));
        (void)sysfs_read_str("in_voltage_sampling_frequency", hw_fs, sizeof(hw_fs));
        (void)sysfs_read_str("out_altvoltage1_TX_LO_powerdown", hw_pd, sizeof(hw_pd));
    }

    int fpga_ok = 0, tx_act = 0, fifo_lvl = 0, fpga_v4 = 0, fpga_v5 = 0, fpga_full = 0, fpga_hwfec = 0, fpga_t2 = 0, fpga_t2_hwfec = 0;
    uint32_t sym_cnt = 0, und_cnt = 0, clip_cnt = 0, cfr_clips = 0, dpd_clips = 0;
    uint16_t hdr_errs = 0, seq_errs = 0, cfr_thresh_live = 0;
    int cfr_ok = 0, cfr_soft_live = 0, dpd_ok = 0, dpd_en_live = 0;
    if (!g_fpga_swapping && d->fpga && d->fpga->regs) {
        fpga_ok = 1;
        uint32_t st = d->fpga->regs[TX_REG_STATUS];
        tx_act   = (int)(st & 1U);
        fifo_lvl = (int)((st >> 11) & 0x3FFU);
        sym_cnt  = d->fpga->regs[TX_REG_SYM_COUNT];
        und_cnt  = d->fpga->regs[TX_REG_UNDERRUNS];
        if (d->fpga->cap_ver != 0U) {
            fpga_v4 = 1;
            fpga_v5 = tx_fpga_has_v5(d->fpga);
            fpga_full = tx_fpga_has_full_rate(d->fpga);          // 3..8 MHz (1x rate) capable
            fpga_hwfec = tx_fpga_has_hw_fec(d->fpga);           // v6 HW TX FEC (used for every key-up)
            fpga_t2 = tx_fpga_has_t2(d->fpga);                  // Hybrid Core v1 DVB-T2 2K TX (CTRL[14])
            fpga_t2_hwfec = tx_fpga_has_t2_hw_fec(d->fpga);     // Dedicated HW-FEC DVB-T2 Core (bit 8)
            clip_cnt = d->fpga->regs[TX_REG_CLIP_COUNT];
            if (d->fpga->cfr_ok) {
                cfr_ok = 1;
                uint32_t cc = d->fpga->regs[TX_REG_CFR_CFG];
                cfr_thresh_live = (uint16_t)(cc & 0x7FFFU);
                cfr_soft_live   = (int)((cc >> 15) & 1U);
                cfr_clips       = d->fpga->regs[TX_REG_CFR_CLIPS];
            }
            if (d->fpga->dpd_ok) {
                dpd_ok      = 1;
                dpd_en_live = (int)((d->fpga->regs[TX_REG_CTRL] >> 18) & 1U);
                dpd_clips   = d->fpga->regs[TX_REG_DPD_CLIPS];
            }
            uint32_t ec = d->fpga->regs[TX_REG_ERR_COUNT];
            hdr_errs = (uint16_t)(ec & 0xFFFFU);
            seq_errs = (uint16_t)((ec >> 16) & 0xFFFFU);
        }
    }

    char clkref[128];
    if (g_fpga_swapping) {
        snprintf(clkref, sizeof(clkref), "{\"hw\":false,\"source\":\"swapping\",\"ref_present\":false,\"locked\":false,\"dac\":0}");
    } else {
        vcxo_status_json(clkref, sizeof(clkref));
    }

    pthread_mutex_lock(&d->lock);
    char sessj[768];
    sess_json(d, sessj, sizeof(sessj));
    int cur_mux = tx_active_muxrate_bps_locked(d);
    uint64_t r_in = 0, r_null = 0, r_drops = 0, r_catch = 0;
    int r_count = 0, r_tcp_q = 0, r_tcp_cli = 0, r_tcp_live = 0, r_pl_pct = -1;
    pthread_mutex_lock(&d->ring.mtx);
    r_in       = d->ring.total_in_pkts;
    r_null     = d->ring.total_null_pkts;
    r_count    = d->ring.count;
    r_drops    = d->ring.total_drops;
    r_catch    = d->ring.catchup_drops;
    r_tcp_q    = d->ring.tcp_queued_bytes;
    r_tcp_cli  = d->ring.tcp_client;
    r_tcp_live = d->ring.tcp_live;
    r_pl_pct   = d->ring.payload_pct;
    pthread_mutex_unlock(&d->ring.mtx);
    double now_t = now_sec();
    int eff_dm = tx_eff_deadman_sec_locked(d);
    int dm_armed = (d->on_air && d->ctrl_hb_required && eff_dm > 0 && d->want_run && !d->inhibit && !d->sdr_disarmed) ? 1 : 0;
    double dm_rem = -1.0;
    if (dm_armed && d->last_ctrl_hb_ts > 0.0) {
        dm_rem = (double)eff_dm - (now_t - d->last_ctrl_hb_ts);
        if (dm_rem < 0.0) dm_rem = 0.0;
    }
    double on_air_s = (d->on_air && d->sess.active && d->sess.t0 > 0.0) ? (now_t - d->sess.t0) : 0.0;
    if (on_air_s < 0.0) on_air_s = 0.0;
    double tot_rem = -1.0;
    if (d->on_air && d->max_tx_sec > 0) {
        tot_rem = (double)d->max_tx_sec - on_air_s;
        if (tot_rem < 0.0) tot_rem = 0.0;
    }
    DvbtKeyAssessment rtmp_ka;
    dvbt_stream_key_assess(d->rtmp_key, d->callsign, &rtmp_ka);
    char dev_name[DVBT_DEVNAME_MAX + 1];
    dvbt_device_name(dev_name, sizeof(dev_name));
    snprintf(out, sz,
             "{\"ok\":true,\"device_name\":\"%s\",\"standalone_fpga\":true,\"running\":%s,\"on_air\":%s,"
             "\"armed\":%s,\"auto_key\":%s,\"inhibit\":%s,\"sdr_disarmed\":%s,\"maia_available\":%s,"
             "\"hybrid_core\":%s,\"core_version\":\"%s\",\"core_brand\":\"%s\",\"ntsc_tx_ok\":true,"
             "\"freq_mhz\":%.3f,\"bw_mhz\":%.3g,\"standard\":\"%s\",\"t2_pp\":%d,\"fec_rate\":\"%s\",\"gi_sel\":%d,\"gi_str\":\"%s\","
             "\"modulation\":\"%s\",\"mod_code\":%d,\"muxrate_bps\":%d,\"duplex_clock\":%s,"
             "\"atten_db\":%.1f,\"iq_gain_db\":%.1f,\"rf_port\":%d,\"rf_port_select\":%s,\"mux_enabled\":%s,"
             "\"allow_remote_gain\":%s,\"can_adjust_gain\":%s,"
             "\"safety\":{\"deadman_sec\":%d,\"deadman_active\":%s,\"deadman_rem_s\":%.1f,\"max_tx_sec\":%d,\"tot_rem_s\":%.1f,\"on_air_sec\":%.1f,\"tripped\":%d,\"op_mode\":\"repeater\",\"netmode_rem_s\":-1},"
             "\"callsign\":\"%s\",\"source\":\"%s\",\"ts_file\":\"%s\","
             "\"udp_port\":%d,\"tcp_port\":%d,\"rtmp_port\":%d,\"rtmp_ready\":%s,"
             "\"rtmp_key_weak\":%s,\"rtmp_key_code\":\"%s\",\"rtmp_key_reason\":\"%s\","
             "\"hw_atten\":\"%s\",\"hw_fs_mhz\":%.3f,\"hw_powerdown\":%d,"
             "\"dma_mode\":\"%s\",\"dma_block_syms\":%d,\"cam_claim_id\":\"%s\","
             "\"summary\":\"%s\",\"in_pkts\":%llu,\"null_pkts\":%llu,\"ring_count\":%d,\"ring_drops\":%llu,"
             "\"latency\":{\"ingest_backlog_ms\":%.1f,\"tcp_queued_bytes\":%d,\"tcp_client\":%s,\"tcp_live\":%s,"
             "\"catchup_drops\":%llu,\"payload_pct\":%d,\"keyup_ms\":%.0f,\"last_unkey_ms\":%.0f,"
             "\"unkey_reason\":\"%s\",\"unkey_idle_ms\":%d,\"catchup_ms\":%d},"
             "\"fpga\":{\"present\":%s,\"v4\":%s,\"v5\":%s,\"full_rate\":%s,\"hw_fec\":%s,\"t2_ok\":%s,\"t2_hw_fec\":%s,\"cfr_ok\":%s,\"cfr_thresh\":%u,\"cfr_soft\":%s,\"cfr_clips\":%u,\"dpd_ok\":%s,\"dpd_en\":%s,\"dpd_preset\":\"%s\",\"dpd_comp_db\":%.1f,\"dpd_pm_deg\":%.1f,\"dpd_clips\":%u,\"nb_hb_ok\":%s,\"nb_div\":%d,\"tx_active\":%s,\"sym_count\":%u,\"underruns\":%u,\"fifo_level\":%d,\"clip_count\":%u,\"hdr_errors\":%u,\"seq_errors\":%u},\"clkref\":%s,\"session\":%s}",
             dev_name,
             d->want_run ? "true" : "false",
             d->on_air ? "true" : "false",
             (d->want_run && d->auto_key && !d->on_air && !d->inhibit && !d->sdr_disarmed) ? "true" : "false",
             d->auto_key ? "true" : "false",
             d->inhibit ? "true" : "false",
             d->sdr_disarmed ? "true" : "false",
             g_fpga_has_maia ? "true" : "false",
             fpga_t2 ? "true" : "false",
             (g_fpga_hybrid_v2 && fpga_hwfec && fpga_t2_hwfec) ? "3.0" : (g_fpga_hybrid_v2 ? "2.0" : (fpga_t2 ? "1.0" : "9.1")),
             (g_fpga_hybrid_v2 && fpga_hwfec && fpga_t2_hwfec) ? "Unified 100% HW-FEC DVB-T + DVB-T2 Core v1.0" : (g_fpga_hybrid_v2 ? "Hybrid DVB-T / DVB-T2 Core v2.0" : (fpga_t2_hwfec ? "Dedicated HW-FEC DVB-T2 Core v1.0" : (fpga_t2 ? "Hybrid DVB-T / DVB-T2 Core v1.0" : "Tezuka DVB-T Core v9.1"))),
             d->freq_mhz, d->bw_mhz,
             tx_standard_str(d->standard), d->t2_pp,
             d->standard >= 2 ? "NTSC" : (d->standard == 1 ? t2_fec_code_to_str(d->t2_cod) : fec_code_to_str(d->fec_code)),
             d->standard == 1 ? d->t2_gi : d->gi_sel,
             d->standard >= 2 ? (d->standard == 3 ? "FM-ATV" : "AM-VSB") : (d->standard == 1 ? t2_gi_sel_to_str(d->t2_gi) : gi_sel_to_str(d->gi_sel)),
             d->standard >= 2 ? (d->standard == 3 ? "NTSC-FM" : "NTSC-AM") : mod_code_to_str(d->standard == 1 ? d->t2_mod : d->mod_code),
             d->standard == 1 ? d->t2_mod : d->mod_code,
             d->standard >= 2 ? 0 : cur_mux, dvbt_bw_is_duplex(d->bw_mhz) ? "true" : "false",
             d->atten_db, d->iq_gain_db, st_port, st_port_sel ? "true" : "false", g_mux.enabled ? "true" : "false",
             d->allow_remote_gain ? "true" : "false",
             can_adjust_gain ? "true" : "false",
             eff_dm, dm_armed ? "true" : "false", dm_rem, d->max_tx_sec, tot_rem, on_air_s, d->safety_tripped,
             d->active_tx_callsign[0] ? d->active_tx_callsign : d->callsign, d->source, d->ts_file,
             d->udp_port, d->tcp_port, d->rtmp_port, d->rtmp_ready ? "true" : "false",
             rtmp_ka.weak ? "true" : "false", rtmp_ka.code, rtmp_ka.reason,
             hw_atten, atof(hw_fs) / 1e6, atoi(hw_pd),
             d->dma_mode[0] ? d->dma_mode : "idle", d->dma_block_syms, d->cam_claim_id,
             d->status_msg,
             (unsigned long long)r_in,
             (unsigned long long)r_null,
             r_count,
             (unsigned long long)r_drops,
             cur_mux > 0 ? ((double)r_tcp_q * 8.0 + (double)r_count * 1504.0) * 1000.0 / (double)cur_mux : 0.0,
             r_tcp_q,
             r_tcp_cli ? "true" : "false",
             r_tcp_live ? "true" : "false",
             (unsigned long long)r_catch,
             r_pl_pct,
             d->keyup_ms, d->last_unkey_ms,
             d->unkey_reason[0] ? d->unkey_reason : "none",
             d->unkey_idle_ms, d->catchup_ms,
             fpga_ok ? "true" : "false",
             fpga_v4 ? "true" : "false",
             fpga_v5 ? "true" : "false",
             fpga_full ? "true" : "false",
             fpga_hwfec ? "true" : "false",
             fpga_t2 ? "true" : "false",
             fpga_t2_hwfec ? "true" : "false",
             cfr_ok ? "true" : "false",
             (unsigned)cfr_thresh_live,
             cfr_soft_live ? "true" : "false",
             cfr_clips,
             dpd_ok ? "true" : "false",
             dpd_en_live ? "true" : "false",
             d->dpd_preset[0] ? d->dpd_preset : "off",
             d->dpd_comp_db, d->dpd_pm_deg, dpd_clips,
             (d->fpga && d->fpga->nb_hb_ok) ? "true" : "false",
             (d->fpga ? (d->fpga->nb_div & 3) : 0),
             tx_act ? "true" : "false",
             sym_cnt, und_cnt, fifo_lvl, clip_cnt, (unsigned)hdr_errs, (unsigned)seq_errs, clkref, sessj);
    pthread_mutex_unlock(&d->lock);
}

static void build_tx_status_json(TxDaemon* d, char* out, size_t sz) {
    build_tx_status_json_ex(d, out, sz, 1);
}

// ============================================================================
// Admin SDR Hardware Mode: Disarm (External SDR / Raw IQ Bypass) & Re-Arm DVB-T
// ============================================================================
static const char* find_rx_daemon_bin(void) {
    if (access("/usr/bin/dvbt_rx_daemon", X_OK) == 0) return "/usr/bin/dvbt_rx_daemon";
    if (access("/boot/dvbt/dvbt_rx_daemon", X_OK) == 0) return "/boot/dvbt/dvbt_rx_daemon";
    return NULL;
}

// Cognitive RX Signal-Classifier & Auto-Core Arbiter state
static pthread_mutex_t  g_arb_mu = PTHREAD_MUTEX_INITIALIZER;
static CoreArbiterState g_arbiter;
#define ARBITER_CFG_FILE "/boot/dvbt/core_arbiter.json"

static void arbiter_prefs_load(void) {
    arbiter_init(&g_arbiter);
    char buf[512];
    if (fpga_core_read_text(ARBITER_CFG_FILE, buf, sizeof(buf)) == 0) {
        g_arbiter.auto_swap = fpga_core_json_bool(buf, "auto_swap", 0);
        const char* p = strstr(buf, "\"min_hits\"");
        if (p && (p = strchr(p, ':')) != NULL) {
            int v = atoi(p + 1);
            if (v >= 1 && v <= 10) g_arbiter.min_hits = v;
        }
        p = strstr(buf, "\"cooldown_sec\"");
        if (p && (p = strchr(p, ':')) != NULL) {
            int v = atoi(p + 1);
            if (v >= 5 && v <= 600) g_arbiter.cooldown_sec = v;
        }
    }
}

static void arbiter_prefs_save(void) {
    if (access("/boot/dvbt", W_OK) != 0) return;
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp", ARBITER_CFG_FILE);
    FILE* f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f, "{\"auto_swap\":%s,\"min_hits\":%d,\"cooldown_sec\":%d}\n",
            g_arbiter.auto_swap ? "true" : "false",
            g_arbiter.min_hits, g_arbiter.cooldown_sec);
    fclose(f);
    (void)rename(tmp, ARBITER_CFG_FILE);
}

static int fpga_read_reg_phys(uint32_t phys_base, uint32_t expected_magic, uint32_t word_off, uint32_t* out_val) {
    int fd = open("/dev/mem", O_RDONLY | O_SYNC | O_CLOEXEC);
    if (fd < 0) return -1;
    void* map = mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, fd, phys_base);
    close(fd);
    if (map == MAP_FAILED) return -1;
    volatile uint32_t* regs = (volatile uint32_t*)map;
    int rc = -1;
    if (regs[1] == expected_magic) {
        if (out_val) *out_val = regs[word_off];
        rc = 0;
    }
    munmap(map, 0x1000);
    return rc;
}

static int admin_hotswap_fpga_core(TxDaemon* d, const char* target_id, int set_default,
                                   char* err_out, size_t err_sz);
static int rx_daemon_is_running(void);
static void json_escape_copy(const char* src, char* dst, size_t dst_sz);

// Execute one fast hardware-assisted (or raw-IQ) RF classification probe
static void arbiter_run_probe(TxDaemon* d, int allow_auto_swap) {
    ArbiterMetrics m;
    memset(&m, 0, sizeof(m));
    m.sig_class = ARB_SIG_NOISE;
    int classified_by_hw = 0;

    // 1. Zero-disruption FPGA hardware lock + P1 detector probe (when DVB-T/T2 core is active)
    if (!is_pluto_board() && g_fpga_has_rx_axi && !g_fpga_swapping) {
        uint32_t st = 0, cap = 0, p1s = 0;
        if (fpga_read_reg_phys(DVBT_RX_BASE, DVBT_RX_MAGIC, 2, &st) == 0 &&
            fpga_read_reg_phys(DVBT_RX_BASE, DVBT_RX_MAGIC, 8, &cap) == 0) {
            if ((cap & 0x80U) && fpga_read_reg_phys(DVBT_RX_BASE, DVBT_RX_MAGIC, 0x13, &p1s) == 0 && (p1s & 1U)) {
                m.sig_class   = ARB_SIG_DVBT2;
                m.t2_p1_score = (double)((p1s >> 1) & 0x7FFFU) / 4096.0;
                if (m.t2_p1_score > 1.0) m.t2_p1_score = 1.0;
                m.confidence  = (m.t2_p1_score >= 0.5) ? 0.98 : 0.85;
                snprintf(m.reason, sizeof(m.reason),
                         "FPGA HW P1 detector locked (norm=%.2f, count=%u)",
                         m.t2_p1_score, (unsigned)((p1s >> 16) & 0xFFFFU));
                classified_by_hw = 1;
            } else if ((st & (1U << 16)) || (st & 2U) || (st & 1U)) {
                m.sig_class     = ARB_SIG_DVBT;
                m.ofdm_cp_score = (st & (1U << 16)) ? 0.99 : ((st & 2U) ? 0.92 : 0.78);
                m.confidence    = (st & (1U << 16)) ? 0.99 : ((st & 2U) ? 0.94 : 0.82);
                snprintf(m.reason, sizeof(m.reason),
                         "FPGA HW DVB-T RX locked (GI=%u EQ=%u TS=%u)",
                         (unsigned)(st & 1U), (unsigned)((st >> 1) & 1U), (unsigned)((st >> 16) & 1U));
                classified_by_hw = 1;
            }
        }
    }

    // 2. Raw-IQ snapshot probe when unlocked and no RX daemon holds ADC DMA (e.g. Stock Tezuka or disarmed)
    if (!classified_by_hw && !g_fpga_swapping && !rx_daemon_is_running() &&
        access("/usr/bin/iio_readdev", X_OK) == 0) {
        const size_t nsamp = 32768;
        int16_t* iq = (int16_t*)malloc(nsamp * 4);
        if (iq) {
            FILE* fp = popen("iio_readdev -b 16384 -s 32768 cf-ad9361-lpc voltage0 voltage1 2>/dev/null", "r");
            if (fp) {
                size_t got = fread(iq, 4, nsamp, fp);
                pclose(fp);
                if (got >= 4096) {
                    long long fs_hz = 6857143LL;
                    (void)sysfs_read_ll("in_voltage_sampling_frequency", &fs_hz);
                    arbiter_classify_iq(iq, got, (double)(fs_hz > 500000LL ? fs_hz : 6857143LL), &m);
                } else {
                    snprintf(m.reason, sizeof(m.reason), "Raw IQ probe unavailable (DMA busy or no samples)");
                }
            }
            free(iq);
        }
    } else if (!classified_by_hw) {
        snprintf(m.reason, sizeof(m.reason),
                 "RX unlocked on %.40s (DVB-T/T2 HW idle; disarm for raw-IQ scan)",
                 g_active_fpga_core_id[0] ? g_active_fpga_core_id : "active core");
    }

    pthread_mutex_lock(&d->lock);
    int tx_air = d->on_air;
    pthread_mutex_unlock(&d->lock);

    char swap_target[48] = "";
    int do_swap = 0;
    pthread_mutex_lock(&g_arb_mu);
    int saved_auto = g_arbiter.auto_swap;
    if (!allow_auto_swap) g_arbiter.auto_swap = 0;
    do_swap = arbiter_evaluate(&g_arbiter, &m, g_active_fpga_core_id, tx_air, time(NULL),
                               swap_target, sizeof(swap_target));
    g_arbiter.auto_swap = saved_auto;
    pthread_mutex_unlock(&g_arb_mu);

    if (do_swap && swap_target[0]) {
        char sw_err[256] = "";
        int rc = admin_hotswap_fpga_core(d, swap_target, 0, sw_err, sizeof(sw_err));
        if (rc == 0) {
            char dt[160];
            snprintf(dt, sizeof(dt), "Cognitive Arbiter auto-swapped FPGA core -> %.40s (%s)",
                     swap_target, arbiter_class_name(m.sig_class));
            dvbt_access_log("local", "core_arbiter", "admin", "FPGA_ARBITER_SWAP", dt);
        } else {
            pthread_mutex_lock(&g_arb_mu);
            snprintf(g_arbiter.last_action, sizeof(g_arbiter.last_action), "Auto-swap failed: %.120s", sw_err);
            pthread_mutex_unlock(&g_arb_mu);
        }
    }
}

static void* core_arbiter_thread(void* arg) {
    TxDaemon* d = (TxDaemon*)arg;
    while (!g_stop) {
        for (int i = 0; i < 30 && !g_stop; ++i) usleep(100000); // 3 s cadence
        if (g_stop) break;
        pthread_mutex_lock(&g_arb_mu);
        int want = g_arbiter.auto_swap;
        pthread_mutex_unlock(&g_arb_mu);
        if (want && !g_fpga_swapping) {
            arbiter_run_probe(d, 1);
        }
    }
    return NULL;
}

static void build_core_arbiter_json(char* out, size_t sz) {
    pthread_mutex_lock(&g_arb_mu);
    CoreArbiterState a = g_arbiter;
    pthread_mutex_unlock(&g_arb_mu);
    char act_esc[256], rsn_esc[256];
    json_escape_copy(a.last_action, act_esc, sizeof(act_esc));
    json_escape_copy(a.last_metrics.reason, rsn_esc, sizeof(rsn_esc));
    snprintf(out, sz,
             "{\"ok\":true,\"auto_swap\":%s,\"min_hits\":%d,\"cooldown_sec\":%d,"
             "\"active_core\":\"%s\",\"last_class\":\"%s\",\"confidence\":%.3f,"
             "\"recommended_core\":\"%s\",\"recommended_rx_mode\":\"%s\","
             "\"streak_hits\":%d,\"last_probe_ts\":%lld,\"last_swap_ts\":%lld,"
             "\"last_action\":\"%s\",\"reason\":\"%s\","
             "\"metrics\":{\"rms\":%.1f,\"kurtosis\":%.3f,\"ofdm_cp\":%.3f,"
             "\"t2_p1\":%.3f,\"am_hsync\":%.3f,\"fm_hsync\":%.3f}}",
             a.auto_swap ? "true" : "false", a.min_hits, a.cooldown_sec,
             g_active_fpga_core_id, arbiter_class_name(a.last_class), a.last_metrics.confidence,
             a.recommended_core, arbiter_recommended_rx_mode(a.last_class),
             a.streak_hits, (long long)a.last_probe_ts, (long long)a.last_swap_ts,
             act_esc, rsn_esc,
             a.last_metrics.rms, a.last_metrics.kurtosis, a.last_metrics.ofdm_cp_score,
             a.last_metrics.t2_p1_score, a.last_metrics.am_hsync_score, a.last_metrics.fm_hsync_score);
}

static void fpga_cores_init_state(void) {
    FpgaCoreInfo cores[FPGA_CORES_MAX];
    int n = fpga_cores_scan(cores, FPGA_CORES_MAX);
    char cur[48] = "";
    if (fpga_core_read_text(FPGA_ACTIVE_FILE, cur, sizeof(cur)) == 0 && cur[0]) {
        snprintf(g_active_fpga_core_id, sizeof(g_active_fpga_core_id), "%s", cur);
        for (int i = 0; i < n; ++i) {
            if (strcmp(cores[i].id, cur) == 0) {
                g_fpga_has_rx_axi = cores[i].dvbt_rx_axi;
                g_fpga_has_tx_axi = cores[i].dvbt_tx_axi;
                g_fpga_has_maia   = cores[i].maia;
                return;
            }
        }
    }
    // Fallback: if no active_core.txt yet, default to first DVB-T core if present
    for (int i = 0; i < n; ++i) {
        if (cores[i].dvbt_tx_axi) {
            snprintf(g_active_fpga_core_id, sizeof(g_active_fpga_core_id), "%.47s", cores[i].id);
            g_fpga_has_rx_axi = cores[i].dvbt_rx_axi;
            g_fpga_has_tx_axi = cores[i].dvbt_tx_axi;
            g_fpga_has_maia   = cores[i].maia;
            return;
        }
    }
}

static void fpga_cores_reconcile_hw(const TxFpga* f) {
    if (!f || !f->regs) return;
    int hw_t2       = tx_fpga_has_t2(f);
    int hw_dvbt_fec = tx_fpga_has_hw_fec(f);
    int hw_t2_fec   = tx_fpga_has_t2_hw_fec(f);
    int hw_hyb_v2   = probe_rx_fpga_hybrid_v2();
    int hw_unified  = (hw_dvbt_fec && hw_t2_fec && hw_hyb_v2) ? 1 : 0;
    g_fpga_hybrid_v2 = hw_hyb_v2;
    FpgaCoreInfo cores[FPGA_CORES_MAX];
    int n = fpga_cores_scan(cores, FPGA_CORES_MAX);
    int cur_matches = 0;
    for (int i = 0; i < n; ++i) {
        if (strcmp(cores[i].id, g_active_fpga_core_id) == 0) {
            int core_has_t2     = (strstr(cores[i].tx_modes, "dvbt2") != NULL) ? 1 : 0;
            int core_is_unified = (strstr(cores[i].id, "unified") != NULL) ? 1 : 0;
            int core_is_t2_hw   = (strstr(cores[i].id, "dvbt2_hw") != NULL || core_is_unified) ? 1 : 0;
            int core_is_hyb_v2  = (strstr(cores[i].id, "hybrid_v2") != NULL || strcmp(cores[i].version, "2.0") == 0 || core_is_unified) ? 1 : 0;
            if (cores[i].dvbt_tx_axi && core_has_t2 == hw_t2 && core_is_t2_hw == hw_t2_fec && core_is_hyb_v2 == hw_hyb_v2 && core_is_unified == hw_unified) cur_matches = 1;
            break;
        }
    }
    if (cur_matches) return;
    // Live PL silicon disagrees with stale active_core.txt (e.g. reboot after non-default hot-swap):
    // self-correct active core metadata to match the actual FPGA fabric loaded in hardware!
    for (int i = 0; i < n; ++i) {
        int core_has_t2     = (strstr(cores[i].tx_modes, "dvbt2") != NULL) ? 1 : 0;
        int core_is_unified = (strstr(cores[i].id, "unified") != NULL) ? 1 : 0;
        int core_is_t2_hw   = (strstr(cores[i].id, "dvbt2_hw") != NULL || core_is_unified) ? 1 : 0;
        int core_is_hyb_v2  = (strstr(cores[i].id, "hybrid_v2") != NULL || strcmp(cores[i].version, "2.0") == 0 || core_is_unified) ? 1 : 0;
        if (cores[i].dvbt_tx_axi && core_has_t2 == hw_t2 && core_is_t2_hw == hw_t2_fec && core_is_hyb_v2 == hw_hyb_v2 && core_is_unified == hw_unified) {
            fprintf(stderr, "[fpga_core] Reconciling active core '%s' -> '%s' to match live PL CAP_VER=0x%08X (t2=%d, hw_t2_fec=%d, hyb_v2=%d, unified=%d)\n",
                    g_active_fpga_core_id, cores[i].id, f->cap_ver, hw_t2, hw_t2_fec, hw_hyb_v2, hw_unified);
            snprintf(g_active_fpga_core_id, sizeof(g_active_fpga_core_id), "%.47s", cores[i].id);
            g_fpga_has_rx_axi = cores[i].dvbt_rx_axi;
            g_fpga_has_tx_axi = cores[i].dvbt_tx_axi;
            g_fpga_has_maia   = cores[i].maia;
            char ac_buf[64];
            int ac_n = snprintf(ac_buf, sizeof(ac_buf), "%s\n", cores[i].id);
            if (ac_n > 0 && (size_t)ac_n < sizeof(ac_buf)) {
                (void)dvbt_atomic_write_file(FPGA_ACTIVE_FILE, 0644, ac_buf, (size_t)ac_n);
            }
            return;
        }
    }
    // Safety fallback: any DVB-T2 / Unified PL core is always Maia-free even if its manifest is missing
    if (hw_t2 || hw_t2_fec || hw_unified) {
        g_fpga_has_maia = 0;
    }
}

static int rx_daemon_is_running(void) {
    int rc = system("pidof dvbt_rx_daemon >/dev/null 2>&1");
    return (rc == 0) ? 1 : 0;
}

static void sdr_disarm_for_external(TxDaemon* d) {
    pid_t rpid = -1;
    pthread_mutex_lock(&d->lock);
    d->sdr_disarmed = 1;
    d->want_run = 0;
    d->auto_key = 0;
    d->restart_req = 0;
    d->retune_req = 0;
    d->active_tx_callsign[0] = '\0';
    snprintf(d->status_msg, sizeof(d->status_msg), "SDR Disarmed — External SDR / Raw IQ Bypass");
    rpid = d->rtmp_pid;
    pthread_mutex_unlock(&d->lock);

    if (rpid > 0) (void)kill(rpid, SIGTERM);

    // Wait up to 1.5 s for tx_mod_thread to unkey, mute, and close DAC DMA cleanly
    for (int t = 0; t < 30; ++t) {
        pthread_mutex_lock(&d->lock);
        int idle = !d->on_air && (d->dma_mode[0] == '\0' || strcmp(d->dma_mode, "idle") == 0);
        pthread_mutex_unlock(&d->lock);
        if (idle) break;
        usleep(50000);
    }

    // Stop DVB-T RX daemon & any helper IIO stream processes so ADC/DAC DMA is 100% free
    if (system("killall -q dvbt_rx_daemon iio_readdev iio_writedev 2>/dev/null || true") < 0) {}
    for (int t = 0; t < 15; ++t) {
        if (!rx_daemon_is_running()) break;
        if (t == 6) {
            if (system("killall -9 -q dvbt_rx_daemon iio_readdev iio_writedev 2>/dev/null || true") < 0) {}
        }
        usleep(100000);
    }

    // Force BOTH FPGA DVB-T cores into raw I/Q bypass (only when DVB-T AXI cores are loaded in PL)
    if (!is_pluto_board() && g_fpga_has_rx_axi) (void)fpga_write_bypass_phys(DVBT_RX_BASE, DVBT_RX_MAGIC);
    tx_fpga_disable(d->fpga);
    if (g_fpga_has_tx_axi) (void)fpga_write_bypass_phys(0x43C40000U, DVBT_TX_MAGIC);

    // One-time RF safety mute before handing exclusive AD9363A control to external SDR software
    rf_tx_mute();
}

static void sdr_arm_dvbt(TxDaemon* d) {
    // Always start safely muted with TX core in bypass until keyed
    rf_tx_mute();
    tx_fpga_disable(d->fpga);
    if (g_fpga_has_tx_axi) (void)fpga_write_bypass_phys(0x43C40000U, DVBT_TX_MAGIC);

    // Restore AD9363A fixed 6.857143 MSPS full-duplex clock & RX/TX defaults
    // (safely steps through 3.072 MSPS to disable any 2x/4x FIR and resets FPGA 8x FIR bypass)
    (void)rf_ensure_ad9361_clock(6857143L, 1);
    (void)sysfs_write_str("calib_mode", "auto");
    (void)sysfs_write_str("out_altvoltage0_RX_LO_powerdown", "0");
    (void)sysfs_write_str("in_voltage_rf_bandwidth", "6500000");
    (void)sysfs_write_str("out_voltage_rf_bandwidth", "2500000");
    (void)sysfs_write_str("out_altvoltage0_RX_LO_frequency", "1255000000");
    (void)sysfs_write_str("in_voltage0_gain_control_mode", "slow_attack");

    // Relaunch DVB-T RX daemon cleanly if installed and not already running
    const char* rx_bin = find_rx_daemon_bin();
    if (!is_pluto_board() && rx_bin && !rx_daemon_is_running()) {
        char cmd[320];
        snprintf(cmd, sizeof(cmd),
                 "exec nice -n -10 %s -D -f 0x43C30000 -g 0 -r 1/2 -w %d -W /root/dvbt-web",
                 rx_bin, d->rx_port > 0 ? d->rx_port : 8088);
        fpga_spawn_daemon(cmd, "/tmp/dvbt_rx.log");
        for (int t = 0; t < 12; ++t) {
            usleep(50000);
            if (rx_daemon_is_running()) break;
        }
    }

    pthread_mutex_lock(&d->lock);
    d->sdr_disarmed = 0;
    if (d->fpga && d->fpga->regs) d->fpga->regs[TX_REG_TX_GAIN] = d->tx_gain_q12;
    if (!d->inhibit) {
        strcpy(d->source, "udp");
        ts_ring_reset_vox(&d->ring);
        d->want_run = 1;
        d->auto_key = 1;
        d->restart_req = 1;
        snprintf(d->status_msg, sizeof(d->status_msg),
                 "Standby (Armed) — waiting for RTMP :1935 / UDP :5000 / TCP :9002...");
    } else {
        snprintf(d->status_msg, sizeof(d->status_msg), "TX INHIBITED (muted)");
    }
    pthread_mutex_unlock(&d->lock);
}

static void detect_rf_channel_mode(char* live_out, size_t live_sz, char* uboot_out, size_t uboot_sz) {
    live_out[0] = '\0';
    uboot_out[0] = '\0';
    if (access("/sys/bus/iio/devices/iio:device0/in_voltage1_rssi", F_OK) == 0) {
        snprintf(live_out, live_sz, "2r2t");
    } else if (access("/sys/bus/iio/devices/iio:device0/in_voltage0_rssi", F_OK) == 0) {
        snprintf(live_out, live_sz, "1r1t");
    }
    FILE* fp = popen("fw_printenv -n mode 2>/dev/null", "r");
    if (fp) {
        char buf[32] = "";
        if (fgets(buf, sizeof(buf), fp)) {
            char* nl = strpbrk(buf, "\r\n \t");
            if (nl) *nl = '\0';
            if (strcmp(buf, "2r2t") == 0 || strcmp(buf, "1r1t") == 0) {
                snprintf(uboot_out, uboot_sz, "%.15s", buf);
            }
        }
        pclose(fp);
    }
}

static void build_sdr_mode_json(TxDaemon* d, char* out, size_t sz) {
    int pluto = is_pluto_board();
    int rx_inst = (!pluto && find_rx_daemon_bin() != NULL) ? 1 : 0;
    int rx_run = rx_daemon_is_running();

    long long rx_ctrl = -1, tx_ctrl = -1;
    uint32_t v = 0;
    if (!pluto && !g_fpga_swapping && g_fpga_has_rx_axi && fpga_read_ctrl_phys(DVBT_RX_BASE, DVBT_RX_MAGIC, &v) == 0) {
        rx_ctrl = (long long)v;
    }
    if (!g_fpga_swapping && d->fpga && d->fpga->regs) {
        tx_ctrl = (long long)d->fpga->regs[TX_REG_CTRL];
    } else if (!g_fpga_swapping && g_fpga_has_tx_axi && fpga_read_ctrl_phys(0x43C40000U, DVBT_TX_MAGIC, &v) == 0) {
        tx_ctrl = (long long)v;
    }

    pthread_mutex_lock(&d->lock);
    int disarmed = d->sdr_disarmed;
    int tx_on_air = d->on_air;
    int tx_armed = (!disarmed && d->want_run && !d->inhibit) ? 1 : 0;
    int tx_inhibit = d->inhibit;
    pthread_mutex_unlock(&d->lock);

    int armed = (!disarmed && (rx_run || !rx_inst)) ? 1 : 0;
    int ext_ready = (disarmed && !rx_run && !tx_on_air && (rx_ctrl <= 0) && (tx_ctrl <= 0)) ? 1 : 0;

    long long hw_rx_fs = -1, hw_tx_fs = -1, hw_rx_fir = -1, hw_tx_fir = -1;
    int hw_clock_ok = 1;
    if (!disarmed) {
        (void)sysfs_read_ll("in_voltage_sampling_frequency", &hw_rx_fs);
        (void)sysfs_read_ll("out_voltage_sampling_frequency", &hw_tx_fs);
        (void)sysfs_read_ll("in_voltage_filter_fir_en", &hw_rx_fir);
        (void)sysfs_read_ll("out_voltage_filter_fir_en", &hw_tx_fir);
        if ((hw_rx_fs >= 0 && llabs(hw_rx_fs - 6857143LL) > 50LL) ||
            (hw_tx_fs >= 0 && llabs(hw_tx_fs - 6857143LL) > 50LL) ||
            (hw_rx_fir > 0) || (hw_tx_fir > 0)) {
            hw_clock_ok = 0;
        }
    }

    char rf_live[16] = "", rf_uboot[16] = "";
    detect_rf_channel_mode(rf_live, sizeof(rf_live), rf_uboot, sizeof(rf_uboot));
    int rf_reboot_pending = (rf_live[0] && rf_uboot[0] && strcmp(rf_live, rf_uboot) != 0) ? 1 : 0;

    const char* summary =
        ext_ready ? "Disarmed — External SDR Ready (RX & TX stopped, FPGA bypass)" :
        disarmed  ? "Disarmed — External SDR Mode" :
        (armed && !hw_clock_ok) ? "DVB-T Armed — AD9363A Clock/FIR Drift Detected (click Re-Arm)" :
        armed     ? "DVB-T Armed (RX + TX Services Active)" :
                    "RX Daemon Stopped — Re-Arm to Restore DVB-T Services";

    snprintf(out, sz,
             "{\"ok\":true,\"armed\":%s,\"disarmed\":%s,\"external_sdr_ready\":%s,"
             "\"rx_installed\":%s,\"rx_running\":%s,\"tx_armed\":%s,\"tx_on_air\":%s,\"tx_inhibit\":%s,"
             "\"rx_ctrl\":%lld,\"tx_ctrl\":%lld,"
             "\"hw_rx_fs_hz\":%lld,\"hw_tx_fs_hz\":%lld,\"hw_rx_fir\":%lld,\"hw_tx_fir\":%lld,\"hw_clock_ok\":%s,"
             "\"rf_mode_live\":\"%s\",\"rf_mode_uboot\":\"%s\",\"rf_mode_reboot_pending\":%s,"
             "\"summary\":\"%s\"}",
             armed ? "true" : "false",
             disarmed ? "true" : "false",
             ext_ready ? "true" : "false",
             rx_inst ? "true" : "false",
             rx_run ? "true" : "false",
             tx_armed ? "true" : "false",
             tx_on_air ? "true" : "false",
             tx_inhibit ? "true" : "false",
             rx_ctrl, tx_ctrl,
             hw_rx_fs, hw_tx_fs, hw_rx_fir, hw_tx_fir,
             hw_clock_ok ? "true" : "false",
             rf_live, rf_uboot, rf_reboot_pending ? "true" : "false",
             summary);
}

static void json_escape_copy(const char* src, char* dst, size_t dst_sz) {
    size_t j = 0;
    if (!dst || dst_sz == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    for (size_t i = 0; src[i] && j + 2 < dst_sz; ++i) {
        unsigned char c = (unsigned char)src[i];
        if (c == '"' || c == '\\') {
            if (j + 2 >= dst_sz) break;
            dst[j++] = '\\';
            dst[j++] = (char)c;
        } else if (c >= 0x20) {
            dst[j++] = (char)c;
        }
    }
    dst[j] = '\0';
}

static void build_fpga_cores_json(char* out, size_t sz) {
    FpgaCoreInfo cores[FPGA_CORES_MAX];
    int n = fpga_cores_scan(cores, FPGA_CORES_MAX);
    int supported = fpga_cores_mgr_available();
    char mgr_state[48] = "";
    (void)fpga_core_read_text(FPGA_MGR_DIR "/state", mgr_state, sizeof(mgr_state));

    char active_id[48] = "";
    if (g_active_fpga_core_id[0]) {
        snprintf(active_id, sizeof(active_id), "%s", g_active_fpga_core_id);
    } else if (fpga_core_read_text(FPGA_ACTIVE_FILE, active_id, sizeof(active_id)) != 0 || !active_id[0]) {
        if (n > 0) snprintf(active_id, sizeof(active_id), "%s", cores[0].id);
    }

    char err_esc[256];
    json_escape_copy(g_fpga_swap_last_err, err_esc, sizeof(err_esc));
    char st_esc[64];
    json_escape_copy(mgr_state, st_esc, sizeof(st_esc));

    size_t pos = 0;
    pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
                            "{\"ok\":true,\"supported\":%s,\"swapping\":%s,"
                            "\"active_id\":\"%s\",\"mgr_state\":\"%s\","
                            "\"dvbt_rx_axi\":%s,\"dvbt_tx_axi\":%s,"
                            "\"last_error\":\"%s\",\"cores\":[",
                            supported ? "true" : "false",
                            g_fpga_swapping ? "true" : "false",
                            active_id, st_esc,
                            g_fpga_has_rx_axi ? "true" : "false",
                            g_fpga_has_tx_axi ? "true" : "false",
                            err_esc);
    for (int i = 0; i < n; ++i) {
        char name_esc[192], desc_esc[384];
        json_escape_copy(cores[i].name, name_esc, sizeof(name_esc));
        json_escape_copy(cores[i].description, desc_esc, sizeof(desc_esc));
        int is_act = (strcmp(cores[i].id, active_id) == 0) ? 1 : 0;
        pos += (size_t)snprintf(out + pos, (pos < sz) ? (sz - pos) : 0,
                                "%s{\"id\":\"%s\",\"name\":\"%s\",\"version\":\"%s\",\"hybrid\":%s,\"description\":\"%s\","
                                "\"rx_modes\":%s,\"tx_modes\":%s,"
                                "\"maia\":%s,\"dvbt_rx_axi\":%s,\"dvbt_tx_axi\":%s,"
                                "\"size_bytes\":%llu,\"active\":%s}",
                                (i > 0) ? "," : "",
                                cores[i].id, name_esc, cores[i].version, cores[i].hybrid ? "true" : "false", desc_esc,
                                cores[i].rx_modes, cores[i].tx_modes,
                                cores[i].maia ? "true" : "false",
                                cores[i].dvbt_rx_axi ? "true" : "false",
                                cores[i].dvbt_tx_axi ? "true" : "false",
                                (unsigned long long)cores[i].size_bytes,
                                is_act ? "true" : "false");
    }
    snprintf(out + pos, (pos < sz) ? (sz - pos) : 0, "]}");
}

static int admin_hotswap_fpga_core(TxDaemon* d, const char* target_id, int set_default,
                                   char* err_out, size_t err_sz) {
    if (!fpga_core_id_safe(target_id)) {
        snprintf(err_out, err_sz, "Invalid FPGA core id");
        return -400;
    }
    pthread_mutex_lock(&d->lock);
    int tx_busy = d->on_air;
    pthread_mutex_unlock(&d->lock);
    if (tx_busy) {
        snprintf(err_out, err_sz, "Cannot hot-swap FPGA core while TX is ON AIR — stop transmitting first");
        return -409;
    }
    if (pthread_mutex_trylock(&g_fpga_swap_mu) != 0) {
        snprintf(err_out, err_sz, "Another FPGA core hot-swap is already in progress");
        return -409;
    }

    FpgaCoreInfo cores[FPGA_CORES_MAX];
    int n = fpga_cores_scan(cores, FPGA_CORES_MAX);
    const FpgaCoreInfo* target = NULL;
    for (int i = 0; i < n; ++i) {
        if (strcmp(cores[i].id, target_id) == 0) { target = &cores[i]; break; }
    }
    if (!target) {
        pthread_mutex_unlock(&g_fpga_swap_mu);
        snprintf(err_out, err_sz, "FPGA core '%s' not found in %s", target_id, FPGA_CORES_DIR);
        return -404;
    }

    g_fpga_swapping = 1;
    g_fpga_swap_last_err[0] = '\0';

    // 1. Disarm DVB-T cleanly & unmap /dev/mem before reprogramming PL
    sdr_disarm_for_external(d);
    if (d->fpga) tx_fpga_close(d->fpga);

    // 2. Execute live Zynq fpga_manager hot-swap + driver unbind/rebind + RF safety mute
    char swap_err[192] = "";
    int rc = fpga_core_execute_hotswap(target, set_default, d->rx_port, swap_err, sizeof(swap_err));
    if (rc != 0) {
        snprintf(g_fpga_swap_last_err, sizeof(g_fpga_swap_last_err), "%s", swap_err);
        snprintf(err_out, err_sz, "%s", swap_err);
        g_fpga_swapping = 0;
        pthread_mutex_unlock(&g_fpga_swap_mu);
        return -500;
    }

    // 3. Update active core flags & re-open DVB-T TX AXI + arm if target supports DVB-T
    g_fpga_has_rx_axi = target->dvbt_rx_axi;
    g_fpga_has_tx_axi = target->dvbt_tx_axi;
    g_fpga_has_maia   = target->maia;
    g_fpga_hybrid_v2  = probe_rx_fpga_hybrid_v2();
    snprintf(g_active_fpga_core_id, sizeof(g_active_fpga_core_id), "%.47s", target->id);

    if (target->dvbt_tx_axi && d->fpga && g_tx_fpga_base != 0) {
        (void)tx_fpga_open(d->fpga, g_tx_fpga_base);
        sdr_arm_dvbt(d);
    } else {
        pthread_mutex_lock(&d->lock);
        d->sdr_disarmed = 1;
        d->want_run = 0;
        d->auto_key = 0;
        snprintf(d->status_msg, sizeof(d->status_msg),
                 "FPGA Core Active: %.95s (DVB-T Standby)", target->name);
        pthread_mutex_unlock(&d->lock);
    }

    g_fpga_swapping = 0;
    pthread_mutex_unlock(&g_fpga_swap_mu);
    return 0;
}

#define DVBT_SEC_HDRS \
    "X-Content-Type-Options: nosniff\r\n" \
    "X-Frame-Options: SAMEORIGIN\r\n" \
    "Referrer-Policy: no-referrer\r\n"

static void serve_static_file(DvbtConn* fd, const char* path, const char* ctype, int inject_flags) {
    fd->keep_alive = 0;
    FILE* f = fopen(path, "rb");
    if (!f) {
        const char* r = "HTTP/1.1 404 Not Found\r\n" DVBT_SEC_HDRS "Content-Length: 9\r\nConnection: close\r\n\r\nNot Found";
        send_all(fd, r, strlen(r));
        return;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 0 || sz > 4 * 1024 * 1024) { fclose(f); return; }

    if (inject_flags) {
        char* data = (char*)malloc((size_t)sz + 1);
        if (data) {
            size_t nr = fread(data, 1, (size_t)sz, f);
            fclose(f);
            data[nr] = '\0';
            const char* tag = (inject_flags & 2)
                ? "<script>window.__DVBT_SINGLE_PORT__=1;window.__DVBT_VIA_CF__=1;</script>"
                : "<script>window.__DVBT_SINGLE_PORT__=1;</script>";
            size_t tag_len = strlen(tag);
            const char* ins = strcasestr(data, "<head>");
            size_t split = ins ? (size_t)((ins + 6) - data) : 0;
            char hdr[512];
            int hl = snprintf(hdr, sizeof(hdr),
                              "HTTP/1.1 200 OK\r\nContent-Type: %s\r\n"
                              DVBT_SEC_HDRS
                              "Content-Length: %zu\r\nCache-Control: no-store, no-cache, must-revalidate, private\r\nConnection: close\r\n\r\n",
                              ctype, nr + tag_len);
            if (hl > 0 && (size_t)hl < sizeof(hdr)) {
                send_all(fd, hdr, (size_t)hl);
                if (split > 0) send_all(fd, data, split);
                send_all(fd, tag, tag_len);
                if (nr > split) send_all(fd, data + split, nr - split);
            }
            free(data);
            return;
        }
    }

    char hdr[512];
    const char* cc = (ctype && (strstr(ctype, "javascript") || strstr(ctype, "wasm"))) ? "public, max-age=300" : "no-cache";
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 200 OK\r\nContent-Type: %s\r\n"
                      DVBT_SEC_HDRS
                      "Content-Length: %ld\r\nCache-Control: %s\r\nConnection: close\r\n\r\n",
                      ctype, sz, cc);
    if (hl <= 0 || (size_t)hl >= sizeof(hdr)) { fclose(f); return; }
    send_all(fd, hdr, (size_t)hl);
    uint8_t buf[32768];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) send_all(fd, buf, n);
    fclose(f);
}

static void serve_login_page(DvbtConn* fd, int allow_register) {
    fd->keep_alive = 0;
    char html[8192];
    int n = snprintf(html, sizeof(html),
        "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
        "<title>Tezuka · DVB-T Sign In</title>"
        "<style>"
        "body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:20px;"
        "background:#111214;color:#f1f2f4;font-family:system-ui,-apple-system,sans-serif;}"
        ".box{width:100%%;max-width:390px;background:#1b1d20;border:1px solid #30343a;border-radius:12px;"
        "padding:24px;box-shadow:0 12px 32px rgba(0,0,0,.45);}"
        "h1{margin:0 0 4px;font-size:1.1rem;}p{margin:0 0 14px;font-size:.82rem;color:#9aa0a8;}"
        ".tabs{display:%s;gap:6px;margin-bottom:16px;}"
        ".tab{flex:1;background:#141518;color:#9aa0a8;border:1px solid #30343a;border-radius:8px;padding:8px;"
        "font-size:.84rem;font-weight:600;cursor:pointer;}"
        ".tab.on{background:#F5B301;color:#1a1500;border-color:#F5B301;}"
        "label{display:block;font-size:.76rem;color:#9aa0a8;margin-bottom:4px;}"
        "input[type=text],input[type=password]{width:100%%;box-sizing:border-box;background:#121316;color:#f1f2f4;"
        "border:1px solid #363b42;border-radius:8px;padding:9px 11px;font-size:.9rem;margin-bottom:11px;}"
        ".rem{display:flex;align-items:center;gap:8px;font-size:.82rem;color:#9aa0a8;margin-bottom:14px;cursor:pointer;}"
        "button.sub{width:100%%;background:#F5B301;color:#1a1500;border:0;border-radius:8px;padding:10px 14px;"
        "font-size:.92rem;font-weight:700;cursor:pointer;}button:disabled{opacity:.6;}"
        ".hint{font-size:.75rem;color:#9aa0a8;margin:-6px 0 11px;}"
        ".err{margin-top:10px;font-size:.82rem;color:#ff6b5b;min-height:1.1em;}"
        ".ok{margin-top:10px;font-size:.82rem;color:#46d39a;}"
        "</style></head><body><div class=\"box\">"
        "<h1>Tezuka &middot; DVB-T</h1><p>Sign in to continue</p>"
        "<div class=\"tabs\"><button type=\"button\" class=\"tab on\" id=\"t-in\">Sign In</button>"
        "<button type=\"button\" class=\"tab\" id=\"t-reg\">Request Account</button></div>"
        "<form id=\"f-in\">"
        "<label>Username</label><input type=\"text\" id=\"u\" autocomplete=\"username\" required autofocus>"
        "<label>Password</label><input type=\"password\" id=\"p\" autocomplete=\"current-password\" required>"
        "<label class=\"rem\"><input type=\"checkbox\" id=\"r\" checked> Remember this browser (7 days)</label>"
        "<button type=\"submit\" class=\"sub\" id=\"b\">Sign In</button><div class=\"err\" id=\"e\"></div></form>"
        "<form id=\"f-reg\" style=\"display:none;\">"
        "<label>Username (3–24 chars)</label><input type=\"text\" id=\"ru\" autocomplete=\"username\" required>"
        "<label>Callsign (required)</label><input type=\"text\" id=\"rc\" placeholder=\"e.g. W7ABC\" required>"
        "<label>Name (required)</label><input type=\"text\" id=\"rn\" placeholder=\"First name\" required>"
        "<label>Password</label><input type=\"password\" id=\"rp\" autocomplete=\"new-password\" required>"
        "<div class=\"hint\">8+ chars with uppercase, lowercase, and a number</div>"
        "<label>Confirm Password</label><input type=\"password\" id=\"rp2\" autocomplete=\"new-password\" required>"
        "<button type=\"submit\" class=\"sub\" id=\"rb\">Submit Access Request</button>"
        "<div class=\"err\" id=\"re\"></div><div class=\"ok\" id=\"ro\"></div></form>"
        "</div><script>"
        "const fin=document.getElementById('f-in'),freg=document.getElementById('f-reg');"
        "const tin=document.getElementById('t-in'),treg=document.getElementById('t-reg');"
        "tin.onclick=()=>{fin.style.display='block';freg.style.display='none';tin.classList.add('on');treg.classList.remove('on');};"
        "treg.onclick=()=>{fin.style.display='none';freg.style.display='block';treg.classList.add('on');tin.classList.remove('on');};"
        "fin.onsubmit=async(ev)=>{ev.preventDefault();const b=document.getElementById('b'),e=document.getElementById('e');"
        "b.disabled=true;e.textContent='';try{const res=await fetch('/api/auth/login',{method:'POST',headers:{'Content-Type':'application/json'},"
        "body:JSON.stringify({username:document.getElementById('u').value.trim(),password:document.getElementById('p').value,remember:document.getElementById('r').checked})});"
        "const j=await res.json().catch(()=>({}));if(!res.ok||!j.ok){e.textContent=j.error||'Invalid username or password';b.disabled=false;return;}"
        "try{if(j.token)localStorage.setItem('dvbt_auth_token',j.token);}catch(_){}location.reload();"
        "}catch(ex){e.textContent='Sign in failed: '+ex.message;b.disabled=false;}};"
        "freg.onsubmit=async(ev)=>{ev.preventDefault();const rb=document.getElementById('rb'),re=document.getElementById('re'),ro=document.getElementById('ro');"
        "re.textContent='';ro.textContent='';const pw=document.getElementById('rp').value,pw2=document.getElementById('rp2').value;"
        "if(pw!==pw2){re.textContent='Passwords do not match';return;}rb.disabled=true;"
        "try{const res=await fetch('/api/auth/register',{method:'POST',headers:{'Content-Type':'application/json'},"
        "body:JSON.stringify({username:document.getElementById('ru').value.trim(),callsign:document.getElementById('rc').value.trim(),"
        "note:document.getElementById('rn').value.trim(),password:pw})});const j=await res.json().catch(()=>({}));"
        "if(!res.ok||!j.ok){re.textContent=j.error||'Registration failed';rb.disabled=false;return;}"
        "ro.textContent=j.message||'Request submitted — awaiting admin approval.';freg.reset();rb.disabled=false;"
        "}catch(ex){re.textContent='Request failed: '+ex.message;rb.disabled=false;}};"
        "</script></body></html>",
        allow_register ? "flex" : "none");
    if (n < 0) return;
    if ((size_t)n >= sizeof(html)) n = (int)(sizeof(html) - 1);
    char hdr[512];
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                      DVBT_SEC_HDRS
                      "Content-Length: %d\r\nCache-Control: no-store, no-cache, must-revalidate, private\r\n"
                      "Connection: close\r\n\r\n", n);
    if (hl > 0 && (size_t)hl < sizeof(hdr)) {
        send_all(fd, hdr, (size_t)hl);
        send_all(fd, html, (size_t)n);
    }
}

static void serve_remote_locked_page(DvbtConn* fd) {
    fd->keep_alive = 0;
    static const char html[] =
        "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
        "<title>Tezuka DVB-T — Remote Access Locked</title>"
        "<style>"
        "body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:20px;"
        "background:#111214;color:#f1f2f4;font-family:system-ui,-apple-system,sans-serif;}"
        ".box{width:100%;max-width:440px;background:#1b1d20;border:1px solid #59352a;border-radius:12px;"
        "padding:24px;box-shadow:0 12px 32px rgba(0,0,0,.45);}"
        ".badge{display:inline-block;padding:3px 9px;border-radius:999px;font-size:.74rem;font-weight:700;"
        "background:rgba(255,107,91,.16);color:#ff6b5b;border:1px solid rgba(255,107,91,.4);margin-bottom:10px;}"
        "h1{margin:0 0 8px;font-size:1.12rem;}p{margin:0 0 12px;font-size:.86rem;line-height:1.5;color:#b8bec6;}"
        "ol{margin:0 0 16px;padding-left:20px;font-size:.84rem;line-height:1.6;color:#d6dbe2;}"
        "code{background:#121316;border:1px solid #30343a;border-radius:4px;padding:1px 5px;font-size:.8rem;color:#f5b301;}"
        "button{width:100%;background:#F5B301;color:#1a1500;border:0;border-radius:8px;padding:10px 14px;"
        "font-size:.9rem;font-weight:700;cursor:pointer;}"
        "</style></head><body><div class=\"box\">"
        "<div class=\"badge\">SECURITY LOCK</div>"
        "<h1>Remote Access Locked</h1>"
        "<p>Password protection is not yet enabled on this LibreSDR. To protect RF transmit and station controls, "
        "remote access (Cloudflare Tunnel / reverse proxy / internet) is automatically blocked on fresh installs.</p>"
        "<ol>"
        "<li>Connect from your <b>local network (LAN)</b> using <code>http://&lt;sdr-ip&gt;/</code> or <code>http://&lt;sdr-ip&gt;:8089/</code>.</li>"
        "<li>Open <b>Operator &rarr; Access Control &amp; Account Review</b>.</li>"
        "<li>Create an admin username &amp; strong password and click <b>Enable Password Protection</b>.</li>"
        "<li>Reload this page to sign in.</li>"
        "</ol>"
        "<button type=\"button\" onclick=\"location.reload()\">Reload</button>"
        "</div></body></html>";
    char hdr[512];
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 403 Forbidden\r\nContent-Type: text/html; charset=utf-8\r\n"
                      DVBT_SEC_HDRS
                      "Content-Length: %zu\r\nCache-Control: no-store, no-cache, must-revalidate, private\r\n"
                      "Connection: close\r\n\r\n", sizeof(html) - 1);
    if (hl > 0 && (size_t)hl < sizeof(hdr)) {
        send_all(fd, hdr, (size_t)hl);
        send_all(fd, html, sizeof(html) - 1);
    }
}

// GET /pair: 6-digit pairing code (for mobile/desktop app) and paired devices list.
static void serve_pair_page(DvbtConn* fd) {
    fd->keep_alive = 0;
    static const char html[] =
        "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
        "<title>Tezuka &middot; DVB-T Pairing Code</title><style>"
        "body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:20px;background:#111214;color:#f1f2f4;font-family:system-ui,-apple-system,sans-serif;}"
        ".box{width:100%;max-width:440px;background:#1b1d20;border:1px solid #30343a;border-radius:12px;padding:24px;box-shadow:0 12px 32px rgba(0,0,0,.45);}"
        "h1{margin:0 0 4px;font-size:1.1rem;}h2{margin:18px 0 8px;font-size:.9rem;}p{margin:0 0 14px;font-size:.82rem;color:#9aa0a8;line-height:1.45;}"
        ".code{font:700 2.6rem ui-monospace,monospace;letter-spacing:.25em;text-align:center;margin:14px 0;color:#F5B301;}"
        ".row{display:flex;align-items:center;justify-content:space-between;gap:10px;font-size:.82rem;padding:7px 0;border-top:1px solid #30343a;}"
        ".row button,.act{background:#141518;color:#f1f2f4;border:1px solid #30343a;border-radius:6px;padding:5px 10px;cursor:pointer;font-size:.8rem;}"
        ".act:hover,.row button:hover{border-color:#F5B301;color:#F5B301;}"
        ".bar{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;}"
        "a{color:#F5B301;text-decoration:none;font-size:.82rem;}"
        "</style></head><body><div class=\"box\">"
        "<div class=\"bar\"><h1>Tezuka &middot; DVB-T Pairing Code</h1><a href=\"/\">&larr; Dashboard</a></div>"
        "<div class=\"code\" id=\"code\">------</div><p id=\"t\"></p>"
        "<div class=\"bar\"><h2>Paired devices</h2><button type=\"button\" class=\"act\" id=\"cp\" style=\"display:none;\">Copy code</button></div>"
        "<div id=\"dl\"></div>"
        "</div><script>"
        "const $=id=>document.getElementById(id);"
        "let tok='',curCode='';try{tok=localStorage.getItem('dvbt_auth_token')||'';}catch(_){}"
        "const H=tok?{Authorization:'Bearer '+tok}:{};"
        "$('cp').onclick=async()=>{if(!curCode)return;try{await navigator.clipboard.writeText(curCode);$('cp').textContent='Copied!';setTimeout(()=>{$('cp').textContent='Copy code';},1500);}catch(_){}};"
        "async function code(){try{const r=await fetch('/api/pair/code',{cache:'no-store',credentials:'same-origin',headers:H});const j=await r.json();"
        "if(!r.ok||!j.ok){curCode='';$('cp').style.display='none';$('code').textContent='------';$('t').textContent=j.error||'Not available';return;}"
        "if(!j.code_required){curCode='';$('cp').style.display='none';$('code').textContent='------';$('t').textContent='No device is paired yet: on the local network the first app or browser pairs without a code.';return;}"
        "curCode=j.code||'';$('cp').style.display=curCode?'':'none';$('code').textContent=curCode||'------';"
        "$('t').textContent='Enter this code in your DVB-T app to pair. Single-use, rotates every 10 minutes ('+Math.max(1,Math.ceil((j.expires_in||0)/60))+' min left).';"
        "}catch(x){$('t').textContent='Board not reachable';}}"
        "async function devs(){const el=$('dl');try{const r=await fetch('/api/pair/devices',{cache:'no-store',credentials:'same-origin',headers:H});"
        "if(!r.ok){el.textContent='Sign in as an administrator or open from a paired device to manage paired devices.';return;}"
        "const j=await r.json();el.textContent='';"
        "const list=j.devices||[];if(!list.length){el.textContent='No devices paired yet.';return;}"
        "list.forEach(d=>{const row=document.createElement('div');row.className='row';"
        "const sp=document.createElement('span');sp.textContent=d.name+(d.self?' (this device)':'');"
        "const bt=document.createElement('button');bt.textContent='Unpair';"
        "bt.onclick=async()=>{if(!confirm('Unpair '+d.name+'?'))return;"
        "await fetch('/api/pair/unpair',{method:'POST',credentials:'same-origin',headers:Object.assign({'Content-Type':'application/json'},H),body:JSON.stringify({id:d.id})});devs();code();};"
        "row.appendChild(sp);row.appendChild(bt);el.appendChild(row);});"
        "}catch(x){el.textContent='';}}"
        "code();devs();setInterval(code,5000);"
        "</script></body></html>";
    char hdr[512];
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                      DVBT_SEC_HDRS
                      "Content-Length: %zu\r\nCache-Control: no-store, no-cache, must-revalidate, private\r\n"
                      "Connection: close\r\n\r\n", sizeof(html) - 1);
    if (hl > 0 && (size_t)hl < sizeof(hdr)) {
        send_all(fd, hdr, (size_t)hl);
        send_all(fd, html, sizeof(html) - 1);
    }
}

static const char* first_existing(const char* a, const char* b, const char* c) {
    if (a && access(a, R_OK) == 0) return a;
    if (b && access(b, R_OK) == 0) return b;
    if (c && access(c, R_OK) == 0) return c;
    return a;
}

typedef struct {
    DvbtConn  conn;
    int       upstream_port;
    int       bidi;
    TxDaemon* d;
    char*     fwd_req;
    size_t    fwd_len;
} RxProxyArg;

static int is_admin_or_station_callsign(const TxDaemon* d, const char* cs_clean) {
    if (!cs_clean || !cs_clean[0]) return 0;
    char st_call[32] = "";
    pthread_mutex_lock((pthread_mutex_t*)&d->lock);
    snprintf(st_call, sizeof(st_call), "%.31s", d->callsign);
    pthread_mutex_unlock((pthread_mutex_t*)&d->lock);
    if (st_call[0] && strcasecmp(st_call, cs_clean) == 0) return 1;
    DvbtUser users[DVBT_AUTH_MAX_USERS];
    int ucnt = dvbt_users_load(users);
    for (int i = 0; i < ucnt; ++i) {
        if (strcmp(users[i].role, "admin") == 0 && users[i].callsign[0] &&
            strcasecmp(users[i].callsign, cs_clean) == 0) {
            return 1;
        }
    }
    return 0;
}

static int is_maia_path(const char* path) {
    if (strcmp(path, "/waterfall") == 0 || strncmp(path, "/waterfall/", 11) == 0) return 1;
    if (strncmp(path, "/api/ad9361", 11) == 0) return 1;
    if (strncmp(path, "/api/spectrometer", 17) == 0) return 1;
    if (strncmp(path, "/api/ddc", 8) == 0) return 1;
    if (strncmp(path, "/api/recorder", 13) == 0) return 1;
    if (strncmp(path, "/api/time", 9) == 0) return 1;
    if (strncmp(path, "/api/versions", 13) == 0) return 1;
    if (strncmp(path, "/api/geoloc", 11) == 0) return 1;
    if (strncmp(path, "/api/iqengine", 13) == 0) return 1;
    if (strncmp(path, "/api/waterfall", 14) == 0) return 1;
    return 0;
}

static void* rx_proxy_thread(void* arg) {
    RxProxyArg* pa = (RxProxyArg*)arg;
    DvbtConn conn = pa->conn;
    int cfd = conn.fd;
    int upstream_port = pa->upstream_port;
    int bidi = pa->bidi;
    TxDaemon* d = pa->d;
    char* fwd = pa->fwd_req;
    size_t fwd_len = pa->fwd_len;
    free(pa);

    int ufd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (ufd < 0) {
        free(fwd); dvbt_conn_close(&conn);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return NULL;
    }
    struct timeval tv_c = {3, 0};
    setsockopt(ufd, SOL_SOCKET, SO_RCVTIMEO, &tv_c, sizeof(tv_c));
    setsockopt(ufd, SOL_SOCKET, SO_SNDTIMEO, &tv_c, sizeof(tv_c));

    struct sockaddr_in sa = {0};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons((uint16_t)upstream_port);
    if (connect(ufd, (struct sockaddr*)&sa, sizeof(sa)) != 0) {
        const char* r502 = "HTTP/1.1 502 Bad Gateway\r\nContent-Type: application/json\r\n"
                           DVBT_SEC_HDRS
                           "Access-Control-Allow-Origin: *\r\nContent-Length: 45\r\nConnection: close\r\n\r\n"
                           "{\"ok\":false,\"error\":\"Upstream daemon offline\"}";
        send_all(&conn, r502, strlen(r502));
        free(fwd); close(ufd); dvbt_conn_close(&conn);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return NULL;
    }

    send_all_fd(ufd, fwd, fwd_len);
    free(fwd);

    // Clear receive timeout for long-lived streams / WebSockets, add a 25 s send
    // timeout on cfd so paused/zombie browser tabs behind :8089/:8489 get reaped cleanly
    struct timeval tv0 = {0, 0};
    struct timeval tv_snd = {25, 0};
    setsockopt(ufd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));
    setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv_snd, sizeof(tv_snd));
    int one = 1;
    setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(ufd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    int sockbuf = 262144;
    setsockopt(cfd, SOL_SOCKET, SO_SNDBUF, &sockbuf, sizeof(sockbuf));
    setsockopt(ufd, SOL_SOCKET, SO_RCVBUF, &sockbuf, sizeof(sockbuf));

    uint8_t buf[32768];
    while (!g_stop) {
        int tls_pend = (bidi && dvbt_conn_has_pending(&conn)) ? 1 : 0;
        struct pollfd pfds[2] = {
            {.fd = ufd, .events = POLLIN},
            {.fd = cfd, .events = POLLIN}
        };
        int pr = tls_pend ? 1 : poll(pfds, 2, 1000);
        if (pr == 0) continue;
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (!tls_pend && (pfds[1].revents & (POLLHUP | POLLERR))) break;
        if (tls_pend || (pfds[1].revents & POLLIN)) {
            if (bidi) {
                ssize_t n = dvbt_conn_recv(&conn, buf, sizeof(buf));
                if (n <= 0) {
                    if (n < 0 && errno == EAGAIN) continue;
                    break;
                }
                size_t off = 0;
                while (off < (size_t)n) {
                    ssize_t w = send(ufd, buf + off, (size_t)n - off, MSG_NOSIGNAL);
                    if (w <= 0) { n = -1; break; }
                    off += (size_t)w;
                }
                if (n < 0) break;
            } else {
                char drain[64];
                ssize_t r = dvbt_conn_recv_nb(&conn, drain, sizeof(drain));
                if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) break;
            }
        }
        if (!tls_pend && (pfds[0].revents & (POLLIN | POLLHUP))) {
            ssize_t n = recv(ufd, buf, sizeof(buf), 0);
            if (n <= 0) break;
            if (dvbt_conn_send_all(&conn, buf, (size_t)n) != 0) break;
        }
    }

    close(ufd);
    dvbt_conn_close(&conn);
    pthread_mutex_lock(&d->lock);
    if (d->rx_proxy_active > 0) d->rx_proxy_active--;
    pthread_mutex_unlock(&d->lock);
    return NULL;
}

static void copy_hdr_line(const char* req, const char* hdr_end, const char* name, char* out, size_t out_sz) {
    out[0] = '\0';
    const char* h = strcasestr(req, name);
    if (h && hdr_end && h < hdr_end) {
        const char* e = strstr(h + 2, "\r\n");
        if (e && e <= hdr_end) {
            size_t n = (size_t)(e - (h + 2));
            if (n + 3 <= out_sz) {
                memcpy(out, h + 2, n);
                memcpy(out + n, "\r\n", 3);
            }
        }
    }
}

static int launch_rx_proxy(DvbtConn* cfd, TxDaemon* d, const char* method, const char* raw_path,
                           const char* req, const char* hdr_end, const char* body, size_t body_len,
                           const char* client_ip, int is_cf) {
    if (!dvbt_path_is_safe(raw_path)) return 0;
    pthread_mutex_lock(&d->lock);
    if (d->rx_proxy_active >= 64) {
        pthread_mutex_unlock(&d->lock);
        return 0;
    }
    d->rx_proxy_active++;
    int rx_port = d->rx_port;
    pthread_mutex_unlock(&d->lock);

    const char* raw_sub = raw_path + 3; // strip "/rx"
    char sub_buf[264];
    const char* sub_path = "/";
    if (raw_sub[0] == '/') {
        sub_path = raw_sub;
    } else if (raw_sub[0] == '?') {
        snprintf(sub_buf, sizeof(sub_buf), "/%s", raw_sub);
        sub_path = sub_buf;
    }
    char auth_hdr[160] = "", ck_hdr[512] = "", ct_hdr[128] = "", ip_hdr[160] = "";

    char tok_fwd[65];
    if (dvbt_auth_extract_token(req, raw_path, tok_fwd)) {
        snprintf(auth_hdr, sizeof(auth_hdr), "Authorization: Bearer %s\r\n", tok_fwd);
    } else {
        copy_hdr_line(req, hdr_end, "\r\nAuthorization:", auth_hdr, sizeof(auth_hdr));
    }
    copy_hdr_line(req, hdr_end, "\r\nCookie:", ck_hdr, sizeof(ck_hdr));
    copy_hdr_line(req, hdr_end, "\r\nContent-Type:", ct_hdr, sizeof(ct_hdr));
    if (client_ip && client_ip[0]) {
        if (is_cf) {
            snprintf(ip_hdr, sizeof(ip_hdr), "CF-Connecting-IP: %.47s\r\nX-Real-IP: %.47s\r\n", client_ip, client_ip);
        } else {
            snprintf(ip_hdr, sizeof(ip_hdr), "X-Real-IP: %.47s\r\n", client_ip);
        }
    }

    size_t cap = 1280 + body_len;
    char* fwd = (char*)malloc(cap);
    if (!fwd) {
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    // Always use Connection: close (bidi=0) on /rx/* reverse-proxy sockets!
    // Never pin a client/cloudflared pooled Keep-Alive socket to :8088 across
    // multiple HTTP requests, or subsequent requests for "/" or "/DVB-T/*" on
    // the same pooled connection would be misrouted to dvbt_rx_daemon (:8088)
    // and return 404 Not Found!
    int hl = snprintf(fwd, cap,
                      "%s %s HTTP/1.1\r\n"
                      "Host: 127.0.0.1:%d\r\n"
                      "%s%s%s%s"
                      "Content-Length: %zu\r\n"
                      "Connection: close\r\n\r\n",
                      method, sub_path, rx_port, auth_hdr, ck_hdr, ct_hdr, ip_hdr, body_len);
    if (hl < 0 || (size_t)hl + body_len > cap) {
        free(fwd);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    if (body_len > 0) memcpy(fwd + hl, body, body_len);

    RxProxyArg* pa = (RxProxyArg*)malloc(sizeof(RxProxyArg));
    if (!pa) {
        free(fwd);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    pa->conn = *cfd;
    pa->upstream_port = rx_port;
    pa->bidi = 0;
    pa->d = d;
    pa->fwd_req = fwd;
    pa->fwd_len = (size_t)hl + body_len;
    pthread_t tid;
    if (pthread_create(&tid, NULL, rx_proxy_thread, pa) != 0) {
        free(fwd); free(pa);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    pthread_detach(tid);
    return 1;
}

static int launch_maia_proxy(DvbtConn* cfd, TxDaemon* d, const char* method, const char* path, const char* raw_path,
                             const char* req, const char* hdr_end, const char* body, size_t body_len, int is_admin) {
    if (!dvbt_path_is_safe(raw_path)) return 0;
    pthread_mutex_lock(&d->lock);
    if (d->rx_proxy_active >= 64) {
        pthread_mutex_unlock(&d->lock);
        return 0;
    }
    d->rx_proxy_active++;
    int maia_port = d->maia_port;
    pthread_mutex_unlock(&d->lock);

    char ct_hdr[128] = "", acc_hdr[256] = "", ae_hdr[128] = "";
    char upg_hdr[96] = "", conn_hdr[96] = "", wsk_hdr[160] = "", wsv_hdr[64] = "", wsp_hdr[128] = "";
    copy_hdr_line(req, hdr_end, "\r\nContent-Type:", ct_hdr, sizeof(ct_hdr));
    copy_hdr_line(req, hdr_end, "\r\nAccept:", acc_hdr, sizeof(acc_hdr));
    copy_hdr_line(req, hdr_end, "\r\nAccept-Encoding:", ae_hdr, sizeof(ae_hdr));
    copy_hdr_line(req, hdr_end, "\r\nUpgrade:", upg_hdr, sizeof(upg_hdr));
    copy_hdr_line(req, hdr_end, "\r\nSec-WebSocket-Key:", wsk_hdr, sizeof(wsk_hdr));
    copy_hdr_line(req, hdr_end, "\r\nSec-WebSocket-Version:", wsv_hdr, sizeof(wsv_hdr));
    copy_hdr_line(req, hdr_end, "\r\nSec-WebSocket-Protocol:", wsp_hdr, sizeof(wsp_hdr));
    int is_ws = (upg_hdr[0] && wsk_hdr[0] && (is_admin || strcmp(path, "/waterfall") == 0));
    if (is_ws) snprintf(conn_hdr, sizeof(conn_hdr), "Connection: Upgrade\r\n");
    else snprintf(conn_hdr, sizeof(conn_hdr), "Connection: close\r\n");

    size_t cap = 1536 + body_len;
    char* fwd = (char*)malloc(cap);
    if (!fwd) {
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    int hl = is_ws
        ? snprintf(fwd, cap,
                   "%s %s HTTP/1.1\r\n"
                   "Host: 127.0.0.1:%d\r\n"
                   "%s%s%s%s%s\r\n",
                   method, raw_path, maia_port, upg_hdr, conn_hdr, wsk_hdr, wsv_hdr, wsp_hdr)
        : snprintf(fwd, cap,
                   "%s %s HTTP/1.1\r\n"
                   "Host: 127.0.0.1:%d\r\n"
                   "%s%s%s"
                   "Content-Length: %zu\r\n"
                   "%s\r\n",
                   method, raw_path, maia_port, ct_hdr, acc_hdr, ae_hdr, body_len, conn_hdr);
    if (hl < 0 || (size_t)hl + body_len > cap) {
        free(fwd);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    if (!is_ws && body_len > 0) memcpy(fwd + hl, body, body_len);

    RxProxyArg* pa = (RxProxyArg*)malloc(sizeof(RxProxyArg));
    if (!pa) {
        free(fwd);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    pa->conn = *cfd;
    pa->upstream_port = maia_port;
    pa->bidi = is_ws ? 1 : 0;
    pa->d = d;
    pa->fwd_req = fwd;
    pa->fwd_len = (size_t)hl + (is_ws ? 0 : body_len);
    pthread_t tid;
    if (pthread_create(&tid, NULL, rx_proxy_thread, pa) != 0) {
        free(fwd); free(pa);
        pthread_mutex_lock(&d->lock); if (d->rx_proxy_active > 0) d->rx_proxy_active--; pthread_mutex_unlock(&d->lock);
        return 0;
    }
    pthread_detach(tid);
    return 1;
}

static void send_json_ex(DvbtConn* fd, int code, const char* status, const char* extra_hdr, const char* j) {
    char hdr[640];
    size_t blen = strlen(j);
    int ka = (fd && fd->keep_alive) ? 1 : 0;
    int hl = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 %d %s\r\nContent-Type: application/json\r\n"
                      DVBT_SEC_HDRS
                      "Access-Control-Allow-Origin: *\r\n"
                      "%s"
                      "Content-Length: %zu\r\nCache-Control: no-store, no-cache, must-revalidate, private\r\n"
                      "Connection: %s\r\n%s\r\n",
                      code, status, extra_hdr ? extra_hdr : "", blen,
                      ka ? "keep-alive" : "close",
                      ka ? "Keep-Alive: timeout=15, max=200\r\n" : "");
    if (hl > 0 && (size_t)hl < sizeof(hdr)) {
        // Coalesce header + body into one TLS record / TCP send to avoid extra framing & Delayed-ACK
        if ((size_t)hl + blen <= 4096) {
            char out[4096];
            memcpy(out, hdr, (size_t)hl);
            memcpy(out + hl, j, blen);
            send_all(fd, out, (size_t)hl + blen);
        } else {
            send_all(fd, hdr, (size_t)hl);
            send_all(fd, j, blen);
        }
    }
}

static void send_json(DvbtConn* fd, const char* j) {
    send_json_ex(fd, 200, "OK", NULL, j);
}

// ============================================================================
// Minimal RFC 6455 WebSocket Binary Ingest (/ws/tx) for Browser WebCodecs TX
// ============================================================================
static inline uint32_t sha1_rol(uint32_t v, int bits) { return (v << bits) | (v >> (32 - bits)); }

static void sha1_digest(const uint8_t* msg, size_t len, uint8_t out[20]) {
    uint32_t h0 = 0x67452301U, h1 = 0xEFCDAB89U, h2 = 0x98BADCFEU, h3 = 0x10325476U, h4 = 0xC3D2E1F0U;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    size_t padded = ((len + 9 + 63) / 64) * 64;
    uint8_t* buf = (uint8_t*)calloc(padded, 1);
    if (!buf) return;
    memcpy(buf, msg, len);
    buf[len] = 0x80;
    for (int i = 0; i < 8; ++i) buf[padded - 1 - i] = (uint8_t)((bit_len >> (i * 8)) & 0xFFU);
    for (size_t off = 0; off < padded; off += 64) {
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            w[i] = ((uint32_t)buf[off + 4*i] << 24) | ((uint32_t)buf[off + 4*i + 1] << 16) |
                   ((uint32_t)buf[off + 4*i + 2] << 8) | (uint32_t)buf[off + 4*i + 3];
        }
        for (int i = 16; i < 80; ++i) w[i] = sha1_rol(w[i-3] ^ w[i-8] ^ w[i-14] ^ w[i-16], 1);
        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; ++i) {
            uint32_t f, k;
            if (i < 20)      { f = (b & c) | ((~b) & d); k = 0x5A827999U; }
            else if (i < 40) { f = b ^ c ^ d;            k = 0x6ED9EBA1U; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCU; }
            else             { f = b ^ c ^ d;            k = 0xCA62C1D6U; }
            uint32_t t = sha1_rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = sha1_rol(b, 30); b = a; a = t;
        }
        h0 += a; h1 += b; h2 += c; h3 += d; h4 += e;
    }
    free(buf);
    uint32_t hs[5] = {h0, h1, h2, h3, h4};
    for (int i = 0; i < 5; ++i) {
        out[4*i]     = (uint8_t)(hs[i] >> 24);
        out[4*i + 1] = (uint8_t)(hs[i] >> 16);
        out[4*i + 2] = (uint8_t)(hs[i] >> 8);
        out[4*i + 3] = (uint8_t)(hs[i] & 0xFFU);
    }
}

static void base64_encode_20(const uint8_t in[20], char out[32]) {
    static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int j = 0;
    for (int i = 0; i < 20; i += 3) {
        uint32_t v = ((uint32_t)in[i] << 16) |
                     ((i + 1 < 20 ? (uint32_t)in[i + 1] : 0U) << 8) |
                     (i + 2 < 20 ? (uint32_t)in[i + 2] : 0U);
        out[j++] = tbl[(v >> 18) & 63];
        out[j++] = tbl[(v >> 12) & 63];
        out[j++] = (i + 1 < 20) ? tbl[(v >> 6) & 63] : '=';
        out[j++] = (i + 2 < 20) ? tbl[v & 63] : '=';
    }
    out[j] = '\0';
}

static int ws_recv_exact(DvbtConn* c, uint8_t* buf, size_t n) {
    size_t got = 0;
    while (got < n && !g_stop) {
        if (!dvbt_conn_has_pending(c)) {
            struct pollfd pfd = {.fd = c->fd, .events = POLLIN};
            int pr = poll(&pfd, 1, 500);
            if (pr == 0) continue;
            if (pr < 0) {
                if (errno == EINTR) continue;
                return -1;
            }
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;
        }
        ssize_t r = dvbt_conn_recv(c, buf + got, n - got);
        if (r < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            return -1;
        }
        if (r == 0) return -1;
        got += (size_t)r;
    }
    return (got == n) ? 0 : -1;
}

typedef struct {
    DvbtConn conn;
    TxDaemon* d;
    int is_hevc;
    int force_ffmpeg;
} WsClientArg;

static int spawn_ws_remux(const char* bin, int cur_mux, int vbr, int is_hevc, int tport, pid_t* out_pid) {
    *out_pid = -1;
    if (!bin) return -1;
    int pfd[2];
    if (pipe(pfd) != 0) return -1;
    char mux_str[32], tcp_url[64];
    snprintf(mux_str, sizeof(mux_str), "%d", cur_mux);
    snprintf(tcp_url, sizeof(tcp_url), "tcp://127.0.0.1:%d", tport);

    pid_t pid = fork();
    if (pid == 0) {
        dup2(pfd[0], STDIN_FILENO);
        close(pfd[0]); close(pfd[1]);
        int dn = open("/dev/null", O_WRONLY);
        if (dn >= 0) { dup2(dn, STDOUT_FILENO); close(dn); }
        if (is_hevc) {
            execl(bin, "ffmpeg_remux",
                  "-hide_banner", "-nostats", "-loglevel", "warning",
                  "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
                  "-probesize", "524288", "-analyzeduration", "1200000",
                  "-f", "mpegts", "-i", "pipe:0",
                  "-map", "0:v:0", "-map", "0:a:0?",
                  "-c:v", "copy", "-c:a", "copy",
                  "-flush_packets", "1", "-muxdelay", "0.50", "-muxpreload", "0.50", "-max_interleave_delta", "200000",
                  "-f", "mpegts", "-mpegts_flags", "+resend_headers",
                  "-mpegts_transport_stream_id", "435",
                  "-mpegts_original_network_id", "435",
                  "-mpegts_service_id", "435",
                  "-mpegts_pmt_start_pid", "0x0640",
                  "-mpegts_start_pid", "0x0641",
                  vbr ? "-pcr_period" : "-muxrate", vbr ? "20" : mux_str,
                  "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
                  tcp_url, (char*)NULL);
        } else {
            execl(bin, "ffmpeg_remux",
                  "-hide_banner", "-nostats", "-loglevel", "warning",
                  "-fflags", "+nobuffer+genpts+discardcorrupt", "-flags", "low_delay",
                  "-probesize", "524288", "-analyzeduration", "1200000",
                  "-f", "mpegts", "-i", "pipe:0",
                  "-map", "0:v:0", "-map", "0:a:0?",
                  "-c:v", "copy", "-c:a", "copy",
                  "-bsf:v", "h264_metadata=aud=insert:tick_rate=60000/1001",
                  "-flush_packets", "1", "-muxdelay", "0.50", "-muxpreload", "0.50", "-max_interleave_delta", "200000",
                  "-f", "mpegts", "-mpegts_flags", "+resend_headers",
                  "-mpegts_transport_stream_id", "435",
                  "-mpegts_original_network_id", "435",
                  "-mpegts_service_id", "435",
                  "-mpegts_pmt_start_pid", "0x0640",
                  "-mpegts_start_pid", "0x0641",
                  vbr ? "-pcr_period" : "-muxrate", vbr ? "20" : mux_str,         // VBR in mux mode
                  "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
                  tcp_url, (char*)NULL);
        }
        _exit(127);
    }
    close(pfd[0]);
    if (pid > 0) {
#ifdef F_SETPIPE_SZ
        // 128 KB pipe absorbs bursty browser IDR keyframes (up to ~100 KB) without stalling WS reads
        (void)fcntl(pfd[1], F_SETPIPE_SZ, 131072);
#endif
        *out_pid = pid;
        return pfd[1];
    }
    close(pfd[1]);
    return -1;
}

static void stop_ws_remux(int* wfd, pid_t* pid) {
    if (*wfd >= 0) { close(*wfd); *wfd = -1; }
    if (*pid > 0) {
        kill(*pid, SIGTERM);
        int st = 0;
        for (int i = 0; i < 15; ++i) {
            if (waitpid(*pid, &st, WNOHANG) == *pid) { *pid = -1; return; }
            struct timespec ts = {0, 10000000L}; // 10 ms
            nanosleep(&ts, NULL);
        }
        kill(*pid, SIGKILL);
        waitpid(*pid, &st, 0);
        *pid = -1;
    }
}

static void* ws_tx_ingest_thread(void* arg) {
    WsClientArg* wa = (WsClientArg*)arg;
    DvbtConn conn = wa->conn;
    DvbtConn* cfd = &conn;
    TxDaemon* d = wa->d;
    int is_hevc = wa->is_hevc;
    int force_ffmpeg = wa->force_ffmpeg;
    free(wa);
    // Clear short HTTP header SO_RCVTIMEO so long-running browser WebSocket streams never falsely time out
    struct timeval tv_none = {0, 0};
    setsockopt(conn.fd, SOL_SOCKET, SO_RCVTIMEO, &tv_none, sizeof(tv_none));

    // Default: zero-copy in-process CBR TS pacer (WsTsPacer in tx_mod_thread, or g_mux in mux mode).
    // Bypasses ffmpeg_remux (~500 ms muxdelay/probesize win, 0 child process/pipe/TCP copies,
    // instantaneous mid-stream BW/FEC/Mod switches). Opt-in `?remux=ffmpeg` retains legacy path.
    const char* bin = NULL;
    if (force_ffmpeg) {
        if (access("/usr/bin/ffmpeg_remux", X_OK) == 0) bin = "/usr/bin/ffmpeg_remux";
        else if (access("/boot/dvbt/ffmpeg_remux", X_OK) == 0) bin = "/boot/dvbt/ffmpeg_remux";
    }

    int remux_wfd = -1;
    pid_t remux_pid = -1;
    pthread_mutex_lock(&d->lock);
    int cur_mux = tx_active_muxrate_bps_locked(d);
    int tport = d->tcp_port;
    pthread_mutex_unlock(&d->lock);
    int cur_vbr = g_mux.enabled;                     // the child's mode: VBR in mux mode, CBR otherwise
    if (bin) {
        remux_wfd = spawn_ws_remux(bin, cur_mux, cur_vbr, is_hevc, tport, &remux_pid);
    }

    int clear_stale_ring = 0;
    pthread_mutex_lock(&d->lock);
    d->ws_sessions++;
    if (remux_wfd >= 0) {
        __atomic_store_n(&d->ws_direct_pacer, 0, __ATOMIC_RELEASE);
        d->ws_remux_active = 1;
    } else {
        __atomic_add_fetch(&d->ws_pacer_gen, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&d->ws_direct_pacer, 1, __ATOMIC_RELEASE);
        d->ws_remux_active = 1;
        if (d->ws_active <= 1 && !d->on_air) clear_stale_ring = 1;
    }
    d->ws_last_muxrate = cur_mux;
    pthread_mutex_unlock(&d->lock);
    if (clear_stale_ring) ts_ring_clear(&d->ring);
    fprintf(stderr, "[ws_tx] session #%llu start (vcodec=%s, remux=%s, muxrate=%d)\n",
            (unsigned long long)d->ws_sessions, is_hevc ? "h265" : "h264",
            (remux_wfd >= 0) ? bin : "inproc-pacer", cur_mux);

    uint8_t ts_acc[188];
    int ts_acc_len = 0;
    uint8_t ws_batch[128 * 188];
    uint8_t* payload = NULL;
    size_t pay_cap = 0;
    uint64_t sess_frames = 0, sess_bytes = 0;

    while (!g_stop) {
        pthread_mutex_lock(&d->lock);
        int ws_disarmed = d->sdr_disarmed;
        pthread_mutex_unlock(&d->lock);
        if (ws_disarmed) break;
        uint8_t h2[2];
        if (ws_recv_exact(cfd, h2, 2) != 0) break;
        uint8_t opcode = h2[0] & 0x0FU;
        int masked = (h2[1] & 0x80U) != 0;
        uint64_t plen = (uint64_t)(h2[1] & 0x7FU);
        if (plen == 126) {
            uint8_t ext[2];
            if (ws_recv_exact(cfd, ext, 2) != 0) break;
            plen = ((uint64_t)ext[0] << 8) | (uint64_t)ext[1];
        } else if (plen == 127) {
            uint8_t ext[8];
            if (ws_recv_exact(cfd, ext, 8) != 0) break;
            plen = 0;
            for (int i = 0; i < 8; ++i) plen = (plen << 8) | (uint64_t)ext[i];
        }
        if (plen > 2U * 1024U * 1024U) break;
        uint8_t mask[4] = {0, 0, 0, 0};
        if (masked && ws_recv_exact(cfd, mask, 4) != 0) break;
        if (plen > pay_cap) {
            uint8_t* np = (uint8_t*)realloc(payload, (size_t)plen);
            if (!np) break;
            payload = np;
            pay_cap = (size_t)plen;
        }
        if (plen > 0 && ws_recv_exact(cfd, payload, (size_t)plen) != 0) break;
        if (masked) {
            for (size_t i = 0; i < (size_t)plen; ++i) payload[i] ^= mask[i & 3U];
        }
        if (opcode == 0x08U) {
            uint8_t cl[2] = {0x88, 0x00};
            send_all(cfd, cl, 2);
            break;
        }
        if (opcode == 0x09U) {
            // Ping -> Pong (also refreshes control deadman heartbeat)
            pthread_mutex_lock(&d->lock);
            d->last_ctrl_hb_ts = now_sec();
            pthread_mutex_unlock(&d->lock);
            uint8_t pg[2] = {0x8A, (uint8_t)(plen < 126 ? plen : 0)};
            send_all(cfd, pg, 2);
            if (plen < 126 && plen > 0) send_all(cfd, payload, (size_t)plen);
            continue;
        }
        if (opcode == 0x02U || opcode == 0x00U) {
            sess_frames++;
            sess_bytes += (uint64_t)plen;
            pthread_mutex_lock(&d->lock);
            d->ws_frames++;
            d->ws_bytes += (uint64_t)plen;
            d->last_ctrl_hb_ts = now_sec();
            d->ctrl_hb_required = 1;
            int want_mux = tx_active_muxrate_bps_locked(d);
            int cur_tport = d->tcp_port;
            pthread_mutex_unlock(&d->lock);
            // If FEC/Mod/BW or mux mode changed mid-session, respawn ffmpeg_remux (new RF muxrate / CBR <-> VBR)
            int want_vbr = g_mux.enabled;
            if (bin && remux_wfd >= 0 && (want_mux != cur_mux || want_vbr != cur_vbr)) {
                fprintf(stderr, "[ws_tx] RF muxrate %d -> %d bps, mux mode %d -> %d; respawning ffmpeg_remux\n",
                        cur_mux, want_mux, cur_vbr, want_vbr);
                stop_ws_remux(&remux_wfd, &remux_pid);
                cur_mux = want_mux;
                cur_vbr = want_vbr;
                remux_wfd = spawn_ws_remux(bin, cur_mux, cur_vbr, is_hevc, cur_tport, &remux_pid);
                pthread_mutex_lock(&d->lock);
                d->ws_remux_active = (remux_wfd >= 0) ? 1 : 0;
                d->ws_last_muxrate = cur_mux;
                pthread_mutex_unlock(&d->lock);
            }
            if (remux_wfd >= 0) {
                size_t wr = 0;
                while (wr < (size_t)plen && !g_stop) {
                    struct pollfd wpfd = {.fd = remux_wfd, .events = POLLOUT};
                    int pr = poll(&wpfd, 1, 1500);
                    if (pr <= 0 || (wpfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                        fprintf(stderr, "[ws_tx] ffmpeg_remux pipe stalled/closed (pr=%d revents=0x%x) after %llu bytes — switching to inproc-pacer\n",
                                pr, wpfd.revents, (unsigned long long)sess_bytes);
                        stop_ws_remux(&remux_wfd, &remux_pid);
                        pthread_mutex_lock(&d->lock);
                        __atomic_add_fetch(&d->ws_pacer_gen, 1U, __ATOMIC_RELEASE);
                        __atomic_store_n(&d->ws_direct_pacer, 1, __ATOMIC_RELEASE);
                        d->ws_remux_exits++;
                        pthread_mutex_unlock(&d->lock);
                        break;
                    }
                    ssize_t w = write(remux_wfd, payload + wr, (size_t)plen - wr);
                    if (w <= 0) {
                        fprintf(stderr, "[ws_tx] ffmpeg_remux pipe write broke (errno=%d) after %llu bytes — switching to inproc-pacer\n",
                                errno, (unsigned long long)sess_bytes);
                        stop_ws_remux(&remux_wfd, &remux_pid);
                        pthread_mutex_lock(&d->lock);
                        __atomic_add_fetch(&d->ws_pacer_gen, 1U, __ATOMIC_RELEASE);
                        __atomic_store_n(&d->ws_direct_pacer, 1, __ATOMIC_RELEASE);
                        d->ws_remux_exits++;
                        pthread_mutex_unlock(&d->lock);
                        break;
                    }
                    wr += (size_t)w;
                }
            } else {
                pthread_mutex_lock(&d->lock);
                int is_on_air = d->on_air;
                if (want_mux != cur_mux) {
                    cur_mux = want_mux;
                    d->ws_last_muxrate = cur_mux;
                }
                pthread_mutex_unlock(&d->lock);
                // Rate-scaled low-latency ring ceiling (~500 ms of active RF muxrate, 256..TS_RING_PKTS):
                // absorbs 1080p IDR keyframe bursts without drops while capping worst-case backlog to 0.5 s.
                int ws_max_pkts = (cur_mux > 0) ? (int)(((int64_t)cur_mux * 500LL) / (188LL * 8LL * 1000LL)) : 512;
                if (ws_max_pkts < 256) ws_max_pkts = 256;
                if (ws_max_pkts > TS_RING_PKTS) ws_max_pkts = TS_RING_PKTS;
                int bn = 0;
                for (size_t i = 0; i < (size_t)plen; ) {
                    if (ts_acc_len == 0) {
                        if (payload[i] != 0x47) { i++; continue; }
                        if (i + 188 <= (size_t)plen) {
                            uint16_t pid = (uint16_t)(((payload[i + 1] & 0x1F) << 8) | payload[i + 2]);
                            if (pid != 0x1FFF) {
                                memcpy(ws_batch + (size_t)bn * 188, payload + i, 188);
                                bn++;
                                if (bn >= 128) {
                                    ts_ring_push_batch_capped_src(&d->ring, ws_batch, bn, ws_max_pkts, is_on_air, 0);
                                    bn = 0;
                                }
                            }
                            i += 188;
                            continue;
                        }
                    }
                    ts_acc[ts_acc_len++] = payload[i++];
                    if (ts_acc_len == 188) {
                        uint16_t pid = (uint16_t)(((ts_acc[1] & 0x1F) << 8) | ts_acc[2]);
                        if (pid != 0x1FFF) {
                            memcpy(ws_batch + (size_t)bn * 188, ts_acc, 188);
                            bn++;
                            if (bn >= 128) {
                                ts_ring_push_batch_capped_src(&d->ring, ws_batch, bn, ws_max_pkts, is_on_air, 0);
                                bn = 0;
                            }
                        }
                        ts_acc_len = 0;
                    }
                }
                if (bn > 0) {
                    ts_ring_push_batch_capped_src(&d->ring, ws_batch, bn, ws_max_pkts, is_on_air, 0);
                }
            }
        }
    }

    free(payload);
    stop_ws_remux(&remux_wfd, &remux_pid);
    pthread_mutex_lock(&d->lock);
    if (d->ws_active > 0) d->ws_active--;
    if (d->ws_active == 0) {
        d->ws_remux_active = 0;
        __atomic_store_n(&d->ws_direct_pacer, 0, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&d->lock);
    fprintf(stderr, "[ws_tx] session end (frames=%llu, bytes=%llu)\n",
            (unsigned long long)sess_frames, (unsigned long long)sess_bytes);
    dvbt_conn_close(cfd);
    return NULL;
}

static int try_handle_ws_upgrade(DvbtConn* cfd, const char* req, TxDaemon* d) {
    const char* k = strcasestr(req, "Sec-WebSocket-Key:");
    if (!k) return 0;
    k += 18;
    while (*k == ' ' || *k == '\t') k++;
    char key[128] = {0};
    size_t i = 0;
    while (k[i] && k[i] != '\r' && k[i] != '\n' && i + 1 < sizeof(key)) {
        key[i] = k[i]; i++;
    }
    while (i > 0 && (key[i - 1] == ' ' || key[i - 1] == '\t')) key[--i] = '\0';
    if (i < 8) return 0;

    char concat[200];
    int clen = snprintf(concat, sizeof(concat), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
    uint8_t digest[20];
    sha1_digest((const uint8_t*)concat, (size_t)clen, digest);
    char accept_b64[32];
    base64_encode_20(digest, accept_b64);

    char resp[256];
    int rlen = snprintf(resp, sizeof(resp),
                        "HTTP/1.1 101 Switching Protocols\r\n"
                        "Upgrade: websocket\r\n"
                        "Connection: Upgrade\r\n"
                        "Sec-WebSocket-Accept: %s\r\n\r\n",
                        accept_b64);
    if (rlen <= 0 || (size_t)rlen >= sizeof(resp)) return 0;
    send_all(cfd, resp, (size_t)rlen);

    // Clear short HTTP receive timeout for long-lived WebSocket stream
    struct timeval tv0 = {0, 0};
    setsockopt(cfd->fd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));

    WsClientArg* wa = (WsClientArg*)malloc(sizeof(WsClientArg));
    if (!wa) return 0;
    wa->conn = *cfd;
    wa->d = d;
    wa->is_hevc = (strstr(req, "vcodec=h265") != NULL || strstr(req, "vcodec=hevc") != NULL) ? 1 : 0;
    wa->force_ffmpeg = (strstr(req, "remux=ffmpeg") != NULL) ? 1 : 0;
    pthread_t tid;
    if (pthread_create(&tid, NULL, ws_tx_ingest_thread, wa) != 0) {
        free(wa);
        return 0;
    }
    pthread_detach(tid);
    return 1;
}

// /api/perf sampler callback: the same JSON /api/tx/status serves (gain fields included, read-only here)
static void perf_tx_status_cb(char* out, size_t sz) {
    build_tx_status_json_ex(&g_tx, out, sz, 1);
}

#define MAX_TX_HTTP_WORKERS 40
static DvbtTlsServer    g_tx_tls;
static const char*      g_html_path = "/root/dvbt-web/tx_standalone.html";
static pthread_mutex_t  g_tx_http_mtx = PTHREAD_MUTEX_INITIALIZER;
static int              g_tx_http_workers = 0;
static volatile int     g_web80_want = 0;

static void tx_inproc_web80_hook(int start) {
    __atomic_store_n(&g_web80_want, start ? 1 : 0, __ATOMIC_RELEASE);
}

static int tx_bind_listen_port(int p) {
    if (p <= 0) return -1;
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons((uint16_t)p);
    if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) < 0 || listen(fd, 64) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

typedef struct {
    int  raw_fd;
    int  is_tls;
    char peer_ip[48];
} TxHttpWorkerArg;

static void* tx_http_worker_fn(void* arg);

int main(int argc, char** argv) {
    int port = 8089;
    int tls_port = 0;
    int rx_port = 8088;
    int maia_port = 80;
    int manage_web80 = 0;
    uint32_t fpga_base = 0x43C40000U;
    const char* html_path = "/root/dvbt-web/tx_standalone.html";
    const char* ts_file   = "/boot/dvbt/test_pattern.ts";
    const char* tls_cert  = "/mnt/jffs2/maia-httpd.crt";
    const char* tls_key   = "/mnt/jffs2/maia-httpd.key";
    int unkey_idle_ms = 2000;
    int catchup_ms = 50;

    int cli_rf_port = 0;
    int opt;
    while ((opt = getopt(argc, argv, "p:s:e:k:R:M:f:H:t:c:U:C:Lh")) != -1) {
        switch (opt) {
            case 'p': port = atoi(optarg); break;
            case 's': tls_port = atoi(optarg); break;
            case 'e': tls_cert = optarg; break;
            case 'k': tls_key  = optarg; break;
            case 'L': manage_web80 = 1; break;
            case 'R': rx_port = atoi(optarg); break;
            case 'c': cli_rf_port = (atoi(optarg) == 2) ? 2 : 1; g_tx_rf_port = cli_rf_port; break;
            case 'U': unkey_idle_ms = atoi(optarg); break;
            case 'C': catchup_ms = atoi(optarg); break;
            case 'M': maia_port = atoi(optarg); break;
            case 'f': fpga_base = (uint32_t)strtoul(optarg, NULL, 0); break;
            case 'H': html_path = optarg; break;
            case 't': ts_file = optarg; break;
            default:
                fprintf(stderr, "Usage: %s [-p 8089] [-s 8489] [-e cert.pem] [-k key.pem] [-L (in-process :80/:443 on Maia-free cores)] [-R 8088] [-M 80] [-f 0x43C40000] [-H tx_standalone.html] [-t test_pattern.ts] [-c 1|2 (TX port)] [-U unkey_idle_ms (2000)] [-C catchup_ms (50, 0 = off)]\n", argv[0]);
                return 1;
        }
    }
    g_html_path = html_path;

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGUSR1, on_sigusr1);
    signal(SIGPIPE, SIG_IGN);

    // Always start safely muted!
    rf_tx_mute();

    if (manage_web80) {
        g_fpga_web_proxy_hook = tx_inproc_web80_hook;
    }

    g_tx_fpga_base = fpga_base;
    fpga_cores_init_state();
    arbiter_prefs_load();

    TxFpga fpga = {.fd = -1, .regs = NULL, .base = 0};
    if (fpga_base != 0 && g_fpga_has_tx_axi) {
        if (tx_fpga_open(&fpga, fpga_base) == 0) fpga_cores_reconcile_hw(&fpga);
    }
    if (!g_fpga_has_maia && system("pidof maia-httpd >/dev/null 2>&1") != 0) {
        fpga_start_web_proxies();
    }
    vcxo_open();

    memset(&g_tx, 0, sizeof(g_tx));
    pthread_mutex_init(&g_tx.lock, NULL);
    ts_ring_init(&g_tx.ring);
    g_tx.fpga        = &fpga;
    g_tx.freq_mhz    = 434.000;
    g_tx.bw_mhz      = 2.0;
    g_tx.fec_code    = DVBT_FEC_23;
    g_tx.gi_sel      = 0;
    g_tx.standard    = 0;
    g_tx.t2_cod      = 2;
    g_tx.t2_gi       = 0;
    g_tx.t2_mod      = 0;
    g_tx.t2_pp       = 0;
    g_tx.mod_code    = DVBT_MOD_QPSK;
    g_tx.atten_db    = -5.0;
    g_tx.iq_gain_db  = 9.4;
    g_tx.tx_gain_q12 = iq_gain_db_to_q12(g_tx.iq_gain_db); // ~12128 (+9.4 dB -> 6000 LSB RMS)
    g_tx.allow_remote_gain = 0; // Amp protection: remote/Cloudflare non-admins cannot alter gains by default
    g_tx.deadman_sec = 15;      // RF Safety: drop TX if browser/control session lost > 15 s
    g_tx.max_tx_sec  = 180;     // RF Safety: 3-minute default max TX time-out timer (FCC 97.213)
    g_tx.rtmp_key[0] = '\0';    // Generated randomly on first boot (fresh SD) if not in tx_rf.json
    g_tx.dpd_p       = 2.5;
    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "off");
    tx_rf_prefs_load(&g_tx);
    presets_load();
    if (cli_rf_port) g_tx_rf_port = cli_rf_port;
    if (g_tx.fpga && g_tx.fpga->regs) {
        g_tx.fpga->regs[TX_REG_TX_GAIN] = g_tx.tx_gain_q12;
        if (g_tx.fpga->cfr_ok)
            g_tx.fpga->regs[TX_REG_CFR_CFG] = ((uint32_t)(g_tx.cfr_soft ? 1U : 0U) << 15) | (g_tx.cfr_thresh & 0x7FFFU);
        if (g_tx.fpga->dpd_ok)
            tx_fpga_load_dpd_rapp(g_tx.fpga, g_tx.dpd_en, g_tx.dpd_comp_db, g_tx.dpd_p, g_tx.dpd_pm_deg);
    }
    strcpy(g_tx.source, "udp");
    if (!g_fpga_has_tx_axi) {
        g_tx.sdr_disarmed = 1;
        g_tx.auto_key     = 0;
        g_tx.want_run     = 0;
        snprintf(g_tx.status_msg, sizeof(g_tx.status_msg),
                 "FPGA Core Active: %s (DVB-T Standby)",
                 g_active_fpga_core_id[0] ? g_active_fpga_core_id : "non-dvbt");
    } else {
        g_tx.auto_key    = 1; // Boot armed in Auto-Key Standby (RF stays muted at -89 dB / LO off until stream arrives!)
        g_tx.want_run    = (access("/tmp/dvbt_tx_inhibit", F_OK) == 0) ? 0 : 1;
    }
    strncpy(g_tx.ts_file, ts_file, sizeof(g_tx.ts_file) - 1);
    load_operator_profile(&g_tx);
    if (!g_tx.rtmp_key[0]) {
        dvbt_stream_key_generate(g_tx.rtmp_key, sizeof(g_tx.rtmp_key));
        g_tx.rtmp_key_generated = 1;
        tx_rf_prefs_save(&g_tx);
        fprintf(stderr, "[security] First boot: generated random %d-char OBS RTMP stream key (saved to %s)\n",
                DVBT_STREAM_KEY_GEN_LEN, tx_rf_prefs_path());
        dvbt_access_log("local", "system", "admin", "TX_RTMP_KEY_AUTOGEN",
                        "Generated random first-boot OBS RTMP stream key");
    } else {
        DvbtKeyAssessment boot_ka;
        if (dvbt_stream_key_assess(g_tx.rtmp_key, g_tx.callsign, &boot_ka)) {
            fprintf(stderr, "[security] WARNING: Configured OBS RTMP stream key is weak (%s): %s\n",
                    boot_ka.code, boot_ka.reason);
        }
    }
    ntp_config_load(&g_tx);
    g_tx.udp_port    = 5000;
    g_tx.tcp_port    = 9002;
    g_tx.unkey_idle_ms = (unkey_idle_ms >= 50 && unkey_idle_ms <= 10000) ? unkey_idle_ms : 2000;
    g_tx.catchup_ms = (catchup_ms >= 0 && catchup_ms <= 1000) ? catchup_ms : 50;
    g_tx.keyup_ms = -1.0;
    g_tx.last_unkey_ms = -1.0;
    g_tx.rtmp_port   = 1935;
    g_tx.rx_port     = rx_port;
    g_tx.maia_port   = maia_port;
    g_tx.rtmp_pid    = -1;
    strcpy(g_tx.status_msg, "Standby (Armed) — waiting for RTMP :1935 / UDP :5000 / TCP :9002...");

    mux_init(&g_mux);
    mux_defaults(&g_mux);
    mux_config_load(&g_mux);
    for (int si = 1; si < MUX_MAX_SRC; ++si) {
        pthread_t mt;
        if (pthread_create(&mt, NULL, mux_udp_ingest_thread, (void*)(intptr_t)si) == 0) pthread_detach(mt);
    }
    pthread_t net_tid, mod_tid, rtmp_tid, ntp_tid;
    pthread_create(&net_tid, NULL, net_ingest_thread, &g_tx);
    pthread_create(&mod_tid, NULL, tx_mod_thread, &g_tx);
    pthread_create(&rtmp_tid, NULL, rtmp_remux_thread, &g_tx);
    pthread_create(&ntp_tid, NULL, ntp_sync_thread, &g_tx);
    {
        pthread_t arb_tid;
        if (pthread_create(&arb_tid, NULL, core_arbiter_thread, &g_tx) == 0) pthread_detach(arb_tid);
    }
    perf_start(perf_tx_status_cb, &g_stop);

    int sfd = tx_bind_listen_port(port);
    if (sfd < 0) {
        perror("[tx_web] bind/listen");
        g_stop = 1;
    } else {
        fprintf(stderr, "[tx_web] Standalone FPGA TX Control Panel listening on http://0.0.0.0:%d/\n", port);
    }

    int sfd_tls = -1;
    if (tls_port > 0 || manage_web80) {
        if (dvbt_tls_server_init(&g_tx_tls, tls_cert, tls_key) == 0) {
            if (tls_port > 0) {
                sfd_tls = tx_bind_listen_port(tls_port);
                if (sfd_tls >= 0) {
                    fprintf(stderr, "[tx_web] In-process HTTPS listening on https://0.0.0.0:%d/\n", tls_port);
                } else {
                    perror("[tx_web] tls bind/listen");
                }
            }
        } else if (tls_port > 0) {
            fprintf(stderr, "[tx_web] HTTPS port %d requested but TLS cert/key unavailable (%s, %s)\n",
                    tls_port, tls_cert ? tls_cert : "", tls_key ? tls_key : "");
        }
    }

    int sfd_80 = -1, sfd_443 = -1;
    pthread_attr_t wattr;
    pthread_attr_init(&wattr);
    pthread_attr_setdetachstate(&wattr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&wattr, 256 * 1024);

    while (!g_stop) {
        // Dynamically manage Maia-free :80 and :443 in-process (zero socat!)
        if (manage_web80) {
            int want80 = __atomic_load_n(&g_web80_want, __ATOMIC_ACQUIRE);
            if (want80) {
                if (sfd_80 < 0 && port != 80) {
                    sfd_80 = tx_bind_listen_port(80);
                    if (sfd_80 >= 0) fprintf(stderr, "[tx_web] In-process Maia-free HTTP listening on http://0.0.0.0:80/\n");
                }
                if (sfd_443 < 0 && g_tx_tls.ready && tls_port != 443) {
                    sfd_443 = tx_bind_listen_port(443);
                    if (sfd_443 >= 0) fprintf(stderr, "[tx_web] In-process Maia-free HTTPS listening on https://0.0.0.0:443/\n");
                }
            } else {
                if (sfd_80 >= 0)  { close(sfd_80);  sfd_80 = -1; }
                if (sfd_443 >= 0) { close(sfd_443); sfd_443 = -1; }
            }
        }

        struct pollfd pfds[4];
        int tls_flag[4];
        int nfds = 0;
        if (sfd >= 0)     { pfds[nfds].fd = sfd;     pfds[nfds].events = POLLIN; tls_flag[nfds++] = 0; }
        if (sfd_tls >= 0) { pfds[nfds].fd = sfd_tls; pfds[nfds].events = POLLIN; tls_flag[nfds++] = 1; }
        if (sfd_80 >= 0)  { pfds[nfds].fd = sfd_80;  pfds[nfds].events = POLLIN; tls_flag[nfds++] = 0; }
        if (sfd_443 >= 0) { pfds[nfds].fd = sfd_443; pfds[nfds].events = POLLIN; tls_flag[nfds++] = 1; }
        if (nfds == 0) break;
        if (poll(pfds, (nfds_t)nfds, 100) <= 0) continue;

        for (int fi = 0; fi < nfds; ++fi) {
            if (!(pfds[fi].revents & POLLIN)) continue;
            struct sockaddr_in peer = {0};
            socklen_t peer_len = sizeof(peer);
            int raw_fd = accept(pfds[fi].fd, (struct sockaddr*)&peer, &peer_len);
            if (raw_fd < 0) continue;
            (void)fcntl(raw_fd, F_SETFD, FD_CLOEXEC);
            int one = 1;
            setsockopt(raw_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

            int cw = __atomic_fetch_add(&g_tx_http_workers, 1, __ATOMIC_RELAXED) + 1;
            if (cw > MAX_TX_HTTP_WORKERS) {
                __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
                if (!tls_flag[fi]) {
                    const char* r503 = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 12\r\nConnection: close\r\n\r\nServer busy\n";
                    send_all_fd(raw_fd, r503, strlen(r503));
                }
                close(raw_fd);
                continue;
            }
            TxHttpWorkerArg* wa = (TxHttpWorkerArg*)malloc(sizeof(TxHttpWorkerArg));
            if (!wa) {
                __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
                close(raw_fd);
                continue;
            }
            wa->raw_fd = raw_fd;
            wa->is_tls = tls_flag[fi];
            snprintf(wa->peer_ip, sizeof(wa->peer_ip), "unknown");
            inet_ntop(AF_INET, &peer.sin_addr, wa->peer_ip, sizeof(wa->peer_ip));
            pthread_t wtid;
            if (pthread_create(&wtid, &wattr, tx_http_worker_fn, wa) != 0) {
                free(wa);
                __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
                close(raw_fd);
            }
        }
    }

    pthread_attr_destroy(&wattr);
    if (sfd >= 0) close(sfd);
    if (sfd_tls >= 0) close(sfd_tls);
    if (sfd_80 >= 0) close(sfd_80);
    if (sfd_443 >= 0) close(sfd_443);
    for (int i = 0; i < 40 && __atomic_load_n(&g_tx_http_workers, __ATOMIC_RELAXED) > 0; ++i) {
        struct timespec ts = {0, 25000000L};
        nanosleep(&ts, NULL);
    }
    dvbt_tls_server_free(&g_tx_tls);
    pthread_join(mod_tid, NULL);
    pthread_join(net_tid, NULL);
    pthread_join(rtmp_tid, NULL);
    pthread_join(ntp_tid, NULL);
    rf_tx_mute();
    tx_fpga_close(&fpga);
    return 0;
}

static void* tx_http_worker_fn(void* arg) {
    TxHttpWorkerArg* wa = (TxHttpWorkerArg*)arg;
    int raw_fd = wa->raw_fd;
    int is_tls = wa->is_tls;
    char peer_ip[48];
    snprintf(peer_ip, sizeof(peer_ip), "%.47s", wa->peer_ip);
    free(wa);
    const char* html_path = g_html_path;

    DvbtConn conn_obj;
    DvbtConn* cfd = &conn_obj;
    if (is_tls) {
        if (dvbt_conn_handshake(cfd, &g_tx_tls, raw_fd, 4000) != 0) {
            close(raw_fd);
            __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
            return NULL;
        }
    } else {
        dvbt_conn_init_plain(cfd, raw_fd);
    }

    const size_t req_cap = 16384;
    char* req = (char*)malloc(req_cap);
    if (!req) {
        dvbt_conn_close(cfd);
        __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
        return NULL;
    }

    size_t buf_len = 0;
    int handed_off = 0;
    for (int ka_idx = 0; ka_idx < 200 && !g_stop; ++ka_idx) {
        struct timeval tv = {ka_idx == 0 ? 2 : 15, 0};
        setsockopt(raw_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        size_t tot = buf_len;
        const char* hdr_end = NULL;
        size_t content_len = 0;
        size_t req_total = 0;
        int bad_req = 0;
        struct timespec rd_t0;
        clock_gettime(CLOCK_MONOTONIC, &rd_t0);
        for (;;) {
            req[tot] = '\0';
            if (!hdr_end) {
                hdr_end = strstr(req, "\r\n\r\n");
                if (hdr_end) {
                    size_t hdr_len = (size_t)((hdr_end + 4) - req);
                    const char* cl = strcasestr(req, "\r\nContent-Length:");
                    if (cl && cl < hdr_end) {
                        const char* p = cl + 17;
                        while (*p == ' ' || *p == '\t') p++;
                        char* ep = NULL;
                        unsigned long v = strtoul(p, &ep, 10);
                        if (ep == p || v > (unsigned long)(req_cap - 1 - hdr_len)) {
                            bad_req = 1;
                            break;
                        }
                        content_len = (size_t)v;
                    }
                    req_total = hdr_len + content_len;
                }
            }
            if (hdr_end && tot >= req_total) break;
            if (tot >= req_cap - 1) { bad_req = 1; break; }
            struct timespec rd_now;
            clock_gettime(CLOCK_MONOTONIC, &rd_now);
            if (ka_idx == 0 && rd_now.tv_sec - rd_t0.tv_sec >= 4) break;
            ssize_t n = dvbt_conn_recv(cfd, req + tot, req_cap - 1 - tot);
            if (n <= 0) break;
            tot += (size_t)n;
        }
        if (tot == 0 || !hdr_end || tot < req_total || bad_req) {
            if (bad_req) {
                cfd->keep_alive = 0;
                send_json_ex(cfd, 413, "Payload Too Large", NULL, "{\"ok\":false,\"error\":\"Request body too large\"}");
            }
            break;
        }
        char saved_ch = req[req_total];
        req[req_total] = '\0';

        // Enable HTTP/1.1 Keep-Alive for JSON API polling unless client asks for Connection: close
        int req_ka = (strstr(req, "HTTP/1.1") && strstr(req, "HTTP/1.1") < hdr_end) ? 1 : 0;
        {
            const char* ch = strcasestr(req, "\r\nConnection:");
            if (ch && ch < hdr_end) {
                const char* ce = strstr(ch + 2, "\r\n");
                if (ce && ce <= hdr_end) {
                    size_t clen = (size_t)(ce - (ch + 13));
                    char cval[64];
                    if (clen >= sizeof(cval)) clen = sizeof(cval) - 1;
                    memcpy(cval, ch + 13, clen);
                    cval[clen] = '\0';
                    if (strcasestr(cval, "close")) req_ka = 0;
                    else if (strcasestr(cval, "keep-alive")) req_ka = 1;
                }
            }
        }
        cfd->keep_alive = req_ka;

        pthread_mutex_lock(&g_tx_http_mtx);
        {
            char method[16] = {0}, raw_path[256] = {0}, path[256] = {0};
            sscanf(req, "%15s %255s", method, raw_path);
            snprintf(path, sizeof(path), "%s", raw_path);
            char* qm = strchr(path, '?');
            if (qm) *qm = '\0';
            const char* body = hdr_end ? hdr_end + 4 : "";
            size_t body_len = hdr_end ? (req_total - (size_t)((hdr_end + 4) - req)) : 0;
            char client_ip[48];
            dvbt_auth_client_ip(req, peer_ip, client_ip);
            int is_https_req = is_tls || dvbt_req_is_https(req);
            const char* sec_ck = is_https_req ? "; Secure" : "";

        DvbtAuthConfig ac_cur;
        dvbt_auth_load(&ac_cur);

        int is_cf = dvbt_req_is_cloudflare(req);
        int via_cf = dvbt_req_is_remote(req, peer_ip);
        int remote_locked = (via_cf && !ac_cur.enabled);
        int inj_flags = via_cf ? 3 : 1;

        if (strcmp(method, "OPTIONS") == 0) {
            cfd->keep_alive = 0;
            const char* r204 =
                "HTTP/1.1 204 No Content\r\n"
                "Access-Control-Allow-Origin: *\r\n"
                "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                "Access-Control-Allow-Headers: Content-Type, Authorization\r\n"
                "Content-Length: 0\r\nConnection: close\r\n\r\n";
            send_all(cfd, r204, strlen(r204));
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/favicon.ico") == 0) {
            cfd->keep_alive = 0;
            const char* r204 =
                "HTTP/1.1 204 No Content\r\n"
                "Cache-Control: public, max-age=86400\r\n"
                "Content-Length: 0\r\nConnection: close\r\n\r\n";
            send_all(cfd, r204, strlen(r204));
        } else if ((strcmp(method, "POST") == 0 || strcmp(method, "PUT") == 0 || strcmp(method, "DELETE") == 0 || strcmp(method, "PATCH") == 0) &&
                   !dvbt_origin_allowed(req)) {
            dvbt_access_log(client_ip, "", "none", "CSRF_BLOCKED", path);
            send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Cross-origin request rejected\"}");
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote access to / (password not configured)");
                serve_remote_locked_page(cfd);
            } else if (!dvbt_auth_check_request_ex(req, raw_path, peer_ip, NULL, NULL, 0)) {
                serve_login_page(cfd, ac_cur.allow_register);
            } else {
                const char* dash = first_existing("/root/index.html", "/boot/dvbt/tezuka_index.html", html_path);
                serve_static_file(cfd, dash, "text/html; charset=utf-8", inj_flags);
            }
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/tx") == 0 || strcmp(path, "/tx.html") == 0 || strcmp(path, "/DVB-T/tx.html") == 0)) {
            int p_role = DVBT_ROLE_NONE;
            char p_user[32] = {0};
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote access to /DVB-T/tx.html (password not configured)");
                serve_remote_locked_page(cfd);
            } else if (!dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, NULL, p_user, sizeof(p_user), &p_role)) {
                serve_login_page(cfd, ac_cur.allow_register);
            } else if (!dvbt_role_can_tx(p_role)) {
                dvbt_access_log(client_ip, p_user, dvbt_role_to_str(p_role), "FORBIDDEN", "Blocked access to /DVB-T/tx.html");
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required to access DVB-T Transmitter\"}");
            } else if (via_cf && !dvbt_role_is_admin(p_role)) {
                dvbt_access_log(client_ip, p_user, dvbt_role_to_str(p_role), "FORBIDDEN", "Blocked remote Cloudflare access to /DVB-T/tx.html");
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"DVB-T Transmitter is available on the local network only; use DVB-T Webcam remotely.\"}");
            } else {
                const char* tf = first_existing(html_path, "/root/DVB-T/tx.html", "/root/dvbt-web/tx_standalone.html");
                serve_static_file(cfd, tf, "text/html; charset=utf-8", inj_flags);
            }
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/") == 0 || strcmp(path, "/DVB-T/index.html") == 0)) {
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote access to /DVB-T/ (password not configured)");
                serve_remote_locked_page(cfd);
            } else if (!dvbt_auth_check_request_ex(req, raw_path, peer_ip, NULL, NULL, 0)) {
                serve_login_page(cfd, ac_cur.allow_register);
            } else {
                const char* rf = first_existing("/root/DVB-T/index.html", "/root/dvbt-web/index.html", "/boot/dvbt/web/index.html");
                serve_static_file(cfd, rf, "text/html; charset=utf-8", inj_flags);
            }
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/webcam.html") == 0 || strcmp(path, "/DVB-T/webcam_browser.html") == 0 || strcmp(path, "/webcam.html") == 0 || strcmp(path, "/webcam_browser.html") == 0)) {
            int p_role = DVBT_ROLE_NONE;
            char p_user[32] = {0};
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote access to /DVB-T/webcam.html (password not configured)");
                serve_remote_locked_page(cfd);
            } else if (!dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, NULL, p_user, sizeof(p_user), &p_role)) {
                serve_login_page(cfd, ac_cur.allow_register);
            } else if (!dvbt_role_can_tx(p_role)) {
                dvbt_access_log(client_ip, p_user, dvbt_role_to_str(p_role), "FORBIDDEN", "Blocked access to /DVB-T/webcam.html");
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required to access DVB-T Webcam\"}");
            } else {
                const char* wf = first_existing("/root/DVB-T/webcam.html", "/root/dvbt-web/webcam_browser.html", "/boot/dvbt/web/webcam_browser.html");
                serve_static_file(cfd, wf, "text/html; charset=utf-8", inj_flags);
            }
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/mpegts.js") == 0 || strcmp(path, "/mpegts.js") == 0)) {
            const char* mf = first_existing("/root/DVB-T/mpegts.js", "/root/dvbt-web/mpegts.js", "/boot/dvbt/web/mpegts.js");
            if (access(mf, R_OK) != 0) mf = "/root/vendor/mpegts/mpegts.js";
            serve_static_file(cfd, mf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/h264_1slice_worker.js") == 0 || strcmp(path, "/h264_1slice_worker.js") == 0)) {
            const char* wf = first_existing("/root/DVB-T/h264_1slice_worker.js", "/root/dvbt-web/h264_1slice_worker.js", "/boot/dvbt/web/h264_1slice_worker.js");
            serve_static_file(cfd, wf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/h264_1slice.js") == 0 || strcmp(path, "/h264_1slice.js") == 0)) {
            const char* jf = first_existing("/root/DVB-T/h264_1slice.js", "/root/dvbt-web/h264_1slice.js", "/boot/dvbt/web/h264_1slice.js");
            serve_static_file(cfd, jf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/h264_1slice.wasm") == 0 || strcmp(path, "/h264_1slice.wasm") == 0)) {
            const char* wm = first_existing("/root/DVB-T/h264_1slice.wasm", "/root/dvbt-web/h264_1slice.wasm", "/boot/dvbt/web/h264_1slice.wasm");
            serve_static_file(cfd, wm, "application/wasm", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/hevc_enc_worker.js") == 0 || strcmp(path, "/hevc_enc_worker.js") == 0)) {
            const char* wf = first_existing("/root/DVB-T/hevc_enc_worker.js", "/root/dvbt-web/hevc_enc_worker.js", "/boot/dvbt/web/hevc_enc_worker.js");
            serve_static_file(cfd, wf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/hevc_enc.wasm") == 0 || strcmp(path, "/hevc_enc.wasm") == 0)) {
            const char* wm = first_existing("/root/DVB-T/hevc_enc.wasm", "/root/dvbt-web/hevc_enc.wasm", "/boot/dvbt/web/hevc_enc.wasm");
            serve_static_file(cfd, wm, "application/wasm", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/hevc_dec_worker.js") == 0 || strcmp(path, "/hevc_dec_worker.js") == 0)) {
            const char* wf = first_existing("/root/DVB-T/hevc_dec_worker.js", "/root/dvbt-web/hevc_dec_worker.js", "/boot/dvbt/web/hevc_dec_worker.js");
            serve_static_file(cfd, wf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/hevc_dec.wasm") == 0 || strcmp(path, "/hevc_dec.wasm") == 0)) {
            const char* wm = first_existing("/root/DVB-T/hevc_dec.wasm", "/root/dvbt-web/hevc_dec.wasm", "/boot/dvbt/web/hevc_dec.wasm");
            serve_static_file(cfd, wm, "application/wasm", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/hevc_rx_player.js") == 0 || strcmp(path, "/hevc_rx_player.js") == 0)) {
            const char* jf = first_existing("/root/DVB-T/hevc_rx_player.js", "/root/dvbt-web/hevc_rx_player.js", "/boot/dvbt/web/hevc_rx_player.js");
            serve_static_file(cfd, jf, "application/javascript", 0);
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/DVB-T/mp2_enc.wasm") == 0 || strcmp(path, "/mp2_enc.wasm") == 0)) {
            const char* wm = first_existing("/root/DVB-T/mp2_enc.wasm", "/root/dvbt-web/mp2_enc.wasm", "/boot/dvbt/web/mp2_enc.wasm");
            serve_static_file(cfd, wm, "application/wasm", 0);
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/ca.crt") == 0) {
            serve_static_file(cfd, "/mnt/jffs2/maia-sdr-ca.crt", "application/x-x509-ca-cert", 0);
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/auth/status") == 0) {
            int auth_en = 0, auth_role = DVBT_ROLE_NONE;
            char auth_user[40] = {0}, u_call[24] = {0}, u_pend_call[24] = {0};
            int authed = dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, &auth_en, auth_user, sizeof(auth_user), &auth_role);
            int is_paired = dvbt_auth_check_paired_request(req, raw_path, NULL, 0, NULL, 0);
            int st_remote_locked = (via_cf && !auth_en) ? 1 : 0;
            int pend = (auth_en && authed && auth_role >= DVBT_ROLE_ADMIN) ? dvbt_users_count_pending() : 0;
            if (auth_en && authed && auth_user[0] && !is_paired) {
                (void)dvbt_users_get_callsign(auth_user, u_call, sizeof(u_call), u_pend_call, sizeof(u_pend_call));
            }
            if (!u_call[0] && authed && auth_role >= DVBT_ROLE_ADMIN) {
                pthread_mutex_lock(&g_tx.lock);
                snprintf(u_call, sizeof(u_call), "%.23s", g_tx.callsign);
                pthread_mutex_unlock(&g_tx.lock);
            }
            int is_hyb = tx_fpga_has_t2(g_tx.fpga);
            int is_t2_hw = tx_fpga_has_t2_hw_fec(g_tx.fpga);
            int is_dvbt_hw = tx_fpga_has_hw_fec(g_tx.fpga);
            int is_unified = (g_fpga_hybrid_v2 && is_dvbt_hw && is_t2_hw) ? 1 : 0;
            char j[640];
            snprintf(j, sizeof(j),
                     "{\"ok\":true,\"enabled\":%s,\"allow_register\":%s,\"pairing\":%s,\"paired\":%s,"
                     "\"authenticated\":%s,\"via_cf\":%s,\"remote_locked\":%s,\"maia_available\":%s,"
                     "\"hybrid_core\":%s,\"t2_hw_fec\":%s,\"core_version\":\"%s\",\"core_brand\":\"%s\","
                     "\"username\":\"%s\",\"role\":\"%s\",\"callsign\":\"%s\",\"pending_callsign\":\"%s\",\"pending_count\":%d}",
                     auth_en ? "true" : "false",
                     ac_cur.allow_register ? "true" : "false",
                     ac_cur.pairing ? "true" : "false",
                     is_paired ? "true" : "false",
                     authed ? "true" : "false",
                     via_cf ? "true" : "false",
                     st_remote_locked ? "true" : "false",
                     g_fpga_has_maia ? "true" : "false",
                     is_hyb ? "true" : "false",
                     is_t2_hw ? "true" : "false",
                     is_unified ? "3.0" : (g_fpga_hybrid_v2 ? "2.0" : (is_hyb ? "1.0" : "9.1")),
                     is_unified ? "Unified 100% HW-FEC DVB-T + DVB-T2 Core v1.0" : (g_fpga_hybrid_v2 ? "Hybrid DVB-T / DVB-T2 Core v2.0" : (is_t2_hw ? "Dedicated HW-FEC DVB-T2 Core v1.0" : (is_hyb ? "Hybrid DVB-T / DVB-T2 Core v1.0" : "Tezuka DVB-T Core v9.1"))),
                     ((auth_en || is_paired) && authed) ? auth_user : "",
                     authed ? dvbt_role_to_str(auth_role) : "none",
                     u_call, u_pend_call, pend);
            send_json(cfd, j);
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/pair") == 0) {
            int p_role = DVBT_ROLE_NONE;
            char p_user[40] = {0};
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote access to /pair (password not configured)");
                serve_remote_locked_page(cfd);
            } else if (!dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, NULL, p_user, sizeof(p_user), &p_role)) {
                serve_login_page(cfd, ac_cur.allow_register);
            } else if (p_role < DVBT_ROLE_ADMIN) {
                dvbt_access_log(client_ip, p_user, dvbt_role_to_str(p_role), "FORBIDDEN", "Non-admin blocked from /pair");
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required to view pairing code\"}");
            } else {
                serve_pair_page(cfd);
            }
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/pair/status") == 0) {
            if (remote_locked) {
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}");
            } else {
                char p_name[40] = "", p_id[12] = "";
                int paired = dvbt_auth_check_paired_request(req, raw_path, p_name, sizeof(p_name), p_id, sizeof(p_id));
                int ndev = dvbt_pair_count();
                int need_code = (ac_cur.enabled || via_cf || ndev > 0) ? 1 : 0;
                char j[384];
                snprintf(j, sizeof(j),
                         "{\"ok\":true,\"pairing\":%s,\"paired\":%s,\"devices\":%d,\"code_required\":%s,"
                         "\"id\":\"%s\",\"name\":\"%s\"}",
                         ac_cur.pairing ? "true" : "false",
                         paired ? "true" : "false",
                         ndev,
                         (ac_cur.pairing && !paired && need_code) ? "true" : "false",
                         p_id, p_name);
                send_json(cfd, j);
            }
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/pair/code") == 0) {
            if (remote_locked) {
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}");
            } else if (!ac_cur.pairing) {
                send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Pairing is turned off on this board\"}");
            } else {
                int p_role = DVBT_ROLE_NONE;
                char p_user[40] = {0};
                int paired = dvbt_auth_check_paired_request(req, raw_path, NULL, 0, NULL, 0);
                int authed = dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, NULL, p_user, sizeof(p_user), &p_role);
                int allowed = 0;
                if (paired) {
                    allowed = 1;
                } else if (ac_cur.enabled) {
                    allowed = (authed && p_role >= DVBT_ROLE_ADMIN) ? 1 : 0;
                } else {
                    allowed = (!via_cf && dvbt_peer_is_lan(peer_ip)) ? 1 : 0;
                }
                int ndev = dvbt_pair_count();
                int need_code = (ac_cur.enabled || via_cf || ndev > 0) ? 1 : 0;
                char code[8] = "";
                long ttl = 0;
                if (!allowed) {
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"error\":\"The pairing code is shown only to an admin or on the local network at http://<board>:8089/pair\"}");
                } else if (!need_code) {
                    send_json(cfd, "{\"ok\":true,\"code_required\":false,\"code\":\"\",\"expires_in\":0,\"devices\":0}");
                } else if (dvbt_pair_code_get(code, &ttl) != 0) {
                    send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Could not make a pairing code\"}");
                } else {
                    char j[160];
                    snprintf(j, sizeof(j), "{\"ok\":true,\"code_required\":true,\"code\":\"%s\",\"expires_in\":%ld,\"devices\":%d}", code, ttl, ndev);
                    send_json(cfd, j);
                }
            }
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/pair") == 0) {
            if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote /api/pair (password not configured)");
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}");
            } else {
                long wait_s = 0;
                pthread_mutex_lock(&g_tx.lock);
                int rl_ok = dvbt_rl_check(&g_tx.pair_rl, client_ip, &wait_s);
                pthread_mutex_unlock(&g_tx.lock);
                char name_in[64] = "", code_in[16] = "";
                (void)dvbt_auth_jstr(body, "name", name_in, sizeof(name_in));
                if (dvbt_auth_jstr(body, "code", code_in, sizeof(code_in)) != 0) {
                    long long code_num = -1;
                    if (dvbt_auth_jll(body, "code", &code_num) == 0 && code_num >= 0 && code_num <= 999999)
                        snprintf(code_in, sizeof(code_in), "%06lld", code_num);
                }
                int ndev = dvbt_pair_count();
                int need_code = (ac_cur.enabled || via_cf || ndev > 0) ? 1 : 0;
                if (!ac_cur.pairing) {
                    send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Pairing is turned off on this board\"}");
                } else if (!rl_ok) {
                    char j[160];
                    snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"Too many wrong codes, wait %ld s\"}", wait_s);
                    send_json_ex(cfd, 429, "Too Many Requests", NULL, j);
                } else if (ndev >= DVBT_PAIR_MAX) {
                    send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"Too many paired devices: unpair one first\"}");
                } else if (need_code && !code_in[0]) {
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"code_required\":true,\"error\":\"Pairing code required\"}");
                } else if (need_code && !dvbt_pair_code_check(code_in)) {
                    pthread_mutex_lock(&g_tx.lock);
                    dvbt_rl_record_fail(&g_tx.pair_rl, client_ip, 5, 60);
                    pthread_mutex_unlock(&g_tx.lock);
                    dvbt_access_log(client_ip, name_in, "none", "PAIR_FAIL", "Wrong or expired pairing code");
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"code_required\":true,\"error\":\"Wrong or expired pairing code\"}");
                } else {
                    char new_tok[65], new_id[12];
                    int add_rc = dvbt_pair_add(name_in, new_tok, new_id);
                    if (add_rc == -2) {
                        send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"Too many paired devices: unpair one first\"}");
                    } else if (add_rc != 0) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Could not store the pairing\"}");
                    } else {
                        pthread_mutex_lock(&g_tx.lock);
                        dvbt_rl_clear(&g_tx.pair_rl, client_ip);
                        pthread_mutex_unlock(&g_tx.lock);
                        dvbt_access_log(client_ip, name_in, "admin", "PAIR_OK",
                                        need_code ? "Device paired with code" : "First device paired");
                        char ck[240], j[256];
                        snprintf(ck, sizeof(ck),
                                 "Set-Cookie: dvbt_auth=%s; Path=/; HttpOnly; SameSite=Lax%s; Max-Age=315360000\r\n",
                                 new_tok, sec_ck);
                        snprintf(j, sizeof(j), "{\"ok\":true,\"token\":\"%s\",\"id\":\"%s\",\"first\":%s}",
                                 new_tok, new_id, ndev == 0 ? "true" : "false");
                        send_json_ex(cfd, 200, "OK", ck, j);
                    }
                }
            }
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/login") == 0) {
            long wait_s = 0;
            pthread_mutex_lock(&g_tx.lock);
            int rl_ok = dvbt_rl_check(&g_tx.login_rl, client_ip, &wait_s);
            pthread_mutex_unlock(&g_tx.lock);
            if (!rl_ok) {
                char j[160];
                snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"Too many failed attempts — wait %ld s\"}", wait_s);
                send_json_ex(cfd, 429, "Too Many Requests", NULL, j);
            } else if (remote_locked) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote /api/auth/login (password not configured)");
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}");
            } else if (!ac_cur.enabled) {
                send_json(cfd, "{\"ok\":true,\"enabled\":false,\"authenticated\":true,\"role\":\"admin\",\"token\":\"\"}");
            } else {
                char u_in[64] = "", pw_in[136] = "";
                int remember = 1;
                (void)dvbt_auth_jstr(body, "username", u_in, sizeof(u_in));
                (void)dvbt_auth_jstr(body, "password", pw_in, sizeof(pw_in));
                (void)dvbt_auth_jbool(body, "remember", &remember);

                DvbtUser users[DVBT_AUTH_MAX_USERS];
                int ucnt = dvbt_users_load(users);
                int idx = dvbt_users_find(users, ucnt, u_in);
                int pw_ok = 0;
                if (idx >= 0 && strlen(users[idx].salt) >= 8 && strlen(users[idx].hash) == 64) {
                    char calc[65];
                    dvbt_auth_hash_pw(users[idx].salt, pw_in, calc);
                    pw_ok = dvbt_ct_eq(calc, users[idx].hash);
                } else {
                    // Constant-work dummy hash so unknown usernames take identical CPU time
                    char dummy[65];
                    dvbt_auth_hash_pw("00000000000000000000000000000000", pw_in, dummy);
                }
                if (idx >= 0 && pw_ok) {
                    if (strcmp(users[idx].status, "pending") == 0) {
                        dvbt_access_log(client_ip, users[idx].username, users[idx].role, "LOGIN_BLOCKED", "Account pending approval");
                        send_json_ex(cfd, 403, "Forbidden", NULL,
                                     "{\"ok\":false,\"error\":\"Account is pending admin approval\"}");
                    } else if (strcmp(users[idx].status, "active") != 0) {
                        dvbt_access_log(client_ip, users[idx].username, users[idx].role, "LOGIN_BLOCKED", "Account disabled");
                        send_json_ex(cfd, 403, "Forbidden", NULL,
                                     "{\"ok\":false,\"error\":\"Account is disabled\"}");
                    } else {
                        pthread_mutex_lock(&g_tx.lock);
                        dvbt_rl_clear(&g_tx.login_rl, client_ip);
                        pthread_mutex_unlock(&g_tx.lock);
                        long ttl = remember ? (7L * 86400L) : (12L * 3600L);
                        char tok[65];
                        dvbt_auth_session_create(users[idx].username, users[idx].role, ttl, tok);
                        dvbt_access_log(client_ip, users[idx].username, users[idx].role, "LOGIN_OK", "Signed in");
                        char ck[240], j[320];
                        snprintf(ck, sizeof(ck),
                                 "Set-Cookie: dvbt_auth=%s; Path=/; HttpOnly; SameSite=Lax%s; Max-Age=%ld\r\n",
                                 tok, sec_ck, ttl);
                        snprintf(j, sizeof(j),
                                 "{\"ok\":true,\"enabled\":true,\"authenticated\":true,\"token\":\"%s\","
                                 "\"username\":\"%s\",\"role\":\"%s\",\"expires_in\":%ld}",
                                 tok, users[idx].username, users[idx].role, ttl);
                        send_json_ex(cfd, 200, "OK", ck, j);
                    }
                } else {
                    pthread_mutex_lock(&g_tx.lock);
                    dvbt_rl_record_fail(&g_tx.login_rl, client_ip, 5, 60);
                    pthread_mutex_unlock(&g_tx.lock);
                    dvbt_access_log(client_ip, u_in, "none", "LOGIN_FAIL", "Invalid credentials");
                    send_json_ex(cfd, 401, "Unauthorized", NULL, "{\"ok\":false,\"error\":\"Invalid username or password\"}");
                }
            }
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/register") == 0) {
            long wait_s = 0;
            pthread_mutex_lock(&g_tx.lock);
            int rl_ok = dvbt_rl_check(&g_tx.reg_rl, client_ip, &wait_s);
            pthread_mutex_unlock(&g_tx.lock);
            if (!ac_cur.enabled || !ac_cur.allow_register) {
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Account registration is currently disabled\"}");
            } else if (!rl_ok) {
                char j[160];
                snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"Too many registration attempts — wait %ld s\"}", wait_s);
                send_json_ex(cfd, 429, "Too Many Requests", NULL, j);
            } else {
                char u_raw[64] = "", u_clean[32] = "", cs_raw[32] = "", cs_clean[24] = "", note_raw[128] = "", note_clean[96] = "", pw_in[136] = "";
                (void)dvbt_auth_jstr(body, "username", u_raw, sizeof(u_raw));
                (void)dvbt_auth_jstr(body, "callsign", cs_raw, sizeof(cs_raw));
                if (dvbt_auth_jstr(body, "note", note_raw, sizeof(note_raw)) != 0) {
                    (void)dvbt_auth_jstr(body, "name", note_raw, sizeof(note_raw));
                }
                (void)dvbt_auth_jstr(body, "password", pw_in, sizeof(pw_in));
                dvbt_auth_sanitize_user(u_raw, u_clean, sizeof(u_clean));
                dvbt_auth_sanitize_text(note_raw, note_clean, sizeof(note_clean));
                // Trim leading spaces from name
                const char* np = note_clean;
                while (*np == ' ') np++;
                if (np != note_clean) memmove(note_clean, np, strlen(np) + 1);

                char pw_err[128] = "";
                DvbtUser users[DVBT_AUTH_MAX_USERS];
                int ucnt = dvbt_users_load(users);
                int pend = 0;
                for (int i = 0; i < ucnt; ++i) if (strcmp(users[i].status, "pending") == 0) pend++;

                // Validate required amateur radio callsign (3-12 chars, A-Z/0-9/-, must contain >=1 letter and >=1 digit)
                int cs_valid = dvbt_auth_validate_callsign(cs_raw, cs_clean, sizeof(cs_clean));

                if (strlen(u_clean) < 3 || strlen(u_clean) > 24 || strcmp(u_clean, u_raw) != 0) {
                    send_json_ex(cfd, 400, "Bad Request", NULL,
                                 "{\"ok\":false,\"error\":\"Username must be 3-24 characters (letters, digits, _, -, .)\"}");
                } else if (!cs_valid) {
                    send_json_ex(cfd, 400, "Bad Request", NULL,
                                 "{\"ok\":false,\"error\":\"Valid amateur radio callsign is required (3-12 chars, letters + number, e.g. W7ABC)\"}");
                } else if (is_admin_or_station_callsign(&g_tx, cs_clean)) {
                    char dt[96];
                    snprintf(dt, sizeof(dt), "Blocked registration using admin/station callsign %s", cs_clean);
                    dvbt_access_log(client_ip, u_clean, "none", "CALLSIGN_BLOCKED", dt);
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"error\":\"Warning: Registering with the station or administrator callsign is prohibited. This attempt has been logged.\"}");
                } else if (strlen(note_clean) < 2) {
                    send_json_ex(cfd, 400, "Bad Request", NULL,
                                 "{\"ok\":false,\"error\":\"Name is required (at least 2 characters)\"}");
                } else if (!dvbt_auth_validate_password(u_clean, pw_in, pw_err, sizeof(pw_err))) {
                    char j[200];
                    snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"%s\"}", pw_err);
                    send_json_ex(cfd, 400, "Bad Request", NULL, j);
                } else if (dvbt_users_find(users, ucnt, u_clean) >= 0) {
                    send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"Username is already taken\"}");
                } else if (ucnt >= DVBT_AUTH_MAX_USERS || pend >= DVBT_AUTH_MAX_PENDING) {
                    send_json_ex(cfd, 429, "Too Many Requests", NULL,
                                 "{\"ok\":false,\"error\":\"Pending review queue is full — contact station admin\"}");
                } else {
                    DvbtUser nu;
                    memset(&nu, 0, sizeof(nu));
                    snprintf(nu.username, sizeof(nu.username), "%s", u_clean);
                    snprintf(nu.callsign, sizeof(nu.callsign), "%s", cs_clean);
                    snprintf(nu.note, sizeof(nu.note), "%s", note_clean);
                    snprintf(nu.role, sizeof(nu.role), "viewer");
                    snprintf(nu.status, sizeof(nu.status), "pending");
                    if (dvbt_rand_hex(16, nu.salt) != 0) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Entropy source unavailable\"}");
                    } else {
                    dvbt_auth_hash_pw(nu.salt, pw_in, nu.hash);
                    nu.created = (long long)time(NULL);
                    users[ucnt++] = nu;
                    if (dvbt_users_save(users, ucnt) != 0) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Failed to save account request\"}");
                    } else {
                        pthread_mutex_lock(&g_tx.lock);
                        dvbt_rl_record_fail(&g_tx.reg_rl, client_ip, 3, 300);
                        pthread_mutex_unlock(&g_tx.lock);
                        char dt[160];
                        snprintf(dt, sizeof(dt), "Account request callsign=%.23s name=%.60s", nu.callsign, nu.note);
                        dvbt_access_log(client_ip, nu.username, "pending", "REGISTER_REQ", dt);
                        fprintf(stderr, "[auth] New pending registration '%s' (call='%s') from %s\n",
                                nu.username, nu.callsign, client_ip);
                        send_json_ex(cfd, 201, "Created", NULL,
                                     "{\"ok\":true,\"status\":\"pending\",\"message\":\"Access request submitted — awaiting admin approval.\"}");
                    }
                    }
                }
            }
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/logout") == 0) {
            char tok[65], out_u[32] = "";
            int out_r = DVBT_ROLE_NONE;
            if (dvbt_auth_extract_token(req, raw_path, tok)) {
                (void)dvbt_auth_session_valid(tok, out_u, sizeof(out_u), &out_r);
                dvbt_auth_session_revoke(tok);
                dvbt_access_log(client_ip, out_u, dvbt_role_to_str(out_r), "LOGOUT", "Signed out");
            }
            char ck[160];
            snprintf(ck, sizeof(ck), "Set-Cookie: dvbt_auth=; Path=/; HttpOnly; SameSite=Lax%s; Max-Age=0\r\n", sec_ck);
            send_json_ex(cfd, 200, "OK", ck, "{\"ok\":true,\"authenticated\":false}");
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/config") == 0) {
            int cur_en = 0, cur_role = DVBT_ROLE_NONE;
            char cur_user[32] = {0};
            int authed = dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, &cur_en, cur_user, sizeof(cur_user), &cur_role);
            if (via_cf && !cur_en) {
                dvbt_access_log(client_ip, "", "none", "REMOTE_LOCKED", "Blocked remote unauthenticated /api/auth/config");
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Initial password setup must be completed from the local network (LAN).\"}");
            } else if (cur_en && !authed) {
                send_json_ex(cfd, 401, "Unauthorized", NULL, "{\"ok\":false,\"auth_required\":true,\"error\":\"Authentication required\"}");
            } else if (cur_en && cur_role < DVBT_ROLE_ADMIN) {
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
            } else if (cur_en && ac_cur.username[0] && strcasecmp(cur_user, ac_cur.username) != 0) {
                dvbt_access_log(client_ip, cur_user, "admin", "FORBIDDEN", "Secondary admin blocked from modifying primary auth config");
                send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Only the primary administrator can change authentication configuration\"}");
            } else {
                int want_en = 1;
                char u_in[64] = "", pw_in[136] = "", cur_pw[136] = "";
                (void)dvbt_auth_jbool(body, "enabled", &want_en);
                (void)dvbt_auth_jstr(body, "username", u_in, sizeof(u_in));
                (void)dvbt_auth_jstr(body, "password", pw_in, sizeof(pw_in));
                (void)dvbt_auth_jstr(body, "current_password", cur_pw, sizeof(cur_pw));

                DvbtUser users[DVBT_AUTH_MAX_USERS];
                int ucnt = dvbt_users_load(users);
                int cur_idx = cur_en ? dvbt_users_find(users, ucnt, cur_user[0] ? cur_user : ac_cur.username) : -1;
                int cur_pw_ok = 1;
                if (cur_en) {
                    const char* s = (cur_idx >= 0) ? users[cur_idx].salt : ac_cur.salt;
                    const char* h = (cur_idx >= 0) ? users[cur_idx].hash : ac_cur.hash;
                    char calc[65];
                    dvbt_auth_hash_pw(s, cur_pw, calc);
                    cur_pw_ok = dvbt_ct_eq(calc, h);
                }
                char pw_err[128] = "";
                char clean_u[32] = "";
                dvbt_auth_sanitize_user(u_in[0] ? u_in : (cur_user[0] ? cur_user : ac_cur.username), clean_u, sizeof(clean_u));
                if (!clean_u[0]) snprintf(clean_u, sizeof(clean_u), "admin");

                if (!cur_pw_ok) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Current password is incorrect\"}");
                } else if (!want_en && via_cf) {
                    dvbt_access_log(client_ip, cur_user, "admin", "FORBIDDEN", "Blocked remote attempt to disable password protection");
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"error\":\"Password protection cannot be disabled remotely — use the local network (LAN) to switch to open LAN mode.\"}");
                } else if (!want_en) {
                    ac_cur.enabled = 0;
                    dvbt_auth_save(&ac_cur);
                    dvbt_auth_sessions_clear();
                    dvbt_access_log(client_ip, cur_user, "admin", "AUTH_DISABLED", "Switched to open LAN mode (remote access remains locked)");
                    char ck[160];
                    snprintf(ck, sizeof(ck), "Set-Cookie: dvbt_auth=; Path=/; HttpOnly; SameSite=Lax%s; Max-Age=0\r\n", sec_ck);
                    send_json_ex(cfd, 200, "OK", ck,
                                 "{\"ok\":true,\"enabled\":false,\"authenticated\":true,\"role\":\"admin\",\"token\":\"\"}");
                } else if (strlen(clean_u) < 3) {
                    send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Username must be at least 3 characters\"}");
                } else if (!dvbt_auth_validate_password(clean_u, pw_in, pw_err, sizeof(pw_err))) {
                    char j[200];
                    snprintf(j, sizeof(j), "{\"ok\":false,\"error\":\"%s\"}", pw_err);
                    send_json_ex(cfd, 400, "Bad Request", NULL, j);
                } else {
                    int tidx = (cur_idx >= 0) ? cur_idx : dvbt_users_find(users, ucnt, clean_u);
                    int dup_idx = dvbt_users_find(users, ucnt, clean_u);
                    char salt[40], hash[65];
                    if (dup_idx >= 0 && dup_idx != tidx) {
                        send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"That username is already in use by another account\"}");
                    } else if (dvbt_rand_hex(16, salt) != 0) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Entropy source unavailable\"}");
                    } else {
                    dvbt_auth_hash_pw(salt, pw_in, hash);

                    if (tidx < 0 && ucnt < DVBT_AUTH_MAX_USERS) {
                        tidx = ucnt++;
                        memset(&users[tidx], 0, sizeof(users[tidx]));
                        users[tidx].created = (long long)time(NULL);
                        snprintf(users[tidx].note, sizeof(users[tidx].note), "Primary administrator");
                    }
                    if (tidx >= 0) {
                        snprintf(users[tidx].username, sizeof(users[tidx].username), "%s", clean_u);
                        snprintf(users[tidx].role, sizeof(users[tidx].role), "admin");
                        snprintf(users[tidx].status, sizeof(users[tidx].status), "active");
                        snprintf(users[tidx].salt, sizeof(users[tidx].salt), "%s", salt);
                        snprintf(users[tidx].hash, sizeof(users[tidx].hash), "%s", hash);
                    }
                    ac_cur.enabled = 1;
                    snprintf(ac_cur.username, sizeof(ac_cur.username), "%s", clean_u);
                    snprintf(ac_cur.salt, sizeof(ac_cur.salt), "%s", salt);
                    snprintf(ac_cur.hash, sizeof(ac_cur.hash), "%s", hash);

                    if (dvbt_auth_save(&ac_cur) != 0 || dvbt_users_save(users, ucnt) != 0) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Failed to save credentials\"}");
                    } else {
                        dvbt_auth_sessions_clear();
                        char tok[65];
                        long ttl = 7L * 86400L;
                        if (dvbt_auth_session_create(clean_u, "admin", ttl, tok) != 0) {
                            send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Failed to create session\"}");
                        } else {
                            dvbt_access_log(client_ip, clean_u, "admin", "AUTH_CONFIG", "Updated primary admin credentials");
                            char ck[240], j[320];
                            snprintf(ck, sizeof(ck),
                                     "Set-Cookie: dvbt_auth=%s; Path=/; HttpOnly; SameSite=Lax%s; Max-Age=%ld\r\n",
                                     tok, sec_ck, ttl);
                            snprintf(j, sizeof(j),
                                     "{\"ok\":true,\"enabled\":true,\"authenticated\":true,\"token\":\"%s\",\"username\":\"%s\",\"role\":\"admin\"}",
                                     tok, clean_u);
                            send_json_ex(cfd, 200, "OK", ck, j);
                        }
                    }
                    }
                }
            }
        } else {
            // All remaining endpoints require authentication + role enforcement
            int req_role = DVBT_ROLE_NONE;
            char req_user[32] = {0};
            if (remote_locked) {
                send_json_ex(cfd, 403, "Forbidden", NULL,
                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}");
            } else if (!dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, NULL, req_user, sizeof(req_user), &req_role)) {
                send_json_ex(cfd, 401, "Unauthorized", NULL, "{\"ok\":false,\"auth_required\":true,\"error\":\"Authentication required\"}");
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/pair/devices") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char self_id[12] = "";
                    (void)dvbt_auth_check_paired_request(req, raw_path, NULL, 0, self_id, sizeof(self_id));
                    DvbtPairDev devs[DVBT_PAIR_MAX];
                    int cnt = dvbt_pair_load(devs);
                    char j[DVBT_PAIR_MAX * 144 + 96];
                    size_t off = (size_t)snprintf(j, sizeof(j), "{\"ok\":true,\"pairing\":%s,\"devices\":[",
                                                  ac_cur.pairing ? "true" : "false");
                    for (int i = 0; i < cnt; ++i) {
                        int n = snprintf(j + off, sizeof(j) - off, "%s{\"id\":\"%s\",\"name\":\"%s\",\"created\":%lld,\"self\":%s}",
                                         i ? "," : "", devs[i].id, devs[i].name, devs[i].created,
                                         (self_id[0] && strcmp(self_id, devs[i].id) == 0) ? "true" : "false");
                        if (n <= 0 || (size_t)n >= sizeof(j) - off - 4) break;
                        off += (size_t)n;
                    }
                    snprintf(j + off, sizeof(j) - off, "]}");
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/pair/unpair") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char un_id[12] = "";
                    if (dvbt_auth_jstr(body, "id", un_id, sizeof(un_id)) != 0 || !un_id[0]) {
                        (void)dvbt_auth_check_paired_request(req, raw_path, NULL, 0, un_id, sizeof(un_id));
                    }
                    int rc = dvbt_pair_remove(un_id);
                    if (rc == 1) {
                        dvbt_access_log(client_ip, req_user, "admin", "UNPAIR", un_id);
                        send_json(cfd, "{\"ok\":true}");
                    } else if (rc == 0) {
                        send_json_ex(cfd, 404, "Not Found", NULL, "{\"ok\":false,\"error\":\"No such paired device\"}");
                    } else {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Could not store the pairing list\"}");
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/pair/config") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    int want_pair = ac_cur.pairing;
                    if (dvbt_auth_jbool(body, "pairing", &want_pair) != 0) {
                        send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Missing pairing boolean\"}");
                    } else {
                        ac_cur.pairing = want_pair ? 1 : 0;
                        if (dvbt_auth_save(&ac_cur) != 0) {
                            send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Failed to save pairing configuration\"}");
                        } else {
                            dvbt_access_log(client_ip, req_user, "admin", "PAIR_CONFIG",
                                            ac_cur.pairing ? "Device pairing enabled" : "Device pairing disabled");
                            char j[96];
                            snprintf(j, sizeof(j), "{\"ok\":true,\"pairing\":%s}", ac_cur.pairing ? "true" : "false");
                            send_json(cfd, j);
                        }
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/auth/users") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    DvbtUser users[DVBT_AUTH_MAX_USERS];
                    int ucnt = dvbt_users_load(users);
                    char* out = (char*)malloc(16384);
                    if (!out) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"oom\"}");
                    } else {
                        size_t pos = (size_t)snprintf(out, 16384, "{\"ok\":true,\"allow_register\":%s,\"users\":[",
                                                      ac_cur.allow_register ? "true" : "false");
                        for (int i = 0; i < ucnt && pos + 360 < 16384; ++i) {
                            pos += (size_t)snprintf(out + pos, 16384 - pos,
                                                    "%s{\"username\":\"%s\",\"callsign\":\"%s\",\"pending_callsign\":\"%s\","
                                                    "\"role\":\"%s\",\"status\":\"%s\",\"note\":\"%s\",\"created\":%lld}",
                                                    (i > 0) ? "," : "",
                                                    users[i].username, users[i].callsign, users[i].pending_callsign,
                                                    users[i].role, users[i].status, users[i].note, users[i].created);
                        }
                        snprintf(out + pos, 16384 - pos, "]}");
                        send_json(cfd, out);
                        free(out);
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/callsign_request") == 0) {
                if (!ac_cur.enabled || !req_user[0]) {
                    send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Sign in to a user account to request a callsign change\"}");
                } else {
                    char cs_raw[32] = "", cs_clean[24] = "";
                    (void)dvbt_auth_jstr(body, "callsign", cs_raw, sizeof(cs_raw));
                    if (!dvbt_auth_validate_callsign(cs_raw, cs_clean, sizeof(cs_clean))) {
                        send_json_ex(cfd, 400, "Bad Request", NULL,
                                     "{\"ok\":false,\"error\":\"Valid amateur radio callsign is required (3-12 chars, letters + number, e.g. W7ABC)\"}");
                    } else if (!dvbt_role_is_admin(req_role) && is_admin_or_station_callsign(&g_tx, cs_clean)) {
                        char dt[112];
                        snprintf(dt, sizeof(dt), "Blocked callsign change attempt to admin/station callsign %s", cs_clean);
                        dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "CALLSIGN_BLOCKED", dt);
                        send_json_ex(cfd, 403, "Forbidden", NULL,
                                     "{\"ok\":false,\"error\":\"Warning: You cannot change your callsign to the station or administrator callsign. This attempt has been logged.\"}");
                    } else {
                        DvbtUser users[DVBT_AUTH_MAX_USERS];
                        int ucnt = dvbt_users_load(users);
                        int idx = dvbt_users_find(users, ucnt, req_user);
                        if (idx < 0) {
                            send_json_ex(cfd, 404, "Not Found", NULL, "{\"ok\":false,\"error\":\"Account not found\"}");
                        } else if (strcasecmp(users[idx].callsign, cs_clean) == 0) {
                            send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"That is already your verified callsign\"}");
                        } else {
                            snprintf(users[idx].pending_callsign, sizeof(users[idx].pending_callsign), "%s", cs_clean);
                            if (dvbt_users_save(users, ucnt) != 0) {
                                send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"Failed to save request\"}");
                            } else {
                                char dt[96];
                                snprintf(dt, sizeof(dt), "Requested callsign change %s -> %s", users[idx].callsign, cs_clean);
                                dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "CALLSIGN_REQ", dt);
                                char j[320];
                                snprintf(j, sizeof(j),
                                         "{\"ok\":true,\"callsign\":\"%s\",\"pending_callsign\":\"%s\","
                                         "\"message\":\"Callsign change to %s submitted for admin review. Your verified callsign (%s) remains locked until approved.\"}",
                                         users[idx].callsign, cs_clean, cs_clean, users[idx].callsign);
                                send_json(cfd, j);
                            }
                        }
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/register_toggle") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    int allow = 1;
                    (void)dvbt_auth_jbool(body, "allow_register", &allow);
                    ac_cur.allow_register = allow ? 1 : 0;
                    dvbt_auth_save(&ac_cur);
                    dvbt_access_log(client_ip, req_user, "admin", "AUTH_CONFIG",
                                    ac_cur.allow_register ? "Public registration enabled" : "Public registration closed");
                    char j[128];
                    snprintf(j, sizeof(j), "{\"ok\":true,\"allow_register\":%s}", ac_cur.allow_register ? "true" : "false");
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/auth/users/review") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char target[32] = "", action[24] = "", role_s[20] = "viewer", cs_raw[32] = "";
                    (void)dvbt_auth_jstr(body, "username", target, sizeof(target));
                    (void)dvbt_auth_jstr(body, "action", action, sizeof(action));
                    (void)dvbt_auth_jstr(body, "role", role_s, sizeof(role_s));
                    (void)dvbt_auth_jstr(body, "callsign", cs_raw, sizeof(cs_raw));
                    if (strcmp(role_s, "admin") != 0 && strcmp(role_s, "operator_maia") != 0 &&
                        strcmp(role_s, "operator") != 0 && strcmp(role_s, "maia") != 0) {
                        snprintf(role_s, sizeof(role_s), "viewer");
                    }

                    DvbtUser users[DVBT_AUTH_MAX_USERS];
                    int ucnt = dvbt_users_load(users);
                    int idx = dvbt_users_find(users, ucnt, target);
                    int active_admins = 0;
                    for (int i = 0; i < ucnt; ++i) {
                        if (strcmp(users[i].status, "active") == 0 && strcmp(users[i].role, "admin") == 0) active_admins++;
                    }
                    int is_last_admin = (idx >= 0 && strcmp(users[idx].status, "active") == 0 &&
                                         strcmp(users[idx].role, "admin") == 0 && active_admins <= 1);
                    int is_primary_admin = (idx >= 0 && ac_cur.username[0] && strcasecmp(users[idx].username, ac_cur.username) == 0);
                    int is_admin_acct = (idx >= 0 && (strcmp(users[idx].role, "admin") == 0 || is_primary_admin));
                    int is_self = (idx >= 0 && req_user[0] && strcasecmp(users[idx].username, req_user) == 0);

                    if (idx < 0) {
                        send_json_ex(cfd, 404, "Not Found", NULL, "{\"ok\":false,\"error\":\"User not found\"}");
                    } else if (strcmp(action, "approve") == 0) {
                        if (strcmp(role_s, "admin") == 0 && ac_cur.username[0] && strcasecmp(req_user, ac_cur.username) != 0) {
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW_BLOCKED", "Only primary admin may grant admin role");
                            send_json_ex(cfd, 403, "Forbidden", NULL,
                                         "{\"ok\":false,\"error\":\"Only the primary administrator can grant the admin role.\"}");
                        } else {
                            snprintf(users[idx].status, sizeof(users[idx].status), "active");
                            snprintf(users[idx].role, sizeof(users[idx].role), "%.15s", role_s);
                            dvbt_users_save(users, ucnt);
                            char dt[96]; snprintf(dt, sizeof(dt), "Approved %s as %s", users[idx].username, role_s);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true,\"status\":\"active\"}");
                        }
                    } else if (strcmp(action, "reject") == 0 || strcmp(action, "delete") == 0) {
                        if (is_admin_acct || is_self) {
                            char dt[96]; snprintf(dt, sizeof(dt), "Blocked deletion of protected admin account %s", users[idx].username);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW_BLOCKED", dt);
                            send_json_ex(cfd, 403, "Forbidden", NULL,
                                         "{\"ok\":false,\"error\":\"Admin accounts are protected and cannot be deleted.\"}");
                        } else {
                            char del_u[32];
                            snprintf(del_u, sizeof(del_u), "%s", users[idx].username);
                            for (int i = idx; i + 1 < ucnt; ++i) users[i] = users[i + 1];
                            ucnt--;
                            dvbt_users_save(users, ucnt);
                            dvbt_auth_session_revoke_user(del_u);
                            char dt[96]; snprintf(dt, sizeof(dt), "%s user %s", action, del_u);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true,\"deleted\":true}");
                        }
                    } else if (strcmp(action, "disable") == 0) {
                        if (is_admin_acct || is_last_admin || is_primary_admin || is_self) {
                            send_json_ex(cfd, 403, "Forbidden", NULL,
                                         "{\"ok\":false,\"error\":\"Admin or current account cannot be disabled.\"}");
                        } else {
                            snprintf(users[idx].status, sizeof(users[idx].status), "disabled");
                            dvbt_users_save(users, ucnt);
                            dvbt_auth_session_revoke_user(users[idx].username);
                            char dt[96]; snprintf(dt, sizeof(dt), "Disabled user %s", users[idx].username);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true,\"status\":\"disabled\"}");
                        }
                    } else if (strcmp(action, "enable") == 0) {
                        snprintf(users[idx].status, sizeof(users[idx].status), "active");
                        dvbt_users_save(users, ucnt);
                        char dt[96]; snprintf(dt, sizeof(dt), "Enabled user %s", users[idx].username);
                        dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                        send_json(cfd, "{\"ok\":true,\"status\":\"active\"}");
                    } else if (strcmp(action, "role") == 0) {
                        if (is_admin_acct || is_last_admin || is_primary_admin) {
                            char dt[96]; snprintf(dt, sizeof(dt), "Blocked role change on protected admin account %s", users[idx].username);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW_BLOCKED", dt);
                            send_json_ex(cfd, 403, "Forbidden", NULL,
                                         "{\"ok\":false,\"error\":\"Admin role is protected and cannot be changed.\"}");
                        } else if (strcmp(role_s, "admin") == 0 && ac_cur.username[0] && strcasecmp(req_user, ac_cur.username) != 0) {
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW_BLOCKED", "Only primary admin may grant admin role");
                            send_json_ex(cfd, 403, "Forbidden", NULL,
                                         "{\"ok\":false,\"error\":\"Only the primary administrator can grant the admin role.\"}");
                        } else {
                            snprintf(users[idx].role, sizeof(users[idx].role), "%.15s", role_s);
                            dvbt_users_save(users, ucnt);
                            char dt[96]; snprintf(dt, sizeof(dt), "Set role of %s to %s", users[idx].username, role_s);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true}");
                        }
                    } else if (strcmp(action, "approve_callsign") == 0) {
                        if (!users[idx].pending_callsign[0]) {
                            send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"No pending callsign change for this user\"}");
                        } else {
                            char approved_cs[24];
                            snprintf(approved_cs, sizeof(approved_cs), "%.23s", users[idx].pending_callsign);
                            snprintf(users[idx].callsign, sizeof(users[idx].callsign), "%s", approved_cs);
                            users[idx].pending_callsign[0] = '\0';
                            dvbt_users_save(users, ucnt);
                            char dt[96]; snprintf(dt, sizeof(dt), "Approved callsign %s for %s", approved_cs, users[idx].username);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true,\"callsign_approved\":true}");
                        }
                    } else if (strcmp(action, "reject_callsign") == 0) {
                        char dt[96]; snprintf(dt, sizeof(dt), "Rejected callsign %s for %s", users[idx].pending_callsign, users[idx].username);
                        users[idx].pending_callsign[0] = '\0';
                        dvbt_users_save(users, ucnt);
                        dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                        send_json(cfd, "{\"ok\":true,\"callsign_rejected\":true}");
                    } else if (strcmp(action, "set_callsign") == 0) {
                        char cs_clean[24] = "";
                        if (!dvbt_auth_validate_callsign(cs_raw, cs_clean, sizeof(cs_clean))) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"Valid amateur radio callsign is required (3-12 chars, letters + number)\"}");
                        } else {
                            snprintf(users[idx].callsign, sizeof(users[idx].callsign), "%s", cs_clean);
                            users[idx].pending_callsign[0] = '\0';
                            dvbt_users_save(users, ucnt);
                            char dt[96]; snprintf(dt, sizeof(dt), "Set callsign %s for %s", cs_clean, users[idx].username);
                            dvbt_access_log(client_ip, req_user, "admin", "USER_REVIEW", dt);
                            send_json(cfd, "{\"ok\":true,\"callsign_updated\":true}");
                        }
                    } else {
                        send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Invalid review action\"}");
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/net_lock") == 0) {
                DvbtNetLock nl;
                dvbt_net_lock_load(&nl);
                int active = dvbt_net_lock_is_active(&nl);
                char j[256];
                snprintf(j, sizeof(j),
                         "{\"ok\":true,\"active\":%s,\"manual\":%s,\"sched_enabled\":%s,"
                         "\"day\":%d,\"start_min\":%d,\"end_min\":%d,\"tz_offset_min\":%d}",
                         active ? "true" : "false", nl.manual ? "true" : "false",
                         nl.sched_enabled ? "true" : "false", nl.day, nl.start_min, nl.end_min, nl.tz_offset_min);
                send_json(cfd, j);
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/net_lock") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Non-admin attempted /api/admin/net_lock");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    DvbtNetLock nl;
                    dvbt_net_lock_load(&nl);
                    int b = 0;
                    long long v = 0;
                    if (dvbt_auth_jbool(body, "manual", &b) == 0) nl.manual = b ? 1 : 0;
                    if (dvbt_auth_jbool(body, "sched_enabled", &b) == 0) nl.sched_enabled = b ? 1 : 0;
                    if (dvbt_auth_jll(body, "day", &v) == 0 && v >= -1 && v <= 6) nl.day = (int)v;
                    if (dvbt_auth_jll(body, "start_min", &v) == 0 && v >= 0 && v < 1440) nl.start_min = (int)v;
                    if (dvbt_auth_jll(body, "end_min", &v) == 0 && v >= 0 && v < 1440) nl.end_min = (int)v;
                    if (dvbt_auth_jll(body, "tz_offset_min", &v) == 0 && v >= -720 && v <= 840) nl.tz_offset_min = (int)v;
                    dvbt_net_lock_save(&nl);
                    int active = dvbt_net_lock_is_active(&nl);
                    char dt[96];
                    snprintf(dt, sizeof(dt), "manual=%d sched=%d active=%d", nl.manual, nl.sched_enabled, active);
                    dvbt_access_log(client_ip, req_user, "admin", "NET_LOCK", dt);
                    char j[256];
                    snprintf(j, sizeof(j),
                             "{\"ok\":true,\"active\":%s,\"manual\":%s,\"sched_enabled\":%s,"
                             "\"day\":%d,\"start_min\":%d,\"end_min\":%d,\"tz_offset_min\":%d}",
                             active ? "true" : "false", nl.manual ? "true" : "false",
                             nl.sched_enabled ? "true" : "false", nl.day, nl.start_min, nl.end_min, nl.tz_offset_min);
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/ntp") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char j[768];
                    build_ntp_json(&g_tx, j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/ntp") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Non-admin attempted /api/admin/ntp");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    long long set_ep = 0;
                    if (dvbt_auth_jll(body, "set_epoch", &set_ep) == 0 && set_ep >= 1700000000LL && set_ep <= 4102444800LL) {
                        (void)sntp_apply_epoch(&g_tx, (time_t)set_ep, 0, "admin browser clock");
                        dvbt_access_log(client_ip, req_user, "admin", "NTP_SYNC", "Clock synced from admin browser");
                        char j[768];
                        build_ntp_json(&g_tx, j, sizeof(j));
                        send_json(cfd, j);
                    } else {
                        int en = g_tx.ntp_enabled, sync_now = 1;
                        char srv_in[128] = "", srv_clean[96] = "";
                        (void)dvbt_auth_jbool(body, "enabled", &en);
                        (void)dvbt_auth_jbool(body, "sync_now", &sync_now);
                        int has_srv = (dvbt_auth_jstr(body, "server", srv_in, sizeof(srv_in)) == 0 && srv_in[0]);
                        if (has_srv && !validate_ntp_server(srv_in, srv_clean, sizeof(srv_clean))) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"Invalid NTP server hostname or IP address\"}");
                        } else {
                            pthread_mutex_lock(&g_tx.lock);
                            g_tx.ntp_enabled = en ? 1 : 0;
                            if (has_srv) snprintf(g_tx.ntp_server, sizeof(g_tx.ntp_server), "%s", srv_clean);
                            char cur_srv[96];
                            snprintf(cur_srv, sizeof(cur_srv), "%s", g_tx.ntp_server);
                            pthread_mutex_unlock(&g_tx.lock);
                            ntp_config_save(en ? 1 : 0, cur_srv);

                            char err[128] = "";
                            int sync_ok = 1;
                            if (en && sync_now) {
                                if (sntp_sync_once(&g_tx, cur_srv, err, sizeof(err)) != 0) {
                                    sync_ok = 0;
                                    pthread_mutex_lock(&g_tx.lock);
                                    snprintf(g_tx.ntp_status, sizeof(g_tx.ntp_status), "%s", err[0] ? err : "NTP sync failed");
                                    pthread_mutex_unlock(&g_tx.lock);
                                }
                            }
                            char dt[128];
                            snprintf(dt, sizeof(dt), "server=%.60s enabled=%d sync=%s", cur_srv, en ? 1 : 0, sync_ok ? "ok" : "err");
                            dvbt_access_log(client_ip, req_user, "admin", "NTP_CONFIG", dt);
                            char j[768];
                            build_ntp_json(&g_tx, j, sizeof(j));
                            send_json(cfd, j);
                        }
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/access_log") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Non-admin attempted /api/admin/access_log");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char* lj = dvbt_access_log_read_json();
                    if (lj) {
                        send_json(cfd, lj);
                        free(lj);
                    } else {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"oom\"}");
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/access_log/clear") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    dvbt_access_log_clear(client_ip, req_user);
                    send_json(cfd, "{\"ok\":true}");
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/sdr_mode") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized GET /api/admin/sdr_mode");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char j[768];
                    build_sdr_mode_json(&g_tx, j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/sdr_mode") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized POST /api/admin/sdr_mode");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    int want_armed = -1;
                    int want_reboot = 0;
                    char act[24] = "", rf_mode[16] = "";
                    if (json_get_bool(body, "armed", &want_armed) != 0) {
                        if (json_get_str(body, "action", act, sizeof(act)) == 0) {
                            if (strcmp(act, "arm") == 0) want_armed = 1;
                            else if (strcmp(act, "disarm") == 0) want_armed = 0;
                        }
                    }
                    (void)json_get_str(body, "rf_mode", rf_mode, sizeof(rf_mode));
                    (void)json_get_bool(body, "reboot", &want_reboot);

                    if (rf_mode[0]) {
                        if (strcmp(rf_mode, "1r1t") != 0 && strcmp(rf_mode, "2r2t") != 0) {
                            send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"rf_mode must be 1r1t or 2r2t\"}");
                        } else {
                            const char* cmd = (strcmp(rf_mode, "2r2t") == 0)
                                ? "fw_setenv mode 2r2t >/dev/null 2>&1"
                                : "fw_setenv mode 1r1t >/dev/null 2>&1";
                            int rc = system(cmd);
                            if (rc != 0) {
                                send_json_ex(cfd, 500, "Internal Server Error", NULL,
                                             "{\"ok\":false,\"error\":\"fw_setenv failed (is fw_setenv available on this host?)\"}");
                            } else {
                                char dt[96];
                                snprintf(dt, sizeof(dt), "Set U-Boot RF channel mode=%s%s", rf_mode, want_reboot ? " (rebooting)" : "");
                                dvbt_access_log(client_ip, req_user, "admin", "SDR_RF_MODE", dt);
                                char j[768];
                                build_sdr_mode_json(&g_tx, j, sizeof(j));
                                send_json(cfd, j);
                                if (want_reboot) {
                                    rf_tx_mute();
                                    int rrc = system("(sleep 1; sync; reboot) >/dev/null 2>&1 &");
                                    (void)rrc;
                                }
                            }
                        }
                    } else if (want_reboot) {
                        dvbt_access_log(client_ip, req_user, "admin", "SDR_REBOOT", "Admin triggered SDR reboot");
                        rf_tx_mute();
                        send_json(cfd, "{\"ok\":true,\"rebooting\":true}");
                        int rrc = system("(sleep 1; sync; reboot) >/dev/null 2>&1 &");
                        (void)rrc;
                    } else if (want_armed != 0 && want_armed != 1) {
                        send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"Specify armed: true|false, rf_mode: 1r1t|2r2t, or reboot: true\"}");
                    } else if (want_armed == 0) {
                        sdr_disarm_for_external(&g_tx);
                        dvbt_access_log(client_ip, req_user, "admin", "SDR_DISARM",
                                        "Disarmed DVB-T RX+TX daemons and set FPGA RX/TX cores to raw IQ bypass (0x43C30000=0, 0x43C40000=0)");
                        char j[768];
                        build_sdr_mode_json(&g_tx, j, sizeof(j));
                        send_json(cfd, j);
                    } else {
                        if (!g_fpga_has_tx_axi && !g_fpga_has_rx_axi) {
                            send_json_ex(cfd, 409, "Conflict", NULL,
                                         "{\"ok\":false,\"error\":\"Active FPGA core does not include DVB-T hardware — hot-swap to a DVB-T core first.\"}");
                        } else {
                            sdr_arm_dvbt(&g_tx);
                            dvbt_access_log(client_ip, req_user, "admin", "SDR_ARM",
                                            "Re-armed DVB-T TX & restarted DVB-T RX daemon (6.857143 MSPS full-duplex restored)");
                            char j[768];
                            build_sdr_mode_json(&g_tx, j, sizeof(j));
                            send_json(cfd, j);
                        }
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/fpga_cores") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized GET /api/admin/fpga_cores");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char j[8192];
                    build_fpga_cores_json(j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/fpga_core") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized POST /api/admin/fpga_core");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char core_id[48] = "";
                    int set_def = 0;
                    (void)json_get_str(body, "id", core_id, sizeof(core_id));
                    (void)json_get_bool(body, "set_default", &set_def);
                    char err[256] = "";
                    int rc = admin_hotswap_fpga_core(&g_tx, core_id, set_def, err, sizeof(err));
                    if (rc != 0) {
                        int code = (rc == -400) ? 400 : (rc == -404) ? 404 : (rc == -409) ? 409 : 500;
                        const char* st = (code == 400) ? "Bad Request" : (code == 404) ? "Not Found" :
                                         (code == 409) ? "Conflict" : "Internal Server Error";
                        char e_esc[320], resp[512];
                        json_escape_copy(err, e_esc, sizeof(e_esc));
                        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"%s\"}", e_esc);
                        dvbt_access_log(client_ip, req_user, "admin", "FPGA_CORE_ERR", err);
                        send_json_ex(cfd, code, st, NULL, resp);
                    } else {
                        char dt[128];
                        snprintf(dt, sizeof(dt), "Hot-swapped FPGA core to '%s'%s",
                                 core_id, set_def ? " (saved as boot default)" : "");
                        dvbt_access_log(client_ip, req_user, "admin", "FPGA_CORE_SWAP", dt);
                        char j[8192];
                        build_fpga_cores_json(j, sizeof(j));
                        send_json(cfd, j);
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/core_arbiter") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized GET /api/admin/core_arbiter");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char j[1536];
                    build_core_arbiter_json(j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/core_arbiter") == 0) {
                if (!dvbt_role_is_admin(req_role) || (via_cf && !ac_cur.enabled)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Unauthorized POST /api/admin/core_arbiter");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    int bval = 0;
                    double dv = 0.0;
                    char act[32] = "";
                    int changed = 0;
                    pthread_mutex_lock(&g_arb_mu);
                    if (json_get_bool(body, "auto_swap", &bval) == 0) {
                        g_arbiter.auto_swap = bval ? 1 : 0;
                        snprintf(g_arbiter.last_action, sizeof(g_arbiter.last_action),
                                 g_arbiter.auto_swap ? "Auto-Swap ARMED (TX-idle safe)" : "Standby (observe-only)");
                        changed = 1;
                    }
                    if (json_get_double(body, "min_hits", &dv) == 0 && (int)dv >= 1 && (int)dv <= 10) {
                        g_arbiter.min_hits = (int)dv; changed = 1;
                    }
                    if (json_get_double(body, "cooldown_sec", &dv) == 0 && (int)dv >= 5 && (int)dv <= 600) {
                        g_arbiter.cooldown_sec = (int)dv; changed = 1;
                    }
                    if (changed) arbiter_prefs_save();
                    pthread_mutex_unlock(&g_arb_mu);

                    if (changed) {
                        char dt[96];
                        snprintf(dt, sizeof(dt), "Updated Core Arbiter (auto_swap=%d)", g_arbiter.auto_swap);
                        dvbt_access_log(client_ip, req_user, "admin", "FPGA_ARBITER_CFG", dt);
                    }
                    if (json_get_str(body, "action", act, sizeof(act)) == 0 && strcmp(act, "probe") == 0) {
                        arbiter_run_probe(&g_tx, 0);
                    }
                    char j[1536];
                    build_core_arbiter_json(j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (is_maia_path(path)) {
                if (!dvbt_role_can_maia(req_role)) {
                    char dt[96]; snprintf(dt, sizeof(dt), "Blocked Maia SDR access %.8s %.55s", method, path);
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "MAIA_BLOCKED", dt);
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Maia SDR Viewer or Admin role required\"}");
                } else if (!dvbt_role_is_admin(req_role) && strcmp(method, "GET") != 0 && strcmp(method, "HEAD") != 0) {
                    char dt[96]; snprintf(dt, sizeof(dt), "Blocked read-only Maia write %.8s %.50s", method, path);
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "MAIA_BLOCKED", dt);
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Maia SDR access is read-only for your role\"}");
                } else if (launch_maia_proxy(cfd, &g_tx, method, path, raw_path, req, hdr_end, body, body_len, dvbt_role_is_admin(req_role))) {
                    handed_off = 1; goto done_http; // cfd now owned by proxy thread
                } else {
                    send_json_ex(cfd, 502, "Bad Gateway", NULL, "{\"ok\":false,\"error\":\"Maia SDR proxy busy or offline\"}");
                }
            } else if (strncmp(path, "/rx/", 4) == 0 || strcmp(path, "/rx") == 0) {
                if (launch_rx_proxy(cfd, &g_tx, method, raw_path, req, hdr_end, body, body_len, client_ip, is_cf)) {
                    handed_off = 1; goto done_http; // cfd now owned by rx_proxy_thread
                }
                send_json_ex(cfd, 502, "Bad Gateway", NULL, "{\"ok\":false,\"error\":\"RX proxy busy or offline\"}");
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/ws/tx") == 0) {
                if (!dvbt_origin_allowed(req)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "CSWSH_BLOCKED", "Cross-origin /ws/tx upgrade rejected");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Cross-origin WebSocket rejected\"}");
                } else if (req_role < DVBT_ROLE_OPERATOR) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required to transmit\"}");
                } else {
                    char verified_cs[24] = "";
                    int cs_missing = 0;
                    if (ac_cur.enabled && req_role < DVBT_ROLE_ADMIN) {
                        if (!dvbt_users_get_callsign(req_user, verified_cs, sizeof(verified_cs), NULL, 0) || !verified_cs[0]) {
                            cs_missing = 1;
                        }
                    }
                    pthread_mutex_lock(&g_tx.lock);
                    int ws_disarmed = g_tx.sdr_disarmed;
                    int ws_busy = (g_tx.ws_active >= 2);
                    if (!ws_disarmed && !cs_missing && !ws_busy) {
                        g_tx.ws_active++;
                        if (verified_cs[0]) snprintf(g_tx.active_tx_callsign, sizeof(g_tx.active_tx_callsign), "%.31s", verified_cs);
                        g_tx.last_ctrl_hb_ts = now_sec();
                        g_tx.ctrl_hb_required = 1;
                        g_tx.ctrl_is_remote = via_cf ? 1 : 0;
                        g_tx.safety_tripped = 0;
                    }
                    pthread_mutex_unlock(&g_tx.lock);
                    if (ws_disarmed) {
                        send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"DVB-T services are disarmed (External SDR mode). Re-arm in the Admin panel first.\"}");
                    } else if (cs_missing) {
                        send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Account does not have an admin-verified callsign\"}");
                    } else if (ws_busy) {
                        send_json_ex(cfd, 503, "Service Unavailable", NULL, "{\"ok\":false,\"error\":\"TX WebSocket already in use\"}");
                    } else if (try_handle_ws_upgrade(cfd, req, &g_tx)) {
                        dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "WS_TX_OPEN", "Browser webcam stream started");
                        handed_off = 1; goto done_http; // cfd now owned by ws_tx_ingest_thread
                    } else {
                        pthread_mutex_lock(&g_tx.lock);
                        if (g_tx.ws_active > 0) g_tx.ws_active--;
                        pthread_mutex_unlock(&g_tx.lock);
                        cfd->keep_alive = 0;
                        const char* r400 = "HTTP/1.1 400 Bad Request\r\n" DVBT_SEC_HDRS "Content-Length: 11\r\nConnection: close\r\n\r\nBad Upgrade";
                        send_all(cfd, r400, strlen(r400));
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/presets") == 0) {
                char* pj = (char*)malloc(16384);
                if (!pj) {
                    send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"oom\"}");
                } else {
                    pthread_mutex_lock(&g_tx.lock);
                    (void)presets_build_json_locked(pj, 16384);
                    pthread_mutex_unlock(&g_tx.lock);
                    send_json(cfd, pj);
                    free(pj);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/presets") == 0) {
                if (!dvbt_role_can_tx(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required to edit presets\"}");
                } else {
                    char* pj = (char*)malloc(16384);
                    if (!pj) {
                        send_json_ex(cfd, 500, "Internal Server Error", NULL, "{\"ok\":false,\"error\":\"oom\"}");
                    } else {
                        int got_rx = 0, got_tx = 0;
                        DvbtPreset tmp_rx[DVBT_MAX_PRESETS], tmp_tx[DVBT_MAX_PRESETS];
                        int cnt_rx = 0, cnt_tx = 0;
                        got_rx = presets_parse_array(body, "rx", tmp_rx, &cnt_rx);
                        got_tx = presets_parse_array(body, "tx", tmp_tx, &cnt_tx);
                        pthread_mutex_lock(&g_tx.lock);
                        if (got_rx) {
                            memcpy(g_rx_presets, tmp_rx, (size_t)cnt_rx * sizeof(DvbtPreset));
                            g_rx_preset_cnt = cnt_rx;
                        }
                        if (got_tx) {
                            memcpy(g_tx_presets, tmp_tx, (size_t)cnt_tx * sizeof(DvbtPreset));
                            g_tx_preset_cnt = cnt_tx;
                        }
                        if (got_rx || got_tx) presets_save_locked();
                        (void)presets_build_json_locked(pj, 16384);
                        pthread_mutex_unlock(&g_tx.lock);
                        send_json(cfd, pj);
                        free(pj);
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/admin/tx_rf") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char j[768];
                    DvbtKeyAssessment ka;
                    pthread_mutex_lock(&g_tx.lock);
                    dvbt_stream_key_assess(g_tx.rtmp_key, g_tx.callsign, &ka);
                    snprintf(j, sizeof(j),
                             "{\"ok\":true,\"atten_db\":%.1f,\"iq_gain_db\":%.1f,\"allow_remote_gain\":%s,"
                             "\"rtmp_key\":\"%s\",\"rtmp_key_weak\":%s,\"rtmp_key_code\":\"%s\","
                             "\"rtmp_key_reason\":\"%s\",\"rtmp_key_generated\":%s,"
                             "\"deadman_sec\":%d,\"max_tx_sec\":%d}",
                             g_tx.atten_db, g_tx.iq_gain_db, g_tx.allow_remote_gain ? "true" : "false",
                             g_tx.rtmp_key, ka.weak ? "true" : "false", ka.code, ka.reason,
                             g_tx.rtmp_key_generated ? "true" : "false",
                             g_tx.deadman_sec, g_tx.max_tx_sec);
                    pthread_mutex_unlock(&g_tx.lock);
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/admin/tx_rf") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Non-admin attempted /api/admin/tx_rf");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    double att = g_tx.atten_db, iqg = g_tx.iq_gain_db;
                    double dm_d = (double)g_tx.deadman_sec, tot_d = (double)g_tx.max_tx_sec;
                    int rem = g_tx.allow_remote_gain;
                    int gen_rk = 0, force_weak = 0;
                    char rk_in[48] = "", rk_clean[48] = "";
                    int got_att = (json_get_double(body, "atten_db", &att) == 0);
                    int got_iqg = (json_get_double(body, "iq_gain_db", &iqg) == 0);
                    int got_rem = (json_get_bool(body, "allow_remote_gain", &rem) == 0);
                    int got_gen = (json_get_bool(body, "rtmp_key_generate", &gen_rk) == 0 && gen_rk);
                    (void)json_get_bool(body, "force_weak", &force_weak);
                    int got_rk  = (!got_gen && json_get_str(body, "rtmp_key", rk_in, sizeof(rk_in)) == 0);
                    int got_dm  = (json_get_double(body, "deadman_sec", &dm_d) == 0);
                    int got_tot = (json_get_double(body, "max_tx_sec", &tot_d) == 0);
                    if (got_rk) {
                        sanitize_rtmp_key(rk_in, rk_clean, sizeof(rk_clean));
                        if (!rk_clean[0]) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"Stream key must use letters, digits, _ or -\"}");
                            goto done_http;
                        }
                        DvbtKeyAssessment cand_ka;
                        pthread_mutex_lock(&g_tx.lock);
                        int is_weak = dvbt_stream_key_assess(rk_clean, g_tx.callsign, &cand_ka);
                        pthread_mutex_unlock(&g_tx.lock);
                        if (is_weak && !force_weak) {
                            char errj[640];
                            snprintf(errj, sizeof(errj),
                                     "{\"ok\":false,\"weak_key\":true,\"rtmp_key_weak\":true,"
                                     "\"rtmp_key_code\":\"%s\",\"rtmp_key_reason\":\"%s\",\"error\":\"%s\"}",
                                     cand_ka.code, cand_ka.reason, cand_ka.reason);
                            dvbt_access_log(client_ip, req_user, "admin", "TX_RTMP_KEY_WEAK", cand_ka.reason);
                            send_json_ex(cfd, 400, "Bad Request", NULL, errj);
                            goto done_http;
                        }
                    }
                    if (att > 0.0) att = -att;
                    if (att < -89.0) att = -89.0;
                    if (iqg < -12.0) iqg = -12.0;
                    if (iqg > 20.0)  iqg = 20.0;
                    int dm_i = (int)(dm_d + 0.5);
                    if (dm_i != 0 && dm_i < 5) dm_i = 5;
                    if (dm_i > 180) dm_i = 180;
                    int tot_i = (int)(tot_d + 0.5);
                    if (tot_i != 0 && tot_i < 10) tot_i = 10;
                    if (tot_i > 3600) tot_i = 3600;
                    DvbtKeyAssessment ka;
                    pthread_mutex_lock(&g_tx.lock);
                    if (got_att) g_tx.atten_db = att;
                    if (got_iqg) {
                        g_tx.iq_gain_db = iqg;
                        g_tx.tx_gain_q12 = iq_gain_db_to_q12(iqg);
                        if (!g_tx.sdr_disarmed && g_tx.fpga && g_tx.fpga->regs) g_tx.fpga->regs[TX_REG_TX_GAIN] = g_tx.tx_gain_q12;
                    }
                    if (got_rem) g_tx.allow_remote_gain = rem ? 1 : 0;
                    if (got_gen) {
                        dvbt_stream_key_generate(g_tx.rtmp_key, sizeof(g_tx.rtmp_key));
                        g_tx.rtmp_key_generated = 1;
                    } else if (got_rk) {
                        snprintf(g_tx.rtmp_key, sizeof(g_tx.rtmp_key), "%s", rk_clean);
                        g_tx.rtmp_key_generated = 0;
                    }
                    if (got_dm) g_tx.deadman_sec = dm_i;
                    if (got_tot) g_tx.max_tx_sec = tot_i;
                    int live = g_tx.on_air && !g_tx.inhibit && !g_tx.sdr_disarmed;
                    tx_rf_prefs_save(&g_tx);
                    dvbt_stream_key_assess(g_tx.rtmp_key, g_tx.callsign, &ka);
                    char j[768];
                    snprintf(j, sizeof(j),
                             "{\"ok\":true,\"atten_db\":%.1f,\"iq_gain_db\":%.1f,\"allow_remote_gain\":%s,"
                             "\"rtmp_key\":\"%s\",\"rtmp_key_weak\":%s,\"rtmp_key_code\":\"%s\","
                             "\"rtmp_key_reason\":\"%s\",\"rtmp_key_generated\":%s,"
                             "\"deadman_sec\":%d,\"max_tx_sec\":%d}",
                             g_tx.atten_db, g_tx.iq_gain_db, g_tx.allow_remote_gain ? "true" : "false",
                             g_tx.rtmp_key, ka.weak ? "true" : "false", ka.code, ka.reason,
                             g_tx.rtmp_key_generated ? "true" : "false",
                             g_tx.deadman_sec, g_tx.max_tx_sec);
                    pthread_mutex_unlock(&g_tx.lock);
                    if (got_att && live) rf_tx_set_atten(att);
                    if (got_rem) {
                        dvbt_access_log(client_ip, req_user, "admin", "TX_RF_POLICY",
                                        rem ? "Enabled remote TX gain adjustment" : "Locked remote TX gain adjustment");
                    }
                    if (got_gen) {
                        dvbt_access_log(client_ip, req_user, "admin", "TX_RTMP_KEY_GEN", "Generated new random OBS RTMP stream key");
                    } else if (got_rk) {
                        dvbt_access_log(client_ip, req_user, "admin", ka.weak ? "TX_RTMP_KEY_WEAK" : "TX_RTMP_KEY",
                                        ka.weak ? "Admin saved weak OBS RTMP stream key (override)" : "Updated OBS RTMP stream key");
                    }
                    if (got_dm || got_tot) {
                        char dt[128];
                        snprintf(dt, sizeof(dt), "Updated TX safety timers: deadman=%ds, max_tx=%ds", g_tx.deadman_sec, g_tx.max_tx_sec);
                        dvbt_access_log(client_ip, req_user, "admin", "TX_SAFETY_POLICY", dt);
                    }
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/heartbeat") == 0) {
                if (!dvbt_role_can_tx(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else {
                    char j[256];
                    pthread_mutex_lock(&g_tx.lock);
                    double now_t = now_sec();
                    g_tx.last_ctrl_hb_ts = now_t;
                    int eff_dm = tx_eff_deadman_sec_locked(&g_tx);
                    double on_air_s = (g_tx.on_air && g_tx.sess.active && g_tx.sess.t0 > 0.0) ? (now_t - g_tx.sess.t0) : 0.0;
                    double tot_rem = (g_tx.on_air && g_tx.max_tx_sec > 0) ? ((double)g_tx.max_tx_sec - on_air_s) : -1.0;
                    if (tot_rem < 0.0 && g_tx.on_air && g_tx.max_tx_sec > 0) tot_rem = 0.0;
                    snprintf(j, sizeof(j),
                             "{\"ok\":true,\"on_air\":%s,\"deadman_sec\":%d,\"max_tx_sec\":%d,\"tot_rem_s\":%.1f,\"op_mode\":\"repeater\"}",
                             g_tx.on_air ? "true" : "false", eff_dm, g_tx.max_tx_sec, tot_rem);
                    pthread_mutex_unlock(&g_tx.lock);
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/mux/status") == 0) {
                static char mj[16384];
                int n = snprintf(mj, sizeof(mj), "{\"ok\":true,\"mux\":");
                if (n < 0 || (size_t)n >= sizeof(mj) - 2) n = 0;
                int mn = mux_status_json(&g_mux, mj + n, sizeof(mj) - (size_t)n - 2);
                if (mn > 0) {
                    size_t tot_n = (size_t)n + (size_t)mn;
                    n = (tot_n < sizeof(mj) - 2) ? (int)tot_n : (int)(sizeof(mj) - 2);
                }
                snprintf(mj + n, sizeof(mj) - (size_t)n, "}");
                send_json(cfd, mj);
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/mux/config") == 0) {
                char mj[4096];
                mux_config_json(&g_mux, mj, sizeof(mj));
                send_json(cfd, mj);
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/mux/config") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    pthread_mutex_lock(&g_mux.lock);
                    int was = g_mux.enabled;
                    pthread_mutex_unlock(&g_mux.lock);
                    mux_config_apply(&g_mux, body);
                    mux_config_save(&g_mux);
                    pthread_mutex_lock(&g_mux.lock);
                    int now_en = g_mux.enabled;
                    pthread_mutex_unlock(&g_mux.lock);
                    pthread_mutex_lock(&g_tx.lock);
                    if (g_tx.on_air && was != now_en) g_tx.restart_req = 1;   // re-key in the new mode
                    pthread_mutex_unlock(&g_tx.lock);
                    dvbt_access_log(client_ip, req_user, "admin", "MUX_CONFIG", now_en ? "MPTS mux enabled/updated" : "MPTS mux disabled/updated");
                    char mj[4096];
                    mux_config_json(&g_mux, mj, sizeof(mj));
                    send_json(cfd, mj);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/perf") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    cfd->keep_alive = 0;
                    perf_handle_get(cfd, raw_path);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/perf/stream") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else if (perf_handle_stream(cfd, raw_path)) {
                    handed_off = 1; goto done_http;  // cfd now owned by the perf stream thread
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/tx/status") == 0) {
                char j[4096];
                pthread_mutex_lock(&g_tx.lock);
                int can_gain = (!via_cf || dvbt_role_is_admin(req_role) || g_tx.allow_remote_gain) ? 1 : 0;
                pthread_mutex_unlock(&g_tx.lock);
                build_tx_status_json_ex(&g_tx, j, sizeof(j), can_gain);
                send_json(cfd, j);
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/cam/claim") == 0) {
                if (!dvbt_role_can_tx(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else {
                char cid[48] = "";
                if (json_get_str(body, "id", cid, sizeof(cid)) == 0 && cid[0]) {
                    char clean[48] = "";
                    size_t j = 0;
                    for (size_t i = 0; cid[i] && j + 1 < sizeof(clean); ++i) {
                        unsigned char c = (unsigned char)cid[i];
                        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                            (c >= '0' && c <= '9') || c == '_' || c == '-') {
                            clean[j++] = (char)c;
                        }
                    }
                    clean[j] = '\0';
                    if (clean[0]) {
                        pthread_mutex_lock(&g_tx.lock);
                        snprintf(g_tx.cam_claim_id, sizeof(g_tx.cam_claim_id), "%s", clean);
                        pthread_mutex_unlock(&g_tx.lock);
                    }
                }
                char j[128];
                pthread_mutex_lock(&g_tx.lock);
                snprintf(j, sizeof(j), "{\"ok\":true,\"cam_claim_id\":\"%s\"}", g_tx.cam_claim_id);
                pthread_mutex_unlock(&g_tx.lock);
                send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/start") == 0) {
                pthread_mutex_lock(&g_tx.lock);
                int tx_disarmed = g_tx.sdr_disarmed;
                pthread_mutex_unlock(&g_tx.lock);
                if (req_role < DVBT_ROLE_OPERATOR) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required to transmit\"}");
                } else if (tx_disarmed) {
                    send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"DVB-T services are disarmed (External SDR mode). Re-arm DVB-T services in the Admin panel first.\"}");
                } else {
                    char verified_cs[24] = "";
                    int cs_missing = 0;
                    if (ac_cur.enabled && req_role < DVBT_ROLE_ADMIN) {
                        if (!dvbt_users_get_callsign(req_user, verified_cs, sizeof(verified_cs), NULL, 0) || !verified_cs[0]) {
                            cs_missing = 1;
                        }
                    }
                    if (cs_missing) {
                        send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Account does not have an admin-verified callsign\"}");
                    } else {
                        char std_s[16] = "";
                        int req_std = -1;
                        if (json_get_str(body, "standard", std_s, sizeof(std_s)) == 0 && std_s[0]) {
                            if (strcasecmp(std_s, "dvbt2") == 0 || strcasecmp(std_s, "dvb-t2") == 0 || strcmp(std_s, "t2") == 0) req_std = 1;
                            else if (strcasecmp(std_s, "ntsc_am") == 0 || strcasecmp(std_s, "ntsc-am") == 0 || strcasecmp(std_s, "ntsc") == 0) req_std = 2;
                            else if (strcasecmp(std_s, "ntsc_fm") == 0 || strcasecmp(std_s, "ntsc-fm") == 0) req_std = 3;
                            else if (strcasecmp(std_s, "dvbt") == 0 || strcasecmp(std_s, "dvb-t") == 0 || strcmp(std_s, "t") == 0) req_std = 0;
                        }
                        int eff_std = (req_std >= 0) ? req_std : g_tx.standard;
                        char mod_s[16] = "";
                        double mod_d = -1.0;
                        int has_mod_s = (eff_std < 2 && json_get_str(body, "modulation", mod_s, sizeof(mod_s)) == 0 && mod_s[0]);
                        int has_mod_n = (eff_std < 2 && json_get_double(body, "mod_code", &mod_d) == 0);
                        int req_mod = -1;
                        if (has_mod_s) {
                            req_mod = (eff_std == 1) ? parse_t2_mod_code(mod_s, -1) : parse_mod_code(mod_s, -1);
                        } else if (has_mod_n) {
                            int m = (int)mod_d;
                            int max_m = (eff_std == 1) ? 3 : DVBT_MOD_64QAM;
                            if (m >= DVBT_MOD_QPSK && m <= max_m) req_mod = m;
                        }
                        if (eff_std == 1 && !tx_fpga_has_t2(g_tx.fpga)) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"DVB-T2 TX requires Hybrid DVB-T / DVB-T2 Core v1.0 (hot-swap to tezuka_dvbt2 in Operator -> FPGA Cores).\"}");
                        } else if ((has_mod_s || has_mod_n) && req_mod < 0) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"Unsupported modulation (use QPSK, 16QAM, 64QAM, or 256QAM for DVB-T2).\"}");
                        } else if (eff_std == 0 && req_mod > DVBT_MOD_QPSK && !tx_fpga_has_v5(g_tx.fpga)) {
                            send_json_ex(cfd, 400, "Bad Request", NULL,
                                         "{\"ok\":false,\"error\":\"16-QAM and 64-QAM require FPGA v5 bitstream (current FPGA v4 supports QPSK).\"}");
                        } else {
                        // Hybrid Core v1 ARM-FEC feasibility guard (lifted automatically when Dedicated HW-FEC T2 core is active)
                        double req_bw_chk = g_tx.bw_mhz;
                        (void)json_get_double(body, "bw_mhz", &req_bw_chk);
                        if (eff_std == 1 && !tx_fpga_has_t2_hw_fec(g_tx.fpga)) {
                            if (req_bw_chk > 2.05) {
                                send_json_ex(cfd, 400, "Bad Request", NULL,
                                             "{\"ok\":false,\"error\":\"Hybrid Core (ARM DVB-T2 TX FEC) supports 1-2 MHz BW only; use DVB-T for 3-8 MHz or load Dedicated HW-FEC DVB-T2 Core.\"}");
                                goto tx_start_done;
                            }
                            if ((req_bw_chk > 1.25 && req_mod > DVBT2_MOD_QPSK) ||
                                (req_bw_chk <= 1.25 && req_mod > DVBT2_MOD_16QAM)) {
                                send_json_ex(cfd, 400, "Bad Request", NULL,
                                             "{\"ok\":false,\"error\":\"Hybrid Core (ARM DVB-T2 TX FEC) supports QPSK at 1.7-2 MHz and QPSK/16-QAM at 1 MHz; higher QAM requires Dedicated HW-FEC DVB-T2 Core.\"}");
                                goto tx_start_done;
                            }
                        } else if (eff_std == 1 && tx_fpga_has_t2_hw_fec(g_tx.fpga)) {
                            if (req_bw_chk > 4.5 && req_mod == DVBT2_MOD_256QAM) {
                                send_json_ex(cfd, 400, "Bad Request", NULL,
                                             "{\"ok\":false,\"error\":\"Dedicated HW-FEC DVB-T2 TX supports 256-QAM up to 4 MHz BW and QPSK/16/64-QAM up to 6 MHz (18.15 Mbps).\"}");
                                goto tx_start_done;
                            }
                        }
                        pthread_mutex_lock(&g_tx.lock);
                        if (!g_tx.inhibit) {
                            double f = g_tx.freq_mhz, bw = g_tx.bw_mhz, att = g_tx.atten_db, iqg = g_tx.iq_gain_db, gi_d = (double)g_tx.gi_sel;
                            double pp_d = (double)g_tx.t2_pp;
                            int vox = 0;
                            char src[128] = "", fec_s[16] = "", gi_s[16] = "", cs[32] = "";
                            int can_gain = (!via_cf || dvbt_role_is_admin(req_role) || g_tx.allow_remote_gain) ? 1 : 0;
                            (void)json_get_double(body, "freq_mhz", &f);
                            (void)json_get_double(body, "bw_mhz", &bw);
                            if (can_gain) {
                                (void)json_get_double(body, "atten_db", &att);
                                (void)json_get_double(body, "iq_gain_db", &iqg);
                            }
                            (void)json_get_bool(body, "auto_key", &vox);
                            (void)json_get_str(body, "source", src, sizeof(src));
                            (void)json_get_str(body, "fec_rate", fec_s, sizeof(fec_s));
                            (void)json_get_str(body, "gi_str", gi_s, sizeof(gi_s));
                            int has_gi_num = (json_get_double(body, "gi_sel", &gi_d) == 0);
                            int has_pp = (json_get_double(body, "t2_pp", &pp_d) == 0);
                            (void)json_get_str(body, "callsign", cs, sizeof(cs));
                            {
                                double port_d = 0.0;
                                if (json_get_double(body, "rf_port", &port_d) == 0 &&
                                    (port_d == 1.0 || port_d == 2.0) && (int)port_d != g_tx_rf_port) {
                                    g_tx_rf_port = (int)port_d;
                                    tx_rf_prefs_save(&g_tx);
                                }
                            }
                            if (!isfinite(f) || f < 70.0 || f > 6000.0) f = g_tx.freq_mhz;
                            if (!isfinite(bw) || bw < 0.2 || bw > 8.0) bw = g_tx.bw_mhz;
                            if (!isfinite(att)) att = g_tx.atten_db;
                            if (!isfinite(iqg)) iqg = g_tx.iq_gain_db;
                            if (!isfinite(gi_d)) gi_d = (double)g_tx.gi_sel;
                            if (att > 0.0) att = -att;
                            if (att < -89.0) att = -89.0;
                            if (iqg < -12.0) iqg = -12.0;
                            if (iqg > 20.0)  iqg = 20.0;
                            double prev_bw = g_tx.bw_mhz;
                            int prev_std   = g_tx.standard;
                            int prev_fec   = g_tx.standard ? g_tx.t2_cod : g_tx.fec_code;
                            int prev_gi    = g_tx.standard ? g_tx.t2_gi  : g_tx.gi_sel;
                            int prev_mod   = g_tx.standard ? g_tx.t2_mod : g_tx.mod_code;
                            int prev_pp    = g_tx.t2_pp;
                            int prev_file  = (strcmp(g_tx.source, "file") == 0);
                            double prev_f  = g_tx.freq_mhz;
                            int was_on_air = g_tx.on_air;
                            int rf_changed = (fabs(g_tx.atten_db - att) > 0.01 || fabs(g_tx.iq_gain_db - iqg) > 0.01);
                            g_tx.standard    = eff_std;
                            if (eff_std >= 2) {
                                double nt_aud = (eff_std == 3) ? 6.0 : 4.5;
                                (void)json_get_double(body, "ntsc_audio_mhz", &nt_aud);
                                if (!isfinite(nt_aud) || nt_aud < 0.0 || nt_aud > 7.0) nt_aud = (eff_std == 3) ? 6.0 : 4.5;
                                g_tx.ntsc_audio_mhz = nt_aud;
                            }
                            g_tx.freq_mhz    = f;
                            g_tx.bw_mhz      = (eff_std >= 2) ? (eff_std == 3 ? 12.0 : 6.0) : normalize_bw_mhz(bw);
                            if (eff_std == 1) {
                                if (req_mod >= 0) g_tx.t2_mod = req_mod;
                                if (has_pp && isfinite(pp_d) && pp_d >= 0.0 && pp_d <= 7.0) g_tx.t2_pp = (int)pp_d;
                            } else {
                                if (req_mod >= 0) g_tx.mod_code = req_mod;
                            }
                            g_tx.atten_db    = att;
                            g_tx.iq_gain_db  = iqg;
                            g_tx.tx_gain_q12 = iq_gain_db_to_q12(iqg);
                            if (rf_changed) tx_rf_prefs_save(&g_tx);
                            if (via_cf && !dvbt_role_is_admin(req_role)) {
                                // Remote non-admins may only key TX via the authenticated browser webcam (/ws/tx)
                                g_tx.auto_key = 1;
                                strcpy(g_tx.source, "udp");
                            } else {
                                g_tx.auto_key = vox;
                                if (strncmp(src, "file:/boot/dvbt/test_", 21) == 0 && strstr(src, "..") == NULL) {
                                    int safe_path = 1;
                                    for (const char* p = src + 5; *p; ++p) {
                                        unsigned char c = (unsigned char)*p;
                                        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                                              (c >= '0' && c <= '9') || c == '/' || c == '_' || c == '-' || c == '.')) {
                                            safe_path = 0; break;
                                        }
                                    }
                                    if (safe_path) {
                                        snprintf(g_tx.source, sizeof(g_tx.source), "file");
                                        snprintf(g_tx.ts_file, sizeof(g_tx.ts_file), "%.255s", src + 5);
                                        g_tx.auto_key = 0;
                                    }
                                } else if (strcmp(src, "udp") == 0 || strcmp(src, "tcp") == 0 || strcmp(src, "file") == 0) {
                                    snprintf(g_tx.source, sizeof(g_tx.source), "%.31s", src);
                                }
                            }
                            if (eff_std >= 2) {
                                g_tx.auto_key = 0;
                                snprintf(g_tx.source, sizeof(g_tx.source), "ntsc_card");
                            }
                            if (eff_std == 1) {
                                if (fec_s[0]) g_tx.t2_cod = parse_t2_fec_code(fec_s, g_tx.t2_cod);
                                if (gi_s[0]) g_tx.t2_gi = parse_t2_gi_sel(gi_s, g_tx.t2_gi);
                                else if (has_gi_num && gi_d >= 0.0 && gi_d <= 6.0) g_tx.t2_gi = (int)gi_d;
                            } else {
                                if (fec_s[0]) g_tx.fec_code = parse_fec_code(fec_s, g_tx.fec_code);
                                if (gi_s[0]) g_tx.gi_sel = parse_gi_sel(gi_s, g_tx.gi_sel);
                                else if (has_gi_num) g_tx.gi_sel = ((int)gi_d) & 3;
                            }
                            if (ac_cur.enabled && req_role < DVBT_ROLE_ADMIN) {
                                // Non-admin operator: strictly lock TX SDT to their admin-verified callsign;
                                // NEVER modify admin/station g_tx.callsign, operator.json, or tx_callsign.txt!
                                snprintf(g_tx.active_tx_callsign, sizeof(g_tx.active_tx_callsign), "%.31s", verified_cs);
                            } else if (cs[0]) {
                                sanitize_callsign(cs, g_tx.active_tx_callsign, sizeof(g_tx.active_tx_callsign));
                            } else {
                                g_tx.active_tx_callsign[0] = '\0';
                            }
                            int new_file = (strcmp(g_tx.source, "file") == 0);
                            int cur_fec_v = g_tx.standard ? g_tx.t2_cod : g_tx.fec_code;
                            int cur_gi_v  = g_tx.standard ? g_tx.t2_gi  : g_tx.gi_sel;
                            int cur_mod_v = g_tx.standard ? g_tx.t2_mod : g_tx.mod_code;
                            int same_pipe = was_on_air && !prev_file && !new_file &&
                                            (g_tx.standard == prev_std) &&
                                            (fabs(g_tx.bw_mhz - prev_bw) < 0.05) &&
                                            (cur_fec_v == prev_fec) && (cur_gi_v == prev_gi) &&
                                            (cur_mod_v == prev_mod) && (g_tx.t2_pp == prev_pp) &&
                                            (tx_rf_port_active(g_tx.fpga) == g_tx_port_live);
                            g_tx.want_run = 1;
                            g_tx.safety_tripped = 0;
                            g_tx.last_ctrl_hb_ts = now_sec();
                            g_tx.ctrl_is_remote = via_cf ? 1 : 0;
                            {
                                // Pre-key window for live sources (default 0 = off: RF waits for first video; max 15 s)
                                double pk = 0.0;
                                (void)json_get_double(body, "prekey_s", &pk);
                                if (!isfinite(pk) || pk < 0.0) pk = 0.0;
                                if (pk > 15.0) pk = 15.0;
                                g_tx.prekey_until = (!new_file && g_tx.auto_key && pk > 0.0) ? (now_sec() + pk) : 0.0;
                                pthread_mutex_lock(&g_tx.ring.mtx);
                                g_tx.prekey_in0 = g_tx.ring.total_in_pkts;
                                pthread_mutex_unlock(&g_tx.ring.mtx);
                            }
                            {
                                // Remote/Cloudflare and non-VOX continuous TX (e.g. SD Test Card) always default
                                // to requiring control-link heartbeats. On LAN auto_key VOX streams (UDP/TCP/RTMP),
                                // 2s VOX idle unkey already mutes RF on disconnect, so enforce HTTP heartbeat only
                                // when explicitly requested (require_heartbeat: true) — preserves OBS & older apps.
                                int req_hb = (via_cf || !g_tx.auto_key || new_file) ? 1 : 0;
                                if (!via_cf) (void)json_get_bool(body, "require_heartbeat", &req_hb);
                                g_tx.ctrl_hb_required = via_cf ? 1 : (req_hb ? 1 : 0);
                            }
                            if (same_pipe) {
                                // Seamless live TX LO frequency hop without tearing down FPGA/DMA or clearing ring!
                                if (fabs(g_tx.freq_mhz - prev_f) > 0.0005) g_tx.retune_req = 1;
                                if (rf_changed) {
                                    rf_tx_set_atten(g_tx.atten_db);
                                    if (g_tx.fpga && g_tx.fpga->regs) {
        g_tx.fpga->regs[TX_REG_TX_GAIN] = g_tx.tx_gain_q12;
        if (g_tx.fpga->cfr_ok)
            g_tx.fpga->regs[TX_REG_CFR_CFG] = ((uint32_t)(g_tx.cfr_soft ? 1U : 0U) << 15) | (g_tx.cfr_thresh & 0x7FFFU);
    }
                                }
                            } else {
                                ts_ring_clear(&g_tx.ring);
                                g_tx.restart_req = 1;
                            }
                        } else {
                            snprintf(g_tx.status_msg, sizeof(g_tx.status_msg), "TX INHIBITED — click Clear INHIBIT first");
                        }
                        char tx_dt[128];
                        snprintf(tx_dt, sizeof(tx_dt), "TX start %s %.3f MHz %.2g MHz %s %s GI %s TX%d call=%s",
                                 g_tx.standard ? "DVB-T2" : "DVB-T",
                                 g_tx.freq_mhz, g_tx.bw_mhz,
                                 mod_code_to_str(g_tx.standard ? g_tx.t2_mod : g_tx.mod_code),
                                 g_tx.standard ? t2_fec_code_to_str(g_tx.t2_cod) : fec_code_to_str(g_tx.fec_code),
                                 g_tx.standard ? t2_gi_sel_to_str(g_tx.t2_gi) : gi_sel_to_str(g_tx.gi_sel),
                                 tx_rf_port_active(g_tx.fpga),
                                 g_tx.active_tx_callsign[0] ? g_tx.active_tx_callsign : g_tx.callsign);
                        pthread_mutex_unlock(&g_tx.lock);
                        dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "TX_START", tx_dt);
                        char j[4096]; build_tx_status_json(&g_tx, j, sizeof(j)); send_json(cfd, j);
                        }
                        tx_start_done: ;
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/stop") == 0) {
                if (!dvbt_role_can_tx(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else {
                    pthread_mutex_lock(&g_tx.lock);
                    int was_disarmed = g_tx.sdr_disarmed;
                    if (!was_disarmed) {
                        // Mute immediately and return to Auto-Key Standby (only TX INHIBIT / SDR Disarm disarms auto-key!)
                        strcpy(g_tx.source, "udp");
                        if (g_tx.standard >= 2) g_tx.standard = 0;
                        g_tx.active_tx_callsign[0] = '\0';
                        g_tx.safety_tripped = 0;
                        g_tx.ctrl_hb_required = 0;
                        g_tx.ctrl_is_remote = 0;
                        ts_ring_reset_vox(&g_tx.ring);
                        if (g_tx.inhibit) {
                            g_tx.want_run = 0;
                            g_tx.auto_key = 0;
                            g_tx.restart_req = 0;
                        } else {
                            g_tx.want_run = 1;
                            g_tx.auto_key = 1;
                            g_tx.restart_req = 1;
                        }
                    }
                    pthread_mutex_unlock(&g_tx.lock);
                    if (!was_disarmed) {
                        rf_tx_mute();
                        dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "TX_STOP", "TX stopped and muted (standby armed)");
                    }
                    char j[4096]; build_tx_status_json(&g_tx, j, sizeof(j)); send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && (strcmp(path, "/api/tx/iq_gain") == 0 || strcmp(path, "/api/tx/dpd") == 0)) {
                pthread_mutex_lock(&g_tx.lock);
                int can_gain = (!via_cf || dvbt_role_is_admin(req_role) || g_tx.allow_remote_gain) ? 1 : 0;
                pthread_mutex_unlock(&g_tx.lock);
                if (req_role < DVBT_ROLE_OPERATOR) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else if (!can_gain) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Blocked remote /api/tx/iq_gain");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Permission denied\"}");
                } else {
                    double iqg = 0.0, cfr_t = 0.0, dpd_c = 0.0, dpd_p = 2.5, dpd_pm = 0.0;
                    int cfr_s = 0, dpd_e = 0;
                    char dpd_pr[16] = "";
                    int got_iqg = (json_get_double(body, "iq_gain_db", &iqg) == 0 && isfinite(iqg));
                    int got_cfr_t = (json_get_double(body, "cfr_thresh", &cfr_t) == 0 && isfinite(cfr_t));
                    int got_cfr_s = (json_get_bool(body, "cfr_soft", &cfr_s) == 0);
                    int got_dpd_pr = (json_get_str(body, "dpd_preset", dpd_pr, sizeof(dpd_pr)) == 0 && dpd_pr[0]);
                    int got_dpd_e  = (json_get_bool(body, "dpd_en", &dpd_e) == 0);
                    int got_dpd_c  = (json_get_double(body, "dpd_comp_db", &dpd_c) == 0 && isfinite(dpd_c));
                    int got_dpd_p  = (json_get_double(body, "dpd_p", &dpd_p) == 0 && isfinite(dpd_p));
                    int got_dpd_pm = (json_get_double(body, "dpd_pm_deg", &dpd_pm) == 0 && isfinite(dpd_pm));
                    if (got_iqg || got_cfr_t || got_cfr_s || got_dpd_pr || got_dpd_e || got_dpd_c || got_dpd_p || got_dpd_pm) {
                        pthread_mutex_lock(&g_tx.lock);
                        if (got_iqg) {
                            if (iqg < -12.0) iqg = -12.0;
                            if (iqg > 20.0)  iqg = 20.0;
                            uint16_t q12 = iq_gain_db_to_q12(iqg);
                            g_tx.iq_gain_db  = iqg;
                            g_tx.tx_gain_q12 = q12;
                            if (!g_tx.sdr_disarmed && g_tx.fpga && g_tx.fpga->regs) g_tx.fpga->regs[TX_REG_TX_GAIN] = q12;
                            tx_rf_prefs_save(&g_tx);
                        }
                        if ((got_cfr_t || got_cfr_s) && !g_tx.sdr_disarmed) {
                            if (got_cfr_t) {
                                g_tx.cfr_thresh = (uint16_t)(cfr_t < 0.0 ? 0.0 : (cfr_t > 32767.0 ? 32767.0 : (cfr_t + 0.5)));
                            }
                            if (got_cfr_s) g_tx.cfr_soft = cfr_s ? 1 : 0;
                            if (g_tx.fpga && g_tx.fpga->regs && g_tx.fpga->cfr_ok) {
                                g_tx.fpga->regs[TX_REG_CFR_CFG] = ((uint32_t)(g_tx.cfr_soft ? 1U : 0U) << 15) | (g_tx.cfr_thresh & 0x7FFFU);
                            }
                            tx_rf_prefs_save(&g_tx);
                        }
                        if ((got_dpd_pr || got_dpd_e || got_dpd_c || got_dpd_p || got_dpd_pm) && !g_tx.sdr_disarmed) {
                            if (got_dpd_pr) {
                                if (strcmp(dpd_pr, "off") == 0) {
                                    g_tx.dpd_en = 0; g_tx.dpd_comp_db = 0.0; g_tx.dpd_p = 2.5; g_tx.dpd_pm_deg = 0.0;
                                    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "off");
                                } else if (strcmp(dpd_pr, "mild") == 0) {
                                    g_tx.dpd_en = 1; g_tx.dpd_comp_db = 2.0; g_tx.dpd_p = 3.0; g_tx.dpd_pm_deg = -5.0;
                                    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "mild");
                                } else if (strcmp(dpd_pr, "kh6htv") == 0) {
                                    g_tx.dpd_en = 1; g_tx.dpd_comp_db = 3.5; g_tx.dpd_p = 2.5; g_tx.dpd_pm_deg = -10.0;
                                    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "kh6htv");
                                } else if (strcmp(dpd_pr, "strong") == 0) {
                                    g_tx.dpd_en = 1; g_tx.dpd_comp_db = 5.0; g_tx.dpd_p = 2.2; g_tx.dpd_pm_deg = -15.0;
                                    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "strong");
                                } else {
                                    snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "custom");
                                }
                            }
                            if (got_dpd_e)  g_tx.dpd_en = dpd_e ? 1 : 0;
                            if (got_dpd_c)  { g_tx.dpd_comp_db = dpd_c; if (!got_dpd_pr) snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "custom"); }
                            if (got_dpd_p)  g_tx.dpd_p = dpd_p;
                            if (got_dpd_pm) { g_tx.dpd_pm_deg = dpd_pm; if (!got_dpd_pr) snprintf(g_tx.dpd_preset, sizeof(g_tx.dpd_preset), "custom"); }
                            if (g_tx.dpd_p < 1.2) g_tx.dpd_p = 2.5;
                            tx_fpga_load_dpd_rapp(g_tx.fpga, g_tx.dpd_en, g_tx.dpd_comp_db, g_tx.dpd_p, g_tx.dpd_pm_deg);
                            tx_rf_prefs_save(&g_tx);
                        }
                        pthread_mutex_unlock(&g_tx.lock);
                    }
                    char j[4096]; build_tx_status_json_ex(&g_tx, j, sizeof(j), can_gain); send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/atten") == 0) {
                pthread_mutex_lock(&g_tx.lock);
                int can_gain = (!via_cf || dvbt_role_is_admin(req_role) || g_tx.allow_remote_gain) ? 1 : 0;
                pthread_mutex_unlock(&g_tx.lock);
                if (req_role < DVBT_ROLE_OPERATOR) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else if (!can_gain) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "FORBIDDEN", "Blocked remote /api/tx/atten");
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Permission denied\"}");
                } else {
                    double att = 0.0;
                    if (json_get_double(body, "atten_db", &att) == 0 && isfinite(att)) {
                        if (att > 0.0) att = -att;
                        if (att < -89.0) att = -89.0;
                        pthread_mutex_lock(&g_tx.lock);
                        g_tx.atten_db = att;
                        int live = g_tx.on_air && !g_tx.inhibit && !g_tx.sdr_disarmed;
                        tx_rf_prefs_save(&g_tx);
                        pthread_mutex_unlock(&g_tx.lock);
                        if (live) rf_tx_set_atten(att);
                    }
                    char j[4096]; build_tx_status_json_ex(&g_tx, j, sizeof(j), can_gain); send_json(cfd, j);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/operator") == 0) {
                char j[512];
                build_operator_json(&g_tx, j, sizeof(j));
                send_json(cfd, j);
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/operator") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required\"}");
                } else {
                    char nm[64] = "", cs[32] = "", loc[16] = "";
                    int skip = 0;
                    int has_nm = (json_get_str(body, "name", nm, sizeof(nm)) == 0);
                    int has_cs = (json_get_str(body, "callsign", cs, sizeof(cs)) == 0);
                    int has_loc = (json_get_str(body, "locator", loc, sizeof(loc)) == 0);
                    (void)json_get_bool(body, "skip", &skip);
                    pthread_mutex_lock(&g_tx.lock);
                    if (has_nm) sanitize_safe_text(nm, g_tx.op_name, sizeof(g_tx.op_name));
                    if (has_loc) sanitize_safe_text(loc, g_tx.op_locator, sizeof(g_tx.op_locator));
                    if (skip) {
                        g_tx.op_configured = 1;
                        if (!has_cs || !cs[0]) snprintf(g_tx.callsign, sizeof(g_tx.callsign), "SWL");
                    } else if (has_cs && cs[0]) {
                        sanitize_callsign(cs, g_tx.callsign, sizeof(g_tx.callsign));
                        g_tx.op_configured = 1;
                    }
                    save_operator_profile(&g_tx);
                    if (g_tx.op_configured && g_tx.callsign[0] && strcmp(g_tx.callsign, "SWL") != 0) {
                        save_callsign(g_tx.callsign);
                    }
                    pthread_mutex_unlock(&g_tx.lock);
                    char j[512];
                    build_operator_json(&g_tx, j, sizeof(j));
                    send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/port") == 0) {
                if (!dvbt_role_can_tx(req_role)) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else {
                    double port_d = 0.0;
                    if (json_get_double(body, "rf_port", &port_d) != 0 || (port_d != 1.0 && port_d != 2.0)) {
                        send_json_ex(cfd, 400, "Bad Request", NULL, "{\"ok\":false,\"error\":\"rf_port must be 1 or 2\"}");
                    } else if ((int)port_d == 2 && (!g_tx.fpga || !g_tx.fpga->chan_sel_ok)) {
                        send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"TX2 requires FPGA with TX port select\"}");
                    } else {
                        int want_p = ((int)port_d == 2) ? 2 : 1;
                        pthread_mutex_lock(&g_tx.lock);
                        int changed = (g_tx_rf_port != want_p);
                        g_tx_rf_port = want_p;
                        tx_rf_prefs_save(&g_tx);
                        if (changed && g_tx.on_air) {
                            g_tx.restart_req = 1;
                        }
                        char pdt[48];
                        snprintf(pdt, sizeof(pdt), "TX RF port -> TX%d", want_p);
                        pthread_mutex_unlock(&g_tx.lock);
                        dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "TX_PORT", pdt);
                        char j[4096]; build_tx_status_json(&g_tx, j, sizeof(j)); send_json(cfd, j);
                    }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/callsign") == 0) {
                if (req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL,
                                 "{\"ok\":false,\"error\":\"Callsign is locked to your admin-verified account callsign — submit a callsign change request under Operator for admin review\"}");
                } else {
                    char cs[32] = "";
                    if (json_get_str(body, "callsign", cs, sizeof(cs)) == 0 && cs[0]) {
                        char clean_cs[32];
                        sanitize_callsign(cs, clean_cs, sizeof(clean_cs));
                        pthread_mutex_lock(&g_tx.lock);
                        snprintf(g_tx.callsign, sizeof(g_tx.callsign), "%.31s", clean_cs);
                        snprintf(g_tx.active_tx_callsign, sizeof(g_tx.active_tx_callsign), "%.31s", clean_cs);
                        g_tx.op_configured = 1;
                        save_operator_profile(&g_tx);
                        pthread_mutex_unlock(&g_tx.lock);
                        save_callsign(clean_cs);
                    }
                    char j[4096]; build_tx_status_json(&g_tx, j, sizeof(j)); send_json(cfd, j);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tx/inhibit") == 0) {
                int inh = 1;
                (void)json_get_bool(body, "inhibit", &inh);
                pthread_mutex_lock(&g_tx.lock);
                int is_disarmed = g_tx.sdr_disarmed;
                pthread_mutex_unlock(&g_tx.lock);
                if (req_role < DVBT_ROLE_OPERATOR) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Operator or Admin role required\"}");
                } else if (!inh && req_role < DVBT_ROLE_ADMIN) {
                    send_json_ex(cfd, 403, "Forbidden", NULL, "{\"ok\":false,\"error\":\"Admin role required to clear TX INHIBIT maintenance lockout\"}");
                } else if (is_disarmed && !inh) {
                    send_json_ex(cfd, 409, "Conflict", NULL, "{\"ok\":false,\"error\":\"DVB-T services are disarmed (External SDR mode). Re-arm DVB-T services in the Admin panel first.\"}");
                } else {
                    pthread_mutex_lock(&g_tx.lock);
                    g_tx.inhibit = inh ? 1 : 0;
                    if (g_tx.inhibit) {
                        g_tx.want_run = 0;
                        g_tx.auto_key = 0;
                        g_tx.restart_req = 0;
                        g_tx.active_tx_callsign[0] = '\0';
                        if (!g_tx.sdr_disarmed) {
                            snprintf(g_tx.status_msg, sizeof(g_tx.status_msg), "TX INHIBITED (muted)");
                        }
                    } else if (!g_tx.sdr_disarmed) {
                        (void)unlink("/tmp/dvbt_tx_inhibit");
                        strcpy(g_tx.source, "udp");
                        ts_ring_reset_vox(&g_tx.ring);
                        g_tx.want_run = 1;
                        g_tx.auto_key = 1;
                        g_tx.restart_req = 1;
                        snprintf(g_tx.status_msg, sizeof(g_tx.status_msg),
                                 "Standby (Armed) — waiting for RTMP :1935 / UDP :5000 / TCP :9002...");
                    }
                    int do_mute = (inh && !g_tx.sdr_disarmed) ? 1 : 0;
                    pthread_mutex_unlock(&g_tx.lock);
                    if (do_mute) rf_tx_mute();
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "TX_INHIBIT",
                                    inh ? "TX INHIBIT enabled" : "TX INHIBIT cleared");
                    char j[4096]; build_tx_status_json(&g_tx, j, sizeof(j)); send_json(cfd, j);
                }
            } else {
                cfd->keep_alive = 0;
                const char* r = "HTTP/1.1 404 Not Found\r\n" DVBT_SEC_HDRS "Content-Length: 9\r\nConnection: close\r\n\r\nNot Found";
                send_all(cfd, r, strlen(r));
            }
        }
        }
    done_http:
        pthread_mutex_unlock(&g_tx_http_mtx);
        if (handed_off || !cfd->keep_alive) break;
        req[req_total] = saved_ch;
        size_t rem = tot - req_total;
        if (rem > 0) memmove(req, req + req_total, rem);
        buf_len = rem;
    }
    free(req);
    if (!handed_off) dvbt_conn_close(cfd);
    __atomic_fetch_sub(&g_tx_http_workers, 1, __ATOMIC_RELAXED);
    return NULL;
}
