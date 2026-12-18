// ============================================================================
// allstar_fpga.h — LibreSDR Zynq-7020 AllStar NBFM FPGA MMIO Driver (0x43C50000)
// + AD9363A Simplex/Split RF Frontend Controller + Host Simulation Backend
// ============================================================================
#ifndef ALLSTAR_FPGA_H
#define ALLSTAR_FPGA_H

#include <fcntl.h>
#include <math.h>
#include <setjmp.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "allstar_config.h"

#define ASL_FPGA_MAGIC        0x41534C46U /* "ASLF" */
#define ASL_REG_CTRL          (0x00 / 4)
#define ASL_REG_STATUS        (0x04 / 4)
#define ASL_REG_MAGIC         (0x08 / 4)
#define ASL_REG_VERSION       (0x0C / 4)
#define ASL_REG_SQL_TH        (0x10 / 4)
#define ASL_REG_NOISE_TH      (0x14 / 4)
#define ASL_REG_TELEMETRY     (0x18 / 4)
#define ASL_REG_PEAK_DEV      (0x1C / 4)
#define ASL_REG_RX_GAIN_DEV   (0x20 / 4)
#define ASL_REG_TX_IQ_SCALE   (0x24 / 4)
#define ASL_REG_CTCSS_COEFF   (0x28 / 4)
#define ASL_REG_CTCSS_TH      (0x2C / 4)
#define ASL_REG_CTCSS_PWR     (0x30 / 4)
#define ASL_REG_TX_CTCSS_INC  (0x34 / 4)
#define ASL_REG_DCS_CFG       (0x38 / 4)
#define ASL_REG_DTMF_TH       (0x3C / 4)
#define ASL_REG_DTMF_POP      (0x40 / 4)
#define ASL_REG_RX_AUDIO      (0x44 / 4)
#define ASL_REG_TX_AUDIO      (0x48 / 4)
#define ASL_REG_BEEP_INC      (0x4C / 4)
#define ASL_REG_BEEP_CTRL     (0x50 / 4)
#define ASL_REG_CW_INC        (0x54 / 4)
#define ASL_REG_CW_CTRL       (0x58 / 4)
#define ASL_REG_CW_CHAR       (0x5C / 4)
#define ASL_REG_FIFO_CLR      (0x60 / 4)

typedef struct {
    int                fd;
    volatile uint32_t* regs;
    uint32_t           base;
    uint32_t           version;
    int                sim_mode;
    int                ptt_state;
    uint32_t           ctrl_shadow;
    // Sim telemetry
    uint16_t           sim_rssi;
    uint16_t           sim_noise;
    uint16_t           sim_peak_dev;
    int                sim_cor;
    int                sim_ctcss_lock;
    int                sim_cw_busy;
    int                rx_lo_pd_active;
} AllstarFpga;

typedef struct {
    int      enabled;
    int      ptt_active;
    int      sql_open;
    int      ctcss_lock;
    int      dcs_lock;
    int      cor_active;
    int      dtmf_active;
    int      cw_busy;
    int      beep_busy;
    int      rx_fifo_lvl;
    int      tx_fifo_lvl;
    int      dtmf_fifo_lvl;
    uint16_t rssi_raw;
    double   rssi_dbm;
    uint16_t noise_raw;
    double   peak_dev_khz;
    uint16_t tx_underruns;
    uint32_t ctcss_power;
} AllstarFpgaStatus;

static int asl_sysfs_write(const char* attr, const char* val) {
    char path[192];
    snprintf(path, sizeof(path), "/sys/bus/iio/devices/iio:device0/%s", attr);
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = write(fd, val, strlen(val));
    close(fd);
    return (n >= 0) ? 0 : -1;
}

static uint32_t asl_dcs_golay23(int octal_code) {
    // Interpret decimal integer written like 23 -> octal 023 (or 114 -> octal 114)
    int d2 = (octal_code / 100) & 7;
    int d1 = ((octal_code / 10) % 10) & 7;
    int d0 = (octal_code % 10) & 7;
    uint32_t oct_bin = (uint32_t)((d2 << 6) | (d1 << 3) | d0);
    uint32_t data = (oct_bin & 0x1FFU) | (4U << 9);
    uint32_t rem = data << 11;
    for (int i = 22; i >= 11; --i) {
        if (rem & (1U << i)) rem ^= (0xC75U << (i - 11));
    }
    return ((data << 11) | (rem & 0x7FFU)) & 0x7FFFFFU;
}

static uint32_t asl_ctcss_coeff_q15(double freq_hz) {
    if (freq_hz < 50.0 || freq_hz > 300.0) freq_hz = 100.0;
    int32_t c = (int32_t)llround(2.0 * cos(2.0 * M_PI * freq_hz / 8000.0) * 32768.0);
    return (uint32_t)(c & 0x3FFFF);
}

static uint32_t asl_dds_inc_48k(double freq_hz) {
    if (freq_hz < 10.0) freq_hz = 10.0;
    return (uint32_t)llround((freq_hz / 48000.0) * 4294967296.0);
}

static void allstar_rf_mute(void) {
    (void)asl_sysfs_write("out_voltage0_hardwaregain", "-89.75");
    (void)asl_sysfs_write("out_voltage1_hardwaregain", "-89.75");
    (void)asl_sysfs_write("out_altvoltage1_TX_LO_powerdown", "1");
}

static _Thread_local sigjmp_buf g_asl_mmio_jmp;
static _Thread_local volatile sig_atomic_t g_asl_mmio_guard = 0;

static void asl_sigbus_handler(int sig) {
    (void)sig;
    if (g_asl_mmio_guard) {
        g_asl_mmio_guard = 0;
        siglongjmp(g_asl_mmio_jmp, 1);
    }
    _exit(128 + SIGBUS);
}

static int asl_safe_read32(volatile uint32_t* addr, uint32_t* out) {
    static int installed = 0;
    if (!installed) {
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = asl_sigbus_handler;
        sigemptyset(&sa.sa_mask);
        (void)sigaction(SIGBUS, &sa, NULL);
        installed = 1;
    }
    if (sigsetjmp(g_asl_mmio_jmp, 1) != 0) {
        g_asl_mmio_guard = 0;
        return -1;
    }
    g_asl_mmio_guard = 1;
    uint32_t v = *addr;
    g_asl_mmio_guard = 0;
    if (out) *out = v;
    return 0;
}

// Ensure LibreSDR's vctcxo_lock IP (0x43C00000) is not stuck at its uncalibrated
// post-reset DAC default (0x2800 = 10240 -> ~-16 ppm / -7.2 kHz off on 70 cm!)
// after cold boot or FPGA bitstream hot-swap when no external 10 MHz GPSDO is attached.
static void asl_vctcxo_ensure_centered(void) {
    if (access("/sys/firmware/devicetree/base/amba_pl@0/vcxoctrl@43c00000", F_OK) != 0) return;
    int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) return;
    void* map = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)0x43C00000U);
    close(fd);
    if (map == MAP_FAILED) return;
    volatile uint32_t* vcxo = (volatile uint32_t*)map;
    uint32_t st = 0, dac = 0, ctrl = 0;
    if (asl_safe_read32(&vcxo[0x10 / 4], &st) == 0 &&
        asl_safe_read32(&vcxo[0x08 / 4], &dac) == 0 &&
        asl_safe_read32(&vcxo[0x00 / 4], &ctrl) == 0) {
        int ref_present = (int)((st >> 1) & 1U);
        int locked      = (int)(st & 1U);
        uint32_t live   = dac & 0xFFFFU;
        if (!ref_present && !locked) {
            uint32_t target = live;
            if (live <= 16384U) {
                target = 35570U; // Tezuka LibreSDR VCTCXO nominal center code
                const char* confs[2] = {"/boot/gpsdo/gpsdo.conf", "/etc/default/gpsdo"};
                for (int i = 0; i < 2; ++i) {
                    FILE* f = fopen(confs[i], "r");
                    if (!f) continue;
                    char line[160];
                    while (fgets(line, sizeof(line), f)) {
                        const char* p = strstr(line, "CENTER_DEFAULT=");
                        if (p && (p == line || p[-1] == ' ' || p[-1] == '\t')) {
                            unsigned long v = strtoul(p + 15, NULL, 10);
                            if (v >= 18000UL && v <= 55000UL) target = (uint32_t)v;
                        }
                    }
                    fclose(f);
                    if (target != 35570U) break;
                }
            }
            // Snap to clean 12-bit DAC step and set BOTH bit0 (dac_mode=1 manual hold) AND
            // bit1 (dac_dither_dis=1) to disable 24.4 kHz first-order delta-sigma DAC dithering
            // which otherwise FM-modulates the 40 MHz VCTCXO at ~1.4/2.2 kHz on both RX and TX!
            target &= ~0xFU;
            if (live <= 16384U || (ctrl & 3U) != 3U || target != live) {
                vcxo[0x04 / 4] = (target << 16) | target;
                vcxo[0x00 / 4] = 0x0001F1F3U; // Manual hold + dac_dither_dis=1 (zero Vtune FM spurs!)
                fprintf(stderr, "allstar: LibreSDR VCTCXO centered & dither-muted (was DAC=%u ctrl=0x%08X -> DAC=%u)\n",
                        (unsigned)live, (unsigned)ctrl, (unsigned)target);
            }
        }
    }
    munmap(map, 0x1000);
}

// Switch ADI axi_ad9361 DAC channels (0x79024000) from default DDS (0) to DMA/FIFO (2)
// so allstar_fm_0's NBFM I/Q modulator stream actually drives TX1/TX2 DACs!
static void asl_ad9361_enable_dac_fifo(void) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) return;
    void* map = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)0x79024000U);
    close(fd);
    if (map == MAP_FAILED) return;
    volatile uint32_t* dac = (volatile uint32_t*)map;
    uint32_t ver = 0;
    if (asl_safe_read32(&dac[0], &ver) == 0 && ver != 0U && ver != 0xFFFFFFFFU) {
        dac[0x418 / 4] = 2U; // TX1 I -> DMA/FIFO
        dac[0x458 / 4] = 2U; // TX1 Q -> DMA/FIFO
        dac[0x498 / 4] = 2U; // TX2 I -> DMA/FIFO
        dac[0x4D8 / 4] = 2U; // TX2 Q -> DMA/FIFO
        dac[0x044 / 4] = 1U; // DAC_REG_CNTRL_1 SYNC
    }
    munmap(map, 0x1000);
}

static int allstar_fpga_open(AllstarFpga* f, uint32_t base, int force_sim) {
    memset(f, 0, sizeof(*f));
    f->fd = -1;
    f->base = base;
    if (force_sim || base == 0) {
        f->sim_mode = 1;
        f->version  = 0x00010000U;
        f->sim_rssi = 320;
        f->sim_noise = 1100;
        return 0;
    }

    int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) {
        f->sim_mode = 1;
        f->version  = 0x00010000U;
        return 0;
    }
    void* map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)base);
    if (map == MAP_FAILED) {
        close(fd);
        f->sim_mode = 1;
        f->version  = 0x00010000U;
        return 0;
    }
    volatile uint32_t* regs = (volatile uint32_t*)map;
    uint32_t magic = 0;
    if (asl_safe_read32(&regs[ASL_REG_MAGIC], &magic) != 0 || magic != ASL_FPGA_MAGIC) {
        munmap((void*)regs, 4096);
        close(fd);
        f->sim_mode = 1;
        f->version  = 0x00010000U;
        return -1;
    }
    f->fd      = fd;
    f->regs    = regs;
    f->version = regs[ASL_REG_VERSION];
    f->sim_mode = 0;

    // Boot safely muted, center LibreSDR VCTCXO if uncalibrated after hot-swap,
    // and route axi_ad9361 DAC mux to FIFO/allstar_fm_0!
    allstar_rf_mute();
    asl_vctcxo_ensure_centered();
    asl_ad9361_enable_dac_fifo();
    regs[ASL_REG_CTRL] = 0;
    return 0;
}

static void allstar_fpga_close(AllstarFpga* f) {
    if (!f) return;
    if (f->regs) {
        f->regs[ASL_REG_CTRL] = 0;
        allstar_rf_mute();
        munmap((void*)f->regs, 4096);
        f->regs = NULL;
    }
    if (f->fd >= 0) {
        close(f->fd);
        f->fd = -1;
    }
}

static void asl_ad9361_ensure_1536k(void) {
    // AD9361/AD9363A requires a 2x/4x FIR enabled to operate below 2.083333 MSPS.
    if (asl_sysfs_write("in_voltage_sampling_frequency", "1536000") == 0) {
        (void)asl_sysfs_write("out_voltage_sampling_frequency", "1536000");
        return;
    }
    char fir[2048];
    int pos = snprintf(fir, sizeof(fir), "RX 3 GAIN 0 DEC 2\nTX 3 GAIN 0 INT 2\n");
    const int N = 64;
    const double fc = 0.22;
    double raw[64];
    double sum = 0.0, max_abs = 0.0;
    for (int n = 0; n < N; ++n) {
        double m = (double)n - (double)(N - 1) * 0.5;
        double h = (fabs(m) < 1e-12) ? (2.0 * fc) : (sin(2.0 * M_PI * fc * m) / (M_PI * m));
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * (double)n / (double)(N - 1));
        raw[n] = h * w;
        sum += raw[n];
        if (fabs(raw[n]) > max_abs) max_abs = fabs(raw[n]);
    }
    double tx_scale = 65536.0;
    if (sum > 0.0 && (max_abs / sum) * tx_scale > 32760.0) {
        tx_scale = 32760.0 * sum / max_abs;
    }
    for (int n = 0; n < N && pos + 20 < (int)sizeof(fir); ++n) {
        int rx_t = (int)llround((raw[n] / sum) * 32768.0);
        int tx_t = (int)llround((raw[n] / sum) * tx_scale);
        pos += snprintf(fir + pos, sizeof(fir) - (size_t)pos, "%d,%d\n", rx_t, tx_t);
    }
    (void)asl_sysfs_write("filter_fir_config", fir);
    (void)asl_sysfs_write("in_out_voltage_filter_fir_en", "1");
    (void)asl_sysfs_write("in_voltage_sampling_frequency", "1536000");
    (void)asl_sysfs_write("out_voltage_sampling_frequency", "1536000");
}

static int asl_sysfs_read_ll(const char* attr, long long* out) {
    char path[192], buf[64];
    snprintf(path, sizeof(path), "/sys/bus/iio/devices/iio:device0/%s", attr);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    char* end = NULL;
    long long v = strtoll(buf, &end, 10);
    if (end == buf) return -1;
    *out = v;
    return 0;
}

static void allstar_fpga_apply_config(AllstarFpga* f, const AllstarConfig* c) {
    if (!f || !c) return;

    // 1. Configure AD9363A clocks, LO frequencies, bandwidth, and RX gain (when on hardware)
    //    FPGA v1.1+ (version >= 0x00010100) runs +/-192 kHz (Fs/8) Low-IF on both RX and TX:
    //    RX_LO = f_rx - 192 kHz places AD9363A RX DC offset / BBDC notch / 1/f noise into an
    //    exact 3rd-order CIC infinite null (-67 dB buzz elimination!), and TX_LO = f_tx - 192 kHz
    //    places AD9363A TX LO leakage 192 kHz outside the HT's FM passband!
    int use_low_if = (!f->sim_mode && f->version >= 0x00010100U && c->low_if_en) ? 1 : 0;
    if (!f->sim_mode) {
        char buf[64];
        asl_ad9361_ensure_1536k();
        const char* rf_bw = use_low_if ? "600000" : "200000";
        (void)asl_sysfs_write("in_voltage_rf_bandwidth", rf_bw);
        (void)asl_sysfs_write("out_voltage_rf_bandwidth", rf_bw);
        if (!f->ptt_state) {
            (void)asl_sysfs_write("out_altvoltage0_RX_LO_powerdown", "0");
            f->rx_lo_pd_active = 0;
        }

        double trim = 1.0 + (c->ppm_trim * 1e-6);
        long long if_off_hz = use_low_if ? 192000LL : 0LL;
        long long rx_hz = llround(c->rx_freq_mhz * 1e6 * trim) - if_off_hz;
        long long tx_hz = llround(c->tx_freq_mhz * 1e6 * trim) - if_off_hz;
        snprintf(buf, sizeof(buf), "%lld", rx_hz);
        (void)asl_sysfs_write("out_altvoltage0_RX_LO_frequency", buf);
        snprintf(buf, sizeof(buf), "%lld", tx_hz);
        (void)asl_sysfs_write("out_altvoltage1_TX_LO_frequency", buf);

        const char* gm = (strcmp(c->rx_gain_mode, "manual") == 0) ? "manual" : "slow_attack";
        const char* gm_attr = (c->rx_port == 2) ? "in_voltage1_gain_control_mode" : "in_voltage0_gain_control_mode";
        (void)asl_sysfs_write(gm_attr, gm);
        if (strcmp(gm, "manual") == 0) {
            int g = c->rx_gain_db;
            if (g < 0) g = 0;
            if (g > 71) g = 71;
            snprintf(buf, sizeof(buf), "%d", g);
            (void)asl_sysfs_write(c->rx_port == 2 ? "in_voltage1_hardwaregain" : "in_voltage0_hardwaregain", buf);
        }
    }

    // 2. Program AllStar FPGA DSP registers
    uint32_t cor_mode = 0;
    if (strcmp(c->sql_mode, "ctcss") == 0 && c->rx_ctcss_hz > 50.0) cor_mode = 1;
    else if (strcmp(c->sql_mode, "dcs") == 0 && c->rx_dcs_code > 0) cor_mode = 2;
    else if (strcmp(c->sql_mode, "open") == 0) cor_mode = 3;

    uint32_t ctrl = (1U << 0); // enable
    if (f->ptt_state && !c->tx_inhibit) ctrl |= (1U << 1);
    if (c->bw_narrow)    ctrl |= (1U << 2);
    // Keep FPGA deemph (bit 3), 1-pole 318 Hz HPF (bit 4), & preemph (bit 5) flat:
    // precision 8 kSPS biquad DSP in allstar_audio_dsp.h handles exact matched 750 us
    // pre/de-emphasis, 4th-order 240 Hz Butterworth HPF (-52 dB @ 67 Hz while keeping
    // 280-500 Hz voice warmth flat!), and 3.0 kHz voice LPF without stacked HPF roll-off.
    if (c->rx_ctcss_hz > 50.0) ctrl |= (1U << 6);
    if (c->rx_dcs_code > 0)    ctrl |= (1U << 7);
    if (c->dcs_invert)   ctrl |= (1U << 8);
    if (c->tx_ctcss_hz > 50.0) ctrl |= (1U << 9);
    if (c->tx_dcs_code > 0)    ctrl |= (1U << 10);
    if (c->dcs_invert)   ctrl |= (1U << 11);
    if (c->rev_burst_en) ctrl |= (1U << 12);
    if (c->dtmf_en)      ctrl |= (1U << 13);
    if (c->dtmf_mute_audio) ctrl |= (1U << 14);
    if (c->rx_port == 2) ctrl |= (1U << 15);
    if (c->tx_port == 2) ctrl |= (1U << 16);
    ctrl |= (cor_mode << 18);
    if (use_low_if)      ctrl |= (1U << 20); // +/-192 kHz (Fs/8) Low-IF RX/TX mode!
    f->ctrl_shadow = ctrl;

    if (!f->regs) return;

    uint32_t rx_g_q8 = (uint32_t)llround(fmax(0.1, fmin(4.0, c->rx_audio_gain)) * 256.0);
    uint32_t dev_gain = c->bw_narrow ? 13653U : 27307U; // +/-2.5 kHz vs +/-5.0 kHz
    uint32_t pl_amp   = c->bw_narrow ? 1600U  : 2400U;  // ~0.35 / ~0.7 kHz PL deviation

    f->regs[ASL_REG_SQL_TH]       = (((uint32_t)c->rssi_close_th & 0xFFFFU) << 16) | ((uint32_t)c->rssi_open_th & 0xFFFFU);
    f->regs[ASL_REG_NOISE_TH]     = (((uint32_t)c->noise_close_th & 0xFFFFU) << 16) | ((uint32_t)c->noise_open_th & 0xFFFFU);
    f->regs[ASL_REG_RX_GAIN_DEV]  = (dev_gain << 16) | (rx_g_q8 & 0xFFFFU);
    f->regs[ASL_REG_TX_IQ_SCALE]  = (pl_amp << 16) | 24576U; // -2.5 dBFS TX IQ (+3.5 dB better carrier-to-LO-leak ratio!)
    f->regs[ASL_REG_CTCSS_COEFF]  = asl_ctcss_coeff_q15(c->rx_ctcss_hz > 50.0 ? c->rx_ctcss_hz : 100.0);
    f->regs[ASL_REG_CTCSS_TH]     = 5000U;
    f->regs[ASL_REG_TX_CTCSS_INC] = asl_dds_inc_48k(c->tx_ctcss_hz > 50.0 ? c->tx_ctcss_hz : 100.0);
    uint32_t dcs_cw = (c->tx_dcs_code > 0) ? asl_dcs_golay23(c->tx_dcs_code) :
                      (c->rx_dcs_code > 0) ? asl_dcs_golay23(c->rx_dcs_code) : 0U;
    f->regs[ASL_REG_DCS_CFG]      = (44U << 24) | dcs_cw;
    f->regs[ASL_REG_DTMF_TH]      = 15000U;
    f->regs[ASL_REG_BEEP_INC]     = asl_dds_inc_48k((double)(c->courtesy_hz > 200 ? c->courtesy_hz : 880));
    f->regs[ASL_REG_CW_INC]       = asl_dds_inc_48k((double)(c->cw_hz > 200 ? c->cw_hz : 800));
    f->regs[ASL_REG_CTRL]         = ctrl;
}

// Self-healing AD9361 watchdog: if Maia SDR or an external IIO client retunes AD9361
// sample rate or LO away from AllStar's 1.536 MSPS Low-IF config, restore automatically!
static int allstar_fpga_check_and_heal(AllstarFpga* f, const AllstarConfig* c) {
    if (!f || !c || f->sim_mode || f->ptt_state) return 0;
    long long cur_fs = 0, cur_rx = 0, cur_tx = 0;
    if (asl_sysfs_read_ll("in_voltage_sampling_frequency", &cur_fs) != 0) return 0;
    int use_low_if = (f->version >= 0x00010100U && c->low_if_en) ? 1 : 0;
    double trim = 1.0 + (c->ppm_trim * 1e-6);
    long long if_off_hz = use_low_if ? 192000LL : 0LL;
    long long exp_rx = llround(c->rx_freq_mhz * 1e6 * trim) - if_off_hz;
    long long exp_tx = llround(c->tx_freq_mhz * 1e6 * trim) - if_off_hz;
    int ok_rx = (asl_sysfs_read_ll("out_altvoltage0_RX_LO_frequency", &cur_rx) == 0);
    int ok_tx = (asl_sysfs_read_ll("out_altvoltage1_TX_LO_frequency", &cur_tx) == 0);
    int bad_fs = (llabs(cur_fs - 1536000LL) > 1000LL);
    int bad_rx = (ok_rx && llabs(cur_rx - exp_rx) > 2000LL);
    int bad_tx = (ok_tx && llabs(cur_tx - exp_tx) > 2000LL);
    if (!bad_fs && !bad_rx && !bad_tx) return 0;
    fprintf(stderr, "allstar: AD9361 retuned externally (fs=%lld rx=%lld tx=%lld) -> restoring AllStar RF config\n",
            cur_fs, cur_rx, cur_tx);
    asl_vctcxo_ensure_centered();
    asl_ad9361_enable_dac_fifo();
    allstar_fpga_apply_config(f, c);
    return 1;
}

static void allstar_fpga_set_ptt(AllstarFpga* f, const AllstarConfig* c, int ptt_on) {
    if (!f || !c) return;
    if (c->tx_inhibit || (!c->bench_allow_oob && !allstar_freq_is_amateur_tx(c->tx_freq_mhz))) {
        ptt_on = 0;
    }
    if (f->ptt_state == ptt_on) return;
    f->ptt_state = ptt_on;

    if (ptt_on) {
        if (!f->sim_mode) {
            char att[24];
            double db = c->tx_atten_db;
            if (db < -89.75) db = -89.75;
            if (db > 0.0)    db = 0.0;
            snprintf(att, sizeof(att), "%.2f", db);
            // Mute unused TX port & set attenuation BEFORE waking TX LO so there is zero
            // transient RF blip on TX1/TX2, then wait 12 ms for PLL lock settling!
            if (c->tx_port == 2) {
                (void)asl_sysfs_write("out_voltage0_hardwaregain", "-89.75");
                (void)asl_sysfs_write("out_voltage1_hardwaregain", att);
            } else {
                (void)asl_sysfs_write("out_voltage1_hardwaregain", "-89.75");
                (void)asl_sysfs_write("out_voltage0_hardwaregain", att);
            }
            // On simplex / narrow-split channels (<500 kHz), power down RX_LO before waking TX_LO
            // so the two AD9363A 7 GHz VCOs cannot injection-pull each other on the same die!
            if (c->simplex_rx_lo_pd && fabs(c->rx_freq_mhz - c->tx_freq_mhz) < 0.5) {
                (void)asl_sysfs_write("out_altvoltage0_RX_LO_powerdown", "1");
                f->rx_lo_pd_active = 1;
            }
            (void)asl_sysfs_write("out_altvoltage1_TX_LO_powerdown", "0");
            usleep(12000); // 12 ms PLL lock settling before carrier/audio starts
        }
        f->ctrl_shadow |= (1U << 1);
        if (f->regs) f->regs[ASL_REG_CTRL] = f->ctrl_shadow;
    } else {
        f->ctrl_shadow &= ~(1U << 1);
        if (f->regs) f->regs[ASL_REG_CTRL] = f->ctrl_shadow;
        if (!f->sim_mode) {
            // Allow 160 ms reverse-burst tail to transmit cleanly if enabled before powering down TX LO
            if (c->rev_burst_en && (c->tx_ctcss_hz > 50.0 || c->tx_dcs_code > 0)) {
                usleep(165000);
            }
            allstar_rf_mute();
            if (f->rx_lo_pd_active) {
                (void)asl_sysfs_write("out_altvoltage0_RX_LO_powerdown", "0");
                f->rx_lo_pd_active = 0;
                usleep(8000); // 8 ms RX PLL relock settling
            }
        }
    }
}

static void allstar_fpga_trigger_beep(AllstarFpga* f, const AllstarConfig* c) {
    if (!f || !c || !c->courtesy_en) return;
    if (!f->regs) return;
    uint32_t ms = (uint32_t)(c->courtesy_ms >= 20 && c->courtesy_ms <= 1000 ? c->courtesy_ms : 90);
    f->regs[ASL_REG_BEEP_INC]  = asl_dds_inc_48k((double)(c->courtesy_hz > 200 ? c->courtesy_hz : 880));
    f->regs[ASL_REG_BEEP_CTRL] = (1U << 31) | (4200U << 16) | (ms & 0xFFFFU);
}

static void allstar_fpga_trigger_cw(AllstarFpga* f, const AllstarConfig* c, const char* text) {
    if (!f || !c || !text || !text[0]) return;
    size_t len = strlen(text);
    if (len > 32) len = 32;
    if (!f->regs) { f->sim_cw_busy = 1; return; }
    for (size_t i = 0; i < len; ++i) {
        f->regs[ASL_REG_CW_CHAR] = ((uint32_t)i << 8) | (uint8_t)text[i];
        usleep(10); // >15 iq_clk cycles at 1.536 MHz so toggle CDC latches every char
    }
    int wpm = (c->cw_wpm >= 10 && c->cw_wpm <= 35) ? c->cw_wpm : 20;
    uint32_t dot_ms = (uint32_t)(1200 / wpm);
    f->regs[ASL_REG_CW_INC]  = asl_dds_inc_48k((double)(c->cw_hz > 200 ? c->cw_hz : 800));
    f->regs[ASL_REG_CW_CTRL] = (1U << 31) | ((uint32_t)len << 24) | (36U << 16) | (dot_ms & 0xFFFFU);
}

static void allstar_fpga_read_status(AllstarFpga* f, AllstarFpgaStatus* st) {
    memset(st, 0, sizeof(*st));
    if (!f) return;
    if (!f->regs) {
        st->enabled      = 1;
        st->ptt_active   = f->ptt_state;
        st->sql_open     = f->sim_cor;
        st->ctcss_lock   = f->sim_ctcss_lock;
        st->cor_active   = f->sim_cor;
        st->cw_busy      = f->sim_cw_busy;
        st->rssi_raw     = f->sim_rssi;
        st->rssi_dbm     = (f->sim_rssi > 0) ? (20.0 * log10((double)f->sim_rssi / 32768.0) - 20.0) : -120.0;
        st->noise_raw    = f->sim_noise;
        st->peak_dev_khz = ((double)f->sim_peak_dev * 5.0) / 6827.0;
        return;
    }
    uint32_t s   = f->regs[ASL_REG_STATUS];
    uint32_t tel = f->regs[ASL_REG_TELEMETRY];
    uint32_t pd  = f->regs[ASL_REG_PEAK_DEV];
    st->enabled       = (s >> 0) & 1;
    st->ptt_active    = (s >> 1) & 1;
    st->sql_open      = (s >> 2) & 1;
    st->ctcss_lock    = (s >> 3) & 1;
    st->dcs_lock      = (s >> 4) & 1;
    st->cor_active    = (s >> 5) & 1;
    st->dtmf_active   = (s >> 6) & 1;
    st->cw_busy       = (s >> 7) & 1;
    st->beep_busy     = (s >> 8) & 1;
    st->rx_fifo_lvl   = (int)((s >> 9) & 0x1FFU);
    st->tx_fifo_lvl   = (int)((s >> 18) & 0x1FFU);
    st->dtmf_fifo_lvl = (int)((s >> 27) & 0x1FU);
    st->rssi_raw      = (uint16_t)(tel & 0xFFFFU);
    st->noise_raw     = (uint16_t)((tel >> 16) & 0xFFFFU);
    st->rssi_dbm      = (st->rssi_raw > 0) ? (20.0 * log10((double)st->rssi_raw / 32768.0) - 20.0) : -120.0;
    st->peak_dev_khz  = ((double)(pd & 0xFFFFU) * 5.0) / 6827.0;
    st->tx_underruns  = (uint16_t)((pd >> 16) & 0xFFFFU);
    st->ctcss_power   = f->regs[ASL_REG_CTCSS_PWR];
}

static int allstar_fpga_pop_dtmf(AllstarFpga* f, char* out_ch) {
    static const char* DMAP = "0123456789ABCD*#";
    if (!f || !f->regs) return 0;
    uint32_t v = f->regs[ASL_REG_DTMF_POP];
    if (!(v & (1U << 8))) return 0;
    *out_ch = DMAP[v & 0xFU];
    return 1;
}

static int allstar_fpga_pop_rx_audio(AllstarFpga* f, int16_t* dst, int max_n) {
    if (!f || !f->regs || max_n <= 0) return 0;
    int cnt = 0;
    while (cnt < max_n) {
        uint32_t v = f->regs[ASL_REG_RX_AUDIO];
        if (!(v & (1U << 16))) break;
        dst[cnt++] = (int16_t)(v & 0xFFFFU);
    }
    return cnt;
}

static void allstar_fpga_push_tx_audio(AllstarFpga* f, const int16_t* src, int n, double tx_gain) {
    if (!f || !f->regs || !src || n <= 0) return;
    for (int i = 0; i < n; ++i) {
        double v = (double)src[i] * tx_gain;
        if (v > 32767.0) v = 32767.0;
        if (v < -32768.0) v = -32768.0;
        f->regs[ASL_REG_TX_AUDIO] = (uint32_t)(uint16_t)(int16_t)llround(v);
    }
}

#endif // ALLSTAR_FPGA_H
