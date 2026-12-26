// ============================================================================
// LibreSDR Real-Time DVB-T PS-Side Streaming FEC, UDP & Web Monitor Daemon
// ============================================================================
// Consumes packed 8-bit signed soft bits [X0, Y0, X1, Y1, ...] from the FPGA
// PL pipeline (via stdin pipe from `iio_readdev` or a file) and performs:
//   1. K=7 rate-1/2 Viterbi (ARM Cortex-A9 NEON SIMD butterfly kernel on ARM,
//      bit-exact scalar butterfly fallback on x86_64)
//   2. Sliding 0x47 / 0xB8 superframe sync acquisition & lock supervision
//   3. Forney convolutional byte de-interleaver (I=12, M=17)
//   4. Shortened Reed-Solomon RS(204,188) error correction (t=8)
//   5. DVB-T PRBS energy descrambler (1 + X^14 + X^15, init 0x00A9)
//   6. Outputs:
//        - Raw UDP MPEG-TS (7 x 188 = 1316 B/datagram) via -u ip:port
//        - Built-in HTTP Web UI + REST RF control + live /stream.ts for
//          in-browser mpegts.js video monitoring (no VLC/OBS needed) via -w port
//        - Optional .ts file recording via -o file.ts
//   7. Optional /dev/mem AXI4-Lite control & telemetry for rtl/dvbt_rx_axi.v
//
// Cross-compile for LibreSDR:
//   arm-linux-gnueabihf-gcc -O3 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard
//       -static -Wall -Wextra -Werror sw/dvbt_rx_daemon.c -lpthread -o sw/dvbt_rx_daemon_arm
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
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include "dvbt_auth.h"
#include "dvbt_tps.h"
#include "dvbt_devname.h"
#include "iio_dma.h"
#include "dvbt_pts_probe.h"
#include "dvbt_ts_probe.h"
#include "ntsc_demod.h"
#include "ntsc_detect.h"
#include "dvbt2_rx.h"
#include "ad9361_fir.h"
#include "dvbt_tls.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int sig) { (void)sig; g_stop = 1; }

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

// ============================================================================
// FPGA AXI4-Lite Control/Telemetry (/dev/mem, rtl/dvbt_rx_axi.v)
// ============================================================================
typedef struct {
    int fd;
    volatile uint32_t* regs;
    volatile uint32_t* tx_regs; // Optional RO map of 0x43C40000 (TX core) for same-SDR loopback Auto-BW hint
    uint32_t base;
    int gi_sel;
    int decim3;
    int nb_div;       // CTRL[22:21]: 0=1x, 1=2x, 2=4x, 3=8x narrowband HB decimator ahead of decim3
    int nb_hb_ok;     // bitstream supports CTRL[22:21] (read-back probe in fpga_open)
    int chan2;        // CTRL[5]: 1 = demodulate RX2 (AD9363 channel 2)
    int chan_sel_ok;  // bitstream supports CTRL[5] (read-back probe in fpga_open)
    int sp_smooth;    // CTRL[10:9]: pilot channel-estimate smoothing, 0=off, 1/2/3 = 3/5/7 taps
    int smooth_ok;    // bitstream supports CTRL[10:9] (read-back probe in fpga_open)
    int hw_fec_ok;    // CAP_VER[2]: bitstream includes Phase 2 HW RX FEC core
    int mer_ok;       // CAP_VER[3]: bitstream has the MER telemetry registers 0x30..0x3C
    int tps_ok;       // CAP_VER[4]: bitstream decodes TPS (registers 0x40..0x48)
    int all_rates_ok; // CAP_VER[5]: HW FEC decodes code rates 1/2 .. 7/8 (CTRL[13:11], STATUS[22:20])
    int qam_ok;       // CAP_VER[6]: HW FEC decodes 16-QAM and 64-QAM (CTRL[15:14])
    int t2_ok;        // CAP_VER[7]: DVB-T2 P1 detector + 2K FFT streamer (CTRL[19:16])
    int t2_hw_fec_ok; // CAP_VER[8]: Dedicated 100% Hardware-FEC DVB-T2 RX (CTRL[20], 0x54..0x7C)
    int hybrid_v2_ok; // CAP_VER[9]: Hybrid Core v2 Combined 100% HW-FEC DVB-T + 100% HW-FEC DVB-T2 RX
    int t2_rx_en;     // CTRL[16]: 1 = DVB-T2 RX active (0xD2F2 carrier or raw 188B TS when t2_hw_fec_ok)
    int t2_gi_sel;    // CTRL[19:17]: 0=1/32, 1=1/16, 2=1/8, 3=1/4, 4=1/128, 5=19/256, 6=19/128
    int hw_fec_en;    // CTRL[6]: 1 = HW FEC 188B MPEG-TS DMA mode active
    int fec_rate_23;  // CTRL[7]: 0 = Rate 1/2, 1 = Rate 2/3
    int fec_auto;     // CTRL[8]: 1 = HW auto-search of the code rate (1/2 <-> 2/3; all five with CAP_VER[5])
    int fec_auto_default; // fec_auto as configured; TPS turns the search off while it knows the rate
    int ch_tap_ok;    // Phase 3C: bitstream has 54-bin in-band channel tilt & per-bin MER tap (0x80..0x88)
    int ntsc_hw_ok;   // Phase 3A: bitstream has FPGA Analog NTSC AM-VSB / FM-ATV HW RX DSP (CTRL[24:23], 0x8C..0xA4)
    int ntsc_hw_active; // 1 = FPGA NTSC HW RX DSP currently running
} FpgaCtrl;

// Pilot smoothing requested on the command line / API, in taps (1 = off, 3, 5, 7)
static volatile int g_pilot_taps = 5;

// Live MPEG-TS PAT/PMT video/audio codec probe (H.265/HEVC, H.264, MPEG-2, AAC, MP2)
static DvbtTsProbe g_ts_probe;

// Receiver operating mode: DVB-T (default FPGA HW-FEC), DVB-T2 (v9.1 P1+FFT+LDPC), or Analog NTSC
typedef enum {
    RX_MODE_DVBT    = 0,
    RX_MODE_NTSC_AM = 1,
    RX_MODE_NTSC_FM = 2,
    RX_MODE_DVBT2   = 3
} RxOpMode;

// Digital standard policy: 0 = Auto (DVB-T / DVB-T2 via HW P1 detector), 1 = DVB-T only, 2 = DVB-T2 only
static volatile int      g_rx_std_mode = 0;
static volatile int      g_bw_auto = 1; // Auto-detect 1x (e.g. 6 MHz) <-> 3x FIR (e.g. 2 MHz) without disrupting TX
static volatile int      g_rx_mode = RX_MODE_DVBT;
static volatile int      g_ntsc_color = 1;
static volatile int      g_ntsc_invert = 0;
static volatile double   g_ntsc_audio_mhz = 4.5;
static volatile int      g_ntsc_auto_active = 0; // 1 = entered NTSC automatically from RX: Auto
static volatile uint32_t g_rx_mode_seq = 0;

// Multi-invariant NTSC (AM-VSB & FM-ATV) RF detector wrapper (see sw/ntsc_detect.h).
static int rx_probe_ntsc_iq(const int16_t* iq, size_t n_iq, double fs_hz, int is_fm, NtscProbeMetrics* out_m) {
    return ntsc_probe_iq_strict(iq, n_iq, fs_hz, is_fm, out_m);
}

static const char* rx_mode_str(int m) {
    if (m == RX_MODE_NTSC_AM) return "ntsc_am";
    if (m == RX_MODE_NTSC_FM) return "ntsc_fm";
    if (m == RX_MODE_DVBT2)   return "dvbt2";
    return "dvbt";
}

static const char* rx_std_str(int s) {
    if (s == 1) return "dvbt";
    if (s == 2) return "dvbt2";
    return "auto";
}

typedef struct {
    pthread_mutex_t mtx;
    int      active;
    int      l1_locked;
    uint8_t  mod;
    uint8_t  cod;
    uint8_t  gi_code;
    uint8_t  pp;
    uint16_t l_data;
    uint16_t n_fec;
    float    mer_db;
    float    ldpc_avg_iter;
    uint64_t frames_ok;
    uint64_t fec_ok;
    uint64_t fec_fail;
    uint64_t bch_fixes;
    uint64_t ts_pkts;
    uint64_t ts_crc_err;
    uint64_t l1_pre_ok;
    uint64_t l1_pre_fail;
    uint64_t plp_drops;
    int      p1_det;
    uint32_t p1_cnt;
    double   p1_cfo_hz;
} T2LiveStat;

static T2LiveStat g_t2_stat = { .mtx = PTHREAD_MUTEX_INITIALIZER };

static const char* t2_mod_str(uint8_t m) {
    static const char* const kM[4] = {"QPSK", "16-QAM", "64-QAM", "256-QAM"};
    return (m < 4) ? kM[m] : "QPSK";
}
static const char* t2_cod_str(uint8_t c) {
    static const char* const kC[6] = {"1/2", "3/5", "2/3", "3/4", "4/5", "5/6"};
    return (c < 6) ? kC[c] : "1/2";
}
static const char* t2_gi_str(uint8_t g) {
    static const char* const kG[7] = {"1/32", "1/16", "1/8", "1/4", "1/128", "19/256", "19/128"};
    return (g < 7) ? kG[g] : "1/32";
}

#define NTSC_PCM_RING_SZ 32768
#define NTSC_MAX_VIEWERS 16

typedef struct {
    pthread_mutex_t mtx;
    pthread_cond_t  jpeg_cv;
    pthread_cond_t  aud_cv;
    uint8_t         jpeg[NTSC_JPEG_MAX_SZ];
    size_t          jpeg_len;
    uint64_t        jpeg_seq;
    int16_t         pcm_ring[NTSC_PCM_RING_SZ];
    uint64_t        pcm_wr;
    int             hsync_lock;
    int             vsync_lock;
    int             color_lock;
    double          fps;
    double          snr_db;
    uint64_t        frames;
    int             mjpg_viewers;
    int             wav_viewers;
} NtscWebHub;

static NtscWebHub g_ntsc_hub = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .jpeg_cv = PTHREAD_COND_INITIALIZER,
    .aud_cv = PTHREAD_COND_INITIALIZER,
};

static void ntsc_hub_on_frame(const uint8_t* jpg, size_t len, void* user) {
    (void)user;
    if (!jpg || len == 0 || len > sizeof(g_ntsc_hub.jpeg)) return;
    pthread_mutex_lock(&g_ntsc_hub.mtx);
    memcpy(g_ntsc_hub.jpeg, jpg, len);
    g_ntsc_hub.jpeg_len = len;
    g_ntsc_hub.jpeg_seq++;
    pthread_cond_broadcast(&g_ntsc_hub.jpeg_cv);
    pthread_mutex_unlock(&g_ntsc_hub.mtx);
}

static void ntsc_hub_on_audio(const int16_t* pcm, size_t n, void* user) {
    (void)user;
    if (!pcm || n == 0) return;
    pthread_mutex_lock(&g_ntsc_hub.mtx);
    for (size_t i = 0; i < n; ++i) {
        g_ntsc_hub.pcm_ring[g_ntsc_hub.pcm_wr & (NTSC_PCM_RING_SZ - 1)] = pcm[i];
        g_ntsc_hub.pcm_wr++;
    }
    pthread_cond_broadcast(&g_ntsc_hub.aud_cv);
    pthread_mutex_unlock(&g_ntsc_hub.mtx);
}

static void ntsc_hub_wake_all(void) {
    pthread_mutex_lock(&g_ntsc_hub.mtx);
    pthread_cond_broadcast(&g_ntsc_hub.jpeg_cv);
    pthread_cond_broadcast(&g_ntsc_hub.aud_cv);
    pthread_mutex_unlock(&g_ntsc_hub.mtx);
}

// Pre-Viterbi BER totals (defined with pv_ber_chunk), reported in /api/status
static pthread_mutex_t g_pv_mtx;
static uint64_t g_pv_err, g_pv_bits;
static uint64_t g_pv_gen;                     // incremented on lock loss / retune to rebaseline BER window
// CPU telemetry (percent of one core, updated every 0.5 s by stage 2; protected by g_pv_mtx)
static int    g_pv_every = 8;                 // pre-Viterbi BER on 1 chunk in N (-E, 1 = every chunk)
static double g_cpu_main_s;                   // producer thread CPU time (DMA read, depuncture, soft gain)
static double g_cpu_pct_total = -1.0, g_cpu_pct_main, g_cpu_pct_acs, g_cpu_pct_ber, g_cpu_pct_stage2;
static double thread_cpu_s(void) {
    struct timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}
static double proc_cpu_s(void) {
    struct timespec t; clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

// Viterbi soft-decision width (defined with the Viterbi), reported in /api/status
static volatile int g_vit_bits;

// Adaptive soft-bit gain state (defined with soft_gain_apply), protected by g_soft_mtx
static pthread_mutex_t g_soft_mtx = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_soft_target;
static volatile int g_soft_gain_q3;
static double g_soft_mean_ema;

static int pilot_taps_to_sel(int taps) {
    return taps >= 7 ? 3 : taps >= 5 ? 2 : taps >= 3 ? 1 : 0;
}

static int pilot_sel_to_taps(int sel) {
    return sel ? (2 * sel + 1) : 1;
}

// RF input port for the DVB-T demodulator: 1 = RX1, 2 = RX2 (needs chan_sel_ok)
static volatile int g_rf_port = 1;
static int          g_rf_port_cli = 0;
static volatile int g_rx_port_switched = 0;
// Repeater feed to the TX daemon on this board (POST /api/repeat; see ts_emit_packet)
#define REPEAT_UDP_PORT 5000
static volatile int g_repeat_out = 0;
static int g_repeat_sock = -1;
static struct sockaddr_in g_repeat_dst;
static volatile uint64_t g_repeat_pkts = 0;

static int repeat_open(void) {
    if (g_repeat_sock >= 0) return 0;
    int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (s < 0) return -1;
    memset(&g_repeat_dst, 0, sizeof(g_repeat_dst));
    g_repeat_dst.sin_family = AF_INET;
    g_repeat_dst.sin_port = htons(REPEAT_UDP_PORT);
    g_repeat_dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    g_repeat_sock = s;
    return 0;
}
static volatile int g_fec_rate_23 = 0;
// Code rate 3/4, 5/6 or 7/8 (2..4) set from TPS on a CAP_VER[5] bitstream; -1 = none (g_fec_rate_23 applies)
static volatile int g_fec_code_tps = -1;
// Code rate the HW FEC is decoding with while TS-locked (STATUS[22:20], CAP_VER[5]); -1 = unknown
static volatile int g_fec_code_act = -1;
// 1 = the HW FEC in use decodes every code rate (CAP_VER[5] and HW FEC mode)
static volatile int g_fec_all_rates = 0;
// 1 = the HW FEC in use decodes 16-QAM and 64-QAM (CAP_VER[6] and HW FEC mode)
static volatile int g_fec_qam = 0;
// Constellation the receiver demaps (CTRL[15:14]): 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM; set from
// TPS (or the saved lock), back to QPSK on a new channel
static volatile int g_constel = 0;

// Code rate for /api/status and the logs
static const char* fec_rate_text(void) {
    if (g_fec_code_act >= 0) return dvbt_tps_rate_str(g_fec_code_act);
    if (g_fec_code_tps >= 2) return dvbt_tps_rate_str(g_fec_code_tps);
    return g_fec_rate_23 ? "2/3" : "1/2";
}

#define REG_CTRL        (0x00 / 4)
#define REG_MAGIC       (0x04 / 4)
#define REG_STATUS      (0x08 / 4)
#define REG_CFO_INC     (0x0C / 4)
#define REG_CORR_PEAK   (0x10 / 4)
#define REG_SYM_COUNT   (0x14 / 4)
#define REG_DMA_WORDS   (0x18 / 4)
#define REG_FFT_CFG     (0x1C / 4)
#define REG_CAP_VER     (0x20 / 4)
#define REG_TS_OK_PKTS  (0x24 / 4)
#define REG_TS_BAD_PKTS (0x28 / 4)
#define REG_TS_RS_FIXES (0x2C / 4)
#define REG_MER_ZZ      (0x30 / 4)
#define REG_MER_ZH      (0x34 / 4)
#define REG_MER_HH      (0x38 / 4)
#define REG_MER_COUNT   (0x3C / 4)
#define REG_TPS_LO      (0x40 / 4)
#define REG_TPS_MID     (0x44 / 4)
#define REG_TPS_STAT    (0x48 / 4)
#define REG_T2_P1_STAT    (0x4C / 4)
#define REG_T2_P1_CFO     (0x50 / 4)
#define REG_T2_RX_CFG     (0x54 / 4)
#define REG_T2_RX_L1_ADDR (0x58 / 4)
#define REG_T2_RX_L1_DATA (0x5C / 4)
#define REG_T2_RX_MER_ERR (0x60 / 4)
#define REG_T2_RX_STATUS  (0x64 / 4)
#define REG_T2_RX_LDPC_OK (0x68 / 4)
#define REG_T2_RX_LDPC_FL (0x6C / 4)
#define REG_T2_RX_BCH_OK  (0x70 / 4)
#define REG_T2_RX_BCH_FL  (0x74 / 4)
#define REG_T2_RX_BCH_FIX (0x78 / 4)
#define REG_T2_RX_TS_PKTS (0x7C / 4)
#define REG_CH_TAP_ADDR   (0x80 / 4)
#define REG_CH_TAP_DATA   (0x84 / 4)
#define REG_CH_TAP_META   (0x88 / 4)
#define REG_NTSC_CFG      (0x8C / 4)
#define REG_NTSC_VC_W0    (0x90 / 4)
#define REG_NTSC_AUD_W0   (0x94 / 4)
#define REG_NTSC_TRAP1    (0x98 / 4)
#define REG_NTSC_TRAP2    (0x9C / 4)
#define REG_NTSC_AUD_STAT (0xA0 / 4)
#define REG_NTSC_AUD_DATA (0xA4 / 4)
#define DVBT_MAGIC        0x44564254U
#define CAP_HW_FEC_BIT    (1U << 2)
#define CAP_MER_BIT       (1U << 3)
#define CAP_TPS_BIT       (1U << 4)
#define CAP_ALL_RATES_BIT (1U << 5)
#define CAP_QAM_BIT       (1U << 6)
#define CAP_T2_BIT        (1U << 7)
#define CAP_T2_HWFEC_BIT  (1U << 8)

static volatile int g_rx_nb_hb_ok = 0;
static volatile int g_cached_nb_div = 0;

static void fpga_apply_ctrl_nb(FpgaCtrl* f, int gi_sel, int decim3, int nb_div) {
    f->gi_sel = gi_sel & 3;
    f->decim3 = decim3 ? 1 : 0;
    f->nb_div = (f->nb_hb_ok && f->decim3) ? (nb_div & 3) : 0;
    f->ntsc_hw_active = 0;
    __atomic_store_n(&g_cached_nb_div, f->nb_div, __ATOMIC_RELEASE);
    f->fec_rate_23 = g_fec_rate_23 ? 1 : 0;
    if (!f->regs) return;
    uint32_t nb_bits = ((uint32_t)(f->nb_div & 3) << 21);
    uint32_t ctrl = 0U;
    if (f->t2_rx_en && f->t2_ok) {
        // DVB-T2 mode: P1-locked 2K FFT streamer (CTRL[16]=1) + Dedicated HW-FEC T2 (CTRL[20]=1)
        uint32_t t2_hw_bit = f->t2_hw_fec_ok ? (1U << 20) : 0U;
        ctrl = nb_bits | t2_hw_bit |
               ((uint32_t)(f->t2_gi_sel & 7) << 17) |
               (1U << 16) |
               ((uint32_t)(f->chan2 && f->chan_sel_ok) << 5) |
               ((uint32_t)f->decim3 << 4) | 1U;
    } else {
        int code = (f->all_rates_ok && f->hw_fec_en && g_fec_code_tps >= 2) ? g_fec_code_tps : 0;
        // CTRL[15:14] constellation: takes effect at the next OFDM symbol; the HW FEC restarts its
        // search by itself when it changes
        uint32_t constel = (f->qam_ok && f->hw_fec_en && g_constel >= 1 && g_constel <= 2) ? (uint32_t)g_constel : 0U;
        ctrl = nb_bits | (constel << 14) | ((uint32_t)code << 11) |
               ((uint32_t)(f->smooth_ok ? (f->sp_smooth & 3) : 0) << 9) |
               ((uint32_t)(f->fec_auto && f->hw_fec_en) << 8) |
               ((uint32_t)(f->fec_rate_23 && f->hw_fec_en && code == 0) << 7) |
               ((uint32_t)(f->hw_fec_en && f->hw_fec_ok) << 6) |
               ((uint32_t)(f->chan2 && f->chan_sel_ok) << 5) |
               ((uint32_t)f->decim3 << 4) | ((uint32_t)f->gi_sel << 1) | 1U;
    }
    // IMPORTANT: Never pulse soft_reset (bit 3) while running! Xilinx xfft_dvbt_2k
    // is wired to iq_rst_n (not soft_reset), so an async mid-symbol soft_reset would
    // truncate a 2048-sample FFT frame and permanently misalign xfft.
    //
    // Changing the guard interval, 3x decimator, narrowband HB divider, or DVB-T <-> DVB-T2
    // mode on a running core requires disabling enable for 2 ms first so core and xfft restart cleanly.
    uint32_t cur = f->regs[REG_CTRL];
    if ((cur & 1U) && ((cur ^ ctrl) & 0x006F0016U)) { // [22:21] nb_div, [19:16] t2_gi/t2_en, [4] decim3, [2:1] gi_sel
        f->regs[REG_CTRL] = ctrl & ~1U;
        struct timespec ts_off = {0, 2000000L};
        nanosleep(&ts_off, NULL);
    }
    f->regs[REG_CTRL] = ctrl;
}

static void fpga_apply_ctrl(FpgaCtrl* f, int gi_sel, int decim3) {
    fpga_apply_ctrl_nb(f, gi_sel, decim3, f ? f->nb_div : 0);
}

// Fresh start of the HW FEC alone (CTRL[6] low for 2 ms holds depuncturer, Viterbi, sync
// and RS in reset). Used when the equalizer regains lock: after a long time on noise the
// FEC can sit on a false byte sync, which also stops its own rate search from timing out.
static void fpga_restart_fec(FpgaCtrl* f) {
    if (!f || !f->regs || !f->hw_fec_en) return;
    uint32_t cur = f->regs[REG_CTRL];
    if (!(cur & 1U) || !(cur & (1U << 6))) return;
    f->regs[REG_CTRL] = cur & ~(1U << 6);
    struct timespec ts_off = {0, 2000000L};
    nanosleep(&ts_off, NULL);
    f->regs[REG_CTRL] = cur;
}

static volatile uint32_t g_rx_restart_seq = 0;

// Clean restart of the RX core and its xfft (enable 0 for 2 ms, settings kept).
static void fpga_restart_core(FpgaCtrl* f) {
    if (!f || !f->regs) return;
    uint32_t cur = f->regs[REG_CTRL];
    if (!(cur & 1U)) return;
    __atomic_add_fetch(&g_rx_restart_seq, 1U, __ATOMIC_RELAXED);
    f->regs[REG_CTRL] = cur & ~1U;
    struct timespec ts_off = {0, 2000000L};
    nanosleep(&ts_off, NULL);
    f->regs[REG_CTRL] = cur;
    __atomic_add_fetch(&g_rx_restart_seq, 1U, __ATOMIC_RELAXED);
}

// MER in dB from the equalizer's sums (pilot_eq MER block, CAP_VER[3]): a new set every
// 64 OFDM symbols, MER = ZH^2 / (2 ZZ HH - ZH^2). Works in HW-FEC mode, where the BER
// and SNR estimate stay empty.
static double fpga_read_mer(const FpgaCtrl* f) {
    if (!f || !f->regs || !f->mer_ok) return -1.0;
    for (int tries = 0; tries < 3; ++tries) {
        uint32_t c0 = f->regs[REG_MER_COUNT] & 0xFFFFU;
        double zz = (double)f->regs[REG_MER_ZZ];
        double zh = (double)f->regs[REG_MER_ZH];
        double hh = (double)f->regs[REG_MER_HH];
        uint32_t c1 = f->regs[REG_MER_COUNT] & 0xFFFFU;
        if (c0 != c1) continue;
        if (c1 == 0 || zh <= 0.0 || hh <= 0.0) return -1.0;
        double den = 2.0 * zz * hh - zh * zh;
        if (den <= 0.0) return 50.0;
        double m = 10.0 * log10(zh * zh / den);
        return (m > 50.0) ? 50.0 : m;
    }
    return -1.0;
}

static void fpga_apply_gi(FpgaCtrl* f, int gi_sel) {
    fpga_apply_ctrl(f, gi_sel, f->decim3);
}

// ============================================================================
// TPS: the transmitter's own parameters (CAP_VER[4], RX 0x40..0x48, dvbt_tps.h)
// ============================================================================
typedef struct {
    pthread_mutex_t mtx;
    DvbtTps  last;      // last valid frame (last.valid = 0 when none or expired)
    int      stable;    // consecutive valid frames with the same parameters
    uint32_t count;     // TPS_COUNT at the last read
    int      weak;      // weak symbols in the last frame read
    double   t_valid;   // now_sec() of the last valid frame
    double   t_unlock;  // now_sec() since the equalizer is unlocked (0 = locked)
    int      applied;   // 1 = the code rate in use was set from TPS
    int      cell_hi;   // cell_id b15..b8 (TPS frames 1 and 3), -1 = not seen
    int      cell_lo;   // cell_id b7..b0 (TPS frames 2 and 4), -1 = not seen
} TpsState;
static TpsState g_tps = {.mtx = PTHREAD_MUTEX_INITIALIZER, .cell_hi = -1, .cell_lo = -1};

#define TPS_STABLE_FRAMES 2      // frames that must agree before acting on them
#define TPS_EXPIRE_S      2.0    // a reading older than this is no longer reported (scaled at < 1 MHz BW)
#define GI_SEARCH_S       1.5    // without equalizer lock this long, try the next guard interval
static long g_cached_fs_hz;      // forward ref for sub-1 MHz TPS/GI timing scale
static int sysfs_read_str(const char* attr, char* out, size_t out_sz);
static inline double rx_eff_fs_hz(long fs_hz, int decim3, int nb_div) {
    int div = (decim3 ? 3 : 1) * (1 << (nb_div & 3));
    return (double)fs_hz / (double)div;
}
static inline double tps_expire_s(void) {
    int nbd = __atomic_load_n(&g_cached_nb_div, __ATOMIC_ACQUIRE);
    double eff = (g_cached_fs_hz > 0L) ? rx_eff_fs_hz(g_cached_fs_hz, nbd ? 1 : 0, nbd) : 6857143.0;
    return (eff < 900000.0 || (g_cached_fs_hz > 0L && g_cached_fs_hz < 2500000L)) ? 4.5 : TPS_EXPIRE_S;
}
static inline uint32_t hw_fec_rx_blk_bytes(int decim3) {
    int nbd = decim3 ? __atomic_load_n(&g_cached_nb_div, __ATOMIC_ACQUIRE) : 0;
    if (decim3) {
        double eff = (g_cached_fs_hz > 0L) ? rx_eff_fs_hz(g_cached_fs_hz, 1, nbd) : 2285714.0;
        if (eff < 850000.0)  return 8U * 188U;   // 250-500 kHz narrowband
        if (eff < 1500000.0) return 16U * 188U;  // 750 kHz - 1 MHz
        return 32U * 188U;                       // 1.7 - 2 MHz
    }
    // Wideband (decim3=0: 3-8 MHz, up to 24+ Mbps): 128 x 188 B @ >= 6.5 MSPS (~8 ms/blk @ 24 Mbps)
    if (g_cached_fs_hz >= 6500000L) return 128U * 188U;
    return 64U * 188U;
}
static inline void rx_refresh_cached_fs(void) {
    char fs_buf[32];
    if (sysfs_read_str("in_voltage_sampling_frequency", fs_buf, sizeof(fs_buf)) == 0) {
        long f = atol(fs_buf);
        if (f > 500000L && f < 62000000L) g_cached_fs_hz = f;
    }
}
static volatile int g_gi_search_restart = 0;   // set on retune: give the configured GI a full try
static void rx_last_hint_current(FpgaCtrl* f);   // last good lock (defined with the AD9363 helpers)

static int tps_supported(const DvbtTps* t) {
    return (t->constellation == 0 || (g_fec_qam && t->constellation <= 2)) && t->hierarchy == 0 && t->mode == 0 &&
           (t->rate_hp <= 1 || (g_fec_all_rates && t->rate_hp <= 4));
}

static void tps_reset(void) {
    pthread_mutex_lock(&g_tps.mtx);
    g_tps.last.valid = 0;
    g_tps.stable = 0;
    g_tps.applied = 0;
    g_tps.cell_hi = -1;
    g_tps.cell_lo = -1;
    pthread_mutex_unlock(&g_tps.mtx);
    g_fec_code_tps = -1;
    g_fec_code_act = -1;
    g_constel = 0;
}

static void tps_poll(FpgaCtrl* f, int eq_locked, double now) {
    if (!f || !f->regs || !f->tps_ok) return;
    pthread_mutex_lock(&g_tps.mtx);
    if (!eq_locked) {
        if (g_tps.t_unlock == 0.0) g_tps.t_unlock = now;
        g_tps.stable = 0;
        pthread_mutex_unlock(&g_tps.mtx);
        return;
    }
    g_tps.t_unlock = 0.0;
    pthread_mutex_unlock(&g_tps.mtx);
    for (int tries = 0; tries < 3; ++tries) {
        uint32_t s0  = f->regs[REG_TPS_STAT];
        uint32_t lo  = f->regs[REG_TPS_LO];
        uint32_t mid = f->regs[REG_TPS_MID];
        uint32_t s1  = f->regs[REG_TPS_STAT];
        if (s0 != s1) continue;
        uint32_t cnt = s1 >> 16;
        DvbtTps t;
        int ok = dvbt_tps_decode(lo, mid, s1, &t);
        pthread_mutex_lock(&g_tps.mtx);
        if (cnt != g_tps.count) {
            g_tps.count = cnt;
            g_tps.weak = (int)((s1 >> 4) & 0x7FU);
            if (ok) {
                g_tps.stable = (g_tps.last.valid && dvbt_tps_same_params(&g_tps.last, &t)) ? g_tps.stable + 1 : 1;
                g_tps.last = t;
                g_tps.t_valid = now;
                if (t.length == 31) {   // cell_id: high byte in frames 1 / 3, low byte in 2 / 4
                    if (t.frame_num & 1) g_tps.cell_lo = t.cell_id_byte;
                    else                 g_tps.cell_hi = t.cell_id_byte;
                } else {
                    g_tps.cell_hi = g_tps.cell_lo = -1;
                }
            }
        }
        pthread_mutex_unlock(&g_tps.mtx);
        return;
    }
}

static int tps_auto_apply(FpgaCtrl* f, int ts_locked, int* gi_out, double now) {
    if (!f || !f->regs || !f->tps_ok) return 0;
    pthread_mutex_lock(&g_tps.mtx);
    DvbtTps t = g_tps.last;
    int stable = g_tps.stable, applied = g_tps.applied;
    double exp_s = tps_expire_s();
    int fresh = t.valid && (now - g_tps.t_valid) <= exp_s;
    int lost = (g_tps.t_unlock > 0.0) && (now - g_tps.t_unlock) >= exp_s;
    pthread_mutex_unlock(&g_tps.mtx);

    if (!fresh || stable < TPS_STABLE_FRAMES) {
        if (applied && lost) {   // signal gone: go back to the configured search
            f->fec_auto = f->fec_auto_default;
            g_fec_code_tps = -1;
            fpga_apply_ctrl(f, f->gi_sel, f->decim3);
            rx_last_hint_current(f);   // on the saved channel: search from the saved code rate
            pthread_mutex_lock(&g_tps.mtx);
            g_tps.applied = 0;
            g_tps.last.valid = 0;
            pthread_mutex_unlock(&g_tps.mtx);
            fprintf(stderr, "[tps] signal lost: back to the configured code-rate search\n");
            return 1;
        }
        return 0;
    }
    if (t.gi != f->gi_sel) {
        fprintf(stderr, "[tps] transmitter uses GI %s: switching from GI %s\n",
                dvbt_tps_gi_str(t.gi), dvbt_tps_gi_str(f->gi_sel));
        if (gi_out) *gi_out = t.gi;
        fpga_apply_ctrl(f, t.gi, f->decim3);
        return 1;
    }
    if (!tps_supported(&t) || ts_locked) return 0;
    int want23   = (t.rate_hp == 1) ? 1 : 0;
    int want_hw  = (t.rate_hp >= 2) ? t.rate_hp : -1;   // 3/4 .. 7/8: CTRL[13:11] (CAP_VER[5])
    if (f->fec_auto || g_fec_rate_23 != want23 || g_fec_code_tps != want_hw || g_constel != t.constellation) {
        fprintf(stderr, "[tps] transmitter uses %s %s: setting the decoder to %s rate %s\n",
                dvbt_tps_const_str(t.constellation), dvbt_tps_rate_str(t.rate_hp),
                dvbt_tps_const_str(t.constellation), dvbt_tps_rate_str(t.rate_hp));
        f->fec_auto = 0;
        g_fec_rate_23 = want23;
        g_fec_code_tps = want_hw;
        g_constel = t.constellation;
        fpga_apply_ctrl(f, f->gi_sel, f->decim3);
        fpga_restart_fec(f);
        pthread_mutex_lock(&g_tps.mtx);
        g_tps.applied = 1;
        pthread_mutex_unlock(&g_tps.mtx);
        return 1;
    }
    return 0;
}

static int tps_unsupported_now(double now) {
    pthread_mutex_lock(&g_tps.mtx);
    int r = g_tps.last.valid && (now - g_tps.t_valid) <= tps_expire_s() &&
            g_tps.stable >= TPS_STABLE_FRAMES && !tps_supported(&g_tps.last);
    pthread_mutex_unlock(&g_tps.mtx);
    return r;
}

static int tps_rate_applied(void) {
    pthread_mutex_lock(&g_tps.mtx);
    int r = g_tps.applied;
    pthread_mutex_unlock(&g_tps.mtx);
    return r;
}

// /api/status "tps" block and "rx_note"
static void tps_status_json(const FpgaCtrl* f, char* out, size_t out_sz, char* note, size_t note_sz) {
    note[0] = '\0';
    if (!f || !f->tps_ok) {
        snprintf(out, out_sz, "{\"available\":false}");
        return;
    }
    double now = now_sec();
    pthread_mutex_lock(&g_tps.mtx);
    DvbtTps t = g_tps.last;
    int fresh = t.valid && (now - g_tps.t_valid) <= tps_expire_s();
    uint32_t cnt = g_tps.count;
    int weak = g_tps.weak, stable = g_tps.stable, applied = g_tps.applied;
    int cell_hi = g_tps.cell_hi, cell_lo = g_tps.cell_lo;
    double age = t.valid ? now - g_tps.t_valid : -1.0;
    pthread_mutex_unlock(&g_tps.mtx);
    if (!fresh) {
        snprintf(out, out_sz, "{\"available\":true,\"valid\":false,\"frames\":%u,\"age_s\":%.1f}", cnt, age);
        return;
    }
    int sup = tps_supported(&t);
    char cell[16];
    if (t.length == 31 && cell_hi >= 0 && cell_lo >= 0) snprintf(cell, sizeof(cell), "%d", (cell_hi << 8) | cell_lo);
    else                                                snprintf(cell, sizeof(cell), "null");
    static const char* const kHier[4] = {"none", "alpha=1", "alpha=2", "alpha=4"};
    snprintf(out, out_sz,
             "{\"available\":true,\"valid\":true,\"modulation\":\"%s\",\"constellation\":\"%s\","
             "\"code_rate\":\"%s\",\"code_rate_hp\":\"%s\",\"code_rate_lp\":\"%s\",\"guard_interval\":\"%s\","
             "\"mode\":\"%s\",\"hierarchy\":%d,\"hierarchy_text\":\"%s\",\"cell_id_present\":%s,\"cell_id\":%s,"
             "\"frame\":%d,\"frames\":%u,\"weak\":%d,\"stable\":%d,\"age_s\":%.1f,\"supported\":%s,\"applied\":%s}",
             dvbt_tps_const_str(t.constellation), dvbt_tps_const_str(t.constellation),
             dvbt_tps_rate_str(t.rate_hp), dvbt_tps_rate_str(t.rate_hp), dvbt_tps_rate_str(t.rate_lp),
             dvbt_tps_gi_str(t.gi), t.mode ? "8K" : "2K", t.hierarchy,
             (t.hierarchy >= 0 && t.hierarchy <= 3) ? kHier[t.hierarchy] : "reserved",
             t.length == 31 ? "true" : "false", cell, t.frame_num + 1,
             cnt, weak, stable, age, sup ? "true" : "false", applied ? "true" : "false");
    if (!sup)
        snprintf(note, note_sz, "Transmitter uses %s %s%s%s: this receiver decodes %s only",
                 dvbt_tps_const_str(t.constellation), dvbt_tps_rate_str(t.rate_hp),
                 t.mode ? ", 8K" : "", t.hierarchy ? ", hierarchical" : "",
                 g_fec_qam ? "QPSK, 16-QAM and 64-QAM 2K, non-hierarchical (code rates 1/2 to 7/8)"
                 : g_fec_all_rates ? "QPSK 2K (code rates 1/2 to 7/8)" : "QPSK 1/2 and 2/3");
}

static int fpga_open(FpgaCtrl* f, uint32_t base, int gi_sel, int want_hw_fec, int fec_auto) {
    memset(f, 0, sizeof(*f));
    f->fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (f->fd < 0) {
        perror("[fpga] open /dev/mem");
        return -1;
    }
    void* p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, f->fd, base);
    if (p == MAP_FAILED) {
        perror("[fpga] mmap");
        close(f->fd);
        f->fd = -1;
        return -1;
    }
    f->regs = (volatile uint32_t*)p;
    f->base = base;

    uint32_t magic = f->regs[REG_MAGIC];
    if (magic != DVBT_MAGIC) {
        fprintf(stderr, "[fpga] ERROR: expected MAGIC 0x%08X at 0x%08X, got 0x%08X\n",
                DVBT_MAGIC, base, magic);
        munmap((void*)f->regs, 0x1000);
        close(f->fd);
        f->regs = NULL;
        f->fd = -1;
        return -1;
    }
    uint32_t cap = f->regs[REG_CAP_VER];
    f->hw_fec_ok    = (cap & CAP_HW_FEC_BIT) ? 1 : 0;
    f->mer_ok       = (cap & CAP_MER_BIT) ? 1 : 0;
    f->tps_ok       = (cap & CAP_TPS_BIT) ? 1 : 0;
    f->all_rates_ok = (cap & CAP_ALL_RATES_BIT) ? 1 : 0;
    f->qam_ok       = (cap & CAP_QAM_BIT) ? 1 : 0;
    f->t2_ok        = (cap & CAP_T2_BIT) ? 1 : 0;
    f->t2_hw_fec_ok = (cap & CAP_T2_HWFEC_BIT) ? 1 : 0;
    f->hybrid_v2_ok = (cap & (1U << 9)) ? 1 : 0;
    f->t2_rx_en     = (f->t2_hw_fec_ok && !f->hybrid_v2_ok) ? 1 : 0;
    f->t2_gi_sel    = 0;
    f->hw_fec_en    = (f->hw_fec_ok && want_hw_fec) ? 1 : 0;
    g_fec_all_rates = (f->all_rates_ok && f->hw_fec_en) ? 1 : 0;
    g_fec_qam       = (f->qam_ok && f->all_rates_ok && f->hw_fec_en) ? 1 : 0;
    f->fec_auto     = (f->hw_fec_en && fec_auto) ? 1 : 0;
    f->fec_auto_default = f->fec_auto;
    // Channel-select probe: CTRL[5] reads back only on bitstreams that have it.
    // enable=0 here, so the probe never changes what the core does.
    f->regs[REG_CTRL] = 1U << 5;
    f->chan_sel_ok = ((f->regs[REG_CTRL] >> 5) & 1U) ? 1 : 0;
    // Pilot-smoothing probe: CTRL[10:9] read back only on bitstreams that have it (v1.7 layout;
    // CTRL[8:6] are the HW FEC bits, so pre-v1.7 bitstreams with smoothing at [7:6] report none).
    f->regs[REG_CTRL] = 3U << 9;
    f->smooth_ok = (((f->regs[REG_CTRL] >> 9) & 3U) == 3U) ? 1 : 0;
    // Narrowband 2x/4x/8x HB decimator probe: CTRL[22:21] read back only on Pass 2B+ bitstreams.
    f->regs[REG_CTRL] = 3U << 21;
    f->nb_hb_ok = (((f->regs[REG_CTRL] >> 21) & 3U) == 3U) ? 1 : 0;
    __atomic_store_n(&g_rx_nb_hb_ok, f->nb_hb_ok, __ATOMIC_RELEASE);
    // Phase 3A FPGA NTSC HW RX DSP probe: CTRL[23] read back on Phase 3+ bitstreams.
    f->regs[REG_CTRL] = 1U << 23;
    f->ntsc_hw_ok = ((f->regs[REG_CTRL] >> 23) & 1U) ? 1 : 0;
    f->ntsc_hw_active = 0;
    // Phase 3C 54-bin channel tilt / per-bin MER tap probe: REG_CH_TAP_META[23:17] == 54.
    f->ch_tap_ok = (((f->regs[REG_CH_TAP_META] >> 17) & 0x7FU) == 54U) ? 1 : 0;
    f->regs[REG_CTRL] = 0U;
    // Optionally map sibling TX core (0x43C40000, read-only) so Auto-BW can mirror local same-LO TX rates instantly
    {
        void* tp = mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, f->fd, 0x43C40000U);
        if (tp != MAP_FAILED) {
            volatile uint32_t* tr = (volatile uint32_t*)tp;
            if (tr[1] == 0x44565458U) f->tx_regs = tr;
            else munmap(tp, 0x1000);
        }
    }
    f->sp_smooth = f->smooth_ok ? pilot_taps_to_sel(g_pilot_taps) : 0;
    f->chan2 = (g_rf_port == 2) ? 1 : 0;
    if (f->chan2 && !f->chan_sel_ok) {
        fprintf(stderr, "[fpga] RX2 requested but this bitstream has no channel select: using RX1\n");
        f->chan2 = 0;
        g_rf_port = 1;
    }
    fpga_apply_gi(f, gi_sel);
    fprintf(stderr, "[fpga] Enabled %s RX core at 0x%08X (MAGIC=DVBT, CAP=0x%08X, gi_sel=%d, RX%d%s%s%s%s, fec=%s, pilot smoothing %s)\n",
            f->hybrid_v2_ok ? "Hybrid DVB-T / DVB-T2 Core v2.0 (HW-FEC RX)" :
            (f->t2_hw_fec_ok ? "Dedicated HW-FEC DVB-T2 v1.0" : (f->t2_ok ? "Hybrid DVB-T/T2 v1.0" : "DVB-T")),
            base, cap, f->gi_sel, f->chan2 ? 2 : 1,
            f->chan_sel_ok ? "" : ", no channel select",
            f->nb_hb_ok ? ", NB-HB 2x/4x/8x" : "",
            f->ch_tap_ok ? ", 54-bin ChTap" : "",
            f->ntsc_hw_ok ? ", HW-NTSC" : "",
            f->hybrid_v2_ok ? "FPGA-HW-DVBT+T2" : (f->t2_hw_fec_ok ? "FPGA-HW-DVBT2" : (f->hw_fec_en ? (f->fec_auto ? "FPGA-HW-AUTO" : "FPGA-HW") : "ARM-SW-NEON")),
            !f->smooth_ok ? "not in this bitstream" : f->sp_smooth ? (f->sp_smooth == 1 ? "3 taps" : f->sp_smooth == 2 ? "5 taps" : "7 taps") : "off");
    return 0;
}

// Phase 3A: Configure and enable FPGA Analog NTSC AM-VSB / FM-ATV Hardware RX DSP
static void fpga_enable_ntsc_hw(FpgaCtrl* f, int is_fm, int invert, double audio_mhz) {
    if (!f || !f->regs || !f->ntsc_hw_ok) return;
    double fs_hz = is_fm ? (double)NTSC_FM_FS_HZ : (double)NTSC_AM_FS_HZ;
    uint32_t decim = is_fm ? 90U : 60U;
    int aud_en = (audio_mhz > 0.5 && audio_mhz < 7.1) ? 1 : 0;
    double aud_hz = aud_en ? (audio_mhz * 1e6) : (is_fm ? 6.0e6 : 4.5e6);
    double w_fm = 2.0 * 3.14159265358979323846 * aud_hz / fs_hz;
    double cw = cos(w_fm);
    int16_t fm_a0 = (int16_t)llround((-cw / (1.0 - cw)) * 32768.0);
    uint32_t cfg = (invert ? 1U : 0U) | (aud_en ? 2U : 0U) | ((is_fm && aud_en) ? 4U : 0U) |
                   ((decim & 0xFFU) << 8) | (((uint32_t)(uint16_t)fm_a0) << 16);
    int32_t vc_w0 = (int32_t)llround((-NTSC_AM_CARRIER_OFF_HZ / fs_hz) * 4294967296.0);
    double aud_bb = is_fm ? aud_hz : (aud_hz - NTSC_AM_CARRIER_OFF_HZ);
    uint32_t aud_w0 = (uint32_t)llround((aud_bb / fs_hz) * 4294967296.0);
    double w1 = 2.0 * 3.14159265358979323846 * aud_bb / fs_hz;
    double w2 = 2.0 * 3.14159265358979323846 * (aud_bb + 20000.0) / fs_hz;
    uint32_t t1 = (((uint32_t)(uint16_t)(int16_t)llround(sin(w1) * 16384.0)) << 16) |
                  (uint16_t)(int16_t)llround(cos(w1) * 16384.0);
    uint32_t t2 = (((uint32_t)(uint16_t)(int16_t)llround(sin(w2) * 16384.0)) << 16) |
                  (uint16_t)(int16_t)llround(cos(w2) * 16384.0);
    f->regs[REG_NTSC_CFG]    = cfg;
    f->regs[REG_NTSC_VC_W0]  = (uint32_t)vc_w0;
    f->regs[REG_NTSC_AUD_W0] = aud_w0;
    f->regs[REG_NTSC_TRAP1]  = t1;
    f->regs[REG_NTSC_TRAP2]  = t2;
    uint32_t ch_bit   = (f->chan2 && f->chan_sel_ok) ? (1U << 5) : 0U;
    uint32_t mode_bit = is_fm ? (2U << 23) : (1U << 23);
    f->regs[REG_CTRL] = 1U | ch_bit | mode_bit;
    f->ntsc_hw_active = 1;
}

// Phase 3C: Read 54-bin in-band channel response, tilt (dB), ripple (dB), and per-bin MER (dB)
typedef struct {
    int      ok;
    int      is_t2;
    uint16_t seq;
    int      nbins;
    double   rel_db[54];
    double   mer_db[54];
    double   tilt_db;
    double   ripple_db;
    double   min_mer_db;
    double   max_mer_db;
} ChTapSnapshot;

static void fpga_read_ch_tap(const FpgaCtrl* f, ChTapSnapshot* out) {
    memset(out, 0, sizeof(*out));
    for (int i = 0; i < 54; ++i) out->mer_db[i] = -1.0;
    out->min_mer_db = -1.0;
    out->max_mer_db = -1.0;
    if (!f || !f->regs || !f->ch_tap_ok) return;
    uint32_t meta = f->regs[REG_CH_TAP_META];
    out->seq   = (uint16_t)(meta & 0xFFFFU);
    out->is_t2 = (int)((meta >> 16) & 1U);
    out->nbins = (int)((meta >> 17) & 0x7FU);
    if (out->nbins != 54 || out->seq == 0) return;

    double db_raw[54];
    double valid_db[54];
    int n_valid = 0;
    for (int b = 0; b < 54; ++b) {
        f->regs[REG_CH_TAP_ADDR] = (uint32_t)(b * 4 + 0);
        uint32_t hp = f->regs[REG_CH_TAP_DATA];
        db_raw[b] = (hp > 0U) ? (10.0 * log10((double)hp)) : -99.0;
        if (b >= 2 && b <= 51 && hp > 0U) valid_db[n_valid++] = db_raw[b];
        if (!out->is_t2) {
            f->regs[REG_CH_TAP_ADDR] = (uint32_t)(b * 4 + 1);
            double zz = (double)f->regs[REG_CH_TAP_DATA];
            f->regs[REG_CH_TAP_ADDR] = (uint32_t)(b * 4 + 2);
            double zh = (double)f->regs[REG_CH_TAP_DATA];
            f->regs[REG_CH_TAP_ADDR] = (uint32_t)(b * 4 + 3);
            double hh = (double)f->regs[REG_CH_TAP_DATA];
            if (zh > 0.0 && hh > 0.0) {
                double den = 2.0 * zz * hh - zh * zh;
                double m = (den <= 0.0) ? 50.0 : (10.0 * log10(zh * zh / den));
                if (m > 50.0) m = 50.0;
                if (m < 0.0)  m = 0.0;
                out->mer_db[b] = m;
                if (b >= 2 && b <= 51) {
                    if (out->min_mer_db < 0.0 || m < out->min_mer_db) out->min_mer_db = m;
                    if (m > out->max_mer_db) out->max_mer_db = m;
                }
            }
        }
    }
    if (n_valid < 10) return;
    for (int i = 0; i < n_valid - 1; ++i)
        for (int j = i + 1; j < n_valid; ++j)
            if (valid_db[j] < valid_db[i]) { double t = valid_db[i]; valid_db[i] = valid_db[j]; valid_db[j] = t; }
    double med = valid_db[n_valid / 2];
    double mn = 99.0, mx = -99.0;
    for (int b = 0; b < 54; ++b) {
        double r = (db_raw[b] > -90.0) ? (db_raw[b] - med) : -40.0;
        if (r < -40.0) r = -40.0;
        if (r >  40.0) r =  40.0;
        out->rel_db[b] = r;
        if (b >= 3 && b <= 50) {
            if (r < mn) mn = r;
            if (r > mx) mx = r;
        }
    }
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    int nc = 0;
    for (int b = 3; b <= 50; ++b) {
        double x = (double)b;
        sx += x; sy += out->rel_db[b]; sxx += x * x; sxy += x * out->rel_db[b]; nc++;
    }
    double denom = (double)nc * sxx - sx * sx;
    double slope_per_bin = (denom > 1e-6) ? (((double)nc * sxy - sx * sy) / denom) : 0.0;
    out->tilt_db   = slope_per_bin * 48.0;
    out->ripple_db = (mx > mn) ? (mx - mn) : 0.0;
    out->ok        = 1;
}

static void fpga_close(FpgaCtrl* f) {
    if (f->tx_regs) {
        munmap((void*)f->tx_regs, 0x1000);
        f->tx_regs = NULL;
    }
    if (f->regs) {
        f->regs[REG_CTRL] = 0U; // restore raw IQ bypass
        munmap((void*)f->regs, 0x1000);
        f->regs = NULL;
    }
    if (f->fd >= 0) {
        close(f->fd);
        f->fd = -1;
    }
}

// ============================================================================
// AD9361 Local Sysfs Radio Control (/sys/bus/iio/devices/iio:device0)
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

static char g_remote_sdr[64] = "";
static long long g_cached_freq_hz = 0;
static long g_cached_bw_hz = 0;
static long g_cached_fs_hz = 6857143;
static char g_cached_gmode[32] = "slow_attack";
static double g_cached_gain_db = 50.0;
static volatile int g_cfg_seq = 0;
static int g_rx_direct_dma = 0;

static int sysfs_has_rx2(void) {
    char sbuf[32];
    if (sysfs_read_str("in_voltage0_rssi", sbuf, sizeof(sbuf)) != 0) return 1; // offline/remote: don't block
    return (sysfs_read_str("in_voltage1_rssi", sbuf, sizeof(sbuf)) == 0) ? 1 : 0;
}

static int rx_bw_uses_decim3(double bw_mhz) {
    return (bw_mhz <= 2.1) ? 1 : 0;
}

static int rx_bw_is_duplex(double bw_mhz) {
    return dvbt_bw_is_duplex_nb(bw_mhz, __atomic_load_n(&g_rx_nb_hb_ok, __ATOMIC_ACQUIRE));
}

// ============================================================================
// Last good lock: try the settings that worked last time first
// ============================================================================
#define RX_LAST_FILE      "/boot/dvbt/rx_last.json"
#define RX_LAST_SETTLE_S  2.0
#define RX_LAST_FREQ_TOL  100000LL   // Hz: same channel if within this
#define RX_LAST_HOLD_S    10.0       // after a loss of signal, stay on the saved GI this long

typedef struct {
    int       valid;
    long long freq_hz;
    int       bw_mhz;
    int       gi;      // 0..3 = 1/32 .. 1/4
    int       code;    // 0..4 = 1/2 .. 7/8
    int       constel; // 0..2 = QPSK, 16-QAM, 64-QAM
    int       rf_port; // 1 = RX1, 2 = RX2
} RxLastLock;
static RxLastLock      g_rx_last;
static pthread_mutex_t g_rx_last_mtx = PTHREAD_MUTEX_INITIALIZER;

static int rx_last_num(const char* s, const char* key, long long* out) {
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char* p = strstr(s, pat);
    if (!p) return -1;
    char* end = NULL;
    long long v = strtoll(p + strlen(pat), &end, 10);
    if (end == p + strlen(pat)) return -1;
    *out = v;
    return 0;
}

static void rx_last_load(void) {
    char buf[256] = "";
    FILE* f = fopen(RX_LAST_FILE, "r");
    if (!f) return;
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    long long fq, bw, gi, code;
    if (rx_last_num(buf, "freq_hz", &fq) || rx_last_num(buf, "bw_mhz", &bw) ||
        rx_last_num(buf, "gi", &gi) || rx_last_num(buf, "code", &code)) return;
    long long con = 0, rfp = 1;
    if (rx_last_num(buf, "constellation", &con) || con < 0 || con > 2) con = 0;
    if (rx_last_num(buf, "rf_port", &rfp) || (rfp != 1 && rfp != 2)) rfp = 1;
    if (fq < 70000000LL || fq > 6000000000LL || bw < 1 || bw > 16 || gi < 0 || gi > 3 || code < 0 || code > 4) return;
    pthread_mutex_lock(&g_rx_last_mtx);
    g_rx_last = (RxLastLock){1, fq, (int)bw, (int)gi, (int)code, (int)con, (int)rfp};
    pthread_mutex_unlock(&g_rx_last_mtx);
    if (!g_rf_port_cli && rfp == 2 && sysfs_has_rx2()) {
        g_rf_port = 2;
    }
    fprintf(stderr, "[last] saved lock: %.3f MHz, %d MHz, GI %d, code %d, %s, RX%d\n", (double)fq / 1e6, (int)bw, (int)gi,
            (int)code, dvbt_tps_const_str((int)con), (int)rfp);
}

static void rx_last_record(long long freq_hz, int bw_mhz, int gi, int code, int constel) {
    int rfp = (g_rf_port == 2) ? 2 : 1;
    RxLastLock nl = {1, freq_hz, bw_mhz, gi & 3, code, (constel >= 0 && constel <= 2) ? constel : 0, rfp};
    pthread_mutex_lock(&g_rx_last_mtx);
    int same = g_rx_last.valid && llabs(g_rx_last.freq_hz - freq_hz) <= RX_LAST_FREQ_TOL &&
               g_rx_last.bw_mhz == bw_mhz && g_rx_last.gi == nl.gi && g_rx_last.code == code &&
               g_rx_last.constel == nl.constel && g_rx_last.rf_port == nl.rf_port;
    if (!same) g_rx_last = nl;
    pthread_mutex_unlock(&g_rx_last_mtx);
    if (same) return;
    char buf[224];
    int n = snprintf(buf, sizeof(buf),
                     "{\"freq_hz\":%lld,\"bw_mhz\":%d,\"gi\":%d,\"code\":%d,\"constellation\":%d,\"modulation\":\"%s\",\"rf_port\":%d}\n",
                     freq_hz, bw_mhz, nl.gi, code, nl.constel, dvbt_tps_const_str(nl.constel), nl.rf_port);
    if (n > 0 && dvbt_atomic_write_file(RX_LAST_FILE, 0644, buf, (size_t)n) == 0)
        fprintf(stderr, "[last] saved: %.3f MHz, %d MHz, GI %d, code %d, %s, RX%d\n", (double)freq_hz / 1e6, bw_mhz, nl.gi,
                code, dvbt_tps_const_str(nl.constel), nl.rf_port);
}

static int tx_lo_is_active(void);

static int rx_last_for(long long freq_hz, int bw_mhz, RxLastLock* out) {
    pthread_mutex_lock(&g_rx_last_mtx);
    int ok = g_rx_last.valid && llabs(g_rx_last.freq_hz - freq_hz) <= RX_LAST_FREQ_TOL &&
             (bw_mhz <= 0 || g_rx_last.bw_mhz == bw_mhz);
    if (ok && out) *out = g_rx_last;
    pthread_mutex_unlock(&g_rx_last_mtx);
    return ok;
}

static int rx_local_tx_rate_hint(const FpgaCtrl* f, int* out_d3, int* out_nb) {
    if (!f || !f->tx_regs || !tx_lo_is_active()) return 0;
    uint32_t tctrl = f->tx_regs[0];
    if (!(tctrl & 1U)) return 0;
    char rb[32], tb[32];
    if (sysfs_read_str("out_altvoltage0_RX_LO_frequency", rb, sizeof(rb)) != 0 ||
        sysfs_read_str("out_altvoltage1_TX_LO_frequency", tb, sizeof(tb)) != 0) return 0;
    long long rx_lo = strtoll(rb, NULL, 10);
    long long tx_lo = strtoll(tb, NULL, 10);
    if (rx_lo <= 0 || tx_lo <= 0 || llabs(rx_lo - tx_lo) > 100000LL) return 0;
    int d3 = (tctrl >> 4) & 1U;
    int nb = (f->nb_hb_ok && d3) ? (int)((tctrl >> 16) & 3U) : 0;
    if (out_d3) *out_d3 = d3;
    if (out_nb) *out_nb = nb;
    return 1;
}

static void rx_auto_bw_step(const FpgaCtrl* f, int pref_d3, int step, int* out_d3, int* out_nb) {
    if (f && f->nb_hb_ok) {
        // 5-rate cycle on Pass 2B bitstreams: preferred wideband -> other wideband -> 6x (1M/750k) -> 12x (500k/333k) -> 24x (250k)
        switch (step % 5) {
            case 0: *out_d3 = pref_d3 ? 1 : 0; *out_nb = 0; break;
            case 1: *out_d3 = pref_d3 ? 0 : 1; *out_nb = 0; break;
            case 2: *out_d3 = 1; *out_nb = 1; break;
            case 3: *out_d3 = 1; *out_nb = 2; break;
            default:*out_d3 = 1; *out_nb = 3; break;
        }
    } else {
        *out_d3 = (step & 1) ? (pref_d3 ? 0 : 1) : (pref_d3 ? 1 : 0);
        *out_nb = 0;
    }
}

static const char* rx_rate_label(int d3, int nb) {
    if (!d3) return "1x/6M";
    switch (nb & 3) {
        case 1:  return "6x/1M";
        case 2:  return "12x/500k";
        case 3:  return "24x/250k";
        default: return "3x/2M";
    }
}

static void rx_switch_duplex_bw(FpgaCtrl* f, int new_decim3, int new_nb_div, int new_gi) {
    if (!f) return;
    int d3 = new_decim3 ? 1 : 0;
    int nb = (d3 && f->nb_hb_ok) ? (new_nb_div & 3) : 0;
    // CRITICAL RF SAFETY: Do NOT toggle AD9363A in_voltage_rf_bandwidth during periodic Auto-BW
    // search! Every sysfs write to in_voltage_rf_bandwidth triggers ad9361_tx_quad_calib() in
    // the Linux AD9361 driver, leaking a brief RF calibration spike on TX1 that trips external
    // RF-sense PAs. Keep the analog RX filter parked once at >= 6.5 MHz and let the FPGA's
    // 3x FIR + 2x/4x/8x HB decimators handle BW selection with zero SPI writes!
    if (g_cached_bw_hz < 6000000L && g_cached_fs_hz >= 3000000L && !tx_lo_is_active()) {
        (void)sysfs_write_str("in_voltage_rf_bandwidth", "6500000");
        g_cached_bw_hz = 6500000L;
    }
    tps_reset();
    fpga_apply_ctrl_nb(f, new_gi & 3, d3, nb);
}

static void rx_cur_tuning(long long* freq_hz, int* bw_mhz) {
    char s[64];
    *freq_hz = 0;
    *bw_mhz = 0;
    if (sysfs_read_str("out_altvoltage0_RX_LO_frequency", s, sizeof(s)) == 0) *freq_hz = strtoll(s, NULL, 10);
    if (sysfs_read_str("in_voltage_rf_bandwidth", s, sizeof(s)) == 0) {
        long hz = strtol(s, NULL, 10);   // ad9361_configure: DVB-T bandwidth + 0.5 MHz
        *bw_mhz = (int)((hz + 500000L) / 1000000L) - 1;
        if (hz < 3000000L) *bw_mhz = 2;
    }
}

static void rx_last_rate_hint(const RxLastLock* l) {
    g_fec_rate_23  = (l->code == 1) ? 1 : 0;
    g_fec_code_tps = (l->code >= 2) ? l->code : -1;
    g_constel      = g_fec_qam ? l->constel : 0;
}

static void rx_last_hint_current(FpgaCtrl* f) {
    long long cf;
    int cbw;
    rx_cur_tuning(&cf, &cbw);
    RxLastLock last = {0};
    if (!rx_last_for(cf, cbw, &last)) return;
    int code_now = (g_fec_code_tps >= 2) ? g_fec_code_tps : g_fec_rate_23;
    if (code_now == last.code && g_constel == (g_fec_qam ? last.constel : 0)) return;
    rx_last_rate_hint(&last);
    if (f && f->regs) fpga_apply_ctrl(f, f->gi_sel, f->decim3);
}

static int ad9361_configure(double freq_mhz, double bw_mhz, const char* gain_mode, int gain_db) {
    if (!(bw_mhz >= 0.2 && bw_mhz <= 16.0)) bw_mhz = 6.0;
    int decim3 = rx_bw_uses_decim3(bw_mhz);
    int have_nb = __atomic_load_n(&g_rx_nb_hb_ok, __ATOMIC_ACQUIRE);
    long fs_hz = dvbt_bw_target_fs_hz_nb(bw_mhz, decim3, have_nb);
    int want_fir4 = ad9361_needs_fir4(fs_hz);
    if (want_fir4 && fs_hz < AD9361_FIR4_MIN_FS_HZ) fs_hz = AD9361_FIR4_MIN_FS_HZ;
    long bw_hz = ad9361_rf_bw_for_channel_hz(bw_mhz);

    long long freq_hz = (freq_mhz >= 70.0 && freq_mhz <= 6000.0) ? (long long)(freq_mhz * 1e6 + 0.5) : 0;
    if (freq_hz > 0) g_cached_freq_hz = freq_hz;
    g_cached_fs_hz = fs_hz;
    g_cached_bw_hz = bw_hz;
    if (gain_mode && gain_mode[0]) {
        strncpy(g_cached_gmode, gain_mode, sizeof(g_cached_gmode) - 1);
        g_cached_gmode[sizeof(g_cached_gmode) - 1] = '\0';
    }
    g_cached_gain_db = (double)gain_db;

    char buf[64];

    // Check if local AD9361 sysfs is available (on LibreSDR target)
    if (sysfs_read_str("in_voltage_sampling_frequency", buf, sizeof(buf)) == 0) {
        // For 2 MHz and 6 MHz BW, keep shared AD9363A BBPLL sampling_frequency
        // PERMANENTLY LOCKED at 6.857143 MSPS and use FPGA CTRL[4] (3x Remez FIR
        // decimator) for 2 MHz so changing RX BW NEVER disturbs active TX!
        long target_fs = rx_bw_is_duplex(bw_mhz) ? 6857143L : fs_hz;
        int need_fir4 = ad9361_needs_fir4(target_fs);
        g_cached_fs_hz = target_fs;
        long cur_fs = strtol(buf, NULL, 10);
        char fbuf[32];
        long cur_out_fs = cur_fs;
        if (sysfs_read_str("out_voltage_sampling_frequency", fbuf, sizeof(fbuf)) == 0) {
            cur_out_fs = strtol(fbuf, NULL, 10);
        }
        int in_fir_on = (sysfs_read_str("in_voltage_filter_fir_en", fbuf, sizeof(fbuf)) == 0 && atoi(fbuf) != 0) ? 1 : 0;
        int out_fir_on = (sysfs_read_str("out_voltage_filter_fir_en", fbuf, sizeof(fbuf)) == 0 && atoi(fbuf) != 0) ? 1 : 0;
        int fir_on = (in_fir_on || out_fir_on) ? 1 : 0;
        int fir_both_on = (in_fir_on && out_fir_on) ? 1 : 0;
        int fir_mismatch = need_fir4 ? !fir_both_on : fir_on;
        if (tx_lo_is_active()) {
            // Never disturb an active TX BBPLL/sample-rate; adopt its live Fs and use FPGA decim3 to match BW!
            g_cached_fs_hz = cur_fs;
        } else if (labs(cur_fs - target_fs) > 50L || labs(cur_out_fs - target_fs) > 50L || fir_mismatch) {
            (void)sysfs_write_str("ensm_mode", "fdd");
            (void)sysfs_write_str("trx_rate_governor", "nominal");
            snprintf(buf, sizeof(buf), "%ld", target_fs);
            if (need_fir4) {
                int ok = 0;
                if (fir_both_on && sysfs_write_str("in_voltage_sampling_frequency", buf) == 0) {
                    (void)sysfs_write_str("out_voltage_sampling_frequency", buf);
                    ok = 1;
                }
                if (!ok) {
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
                    if (sysfs_write_str("in_voltage_sampling_frequency", buf) != 0) return -1;
                    (void)sysfs_write_str("out_voltage_sampling_frequency", buf);
                }
                fprintf(stderr, "[rx_rf] Narrowband AD9361 4x FIR active -> Fs=%.6f MSPS (BW=%.3g MHz, rf_bw=%ld Hz)\n",
                        target_fs / 1e6, bw_mhz, bw_hz);
            } else {
                if (fir_on || cur_fs < 2500000L || cur_out_fs < 2500000L) {
                    (void)sysfs_write_str("in_voltage_sampling_frequency", "3072000");
                    (void)sysfs_write_str("out_voltage_sampling_frequency", "3072000");
                    (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
                    (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
                    (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
                }
                if (sysfs_write_str("in_voltage_sampling_frequency", buf) != 0) return -1;
                (void)sysfs_write_str("out_voltage_sampling_frequency", buf);
                (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
                (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
                (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
            }
        }

        snprintf(buf, sizeof(buf), "%ld", bw_hz);
        (void)sysfs_write_str("in_voltage_rf_bandwidth", buf);

        if (freq_hz > 0) {
            snprintf(buf, sizeof(buf), "%lld", freq_hz);
            if (sysfs_write_str("out_altvoltage0_RX_LO_frequency", buf) != 0) return -1;
        }

        if (gain_mode && gain_mode[0]) {
            char attr[48];
            int ch = (g_rf_port == 2) ? 1 : 0;
            snprintf(attr, sizeof(attr), "in_voltage%d_gain_control_mode", ch);
            (void)sysfs_write_str(attr, gain_mode);
            if (strcmp(gain_mode, "manual") == 0) {
                snprintf(buf, sizeof(buf), "%d", gain_db);
                snprintf(attr, sizeof(attr), "in_voltage%d_hardwaregain", ch);
                (void)sysfs_write_str(attr, buf);
            }
        }
        return 0;
    }

    // Fallback: remote LibreSDR over libiio (iio_attr -u ip:<g_remote_sdr>)
    // For 2 MHz and 6 MHz BW, keep shared AD9363A sampling_frequency FIXED at 6.857143 MSPS
    // and switch digital 3x <-> 1x decimation in pl_demod_live (/tmp/dvbt_rx_decim),
    // so changing RX BW NEVER disturbs an active 435.25 MHz full-duplex TX!
    if (g_remote_sdr[0]) {
        char cmd[1024];
        const char* gm = "slow_attack";
        if (gain_mode) {
            if (strcmp(gain_mode, "manual") == 0) gm = "manual";
            else if (strcmp(gain_mode, "fast_attack") == 0) gm = "fast_attack";
        }
        // Validate g_remote_sdr contains only safe hostname/IP characters (prevent shell injection)
        for (const char* p = g_remote_sdr; *p; ++p) {
            unsigned char c = (unsigned char)*p;
            if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  c == '.' || c == '-' || c == ':')) {
                return -1;
            }
        }
        int use_fixed_clk = rx_bw_is_duplex(bw_mhz);
        int decim = decim3 ? 3 : 1;
        if (use_fixed_clk) {
            g_cached_fs_hz = 6857143L;
            snprintf(cmd, sizeof(cmd),
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 rf_bandwidth %ld >/dev/null 2>&1 && "
                     "iio_attr -u ip:%s -c ad9361-phy -o altvoltage0 frequency %lld >/dev/null 2>&1 && "
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 gain_control_mode %s >/dev/null 2>&1",
                     g_remote_sdr, bw_hz, g_remote_sdr, freq_hz, g_remote_sdr, gm);
        } else {
            snprintf(cmd, sizeof(cmd),
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 sampling_frequency %ld >/dev/null 2>&1 && "
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 rf_bandwidth %ld >/dev/null 2>&1 && "
                     "iio_attr -u ip:%s -c ad9361-phy -o altvoltage0 frequency %lld >/dev/null 2>&1 && "
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 gain_control_mode %s >/dev/null 2>&1",
                     g_remote_sdr, fs_hz, g_remote_sdr, bw_hz, g_remote_sdr, freq_hz, g_remote_sdr, gm);
        }
        FILE* df = fopen("/tmp/dvbt_rx_decim", "w");
        if (df) { fprintf(df, "%d\n", decim); fclose(df); }
        int rc = system(cmd);
        if (rc == 0 && strcmp(gm, "manual") == 0) {
            snprintf(cmd, sizeof(cmd),
                     "iio_attr -u ip:%s -c ad9361-phy -i voltage0 hardwaregain %d >/dev/null 2>&1",
                     g_remote_sdr, gain_db);
            int rc2 = system(cmd);
            if (rc2 != 0) rc = rc2;
        }
        return (rc == 0) ? 0 : -1;
    }
    return -1;
}

static int ad9361_configure_ntsc(double freq_mhz, int rx_mode, const char* gain_mode, int gain_db) {
    int is_fm = (rx_mode == RX_MODE_NTSC_FM);
    long target_fs = is_fm ? (long)NTSC_FM_FS_HZ : (long)NTSC_AM_FS_HZ;
    long bw_hz = is_fm ? 14000000L : 7000000L;
    long long disp_freq_hz = (freq_mhz >= 70.0 && freq_mhz <= 6000.0)
        ? (long long)(freq_mhz * 1e6 + 0.5)
        : g_cached_freq_hz;
    if (disp_freq_hz < 70000000LL) disp_freq_hz = 434000000LL;
    // For AM-VSB, offset LO +1.50 MHz above visual carrier so -1.25..+4.5 MHz VSB + FM sound fit cleanly in 9.6 MSPS
    long long lo_hz = is_fm ? disp_freq_hz : (disp_freq_hz + (long long)NTSC_AM_CARRIER_OFF_HZ);

    g_cached_freq_hz = disp_freq_hz;
    g_cached_fs_hz = target_fs;
    g_cached_bw_hz = bw_hz;
    if (gain_mode && gain_mode[0]) {
        strncpy(g_cached_gmode, gain_mode, sizeof(g_cached_gmode) - 1);
        g_cached_gmode[sizeof(g_cached_gmode) - 1] = '\0';
    }
    g_cached_gain_db = (double)gain_db;

    char buf[64];
    if (sysfs_read_str("in_voltage_sampling_frequency", buf, sizeof(buf)) == 0) {
        long cur_fs = strtol(buf, NULL, 10);
        int fir_on = 0;
        if (sysfs_read_str("in_voltage_filter_fir_en", buf, sizeof(buf)) == 0 && atoi(buf) != 0) fir_on = 1;
        long cur_bw = 0;
        if (sysfs_read_str("in_voltage_rf_bandwidth", buf, sizeof(buf)) == 0) cur_bw = strtol(buf, NULL, 10);
        if (fir_on || labs(cur_fs - target_fs) > 100L) {
            (void)sysfs_write_str("ensm_mode", "fdd");
            (void)sysfs_write_str("trx_rate_governor", "nominal");
            if (fir_on) {
                (void)sysfs_write_str("in_out_voltage_filter_fir_en", "0");
                (void)sysfs_write_str("in_voltage_filter_fir_en", "0");
                (void)sysfs_write_str("out_voltage_filter_fir_en", "0");
            }
            snprintf(buf, sizeof(buf), "%ld", target_fs);
            if (sysfs_write_str("in_voltage_sampling_frequency", buf) != 0) return -1;
            (void)sysfs_write_str("out_voltage_sampling_frequency", buf);
        }
        if (labs(cur_bw - bw_hz) > 50000L) {
            snprintf(buf, sizeof(buf), "%ld", bw_hz);
            (void)sysfs_write_str("in_voltage_rf_bandwidth", buf);
        }
        snprintf(buf, sizeof(buf), "%lld", lo_hz);
        if (sysfs_write_str("out_altvoltage0_RX_LO_frequency", buf) != 0) return -1;
        if (gain_mode && gain_mode[0]) {
            char attr[48];
            int ch = (g_rf_port == 2) ? 1 : 0;
            snprintf(attr, sizeof(attr), "in_voltage%d_gain_control_mode", ch);
            (void)sysfs_write_str(attr, gain_mode);
            if (strcmp(gain_mode, "manual") == 0) {
                snprintf(buf, sizeof(buf), "%d", gain_db);
                snprintf(attr, sizeof(attr), "in_voltage%d_hardwaregain", ch);
                (void)sysfs_write_str(attr, buf);
            }
        }
        return 0;
    }
    return -1;
}

// ============================================================================
// Built-in Multi-Viewer HTTP/1.1 Server (Keep-Alive Control + Zero-Contention
// Shared-Ring /stream.ts Broadcaster + 1 Hz Cached Telemetry)
// ============================================================================
#define MAX_HTTP_CLIENTS  32
#define MAX_HTTP_WORKERS  48
#define SHARED_RING_SZ    (188 * 21800) // 4,098,400 B (~4.1 MB, exact 188B mult, ~7.25 s @ 4.524 Mbps)
#define STREAM_DROP_GUARD 65536         // Safety margin before writer laps slow reader
#define STREAM_FASTFWD_LAG (188 * 1400) // 263,200 B (~0.46 s behind live edge after a slow-client drop)
#define STREAM_STALL_REAP_SEC 25.0      // Auto-reap zombie/paused /stream.ts sockets after 25s of 0 bytes sent

typedef struct {
    DvbtConn conn;
    uint64_t rd_abs;
    uint64_t bytes_sent;
    uint64_t dropped_pkts;
    int      had_drop;
    double   last_progress_ts;
} StreamClient;

typedef struct {
    // Dedicated fine-grained locks (NEVER held across network send/recv or sysfs I/O)
    pthread_mutex_t ring_lock;
    pthread_mutex_t client_lock;
    pthread_mutex_t stats_lock;
    pthread_mutex_t sysfs_lock;

    int             listen_fd;
    int             tls_listen_fd;
    int             tls_port;
    DvbtTlsServer   tls_srv;
    int             wake_pipe[2];
    int             wake_pending;
    int             port;
    char            web_dir[256];
    FpgaCtrl*       fpga;
    pthread_t       stream_tid;
    int             stream_started;

    // Single shared TS broadcast ring (one memcpy in stage2 for all viewers!)
    uint8_t*        tx_ring;
    uint64_t        wr_abs;
    uint64_t        stage2_lock_wait_us_max;

    // Active /stream.ts clients (owned exclusively by stream_thread_fn once added)
    StreamClient    clients[MAX_HTTP_CLIENTS];
    int             active_stream_clients;
    uint64_t        stream_bytes_sent;
    uint64_t        stream_drops_total;
    uint64_t        stream_drops_clients;
    uint64_t        stream_zombies_reaped;

    // HTTP/1.1 Keep-Alive worker counters (atomic)
    int             active_workers;
    uint64_t        http_conns_total;
    uint64_t        http_reqs_total;
    uint64_t        http_keepalive_reuses;
    uint64_t        http_503_total;

    // 1 Hz cached AD9361 sysfs + net_lock state (eliminates 6x SPI sysfs reads per poll!)
    double          sysfs_last_ts;
    uint64_t        sysfs_reads;
    long long       sys_freq_hz;
    long            sys_bw_hz;
    long            sys_fs_hz;
    double          sys_gain_db;
    double          sys_rssi_db;
    char            sys_gain_mode[32];
    int             sys_net_lock;

    // Shared FEC & runtime telemetry snapshot
    int             ts_locked;
    uint64_t        ok_pkts;
    uint64_t        bad_pkts;
    uint64_t        rs_fixes;
    double          ts_mbps;
    double          fec_mbps;
    int             gi_sel;
    int             pipe_slots_used;
    int             pipe_slots_max;
    int             pipe_slots_cap;
    uint64_t        pipe_full_stalls;
    double          vit_mbps;
    double          stage2_mbps;
    double          proc_cpu_pct;
    long            rss_kb;
} WebServer;

static WebServer g_web;

static void web_wake_stream(WebServer* w) {
    if (w->wake_pipe[1] < 0) return;
    if (__atomic_exchange_n(&w->wake_pending, 1, __ATOMIC_ACQ_REL) == 0) {
        uint8_t b = 1;
        ssize_t r = write(w->wake_pipe[1], &b, 1);
        (void)r;
    }
}

static void web_broadcast_ts(WebServer* w, const uint8_t* data, size_t len) {
    if (w->port <= 0 || !w->tx_ring || len == 0) return;

    double t0 = now_sec();
    pthread_mutex_lock(&w->ring_lock);
    double wait_us = (now_sec() - t0) * 1e6;
    if (wait_us > (double)w->stage2_lock_wait_us_max) {
        w->stage2_lock_wait_us_max = (uint64_t)(wait_us + 0.5);
    }

    size_t pos = (size_t)(w->wr_abs % SHARED_RING_SZ);
    size_t first = SHARED_RING_SZ - pos;
    if (first > len) first = len;
    memcpy(w->tx_ring + pos, data, first);
    if (len > first) memcpy(w->tx_ring, data + first, len - first);
    __atomic_store_n(&w->wr_abs, w->wr_abs + len, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&w->ring_lock);

    if (__atomic_load_n(&w->active_stream_clients, __ATOMIC_RELAXED) > 0) {
        web_wake_stream(w);
    }
}

// Rate-adaptive TCP SO_SNDBUF & slow-client fast-forward lag for /stream.ts:
// Keeps narrowband (<1 Mbps) free of multi-second socket bloat while wideband (3-8 MHz, 13-20+ Mbps)
// stays overflow-free.
static inline double rx_est_stream_bps(WebServer* w) {
    double mbps = 0.0;
    if (w) {
        pthread_mutex_lock(&w->stats_lock);
        mbps = w->ts_mbps;
        pthread_mutex_unlock(&w->stats_lock);
    }
    if (mbps > 0.05) return mbps * 1e6;
    double eff = (g_cached_fs_hz > 0L)
        ? rx_eff_fs_hz(g_cached_fs_hz, (w && w->fpga) ? w->fpga->decim3 : 0, (w && w->fpga) ? w->fpga->nb_div : 0)
        : 6857143.0;
    if (eff < 1200000.0) return 500000.0;
    if (eff < 2600000.0) return 1800000.0;
    if (eff < 5000000.0) return 3500000.0;
    return 8000000.0;
}

static inline int rx_stream_sndbuf_bytes(WebServer* w) {
    double bps = rx_est_stream_bps(w);
    // ~250 ms target in kernel; Linux doubles SO_SNDBUF, so pass half.
    int sb = (int)((bps / 8.0) * 0.25 * 0.5);
    if (sb < 16384)  sb = 16384;
    if (sb > 262144) sb = 262144;
    return sb;
}

static inline uint64_t rx_stream_fastfwd_lag(WebServer* w) {
    double bps = rx_est_stream_bps(w);
    uint64_t bytes = (uint64_t)((bps / 8.0) * 0.35);
    bytes = (bytes / 188ULL) * 188ULL;
    if (bytes < 188ULL * 64ULL)  bytes = 188ULL * 64ULL;
    if (bytes > STREAM_FASTFWD_LAG) bytes = STREAM_FASTFWD_LAG;
    return bytes;
}

static inline uint64_t rx_stream_max_lag(WebServer* w) {
    double bps = rx_est_stream_bps(w);
    uint64_t bytes = (uint64_t)((bps / 8.0) * 2.0);
    bytes = (bytes / 188ULL) * 188ULL;
    uint64_t min_cap = 188ULL * 256ULL;
    uint64_t max_cap = (uint64_t)(SHARED_RING_SZ - STREAM_DROP_GUARD);
    if (bytes < min_cap) bytes = min_cap;
    if (bytes > max_cap) bytes = max_cap;
    return bytes;
}

static int send_all_blocking(DvbtConn* c, const void* buf, size_t len) {
    return dvbt_conn_send_all(c, buf, len);
}

static int serve_file(DvbtConn* fd, const char* path, const char* ctype, int keep_alive, const char* cache_ctrl) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        char r404[256];
        int hl = snprintf(r404, sizeof(r404),
                          "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: %s\r\n\r\nNot Found",
                          keep_alive ? "keep-alive" : "close");
        if (hl <= 0 || (size_t)hl >= sizeof(r404)) return -1;
        return send_all_blocking(fd, r404, (size_t)hl);
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz < 0) sz = 0;
    fseek(f, 0, SEEK_SET);
    char hdr[512];
    int hlen = snprintf(hdr, sizeof(hdr),
                        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %ld\r\n"
                        "X-Content-Type-Options: nosniff\r\nX-Frame-Options: SAMEORIGIN\r\nReferrer-Policy: no-referrer\r\n"
                        "Cache-Control: %s\r\nConnection: %s\r\n%s\r\n",
                        ctype, sz,
                        cache_ctrl ? cache_ctrl : "no-cache",
                        keep_alive ? "keep-alive" : "close",
                        keep_alive ? "Keep-Alive: timeout=15, max=200\r\n" : "");
    if (hlen <= 0 || (size_t)hlen >= sizeof(hdr) || send_all_blocking(fd, hdr, (size_t)hlen) != 0) { fclose(f); return -1; }
    uint8_t buf[32768];
    size_t n;
    int rc = 0;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        if (send_all_blocking(fd, buf, n) != 0) { rc = -1; break; }
    }
    fclose(f);
    return rc;
}

static void sysfs_cache_invalidate(WebServer* w) {
    pthread_mutex_lock(&w->sysfs_lock);
    w->sysfs_last_ts = 0.0;
    pthread_mutex_unlock(&w->sysfs_lock);
}

// ============================================================================
// Broadcast-style Keyed-AGC Gain Hold for Analog NTSC AM-VSB
// ============================================================================
// AD9363A slow_attack AGC reacts to the +3.5 dB VBI-to-active-video power step
// on AM-VSB signals, producing a 1 dB gain-step shadow around active row 15.
// Once AM-VSB locks HSYNC + VSYNC and AGC has settled (>=0.8 s), freeze RX gain
// at its current value (pure RX SPI register write — zero TX/clock/BW touch!),
// and automatically release on >8 dB RSSI fade/overload, HSYNC loss, mode exit,
// Auto-NTSC return, or daemon shutdown.
typedef struct {
    int    held;
    int    ch;               // 0 (RX1) or 1 (RX2)
    int    cfg_seq;          // g_cfg_seq snapshot when hold engaged
    char   orig_gmode[32];   // saved AGC mode ("slow_attack", "fast_attack", "hybrid")
    double held_gain_db;
    double held_rssi_db;
    double release_until_ts;
} NtscKeyedAgc;

static volatile int g_ntsc_agc_held = 0;

static void ntsc_keyed_agc_release(NtscKeyedAgc* ka, WebServer* w, const char* reason, int force_restore) {
    if (!ka || !ka->held) return;
    int user_reconf = (g_cfg_seq != ka->cfg_seq);
    if ((force_restore || !user_reconf) && ka->orig_gmode[0] && strcmp(ka->orig_gmode, "manual") != 0) {
        char gm_attr[48], cur_gm[32] = "";
        snprintf(gm_attr, sizeof(gm_attr), "in_voltage%d_gain_control_mode", ka->ch);
        if (sysfs_read_str(gm_attr, cur_gm, sizeof(cur_gm)) == 0 && strcmp(cur_gm, "manual") == 0) {
            (void)sysfs_write_str(gm_attr, ka->orig_gmode);
        }
        if (w) sysfs_cache_invalidate(w);
        fprintf(stderr, "[ntsc] Keyed-AGC hold released (%s) — restored RX%d %s\n",
                reason ? reason : "exit", ka->ch + 1, ka->orig_gmode);
    } else {
        fprintf(stderr, "[ntsc] Keyed-AGC hold cleared (%s, user config applied)\n",
                reason ? reason : "reconf");
    }
    ka->held = 0;
    __atomic_store_n(&g_ntsc_agc_held, 0, __ATOMIC_RELEASE);
}

static void ntsc_keyed_agc_update(NtscKeyedAgc* ka, WebServer* w, int hsync_locked, int vsync_locked,
                                  double now, double entered_ts) {
    if (!ka) return;
    int ch = (g_rf_port == 2) ? 1 : 0;
    char gm_attr[48], g_attr[48], r_attr[48], sbuf[64];

    if (ka->held) {
        if (ch != ka->ch) {
            ntsc_keyed_agc_release(ka, w, "rf-port-change", 1);
            ka->release_until_ts = now + 1.0;
            return;
        }
        snprintf(gm_attr, sizeof(gm_attr), "in_voltage%d_gain_control_mode", ka->ch);
        if (sysfs_read_str(gm_attr, sbuf, sizeof(sbuf)) == 0 && strcmp(sbuf, "manual") != 0) {
            ka->held = 0;
            __atomic_store_n(&g_ntsc_agc_held, 0, __ATOMIC_RELEASE);
            return;
        }
        if (!hsync_locked) {
            ntsc_keyed_agc_release(ka, w, "hsync-lost", 1);
            ka->release_until_ts = now + 1.5;
            return;
        }
        snprintf(r_attr, sizeof(r_attr), "in_voltage%d_rssi", ka->ch);
        if (sysfs_read_str(r_attr, sbuf, sizeof(sbuf)) == 0) {
            double cur_rssi = strtod(sbuf, NULL);
            if (fabs(cur_rssi - ka->held_rssi_db) > 8.0) {
                char why[64];
                snprintf(why, sizeof(why), "rssi-drift %.1f->%.1f dB", ka->held_rssi_db, cur_rssi);
                ntsc_keyed_agc_release(ka, w, why, 1);
                ka->release_until_ts = now + 1.5;
            }
        }
        return;
    }

    if (!hsync_locked || !vsync_locked) return;
    if ((now - entered_ts) < 0.8 || now < ka->release_until_ts) return;

    snprintf(gm_attr, sizeof(gm_attr), "in_voltage%d_gain_control_mode", ch);
    if (sysfs_read_str(gm_attr, sbuf, sizeof(sbuf)) != 0) return;
    if (strcmp(sbuf, "slow_attack") != 0 && strcmp(sbuf, "fast_attack") != 0 && strcmp(sbuf, "hybrid") != 0) {
        return; // already manual (user control) or unknown
    }
    char orig_gm[32];
    snprintf(orig_gm, sizeof(orig_gm), "%.31s", sbuf);

    snprintf(g_attr, sizeof(g_attr), "in_voltage%d_hardwaregain", ch);
    if (sysfs_read_str(g_attr, sbuf, sizeof(sbuf)) != 0) return;
    int igain = (int)llround(strtod(sbuf, NULL));
    if (igain < -3) igain = -3;
    if (igain > 71) igain = 71;

    double cur_rssi = 0.0;
    snprintf(r_attr, sizeof(r_attr), "in_voltage%d_rssi", ch);
    if (sysfs_read_str(r_attr, sbuf, sizeof(sbuf)) == 0) cur_rssi = strtod(sbuf, NULL);

    if (sysfs_write_str(gm_attr, "manual") != 0) return;
    snprintf(sbuf, sizeof(sbuf), "%d", igain);
    (void)sysfs_write_str(g_attr, sbuf);

    ka->held = 1;
    ka->ch = ch;
    ka->cfg_seq = g_cfg_seq;
    snprintf(ka->orig_gmode, sizeof(ka->orig_gmode), "%s", orig_gm);
    ka->held_gain_db = (double)igain;
    ka->held_rssi_db = cur_rssi;
    __atomic_store_n(&g_ntsc_agc_held, 1, __ATOMIC_RELEASE);
    if (w) sysfs_cache_invalidate(w);
    fprintf(stderr, "[ntsc] Keyed-AGC hold engaged @ %d dB (RX%d RSSI -%.1f dB, saved %s)\n",
            igain, ch + 1, cur_rssi, orig_gm);
}

static void sysfs_cache_get(WebServer* w, long long* freq_hz, long* bw_hz, long* fs_hz,
                            char* gmode, size_t gmode_sz, double* gain_db, double* rssi_db,
                            int* net_lock_active) {
    double now = now_sec();
    pthread_mutex_lock(&w->sysfs_lock);
    if (w->sysfs_last_ts == 0.0 || (now - w->sysfs_last_ts) >= 1.0) {
        char sbuf[64];
        long long fhz = g_cached_freq_hz;
        long bhz = g_cached_bw_hz, shz = g_cached_fs_hz;
        double gdb = g_cached_gain_db, rdb = 0.0;
        char gm[32];
        snprintf(gm, sizeof(gm), "%s", g_cached_gmode);

        if (sysfs_read_str("out_altvoltage0_RX_LO_frequency", sbuf, sizeof(sbuf)) == 0) fhz = strtoll(sbuf, NULL, 10);
        if (sysfs_read_str("in_voltage_rf_bandwidth", sbuf, sizeof(sbuf)) == 0) bhz = strtol(sbuf, NULL, 10);
        if (sysfs_read_str("in_voltage_sampling_frequency", sbuf, sizeof(sbuf)) == 0) shz = strtol(sbuf, NULL, 10);
        int rf_port = (g_rf_port == 2) ? 2 : 1;
        char rattr[48];
        snprintf(rattr, sizeof(rattr), "in_voltage%d_gain_control_mode", rf_port - 1);
        if (sysfs_read_str(rattr, sbuf, sizeof(sbuf)) == 0) {
            snprintf(gm, sizeof(gm), "%.31s", sbuf);
        }
        snprintf(rattr, sizeof(rattr), "in_voltage%d_hardwaregain", rf_port - 1);
        if (sysfs_read_str(rattr, sbuf, sizeof(sbuf)) == 0) gdb = strtod(sbuf, NULL);
        snprintf(rattr, sizeof(rattr), "in_voltage%d_rssi", rf_port - 1);
        if (sysfs_read_str(rattr, sbuf, sizeof(sbuf)) == 0) rdb = strtod(sbuf, NULL);

        DvbtNetLock nl;
        dvbt_net_lock_load(&nl);

        w->sys_freq_hz = fhz;
        w->sys_bw_hz = bhz;
        w->sys_fs_hz = shz;
        w->sys_gain_db = gdb;
        w->sys_rssi_db = rdb;
        snprintf(w->sys_gain_mode, sizeof(w->sys_gain_mode), "%s", gm);
        w->sys_net_lock = dvbt_net_lock_is_active(&nl);
        w->sysfs_last_ts = now;
        w->sysfs_reads++;
    }
    *freq_hz = w->sys_freq_hz;
    *bw_hz = w->sys_bw_hz;
    *fs_hz = w->sys_fs_hz;
    *gain_db = w->sys_gain_db;
    *rssi_db = w->sys_rssi_db;
    snprintf(gmode, gmode_sz, "%s", w->sys_gain_mode);
    *net_lock_active = w->sys_net_lock;
    pthread_mutex_unlock(&w->sysfs_lock);
}

static void build_status_json(WebServer* w, char* out, size_t out_sz, int ok_flag, const char* err_msg) {
    long long freq_hz = g_cached_freq_hz;
    long bw_hz = g_cached_bw_hz, fs_hz = g_cached_fs_hz;
    double gain_db = g_cached_gain_db, rssi_db = 0.0;
    char gain_mode[32];
    int net_lock_active = 0;

    sysfs_cache_get(w, &freq_hz, &bw_hz, &fs_hz, gain_mode, sizeof(gain_mode),
                    &gain_db, &rssi_db, &net_lock_active);
    int rf_port = (g_rf_port == 2) ? 2 : 1;
    int rx2_hw_ok = sysfs_has_rx2();
    int port_sel_ok = (w->fpga && w->fpga->regs && w->fpga->chan_sel_ok && rx2_hw_ok) ? 1 : 0;
    int smooth_ok = (w->fpga && w->fpga->regs && w->fpga->smooth_ok) ? 1 : 0;
    // Pre-Viterbi BER over the window since the previous status call (>= 0.5 s), and the
    // QPSK SNR that gives it: BER = Q(sqrt(Es/N0)) -> Es/N0 by bisection on erfc.
    static double pv_ber = -1.0, pv_t_last = 0.0;
    static uint64_t pv_err_last = 0, pv_bits_last = 0, pv_gen_last = 0;
    double cur_pv_ber = -1.0;
    double cpu_tot = -1.0, cpu_main = 0.0, cpu_acs = 0.0, cpu_ber = 0.0, cpu_st2 = 0.0;
    {
        double tnow = now_sec();
        pthread_mutex_lock(&g_pv_mtx);
        uint64_t e = g_pv_err, nb = g_pv_bits, gen = g_pv_gen;
        if (gen != pv_gen_last) {
            pv_ber = -1.0;
            pv_err_last = e;
            pv_bits_last = nb;
            pv_t_last = tnow;
            pv_gen_last = gen;
        } else if (tnow - pv_t_last >= 0.5) {
            uint64_t de = e - pv_err_last, dn = nb - pv_bits_last;
            pv_ber = (dn >= 10000) ? (double)de / (double)dn : -1.0;
            pv_err_last = e; pv_bits_last = nb; pv_t_last = tnow;
        }
        cur_pv_ber = pv_ber;
        cpu_tot  = g_cpu_pct_total;
        cpu_main = g_cpu_pct_main;
        cpu_acs  = g_cpu_pct_acs;
        cpu_ber  = g_cpu_pct_ber;
        cpu_st2  = g_cpu_pct_stage2;
        pthread_mutex_unlock(&g_pv_mtx);
    }
    double soft_mean_snap = 0.0;
    int soft_gain_snap = 8;
    pthread_mutex_lock(&g_soft_mtx);
    soft_mean_snap = g_soft_mean_ema;
    soft_gain_snap = g_soft_gain_q3;
    pthread_mutex_unlock(&g_soft_mtx);
    double snr_est = -99.0;
    if (cur_pv_ber > 1e-7 && cur_pv_ber < 0.45) {
        double lo = -10.0, hi = 30.0;                 // dB
        for (int it = 0; it < 40; ++it) {
            double mid = 0.5 * (lo + hi);
            double ber = 0.5 * erfc(sqrt(pow(10.0, mid / 10.0)) / sqrt(2.0));
            if (ber > cur_pv_ber) lo = mid; else hi = mid;
        }
        snr_est = 0.5 * (lo + hi);
    }
    int smooth_taps = smooth_ok ? pilot_sel_to_taps(w->fpga->sp_smooth) : 1;

    int fpga_present = 0, gi_l = 0, eq_l = 0, agc = 0, icfo = 0, decim3 = 0, nb_div = 0, nb_hb_ok = 0, hw_fec = 0, mer_ok = 0;
    int hw_ts_l = 0;
    char tps_json[768], tps_note[160];
    tps_status_json(w->fpga, tps_json, sizeof(tps_json), tps_note, sizeof(tps_note));
    double fcfo = 0.0, mer_db = -1.0, carrier_hz = 0.0;
    uint32_t dma_w = 0;
    if (w->fpga && w->fpga->regs) {
        fpga_present = 1;
        uint32_t st = w->fpga->regs[REG_STATUS];
        hw_ts_l = (int)((st >> 16) & 1U);
        int32_t cfo = (int32_t)w->fpga->regs[REG_CFO_INC];
        dma_w = w->fpga->regs[REG_DMA_WORDS];
        decim3 = w->fpga->decim3 ? 1 : 0;
        nb_div = w->fpga->nb_div & 3;
        nb_hb_ok = w->fpga->nb_hb_ok ? 1 : 0;
        hw_fec = w->fpga->hw_fec_en ? 1 : 0;
        gi_l = (int)(st & 1U);
        eq_l = (int)((st >> 1) & 1U);
        agc  = (int)((st >> 4) & 0x1FU);
        icfo = (int)((st >> 9) & 0x7FU);
        if (icfo & 0x40) icfo -= 128;
        double eff_fs = rx_eff_fs_hz(fs_hz, decim3, nb_div);
        fcfo = (double)cfo / 4294967296.0 * eff_fs;
        carrier_hz = eff_fs / 2048.0;            // 2K carrier spacing (one integer-CFO bin)
        mer_ok = w->fpga->mer_ok ? 1 : 0;
        // pilot_eq's MER block slices 16/64-QAM itself (CAP_VER[6]): same formula in every mode
        if (eq_l) mer_db = fpga_read_mer(w->fpga);
    }

    pthread_mutex_lock(&w->stats_lock);
    int ts_l      = w->ts_locked;
    uint64_t okp  = w->ok_pkts;
    uint64_t badp = w->bad_pkts;
    uint64_t rsf  = w->rs_fixes;
    double ts_r   = w->ts_mbps;
    double fec_r  = w->fec_mbps;
    int gi_s      = w->gi_sel;
    double cpu_p  = w->proc_cpu_pct;
    int p_used    = w->pipe_slots_used;
    int p_max     = w->pipe_slots_max;
    uint64_t p_st = w->pipe_full_stalls;
    pthread_mutex_unlock(&w->stats_lock);

    int ncli = __atomic_load_n(&w->active_stream_clients, __ATOMIC_RELAXED);
    uint64_t drops_tot = __atomic_load_n(&w->stream_drops_total, __ATOMIC_RELAXED);

    // ---- Receiver summary for the app: decoder, capabilities, locks, cfo_hz, ts_bitrate_bps ----
    const FpgaCtrl* fc = w->fpga;
    int tps_ok_cap = (fc && fc->tps_ok) ? 1 : 0;
    int tps_lock = 0, tps_applied = 0;
    {
        double tnow = now_sec();
        pthread_mutex_lock(&g_tps.mtx);
        tps_lock = g_tps.last.valid && (tnow - g_tps.t_valid) <= tps_expire_s() && g_tps.stable >= TPS_STABLE_FRAMES;
        tps_applied = g_tps.applied;
        pthread_mutex_unlock(&g_tps.mtx);
    }
    static double agc_gain_last = -1000.0, agc_t_change = 0.0;
    int agc_l;
    {
        double tnow = now_sec();
        if (fabs(gain_db - agc_gain_last) > 0.5) { agc_gain_last = gain_db; agc_t_change = tnow; }
        agc_l = (strcmp(gain_mode, "manual") == 0) || (tnow - agc_t_change >= 1.0);
    }
    int fec_l = hw_fec ? hw_ts_l : ts_l;     // HW: Viterbi / sync / RS frame lock (STATUS[16])
    const char* stage = "none";
    if (agc_l) { stage = "agc";
        if (gi_l) { stage = "gi";
            if (eq_l) { stage = "eq";
                if (tps_lock || !tps_ok_cap) { stage = tps_ok_cap ? "tps" : "eq";
                    if (fec_l) { stage = "fec";
                        if (ts_l) stage = "ts"; } } } } }
    char locks_json[256];
    snprintf(locks_json, sizeof(locks_json),
             "{\"agc\":%s,\"gi\":%s,\"tps\":%s,\"eq\":%s,\"fec\":%s,\"ts\":%s,\"stage\":\"%s\"}",
             agc_l ? "true" : "false", gi_l ? "true" : "false", tps_lock ? "true" : "false",
             eq_l ? "true" : "false", fec_l ? "true" : "false", ts_l ? "true" : "false", stage);

    int all_rates = g_fec_all_rates;
    const char* rate_src = tps_applied ? "tps" : (fc && fc->fec_auto) ? "search" : "fixed";
    char decoder_json[384];
    snprintf(decoder_json, sizeof(decoder_json),
             "{\"modulation\":\"%s\",\"code_rate\":\"%s\",\"guard_interval\":\"%s\",\"mode\":\"2K\","
             "\"hierarchy\":\"none\",\"bandwidth_hz\":%ld,\"freq_hz\":%lld,\"follow_tps\":%s,"
             "\"code_rate_source\":\"%s\",\"code_rate_search\":%s,\"gi_search\":%s,\"hw_fec\":%s}",
             dvbt_tps_const_str(g_fec_qam ? g_constel : 0), fec_rate_text(), dvbt_tps_gi_str(gi_s), bw_hz, freq_hz, tps_ok_cap ? "true" : "false",
             rate_src, (fc && fc->fec_auto) ? "true" : "false",
             (tps_ok_cap && hw_fec) ? "true" : "false", hw_fec ? "true" : "false");

    char caps_json[384];
    snprintf(caps_json, sizeof(caps_json),
             "{\"modulations\":[%s],\"code_rates\":[%s],"
             "\"guard_intervals\":[\"1/32\",\"1/16\",\"1/8\",\"1/4\"],\"fft_modes\":[\"2K\"],"
             "\"hierarchical\":false,\"bandwidths_mhz\":[2,4,6,7,8],"
             "\"hw_fec\":%s,\"tps\":%s,\"mer\":%s}",
             g_fec_qam ? "\"QPSK\",\"16-QAM\",\"64-QAM\"" : "\"QPSK\"",
             all_rates ? "\"1/2\",\"2/3\",\"3/4\",\"5/6\",\"7/8\"" : "\"1/2\",\"2/3\"",
             (fc && fc->hw_fec_ok) ? "true" : "false", tps_ok_cap ? "true" : "false", mer_ok ? "true" : "false");

    double cfo_hz = (fpga_present && eq_l) ? (double)icfo * carrier_hz + fcfo : 0.0;
    char dev_name[DVBT_DEVNAME_MAX + 1];
    dvbt_device_name(dev_name, sizeof(dev_name));
    long long ts_bps = ts_l ? llround(ts_r * 1e6) : 0;

#ifdef __ARM_NEON
    const char* arch = hw_fec ? "FPGA-HW-FEC" : "ARM-NEON-DualCore";
#else
    const char* arch = hw_fec ? "FPGA-HW-FEC" : "Scalar-DualCore";
#endif

    double eff_fs_out = rx_eff_fs_hz(fs_hz, decim3, nb_div);
    double cur_bw_mhz = eff_fs_out * 7.0 / 8000000.0;

    int cur_rx_mode = __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE);
    int cur_rx_std  = __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE);
    int t2_ok_cap   = (fc && fc->t2_ok) ? 1 : 0;
    T2LiveStat t2s;
    pthread_mutex_lock(&g_t2_stat.mtx);
    t2s = g_t2_stat;
    pthread_mutex_unlock(&g_t2_stat.mtx);
    if (w->fpga && w->fpga->regs && w->fpga->t2_ok) {
        uint32_t p1st = w->fpga->regs[REG_T2_P1_STAT];
        t2s.p1_det = (int)(p1st & 1U);
        t2s.p1_cnt = (p1st >> 16) & 0xFFFFU;
        uint32_t cvec = w->fpga->regs[REG_T2_P1_CFO];
        int16_t cre = (int16_t)(cvec & 0xFFFFU);
        int16_t cim = (int16_t)((cvec >> 16) & 0xFFFFU);
        if (cre != 0 || cim != 0) {
            double eff_fs_t2 = rx_eff_fs_hz(fs_hz, decim3, nb_div);
            t2s.p1_cfo_hz = atan2((double)cim, (double)cre) * eff_fs_t2 / (2.0 * 3.141592653589793 * 542.0);
        }
    }
    if (cur_rx_mode == RX_MODE_DVBT2) {
        if (t2s.l1_locked && t2s.mer_db > 0.0f) mer_db = (double)t2s.mer_db;
        cfo_hz = t2s.p1_cfo_hz;
        int t2_fec_l = (t2s.l1_locked && t2s.fec_ok > 0) ? 1 : 0;
        const char* t2_stage = "none";
        if (agc_l) { t2_stage = "agc";
            if (t2s.p1_det) { t2_stage = "p1";
                if (t2s.l1_locked) { t2_stage = "l1";
                    if (t2_fec_l) { t2_stage = "fec";
                        if (ts_l) t2_stage = "ts"; } } } }
        snprintf(locks_json, sizeof(locks_json),
                 "{\"agc\":%s,\"gi\":%s,\"tps\":%s,\"eq\":%s,\"fec\":%s,\"ts\":%s,\"stage\":\"%s\"}",
                 agc_l ? "true" : "false", t2s.p1_det ? "true" : "false", t2s.l1_locked ? "true" : "false",
                 t2s.l1_locked ? "true" : "false", t2_fec_l ? "true" : "false", ts_l ? "true" : "false", t2_stage);
        snprintf(decoder_json, sizeof(decoder_json),
                 "{\"standard\":\"dvbt2\",\"modulation\":\"%s\",\"code_rate\":\"%s\",\"guard_interval\":\"%s\",\"mode\":\"2K\","
                 "\"pp\":\"PP%u\",\"hierarchy\":\"none\",\"bandwidth_hz\":%ld,\"freq_hz\":%lld,\"follow_tps\":true,"
                 "\"code_rate_source\":\"l1\",\"code_rate_search\":true,\"gi_search\":true,\"hw_fec\":%s}",
                 t2_mod_str(t2s.mod), t2_cod_str(t2s.cod), t2_gi_str(t2s.gi_code),
                 (unsigned)(t2s.pp ? t2s.pp : 7), bw_hz, freq_hz,
                 (w->fpga && w->fpga->t2_hw_fec_ok) ? "true" : "false");
    }

    char dvbt2_json[640];
    snprintf(dvbt2_json, sizeof(dvbt2_json),
             "{\"available\":%s,\"hw_fec\":%s,\"active\":%s,\"p1_det\":%s,\"p1_cnt\":%u,\"p1_cfo_hz\":%.1f,"
             "\"l1_locked\":%s,\"modulation\":\"%s\",\"code_rate\":\"%s\",\"guard_interval\":\"%s\","
             "\"pp\":\"PP%u\",\"l_data\":%u,\"n_fec\":%u,\"mer_db\":%.1f,\"ldpc_iter\":%.1f,"
             "\"frames_ok\":%llu,\"fec_ok\":%llu,\"fec_fail\":%llu,\"bch_fixes\":%llu,\"ts_crc_err\":%llu,"
             "\"l1_pre_ok\":%llu,\"l1_pre_fail\":%llu,\"plp_drops\":%llu}",
             t2_ok_cap ? "true" : "false",
             (w->fpga && w->fpga->t2_hw_fec_ok) ? "true" : "false",
             (cur_rx_mode == RX_MODE_DVBT2) ? "true" : "false",
             t2s.p1_det ? "true" : "false", t2s.p1_cnt, t2s.p1_cfo_hz,
             t2s.l1_locked ? "true" : "false",
             t2_mod_str(t2s.mod), t2_cod_str(t2s.cod), t2_gi_str(t2s.gi_code),
             (unsigned)(t2s.pp ? t2s.pp : 7), (unsigned)t2s.l_data, (unsigned)t2s.n_fec,
             (double)t2s.mer_db, (double)t2s.ldpc_avg_iter,
             (unsigned long long)t2s.frames_ok, (unsigned long long)t2s.fec_ok,
             (unsigned long long)t2s.fec_fail, (unsigned long long)t2s.bch_fixes,
             (unsigned long long)t2s.ts_crc_err,
             (unsigned long long)t2s.l1_pre_ok, (unsigned long long)t2s.l1_pre_fail,
             (unsigned long long)t2s.plp_drops);

    const char* vcodec = ts_l ? ts_probe_video_codec(g_ts_probe.video_type) : "";
    const char* acodec = ts_l ? ts_probe_audio_codec(g_ts_probe.audio_type) : "";
    int vpid = ts_l ? (int)g_ts_probe.video_pid : 0;
    int apid = ts_l ? (int)g_ts_probe.audio_pid : 0;
    int nt_hs = 0, nt_vs = 0, nt_col = 0;
    double nt_fps = 0.0, nt_snr = 0.0;
    uint64_t nt_fr = 0;
    pthread_mutex_lock(&g_ntsc_hub.mtx);
    nt_hs = g_ntsc_hub.hsync_lock;
    nt_vs = g_ntsc_hub.vsync_lock;
    nt_col = g_ntsc_hub.color_lock;
    nt_fps = g_ntsc_hub.fps;
    nt_snr = g_ntsc_hub.snr_db;
    nt_fr = g_ntsc_hub.frames;
    pthread_mutex_unlock(&g_ntsc_hub.mtx);
    int nt_hw = (w->fpga && w->fpga->ntsc_hw_active) ? 1 : 0;
    uint32_t nt_stat = (nt_hw && w->fpga->regs) ? w->fpga->regs[REG_NTSC_AUD_STAT] : 0U;
    int nt_vc = (int)((nt_stat >> 16) & 1U);
    unsigned nt_iq_pk = (unsigned)((nt_stat >> 20) & 0xFFFU);
    ChTapSnapshot ctap;
    fpga_read_ch_tap(w->fpga, &ctap);
    char ntsc_json[480];
    snprintf(ntsc_json, sizeof(ntsc_json),
             "{\"active\":%s,\"auto_active\":%s,\"hw_dsp\":%s,\"hw_dsp_ok\":%s,\"vc_locked\":%s,\"iq_peak\":%u,\"hsync_lock\":%s,\"vsync_lock\":%s,\"color_lock\":%s,"
             "\"fps\":%.1f,\"frames\":%llu,\"snr_db\":%.1f,\"color_en\":%s,\"invert\":%s,\"audio_mhz\":%.1f,\"agc_hold\":%s}",
             (cur_rx_mode == RX_MODE_NTSC_AM || cur_rx_mode == RX_MODE_NTSC_FM) ? "true" : "false",
             __atomic_load_n(&g_ntsc_auto_active, __ATOMIC_ACQUIRE) ? "true" : "false",
             nt_hw ? "true" : "false", (w->fpga && w->fpga->ntsc_hw_ok) ? "true" : "false",
             nt_vc ? "true" : "false", nt_iq_pk,
             nt_hs ? "true" : "false", nt_vs ? "true" : "false", nt_col ? "true" : "false",
             nt_fps, (unsigned long long)nt_fr, nt_snr,
             g_ntsc_color ? "true" : "false", g_ntsc_invert ? "true" : "false", g_ntsc_audio_mhz,
             __atomic_load_n(&g_ntsc_agc_held, __ATOMIC_ACQUIRE) ? "true" : "false");

    snprintf(out, out_sz,
             "{\"ok\":%s,\"error\":\"%s\",\"device_name\":\"%s\",\"arch\":\"%s\",\"dma_mode\":\"%s\",\"net_lock\":%s,"
             "\"rx_mode\":\"%s\",\"rx_standard\":\"%s\",\"active_standard\":\"%s\",\"t2_ok\":%s,"
             "\"hybrid_core\":%s,\"t2_hw_fec\":%s,\"core_version\":\"%s\",\"core_brand\":\"%s\",\"dvbt2\":%s,"
             "\"video_codec\":\"%s\",\"audio_codec\":\"%s\",\"video_pid\":%d,\"audio_pid\":%d,\"ntsc\":%s,"
             "\"repeat_out\":%s,\"repeat_pkts\":%llu,"
             "\"ts_locked\":%s,\"ok_pkts\":%llu,\"bad_pkts\":%llu,\"rs_fixes\":%llu,"
             "\"ts_mbps\":%.3f,\"fec_mbps\":%.2f,\"http_clients\":%d,"
             "\"stream_drops\":%llu,\"proc_cpu_pct\":%.1f,\"pipe_used\":%d,\"pipe_max\":%d,\"pipe_stalls\":%llu,"
             "\"freq_hz\":%lld,\"bw_hz\":%ld,\"bw_mhz\":%.2f,\"bw_auto\":%s,\"fs_hz\":%ld,\"fec_rate\":\"%s\","
             "\"gain_mode\":\"%s\",\"gain_db\":%.2f,\"rssi_db\":%.2f,\"gi_sel\":%d,"
             "\"rf_port\":%d,\"rf_port_select\":%s,\"rx2_hw\":%s,\"pilot_smooth\":%d,\"pilot_smooth_select\":%s,"
             "\"soft_target\":%d,\"soft_gain\":%.3f,\"soft_mean\":%.1f,\"vit_bits\":%d,"
             "\"pre_vit_ber\":%.3e,\"snr_est_db\":%.1f,\"mer_db\":%.1f,\"tps\":%s,\"rx_note\":\"%s\","
             "\"decoder\":%s,\"capabilities\":%s,\"locks\":%s,\"cfo_hz\":%.1f,\"ts_bitrate_bps\":%lld,"
             "\"cpu\":{\"total_pct\":%.0f,\"main_pct\":%.0f,\"viterbi_pct\":%.0f,\"ber_pct\":%.0f,\"stage2_pct\":%.0f,\"ber_every\":%d},"
             "\"fpga\":{\"present\":%s,\"hw_fec\":%s,\"t2_ok\":%s,\"t2_hw_fec\":%s,\"t2_rx\":%s,\"gi_locked\":%s,\"eq_locked\":%s,\"decim3\":%s,\"nb_div\":%d,\"nb_hb_ok\":%s,"
             "\"ch_tap_ok\":%s,\"ch_tilt_db\":%.2f,\"ch_ripple_db\":%.2f,\"ntsc_hw_ok\":%s,"
             "\"icfo_bins\":%d,\"fcfo_hz\":%.2f,\"agc_shift\":%d,\"dma_words\":%u,\"mer\":%s,\"tps\":%s}}",
             ok_flag ? "true" : "false", err_msg ? err_msg : "", dev_name, arch,
             g_rx_direct_dma ? "direct_mmap" : "pipe",
             net_lock_active ? "true" : "false",
             rx_mode_str(cur_rx_mode), rx_std_str(cur_rx_std), rx_mode_str(cur_rx_mode),
             t2_ok_cap ? "true" : "false",
             t2_ok_cap ? "true" : "false",
             (w->fpga && w->fpga->t2_hw_fec_ok) ? "true" : "false",
             (w->fpga && w->fpga->hybrid_v2_ok) ? "2.0" : (t2_ok_cap ? "1.0" : "9.0"),
             (w->fpga && w->fpga->hybrid_v2_ok) ? "Hybrid DVB-T / DVB-T2 Core v2.0" :
             ((w->fpga && w->fpga->t2_hw_fec_ok) ? "Dedicated HW-FEC DVB-T2 Core v1.0" :
              (t2_ok_cap ? "Hybrid DVB-T / DVB-T2 Core v1.0" : "Tezuka DVB-T Core v9")),
             dvbt2_json,
             vcodec, acodec, vpid, apid, ntsc_json,
             g_repeat_out ? "true" : "false", (unsigned long long)g_repeat_pkts,
             ts_l ? "true" : "false",
             (unsigned long long)okp, (unsigned long long)badp, (unsigned long long)rsf,
             ts_r, fec_r, ncli,
             (unsigned long long)drops_tot, cpu_p, p_used, p_max, (unsigned long long)p_st,
             freq_hz, bw_hz, cur_bw_mhz, __atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) ? "true" : "false", fs_hz,
             (cur_rx_mode == RX_MODE_DVBT2 && t2s.l1_locked) ? t2_cod_str(t2s.cod) : fec_rate_text(),
             gain_mode, gain_db, rssi_db, gi_s,
             rf_port, port_sel_ok ? "true" : "false", rx2_hw_ok ? "true" : "false",
             smooth_taps, smooth_ok ? "true" : "false",
             g_soft_target, soft_gain_snap / 8.0, soft_mean_snap, g_vit_bits,
             ts_l ? cur_pv_ber : -1.0, ts_l ? snr_est : -99.0, mer_db, tps_json, tps_note,
             decoder_json, caps_json, locks_json, cfo_hz, ts_bps,
             cpu_tot, cpu_main, cpu_acs, cpu_ber, cpu_st2, g_pv_every,
             fpga_present ? "true" : "false",
             hw_fec ? "true" : "false",
             t2_ok_cap ? "true" : "false",
             (w->fpga && w->fpga->t2_hw_fec_ok) ? "true" : "false",
             (cur_rx_mode == RX_MODE_DVBT2) ? "true" : "false",
             gi_l ? "true" : "false",
             eq_l ? "true" : "false",
             decim3 ? "true" : "false",
             nb_div, nb_hb_ok ? "true" : "false",
             (w->fpga && w->fpga->ch_tap_ok) ? "true" : "false",
             ctap.ok ? ctap.tilt_db : 0.0, ctap.ok ? ctap.ripple_db : 0.0,
             (w->fpga && w->fpga->ntsc_hw_ok) ? "true" : "false",
             icfo, fcfo, agc, dma_w, mer_ok ? "true" : "false",
             tps_ok_cap ? "true" : "false");
}

static void build_metrics_json(WebServer* w, char* out, size_t out_sz) {
    pthread_mutex_lock(&w->stats_lock);
    int ts_l      = w->ts_locked;
    uint64_t okp  = w->ok_pkts;
    uint64_t badp = w->bad_pkts;
    uint64_t rsf  = w->rs_fixes;
    double ts_r   = w->ts_mbps;
    double fec_r  = w->fec_mbps;
    int p_used    = w->pipe_slots_used;
    int p_max     = w->pipe_slots_max;
    int p_cap     = w->pipe_slots_cap;
    uint64_t p_st = w->pipe_full_stalls;
    double vit_r  = w->vit_mbps;
    double st2_r  = w->stage2_mbps;
    double cpu_p  = w->proc_cpu_pct;
    long rss_kb   = w->rss_kb;
    pthread_mutex_unlock(&w->stats_lock);

    pthread_mutex_lock(&w->ring_lock);
    uint64_t wr_abs = w->wr_abs;
    uint64_t lock_wait_us_max = w->stage2_lock_wait_us_max;
    pthread_mutex_unlock(&w->ring_lock);

    pthread_mutex_lock(&w->sysfs_lock);
    uint64_t sysfs_reads = w->sysfs_reads;
    pthread_mutex_unlock(&w->sysfs_lock);

    pthread_mutex_lock(&w->client_lock);
    int ncli = w->active_stream_clients;
    uint64_t max_lag = 0;
    for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
        if (w->clients[i].conn.fd >= 0 && wr_abs >= w->clients[i].rd_abs) {
            uint64_t lag = wr_abs - w->clients[i].rd_abs;
            if (lag > max_lag) max_lag = lag;
        }
    }
    uint64_t bytes_sent = w->stream_bytes_sent;
    uint64_t drops_tot = w->stream_drops_total;
    uint64_t drops_cli = w->stream_drops_clients;
    uint64_t zombies   = w->stream_zombies_reaped;
    pthread_mutex_unlock(&w->client_lock);

    int workers = __atomic_load_n(&w->active_workers, __ATOMIC_RELAXED);
    uint64_t conns = __atomic_load_n(&w->http_conns_total, __ATOMIC_RELAXED);
    uint64_t reqs  = __atomic_load_n(&w->http_reqs_total, __ATOMIC_RELAXED);
    uint64_t ka    = __atomic_load_n(&w->http_keepalive_reuses, __ATOMIC_RELAXED);
    uint64_t r503  = __atomic_load_n(&w->http_503_total, __ATOMIC_RELAXED);

    int hw_fec = (w->fpga && w->fpga->hw_fec_en) ? 1 : 0;

    snprintf(out, out_sz,
             "{\"ok\":true,\"hw_fec\":%s,\"ts_locked\":%s,\"ok_pkts\":%llu,\"bad_pkts\":%llu,\"rs_fixes\":%llu,"
             "\"ts_mbps\":%.3f,\"fec_mbps\":%.2f,\"vit_mbps\":%.2f,\"stage2_mbps\":%.2f,"
             "\"proc_cpu_pct\":%.1f,\"rss_kb\":%ld,"
             "\"pipe_slots_used\":%d,\"pipe_slots_max\":%d,\"pipe_slots_cap\":%d,\"pipe_full_stalls\":%llu,"
             "\"shared_ring_bytes\":%u,\"ring_wr_bytes\":%llu,\"client_max_lag_bytes\":%llu,"
             "\"stage2_lock_wait_us_max\":%llu,"
             "\"http_clients\":%d,\"http_clients_max\":%d,\"http_workers\":%d,"
             "\"http_conns_total\":%llu,\"http_reqs_total\":%llu,\"http_keepalive_reuses\":%llu,\"http_503_total\":%llu,"
             "\"stream_bytes_sent\":%llu,\"stream_drops_total\":%llu,\"stream_drops_clients\":%llu,\"stream_zombies_reaped\":%llu,"
             "\"sysfs_reads\":%llu}",
             hw_fec ? "true" : "false",
             ts_l ? "true" : "false",
             (unsigned long long)okp, (unsigned long long)badp, (unsigned long long)rsf,
             ts_r, fec_r, vit_r, st2_r,
             cpu_p, rss_kb,
             p_used, p_max, p_cap, (unsigned long long)p_st,
             (unsigned)SHARED_RING_SZ, (unsigned long long)wr_abs, (unsigned long long)max_lag,
             (unsigned long long)lock_wait_us_max,
             ncli, MAX_HTTP_CLIENTS, workers,
             (unsigned long long)conns, (unsigned long long)reqs, (unsigned long long)ka, (unsigned long long)r503,
             (unsigned long long)bytes_sent, (unsigned long long)drops_tot, (unsigned long long)drops_cli, (unsigned long long)zombies,
             (unsigned long long)sysfs_reads);
}

static pthread_mutex_t g_rx_cfg_mtx = PTHREAD_MUTEX_INITIALIZER;

static void rx_park_for_reacquire_locked(FpgaCtrl* fpga, int restore_lo) {
    if (!fpga || !fpga->regs || !(fpga->regs[REG_STATUS] & 1U)) return;
    char cur_fbuf[64];
    if (sysfs_read_str("out_altvoltage0_RX_LO_frequency", cur_fbuf, sizeof(cur_fbuf)) != 0) return;
    long long cur_lo = strtoll(cur_fbuf, NULL, 10);
    if (cur_lo < 70000000LL) return;
    long long park_lo = (cur_lo > 5800000000LL) ? (cur_lo - 15000000LL) : (cur_lo + 15000000LL);
    char pbuf[64];
    snprintf(pbuf, sizeof(pbuf), "%lld", park_lo);
    if (sysfs_write_str("out_altvoltage0_RX_LO_frequency", pbuf) == 0) {
        struct timespec ts_poll = {0, 2000000L}; // 2 ms
        for (int tries = 0; tries < 40; ++tries) {
            if (!(fpga->regs[REG_STATUS] & 1U)) break;
            nanosleep(&ts_poll, NULL);
        }
        if (restore_lo) {
            snprintf(pbuf, sizeof(pbuf), "%lld", cur_lo);
            (void)sysfs_write_str("out_altvoltage0_RX_LO_frequency", pbuf);
        }
    }
}

static void rx_park_for_reacquire(FpgaCtrl* fpga, int restore_lo) {
    pthread_mutex_lock(&g_rx_cfg_mtx);
    rx_park_for_reacquire_locked(fpga, restore_lo);
    pthread_mutex_unlock(&g_rx_cfg_mtx);
}

static int tx_lo_is_active(void) {
    char pd[16] = "1";
    if (sysfs_read_str("out_altvoltage1_TX_LO_powerdown", pd, sizeof(pd)) == 0) {
        return (atoi(pd) == 0) ? 1 : 0;
    }
    return 0;
}

static int parse_json_double(const char* body, const char* key, double* val) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(body, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    *val = strtod(p + 1, NULL);
    return 0;
}

static int parse_json_str(const char* body, const char* key, char* out, size_t len) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(body, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p = strchr(p, '"');
    if (!p) return -1;
    p++;
    const char* q = strchr(p, '"');
    if (!q) return -1;
    size_t n = (size_t)(q - p);
    if (n >= len) n = len - 1;
    memcpy(out, p, n);
    out[n] = '\0';
    return 0;
}

static int send_json_resp(DvbtConn* fd, int code, const char* status, const char* body,
                          int keep_alive, int no_store) {
    char out[4096];
    size_t blen = strlen(body);
    int hlen = snprintf(out, sizeof(out),
                        "HTTP/1.1 %d %s\r\nContent-Type: application/json\r\n"
                        "X-Content-Type-Options: nosniff\r\nX-Frame-Options: SAMEORIGIN\r\nReferrer-Policy: no-referrer\r\n"
                        "Access-Control-Allow-Origin: *\r\n"
                        "Content-Length: %zu\r\nCache-Control: %s\r\n"
                        "Connection: %s\r\n%s\r\n",
                        code, status, blen,
                        no_store ? "no-store, no-cache, must-revalidate, private" : "no-cache",
                        keep_alive ? "keep-alive" : "close",
                        keep_alive ? "Keep-Alive: timeout=15, max=200\r\n" : "");
    if (hlen <= 0 || (size_t)hlen >= sizeof(out)) return -1;
    // Coalesce header + JSON body into a single send() to avoid TCP Delayed-ACK stalls!
    if ((size_t)hlen + blen <= sizeof(out)) {
        memcpy(out + hlen, body, blen);
        return send_all_blocking(fd, out, (size_t)hlen + blen);
    }
    if (send_all_blocking(fd, out, (size_t)hlen) != 0) return -1;
    return send_all_blocking(fd, body, blen);
}

static int req_wants_keepalive(const char* req, const char* hdr_end, const char* http_ver) {
    int ka = (strcmp(http_ver, "HTTP/1.1") == 0) ? 1 : 0;
    const char* p = req;
    while (p && p < hdr_end) {
        const char* nl = strstr(p, "\r\n");
        if (!nl || nl > hdr_end) break;
        if (strncasecmp(p, "Connection:", 11) == 0) {
            size_t vlen = (size_t)(nl - (p + 11));
            char val[128];
            if (vlen >= sizeof(val)) vlen = sizeof(val) - 1;
            memcpy(val, p + 11, vlen);
            val[vlen] = '\0';
            if (strcasestr(val, "close")) ka = 0;
            else if (strcasestr(val, "keep-alive")) ka = 1;
        }
        p = nl + 2;
    }
    return ka;
}

typedef struct {
    WebServer* w;
    int        cfd;
    int        is_tls;
} HttpWorkerArg;

static void* http_worker_fn(void* arg) {
    HttpWorkerArg* wa = (HttpWorkerArg*)arg;
    WebServer* w = wa->w;
    int raw_fd = wa->cfd;
    int is_tls = wa->is_tls;
    free(wa);

    int one = 1;
    setsockopt(raw_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    DvbtConn conn_obj;
    DvbtConn* cfd = &conn_obj;
    if (is_tls) {
        if (dvbt_conn_handshake(cfd, &w->tls_srv, raw_fd, 4000) != 0) {
            close(raw_fd);
            __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
            return NULL;
        }
    } else {
        dvbt_conn_init_plain(cfd, raw_fd);
    }

    const size_t req_cap = 16384;
    char* req = (char*)malloc(req_cap);
    if (!req) {
        dvbt_conn_close(cfd);
        __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
        return NULL;
    }

    char peer_ip[48] = "local";
    {
        struct sockaddr_in psa;
        socklen_t psl = sizeof(psa);
        if (getpeername(raw_fd, (struct sockaddr*)&psa, &psl) == 0) {
            inet_ntop(AF_INET, &psa.sin_addr, peer_ip, sizeof(peer_ip));
        }
    }

    size_t buf_len = 0;
    int handed_to_stream = 0;

    for (int req_idx = 0; req_idx < 200 && !g_stop; ++req_idx) {
        struct timeval tv = {req_idx == 0 ? 5 : 15, 0};
        setsockopt(raw_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        struct timeval stv = {5, 0};
        setsockopt(raw_fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));

        const char* hdr_end = NULL;
        size_t content_len = 0;
        size_t req_total = 0;

        for (;;) {
            req[buf_len] = '\0';
            if (!hdr_end) {
                hdr_end = strstr(req, "\r\n\r\n");
                if (hdr_end) {
                    size_t hdr_len = (size_t)((hdr_end + 4) - req);
                    if (hdr_len >= req_cap) { buf_len = 0; hdr_end = NULL; break; }
                    const char* cl = strcasestr(req, "\r\nContent-Length:");
                    if (cl && cl < hdr_end) {
                        const char* p = cl + 17;
                        while (*p == ' ' || *p == '\t') p++;
                        char* ep = NULL;
                        unsigned long v = strtoul(p, &ep, 10);
                        if (ep == p || v > (unsigned long)(req_cap - 1 - hdr_len)) {
                            buf_len = 0; hdr_end = NULL; break;
                        }
                        content_len = (size_t)v;
                    }
                    req_total = hdr_len + content_len;
                }
            }
            if (hdr_end && buf_len >= req_total) break;
            if (buf_len >= req_cap - 1) { hdr_end = NULL; break; }
            ssize_t n = dvbt_conn_recv(cfd, req + buf_len, req_cap - 1 - buf_len);
            if (n <= 0) { hdr_end = NULL; break; }
            buf_len += (size_t)n;
        }
        if (!hdr_end || buf_len < req_total) break;

        char saved_ch = req[req_total];
        req[req_total] = '\0';

        __atomic_fetch_add(&w->http_reqs_total, 1, __ATOMIC_RELAXED);
        if (req_idx > 0) {
            __atomic_fetch_add(&w->http_keepalive_reuses, 1, __ATOMIC_RELAXED);
        }

        char method[16] = {0}, raw_path[256] = {0}, http_ver[16] = "HTTP/1.1", path[256] = {0};
        if (sscanf(req, "%15s %255s %15s", method, raw_path, http_ver) < 2) break;
        snprintf(path, sizeof(path), "%s", raw_path);
        char* qm = strchr(path, '?');
        if (qm) *qm = '\0';
        // Accept optional "/rx" prefix seamlessly so single-port :8089/:8489 Keep-Alive tunnels
        // can reuse one persistent TCP/TLS connection across multiple /rx/api/status polls!
        if (strcmp(path, "/rx") == 0) {
            strcpy(path, "/");
        } else if (strncmp(path, "/rx/", 4) == 0) {
            memmove(path, path + 3, strlen(path + 3) + 1);
        }

        int keep_alive = req_wants_keepalive(req, hdr_end, http_ver);
        int send_rc = 0;

        if (strcmp(method, "GET") == 0 && strcmp(path, "/favicon.ico") == 0) {
            char r204[256];
            int hl = snprintf(r204, sizeof(r204),
                              "HTTP/1.1 204 No Content\r\nCache-Control: public, max-age=86400\r\n"
                              "Content-Length: 0\r\nConnection: %s\r\n\r\n",
                              keep_alive ? "keep-alive" : "close");
            send_rc = (hl > 0 && (size_t)hl < sizeof(r204)) ? send_all_blocking(cfd, r204, (size_t)hl) : -1;
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
            DvbtAuthConfig ac_rx;
            dvbt_auth_load(&ac_rx);
            if (!ac_rx.enabled && dvbt_req_is_remote(req, peer_ip)) {
                static const char lock_html[] =
                    "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
                    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
                    "<title>Tezuka DVB-T — Remote Access Locked</title>"
                    "<style>body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:20px;"
                    "background:#111214;color:#f1f2f4;font-family:system-ui,-apple-system,sans-serif;}"
                    ".box{max-width:440px;background:#1b1d20;border:1px solid #59352a;border-radius:12px;padding:24px;}"
                    "h1{margin:0 0 8px;font-size:1.1rem;}p{margin:0;font-size:.86rem;line-height:1.5;color:#b8bec6;}</style>"
                    "</head><body><div class=\"box\"><h1>Remote Access Locked</h1>"
                    "<p>Password protection is not yet enabled on this LibreSDR. Enable password protection from the local network (LAN) under Operator &rarr; Access Control before exposing this device remotely.</p>"
                    "</div></body></html>";
                char hdr[384];
                int hl = snprintf(hdr, sizeof(hdr),
                                  "HTTP/1.1 403 Forbidden\r\nContent-Type: text/html; charset=utf-8\r\n"
                                  "Cache-Control: no-store, no-cache, must-revalidate, private\r\n"
                                  "Content-Length: %zu\r\nConnection: %s\r\n\r\n",
                                  sizeof(lock_html) - 1, keep_alive ? "keep-alive" : "close");
                send_rc = (hl > 0 && (size_t)hl < sizeof(hdr)) ? send_all_blocking(cfd, hdr, (size_t)hl) : -1;
                if (send_rc == 0) send_rc = send_all_blocking(cfd, lock_html, sizeof(lock_html) - 1);
            } else {
                char fpath[512];
                snprintf(fpath, sizeof(fpath), "%s/index.html", w->web_dir);
                send_rc = serve_file(cfd, fpath, "text/html; charset=utf-8", keep_alive, "no-cache");
            }
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/mpegts.js") == 0) {
            char fpath[512];
            snprintf(fpath, sizeof(fpath), "%s/mpegts.js", w->web_dir);
            struct stat st;
            if (stat(fpath, &st) == 0) {
                send_rc = serve_file(cfd, fpath, "application/javascript", keep_alive, "public, max-age=300");
            } else {
                send_rc = serve_file(cfd, "/root/vendor/mpegts/mpegts.js", "application/javascript", keep_alive, "public, max-age=300");
            }
        } else if (strcmp(method, "GET") == 0 && (strcmp(path, "/h264_1slice_worker.js") == 0 || strcmp(path, "/h264_1slice.js") == 0 || strcmp(path, "/h264_1slice.wasm") == 0 || strcmp(path, "/hevc_enc_worker.js") == 0 || strcmp(path, "/hevc_enc.wasm") == 0 || strcmp(path, "/hevc_dec_worker.js") == 0 || strcmp(path, "/hevc_dec.wasm") == 0 || strcmp(path, "/hevc_rx_player.js") == 0 || strcmp(path, "/mp2_enc.wasm") == 0)) {
            char fpath[512];
            snprintf(fpath, sizeof(fpath), "%s%s", w->web_dir, path);
            const char* ctype = strstr(path, ".wasm") ? "application/wasm" : "application/javascript";
            send_rc = serve_file(cfd, fpath, ctype, keep_alive, "public, max-age=300");
        } else if (strcmp(method, "OPTIONS") == 0) {
            char r204[384];
            int hl = snprintf(r204, sizeof(r204),
                              "HTTP/1.1 204 No Content\r\n"
                              "Access-Control-Allow-Origin: *\r\n"
                              "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                              "Access-Control-Allow-Headers: Content-Type, Authorization\r\n"
                              "Content-Length: 0\r\nConnection: %s\r\n%s\r\n",
                              keep_alive ? "keep-alive" : "close",
                              keep_alive ? "Keep-Alive: timeout=15, max=200\r\n" : "");
            send_rc = (hl > 0 && (size_t)hl < sizeof(r204)) ? send_all_blocking(cfd, r204, (size_t)hl) : -1;
        } else {
            // Enforce shared session auth + RBAC (viewer/maia: status/stream/metrics; operator+: /api/config)
            int req_role = DVBT_ROLE_NONE;
            int auth_en = 0;
            char req_user[32] = {0};
            char client_ip[48] = "local";
            dvbt_auth_client_ip(req, peer_ip, client_ip);

            if (!dvbt_auth_check_request_role_ex(req, raw_path, peer_ip, &auth_en, req_user, sizeof(req_user), &req_role)) {
                if (!auth_en) {
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"remote_locked\":true,\"error\":\"Remote access is locked until password protection is enabled from the local network (LAN).\"}",
                                             keep_alive, 1);
                } else {
                    send_rc = send_json_resp(cfd, 401, "Unauthorized",
                                             "{\"ok\":false,\"auth_required\":true,\"error\":\"Authentication required\"}",
                                             keep_alive, 1);
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/status") == 0) {
                char jbuf[8192];
                build_status_json(w, jbuf, sizeof(jbuf), 1, "");
                send_rc = send_json_resp(cfd, 200, "OK", jbuf, keep_alive, 0);
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/rx/channel") == 0) {
                ChTapSnapshot ctap;
                fpga_read_ch_tap(w->fpga, &ctap);
                char jbuf[4096];
                int pos = snprintf(jbuf, sizeof(jbuf),
                    "{\"ok\":true,\"available\":%s,\"valid\":%s,\"is_t2\":%s,\"seq\":%u,\"nbins\":%d,"
                    "\"freq_mhz\":%.3f,\"bw_mhz\":%.3f,\"tilt_db\":%.2f,\"ripple_db\":%.2f,"
                    "\"min_mer_db\":%.1f,\"max_mer_db\":%.1f,\"rel_db\":[",
                    (w->fpga && w->fpga->ch_tap_ok) ? "true" : "false",
                    ctap.ok ? "true" : "false", ctap.is_t2 ? "true" : "false",
                    (unsigned)ctap.seq, ctap.nbins,
                    (double)g_cached_freq_hz / 1e6,
                    rx_eff_fs_hz(g_cached_fs_hz, w->fpga ? w->fpga->decim3 : 0, w->fpga ? w->fpga->nb_div : 0) * 7.0 / 8e6,
                    ctap.tilt_db, ctap.ripple_db, ctap.min_mer_db, ctap.max_mer_db);
                for (int b = 0; b < 54 && pos < (int)sizeof(jbuf) - 128; ++b) {
                    pos += snprintf(jbuf + pos, sizeof(jbuf) - (size_t)pos, "%s%.2f", b ? "," : "", ctap.rel_db[b]);
                }
                pos += snprintf(jbuf + pos, sizeof(jbuf) - (size_t)pos, "],\"mer_db\":[");
                for (int b = 0; b < 54 && pos < (int)sizeof(jbuf) - 32; ++b) {
                    pos += snprintf(jbuf + pos, sizeof(jbuf) - (size_t)pos, "%s%.1f", b ? "," : "", ctap.mer_db[b]);
                }
                snprintf(jbuf + pos, sizeof(jbuf) - (size_t)pos, "]}");
                send_rc = send_json_resp(cfd, 200, "OK", jbuf, keep_alive, 0);
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/metrics") == 0) {
                if (!dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "METRICS_BLOCKED", "Admin role required for /api/metrics");
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"error\":\"Admin role required for metrics\"}",
                                             keep_alive, 1);
                } else {
                    char jbuf[1536];
                    build_metrics_json(w, jbuf, sizeof(jbuf));
                    send_rc = send_json_resp(cfd, 200, "OK", jbuf, keep_alive, 0);
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/config") == 0) {
                if (!dvbt_origin_allowed(req)) {
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"error\":\"Cross-origin request rejected\"}",
                                             keep_alive, 1);
                } else {
                DvbtNetLock nl;
                dvbt_net_lock_load(&nl);
                int net_locked = dvbt_net_lock_is_active(&nl);
                if (!dvbt_role_can_tx(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "RX_TUNE_BLOCKED", "Insufficient role for RX tune");
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"error\":\"Operator or Admin role required to tune RX\"}",
                                             keep_alive, 1);
                } else if (net_locked && !dvbt_role_is_admin(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "RX_TUNE_BLOCKED", "Net-time RX frequency lock active");
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"net_lock\":true,\"error\":\"RX frequency changes are restricted to admins during net times.\"}",
                                             keep_alive, 1);
                } else {
                    const char* body = hdr_end + 4;
                    // gi_sel and fec_rate are optional: the receiver finds both itself (GI search, code-rate
                    // search, TPS). Without gi_sel it starts from the guard interval it has now.
                    double freq_mhz = 0.0, bw_d = 6.0, gi_d = -1.0, gain_d = 50.0;
                    char gmode[32] = "slow_attack";
                    char fec_str[16] = "";
                    char mode_str[24] = "";
                    char std_str[24] = "";
                    int has_freq = (parse_json_double(body, "freq_mhz", &freq_mhz) == 0);
                    int has_bw = (parse_json_double(body, "bw_mhz", &bw_d) == 0);
                    char bw_str[16] = "";
                    int bw_str_auto = (parse_json_str(body, "bw_mhz", bw_str, sizeof(bw_str)) == 0 && strcmp(bw_str, "auto") == 0);
                    int want_bw_auto = __atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE);
                    if (bw_str_auto || (has_bw && bw_d <= 0.01) ||
                        strstr(body, "\"bw_auto\":true") || strstr(body, "\"bw_auto\": true")) {
                        want_bw_auto = 1;
                        if (bw_str_auto || (has_bw && bw_d <= 0.01)) has_bw = 0;
                    } else if (strstr(body, "\"bw_auto\":false") || strstr(body, "\"bw_auto\": false")) {
                        want_bw_auto = 0;
                    } else if (has_bw) {
                        // Auto-BW scanning applies to standard 2 MHz / 6 MHz presets;
                        // explicit narrowband (0.25..1.7 MHz) and wideband (3, 4, 5, 7, 8 MHz) stay manual
                        // so Auto-BW never wanders off an explicit narrowband channel.
                        want_bw_auto = (fabs(bw_d - 2.0) < 0.05 || fabs(bw_d - 6.0) < 0.05) ? 1 : 0;
                    }
                    if (!has_bw) {
                        long long cur_fq = 0; int cur_bw = 0;
                        rx_cur_tuning(&cur_fq, &cur_bw);
                        if (cur_bw > 0) bw_d = (double)cur_bw;
                    }
                    (void)parse_json_double(body, "gi_sel", &gi_d);
                    (void)parse_json_double(body, "gain_db", &gain_d);
                    (void)parse_json_str(body, "gain_mode", gmode, sizeof(gmode));
                    int want_mode = __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE);
                    int want_std  = __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE);
                    int has_std = (parse_json_str(body, "rx_standard", std_str, sizeof(std_str)) == 0);
                    int has_mode = (parse_json_str(body, "rx_mode", mode_str, sizeof(mode_str)) == 0);
                    if (has_std) {
                        if (strcmp(std_str, "dvbt2") == 0) { want_std = 2; want_mode = RX_MODE_DVBT2; }
                        else if (strcmp(std_str, "dvbt") == 0) { want_std = 1; want_mode = RX_MODE_DVBT; }
                        else {
                            want_std = 0;
                            // On frequency/BW retune in Auto mode, start cleanly in DVB-T (always-on P1 auto-switches to T2 in ~0.3s)
                            if (has_freq || has_bw || want_mode != RX_MODE_DVBT2) want_mode = RX_MODE_DVBT;
                        }
                    }
                    if (has_mode) {
                        if (strcmp(mode_str, "ntsc_am") == 0) want_mode = RX_MODE_NTSC_AM;
                        else if (strcmp(mode_str, "ntsc_fm") == 0) want_mode = RX_MODE_NTSC_FM;
                        else if (strcmp(mode_str, "dvbt2") == 0) { want_std = 2; want_mode = RX_MODE_DVBT2; }
                        else if (strcmp(mode_str, "auto") == 0) { want_std = 0; want_mode = RX_MODE_DVBT; }
                        else {
                            if (!has_std) want_std = 1;
                            want_mode = (want_std == 2) ? RX_MODE_DVBT2 : RX_MODE_DVBT;
                        }
                    } else if (!has_std && want_mode != RX_MODE_NTSC_AM && want_mode != RX_MODE_NTSC_FM) {
                        want_mode = (want_std == 2) ? RX_MODE_DVBT2 : RX_MODE_DVBT;
                    }
                    if (w->fpga && w->fpga->t2_hw_fec_ok && !w->fpga->hybrid_v2_ok && want_mode == RX_MODE_DVBT) {
                        want_std  = 2;
                        want_mode = RX_MODE_DVBT2;
                    }
                    int is_ntsc_req = (want_mode == RX_MODE_NTSC_AM || want_mode == RX_MODE_NTSC_FM);
                    if (has_freq && (!isfinite(freq_mhz) || freq_mhz < 70.0 || freq_mhz > 6000.0)) {
                        send_rc = send_json_resp(cfd, 400, "Bad Request",
                                                 "{\"ok\":false,\"error\":\"Invalid RX frequency (must be 70..6000 MHz).\"}",
                                                 keep_alive, 1);
                    } else if (want_mode == RX_MODE_DVBT2 && !(w->fpga && w->fpga->t2_ok)) {
                        send_rc = send_json_resp(cfd, 409, "Conflict",
                                                 "{\"ok\":false,\"error\":\"Active FPGA core does not support DVB-T2 RX (hot-swap to Hybrid DVB-T / DVB-T2 Core v1.0 in Admin -> FPGA Core Manager).\"}",
                                                 keep_alive, 1);
                    } else {
                    if (!isfinite(bw_d) || bw_d < 0.2 || bw_d > 16.0) bw_d = 6.0;
                    if (gi_d >= 0.0 && (!isfinite(gi_d) || gi_d > 6.0)) gi_d = 0.0;
                    if (!isfinite(gain_d)) gain_d = 50.0;
                    if (gain_d < -3.0) gain_d = -3.0;
                    if (gain_d > 71.0) gain_d = 71.0;
                    if (strcmp(gmode, "slow_attack") != 0 && strcmp(gmode, "fast_attack") != 0 &&
                        strcmp(gmode, "manual") != 0 && strcmp(gmode, "hybrid") != 0) {
                        snprintf(gmode, sizeof(gmode), "slow_attack");
                    }
                    int rx_clk_matches_live = 0;
                    if (!is_ntsc_req && tx_lo_is_active()) {
                        char fsbuf[32];
                        if (sysfs_read_str("in_voltage_sampling_frequency", fsbuf, sizeof(fsbuf)) == 0) {
                            long live_fs = strtol(fsbuf, NULL, 10);
                            int d3 = rx_bw_uses_decim3(bw_d);
                            long req_fs = dvbt_bw_target_fs_hz_nb(bw_d, d3, __atomic_load_n(&g_rx_nb_hb_ok, __ATOMIC_ACQUIRE));
                            if (labs(live_fs - req_fs) <= 100L) rx_clk_matches_live = 1;
                        }
                    }
                    if ((is_ntsc_req || (!want_bw_auto && !rx_bw_is_duplex(bw_d) && !rx_clk_matches_live)) && tx_lo_is_active()) {
                        send_rc = send_json_resp(cfd, 409, "Conflict",
                                                 "{\"ok\":false,\"error\":\"Stop active DVB-T/T2 TX before switching to Analog NTSC or non-duplex RX bandwidth (shared AD9363A clock).\"}",
                                                 keep_alive, 1);
                    } else {
                        pthread_mutex_lock(&g_rx_cfg_mtx);
                        __atomic_store_n(&g_ntsc_auto_active, 0, __ATOMIC_RELEASE);
                        __atomic_store_n(&g_rx_std_mode, want_std, __ATOMIC_RELEASE);
                        __atomic_store_n(&g_bw_auto, is_ntsc_req ? 0 : want_bw_auto, __ATOMIC_RELEASE);
                        if (strstr(body, "\"ntsc_color\":true") || strstr(body, "\"ntsc_color\": true")) g_ntsc_color = 1;
                        else if (strstr(body, "\"ntsc_color\":false") || strstr(body, "\"ntsc_color\": false")) g_ntsc_color = 0;
                        if (strstr(body, "\"ntsc_invert\":true") || strstr(body, "\"ntsc_invert\": true")) g_ntsc_invert = 1;
                        else if (strstr(body, "\"ntsc_invert\":false") || strstr(body, "\"ntsc_invert\": false")) g_ntsc_invert = 0;
                        double aud_d = -1.0;
                        if (parse_json_double(body, "ntsc_audio_mhz", &aud_d) == 0 && isfinite(aud_d) && aud_d >= 0.0 && aud_d <= 7.0) {
                            g_ntsc_audio_mhz = aud_d;
                        }
                        if (parse_json_str(body, "fec_rate", fec_str, sizeof(fec_str)) == 0) {
                            g_fec_rate_23 = (strcmp(fec_str, "2/3") == 0) ? 1 : 0;
                        }
                        double port_d = 0.0;
                        int rf_port_changed = 0;
                        if (parse_json_double(body, "rf_port", &port_d) == 0 && (port_d == 1.0 || port_d == 2.0)) {
                            int want2 = (port_d == 2.0) ? 1 : 0;
                            if (want2 && !(w->fpga && w->fpga->chan_sel_ok && sysfs_has_rx2())) want2 = 0; // old bitstream or 1r1t: stay on RX1
                            int new_port = want2 ? 2 : 1;
                            if (new_port != g_rf_port) {
                                rf_port_changed = 1;
                                __atomic_store_n(&g_rx_port_switched, 1, __ATOMIC_RELEASE);
                            }
                            g_rf_port = new_port;
                            if (w->fpga) w->fpga->chan2 = want2;
                        }
                        double taps_d = 0.0;
                        if (parse_json_double(body, "pilot_smooth", &taps_d) == 0 && isfinite(taps_d)) {
                            int taps = (int)taps_d;
                            if (taps == 0) taps = 1; // accept 0 or 1 for "off"
                            if (taps == 1 || taps == 3 || taps == 5 || taps == 7) {
                                g_pilot_taps = taps;
                                if (w->fpga && w->fpga->smooth_ok) w->fpga->sp_smooth = pilot_taps_to_sel(taps);
                            }
                        }
                        double vb_d = 0.0;
                        if (parse_json_double(body, "vit_bits", &vb_d) == 0 && (vb_d == 3.0 || vb_d == 4.0)) {
                            g_vit_bits = (int)vb_d;
                        }
                        double soft_d = 0.0;
                        if (parse_json_double(body, "soft_target", &soft_d) == 0 && isfinite(soft_d) && soft_d >= 0.0 && soft_d <= 255.0) {
                            g_soft_target = (int)soft_d;
                            pthread_mutex_lock(&g_soft_mtx);
                            g_soft_mean_ema = 0.0;   // re-measure from the next chunk
                            pthread_mutex_unlock(&g_soft_mtx);
                        }
                        int rc = 0;
                        if (is_ntsc_req) {
                            // Analog NTSC AM-VSB / FM-ATV mode: park FPGA into raw IQ bypass and tune AD9363A
                            ts_probe_reset(&g_ts_probe);
                            if (w->fpga) w->fpga->t2_rx_en = 0;
                            if (w->fpga && w->fpga->regs) w->fpga->regs[REG_CTRL] = 0U;
                            rc = ad9361_configure_ntsc(has_freq ? freq_mhz : 0.0, want_mode, gmode, (int)gain_d);
                            __atomic_store_n(&g_rx_mode, want_mode, __ATOMIC_RELEASE);
                            __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                            ntsc_hub_wake_all();
                        } else if (want_mode == RX_MODE_DVBT2) {
                            int decim3 = rx_bw_uses_decim3(bw_d);
                            int nb_div = decim3 ? dvbt_nb_div_for_bw(bw_d, w->fpga ? w->fpga->nb_hb_ok : 0) : 0;
                            int t2_gi = (gi_d >= 0.0 && gi_d <= 6.0) ? (int)gi_d : (w->fpga ? w->fpga->t2_gi_sel : 0);
                            ts_probe_reset(&g_ts_probe);
                            rx_park_for_reacquire_locked(w->fpga, 0);
                            rc = ad9361_configure(has_freq ? freq_mhz : 0.0, bw_d, gmode, (int)gain_d);
                            if (w->fpga && w->fpga->regs) {
                                w->fpga->t2_rx_en = 1;
                                w->fpga->t2_gi_sel = t2_gi;
                                fpga_apply_ctrl_nb(w->fpga, w->fpga->gi_sel, decim3, nb_div);
                            }
                            __atomic_store_n(&g_rx_mode, RX_MODE_DVBT2, __ATOMIC_RELEASE);
                            __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                            ntsc_hub_wake_all();
                        } else {
                            int prev_mode = __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE);
                            if (w->fpga) w->fpga->t2_rx_en = 0;
                            __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                            if (prev_mode != RX_MODE_DVBT) {
                                __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                                ntsc_hub_wake_all();
                            }
                            long long prev_freq_hz = g_cached_freq_hz;
                            long long tune_hz = has_freq ? llround(freq_mhz * 1e6) : g_cached_freq_hz;
                            int freq_changed = (has_freq && prev_freq_hz > 0 && llabs(tune_hz - prev_freq_hz) > RX_LAST_FREQ_TOL);
                            // On a new frequency or RX port switch without explicit GI, start cleanly at GI 1/32
                            // instead of inheriting a mid-scan GI (e.g. 1/8 or 1/4) from the previous channel/port.
                            int gi_sel = (gi_d < 0.0) ? ((freq_changed || rf_port_changed) ? 0 : (w->gi_sel & 3)) : (((int)gi_d) & 3);
                            if (want_bw_auto && !has_bw && (freq_changed || rf_port_changed)) {
                                bw_d = (tune_hz >= 900000000LL) ? 6.0 : 2.0;
                            }
                            int decim3 = rx_bw_uses_decim3(bw_d);
                            // Same channel as the last good lock: start from its BW (if auto-BW), GI, modulation, and code rate
                            RxLastLock last = {0};
                            int bw_i = want_bw_auto ? 0 : (int)llround(bw_d);
                            int use_last = rx_last_for(tune_hz, bw_i, &last);
                            if (use_last) {
                                gi_sel = last.gi;
                                if (want_bw_auto && rx_bw_is_duplex((double)last.bw_mhz) && !has_bw) {
                                    bw_d = (double)last.bw_mhz;
                                    decim3 = rx_bw_uses_decim3(bw_d);
                                }
                            }
                            pthread_mutex_lock(&w->stats_lock);
                            w->gi_sel = gi_sel;
                            pthread_mutex_unlock(&w->stats_lock);

                            ts_probe_reset(&g_ts_probe);
                            rx_park_for_reacquire_locked(w->fpga, 0);
                            rc = ad9361_configure(has_freq ? freq_mhz : 0.0, bw_d, gmode, (int)gain_d);
                            tps_reset();
                            if (use_last) {
                                rx_last_rate_hint(&last);
                                fprintf(stderr, "[last] tuned to the saved channel: starting with %d MHz, GI %d, code %d, %s\n",
                                        last.bw_mhz, last.gi, last.code, dvbt_tps_const_str(g_constel));
                            } else {
                                // Fresh channel: reset modulation & TPS code-rate override so TPS/FEC auto-detect cleanly
                                g_constel = 0;
                                g_fec_code_tps = -1;
                            }
                            if (w->fpga && w->fpga->regs) {
                                int nb_div = decim3 ? dvbt_nb_div_for_bw(bw_d, w->fpga->nb_hb_ok) : 0;
                                w->fpga->fec_auto = w->fpga->fec_auto_default;   // new channel: TPS starts over
                                fpga_apply_ctrl_nb(w->fpga, gi_sel, decim3, nb_div);
                            }
                            g_gi_search_restart = 1;
                        }
                        sysfs_cache_invalidate(w);
                        pthread_mutex_lock(&g_pv_mtx);
                        g_pv_gen++;
                        pthread_mutex_unlock(&g_pv_mtx);
                        g_cfg_seq++;
                        pthread_mutex_unlock(&g_rx_cfg_mtx);
                        {
                            char dt[128];
                            double disp_mhz = has_freq ? freq_mhz : ((double)g_cached_freq_hz / 1e6);
                            snprintf(dt, sizeof(dt), "Tuned %.3f MHz (mode %s, BW %.2f MHz, FEC %s)",
                                     disp_mhz, rx_mode_str(want_mode), bw_d, fec_rate_text());
                            dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "RX_TUNE", dt);
                        }
                        char jbuf[8192];
                        build_status_json(w, jbuf, sizeof(jbuf), rc == 0, rc == 0 ? "" : "AD9361 sysfs unavailable (offline host?)");
                        send_rc = send_json_resp(cfd, 200, "OK", jbuf, keep_alive, 0);
                    }
                    }
                }
                }
            } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/repeat") == 0) {
                if (!dvbt_origin_allowed(req)) {
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"error\":\"Cross-origin request rejected\"}",
                                             keep_alive, 1);
                } else if (!dvbt_role_can_tx(req_role)) {
                    dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), "RX_REPEAT_BLOCKED", "Insufficient role for the repeater feed");
                    send_rc = send_json_resp(cfd, 403, "Forbidden",
                                             "{\"ok\":false,\"error\":\"Operator or Admin role required to repeat\"}",
                                             keep_alive, 1);
                } else {
                    const char* body = hdr_end + 4;
                    double en_d = -1.0;
                    int want = -1;
                    if (strstr(body, "\"enabled\":true") || strstr(body, "\"enabled\": true")) want = 1;
                    else if (strstr(body, "\"enabled\":false") || strstr(body, "\"enabled\": false")) want = 0;
                    else if (parse_json_double(body, "enabled", &en_d) == 0) want = (en_d != 0.0);
                    if (want < 0) {
                        send_rc = send_json_resp(cfd, 400, "Bad Request",
                                                 "{\"ok\":false,\"error\":\"Send {\\\"enabled\\\":true} or {\\\"enabled\\\":false}.\"}",
                                                 keep_alive, 1);
                    } else if (want && repeat_open() != 0) {
                        send_rc = send_json_resp(cfd, 500, "Internal Server Error",
                                                 "{\"ok\":false,\"error\":\"Cannot open the repeater UDP socket\"}",
                                                 keep_alive, 1);
                    } else {
                        if (want != g_repeat_out) {
                            g_repeat_out = want;
                            dvbt_access_log(client_ip, req_user, dvbt_role_to_str(req_role), want ? "RX_REPEAT_ON" : "RX_REPEAT_OFF",
                                            want ? "Repeater feed to TX udp :5000 on" : "Repeater feed off");
                            fprintf(stderr, "[repeat] feed to 127.0.0.1:%d %s\n", REPEAT_UDP_PORT, want ? "on" : "off");
                        }
                        char jbuf[128];
                        snprintf(jbuf, sizeof(jbuf), "{\"ok\":true,\"repeat_out\":%s,\"repeat_pkts\":%llu}",
                                 g_repeat_out ? "true" : "false", (unsigned long long)g_repeat_pkts);
                        send_rc = send_json_resp(cfd, 200, "OK", jbuf, keep_alive, 0);
                    }
                }
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/stream.ts") == 0) {
                int have_room = (__atomic_load_n(&w->active_stream_clients, __ATOMIC_RELAXED) < MAX_HTTP_CLIENTS);
                if (!have_room) {
                    __atomic_fetch_add(&w->http_503_total, 1, __ATOMIC_RELAXED);
                    const char* r503 = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 17\r\nConnection: close\r\n\r\nToo many viewers\n";
                    send_all_blocking(cfd, r503, strlen(r503));
                    break;
                }
                // Send 200 OK stream header COMPLETELY UNLOCKED before joining broadcaster!
                const char* hdr =
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: video/mp2t\r\n"
                    "Cache-Control: no-cache, no-store, no-transform\r\n"
                    "X-Accel-Buffering: no\r\n"
                    "X-Content-Type-Options: nosniff\r\n"
                    "Access-Control-Allow-Origin: *\r\n"
                    "Connection: close\r\n\r\n";
                if (send_all_blocking(cfd, hdr, strlen(hdr)) != 0) break;

                int sndbuf = rx_stream_sndbuf_bytes(w);
                setsockopt(raw_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
                struct timeval tv0 = {0, 0};
                setsockopt(raw_fd, SOL_SOCKET, SO_RCVTIMEO, &tv0, sizeof(tv0));
                setsockopt(raw_fd, SOL_SOCKET, SO_SNDTIMEO, &tv0, sizeof(tv0));
                int flags = fcntl(raw_fd, F_GETFL, 0);
                fcntl(raw_fd, F_SETFL, flags | O_NONBLOCK);

                uint64_t live_wr = __atomic_load_n(&w->wr_abs, __ATOMIC_ACQUIRE);
                pthread_mutex_lock(&w->client_lock);
                int slot = -1;
                for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
                    if (w->clients[i].conn.fd < 0) { slot = i; break; }
                }
                if (slot >= 0) {
                    w->clients[slot].conn             = conn_obj;
                    w->clients[slot].rd_abs           = live_wr;
                    w->clients[slot].bytes_sent       = 0;
                    w->clients[slot].dropped_pkts     = 0;
                    w->clients[slot].had_drop         = 0;
                    w->clients[slot].last_progress_ts = now_sec();
                    __atomic_fetch_add(&w->active_stream_clients, 1, __ATOMIC_RELEASE);
                    handed_to_stream = 1;
                }
                pthread_mutex_unlock(&w->client_lock);

                if (handed_to_stream) {
                    web_wake_stream(w);
                } else {
                    __atomic_fetch_add(&w->http_503_total, 1, __ATOMIC_RELAXED);
                }
                break;
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/ntsc.mjpg") == 0) {
                pthread_mutex_lock(&g_ntsc_hub.mtx);
                if (g_ntsc_hub.mjpg_viewers >= NTSC_MAX_VIEWERS) {
                    pthread_mutex_unlock(&g_ntsc_hub.mtx);
                    const char* r503 = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 17\r\nConnection: close\r\n\r\nToo many viewers\n";
                    send_all_blocking(cfd, r503, strlen(r503));
                    break;
                }
                g_ntsc_hub.mjpg_viewers++;
                pthread_mutex_unlock(&g_ntsc_hub.mtx);

                const char* mhdr =
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                    "Cache-Control: no-cache, no-store, no-transform\r\n"
                    "X-Accel-Buffering: no\r\n"
                    "Access-Control-Allow-Origin: *\r\n"
                    "Connection: close\r\n\r\n";
                if (send_all_blocking(cfd, mhdr, strlen(mhdr)) == 0) {
                    uint8_t* local_jpg = (uint8_t*)malloc(NTSC_JPEG_MAX_SZ);
                    uint64_t last_seq = 0;
                    struct timeval tv_snd = {3, 0};
                    setsockopt(raw_fd, SOL_SOCKET, SO_SNDTIMEO, &tv_snd, sizeof(tv_snd));
                    while (local_jpg && !g_stop && __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE) != RX_MODE_DVBT) {
                        size_t jlen = 0;
                        pthread_mutex_lock(&g_ntsc_hub.mtx);
                        if (g_ntsc_hub.jpeg_seq == last_seq) {
                            struct timespec ts_w;
                            clock_gettime(CLOCK_REALTIME, &ts_w);
                            ts_w.tv_sec += 1;
                            (void)pthread_cond_timedwait(&g_ntsc_hub.jpeg_cv, &g_ntsc_hub.mtx, &ts_w);
                        }
                        if (g_ntsc_hub.jpeg_seq != last_seq && g_ntsc_hub.jpeg_len > 0) {
                            last_seq = g_ntsc_hub.jpeg_seq;
                            jlen = g_ntsc_hub.jpeg_len;
                            memcpy(local_jpg, g_ntsc_hub.jpeg, jlen);
                        }
                        pthread_mutex_unlock(&g_ntsc_hub.mtx);
                        if (jlen > 0) {
                            char phdr[128];
                            int hl = snprintf(phdr, sizeof(phdr),
                                              "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n", jlen);
                            if (send_all_blocking(cfd, phdr, (size_t)hl) != 0) break;
                            if (send_all_blocking(cfd, local_jpg, jlen) != 0) break;
                            if (send_all_blocking(cfd, "\r\n", 2) != 0) break;
                        }
                    }
                    free(local_jpg);
                }
                pthread_mutex_lock(&g_ntsc_hub.mtx);
                if (g_ntsc_hub.mjpg_viewers > 0) g_ntsc_hub.mjpg_viewers--;
                pthread_mutex_unlock(&g_ntsc_hub.mtx);
                break;
            } else if (strcmp(method, "GET") == 0 && strcmp(path, "/ntsc.wav") == 0) {
                pthread_mutex_lock(&g_ntsc_hub.mtx);
                if (g_ntsc_hub.wav_viewers >= NTSC_MAX_VIEWERS) {
                    pthread_mutex_unlock(&g_ntsc_hub.mtx);
                    const char* r503 = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 17\r\nConnection: close\r\n\r\nToo many viewers\n";
                    send_all_blocking(cfd, r503, strlen(r503));
                    break;
                }
                g_ntsc_hub.wav_viewers++;
                uint64_t rd_pos = g_ntsc_hub.pcm_wr;
                pthread_mutex_unlock(&g_ntsc_hub.mtx);

                const char* whdr =
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: audio/wav\r\n"
                    "Cache-Control: no-cache, no-store, no-transform\r\n"
                    "X-Accel-Buffering: no\r\n"
                    "Access-Control-Allow-Origin: *\r\n"
                    "Connection: close\r\n\r\n";
                // Streaming RIFF WAV header (16 kHz, 16-bit signed LE, mono, open-ended size 0x7FFFFFFF)
                static const uint8_t wav_hdr[44] = {
                    'R','I','F','F', 0xFF,0xFF,0xFF,0x7F, 'W','A','V','E',
                    'f','m','t',' ', 16,0,0,0, 1,0, 1,0,
                    0x80,0x3E,0x00,0x00, // 16000 Hz
                    0x00,0x7D,0x00,0x00, // 32000 B/s
                    2,0, 16,0,
                    'd','a','t','a', 0xFF,0xFF,0xFF,0x7F
                };
                if (send_all_blocking(cfd, whdr, strlen(whdr)) == 0 &&
                    send_all_blocking(cfd, wav_hdr, sizeof(wav_hdr)) == 0) {
                    int16_t tmp_pcm[1024];
                    struct timeval tv_snd = {3, 0};
                    setsockopt(raw_fd, SOL_SOCKET, SO_SNDTIMEO, &tv_snd, sizeof(tv_snd));
                    while (!g_stop && __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE) != RX_MODE_DVBT) {
                        size_t take = 0;
                        pthread_mutex_lock(&g_ntsc_hub.mtx);
                        if (g_ntsc_hub.pcm_wr == rd_pos) {
                            struct timespec ts_w;
                            clock_gettime(CLOCK_REALTIME, &ts_w);
                            ts_w.tv_sec += 1;
                            (void)pthread_cond_timedwait(&g_ntsc_hub.aud_cv, &g_ntsc_hub.mtx, &ts_w);
                        }
                        uint64_t avail = g_ntsc_hub.pcm_wr - rd_pos;
                        if (avail > NTSC_PCM_RING_SZ) {
                            rd_pos = g_ntsc_hub.pcm_wr - 1024;
                            avail = 1024;
                        }
                        if (avail > 1024) avail = 1024;
                        for (size_t i = 0; i < (size_t)avail; ++i) {
                            tmp_pcm[i] = g_ntsc_hub.pcm_ring[rd_pos & (NTSC_PCM_RING_SZ - 1)];
                            rd_pos++;
                        }
                        take = (size_t)avail;
                        pthread_mutex_unlock(&g_ntsc_hub.mtx);
                        if (take > 0) {
                            if (send_all_blocking(cfd, tmp_pcm, take * sizeof(int16_t)) != 0) break;
                        }
                    }
                }
                pthread_mutex_lock(&g_ntsc_hub.mtx);
                if (g_ntsc_hub.wav_viewers > 0) g_ntsc_hub.wav_viewers--;
                pthread_mutex_unlock(&g_ntsc_hub.mtx);
                break;
            } else {
                char r404[256];
                int hl = snprintf(r404, sizeof(r404),
                                  "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: %s\r\n\r\nNot Found",
                                  keep_alive ? "keep-alive" : "close");
                send_rc = (hl > 0 && (size_t)hl < sizeof(r404)) ? send_all_blocking(cfd, r404, (size_t)hl) : -1;
            }
        }

        req[req_total] = saved_ch;
        if (send_rc != 0 || !keep_alive) break;

        size_t rem = buf_len - req_total;
        if (rem > 0) memmove(req, req + req_total, rem);
        buf_len = rem;
    }

    free(req);
    if (!handed_to_stream) dvbt_conn_close(cfd);
    __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
    return NULL;
}

static void* stream_thread_fn(void* arg) {
    WebServer* w = (WebServer*)arg;
    int want_pollout[MAX_HTTP_CLIENTS];
    double last_prog[MAX_HTTP_CLIENTS];
    int tracked_fd[MAX_HTTP_CLIENTS];
    memset(want_pollout, 0, sizeof(want_pollout));
    for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
        last_prog[i] = 0.0;
        tracked_fd[i] = -1;
    }
    uint8_t sendbuf[32768];

    while (!g_stop) {
        struct pollfd pfds[1 + MAX_HTTP_CLIENTS];
        int map[1 + MAX_HTTP_CLIENTS];
        int fds_snap[MAX_HTTP_CLIENTS];
        uint64_t rd_snap[MAX_HTTP_CLIENTS];
        int nfds = 0;

        pfds[nfds].fd = w->wake_pipe[0];
        pfds[nfds].events = POLLIN;
        map[nfds++] = -1;

        uint64_t cur_wr = __atomic_load_n(&w->wr_abs, __ATOMIC_ACQUIRE);

        pthread_mutex_lock(&w->client_lock);
        for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
            fds_snap[i] = w->clients[i].conn.fd;
            rd_snap[i]  = w->clients[i].rd_abs;
            if (fds_snap[i] >= 0) {
                if (tracked_fd[i] != fds_snap[i]) {
                    tracked_fd[i] = fds_snap[i];
                    last_prog[i] = w->clients[i].last_progress_ts;
                    want_pollout[i] = 0;
                }
                pfds[nfds].fd = fds_snap[i];
                short ev = POLLIN;
                if (want_pollout[i] || cur_wr > rd_snap[i]) ev |= POLLOUT;
                pfds[nfds].events = ev;
                map[nfds++] = i;
            } else {
                want_pollout[i] = 0;
                tracked_fd[i] = -1;
            }
        }
        pthread_mutex_unlock(&w->client_lock);

        int pr = poll(pfds, (nfds_t)nfds, 20);
        if (pr <= 0) continue;

        if (pfds[0].revents & POLLIN) {
            uint8_t drain[64];
            while (read(w->wake_pipe[0], drain, sizeof(drain)) > 0) {}
            __atomic_store_n(&w->wake_pending, 0, __ATOMIC_RELEASE);
        }

        cur_wr = __atomic_load_n(&w->wr_abs, __ATOMIC_ACQUIRE);
        double now = now_sec();

        for (int k = 1; k < nfds; ++k) {
            int slot = map[k];
            int cfd = fds_snap[slot];
            if (cfd < 0) continue;
            DvbtConn* sconn = &w->clients[slot].conn;

            int drop_client = 0;
            int reaped_zombie = 0;
            if (pfds[k].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                drop_client = 1;
            } else if (pfds[k].revents & POLLIN) {
                char drain[64];
                ssize_t r = dvbt_conn_recv_nb(sconn, drain, sizeof(drain));
                if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                    drop_client = 1;
                }
            }

            if (drop_client) {
                DvbtConn dead;
                want_pollout[slot] = 0;
                tracked_fd[slot] = -1;
                pthread_mutex_lock(&w->client_lock);
                dead = w->clients[slot].conn;
                if (w->clients[slot].conn.fd == cfd) {
                    w->clients[slot].conn.fd = -1;
                    w->clients[slot].conn.tls = NULL;
                    __atomic_fetch_sub(&w->active_stream_clients, 1, __ATOMIC_RELEASE);
                } else {
                    dead.fd = -1; dead.tls = NULL;
                }
                pthread_mutex_unlock(&w->client_lock);
                dvbt_conn_close(&dead);
                continue;
            }

            uint64_t rd = rd_snap[slot];
            if (cur_wr <= rd) {
                // Caught up (or RF unlocked with no pending data): refresh progress timer so
                // healthy viewers waiting for RF lock are NEVER falsely reaped!
                want_pollout[slot] = 0;
                last_prog[slot] = now;
                continue;
            }

            // If socket TCP send buffer was already full and POLLOUT did not fire, skip
            // redundant memcpy/send syscalls and reap if stalled >= STREAM_STALL_REAP_SEC!
            if (want_pollout[slot] && !(pfds[k].revents & POLLOUT)) {
                if ((now - last_prog[slot]) >= STREAM_STALL_REAP_SEC) {
                    fprintf(stderr, "[web] Reaping stalled/zombie /stream.ts client (slot=%d, lag=%.1f KB, stalled=%.1fs)\n",
                            slot, (double)(cur_wr - rd) / 1024.0, now - last_prog[slot]);
                    DvbtConn dead;
                    want_pollout[slot] = 0;
                    tracked_fd[slot] = -1;
                    pthread_mutex_lock(&w->client_lock);
                    dead = w->clients[slot].conn;
                    if (w->clients[slot].conn.fd == cfd) {
                        w->clients[slot].conn.fd = -1;
                        w->clients[slot].conn.tls = NULL;
                        w->stream_zombies_reaped++;
                        __atomic_fetch_sub(&w->active_stream_clients, 1, __ATOMIC_RELEASE);
                    } else {
                        dead.fd = -1; dead.tls = NULL;
                    }
                    pthread_mutex_unlock(&w->client_lock);
                    dvbt_conn_close(&dead);
                }
                continue;
            }

            // Pump up to 4 x 32 KB (128 KB) per wake while socket accepts writes;
            // ALL send() calls happen COMPLETELY UNLOCKED!
            uint64_t sent_acc = 0;
            uint64_t drop_pkts_acc = 0;
            want_pollout[slot] = 0;

            const uint64_t max_lag = rx_stream_max_lag(w);
            const uint64_t ff_lag  = rx_stream_fastfwd_lag(w);
            for (int burst = 0; burst < 4 && cur_wr > rd; ++burst) {
                uint64_t lag = cur_wr - rd;
                if (lag > max_lag) {
                    uint64_t target = (cur_wr > ff_lag) ? (cur_wr - ff_lag) : cur_wr;
                    uint64_t skip = target - rd;
                    // Always advance by an exact multiple of 188 B so 0x47 MPEG-TS sync never breaks!
                    skip = ((skip + 187ULL) / 188ULL) * 188ULL;
                    if (skip > lag) skip = (lag / 188ULL) * 188ULL;
                    rd += skip;
                    drop_pkts_acc += skip / 188ULL;
                    lag = cur_wr - rd;
                    if (lag == 0) break;
                }

                size_t want = (lag > sizeof(sendbuf)) ? sizeof(sendbuf) : (size_t)lag;
                pthread_mutex_lock(&w->ring_lock);
                uint64_t wr_now = w->wr_abs;
                if (wr_now - rd > (uint64_t)(SHARED_RING_SZ - 16384)) {
                    // Writer almost lapped during race — re-check on next burst iteration
                    cur_wr = wr_now;
                    pthread_mutex_unlock(&w->ring_lock);
                    continue;
                }
                size_t pos = (size_t)(rd % SHARED_RING_SZ);
                size_t first = SHARED_RING_SZ - pos;
                if (first > want) first = want;
                memcpy(sendbuf, w->tx_ring + pos, first);
                if (want > first) memcpy(sendbuf + first, w->tx_ring, want - first);
                pthread_mutex_unlock(&w->ring_lock);

                ssize_t sent = dvbt_conn_send_nb(sconn, sendbuf, want);
                if (sent > 0) {
                    rd += (uint64_t)sent;
                    sent_acc += (uint64_t)sent;
                    if ((size_t)sent < want && !sconn->tls) {
                        want_pollout[slot] = 1;
                        break;
                    }
                } else if (sent == -2) {
                    want_pollout[slot] = 1;
                    break;
                } else {
                    drop_client = 1;
                    break;
                }
            }

            if (sent_acc > 0) {
                last_prog[slot] = now;
            } else if (!drop_client && (now - last_prog[slot]) >= STREAM_STALL_REAP_SEC) {
                fprintf(stderr, "[web] Reaping stalled/zombie /stream.ts client (slot=%d, lag=%.1f KB, stalled=%.1fs)\n",
                        slot, (double)(cur_wr - rd) / 1024.0, now - last_prog[slot]);
                drop_client = 1;
                reaped_zombie = 1;
            }

            if (drop_client) {
                DvbtConn dead;
                want_pollout[slot] = 0;
                tracked_fd[slot] = -1;
                pthread_mutex_lock(&w->client_lock);
                dead = w->clients[slot].conn;
                if (w->clients[slot].conn.fd == cfd) {
                    w->clients[slot].conn.fd = -1;
                    w->clients[slot].conn.tls = NULL;
                    if (reaped_zombie) w->stream_zombies_reaped++;
                    __atomic_fetch_sub(&w->active_stream_clients, 1, __ATOMIC_RELEASE);
                } else {
                    dead.fd = -1; dead.tls = NULL;
                }
                pthread_mutex_unlock(&w->client_lock);
                dvbt_conn_close(&dead);
            } else if (sent_acc > 0 || drop_pkts_acc > 0) {
                pthread_mutex_lock(&w->client_lock);
                if (w->clients[slot].conn.fd == cfd) {
                    w->clients[slot].rd_abs = rd;
                    w->clients[slot].bytes_sent += sent_acc;
                    w->clients[slot].last_progress_ts = last_prog[slot];
                    w->stream_bytes_sent += sent_acc;
                    if (drop_pkts_acc > 0) {
                        w->clients[slot].dropped_pkts += drop_pkts_acc;
                        __atomic_fetch_add(&w->stream_drops_total, drop_pkts_acc, __ATOMIC_RELAXED);
                        if (!w->clients[slot].had_drop) {
                            w->clients[slot].had_drop = 1;
                            w->stream_drops_clients++;
                        }
                    }
                }
                pthread_mutex_unlock(&w->client_lock);
            }
        }
    }
    return NULL;
}

static void* web_thread_fn(void* arg) {
    WebServer* w = (WebServer*)arg;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&attr, 256 * 1024);

    while (!g_stop) {
        struct pollfd pfds[2];
        int is_tls_map[2];
        int nfds = 0;
        if (w->listen_fd >= 0) {
            pfds[nfds].fd = w->listen_fd;
            pfds[nfds].events = POLLIN;
            is_tls_map[nfds++] = 0;
        }
        if (w->tls_listen_fd >= 0) {
            pfds[nfds].fd = w->tls_listen_fd;
            pfds[nfds].events = POLLIN;
            is_tls_map[nfds++] = 1;
        }
        if (nfds == 0) break;
        int pr = poll(pfds, (nfds_t)nfds, 50);
        if (pr <= 0) continue;

        for (int fi = 0; fi < nfds; ++fi) {
            if (!(pfds[fi].revents & POLLIN)) continue;
            int cfd = accept(pfds[fi].fd, NULL, NULL);
            if (cfd < 0) continue;
            (void)fcntl(cfd, F_SETFD, FD_CLOEXEC);
            __atomic_fetch_add(&w->http_conns_total, 1, __ATOMIC_RELAXED);

            int cur_w = __atomic_fetch_add(&w->active_workers, 1, __ATOMIC_RELAXED) + 1;
            if (cur_w > MAX_HTTP_WORKERS) {
                __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
                __atomic_fetch_add(&w->http_503_total, 1, __ATOMIC_RELAXED);
                if (!is_tls_map[fi]) {
                    const char* r503 = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 12\r\nConnection: close\r\n\r\nServer busy\n";
                    DvbtConn tmp;
                    dvbt_conn_init_plain(&tmp, cfd);
                    send_all_blocking(&tmp, r503, strlen(r503));
                }
                close(cfd);
                continue;
            }

            HttpWorkerArg* wa = (HttpWorkerArg*)malloc(sizeof(HttpWorkerArg));
            if (!wa) {
                __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
                close(cfd);
                continue;
            }
            wa->w = w;
            wa->cfd = cfd;
            wa->is_tls = is_tls_map[fi];
            pthread_t wtid;
            if (pthread_create(&wtid, &attr, http_worker_fn, wa) != 0) {
                free(wa);
                __atomic_fetch_sub(&w->active_workers, 1, __ATOMIC_RELAXED);
                close(cfd);
            }
        }
    }

    pthread_attr_destroy(&attr);
    return NULL;
}

static int web_start(WebServer* w, int port, int tls_port, const char* tls_cert, const char* tls_key,
                     const char* web_dir, FpgaCtrl* fpga, int gi_sel, pthread_t* tid) {
    memset(w, 0, sizeof(*w));
    pthread_mutex_init(&w->ring_lock, NULL);
    pthread_mutex_init(&w->client_lock, NULL);
    pthread_mutex_init(&w->stats_lock, NULL);
    pthread_mutex_init(&w->sysfs_lock, NULL);
    w->port = port;
    w->tls_port = tls_port;
    w->fpga = fpga;
    w->gi_sel = gi_sel;
    w->listen_fd = -1;
    w->tls_listen_fd = -1;
    w->wake_pipe[0] = -1;
    w->wake_pipe[1] = -1;
    strncpy(w->web_dir, web_dir, sizeof(w->web_dir) - 1);

    for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
        w->clients[i].conn.fd = -1;
        w->clients[i].conn.tls = NULL;
    }

    w->tx_ring = (uint8_t*)malloc(SHARED_RING_SZ);
    if (!w->tx_ring) {
        perror("[web] malloc shared ring");
        return -1;
    }

    if (pipe(w->wake_pipe) != 0) {
        perror("[web] pipe");
        free(w->tx_ring);
        w->tx_ring = NULL;
        return -1;
    }
    for (int i = 0; i < 2; ++i) {
        int fl = fcntl(w->wake_pipe[i], F_GETFL, 0);
        fcntl(w->wake_pipe[i], F_SETFL, fl | O_NONBLOCK);
    }

    int sfd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (sfd < 0) { perror("[web] socket"); return -1; }
    int one = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons((uint16_t)port);
    if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("[web] bind");
        close(sfd);
        return -1;
    }
    if (listen(sfd, 64) < 0) {
        perror("[web] listen");
        close(sfd);
        return -1;
    }
    w->listen_fd = sfd;

    if (tls_port > 0) {
        if (dvbt_tls_server_init(&w->tls_srv, tls_cert, tls_key) == 0) {
            int tfd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
            if (tfd >= 0) {
                setsockopt(tfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
                struct sockaddr_in taddr;
                memset(&taddr, 0, sizeof(taddr));
                taddr.sin_family = AF_INET;
                taddr.sin_addr.s_addr = INADDR_ANY;
                taddr.sin_port = htons((uint16_t)tls_port);
                if (bind(tfd, (struct sockaddr*)&taddr, sizeof(taddr)) == 0 && listen(tfd, 64) == 0) {
                    w->tls_listen_fd = tfd;
                    fprintf(stderr, "[web] In-process HTTPS listening on https://0.0.0.0:%d/\n", tls_port);
                } else {
                    perror("[web] tls bind/listen");
                    close(tfd);
                    dvbt_tls_server_free(&w->tls_srv);
                }
            }
        } else {
            fprintf(stderr, "[web] HTTPS port %d requested but TLS cert/key unavailable (%s, %s)\n",
                    tls_port, tls_cert ? tls_cert : "", tls_key ? tls_key : "");
        }
    }

    if (pthread_create(&w->stream_tid, NULL, stream_thread_fn, w) != 0) {
        perror("[web] pthread_create stream");
        close(sfd);
        return -1;
    }
    w->stream_started = 1;

    if (pthread_create(tid, NULL, web_thread_fn, w) != 0) {
        perror("[web] pthread_create accept");
        close(sfd);
        return -1;
    }
    fprintf(stderr, "[web] HTTP/1.1 Keep-Alive & shared-ring TS broadcaster listening on http://0.0.0.0:%d/ (dir=%s, max_viewers=%d, ring=%.2f MB)\n",
            port, w->web_dir, MAX_HTTP_CLIENTS, (double)SHARED_RING_SZ / (1024.0 * 1024.0));
    return 0;
}

static void web_stop(WebServer* w, pthread_t tid) {
    if (w->port <= 0) return;
    web_wake_stream(w);
    pthread_join(tid, NULL);
    if (w->stream_started) {
        pthread_join(w->stream_tid, NULL);
        w->stream_started = 0;
    }
    // Brief wait for any detached control workers to finish cleanly
    for (int i = 0; i < 40 && __atomic_load_n(&w->active_workers, __ATOMIC_RELAXED) > 0; ++i) {
        struct timespec ts = {0, 25000000L};
        nanosleep(&ts, NULL);
    }
    if (w->listen_fd >= 0) close(w->listen_fd);
    if (w->tls_listen_fd >= 0) close(w->tls_listen_fd);
    if (w->wake_pipe[0] >= 0) close(w->wake_pipe[0]);
    if (w->wake_pipe[1] >= 0) close(w->wake_pipe[1]);
    for (int i = 0; i < MAX_HTTP_CLIENTS; ++i) {
        if (w->clients[i].conn.fd >= 0) dvbt_conn_close(&w->clients[i].conn);
    }
    dvbt_tls_server_free(&w->tls_srv);
    free(w->tx_ring);
    w->tx_ring = NULL;
    pthread_mutex_destroy(&w->ring_lock);
    pthread_mutex_destroy(&w->client_lock);
    pthread_mutex_destroy(&w->stats_lock);
    pthread_mutex_destroy(&w->sysfs_lock);
}

// ============================================================================
// K=7 Rate-1/2 Butterfly Viterbi Decoder (Zero-Load veorq NEON + Dual-Core)
// ============================================================================
// Uses 3-bit unsigned soft decisions [0..7] where (7 - u) == (u ^ 7) in 1 NEON
// veorq_u8 instruction! All branch-metric constants stay pinned in NEON Q-regs
// (ZERO vld1 inside the inner ACS loop -> zero load/store contention on A9!).
// Stateless overlapped chunks allow both Cortex-A9 cores to run NEON Viterbi
// in parallel (~6.3 Mbps/core -> ~10+ Mbps dual-core) with bit-exact output!

// Soft-decision width of the Viterbi: 3 (default) or 4 bits (-V 4). With 4 bits the branch
// metrics span 0..30, so the 8-bit path metrics are normalised every 2 steps (spread <= 6*30,
// plus 2*30 between normalisations, stays below 255).
static volatile int g_vit_bits = 4;

static uint8_t g_bm_idx[32] __attribute__((aligned(16)));
static uint8_t g_xor_x[32]  __attribute__((aligned(16)));
static uint8_t g_xor_y[32]  __attribute__((aligned(16)));

static inline uint8_t parity7(uint8_t v) {
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1;
}

static void viterbi_init_tables(void) {
    for (int j = 0; j < 32; ++j) {
        uint8_t reg = (uint8_t)(2 * j);
        uint8_t ox = parity7(reg & 0x79);
        uint8_t oy = parity7(reg & 0x5B);
        g_bm_idx[j] = (uint8_t)((oy << 1) | ox);
        g_xor_x[j]  = ox ? 0x07 : 0x00;
        g_xor_y[j]  = oy ? 0x07 : 0x00;
    }
}

#define VIT_TB_LEN  64
#define VIT_BLK     192
#define VIT_RING    256          // Power-of-2 ring: VIT_TB_LEN + VIT_BLK
#define VIT_MASK    (VIT_RING - 1)
#define VIT_PRE     96           // Forward convergence overlap (>= 16*(K-1))
#define VIT_POST    64           // Lookahead overlap for exact chunk boundary

typedef struct {
    uint8_t pm[64] __attribute__((aligned(16)));
    uint8_t surv[VIT_RING][64] __attribute__((aligned(64)));
} ViterbiWorkspace;

static __attribute__((noinline)) void vit_traceback_range(
    const ViterbiWorkspace* v, size_t cur_i, size_t emit_start, size_t emit_end, uint8_t* dst) {
    int best_s = 0;
    uint8_t best_m = v->pm[0];
    for (int s = 1; s < 64; ++s) {
        if (v->pm[s] > best_m) { best_m = v->pm[s]; best_s = s; }
    }
    int s = best_s;
    size_t p = cur_i & VIT_MASK;
    size_t tb_steps = cur_i - emit_end;
    for (size_t k = 0; k < tb_steps; ++k) {
        s = ((s & 0x1F) << 1) | (v->surv[p][s] & 1);
        p = (p - 1) & VIT_MASK;
    }
    size_t cnt = emit_end - emit_start + 1;
    for (size_t k = cnt; k > 0; --k) {
        dst[k - 1] = (uint8_t)((s >> 5) & 1);
        s = ((s & 0x1F) << 1) | (v->surv[p][s] & 1);
        p = (p - 1) & VIT_MASK;
    }
}

// Stateless overlapped chunk decoder: processes [pre_len + payload_len + post_len] pairs
// and emits bits corresponding to [pre_len .. pre_len + emit_len - 1] with full traceback depth.
// Kept noinline so GCC allocates all 16 NEON Q-registers exclusively to the ACS loop (zero spills!).
static __attribute__((noinline)) size_t vit_decode_chunk(
    ViterbiWorkspace* v,
    const int8_t* soft_xy,
    size_t pre_len,
    size_t payload_len,
    size_t post_len,
    uint8_t* bits_out) {

    size_t total = pre_len + payload_len + post_len;
    // On final EOF chunk (post_len == 0), hold back last 64 bits so every emitted bit has >=64 lookahead
    size_t emit_len = (post_len > 0) ? payload_len : ((payload_len > VIT_TB_LEN) ? (payload_len - VIT_TB_LEN) : 0);
    if (emit_len == 0) return 0;

    size_t next_emit  = pre_len;
    size_t target_end = pre_len + emit_len;
    size_t trigger_i  = next_emit + (VIT_BLK - 1) + (VIT_TB_LEN - 1);

#ifdef __ARM_NEON
    uint8x16_t pm0 = vdupq_n_u8(0);
    uint8x16_t pm1 = vdupq_n_u8(0);
    uint8x16_t pm2 = vdupq_n_u8(0);
    uint8x16_t pm3 = vdupq_n_u8(0);

    const int g4 = (g_vit_bits == 4);
    // 3-bit: masks 0x07, metric sum 14. 4-bit: masks 0x0F (= m | m << 1), metric sum 30.
    uint8x16_t t_xx0 = vld1q_u8(&g_xor_x[0]);
    uint8x16_t t_xy0 = vld1q_u8(&g_xor_y[0]);
    uint8x16_t t_xx1 = vld1q_u8(&g_xor_x[16]);
    uint8x16_t t_xy1 = vld1q_u8(&g_xor_y[16]);
    if (g4) {
        t_xx0 = vorrq_u8(t_xx0, vshlq_n_u8(t_xx0, 1));
        t_xy0 = vorrq_u8(t_xy0, vshlq_n_u8(t_xy0, 1));
        t_xx1 = vorrq_u8(t_xx1, vshlq_n_u8(t_xx1, 1));
        t_xy1 = vorrq_u8(t_xy1, vshlq_n_u8(t_xy1, 1));
    }
    const uint8x16_t xx0 = t_xx0;
    const uint8x16_t xy0 = t_xy0;
    const uint8x16_t xx1 = t_xx1;
    const uint8x16_t xy1 = t_xy1;
    const uint8x16_t c14 = vdupq_n_u8(g4 ? 30 : 14);

#define VIT_NEON_ACS_PTR(VUX, VUY, SROW) do { \
        uint8_t* const srow = (SROW); \
        uint8x16_t old_pm2 = pm2; \
        uint8x16x2_t eo0 = vuzpq_u8(pm0, pm1); \
        uint8x16_t bp = vaddq_u8(veorq_u8((VUX), xx0), veorq_u8((VUY), xy0)); \
        uint8x16_t bn = vsubq_u8(c14, bp); \
        uint8x16_t m0 = vaddq_u8(eo0.val[0], bp); \
        uint8x16_t m1 = vaddq_u8(eo0.val[1], bn); \
        pm0 = vmaxq_u8(m0, m1); \
        vst1q_u8(srow + 0, vcgtq_u8(m1, m0)); \
        m0 = vaddq_u8(eo0.val[0], bn); \
        m1 = vaddq_u8(eo0.val[1], bp); \
        pm2 = vmaxq_u8(m0, m1); \
        vst1q_u8(srow + 32, vcgtq_u8(m1, m0)); \
        uint8x16x2_t eo1 = vuzpq_u8(old_pm2, pm3); \
        bp = vaddq_u8(veorq_u8((VUX), xx1), veorq_u8((VUY), xy1)); \
        bn = vsubq_u8(c14, bp); \
        m0 = vaddq_u8(eo1.val[0], bp); \
        m1 = vaddq_u8(eo1.val[1], bn); \
        pm1 = vmaxq_u8(m0, m1); \
        vst1q_u8(srow + 16, vcgtq_u8(m1, m0)); \
        m0 = vaddq_u8(eo1.val[0], bn); \
        m1 = vaddq_u8(eo1.val[1], bp); \
        pm3 = vmaxq_u8(m0, m1); \
        vst1q_u8(srow + 48, vcgtq_u8(m1, m0)); \
    } while (0)

#define VIT_NEON_NORM() do { \
        uint8x16_t mn_ = vminq_u8(vminq_u8(pm0, pm1), vminq_u8(pm2, pm3)); \
        uint8x8_t m8_ = vmin_u8(vget_low_u8(mn_), vget_high_u8(mn_)); \
        m8_ = vpmin_u8(m8_, m8_); m8_ = vpmin_u8(m8_, m8_); m8_ = vpmin_u8(m8_, m8_); \
        uint8x16_t minq_ = vcombine_u8(m8_, m8_); \
        pm0 = vsubq_u8(pm0, minq_); pm1 = vsubq_u8(pm1, minq_); \
        pm2 = vsubq_u8(pm2, minq_); pm3 = vsubq_u8(pm3, minq_); \
    } while (0)

    // Fast path: 8 pairs per iteration purely in NEON domain (ZERO ARM->NEON stalls!
    // Unconditional normalize every 8 steps = 0 branch overhead; sbase computed once!)
    size_t i = 0;
    if (g4) {
        // 4-bit soft decisions: same ACS, normalised every 2 steps.
        for (; i + 8 <= total; i += 8) {
            uint8x8x2_t xy = vld2_u8((const uint8_t*)&soft_xy[2 * i]);
            uint8x8_t c80  = vdup_n_u8(0x80);
            uint8x8_t ux8  = vshr_n_u8(veor_u8(xy.val[0], c80), 4);
            uint8x8_t uy8  = vshr_n_u8(veor_u8(xy.val[1], c80), 4);
            uint8_t* sbase = v->surv[i & VIT_MASK];

            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 0), vdupq_lane_u8(uy8, 0), sbase + 0 * 64);
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 1), vdupq_lane_u8(uy8, 1), sbase + 1 * 64);
            VIT_NEON_NORM();
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 2), vdupq_lane_u8(uy8, 2), sbase + 2 * 64);
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 3), vdupq_lane_u8(uy8, 3), sbase + 3 * 64);
            VIT_NEON_NORM();
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 4), vdupq_lane_u8(uy8, 4), sbase + 4 * 64);
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 5), vdupq_lane_u8(uy8, 5), sbase + 5 * 64);
            VIT_NEON_NORM();
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 6), vdupq_lane_u8(uy8, 6), sbase + 6 * 64);
            VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 7), vdupq_lane_u8(uy8, 7), sbase + 7 * 64);
            VIT_NEON_NORM();

            if (__builtin_expect(trigger_i <= i + 7, 0)) {
                vst1q_u8(&v->pm[0], pm0); vst1q_u8(&v->pm[16], pm1);
                vst1q_u8(&v->pm[32], pm2); vst1q_u8(&v->pm[48], pm3);
                size_t emit_end = next_emit + (VIT_BLK - 1);
                if (emit_end >= target_end) emit_end = target_end - 1;
                vit_traceback_range(v, i + 7, next_emit, emit_end, &bits_out[next_emit - pre_len]);
                next_emit = emit_end + 1;
                trigger_i = (next_emit < target_end) ? (next_emit + (VIT_BLK - 1) + (VIT_TB_LEN - 1)) : (size_t)-1;
            }
        }
    }
    for (; !g4 && i + 8 <= total; i += 8) {
        uint8x8x2_t xy = vld2_u8((const uint8_t*)&soft_xy[2 * i]);
        uint8x8_t c80  = vdup_n_u8(0x80);
        uint8x8_t ux8  = vshr_n_u8(veor_u8(xy.val[0], c80), 5);
        uint8x8_t uy8  = vshr_n_u8(veor_u8(xy.val[1], c80), 5);
        uint8_t* sbase = v->surv[i & VIT_MASK];

        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 0), vdupq_lane_u8(uy8, 0), sbase + 0 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 1), vdupq_lane_u8(uy8, 1), sbase + 1 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 2), vdupq_lane_u8(uy8, 2), sbase + 2 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 3), vdupq_lane_u8(uy8, 3), sbase + 3 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 4), vdupq_lane_u8(uy8, 4), sbase + 4 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 5), vdupq_lane_u8(uy8, 5), sbase + 5 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 6), vdupq_lane_u8(uy8, 6), sbase + 6 * 64);
        VIT_NEON_ACS_PTR(vdupq_lane_u8(ux8, 7), vdupq_lane_u8(uy8, 7), sbase + 7 * 64);

        uint8x16_t mn = vminq_u8(vminq_u8(pm0, pm1), vminq_u8(pm2, pm3));
        uint8x8_t m8 = vmin_u8(vget_low_u8(mn), vget_high_u8(mn));
        m8 = vpmin_u8(m8, m8); m8 = vpmin_u8(m8, m8); m8 = vpmin_u8(m8, m8);
        uint8x16_t minq = vcombine_u8(m8, m8);
        pm0 = vsubq_u8(pm0, minq); pm1 = vsubq_u8(pm1, minq);
        pm2 = vsubq_u8(pm2, minq); pm3 = vsubq_u8(pm3, minq);

        if (__builtin_expect(trigger_i <= i + 7, 0)) {
            vst1q_u8(&v->pm[0], pm0); vst1q_u8(&v->pm[16], pm1);
            vst1q_u8(&v->pm[32], pm2); vst1q_u8(&v->pm[48], pm3);
            size_t emit_end = next_emit + (VIT_BLK - 1);
            if (emit_end >= target_end) emit_end = target_end - 1;
            vit_traceback_range(v, i + 7, next_emit, emit_end, &bits_out[next_emit - pre_len]);
            next_emit = emit_end + 1;
            trigger_i = (next_emit < target_end) ? (next_emit + (VIT_BLK - 1) + (VIT_TB_LEN - 1)) : (size_t)-1;
        }
    }
    for (int tail_n = 0; i < total; ++i) {
        uint8_t ux = (uint8_t)((uint8_t)(soft_xy[2 * i] ^ 0x80) >> (g4 ? 4 : 5));
        uint8_t uy = (uint8_t)((uint8_t)(soft_xy[2 * i + 1] ^ 0x80) >> (g4 ? 4 : 5));
        VIT_NEON_ACS_PTR(vdupq_n_u8(ux), vdupq_n_u8(uy), v->surv[i & VIT_MASK]);
        if (g4 && (++tail_n & 1) == 0) VIT_NEON_NORM();
        if (__builtin_expect(i == trigger_i, 0)) {
            vst1q_u8(&v->pm[0], pm0); vst1q_u8(&v->pm[16], pm1);
            vst1q_u8(&v->pm[32], pm2); vst1q_u8(&v->pm[48], pm3);
            size_t emit_end = next_emit + (VIT_BLK - 1);
            if (emit_end >= target_end) emit_end = target_end - 1;
            vit_traceback_range(v, i, next_emit, emit_end, &bits_out[next_emit - pre_len]);
            next_emit = emit_end + 1;
            trigger_i = (next_emit < target_end) ? (next_emit + (VIT_BLK - 1) + (VIT_TB_LEN - 1)) : (size_t)-1;
        }
    }
#undef VIT_NEON_ACS_PTR
#undef VIT_NEON_NORM
    if (next_emit < target_end) {
        vst1q_u8(&v->pm[0], pm0); vst1q_u8(&v->pm[16], pm1);
        vst1q_u8(&v->pm[32], pm2); vst1q_u8(&v->pm[48], pm3);
        vit_traceback_range(v, total - 1, next_emit, target_end - 1, &bits_out[next_emit - pre_len]);
    }
#else
    memset(v->pm, 0, sizeof(v->pm));
    int norm_cnt = 0;
    const int is4 = (g_vit_bits == 4);
    const int sh = is4 ? 4 : 5;
    const uint8_t umax = (uint8_t)((1 << (8 - sh)) - 1);       // 7 or 15
    const uint8_t bsum = (uint8_t)(2 * umax);                  // 14 or 30
    const int norm_every = is4 ? 2 : 8;
    for (size_t i = 0; i < total; ++i) {
        uint8_t ux = (uint8_t)((uint8_t)(soft_xy[2 * i] ^ 0x80) >> sh);
        uint8_t uy = (uint8_t)((uint8_t)(soft_xy[2 * i + 1] ^ 0x80) >> sh);
        uint8_t lut[4] = {
            (uint8_t)(ux + uy),
            (uint8_t)((ux ^ umax) + uy),
            (uint8_t)(ux + (uy ^ umax)),
            (uint8_t)((ux ^ umax) + (uy ^ umax))
        };
        uint8_t* surv_row = v->surv[i & VIT_MASK];
        uint8_t next_pm[64];
        for (int j = 0; j < 32; ++j) {
            uint8_t pe = v->pm[2 * j], po = v->pm[2 * j + 1];
            uint8_t bp = lut[g_bm_idx[j]], bn = (uint8_t)(bsum - bp);
            uint8_t m0 = (uint8_t)(pe + bp), m1 = (uint8_t)(po + bn);
            if (m1 > m0) { next_pm[j] = m1; surv_row[j] = 1; } else { next_pm[j] = m0; surv_row[j] = 0; }
            uint8_t m2 = (uint8_t)(pe + bn), m3 = (uint8_t)(po + bp);
            if (m3 > m2) { next_pm[j + 32] = m3; surv_row[j + 32] = 1; } else { next_pm[j + 32] = m2; surv_row[j + 32] = 0; }
        }
        if (++norm_cnt == norm_every) {
            norm_cnt = 0;
            uint8_t mn = next_pm[0];
            for (int s = 1; s < 64; ++s) if (next_pm[s] < mn) mn = next_pm[s];
            for (int s = 0; s < 64; ++s) v->pm[s] = (uint8_t)(next_pm[s] - mn);
        } else {
            memcpy(v->pm, next_pm, 64);
        }
        if (i == trigger_i) {
            size_t emit_end = next_emit + (VIT_BLK - 1);
            if (emit_end >= target_end) emit_end = target_end - 1;
            vit_traceback_range(v, i, next_emit, emit_end, &bits_out[next_emit - pre_len]);
            next_emit = emit_end + 1;
            trigger_i = (next_emit < target_end) ? (next_emit + (VIT_BLK - 1) + (VIT_TB_LEN - 1)) : (size_t)-1;
        }
    }
    if (next_emit < target_end) {
        vit_traceback_range(v, total - 1, next_emit, target_end - 1, &bits_out[next_emit - pre_len]);
    }
#endif

    return emit_len;
}

// ============================================================================
// Reed-Solomon RS(204, 188) over GF(2^8), poly 0x11D, fcr=0, nroots=16
// ============================================================================
static uint8_t gf_exp[512];
static uint8_t gf_log[256];
static uint8_t gf_root_mul[16][256];

static inline uint8_t gf_mul(uint8_t a, uint8_t b) {
    return (a && b) ? gf_exp[gf_log[a] + gf_log[b]] : 0;
}

static inline uint8_t gf_inv(uint8_t a) {
    return gf_exp[255 - gf_log[a]];
}

static void gf_init(void) {
    int x = 1;
    for (int i = 0; i < 255; ++i) {
        gf_exp[i] = (uint8_t)x;
        gf_log[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100) x ^= 0x11D;
    }
    for (int i = 255; i < 512; ++i) gf_exp[i] = gf_exp[i - 255];
    gf_log[0] = 0;
    for (int j = 0; j < 16; ++j) {
        uint8_t root = gf_exp[j];
        gf_root_mul[j][0] = 0;
        for (int a = 1; a < 256; ++a) gf_root_mul[j][a] = gf_mul((uint8_t)a, root);
    }
}

static int rs204_decode(uint8_t cw[204]) {
    uint8_t S[16];
    uint8_t syn_or = 0;
    // Evaluate 4 syndrome roots in parallel per pass to eliminate Cortex-A9 load-to-use stalls
    // and cut cw[] reads by 4x (root 0 = alpha^0 = 1 is pure XOR).
    {
        const uint8_t* t1 = gf_root_mul[1];
        const uint8_t* t2 = gf_root_mul[2];
        const uint8_t* t3 = gf_root_mul[3];
        uint8_t v0 = 0, v1 = 0, v2 = 0, v3 = 0;
        for (int i = 0; i < 204; ++i) {
            uint8_t c = cw[i];
            v0 ^= c;
            v1 = t1[v1] ^ c;
            v2 = t2[v2] ^ c;
            v3 = t3[v3] ^ c;
        }
        S[0] = v0; S[1] = v1; S[2] = v2; S[3] = v3;
        syn_or = v0 | v1 | v2 | v3;
    }
    for (int j = 4; j < 16; j += 4) {
        const uint8_t* t0 = gf_root_mul[j + 0];
        const uint8_t* t1 = gf_root_mul[j + 1];
        const uint8_t* t2 = gf_root_mul[j + 2];
        const uint8_t* t3 = gf_root_mul[j + 3];
        uint8_t v0 = 0, v1 = 0, v2 = 0, v3 = 0;
        for (int i = 0; i < 204; ++i) {
            uint8_t c = cw[i];
            v0 = t0[v0] ^ c;
            v1 = t1[v1] ^ c;
            v2 = t2[v2] ^ c;
            v3 = t3[v3] ^ c;
        }
        S[j + 0] = v0; S[j + 1] = v1; S[j + 2] = v2; S[j + 3] = v3;
        syn_or |= v0 | v1 | v2 | v3;
    }
    if (__builtin_expect(!syn_or, 1)) return 0;

    uint8_t C[17] = {1}, B[17] = {1};
    int L = 0, m = 1;
    uint8_t b = 1;
    for (int n = 0; n < 16; ++n) {
        uint8_t d = S[n];
        for (int i = 1; i <= L; ++i) d ^= gf_mul(C[i], S[n - i]);
        if (d == 0) {
            m++;
        } else {
            uint8_t T[17];
            memcpy(T, C, sizeof(T));
            uint8_t coef = gf_mul(d, gf_inv(b));
            for (int i = m; i <= 16; ++i) C[i] ^= gf_mul(coef, B[i - m]);
            if (2 * L <= n) {
                L = n + 1 - L;
                memcpy(B, T, sizeof(B));
                b = d;
                m = 1;
            } else {
                m++;
            }
        }
    }
    if (L > 8) return -1;

    int err_pos[8];
    uint8_t err_xinv[8];
    int n_err = 0;
    for (int pos = 0; pos < 204; ++pos) {
        int deg = 203 - pos;
        uint8_t xinv = gf_exp[(255 - deg) % 255];
        uint8_t sum = C[0], xp = xinv;
        for (int i = 1; i <= L; ++i) {
            sum ^= gf_mul(C[i], xp);
            xp = gf_mul(xp, xinv);
        }
        if (sum == 0) {
            if (n_err >= 8) return -1;
            err_pos[n_err] = pos;
            err_xinv[n_err] = xinv;
            n_err++;
        }
    }
    if (n_err != L) return -1;

    uint8_t Omega[16] = {0};
    for (int i = 0; i < 16; ++i) {
        uint8_t acc = 0;
        for (int j = 0; j <= i && j <= L; ++j) acc ^= gf_mul(C[j], S[i - j]);
        Omega[i] = acc;
    }

    for (int k = 0; k < n_err; ++k) {
        uint8_t xinv = err_xinv[k], num = 0, xp = 1;
        for (int i = 0; i < 16; ++i) {
            num ^= gf_mul(Omega[i], xp);
            xp = gf_mul(xp, xinv);
        }
        uint8_t den = 0, xinv2 = gf_mul(xinv, xinv);
        xp = 1;
        for (int i = 1; i <= L; i += 2) {
            den ^= gf_mul(C[i], xp);
            xp = gf_mul(xp, xinv2);
        }
        if (den == 0) return -1;
        cw[err_pos[k]] ^= gf_mul(gf_inv(xinv), gf_mul(num, gf_inv(den)));
    }

    for (int j = 0; j < 16; ++j) {
        uint8_t val = 0, root = gf_exp[j];
        for (int i = 0; i < 204; ++i) val = gf_mul(val, root) ^ cw[i];
        if (val != 0) return -1;
    }
    return n_err;
}

// ============================================================================
// Forney De-interleaver (I=12, M=17) & DVB-T PRBS Energy Descrambler
// ============================================================================
typedef struct {
    uint8_t buf[12][12 * 17];
    int ptr[12];
    int branch;
} ForneyDeint;

static void forney_reset(ForneyDeint* f) { memset(f, 0, sizeof(*f)); }

static inline uint8_t forney_step(ForneyDeint* f, uint8_t in_byte) {
    int j = f->branch;
    int len = (11 - j) * 17;
    uint8_t out_byte;
    if (len == 0) {
        out_byte = in_byte;
    } else {
        int p = f->ptr[j];
        out_byte = f->buf[j][p];
        f->buf[j][p] = in_byte;
        if (++p >= len) p = 0;
        f->ptr[j] = p;
    }
    if (++f->branch >= 12) f->branch = 0;
    return out_byte;
}

static uint8_t g_prbs[8 * 188];
static void prbs_init(void) {
    uint8_t reg[15] = {1,0,0,1,0,1,0,1,0,0,0,0,0,0,0};
    for (int pkt = 0; pkt < 8; ++pkt) {
        for (int b = 0; b < 188; ++b) {
            uint8_t mask = 0;
            if (!(pkt == 0 && b == 0)) {
                for (int bit = 0; bit < 8; ++bit) {
                    uint8_t fb = reg[13] ^ reg[14];
                    for (int k = 14; k > 0; --k) reg[k] = reg[k - 1];
                    reg[0] = fb;
                    mask = (uint8_t)((mask << 1) | fb);
                }
                if (b == 0) mask = 0;
            }
            g_prbs[pkt * 188 + b] = mask;
        }
    }
}

// ============================================================================
// Streaming TS Deframer + UDP / HTTP / File Output
// ============================================================================
typedef struct {
    uint8_t  bit_buf[204 * 8 * 24];
    size_t   bit_len;
    int      locked;
    int      forney_warm;
    int      sf_synced;
    int      sf_idx;
    int      bad_streak;
    uint8_t  pkt204[204];
    int      pkt_pos;
    ForneyDeint forney;

    FILE*    out_file;
    int      udp_sock;
    struct sockaddr_in udp_dst;
    uint8_t  tx_buf[7 * 188];
    int      tx_fill;
    uint8_t  http_buf[28 * 188]; // 5,264 B (~10 ms @ 4.5 Mbps) -> 4x fewer HTTP mutex/send syscalls
    int      http_fill;
    uint8_t  rep_buf[7 * 188];   // repeater feed to the TX daemon (see g_repeat_out)
    int      rep_fill;

    uint64_t ok_pkts;
    uint64_t bad_pkts;
    uint64_t rs_bytes;
} TsPipeline;

static void repeat_send(TsPipeline* ts) {
    if (ts->rep_fill <= 0) return;
    if (g_repeat_sock >= 0) {
        (void)sendto(g_repeat_sock, ts->rep_buf, (size_t)ts->rep_fill, 0,
                     (struct sockaddr*)&g_repeat_dst, sizeof(g_repeat_dst));
    }
    ts->rep_fill = 0;
}

static void ts_emit_packet(TsPipeline* ts, const uint8_t pkt[188]) {
    pts_probe_pkt(pkt);
    ts_probe_pkt(&g_ts_probe, pkt);
    if (g_repeat_out && g_web.ts_locked) {
        memcpy(&ts->rep_buf[ts->rep_fill], pkt, 188);
        ts->rep_fill += 188;
        g_repeat_pkts++;
        if (ts->rep_fill == 7 * 188) repeat_send(ts);
    } else if (ts->rep_fill > 0) {
        ts->rep_fill = 0;   // lock lost or repeater off: drop the partial datagram
    }
    if (ts->out_file) {
        fwrite(pkt, 1, 188, ts->out_file);
    }
    if (ts->udp_sock >= 0) {
        memcpy(&ts->tx_buf[ts->tx_fill], pkt, 188);
        ts->tx_fill += 188;
        if (ts->tx_fill == 7 * 188) {
            (void)sendto(ts->udp_sock, ts->tx_buf, sizeof(ts->tx_buf), 0,
                         (struct sockaddr*)&ts->udp_dst, sizeof(ts->udp_dst));
            ts->tx_fill = 0;
        }
    }
    if (g_web.port > 0) {
        memcpy(&ts->http_buf[ts->http_fill], pkt, 188);
        ts->http_fill += 188;
        if (ts->http_fill == 28 * 188) {
            web_broadcast_ts(&g_web, ts->http_buf, sizeof(ts->http_buf));
            ts->http_fill = 0;
        }
    }
}

static void ts_flush_tx(TsPipeline* ts) {
    if (g_repeat_out) repeat_send(ts);
    if (ts->tx_fill > 0 && ts->udp_sock >= 0) {
        (void)sendto(ts->udp_sock, ts->tx_buf, (size_t)ts->tx_fill, 0,
                     (struct sockaddr*)&ts->udp_dst, sizeof(ts->udp_dst));
        ts->tx_fill = 0;
    }
    if (ts->http_fill > 0) {
        web_broadcast_ts(&g_web, ts->http_buf, (size_t)ts->http_fill);
        ts->http_fill = 0;
    }
}

static void t2_on_ts_pkt(const uint8_t pkt[188], void* user) {
    TsPipeline* ts = (TsPipeline*)user;
    if (!ts || !pkt) return;
    __atomic_add_fetch(&ts->ok_pkts, 1ULL, __ATOMIC_RELAXED);
    ts_emit_packet(ts, pkt);
}

// Dedicated async Core-1 PLP LDPC/BCH/TS worker with 4-slot zero-copy ring so Core-0 RX DMA + EQ never stalls or drops frames
#define T2_PLP_RING_SLOTS 4

typedef struct {
    dvbt2_plp_cell_t* buf;
    uint8_t           mod;
    uint8_t           cod;
    uint8_t           rate_idx;
    uint16_t          n_fec;
    size_t            n_cells;
} T2PlpJob;

typedef struct {
    dvbt2_rx_t*       dec;
    dvbt2_plp_cell_t* alloc_bufs[T2_PLP_RING_SLOTS];
    dvbt2_plp_cell_t* free_stk[T2_PLP_RING_SLOTS + 1];
    int               free_top;
    T2PlpJob          q[T2_PLP_RING_SLOTS];
    int               q_rd, q_wr, q_cnt;
    pthread_t         thr;
    int               started;
    pthread_mutex_t   mtx;
    pthread_cond_t    cv;
    int               stop;
    float             mer_db;
    float             ldpc_avg_iter;
    uint64_t          frames_ok;
    uint64_t          fec_ok;
    uint64_t          fec_fail;
    uint64_t          bch_fixes;
    uint64_t          ts_pkts;
    uint64_t          ts_crc_err;
    uint64_t          plp_drops;
} T2PlpWorker;

static void* t2_plp_worker_fn(void* arg) {
    T2PlpWorker* w = (T2PlpWorker*)arg;
    // Demote async PLP LDPC worker out of inherited SCHED_FIFO so it never starves
    // real-time RX or TX DMA threads on dual-core Cortex-A9 during full-duplex operation!
    {
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
        (void)iio_dma_pin_cpu(1);
    }
    for (;;) {
        T2PlpJob job;
        pthread_mutex_lock(&w->mtx);
        while (w->q_cnt == 0 && !w->stop) {
            pthread_cond_wait(&w->cv, &w->mtx);
        }
        if (w->stop) {
            pthread_mutex_unlock(&w->mtx);
            break;
        }
        job = w->q[w->q_rd];
        w->q_rd = (w->q_rd + 1) % T2_PLP_RING_SLOTS;
        w->q_cnt--;
        pthread_mutex_unlock(&w->mtx);

        w->dec->mod            = job.mod;
        w->dec->cod            = job.cod;
        w->dec->rate_idx       = job.rate_idx;
        w->dec->n_fec          = job.n_fec;
        w->dec->plp_cells_need = job.n_cells;
        w->dec->plp_cells      = job.buf;
        dvbt2_rx_ensure_plp_tables(w->dec, w->dec->mod, w->dec->rate_idx);
        dvbt2_rx_decode_plp_frame(w->dec);
        w->dec->plp_cells      = w->dec->plp_cells_own;

        pthread_mutex_lock(&w->mtx);
        w->mer_db        = w->dec->mer_db;
        w->ldpc_avg_iter = w->dec->ldpc_avg_iter;
        w->frames_ok     = w->dec->frames_ok;
        w->fec_ok        = w->dec->fec_ok;
        w->fec_fail      = w->dec->fec_fail;
        w->bch_fixes     = w->dec->bch_fixed_bits;
        w->ts_pkts       = w->dec->ts_packets_out;
        w->ts_crc_err    = w->dec->ts_crc_err;
        if (w->free_top < T2_PLP_RING_SLOTS + 1) w->free_stk[w->free_top++] = job.buf;
        pthread_mutex_unlock(&w->mtx);
    }
    return NULL;
}

static void t2_plp_handoff_cb(dvbt2_rx_t* rx, void* user) {
    T2PlpWorker* w = (T2PlpWorker*)user;
    if (!w || !w->dec || !rx) return;
    size_t n = rx->plp_cells_need;
    if (n == 0 || n > DVBT2_RX_MAX_PLP_CELLS) { rx->plp_ready = 0; return; }
    pthread_mutex_lock(&w->mtx);
    if (!w->stop && w->q_cnt < T2_PLP_RING_SLOTS && w->free_top > 0) {
        // Zero-copy O(1) buffer swap: hand filled buffer to worker, give rx a free buffer
        dvbt2_plp_cell_t* next_rx_buf = w->free_stk[--w->free_top];
        T2PlpJob* j = &w->q[w->q_wr];
        j->buf      = rx->plp_cells;
        j->mod      = rx->mod;
        j->cod      = rx->cod;
        j->rate_idx = rx->rate_idx;
        j->n_fec    = rx->n_fec;
        j->n_cells  = n;
        rx->plp_cells = next_rx_buf;
        w->q_wr = (w->q_wr + 1) % T2_PLP_RING_SLOTS;
        w->q_cnt++;
        pthread_cond_signal(&w->cv);
    } else if (!w->stop) {
        w->plp_drops++;
    }
    pthread_mutex_unlock(&w->mtx);
    rx->plp_ready = 0;
}

static T2PlpWorker* t2_plp_worker_create(TsPipeline* ts) {
    T2PlpWorker* w = (T2PlpWorker*)calloc(1, sizeof(T2PlpWorker));
    if (!w) return NULL;
    w->dec = (dvbt2_rx_t*)malloc(sizeof(dvbt2_rx_t));
    if (!w->dec) { free(w); return NULL; }
    dvbt2_rx_init(w->dec, t2_on_ts_pkt, ts);
    for (int i = 0; i < T2_PLP_RING_SLOTS; ++i) {
        w->alloc_bufs[i] = (dvbt2_plp_cell_t*)malloc(DVBT2_RX_MAX_PLP_CELLS * sizeof(dvbt2_plp_cell_t));
        if (!w->alloc_bufs[i]) {
            for (int j = 0; j < i; ++j) free(w->alloc_bufs[j]);
            free(w->dec);
            free(w);
            return NULL;
        }
        w->free_stk[w->free_top++] = w->alloc_bufs[i];
    }
    pthread_mutex_init(&w->mtx, NULL);
    pthread_cond_init(&w->cv, NULL);
    if (pthread_create(&w->thr, NULL, t2_plp_worker_fn, w) != 0) {
        pthread_cond_destroy(&w->cv);
        pthread_mutex_destroy(&w->mtx);
        for (int i = 0; i < T2_PLP_RING_SLOTS; ++i) free(w->alloc_bufs[i]);
        free(w->dec);
        free(w);
        return NULL;
    }
    w->started = 1;
    return w;
}

static void t2_plp_worker_destroy(T2PlpWorker** pw, dvbt2_rx_t* rx_owner) {
    if (!pw || !*pw) return;
    T2PlpWorker* w = *pw;
    if (w->started) {
        pthread_mutex_lock(&w->mtx);
        w->stop = 1;
        pthread_cond_signal(&w->cv);
        pthread_mutex_unlock(&w->mtx);
        pthread_join(w->thr, NULL);
        w->started = 0;
    }
    if (rx_owner) rx_owner->plp_cells = rx_owner->plp_cells_own;
    pthread_cond_destroy(&w->cv);
    pthread_mutex_destroy(&w->mtx);
    for (int i = 0; i < T2_PLP_RING_SLOTS; ++i) free(w->alloc_bufs[i]);
    if (w->dec) free(w->dec);
    free(w);
    *pw = NULL;
}

// Asynchronous Core-1 zero-drop ping-pong double-buffered burst worker for Analog NTSC
// (AM-VSB @ 9.6 MSPS & FM-ATV @ 14.4 MSPS). Core 0 drains RX DMA at <4% CPU into
// burst_buf[wr_idx] while Core 1 simultaneously runs NEON demod + integer AAN NEON JPEG
// encoding on burst_buf[rd_idx] with zero pipeline bubbles (~25-28 fps in HW-DSP mode!).
typedef struct {
    pthread_t       thr;
    pthread_mutex_t mtx;
    pthread_cond_t  cv;
    int             started;
    int             stop;
    int             busy;
    int             pending;
    int             rd_idx;
    int             wr_idx;
    NtscDemod*      dem;
    int             hw_cvbs;   // 1 = burst_buf holds 2:1 packed 16-bit CVBS samples from FPGA ntsc_rx_dsp
    int16_t*        burst_buf[2];
    size_t          cap_iq;
    size_t          target_iq;
    size_t          fill_iq;
    size_t          work_iq;
    size_t          pending_iq;
} NtscBurstWorker;

static void* ntsc_burst_worker_fn(void* arg) {
    NtscBurstWorker* w = (NtscBurstWorker*)arg;
    iio_dma_set_normal();
    (void)iio_dma_pin_cpu(1);
    for (;;) {
        pthread_mutex_lock(&w->mtx);
        while (!w->busy && !w->stop) {
            pthread_cond_wait(&w->cv, &w->mtx);
        }
        if (w->stop) {
            pthread_mutex_unlock(&w->mtx);
            break;
        }
        int ri = w->rd_idx;
        size_t n_iq = w->work_iq;
        int hw_c = w->hw_cvbs;
        pthread_mutex_unlock(&w->mtx);

        if (w->dem && w->burst_buf[ri] && n_iq > 0) {
            ntsc_demod_begin_burst(w->dem);
            if (hw_c) ntsc_demod_process_cvbs(w->dem, w->burst_buf[ri], n_iq * 2U);
            else      ntsc_demod_process_iq(w->dem, w->burst_buf[ri], n_iq);
        }

        pthread_mutex_lock(&w->mtx);
        if (w->pending && !w->stop) {
            // Zero-bubble handoff: immediately take pending buffer and return finished ri to Core 0!
            w->rd_idx     = w->wr_idx;
            w->work_iq    = w->pending_iq;
            w->wr_idx     = ri;
            w->pending    = 0;
            w->busy       = 1;
        } else {
            w->busy = 0;
        }
        pthread_mutex_unlock(&w->mtx);
    }
    return NULL;
}

static NtscBurstWorker* ntsc_burst_worker_create(NtscDemod* dem, size_t target_iq) {
    NtscBurstWorker* w = (NtscBurstWorker*)calloc(1, sizeof(*w));
    if (!w) return NULL;
    w->dem = dem;
    w->cap_iq = target_iq + 65536U;
    w->target_iq = target_iq;
    w->wr_idx = 0;
    w->rd_idx = 1;
    w->burst_buf[0] = (int16_t*)malloc(w->cap_iq * 2U * sizeof(int16_t));
    w->burst_buf[1] = (int16_t*)malloc(w->cap_iq * 2U * sizeof(int16_t));
    if (!w->burst_buf[0] || !w->burst_buf[1]) {
        free(w->burst_buf[0]); free(w->burst_buf[1]); free(w);
        return NULL;
    }
    pthread_mutex_init(&w->mtx, NULL);
    pthread_cond_init(&w->cv, NULL);
    if (pthread_create(&w->thr, NULL, ntsc_burst_worker_fn, w) != 0) {
        pthread_cond_destroy(&w->cv);
        pthread_mutex_destroy(&w->mtx);
        free(w->burst_buf[0]);
        free(w->burst_buf[1]);
        free(w);
        return NULL;
    }
    w->started = 1;
    return w;
}

static void ntsc_burst_worker_destroy(NtscBurstWorker** pw) {
    if (!pw || !*pw) return;
    NtscBurstWorker* w = *pw;
    if (w->started) {
        pthread_mutex_lock(&w->mtx);
        w->stop = 1;
        pthread_cond_signal(&w->cv);
        pthread_mutex_unlock(&w->mtx);
        pthread_join(w->thr, NULL);
        w->started = 0;
    }
    pthread_cond_destroy(&w->cv);
    pthread_mutex_destroy(&w->mtx);
    free(w->burst_buf[0]);
    free(w->burst_buf[1]);
    free(w);
    *pw = NULL;
}

static void ts_feed_locked_byte(TsPipeline* ts, uint8_t raw_b) {
    uint8_t db = forney_step(&ts->forney, raw_b);
    ts->pkt204[ts->pkt_pos++] = db;
    if (ts->pkt_pos < 204) return;
    ts->pkt_pos = 0;

    if (ts->forney_warm < 11) { ts->forney_warm++; return; }

    if (!ts->sf_synced) {
        if (ts->pkt204[0] == 0xB8) {
            ts->sf_synced = 1;
            ts->sf_idx = 0;
        } else {
            if (++ts->bad_streak > 16) { ts->locked = 0; ts->bit_len = 0; }
            return;
        }
    }

    int n_corr = rs204_decode(ts->pkt204);
    if (n_corr < 0) {
        ts->bad_pkts++;
        if (++ts->bad_streak >= 8) {
            ts->locked = 0;
            ts->sf_synced = 0;
            ts->bit_len = 0;
            return;
        }
    } else {
        ts->bad_streak = 0;
        ts->ok_pkts++;
        ts->rs_bytes += (uint64_t)n_corr;

        if (ts->sf_idx == 0) ts->pkt204[0] = 0x47;
        for (int i = 0; i < 188; ++i) ts->pkt204[i] ^= g_prbs[ts->sf_idx * 188 + i];
        ts_emit_packet(ts, ts->pkt204);
    }

    ts->sf_idx = (ts->sf_idx + 1) & 7;
}

static void ts_feed_bits(TsPipeline* ts, const uint8_t* bits, size_t n_bits) {
    size_t i = 0;
    while (i < n_bits) {
        if (!ts->locked) {
            const size_t acq_need = 204 * 8 * 16;
            size_t space = acq_need - ts->bit_len;
            size_t take = (n_bits - i < space) ? (n_bits - i) : space;
            memcpy(&ts->bit_buf[ts->bit_len], &bits[i], take);
            ts->bit_len += take;
            i += take;

            if (ts->bit_len >= acq_need) {
                int best_score = 0, best_off = 0;
                for (int boff = 0; boff < 8; ++boff) {
                    int n_bytes = (int)(ts->bit_len - (size_t)boff) / 8;
                    for (int off = 0; off < 204; ++off) {
                        int np = (n_bytes - off) / 204;
                        int h47 = 0, hb8 = 0;
                        for (int p = 0; p < np; ++p) {
                            int bi = boff + (off + p * 204) * 8;
                            uint8_t b = (uint8_t)(
                                (ts->bit_buf[bi]     << 7) | (ts->bit_buf[bi + 1] << 6) |
                                (ts->bit_buf[bi + 2] << 5) | (ts->bit_buf[bi + 3] << 4) |
                                (ts->bit_buf[bi + 4] << 3) | (ts->bit_buf[bi + 5] << 2) |
                                (ts->bit_buf[bi + 6] << 1) |  ts->bit_buf[bi + 7]);
                            if (b == 0x47) h47++;
                            else if (b == 0xB8) hb8++;
                        }
                        if (h47 > hb8 * 2 && (h47 + hb8) > best_score) {
                            best_score = h47 + hb8;
                            best_off = boff + off * 8;
                        }
                    }
                }

                if (best_score >= 12) {
                    ts->locked = 1;
                    ts->forney_warm = 0;
                    ts->sf_synced = 0;
                    ts->bad_streak = 0;
                    ts->pkt_pos = 0;
                    forney_reset(&ts->forney);

                    size_t rem = ts->bit_len - (size_t)best_off;
                    size_t full_bytes = rem / 8;
                    for (size_t b_idx = 0; b_idx < full_bytes; ++b_idx) {
                        size_t bi = (size_t)best_off + b_idx * 8;
                        uint8_t bv = (uint8_t)(
                            (ts->bit_buf[bi]     << 7) | (ts->bit_buf[bi + 1] << 6) |
                            (ts->bit_buf[bi + 2] << 5) | (ts->bit_buf[bi + 3] << 4) |
                            (ts->bit_buf[bi + 4] << 3) | (ts->bit_buf[bi + 5] << 2) |
                            (ts->bit_buf[bi + 6] << 1) |  ts->bit_buf[bi + 7]);
                        ts_feed_locked_byte(ts, bv);
                        if (!ts->locked) break;
                    }
                    if (ts->locked) {
                        size_t tail = rem - full_bytes * 8;
                        memmove(ts->bit_buf, &ts->bit_buf[(size_t)best_off + full_bytes * 8], tail);
                        ts->bit_len = tail;
                    }
                } else {
                    size_t drop = 204 * 8 * 8;
                    memmove(ts->bit_buf, &ts->bit_buf[drop], ts->bit_len - drop);
                    ts->bit_len -= drop;
                }
            }
        } else {
            // Fast 8-bit direct pack when byte-aligned (99.9% of locked steady-state)
            while (ts->bit_len == 0 && i + 8 <= n_bits && ts->locked) {
                uint8_t bv = (uint8_t)(
                    (bits[i + 0] << 7) | (bits[i + 1] << 6) |
                    (bits[i + 2] << 5) | (bits[i + 3] << 4) |
                    (bits[i + 4] << 3) | (bits[i + 5] << 2) |
                    (bits[i + 6] << 1) |  bits[i + 7]);
                i += 8;
                ts_feed_locked_byte(ts, bv);
            }
            while (i < n_bits && ts->locked) {
                ts->bit_buf[ts->bit_len++] = bits[i++];
                if (ts->bit_len == 8) {
                    uint8_t bv = (uint8_t)(
                        (ts->bit_buf[0] << 7) | (ts->bit_buf[1] << 6) |
                        (ts->bit_buf[2] << 5) | (ts->bit_buf[3] << 4) |
                        (ts->bit_buf[4] << 3) | (ts->bit_buf[5] << 2) |
                        (ts->bit_buf[6] << 1) |  ts->bit_buf[7]);
                    ts->bit_len = 0;
                    ts_feed_locked_byte(ts, bv);
                    break; // return to fast aligned loop above
                }
            }
        }
    }
}

// ============================================================================
// Dual-Core Parallel Viterbi Worker Pool + Ordered Stage-2 TS Pipeline
// ============================================================================
// Both Cortex-A9 cores run NEON Viterbi in parallel on overlapped 32,768-pair
// chunks (96-pair pre-overlap + 64-pair post-lookahead = 0.49% overhead, 100%
// bit-exact continuity), while Stage-2 consumes completed slots strictly in
// sequence order for Forney + RS(204,188) + PRBS + UDP/HTTP streaming!
#define PIPE_SLOTS      64
#define NUM_VIT_WORKERS 2
#define CHUNK_PAIRS     16384
#define SLOT_IN_PAIRS   (VIT_PRE + CHUNK_PAIRS + VIT_POST)

enum { SLOT_FREE = 0, SLOT_PENDING = 1, SLOT_WORKING = 2, SLOT_DONE = 3 };

typedef struct {
    int      state;
    int8_t   soft_xy[SLOT_IN_PAIRS * 2];
    size_t   pre_len;
    size_t   payload_len;
    size_t   post_len;
    uint8_t  bits[CHUNK_PAIRS];
    size_t   n_bits;
    int      fec_rate_23; // 0 = Rate 1/2 (no puncturing), 1 = Rate 2/3 (odd-pair X punctured)
    uint32_t pv_err;      // Pre-Viterbi hard-decision mismatches for this chunk
    uint32_t pv_bits;     // Pre-Viterbi transmitted coded bits compared for this chunk
    int      reset_sync;  // 1 = new file loop iteration (reset deframer)
} PipeSlot;

typedef struct {
    pthread_mutex_t mtx;
    pthread_cond_t  can_submit;
    pthread_cond_t  can_work;
    pthread_cond_t  can_consume;
    PipeSlot        slots[PIPE_SLOTS];
    uint64_t        next_submit;   // Monotonic sequence of next slot to fill
    uint64_t        next_work;     // Monotonic sequence of next pending slot for workers
    uint64_t        next_consume;  // Monotonic sequence of next slot for Stage-2
    int             eof;

    TsPipeline*     ts;
    int             web_port;
    double          t_vit_cpu_total;
    double          t_acs_total;       // Viterbi decode proper
    double          t_ber_total;       // pre-Viterbi BER estimate
    double          t_stage2_total;
    double          t_start;
    uint64_t        pairs_processed_hint;
    int             max_slots_used;
    uint64_t        full_stalls;
} DualCorePipe;

static void pipe_init(DualCorePipe* q, TsPipeline* ts, int web_port, double t_start) {
    memset(q, 0, sizeof(*q));
    pthread_mutex_init(&q->mtx, NULL);
    pthread_cond_init(&q->can_submit, NULL);
    pthread_cond_init(&q->can_work, NULL);
    pthread_cond_init(&q->can_consume, NULL);
    q->ts = ts;
    q->web_port = web_port;
    q->t_start = t_start;
}

static void pipe_destroy(DualCorePipe* q) {
    pthread_mutex_destroy(&q->mtx);
    pthread_cond_destroy(&q->can_submit);
    pthread_cond_destroy(&q->can_work);
    pthread_cond_destroy(&q->can_consume);
}

// ----------------------------------------------------------------------------
// Live pre-Viterbi bit error rate: re-encode each decoded chunk (K=7, G1=171, G2=133 octal,
// same register layout as the decoder tables: newest input at bit 6) and compare with the
// hard decisions of the soft input (a coded 1 is a negative soft value). Only inserted
// Rate-2/3 X2 puncture erasures (odd payload pair index k) and the first 6 bits of a chunk
// (encoder warm-up) are skipped. Committed in ordered Stage-2 only while TS is locked.
// ----------------------------------------------------------------------------
static pthread_mutex_t g_pv_mtx = PTHREAD_MUTEX_INITIALIZER;
static uint64_t g_pv_err = 0, g_pv_bits = 0;      // running totals (status computes windows)
static uint64_t g_pv_gen = 0;

static void pv_ber_chunk(const int8_t* soft_xy, size_t pre_len, const uint8_t* bits, size_t n,
                         int fec_rate_23, uint32_t* out_err, uint32_t* out_bits) {
    *out_err = 0;
    *out_bits = 0;
    if (n < 16) return;
    uint32_t err = 0, cmp = 0;
    uint8_t state = 0;
    for (size_t k = 0; k < n; ++k) {
        uint8_t reg = (uint8_t)(((bits[k] & 1) << 6) | state);
        state = (uint8_t)(reg >> 1);
        if (k < 6) continue;
        uint8_t ox = parity7(reg & 0x79), oy = parity7(reg & 0x5B);
        int8_t sx = soft_xy[2 * (pre_len + k)], sy = soft_xy[2 * (pre_len + k) + 1];
        if (!fec_rate_23 || (k & 1U) == 0U) { cmp++; err += (uint32_t)((sx < 0) != ox); }
        cmp++; err += (uint32_t)((sy < 0) != oy);
    }
    *out_err = err;
    *out_bits = cmp;
}

static void* vit_worker_fn(void* arg) {
    DualCorePipe* q = (DualCorePipe*)arg;
    ViterbiWorkspace* ws = NULL;
    if (posix_memalign((void**)&ws, 64, sizeof(ViterbiWorkspace)) != 0 || !ws) {
        return NULL;
    }

    for (;;) {
        pthread_mutex_lock(&q->mtx);
        while (q->next_work == q->next_submit && !q->eof) {
            pthread_cond_wait(&q->can_work, &q->mtx);
        }
        if (q->next_work == q->next_submit && q->eof) {
            pthread_mutex_unlock(&q->mtx);
            break;
        }
        uint64_t seq = q->next_work++;
        PipeSlot* s = &q->slots[seq % PIPE_SLOTS];
        s->state = SLOT_WORKING;
        pthread_mutex_unlock(&q->mtx);

        double t0 = now_sec();
        s->n_bits = vit_decode_chunk(ws, s->soft_xy, s->pre_len, s->payload_len, s->post_len, s->bits);
        double ta = now_sec();
        // The BER estimate re-encodes every decoded bit in a scalar loop: sample 1 chunk in g_pv_every
        s->pv_err = 0;
        s->pv_bits = 0;
        if (g_pv_every <= 1 || (seq % (uint64_t)g_pv_every) == 0)
            pv_ber_chunk(s->soft_xy, s->pre_len, s->bits, s->n_bits, s->fec_rate_23, &s->pv_err, &s->pv_bits);
        double t1 = now_sec();

        pthread_mutex_lock(&q->mtx);
        q->t_vit_cpu_total += (t1 - t0);
        q->t_acs_total += (ta - t0);
        q->t_ber_total += (t1 - ta);
        s->state = SLOT_DONE;
        if (seq == q->next_consume) {
            pthread_cond_signal(&q->can_consume);
        }
        pthread_mutex_unlock(&q->mtx);
    }

    free(ws);
    return NULL;
}

// Receiver housekeeping shared by the decoder paths and rx_housekeeping_fn (1 Hz)
static pthread_mutex_t g_perf_file_mtx = PTHREAD_MUTEX_INITIALIZER;
static volatile double   g_perf_last_write   = 0.0;  // now_sec() of the last /tmp/dvbt_rx_perf.json write
static volatile double   g_rx_last_stats     = 0.0;  // last time a decoder path published stats (data flowing)
static volatile uint64_t g_adc_dma_ovf       = 0;    // 1 s intervals in which the ADC DMA overflow latch was set
static volatile int      g_adc_ovf_ok        = 0;    // axi_ad9361 REG_DMA_STATUS readable on this board
static volatile int      g_rx_fill_pct10     = -1;   // IIO RX DMA ring fill in 0.1 %, -1 = unknown
static volatile uint32_t g_rx_dma_ring_bytes = 0;    // num_blocks * block_size of the open RX DMA ring

// 1 Hz receiver stats for the TX daemon's /api/perf (board "task manager"). Written to tmpfs and renamed into
// place so a reader never sees a partial file; read locally, so it works with access control enabled.
static void rx_write_perf_file(int ts_locked, uint64_t okp, uint64_t badp, uint64_t rsf, double ts_mbps, double fec_mbps,
                               double vit_mbps, double st2_mbps, int p_used, int p_max, uint64_t p_st,
                               double proc_cpu, long rss_kb) {
    static uint64_t e_last = 0, n_last = 0;
    pthread_mutex_lock(&g_perf_file_mtx);   // decoder path and housekeeping thread both write
    pthread_mutex_lock(&g_pv_mtx);
    uint64_t e = g_pv_err, nb = g_pv_bits;
    double cpu_tot = g_cpu_pct_total, cpu_main = g_cpu_pct_main;
    double cpu_acs = g_cpu_pct_acs, cpu_ber = g_cpu_pct_ber, cpu_st2 = g_cpu_pct_stage2;
    pthread_mutex_unlock(&g_pv_mtx);
    uint64_t de = e - e_last, dn = nb - n_last;
    e_last = e; n_last = nb;
    double ber = (ts_locked && dn >= 10000) ? (double)de / (double)dn : -1.0;
    double snr = -99.0;
    if (ber > 1e-7 && ber < 0.45) {
        double lo = -10.0, hi = 30.0;
        for (int it = 0; it < 40; ++it) {
            double mid = 0.5 * (lo + hi);
            if (0.5 * erfc(sqrt(pow(10.0, mid / 10.0)) / sqrt(2.0)) > ber) lo = mid; else hi = mid;
        }
        snr = 0.5 * (lo + hi);
    }
    // Tuning / AGC from the 1 Hz sysfs cache (the same values /api/status reports)
    long long freq_hz = g_cached_freq_hz;
    long bw_hz = g_cached_bw_hz, fs_hz = g_cached_fs_hz;
    double gain_db = g_cached_gain_db, rssi_db = 0.0;
    char gmode[32] = "";
    int net_lock = 0;
    sysfs_cache_get(&g_web, &freq_hz, &bw_hz, &fs_hz, gmode, sizeof(gmode), &gain_db, &rssi_db, &net_lock);
    // Raw PL counters for /api/perf "fpga" (the TX daemon's sampler turns them into rates)
    unsigned fsym = 0, fwords = 0;
    int fdec3 = 0, have_f = 0, hwfec = 0;
    if (g_web.fpga && g_web.fpga->regs) {
        fsym = g_web.fpga->regs[REG_SYM_COUNT];
        fwords = g_web.fpga->regs[REG_DMA_WORDS];   // soft-bit words, or 47 TS words/packet in HW FEC mode
        fdec3 = g_web.fpga->decim3 ? 1 : 0;
        hwfec = g_web.fpga->hw_fec_en ? 1 : 0;
        have_f = 1;
    }
    pthread_mutex_lock(&g_web.stats_lock);
    int gi_s = g_web.gi_sel;
    pthread_mutex_unlock(&g_web.stats_lock);
    // Optional fields: only what this board can actually measure
    char extra[96] = "";
    int xp = 0;
    if (g_adc_ovf_ok)
        xp += snprintf(extra + xp, sizeof(extra) - (size_t)xp, "\"dma_overflows\":%llu,",
                       (unsigned long long)g_adc_dma_ovf);
    if (g_rx_fill_pct10 >= 0 && xp < (int)sizeof(extra))
        xp += snprintf(extra + xp, sizeof(extra) - (size_t)xp, "\"dma_fill_pct\":%.1f,", g_rx_fill_pct10 / 10.0);
    char j[1400];
    int n = snprintf(j, sizeof(j),
                     "{%s\"ts_locked\":%s,\"hw_fec\":%s,\"freq_hz\":%lld,\"bw_hz\":%ld,\"fs_hz\":%ld,\"gi_sel\":%d,"
                     "\"fpga_present\":%d,\"fpga_decim3\":%d,\"fpga_sym_count\":%u,\"fpga_dma_words\":%u,\"gain_db\":%.1f,\"rssi_db\":%.2f,"
                     "\"rf_port\":%d,\"fec_rate\":\"%s\",\"ok_pkts\":%llu,"
                     "\"bad_pkts\":%llu,\"rs_fixes\":%llu,\"ts_mbps\":%.3f,\"fec_mbps\":%.3f,\"vit_mbps\":%.2f,"
                     "\"stage2_mbps\":%.2f,\"pipe_used\":%d,\"pipe_max\":%d,\"pipe_cap\":%d,\"pipe_stalls\":%llu,"
                     "\"pre_vit_ber\":%.3e,\"snr_est_db\":%.1f,\"proc_cpu_pct\":%.1f,\"rss_kb\":%ld,"
                     "\"cpu\":{\"total_pct\":%.0f,\"main_pct\":%.0f,\"viterbi_pct\":%.0f,\"ber_pct\":%.0f,"
                     "\"stage2_pct\":%.0f,\"ber_every\":%d}}\n",
                     extra, ts_locked ? "true" : "false", hwfec ? "true" : "false", freq_hz, bw_hz, fs_hz, gi_s, have_f, fdec3, fsym, fwords,
                     gain_db, rssi_db, g_rf_port == 2 ? 2 : 1,
                     fec_rate_text(), (unsigned long long)okp, (unsigned long long)badp,
                     (unsigned long long)rsf, ts_mbps, fec_mbps, vit_mbps, st2_mbps, p_used, p_max, PIPE_SLOTS,
                     (unsigned long long)p_st, ber, snr, proc_cpu, rss_kb, cpu_tot, cpu_main,
                     cpu_acs, cpu_ber, cpu_st2, g_pv_every);
    if (n > 0 && n < (int)sizeof(j)) {
        FILE* f = fopen("/tmp/.dvbt_rx_perf.tmp", "w");
        if (f) {
            size_t w = fwrite(j, 1, (size_t)n, f);
            fclose(f);
            if (w == (size_t)n) (void)rename("/tmp/.dvbt_rx_perf.tmp", "/tmp/dvbt_rx_perf.json");
        }
    }
    g_perf_last_write = now_sec();
    pthread_mutex_unlock(&g_perf_file_mtx);
}

// axi_ad9361 ADC common registers (cf-ad9361-lpc): REG_DMA_STATUS (0x88) bit 2 = DMA overflow, sticky, W1C
#define AD9361_ADC_BASE      0x79020000U
#define AD9361_REG_DMA_STAT  (0x88U / 4U)
#define AD9361_DMA_OVF_BIT   0x4U

// 1 Hz housekeeping that runs whether or not data is flowing:
//  - no decoder stats for 1.5 s (no signal / no DMA data): report unlocked with zero rates instead of the
//    last "locked" state, and keep /tmp/dvbt_rx_perf.json fresh so /api/perf never shows a stale receiver;
//  - count ADC DMA overflows from the hardware latch (cleared at start, then once per interval it is set);
//  - IIO RX ring fill from the buffer's data_available.
static void* rx_housekeeping_fn(void* arg) {
    (void)arg;
    volatile uint32_t* adc = NULL;
    int mfd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (mfd >= 0) {
        void* p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, AD9361_ADC_BASE);
        if (p != MAP_FAILED) {
            uint32_t ver = ((volatile uint32_t*)p)[0];     // ADC common VERSION, e.g. 0x000A0300 (10.3)
            if (ver != 0U && ver != 0xFFFFFFFFU && (ver >> 16) >= 8U && (ver >> 16) <= 20U) {
                adc = (volatile uint32_t*)p;
                adc[AD9361_REG_DMA_STAT] = AD9361_DMA_OVF_BIT;   // drop the overflow latched before we started
                g_adc_ovf_ok = 1;
            } else {
                munmap(p, 0x1000);
            }
        }
        close(mfd);
    }
    char da_path[96] = "";
    for (int i = 0; i < 16 && !da_path[0]; ++i) {
        char np[96], nm[64] = "";
        snprintf(np, sizeof(np), "/sys/bus/iio/devices/iio:device%d/name", i);
        FILE* nf = fopen(np, "r");
        if (!nf) continue;
        if (fgets(nm, sizeof(nm), nf) && strncmp(nm, "cf-ad9361-lpc", 13) == 0)
            snprintf(da_path, sizeof(da_path), "/sys/bus/iio/devices/iio:device%d/buffer/data_available", i);
        fclose(nf);
    }
    struct rusage ru0;
    getrusage(RUSAGE_SELF, &ru0);
    double last_ru = (double)ru0.ru_utime.tv_sec + ru0.ru_utime.tv_usec * 1e-6 + (double)ru0.ru_stime.tv_sec + ru0.ru_stime.tv_usec * 1e-6;
    double last_t = now_sec();
    uint32_t last_rseq = __atomic_load_n(&g_rx_restart_seq, __ATOMIC_RELAXED);
    while (!g_stop) {
        for (int slp = 0; slp < 10 && !g_stop; ++slp) {
            struct timespec sl = {0, 100000000L}; // 100 ms steps for responsive shutdown join
            nanosleep(&sl, NULL);
        }
        if (g_stop) break;
        uint32_t cur_rseq = __atomic_load_n(&g_rx_restart_seq, __ATOMIC_RELAXED);
        if (adc && (adc[AD9361_REG_DMA_STAT] & AD9361_DMA_OVF_BIT)) {
            if (cur_rseq == last_rseq) {
                g_adc_dma_ovf = g_adc_dma_ovf + 1;
            }
            adc[AD9361_REG_DMA_STAT] = AD9361_DMA_OVF_BIT;
        }
        last_rseq = cur_rseq;
        if (da_path[0] && g_rx_dma_ring_bytes > 0U) {
            FILE* df = fopen(da_path, "r");
            long avail = -1;
            if (df) {
                if (fscanf(df, "%ld", &avail) != 1) avail = -1;
                fclose(df);
            }
            if (avail >= 0) {
                long pct10 = (long)((double)avail * 1000.0 / (double)g_rx_dma_ring_bytes + 0.5);
                g_rx_fill_pct10 = (int)(pct10 > 1000 ? 1000 : pct10);
            }
        }
        double now = now_sec();
        int idle = (now - g_rx_last_stats) > 1.5;
        uint64_t okp = 0, badp = 0, rsf = 0;
        pthread_mutex_lock(&g_web.stats_lock);
        if (idle) {
            g_web.ts_locked = 0;
            g_web.ts_mbps = 0.0;
            g_web.fec_mbps = 0.0;
            g_web.vit_mbps = 0.0;
            g_web.stage2_mbps = 0.0;
        }
        okp = g_web.ok_pkts; badp = g_web.bad_pkts; rsf = g_web.rs_fixes;
        pthread_mutex_unlock(&g_web.stats_lock);
        struct rusage ru;
        getrusage(RUSAGE_SELF, &ru);
        double rs = (double)ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + (double)ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6;
        double cpu = (now - last_t > 1e-3) ? (rs - last_ru) / (now - last_t) * 100.0 : 0.0;
        last_ru = rs; last_t = now;
        if (idle && (now - g_perf_last_write) > 1.2)
            rx_write_perf_file(0, okp, badp, rsf, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, cpu, ru.ru_maxrss);
    }
    if (adc) munmap((void*)adc, 0x1000);
    return NULL;
}

static void* stage2_thread_fn(void* arg) {
    DualCorePipe* q = (DualCorePipe*)arg;
    TsPipeline* ts = q->ts;
    double t_last_log = now_sec();
    uint64_t last_ok_pkts = 0;
    uint64_t last_pairs_hint = 0;
    double last_vit_cpu = 0.0;
    double last_st2_cpu = 0.0;
    struct rusage ru_prev;
    getrusage(RUSAGE_SELF, &ru_prev);
    double last_ru_sec = (double)ru_prev.ru_utime.tv_sec + (double)ru_prev.ru_utime.tv_usec * 1e-6
                       + (double)ru_prev.ru_stime.tv_sec + (double)ru_prev.ru_stime.tv_usec * 1e-6;
    double t_gi_stall_start = 0.0;
    double t_last_reacq = 0.0;
    double l_acs = 0.0, l_ber = 0.0, l_st2 = 0.0, l_main = 0.0, l_proc = proc_cpu_s();
    double t_last_perf = 0.0;

    for (;;) {
        pthread_mutex_lock(&q->mtx);
        for (;;) {
            if (q->next_consume < q->next_submit &&
                q->slots[q->next_consume % PIPE_SLOTS].state == SLOT_DONE) {
                break;
            }
            if (q->eof && q->next_consume == q->next_submit) {
                pthread_mutex_unlock(&q->mtx);
                return NULL;
            }
            pthread_cond_wait(&q->can_consume, &q->mtx);
        }
        uint64_t seq = q->next_consume;
        PipeSlot* s = &q->slots[seq % PIPE_SLOTS];
        size_t nb = s->n_bits;
        int do_reset = s->reset_sync;
        uint64_t pairs_hint = q->pairs_processed_hint;
        pthread_mutex_unlock(&q->mtx);

        double t0 = now_sec();
        int was_locked = ts->locked;
        if (do_reset) {
            ts->locked = 0;
            ts->bit_len = 0;
        }
        if (nb > 0) ts_feed_bits(ts, s->bits, nb);
        if (ts->locked && s->pv_bits > 0) {
            pthread_mutex_lock(&g_pv_mtx);
            g_pv_err += s->pv_err;
            g_pv_bits += s->pv_bits;
            pthread_mutex_unlock(&g_pv_mtx);
        } else if (do_reset || (was_locked && !ts->locked)) {
            pthread_mutex_lock(&g_pv_mtx);
            g_pv_gen++;
            pthread_mutex_unlock(&g_pv_mtx);
        }
        double t1 = now_sec();
        q->t_stage2_total += (t1 - t0);

        if (t1 - t_last_log >= 0.5) {
            double dt = t1 - t_last_log;
            uint64_t ok_delta = ts->ok_pkts - last_ok_pkts;
            uint64_t pairs_delta = pairs_hint - last_pairs_hint;
            double ts_mbps = (double)ok_delta * 188.0 * 8.0 / dt / 1e6;
            double fec_mbps = (double)pairs_delta / dt / 1e6;
            {
                pthread_mutex_lock(&q->mtx);
                double c_acs = q->t_acs_total, c_ber = q->t_ber_total;
                pthread_mutex_unlock(&q->mtx);
                double c_st2 = q->t_stage2_total, c_proc = proc_cpu_s();
                pthread_mutex_lock(&g_pv_mtx);
                double c_main = g_cpu_main_s;
                g_cpu_pct_acs    = 100.0 * (c_acs - l_acs) / dt;
                g_cpu_pct_ber    = 100.0 * (c_ber - l_ber) / dt;
                g_cpu_pct_stage2 = 100.0 * (c_st2 - l_st2) / dt;
                g_cpu_pct_main   = 100.0 * (c_main - l_main) / dt;
                g_cpu_pct_total  = 100.0 * (c_proc - l_proc) / dt;
                pthread_mutex_unlock(&g_pv_mtx);
                l_acs = c_acs; l_ber = c_ber; l_st2 = c_st2; l_main = c_main; l_proc = c_proc;
            }
            last_ok_pkts = ts->ok_pkts;
            last_pairs_hint = pairs_hint;
            t_last_log = t1;

            pthread_mutex_lock(&q->mtx);
            double vit_now = q->t_vit_cpu_total;
            int p_used = (int)(q->next_submit - q->next_consume);
            int p_max  = q->max_slots_used;
            uint64_t p_st = q->full_stalls;
            pthread_mutex_unlock(&q->mtx);

            double dvit = vit_now - last_vit_cpu;
            double dst2 = q->t_stage2_total - last_st2_cpu;
            last_vit_cpu = vit_now;
            last_st2_cpu = q->t_stage2_total;
            double vit_mbps = (dvit > 1e-6) ? ((double)pairs_delta / dvit / 1e6) : 0.0;
            double st2_mbps = (dst2 > 1e-6) ? ((double)pairs_delta / dst2 / 1e6) : 0.0;

            struct rusage ru_now;
            getrusage(RUSAGE_SELF, &ru_now);
            double ru_sec = (double)ru_now.ru_utime.tv_sec + (double)ru_now.ru_utime.tv_usec * 1e-6
                          + (double)ru_now.ru_stime.tv_sec + (double)ru_now.ru_stime.tv_usec * 1e-6;
            double proc_cpu_pct = (dt > 1e-6) ? ((ru_sec - last_ru_sec) / dt * 100.0) : 0.0;
            last_ru_sec = ru_sec;

            if (t1 - t_last_perf >= 0.95) {
                t_last_perf = t1;
                rx_write_perf_file(ts->locked, ts->ok_pkts, ts->bad_pkts, ts->rs_bytes, ts_mbps, fec_mbps, vit_mbps,
                                   st2_mbps, p_used, p_max, p_st, proc_cpu_pct, ru_now.ru_maxrss);
            }
            pthread_mutex_lock(&g_web.stats_lock);
            g_web.ts_locked        = ts->locked;
            if (ts->locked) g_rx_last_stats = now_sec();
            g_web.ok_pkts          = ts->ok_pkts;
            g_web.bad_pkts         = ts->bad_pkts;
            g_web.rs_fixes         = ts->rs_bytes;
            g_web.ts_mbps          = ts_mbps;
            g_web.fec_mbps         = fec_mbps;
            g_web.pipe_slots_used  = p_used;
            g_web.pipe_slots_max   = p_max;
            g_web.pipe_slots_cap   = PIPE_SLOTS;
            g_web.pipe_full_stalls = p_st;
            g_web.vit_mbps         = vit_mbps;
            g_web.stage2_mbps      = st2_mbps;
            g_web.proc_cpu_pct     = proc_cpu_pct;
            g_web.rss_kb           = ru_now.ru_maxrss;
            FpgaCtrl* fp           = g_web.fpga;
            pthread_mutex_unlock(&g_web.stats_lock);

            if (q->web_port > 0 && fp && fp->regs) {
                tps_poll(fp, (int)((fp->regs[REG_STATUS] >> 1) & 1U), t1);
                int tps_gi = -1;
                if (tps_auto_apply(fp, ts->locked, &tps_gi, t1) && tps_gi >= 0) {
                    pthread_mutex_lock(&g_web.stats_lock);
                    g_web.gi_sel = tps_gi;
                    pthread_mutex_unlock(&g_web.stats_lock);
                }
            }
            if (q->web_port > 0) {

                // RX re-lock watchdog: if FPGA GI is locked for >= 3.0 s with zero
                // decodable TS packets (e.g. scattered-pilot phase slip), force clean
                // RX LO park & restore so pilot_eq re-acquires automatically.
                if (fp && fp->regs) {
                    int gi_l = (int)(fp->regs[REG_STATUS] & 1U);
                    if (gi_l && ok_delta == 0 && !tps_unsupported_now(t1)) {
                        if (t_gi_stall_start == 0.0) t_gi_stall_start = t1;
                        if ((t1 - t_gi_stall_start) >= 3.0 && (t1 - t_last_reacq) >= 4.0) {
                            fprintf(stderr, "[rx_wd] GI locked 3s with 0 TS pkts — forcing clean FPGA re-acquisition\n");
                            rx_park_for_reacquire(fp, 1);
                            fpga_restart_core(fp);
                            t_last_reacq = t1;
                            t_gi_stall_start = 0.0;
                        }
                    } else {
                        t_gi_stall_start = 0.0;
                    }
                }
            }
        }

        pthread_mutex_lock(&q->mtx);
        s->state = SLOT_FREE;
        q->next_consume++;
        pthread_cond_signal(&q->can_submit);
        pthread_mutex_unlock(&q->mtx);
    }
}

// Unified RX soft-bit input: supports either direct zero-copy FPGA IIO MMAP DMA (-D)
// or stdin/file FILE* (-i <path|->) with zero overhead on the hot path.
typedef struct {
    FILE*          fin;
    int            use_dma;
    IioDma         dma;
    uint32_t       cur_id;
    const uint8_t* cur_ptr;
    uint32_t       cur_len;
    uint32_t       cur_pos;
    int            has_blk;
} RxInput;

static void rx_input_close(RxInput* in) {
    if (!in) return;
    if (in->use_dma) {
        if (in->has_blk) {
            (void)iio_dma_rx_release(&in->dma, in->cur_id);
            in->has_blk = 0;
        }
        iio_dma_close(&in->dma);
        in->use_dma = 0;
    } else if (in->fin && in->fin != stdin) {
        fclose(in->fin);
        in->fin = NULL;
    }
}

static size_t rx_input_read_bytes(RxInput* in, uint8_t* dst, size_t nbytes) {
    if (!in->use_dma) {
        return fread(dst, 1, nbytes, in->fin);
    }
    size_t got = 0;
    while (got < nbytes && !g_stop) {
        if (!in->has_blk || in->cur_pos >= in->cur_len) {
            if (in->has_blk) {
                (void)iio_dma_rx_release(&in->dma, in->cur_id);
                in->has_blk = 0;
            }
            const void* ptr = NULL;
            int rc = iio_dma_rx_acquire(&in->dma, &in->cur_id, &ptr, &in->cur_len, 250);
            if (rc == 1) continue; // 250 ms timeout (e.g. unlocked RX) — re-check g_stop
            if (rc < 0) {
                if (g_stop) break;
                // Transient DMA error: brief pause and retry acquire
                struct timespec sl = {0, 20000000L};
                nanosleep(&sl, NULL);
                continue;
            }
            in->cur_ptr = (const uint8_t*)ptr;
            in->cur_pos = 0;
            in->has_blk = 1;
        }
        size_t avail = (size_t)(in->cur_len - in->cur_pos);
        size_t take = (nbytes - got < avail) ? (nbytes - got) : avail;
        memcpy(dst + got, in->cur_ptr + in->cur_pos, take);
        in->cur_pos += (uint32_t)take;
        got += take;
    }
    return got;
}

// Read up to max_pairs mother rate-1/2 (X, Y) soft pairs from RxInput.
// In rate-2/3 mode (ETSI EN 300 744 Table 4: X1=1,Y1=1, X2=0,Y2=1), reads groups of
// 3 coded bytes [c0,c1,c2] and depunctures them into 2 pairs [(c0,c1), (0,c2)].
// If shift_phase is set (while TS is unlocked), skips 1 input byte to try the next
// puncture alignment (0 -> 1 -> 2).
// ----------------------------------------------------------------------------
// Adaptive soft-bit gain ahead of the 3-bit Viterbi quantizer
// ----------------------------------------------------------------------------
// The Viterbi keeps 3 bits of each int8 soft value ((x ^ 0x80) >> 5: 8 levels, 32 counts
// each). The FPGA's power-of-2 AGC leaves soft bits near threshold at a mean |x| of ~50..80,
// so only the middle levels get used. Scaling them up (with saturation) so the mean |x|
// sits near g_soft_target uses all 8 levels: on near-threshold captures this took
// uncorrectable packets to 0 and cut RS corrections ~4-8x. Never attenuates (gain >= 1).
static volatile int g_soft_target = 140;   // -A <n>; 0 = off
static double g_soft_mean_ema = 0.0;
static volatile int g_soft_gain_q3 = 8;    // current gain x8 (8 = x1.0)
static int g_soft_lut_q3 = -1;
static int8_t g_soft_lut[256];

static void soft_gain_apply(int8_t* p, size_t n) {
    if (n == 0) return;
    int target = g_soft_target;
    if (target <= 0) {
        pthread_mutex_lock(&g_soft_mtx);
        g_soft_gain_q3 = 8;
        pthread_mutex_unlock(&g_soft_mtx);
        return;
    }
    uint64_t acc = 0;
    for (size_t i = 0; i < n; ++i) acc += (uint64_t)(p[i] < 0 ? -(int)p[i] : (int)p[i]);
    double m = (double)acc / (double)n;
    pthread_mutex_lock(&g_soft_mtx);
    double ema = (g_soft_mean_ema <= 0.0) ? m : (0.9 * g_soft_mean_ema + 0.1 * m);
    g_soft_mean_ema = ema;
    int gq = (ema > 0.5) ? (int)(8.0 * (double)target / ema + 0.5) : 32;
    if (gq < 8) gq = 8;
    if (gq > 32) gq = 32;
    g_soft_gain_q3 = gq;
    pthread_mutex_unlock(&g_soft_mtx);
    if (gq == 8) return;
    if (gq != g_soft_lut_q3) {
        for (int v = -128; v <= 127; ++v) {
            int y = (v * gq + (v >= 0 ? 4 : -4)) / 8;
            if (y > 127) y = 127;
            if (y < -127) y = -127;
            g_soft_lut[(uint8_t)(int8_t)v] = (int8_t)y;
        }
        g_soft_lut_q3 = gq;
    }
    for (size_t i = 0; i < n; ++i) p[i] = g_soft_lut[(uint8_t)p[i]];
}

// Soft values consumed from the input since it was opened. The FPGA emits whole OFDM symbols (3024 QPSK soft
// values, even), so rate-1/2 (X,Y) pairs start at even offsets. Each rate-2/3 puncture-phase shift drops one value
// and a full 2/3 search cycle shifts twice, so without realigning, a later switch to rate 1/2 at an odd offset read
// (Y,X') pairs and never locked ("GI locked, 0 TS packets" at 1/2 after a 2/3 lock with puncture phase 1).
static uint64_t g_soft_off = 0;

static size_t read_soft_pairs(RxInput* in, int8_t* dst_xy, size_t max_pairs, int fec_rate_23, int shift_phase) {
    if (!fec_rate_23) {
        if (g_soft_off & 1U) {               // realign rate-1/2 pairs to the symbol grid
            uint8_t dummy = 0;
            if (rx_input_read_bytes(in, &dummy, 1) != 1) return 0;
            g_soft_off++;
        }
        size_t nb = rx_input_read_bytes(in, (uint8_t*)dst_xy, max_pairs * 2);
        g_soft_off += nb;
        soft_gain_apply(dst_xy, nb);
        return nb / 2;
    }
    if (shift_phase) {
        uint8_t dummy = 0;
        if (rx_input_read_bytes(in, &dummy, 1) != 1) return 0;
        g_soft_off++;
    }
    size_t max_groups = max_pairs / 2;
    int8_t raw[3 * (CHUNK_PAIRS / 2)];
    if (max_groups > CHUNK_PAIRS / 2) max_groups = CHUNK_PAIRS / 2;
    size_t nb = rx_input_read_bytes(in, (uint8_t*)raw, max_groups * 3);
    g_soft_off += nb;
    soft_gain_apply(raw, nb);
    size_t got = nb / 3;
    for (size_t g = 0; g < got; ++g) {
        dst_xy[4 * g + 0] = raw[3 * g + 0];
        dst_xy[4 * g + 1] = raw[3 * g + 1];
        dst_xy[4 * g + 2] = 0; // Punctured X2 erasure
        dst_xy[4 * g + 3] = raw[3 * g + 2];
    }
    return got * 2;
}

static void usage(const char* prog) {
    fprintf(stderr,
            "Usage: %s [options]\n"
            "  -i <path|->      Input int8 soft-bit stream (default: - [stdin])\n"
            "  -D               Direct in-process zero-copy FPGA RX DMA (cf-ad9361-lpc, no iio_readdev)\n"
            "  -N               Force software ARM NEON FEC even if FPGA HW FEC (CAP_VER[2]) is present\n"
            "  -o <out.ts|->    Write decoded 188B MPEG-TS to file or stdout (-)\n"
            "  -T               MPEG-TS passthrough relay mode (read 188B TS on -i, serve Web UI/UDP)\n"
            "  -u <ip:port>     Stream raw UDP MPEG-TS (7x188=1316B/pkt)\n"
            "  -w <port>        Start built-in HTTP Web UI + live /stream.ts (e.g. 8088)\n"
            "  -s <tls_port>    Also serve in-process HTTPS/TLS on this port (e.g. 8488, replaces socat)\n"
            "  -e <cert.pem>    TLS certificate PEM (default: /mnt/jffs2/maia-httpd.crt)\n"
            "  -k <key.pem>     TLS private key PEM (default: /mnt/jffs2/maia-httpd.key)\n"
            "  -W <dir>         Web assets directory (default: /root/dvbt-web)\n"
            "  -f <hex_addr>    Enable FPGA dvbt_rx_axi via /dev/mem (e.g. 0x43C30000)\n"
            "  -g <0|1|2|3>     GI select for FPGA (0=1/32, 1=1/16, 2=1/8, 3=1/4)\n"
            "  -r <1/2|2/3>     Inner Viterbi FEC rate (default: 1/2; 2/3 auto-syncs puncture phase)\n"
            "  -c <1|2>         RF input port: 1 = RX1 (default), 2 = RX2 (needs the channel-select bitstream)\n"
            "  -P <1|3|5|7>     Pilot channel-estimate smoothing taps (default 5; 1 = off; needs a bitstream with it)\n"
            "  -A <n>           Adaptive soft-bit gain: target mean |soft| before the 3-bit Viterbi (default 140; 0 = off)\n"
            "  -V <3|4>         Viterbi soft-decision bits (default 4)\n"
            "  -S <sdr_ip>      Remote LibreSDR IP for /api/config iio_attr tuning on workstation\n"
            "  -F <freq_mhz>    Initial displayed frequency in MHz (when using -S remote mode)\n"
            "  -B <bw_mhz>      Initial displayed bandwidth in MHz (2,4,6,7,8; when using -S)\n"
            "  -b <iters>       Loop count on file input (0 = loop forever for live web demo)\n",
            prog);
}

int main(int argc, char** argv) {
    pts_probe_open();
    const char* in_path  = "-";
    const char* out_path = NULL;
    const char* udp_arg  = NULL;
    const char* web_dir  = "/root/dvbt-web";
    const char* tls_cert = "/mnt/jffs2/maia-httpd.crt";
    const char* tls_key  = "/mnt/jffs2/maia-httpd.key";
    uint32_t fpga_base   = 0;
    int gi_sel           = 0;
    int web_port         = 0;
    int tls_port         = 0;
    int bench_iters      = 1;
    int ts_relay_mode    = 0;
    int direct_dma       = 0;
    int force_sw_fec     = 0;

    int opt;
    while ((opt = getopt(argc, argv, "i:o:u:w:s:e:k:W:f:g:r:c:P:A:V:S:F:B:b:E:TDNh")) != -1) {
        switch (opt) {
            case 'i': in_path = optarg; break;
            case 'D': direct_dma = 1; break;
            case 'N': force_sw_fec = 1; break;
            case 'o': out_path = optarg; break;
            case 'u': udp_arg = optarg; break;
            case 'w': web_port = atoi(optarg); break;
            case 's': tls_port = atoi(optarg); break;
            case 'e': tls_cert = optarg; break;
            case 'k': tls_key  = optarg; break;
            case 'W': web_dir = optarg; break;
            case 'f': fpga_base = (uint32_t)strtoul(optarg, NULL, 0); break;
            case 'g': gi_sel = atoi(optarg); break;
            case 'r': g_fec_rate_23 = (strcmp(optarg, "2/3") == 0) ? 1 : 0; break;
            case 'c': g_rf_port = (atoi(optarg) == 2) ? 2 : 1; g_rf_port_cli = 1; break;
            case 'V': g_vit_bits = (atoi(optarg) == 4) ? 4 : 3; break;
            case 'E': g_pv_every = atoi(optarg) >= 1 ? atoi(optarg) : 1; break;
            case 'A': g_soft_target = atoi(optarg) < 0 ? 0 : atoi(optarg); break;
            case 'P': {
                int t = atoi(optarg);
                g_pilot_taps = (t == 3 || t == 5 || t == 7) ? t : 1;
                break;
            }
            case 'S':
                strncpy(g_remote_sdr, optarg, sizeof(g_remote_sdr) - 1);
                g_remote_sdr[sizeof(g_remote_sdr) - 1] = '\0';
                break;
            case 'F': g_cached_freq_hz = (long long)(strtod(optarg, NULL) * 1e6 + 0.5); break;
            case 'B': {
                int bm = atoi(optarg);
                if (bm == 2)      { g_cached_fs_hz = 2285714L; g_cached_bw_hz = 2500000L; }
                else if (bm == 4) { g_cached_fs_hz = 4571429L; g_cached_bw_hz = 4500000L; }
                else if (bm == 7) { g_cached_fs_hz = 8000000L; g_cached_bw_hz = 7500000L; }
                else if (bm == 8) { g_cached_fs_hz = 9142857L; g_cached_bw_hz = 8500000L; }
                else              { g_cached_fs_hz = 6857143L; g_cached_bw_hz = 6500000L; }
                break;
            }
            case 'b': bench_iters = atoi(optarg); break;
            case 'T': ts_relay_mode = 1; break;
            default: usage(argv[0]); return 1;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    viterbi_init_tables();
    gf_init();
    prbs_init();

    FpgaCtrl fpga = {.fd = -1, .regs = NULL, .base = 0, .gi_sel = gi_sel};
    pthread_t web_tid;
    pthread_t hk_tid;
    int hk_started = 0;
    // Bind HTTP control port BEFORE enabling FPGA soft-bit mode so a duplicate
    // instance that exits with EADDRINUSE never disables the active instance's FPGA core!
    if (web_port > 0) {
        if (web_start(&g_web, web_port, tls_port, tls_cert, tls_key, web_dir, &fpga, gi_sel, &web_tid) != 0) {
            return 1;
        }
    } else {
        // Initialize shared telemetry state even without -w so housekeeping & /tmp/dvbt_rx_perf.json work safely
        memset(&g_web, 0, sizeof(g_web));
        pthread_mutex_init(&g_web.stats_lock, NULL);
        pthread_mutex_init(&g_web.sysfs_lock, NULL);
        g_web.fpga = &fpga;
        g_web.gi_sel = gi_sel;
        g_web.listen_fd = -1;
        g_web.tls_listen_fd = -1;
        g_web.wake_pipe[0] = -1;
        g_web.wake_pipe[1] = -1;
    }
#define RX_CLEANUP_THREADS() do { \
        g_stop = 1; \
        if (hk_started) { pthread_join(hk_tid, NULL); hk_started = 0; } \
        if (web_port > 0) { web_stop(&g_web, web_tid); } \
        else { pthread_mutex_destroy(&g_web.stats_lock); pthread_mutex_destroy(&g_web.sysfs_lock); } \
    } while (0)
    // 1 Hz receiver housekeeping (idle unlock, /api/perf freshness, ADC DMA overflows, ring fill)
    if (pthread_create(&hk_tid, NULL, rx_housekeeping_fn, NULL) == 0) hk_started = 1;
    rx_last_load();
    if (fpga_base != 0) {
        int want_hw_fec = (!force_sw_fec && !ts_relay_mode) ? 1 : 0;
        int fec_auto    = (web_port > 0) ? 1 : 0;
        if (fpga_open(&fpga, fpga_base, gi_sel, want_hw_fec, fec_auto) != 0) {
            RX_CLEANUP_THREADS();
            return 1;
        }
        // Sync initial FPGA decim3 (3x FIR for <= 2 MHz BW) with current AD9361 RF bandwidth
        {
            char bw_s[32] = {0};
            if (sysfs_read_str("in_voltage_rf_bandwidth", bw_s, sizeof(bw_s)) == 0) {
                long bhz = strtol(bw_s, NULL, 10);
                if (bhz > 0 && bhz <= 3500000L && !fpga.decim3) {
                    fpga_apply_ctrl(&fpga, fpga.gi_sel, 1);
                    fprintf(stderr, "[fpga] Auto-enabled 3x FIR decimator (AD9361 RF BW %.2f MHz)\n", bhz / 1e6);
                }
            }
        }
    }

    TsPipeline ts;
    memset(&ts, 0, sizeof(ts));
    ts.udp_sock = -1;

    if (out_path) {
        ts.out_file = (strcmp(out_path, "-") == 0) ? stdout : fopen(out_path, "wb");
        if (!ts.out_file) { perror("fopen out.ts"); RX_CLEANUP_THREADS(); fpga_close(&fpga); return 1; }
    }

    if (udp_arg) {
        char host[128];
        int port = 1234;
        const char* colon = strchr(udp_arg, ':');
        if (!colon || (size_t)(colon - udp_arg) >= sizeof(host)) {
            fprintf(stderr, "Invalid -u ip:port: %s\n", udp_arg);
            RX_CLEANUP_THREADS();
            fpga_close(&fpga);
            return 1;
        }
        memcpy(host, udp_arg, (size_t)(colon - udp_arg));
        host[colon - udp_arg] = '\0';
        port = atoi(colon + 1);

        ts.udp_sock = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (ts.udp_sock < 0) { perror("socket"); RX_CLEANUP_THREADS(); fpga_close(&fpga); return 1; }
        memset(&ts.udp_dst, 0, sizeof(ts.udp_dst));
        ts.udp_dst.sin_family = AF_INET;
        ts.udp_dst.sin_port = htons((uint16_t)port);
        if (inet_pton(AF_INET, host, &ts.udp_dst.sin_addr) != 1) {
            fprintf(stderr, "Invalid UDP IP: %s\n", host);
            close(ts.udp_sock);
            RX_CLEANUP_THREADS();
            fpga_close(&fpga);
            return 1;
        }
        fprintf(stderr, "[udp] Streaming raw MPEG-TS to udp://%s:%d\n", host, port);
    }

    if (ts_relay_mode) {
        FILE* fin = (strcmp(in_path, "-") == 0) ? stdin : fopen(in_path, "rb");
        if (!fin) { perror("fopen input"); RX_CLEANUP_THREADS(); fpga_close(&fpga); return 1; }
        uint8_t pkt[188];
        double t_last = now_sec();
        uint64_t last_ok = 0;
        while (!g_stop) {
            int c = fgetc(fin);
            if (c == EOF) break;
            if (c != 0x47) continue;
            pkt[0] = 0x47;
            if (fread(pkt + 1, 1, 187, fin) != 187) break;
            ts.ok_pkts++;
            ts_emit_packet(&ts, pkt);
            if ((ts.ok_pkts & 63) == 0) {
                double now = now_sec();
                if (now - t_last >= 0.5) {
                    double dt = now - t_last;
                    double r_mbps = (double)(ts.ok_pkts - last_ok) * 188.0 * 8.0 / dt / 1e6;
                    last_ok = ts.ok_pkts;
                    t_last = now;
                    pthread_mutex_lock(&g_web.stats_lock);
                    g_web.ts_locked = 1;
                    g_rx_last_stats = now_sec();
                    g_web.ok_pkts   = ts.ok_pkts;
                    g_web.bad_pkts  = 0;
                    g_web.rs_fixes  = 0;
                    g_web.ts_mbps   = r_mbps;
                    g_web.fec_mbps  = r_mbps * (204.0 / 188.0);
                    pthread_mutex_unlock(&g_web.stats_lock);
                }
            }
        }
        if (fin != stdin) fclose(fin);
        ts_flush_tx(&ts);
        if (ts.out_file && ts.out_file != stdout) fclose(ts.out_file);
        if (ts.udp_sock >= 0) close(ts.udp_sock);
        RX_CLEANUP_THREADS();
        fpga_close(&fpga);
        return 0;
    }

    // ------------------------------------------------------------------------
    // Phase 2 Zero-CPU FPGA Hardware FEC Pass-Through Mode (CAP_VER[2] == 1)
    // ------------------------------------------------------------------------
    // FPGA PL executes Depunc -> K=7 Viterbi -> 0x47/0xB8 Sync -> Forney ->
    // RS(204,188) -> PRBS and DMAs finished 188B MPEG-TS (47 x 32-bit words/pkt)
    // directly into DDR3! ARM skips Viterbi/Forney/RS completely (< 5% CPU!).
    if (fpga.hw_fec_en) {
        RxInput rx_in;
        memset(&rx_in, 0, sizeof(rx_in));
        rx_in.dma.fd = -1;
        if (direct_dma) {
            rx_refresh_cached_fs();
            const uint32_t hw_blk_bytes = hw_fec_rx_blk_bytes(fpga.decim3);
            if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, hw_blk_bytes, 6) != 0) {
                fprintf(stderr, "[rx_dma] ERROR: failed to open HW-FEC direct IIO RX DMA (errno=%d)\n", errno);
                if (ts.out_file && ts.out_file != stdout) fclose(ts.out_file);
                if (ts.udp_sock >= 0) close(ts.udp_sock);
                RX_CLEANUP_THREADS();
                fpga_close(&fpga);
                return 1;
            }
            rx_in.use_dma = 1;
            g_rx_direct_dma = 1;
            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
            (void)iio_dma_pin_cpu(0);
            iio_dma_set_realtime(45);
            fprintf(stderr, "[rx_dma] FPGA HW-FEC 188B TS DMA active: %u x %u B (%u TS pkts/blk, CPU 0 SCHED_FIFO 45)\n",
                    rx_in.dma.num_blocks, rx_in.dma.block_size, rx_in.dma.block_size / 188U);
        } else {
            rx_in.fin = (strcmp(in_path, "-") == 0) ? stdin : fopen(in_path, "rb");
            if (!rx_in.fin) {
                perror("fopen input");
                if (ts.out_file && ts.out_file != stdout) fclose(ts.out_file);
                if (ts.udp_sock >= 0) close(ts.udp_sock);
                RX_CLEANUP_THREADS();
                fpga_close(&fpga);
                return 1;
            }
        }

        uint8_t ts_acc[6016 + 376];
        size_t acc_len = 0;
        double t_last_stat = now_sec();
        double t_last_perf = 0.0;
        double t_gi_stall = 0.0, t_last_reacq = 0.0, t_gi_search = 0.0;
        double t_unlock_start = 0.0, t_ts_lock_start = 0.0;
        int gi_step = 0, last_recorded = 0, prev_eq_l = 0, prev_ts_l = 0, sig_edge_fired = 0;
        double t_last_acq = 0.0, gain_ref = -1000.0;
        uint64_t last_rx_pkts = 0;
        uint32_t prev_hw_ok = fpga.regs[REG_TS_OK_PKTS];
        uint32_t prev_hw_bad = fpga.regs[REG_TS_BAD_PKTS];
        uint32_t prev_hw_fix = fpga.regs[REG_TS_RS_FIXES];
        uint64_t tot_hw_ok = 0, tot_hw_bad = 0, tot_hw_fix = 0;
        int active_rx_mode = RX_MODE_DVBT;
        uint32_t active_mode_seq = __atomic_load_n(&g_rx_mode_seq, __ATOMIC_ACQUIRE);
        NtscDemod* ntsc_dem = NULL;
        NtscBurstWorker* ntsc_worker = NULL;
        dvbt2_rx_t* t2_rx = NULL;
        T2PlpWorker* t2_plp = NULL;
        uint64_t ntsc_prev_frames = 0;
        double ntsc_stat_ts = now_sec();
        double t2_stat_ts = now_sec(), t2_last_p1_ts = now_sec(), t2_gi_try_ts = now_sec();
        uint16_t t2_last_p1_cnt = fpga.t2_ok ? (uint16_t)((fpga.regs[REG_T2_P1_STAT] >> 16) & 0xFFFFU) : 0;
        uint64_t t2_prev_frames = 0;
        int t2_gi_try_idx = 0;
        int t2_last_good_gi = 0;
        int t2_logged_lock = 0;
        uint16_t t2_hw_last_l1_seq = 0;
        double   t2_hw_last_l1_ts  = 0.0;
        uint32_t t2_hw_last_cfg    = 0U;
        uint64_t t2_dma_ok_cnt = 0, t2_dma_prev_ok = 0;
        uint64_t t2_dma_prev_ts = 0;
        long     t2_last_fs_hz = 0;
        double t2_dma_last_ok_ts = now_sec();
        uint16_t auto_p1_prev = t2_last_p1_cnt;
        uint32_t auto_p1_hits = 0;
        double auto_p1_last_ts = 0.0;
        double auto_t2_cooldown_until = 0.0;
        double auto_ntsc_unlocked_since = now_sec();
        double auto_ntsc_last_probe = 0.0;
        int    auto_ntsc_probe_alt = 0;
        int    auto_ntsc_probe_now = 0;
        double t2_last_l1_ok_ts = now_sec();
        double ntsc_entered_ts = 0.0;
        double ntsc_last_lock_ts = 0.0;
        NtscKeyedAgc ntsc_ka;
        memset(&ntsc_ka, 0, sizeof(ntsc_ka));
        static const int k_t2_gi_order[7] = {0, 1, 2, 4, 5, 6, 3};

        if (fpga.t2_hw_fec_ok && !fpga.hybrid_v2_ok) {
            __atomic_store_n(&g_rx_std_mode, 2, __ATOMIC_RELEASE);
            __atomic_store_n(&g_rx_mode, RX_MODE_DVBT2, __ATOMIC_RELEASE);
            __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
        }
        struct rusage ru_prev;
        getrusage(RUSAGE_SELF, &ru_prev);
        double last_ru_sec = (double)ru_prev.ru_utime.tv_sec + (double)ru_prev.ru_utime.tv_usec * 1e-6
                           + (double)ru_prev.ru_stime.tv_sec + (double)ru_prev.ru_stime.tv_usec * 1e-6;

        while (!g_stop) {
            // Dynamic DVB-T HW-FEC <-> DVB-T2 (v9.1 P1+FFT) <-> Analog NTSC DMA switching (zero restart!)
            int want_rx_mode = __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE);
            uint32_t want_seq = __atomic_load_n(&g_rx_mode_seq, __ATOMIC_ACQUIRE);
            if (rx_in.use_dma && (want_rx_mode != active_rx_mode || (want_rx_mode != RX_MODE_DVBT && want_seq != active_mode_seq))) {
                active_mode_seq = want_seq;
                if (ntsc_ka.held) {
                    ntsc_keyed_agc_release(&ntsc_ka, &g_web, "mode-switch", 0);
                }
                if (want_rx_mode == RX_MODE_NTSC_AM || want_rx_mode == RX_MODE_NTSC_FM) {
                    ntsc_ka.release_until_ts = 0.0;
                    ntsc_keyed_agc_release(&ntsc_ka, &g_web, "shutdown", 1);
        ntsc_burst_worker_destroy(&ntsc_worker);
                    t2_plp_worker_destroy(&t2_plp, t2_rx);
                    if (t2_rx) { free(t2_rx); t2_rx = NULL; }
                    pthread_mutex_lock(&g_t2_stat.mtx);
                    g_t2_stat.active = 0; g_t2_stat.l1_locked = 0;
                    pthread_mutex_unlock(&g_t2_stat.mtx);
                    // Keep RX DMA drain thread at RT prio 45 so 9.6/14.4 MSPS raw IQ bursts have
                    // ZERO dropped 256 KB blocks (heavy demod runs at SCHED_OTHER on Core 1!)
                    iio_dma_set_realtime(45);
                    static int ntsc_dma_ch_base = -1;
                    int use_hw_ntsc = (fpga.regs && fpga.ntsc_hw_ok) ? 1 : 0;
                    int ch_base = use_hw_ntsc ? 0 : ((g_rf_port == 2) ? 2 : 0);
                    int need_reopen = 1; // Always flush DMA ring & cleanly re-arm FPGA HW-NTSC / RX port on config updates
                    if (need_reopen) {
                        iio_dma_close(&rx_in.dma);
                        fpga.t2_rx_en = 0;
                        fpga.ntsc_hw_active = 0;
                        if (use_hw_ntsc) {
                            fpga.chan2 = (g_rf_port == 2) ? 1 : 0;
                            fpga_enable_ntsc_hw(&fpga, want_rx_mode == RX_MODE_NTSC_FM, g_ntsc_invert, g_ntsc_audio_mhz);
                        } else if (fpga.regs) {
                            fpga.regs[REG_CTRL] = 0U; // Raw IQ bypass!
                        }
                        if (iio_dma_open_ch(&rx_in.dma, "cf-ad9361-lpc", 0, 262144U, 8, ch_base) != 0) {
                            fprintf(stderr, "[ntsc] ERROR: failed to open NTSC DMA (hw=%d, ch=%d, errno=%d) — reverting to DVB-T\n", use_hw_ntsc, ch_base, errno);
                            fpga.ntsc_hw_active = 0;
                            ntsc_dma_ch_base = -1;
                            __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                            want_rx_mode = RX_MODE_DVBT;
                        } else {
                            ntsc_dma_ch_base = ch_base;
                            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                            fprintf(stderr, "[ntsc] %s DMA active (%s, Fs=%.1f MSPS, RX%d, inv=%d, aud=%.1f MHz, CTRL=0x%08X)\n",
                                    use_hw_ntsc ? "FPGA HW-DSP 2:1 CVBS" : "Raw IQ",
                                    rx_mode_str(want_rx_mode),
                                    (want_rx_mode == RX_MODE_NTSC_FM ? NTSC_FM_FS_HZ : NTSC_AM_FS_HZ) / 1e6,
                                    (g_rf_port == 2) ? 2 : 1, g_ntsc_invert, g_ntsc_audio_mhz,
                                    fpga.regs ? fpga.regs[REG_CTRL] : 0U);
                        }
                    }
                    (void)ntsc_dma_ch_base;
                    if (want_rx_mode == RX_MODE_NTSC_AM || want_rx_mode == RX_MODE_NTSC_FM) {
                        if (!ntsc_dem) ntsc_dem = (NtscDemod*)malloc(sizeof(NtscDemod));
                        if (ntsc_dem) {
                            NtscMode nm = (want_rx_mode == RX_MODE_NTSC_FM) ? NTSC_MODE_FM_ATV : NTSC_MODE_AM_VSB;
                            double nfs = (nm == NTSC_MODE_FM_ATV) ? (double)NTSC_FM_FS_HZ : (double)NTSC_AM_FS_HZ;
                            ntsc_demod_init(ntsc_dem, nm, nfs, g_ntsc_color, g_ntsc_invert, g_ntsc_audio_mhz,
                                            ntsc_hub_on_frame, NULL, ntsc_hub_on_audio, NULL);
                            // In FPGA HW-DSP mode, each 32-bit DMA word holds TWO 16-bit CVBS samples (50% fewer words!).
                            // 36 ms (2.16 fields) guarantees >=2 VSYNCs + 1 complete active field -> up to 27.8 fps double-buffered!
                            double burst_sec = fpga.ntsc_hw_active ? 0.036 : 0.042;
                            size_t burst_words = (size_t)(nfs * burst_sec) / (fpga.ntsc_hw_active ? 2U : 1U);
                            ntsc_worker = ntsc_burst_worker_create(ntsc_dem, burst_words);
                            if (ntsc_worker) ntsc_worker->hw_cvbs = fpga.ntsc_hw_active;
                            ntsc_prev_frames = 0;
                            ntsc_stat_ts = now_sec();
                            ntsc_entered_ts = ntsc_stat_ts;
                            ntsc_last_lock_ts = 0.0;
                        }
                        pthread_mutex_lock(&g_web.stats_lock);
                        g_web.ts_locked = 0;
                        g_web.ts_mbps = 0.0;
                        pthread_mutex_unlock(&g_web.stats_lock);
                        active_rx_mode = want_rx_mode;
                    }
                } else if (want_rx_mode == RX_MODE_DVBT2) {
                    ntsc_keyed_agc_release(&ntsc_ka, &g_web, "shutdown", 1);
        ntsc_burst_worker_destroy(&ntsc_worker);
                    if (ntsc_dem) { free(ntsc_dem); ntsc_dem = NULL; }
                    pthread_mutex_lock(&g_ntsc_hub.mtx);
                    g_ntsc_hub.hsync_lock = 0; g_ntsc_hub.vsync_lock = 0; g_ntsc_hub.color_lock = 0;
                    g_ntsc_hub.fps = 0.0; g_ntsc_hub.snr_db = 0.0;
                    pthread_mutex_unlock(&g_ntsc_hub.mtx);
                    // Dedicated HW-FEC DVB-T2 uses <1% ARM CPU (keeps SCHED_FIFO 40);
                    // Hybrid ARM-FEC DVB-T2 runs SCHED_OTHER so heavy QAM cannot starve watchdog.
                    if (fpga.t2_hw_fec_ok) iio_dma_set_realtime(40);
                    else                   iio_dma_set_normal();
                    // Always reset DMA + apply FPGA T2 control BEFORE reopening cf-ad9361-lpc DMA
                    // (prevents axi_ad9361_adc_dma stall across frequency/BW retunes or mode re-entry!)
                    iio_dma_close(&rx_in.dma);
                    if (active_rx_mode != RX_MODE_DVBT2 && __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) == 0) {
                        fpga.t2_gi_sel = t2_last_good_gi; // never stay stuck on a failed GI from a previous sweep
                    }
                    rx_refresh_cached_fs();
                    if (__atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) &&
                        g_cached_fs_hz > 0L && g_cached_fs_hz < 3000000L && !fpga.decim3) {
                        fpga.decim3 = 1;
                    }
                    fpga.t2_rx_en = 1;
                    if (fpga.t2_hw_fec_ok && fpga.regs) {
                        fpga.regs[REG_T2_RX_CFG] = 0U; // plp_en=0 until L1 snapshot decodes!
                        t2_hw_last_cfg = 0U;
                    }
                    fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                    const uint32_t t2_blk_bytes = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(fpga.decim3) : 65536U;
                    if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, t2_blk_bytes, 8) != 0) {
                        fprintf(stderr, "[dvbt2] ERROR: failed to open DVB-T2 RX DMA (errno=%d)\n", errno);
                        if (!fpga.t2_hw_fec_ok) {
                            fpga.t2_rx_en = 0;
                            fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                            __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                            want_rx_mode = RX_MODE_DVBT;
                        }
                    } else {
                        g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                        fprintf(stderr, "[dvbt2] %s DMA active (%u x %u B, GI %s)\n",
                                fpga.t2_hw_fec_ok ? "Dedicated HW-FEC DVB-T2 v1.0 raw 188B TS" : "Hybrid DVB-T/T2 Core v1.0 2K P1-locked FFT",
                                rx_in.dma.num_blocks, rx_in.dma.block_size, t2_gi_str((uint8_t)fpga.t2_gi_sel));
                        ts_probe_reset(&g_ts_probe);
                        acc_len = 0;
                        t2_plp_worker_destroy(&t2_plp, t2_rx);
                        if (!t2_rx) t2_rx = (dvbt2_rx_t*)malloc(sizeof(dvbt2_rx_t));
                        if (t2_rx) {
                            dvbt2_rx_init(t2_rx, t2_on_ts_pkt, &ts);
                            if (!fpga.t2_hw_fec_ok) {
                                t2_plp = t2_plp_worker_create(&ts);
                                if (t2_plp) {
                                    t2_rx->defer_plp = 1;
                                    t2_rx->plp_cb    = t2_plp_handoff_cb;
                                    t2_rx->plp_user  = t2_plp;
                                }
                            }
                        }
                        double tnow = now_sec();
                        t2_stat_ts = tnow;
                        t2_last_p1_ts = tnow;
                        t2_last_l1_ok_ts = tnow;
                        t2_gi_try_ts = tnow;
                        t2_gi_try_idx = -1;
                        t2_prev_frames = 0;
                        t2_logged_lock = 0;
                        t2_hw_last_l1_seq = fpga.t2_hw_fec_ok ? (uint16_t)(fpga.regs[REG_T2_RX_L1_DATA] >> 16) : 0;
                        t2_hw_last_l1_ts  = 0.0;
                        t2_dma_ok_cnt = 0;
                        t2_dma_prev_ok = 0;
                        t2_dma_prev_ts = ts.ok_pkts;
                        t2_last_fs_hz = g_cached_fs_hz;
                        t2_dma_last_ok_ts = tnow;
                        last_rx_pkts = ts.ok_pkts;
                        ts.http_fill = 0;
                        t2_last_p1_cnt = fpga.t2_ok ? (uint16_t)((fpga.regs[REG_T2_P1_STAT] >> 16) & 0xFFFFU) : 0;
                        pthread_mutex_lock(&g_t2_stat.mtx);
                        memset(&g_t2_stat.active, 0, sizeof(T2LiveStat) - offsetof(T2LiveStat, active));
                        g_t2_stat.active = 1;
                        pthread_mutex_unlock(&g_t2_stat.mtx);
                        pthread_mutex_lock(&g_web.stats_lock);
                        g_web.ts_locked = 0;
                        g_web.ts_mbps = 0.0;
                        pthread_mutex_unlock(&g_web.stats_lock);
                        active_rx_mode = RX_MODE_DVBT2;
                    }
                }
                if (want_rx_mode == RX_MODE_DVBT && active_rx_mode != RX_MODE_DVBT && (!fpga.t2_hw_fec_ok || fpga.hybrid_v2_ok)) {
                    ntsc_keyed_agc_release(&ntsc_ka, &g_web, "shutdown", 1);
        ntsc_burst_worker_destroy(&ntsc_worker);
                    if (ntsc_dem) { free(ntsc_dem); ntsc_dem = NULL; }
                    t2_plp_worker_destroy(&t2_plp, t2_rx);
                    if (t2_rx) { free(t2_rx); t2_rx = NULL; }
                    pthread_mutex_lock(&g_ntsc_hub.mtx);
                    g_ntsc_hub.hsync_lock = 0;
                    g_ntsc_hub.vsync_lock = 0;
                    g_ntsc_hub.color_lock = 0;
                    g_ntsc_hub.fps = 0.0;
                    g_ntsc_hub.snr_db = 0.0;
                    pthread_mutex_unlock(&g_ntsc_hub.mtx);
                    pthread_mutex_lock(&g_t2_stat.mtx);
                    g_t2_stat.active = 0;
                    g_t2_stat.l1_locked = 0;
                    pthread_mutex_unlock(&g_t2_stat.mtx);
                    iio_dma_close(&rx_in.dma);
                    rx_refresh_cached_fs();
                    fpga.t2_rx_en = 0;
                    fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                    const uint32_t hw_blk_bytes = hw_fec_rx_blk_bytes(fpga.decim3);
                    if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, hw_blk_bytes, 6) == 0) {
                        g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                        iio_dma_set_realtime(40);
                        fprintf(stderr, "[rx_dma] Restored FPGA HW-FEC 188B TS DMA (%u x %u B)\n",
                                rx_in.dma.num_blocks, rx_in.dma.block_size);
                    }
                    ts_probe_reset(&g_ts_probe);
                    acc_len = 0;
                    last_rx_pkts = ts.ok_pkts;
                    auto_p1_hits = 0;
                    if (fpga.t2_ok) auto_p1_prev = (uint16_t)((fpga.regs[REG_T2_P1_STAT] >> 16) & 0xFFFFU);
                    auto_ntsc_unlocked_since = now_sec();
                    active_rx_mode = RX_MODE_DVBT;
                }
            }

            if (active_rx_mode == RX_MODE_DVBT2 && rx_in.use_dma && t2_rx) {
                const void* ptr = NULL;
                uint32_t bid = 0, blen = 0;
                int rc = iio_dma_rx_acquire(&rx_in.dma, &bid, &ptr, &blen, 40);
                if (rc == 0 && ptr && blen >= 4) {
                    t2_dma_ok_cnt++;
                    if (fpga.t2_hw_fec_ok) {
                        // Dedicated HW-FEC DVB-T2: DMA delivers finished 188B MPEG-TS packets (<1% ARM CPU!)
                        const uint8_t* src = (const uint8_t*)ptr;
                        size_t off = 0;
                        while (off < blen) {
                            size_t space = sizeof(ts_acc) - acc_len;
                            size_t take = (blen - off < space) ? (blen - off) : space;
                            memcpy(ts_acc + acc_len, src + off, take);
                            acc_len += take;
                            off += take;
                            size_t pos = 0;
                            while (pos + 188 <= acc_len) {
                                if (ts_acc[pos] == 0x47 &&
                                    (pos + 376 > acc_len || ts_acc[pos + 188] == 0x47)) {
                                    ts.ok_pkts++;
                                    ts_emit_packet(&ts, ts_acc + pos);
                                    pos += 188;
                                } else {
                                    pos++;
                                }
                            }
                            if (pos > 0) {
                                size_t rem = acc_len - pos;
                                if (rem > 0) memmove(ts_acc, ts_acc + pos, rem);
                                acc_len = rem;
                            }
                        }
                    } else {
                        dvbt2_rx_feed_dma_words(t2_rx, (const uint32_t*)ptr, blen / 4);
                    }
                    (void)iio_dma_rx_release(&rx_in.dma, bid);
                } else if (rc < 0 && !g_stop) {
                    struct timespec sl = {0, 10000000L};
                    nanosleep(&sl, NULL);
                }
                double now = now_sec();
                // Dedicated HW-FEC DVB-T2 L1 Control Plane: tear-free atomic L1 snapshot via AXI (<1% CPU even at 6 MHz!)
                if (fpga.t2_hw_fec_ok && fpga.regs) {
                    uint16_t cur_l1_seq = (uint16_t)(fpga.regs[REG_T2_RX_L1_DATA] >> 16);
                    double l1_min_dt = t2_rx->l1_locked ? 1.0 : 0.15;
                    if (cur_l1_seq != t2_hw_last_l1_seq && (now - t2_hw_last_l1_ts) >= l1_min_dt) {
                        uint32_t raw_l1[8 * 324];
                        int snap_ok = 0;
                        for (int attempt = 0; attempt < 3; ++attempt) {
                            // Synchronize to the exact rising edge of l1_seq (right after P2 sym 7)
                            // so the 2,592-word AXI read completes cleanly inside the data-symbol quiet
                            // window (3.7 ms @ 8 MHz) with zero mid-frame overwrite tearing!
                            uint16_t s_wait = (uint16_t)(fpga.regs[REG_T2_RX_L1_DATA] >> 16);
                            uint16_t seq0 = s_wait;
                            if (g_cached_fs_hz >= 5000000L && !fpga.decim3) {
                                double tw0 = now_sec();
                                while ((now_sec() - tw0) < 0.015) {
                                    uint16_t s_now = (uint16_t)(fpga.regs[REG_T2_RX_L1_DATA] >> 16);
                                    if (s_now != s_wait) { seq0 = s_now; break; }
                                }
                            }
                            for (int idx = 0; idx < 8 * 324; ++idx) {
                                fpga.regs[REG_T2_RX_L1_ADDR] = (uint32_t)idx;
                                raw_l1[idx] = fpga.regs[REG_T2_RX_L1_DATA];
                            }
                            uint16_t seq1 = (uint16_t)(fpga.regs[REG_T2_RX_L1_DATA] >> 16);
                            if (seq1 == seq0) {
                                cur_l1_seq = seq1;
                                snap_ok = 1;
                                break;
                            }
                        }
                        if (snap_ok) {
                            for (int sym = 0; sym < 8; ++sym) {
                                for (int c = 0; c < 324; ++c) {
                                    uint32_t w = raw_l1[sym * 324 + c];
                                    int8_t re = (int8_t)(w & 0xFFU);
                                    int8_t im = (int8_t)((w >> 8) & 0xFFU);
                                    t2_rx->p2_re[sym * 1118 + c] = (float)re / 64.0f;
                                    t2_rx->p2_im[sym * 1118 + c] = (float)im / 64.0f;
                                }
                            }
                            t2_hw_last_l1_seq = cur_l1_seq;
                            t2_hw_last_l1_ts  = now;
                            if (dvbt2_rx_decode_l1(t2_rx)) {
                                uint32_t new_cfg = 1U |
                                    ((uint32_t)(t2_rx->rate_idx & 7U) << 1) |
                                    ((uint32_t)(t2_rx->mod      & 3U) << 4) |
                                    ((uint32_t)((t2_rx->pp ? t2_rx->pp : 7U) & 7U) << 6) |
                                    ((uint32_t)(t2_rx->l_data   & 0xFFU) << 9) |
                                    ((uint32_t)(t2_rx->n_fec    & 0xFFU) << 17) |
                                    (15U << 25);
                                if (new_cfg != t2_hw_last_cfg) {
                                    fpga.regs[REG_T2_RX_CFG] = new_cfg;
                                    t2_hw_last_cfg = new_cfg;
                                    t2_dma_last_ok_ts = now;
                                    fprintf(stderr, "[dvbt2-hw] Programmed HW PLP CFG=0x%08X (%s %s GI %s PP%u L=%u N=%u)\n",
                                            new_cfg, t2_mod_str(t2_rx->mod), t2_cod_str(t2_rx->cod),
                                            t2_gi_str(t2_rx->gi_code), (unsigned)(t2_rx->pp ? t2_rx->pp : 7),
                                            (unsigned)t2_rx->l_data, (unsigned)t2_rx->n_fec);
                                }
                            }
                        }
                    }
                }
                if (now - t2_stat_ts >= 0.5) {
                    double dt = now - t2_stat_ts;
                    t2_stat_ts = now;
                    rx_refresh_cached_fs();
                    uint32_t p1st = fpga.t2_ok ? fpga.regs[REG_T2_P1_STAT] : 0U;
                    int p1_det = (int)(p1st & 1U);
                    uint16_t p1_cnt = (uint16_t)((p1st >> 16) & 0xFFFFU);
                    uint64_t p_drops = 0;
                    float    p_mer    = t2_rx->mer_db;
                    float    p_iter   = t2_rx->ldpc_avg_iter;
                    uint64_t p_frames = t2_rx->frames_ok;
                    uint64_t p_fec_ok = t2_rx->fec_ok;
                    uint64_t p_fec_fl = t2_rx->fec_fail;
                    uint64_t p_bch    = t2_rx->bch_fixed_bits;
                    uint64_t p_ts     = t2_rx->ts_packets_out;
                    uint64_t p_crc    = t2_rx->ts_crc_err;
                    if (fpga.t2_hw_fec_ok && fpga.regs) {
                        uint32_t mer_err = fpga.regs[REG_T2_RX_MER_ERR];
                        uint32_t rstat   = fpga.regs[REG_T2_RX_STATUS];
                        uint32_t mer_cnt = rstat & 0xFFFFU;
                        uint32_t iters   = (rstat >> 16) & 0xFFU;
                        uint32_t drops   = (rstat >> 24) & 0xFFU;
                        if (mer_cnt > 0U) {
                            double mse = (double)mer_err / ((double)mer_cnt * 16384.0);
                            if (mse < 1e-6) mse = 1e-6;
                            p_mer = (float)(-10.0 * log10(mse));
                        }
                        p_iter   = (float)iters;
                        p_fec_ok = (uint64_t)fpga.regs[REG_T2_RX_BCH_OK];
                        p_fec_fl = (uint64_t)fpga.regs[REG_T2_RX_BCH_FL];
                        p_bch    = (uint64_t)fpga.regs[REG_T2_RX_BCH_FIX];
                        p_ts     = (uint64_t)fpga.regs[REG_T2_RX_TS_PKTS];
                        p_frames = (t2_rx->n_fec > 0) ? (p_fec_ok / (uint64_t)t2_rx->n_fec) : 0ULL;
                        p_drops  = (uint64_t)drops;
                        p_crc    = 0ULL;
                    } else if (t2_plp) {
                        pthread_mutex_lock(&t2_plp->mtx);
                        p_mer    = t2_plp->mer_db;
                        p_iter   = t2_plp->ldpc_avg_iter;
                        p_frames = t2_plp->frames_ok;
                        p_fec_ok = t2_plp->fec_ok;
                        p_fec_fl = t2_plp->fec_fail;
                        p_bch    = t2_plp->bch_fixes;
                        p_ts     = t2_plp->ts_pkts;
                        p_crc    = t2_plp->ts_crc_err;
                        p_drops  = t2_plp->plp_drops;
                        pthread_mutex_unlock(&t2_plp->mtx);
                    }
                    const int t2_is_nb = (rx_eff_fs_hz(g_cached_fs_hz > 0L ? g_cached_fs_hz : 6857143L, fpga.decim3, fpga.nb_div) < 900000.0);
                    const double t2_dma_stall_s = t2_is_nb ? 2.8 : 1.2;
                    int t2_fs_changed = (g_cached_fs_hz > 0L && t2_last_fs_hz > 0L &&
                                         labs(g_cached_fs_hz - t2_last_fs_hz) > 50000L);
                    if (g_cached_fs_hz > 0L) t2_last_fs_hz = g_cached_fs_hz;
                    uint64_t t2_ts_now = __atomic_load_n(&ts.ok_pkts, __ATOMIC_RELAXED);
                    int t2_prog = fpga.t2_hw_fec_ok ? (t2_ts_now != t2_dma_prev_ts) : (t2_dma_ok_cnt != t2_dma_prev_ok);
                    if (t2_prog) {
                        t2_dma_prev_ok = t2_dma_ok_cnt;
                        t2_dma_prev_ts = t2_ts_now;
                        t2_dma_last_ok_ts = now;
                    }
                    if (t2_fs_changed) {
                        // AD9361 sample clock stepped (e.g. 1.7 <-> 2.0 MHz, 333 <-> 500 kHz, 3..8 MHz):
                        // cleanly reset T2 HW-FEC + DMA + partial TS buffer immediately without waiting for a stall!
                        int tx_d3 = fpga.decim3, tx_nb = fpga.nb_div;
                        if (__atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) &&
                            rx_local_tx_rate_hint(&fpga, &tx_d3, &tx_nb)) {
                            fpga.decim3 = tx_d3;
                            fpga.nb_div = tx_nb;
                        }
                        const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(fpga.decim3) : 65536U;
                        fprintf(stderr, "[dvbt2] AD9361 clock changed -> %.3f MSPS (%s) — resetting T2 DMA (%u B/blk)\n",
                                (double)g_cached_fs_hz / 1e6, rx_rate_label(fpga.decim3, fpga.nb_div), reopen_blk);
                        iio_dma_close(&rx_in.dma);
                        acc_len = 0;
                        ts.http_fill = 0;
                        if (fpga.t2_hw_fec_ok && fpga.regs) {
                            fpga.regs[REG_T2_RX_CFG] = 0U;
                            t2_hw_last_cfg = 0U;
                            t2_rx->l1_locked = 0;
                            t2_logged_lock = 0;
                            t2_hw_last_l1_ts = 0.0;
                            t2_hw_last_l1_seq = 0;
                        }
                        rx_switch_duplex_bw(&fpga, fpga.decim3, fpga.nb_div, fpga.gi_sel);
                        sysfs_cache_invalidate(&g_web);
                        if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8) == 0) {
                            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                        }
                        t2_dma_prev_ok = t2_dma_ok_cnt;
                        t2_dma_prev_ts = __atomic_load_n(&ts.ok_pkts, __ATOMIC_RELAXED);
                        t2_dma_last_ok_ts = now;
                        t2_last_p1_ts = now;
                        t2_gi_try_ts = now;
                        t2_last_l1_ok_ts = now;
                    } else if (!t2_prog && p1_det && (!fpga.t2_hw_fec_ok || t2_rx->l1_locked) && (now - t2_dma_last_ok_ts) >= t2_dma_stall_s) {
                        // Self-heal stalled cf-ad9361-lpc DMA while P1 preambles (and L1 on HW-FEC) are active
                        const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(fpga.decim3) : 65536U;
                        fprintf(stderr, "[dvbt2] DMA stalled %.1f s with P1 active (cnt=%u) — reopening DMA (%u B/blk)\n",
                                now - t2_dma_last_ok_ts, (unsigned)p1_cnt, reopen_blk);
                        iio_dma_close(&rx_in.dma);
                        acc_len = 0;
                        ts.http_fill = 0;
                        // Keep plp_en=0 while DMA is closed/reopening so FPGA never emits into a closed ring;
                        // next L1 snapshot (~100 ms) cleanly reprograms REG_T2_RX_CFG once DMA is open!
                        if (fpga.t2_hw_fec_ok && fpga.regs) {
                            fpga.regs[REG_T2_RX_CFG] = 0U;
                            t2_hw_last_cfg = 0U;
                            t2_rx->l1_locked = 0;
                            t2_logged_lock = 0;
                            t2_hw_last_l1_ts = 0.0;
                            t2_hw_last_l1_seq = 0;
                        }
                        fpga.t2_gi_sel = t2_last_good_gi;
                        fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                        fpga_restart_core(&fpga);
                        if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8) == 0) {
                            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                        }
                        t2_dma_prev_ok = t2_dma_ok_cnt;
                        t2_dma_prev_ts = __atomic_load_n(&ts.ok_pkts, __ATOMIC_RELAXED);
                        t2_dma_last_ok_ts = now;
                        t2_gi_try_ts = now;
                        t2_last_l1_ok_ts = now;
                    }
                    if (p1_cnt != t2_last_p1_cnt || p_frames != t2_prev_frames) {
                        t2_last_p1_cnt = p1_cnt;
                        t2_prev_frames = p_frames;
                        t2_last_p1_ts = now;
                    } else if (!p1_det && (now - t2_last_p1_ts) >= 1.5) {
                        t2_rx->l1_locked = 0;
                        t2_logged_lock = 0;
                    }
                    // Instant same-SDR local TX rate mirror (when Auto-BW is on & TX is active on the same LO)
                    int t2_tx_d3 = 0, t2_tx_nb = 0;
                    if (__atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) &&
                        rx_local_tx_rate_hint(&fpga, &t2_tx_d3, &t2_tx_nb) &&
                        (t2_tx_d3 != fpga.decim3 || t2_tx_nb != fpga.nb_div)) {
                        fprintf(stderr, "[dvbt2] auto-bw: matching local same-LO TX %s (d3=%d, nb=%d)\n",
                                rx_rate_label(t2_tx_d3, t2_tx_nb), t2_tx_d3, t2_tx_nb);
                        iio_dma_close(&rx_in.dma);
                        acc_len = 0;
                        ts.http_fill = 0;
                        if (fpga.t2_hw_fec_ok && fpga.regs) {
                            fpga.regs[REG_T2_RX_CFG] = 0U;
                            t2_hw_last_cfg = 0U;
                            t2_rx->l1_locked = 0;
                            t2_logged_lock = 0;
                            t2_hw_last_l1_ts = 0.0;
                            t2_hw_last_l1_seq = 0;
                        }
                        rx_switch_duplex_bw(&fpga, t2_tx_d3, t2_tx_nb, fpga.gi_sel);
                        sysfs_cache_invalidate(&g_web);
                        const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(t2_tx_d3) : 65536U;
                        if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8) == 0) {
                            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                        }
                        t2_last_p1_ts = now;
                        t2_dma_last_ok_ts = now;
                        t2_gi_try_ts = now;
                    } else if (t2_rx->l1_locked) {
                        t2_last_l1_ok_ts = now;
                        if (!t2_logged_lock) {
                            t2_logged_lock = 1;
                            fprintf(stderr, "[dvbt2] L1 LOCKED: %s %s GI %s PP%u (L_data=%u, N_fec=%u, MER=%.1f dB)\n",
                                    t2_mod_str(t2_rx->mod), t2_cod_str(t2_rx->cod), t2_gi_str(t2_rx->gi_code),
                                    (unsigned)(t2_rx->pp ? t2_rx->pp : 7), (unsigned)t2_rx->l_data,
                                    (unsigned)t2_rx->n_fec, (double)p_mer);
                        }
                        if (t2_rx->gi_code < 7) t2_last_good_gi = (int)t2_rx->gi_code;
                        if (t2_rx->gi_code < 7 && (int)t2_rx->gi_code != fpga.t2_gi_sel) {
                            const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(fpga.decim3) : 65536U;
                            fprintf(stderr, "[dvbt2] L1-pre GI %s -> updating FPGA t2_gi_sel (%d -> %u)\n",
                                    t2_gi_str(t2_rx->gi_code), fpga.t2_gi_sel, t2_rx->gi_code);
                            fpga.t2_gi_sel = (int)t2_rx->gi_code;
                            iio_dma_close(&rx_in.dma);
                            fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                            (void)iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8);
                            t2_dma_last_ok_ts = now;
                        }
                        t2_gi_try_ts = now;
                    } else if (!p1_det && !t2_rx->l1_locked && __atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) &&
                               __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) == 2 &&
                               (now - t2_last_p1_ts) >= 2.2) {
                        // Explicit DVB-T2 mode with Auto-BW: cycle through 1x / 3x / 6x / 12x / 24x while searching P1
                        static int t2_bw_step = 0;
                        int new_d3 = fpga.decim3, new_nb = fpga.nb_div;
                        if (g_cached_fs_hz > 0L && g_cached_fs_hz < 3000000L) {
                            new_d3 = 1; new_nb = 0;
                        } else {
                            ++t2_bw_step;
                            rx_auto_bw_step(&fpga, 0, t2_bw_step, &new_d3, &new_nb);
                        }
                        if (new_d3 != fpga.decim3 || new_nb != fpga.nb_div) {
                            fprintf(stderr, "[dvbt2] auto-bw: no P1 at %s -> trying %s\n",
                                    rx_rate_label(fpga.decim3, fpga.nb_div), rx_rate_label(new_d3, new_nb));
                            iio_dma_close(&rx_in.dma);
                            rx_switch_duplex_bw(&fpga, new_d3, new_nb, fpga.gi_sel);
                            sysfs_cache_invalidate(&g_web);
                            const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(new_d3) : 65536U;
                            if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8) == 0) {
                                g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                            }
                        }
                        t2_last_p1_ts = now;
                        t2_dma_last_ok_ts = now;
                        t2_gi_try_ts = now;
                    } else if (!p1_det) {
                        // Hold GI timer reset while no P1 signal is present so a freshly keyed TX
                        // always gets a full window on GI 1/32 (last good GI) before GI search hops!
                        t2_gi_try_ts = now;
                    } else if (p1_det && (now - t2_gi_try_ts) >= (t2_is_nb ? 2.2 : 1.5)) {
                        const uint32_t reopen_blk = fpga.t2_hw_fec_ok ? hw_fec_rx_blk_bytes(fpga.decim3) : 65536U;
                        for (int step = 0; step < 7; step++) {
                            t2_gi_try_idx = (t2_gi_try_idx + 1) % 7;
                            int ngi = k_t2_gi_order[t2_gi_try_idx];
                            if (ngi != fpga.t2_gi_sel) {
                                fprintf(stderr, "[dvbt2] P1 locked, searching GI -> trying %s\n", t2_gi_str((uint8_t)ngi));
                                fpga.t2_gi_sel = ngi;
                                iio_dma_close(&rx_in.dma);
                                fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                                (void)iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, reopen_blk, 8);
                                t2_dma_last_ok_ts = now;
                                break;
                            }
                        }
                        t2_gi_try_ts = now;
                    }

                    uint64_t cur_ok_pkts = __atomic_load_n(&ts.ok_pkts, __ATOMIC_RELAXED);
                    uint64_t pkts_delta = cur_ok_pkts - last_rx_pkts;
                    last_rx_pkts = cur_ok_pkts;
                    double ts_mbps = (dt > 1e-3) ? ((double)pkts_delta * 188.0 * 8.0 / dt / 1e6) : 0.0;
                    if (pkts_delta > 0) g_rx_last_stats = now;
                    int eff_locked = (t2_rx->l1_locked && g_rx_last_stats > 0.0 && (now - g_rx_last_stats) <= 1.5) ? 1 : 0;
                    if (!eff_locked) ts_mbps = 0.0;

                    pthread_mutex_lock(&g_t2_stat.mtx);
                    g_t2_stat.active        = 1;
                    g_t2_stat.l1_locked     = t2_rx->l1_locked;
                    g_t2_stat.mod           = t2_rx->mod;
                    g_t2_stat.cod           = t2_rx->cod;
                    g_t2_stat.gi_code       = t2_rx->gi_code;
                    g_t2_stat.pp            = t2_rx->pp;
                    g_t2_stat.l_data        = t2_rx->l_data;
                    g_t2_stat.n_fec         = t2_rx->n_fec;
                    g_t2_stat.mer_db        = p_mer;
                    g_t2_stat.ldpc_avg_iter = p_iter;
                    g_t2_stat.frames_ok     = p_frames;
                    g_t2_stat.fec_ok        = p_fec_ok;
                    g_t2_stat.fec_fail      = p_fec_fl;
                    g_t2_stat.bch_fixes     = p_bch;
                    g_t2_stat.ts_pkts       = p_ts;
                    g_t2_stat.ts_crc_err    = p_crc;
                    g_t2_stat.l1_pre_ok     = t2_rx->l1_pre_ok;
                    g_t2_stat.l1_pre_fail   = t2_rx->l1_pre_fail;
                    g_t2_stat.plp_drops     = p_drops;
                    g_t2_stat.p1_det        = p1_det;
                    g_t2_stat.p1_cnt        = p1_cnt;
                    pthread_mutex_unlock(&g_t2_stat.mtx);

                    struct rusage ru_now;
                    getrusage(RUSAGE_SELF, &ru_now);
                    double ru_sec = (double)ru_now.ru_utime.tv_sec + (double)ru_now.ru_utime.tv_usec * 1e-6
                                  + (double)ru_now.ru_stime.tv_sec + (double)ru_now.ru_stime.tv_usec * 1e-6;
                    double proc_cpu_pct = (dt > 1e-6) ? ((ru_sec - last_ru_sec) / dt * 100.0) : 0.0;
                    last_ru_sec = ru_sec;

                    if (now - t_last_perf >= 0.95) {
                        t_last_perf = now;
                        rx_write_perf_file(eff_locked, cur_ok_pkts, p_fec_fl + p_crc, p_bch,
                                           ts_mbps, ts_mbps, 0.0, 0.0, 0, 0, 0, proc_cpu_pct, ru_now.ru_maxrss);
                    }
                    pthread_mutex_lock(&g_web.stats_lock);
                    g_web.ts_locked    = eff_locked;
                    g_web.ok_pkts      = cur_ok_pkts;
                    g_web.bad_pkts     = p_fec_fl + p_crc;
                    g_web.rs_fixes     = p_bch;
                    g_web.ts_mbps      = ts_mbps;
                    g_web.fec_mbps     = ts_mbps;
                    g_web.proc_cpu_pct = proc_cpu_pct;
                    g_web.rss_kb       = ru_now.ru_maxrss;
                    pthread_mutex_unlock(&g_web.stats_lock);

                    // Auto mode: if P1 disappears for > 3.5 s, seamlessly fall back to DVB-T (Hybrid Core v1 & v2)
                    const double t2_l1_timeout_s = t2_is_nb ? 4.5 : 3.5;
                    if ((!fpga.t2_hw_fec_ok || fpga.hybrid_v2_ok) && __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) == 0 && !p1_det && (now - t2_last_p1_ts) >= 3.5) {
                        fprintf(stderr, "[auto-t2] DVB-T2 P1 absent %.1f s — returning RX to DVB-T\n", now - t2_last_p1_ts);
                        __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                        __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                    } else if ((!fpga.t2_hw_fec_ok || fpga.hybrid_v2_ok) && __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) == 0 &&
                               !t2_rx->l1_locked && (now - t2_last_l1_ok_ts) >= t2_l1_timeout_s) {
                        fprintf(stderr, "[auto-t2] No valid L1-Pre after %.1f s — returning to DVB-T & probing Analog NTSC\n", now - t2_last_l1_ok_ts);
                        // Cooldown prevents false-P1 DVB-T hijack loops; in Auto-BW (>= 3 MSPS), also flip
                        // 1x <-> 3x so a 1.0/1.7/2.0 MHz T2 signal stuck on 1x immediately tries 3x!
                        auto_t2_cooldown_until = now + 3.0;
                        if (__atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE)) {
                            fpga.decim3 = (g_cached_fs_hz > 0L && g_cached_fs_hz < 3000000L) ? 1 : (fpga.decim3 ? 0 : 1);
                            t_gi_search = now;
                        }
                        auto_ntsc_probe_now = 1;
                        auto_ntsc_last_probe = 0.0;
                        __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                        __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                    }
                }
                continue;
            }

            if ((active_rx_mode == RX_MODE_NTSC_AM || active_rx_mode == RX_MODE_NTSC_FM) && rx_in.use_dma && ntsc_dem) {
                const void* ptr = NULL;
                uint32_t bid = 0, blen = 0;
                int rc = iio_dma_rx_acquire(&rx_in.dma, &bid, &ptr, &blen, 40);
                if (rc == 0 && ptr && blen >= 4) {
                    size_t n_iq = blen / 4U;
                    if (ntsc_worker) {
                        int can_fill = 0, wi = 0;
                        pthread_mutex_lock(&ntsc_worker->mtx);
                        if (!ntsc_worker->pending) {
                            can_fill = 1;
                            wi = ntsc_worker->wr_idx;
                        }
                        pthread_mutex_unlock(&ntsc_worker->mtx);
                        if (can_fill) {
                            size_t space = ntsc_worker->cap_iq - ntsc_worker->fill_iq;
                            size_t take = (n_iq < space) ? n_iq : space;
                            if (take > 0) {
                                memcpy(ntsc_worker->burst_buf[wi] + 2U * ntsc_worker->fill_iq, ptr, take * 4U);
                                ntsc_worker->fill_iq += take;
                            }
                            if (ntsc_worker->fill_iq >= ntsc_worker->target_iq) {
                                pthread_mutex_lock(&ntsc_worker->mtx);
                                if (!ntsc_worker->busy) {
                                    ntsc_worker->rd_idx  = wi;
                                    ntsc_worker->work_iq = ntsc_worker->fill_iq;
                                    ntsc_worker->busy    = 1;
                                    ntsc_worker->wr_idx  = wi ^ 1;
                                    ntsc_worker->fill_iq = 0;
                                    pthread_cond_signal(&ntsc_worker->cv);
                                } else {
                                    ntsc_worker->pending    = 1;
                                    ntsc_worker->pending_iq = ntsc_worker->fill_iq;
                                    ntsc_worker->fill_iq    = 0;
                                }
                                pthread_mutex_unlock(&ntsc_worker->mtx);
                            }
                        }
                    } else {
                        if (fpga.ntsc_hw_active) ntsc_demod_process_cvbs(ntsc_dem, (const int16_t*)ptr, n_iq * 2U);
                        else                     ntsc_demod_process_iq(ntsc_dem, (const int16_t*)ptr, n_iq);
                    }
                    (void)iio_dma_rx_release(&rx_in.dma, bid);
                    // Drain FPGA 16 kHz hardware PCM audio FIFO when HW NTSC DSP is active
                    if (fpga.ntsc_hw_active && fpga.regs) {
                        int16_t hw_pcm[512];
                        size_t hw_n = 0;
                        while (hw_n + 2U <= 512U && (fpga.regs[REG_NTSC_AUD_STAT] & 1U)) {
                            uint32_t aw = fpga.regs[REG_NTSC_AUD_DATA];
                            hw_pcm[hw_n++] = (int16_t)(aw & 0xFFFFU);
                            hw_pcm[hw_n++] = (int16_t)((aw >> 16) & 0xFFFFU);
                        }
                        if (hw_n > 0) ntsc_hub_on_audio(hw_pcm, hw_n, NULL);
                    }
                } else if (rc < 0 && !g_stop) {
                    struct timespec sl = {0, 10000000L};
                    nanosleep(&sl, NULL);
                }
                double now = now_sec();
                if (now - ntsc_stat_ts >= 0.5) {
                    double dt = now - ntsc_stat_ts;
                    ntsc_stat_ts = now;
                    uint64_t df = ntsc_dem->frames_out - ntsc_prev_frames;
                    ntsc_prev_frames = ntsc_dem->frames_out;
                    pthread_mutex_lock(&g_ntsc_hub.mtx);
                    g_ntsc_hub.hsync_lock = ntsc_dem->hsync_locked;
                    g_ntsc_hub.vsync_lock = ntsc_dem->vsync_locked;
                    g_ntsc_hub.color_lock = ntsc_dem->color_locked;
                    g_ntsc_hub.fps        = (dt > 1e-3) ? ((double)df / dt) : 0.0;
                    g_ntsc_hub.snr_db     = (double)ntsc_dem->snr_est_db;
                    g_ntsc_hub.frames     = ntsc_dem->frames_out;
                    pthread_mutex_unlock(&g_ntsc_hub.mtx);

                    struct rusage ru_now;
                    getrusage(RUSAGE_SELF, &ru_now);
                    double ru_sec = (double)ru_now.ru_utime.tv_sec + (double)ru_now.ru_utime.tv_usec * 1e-6
                                  + (double)ru_now.ru_stime.tv_sec + (double)ru_now.ru_stime.tv_usec * 1e-6;
                    double proc_cpu_pct = (dt > 1e-6) ? ((ru_sec - last_ru_sec) / dt * 100.0) : 0.0;
                    last_ru_sec = ru_sec;
                    pthread_mutex_lock(&g_web.stats_lock);
                    g_web.proc_cpu_pct = proc_cpu_pct;
                    g_web.rss_kb = ru_now.ru_maxrss;
                    pthread_mutex_unlock(&g_web.stats_lock);

                    // Broadcast-style Keyed-AGC gain hold for AM-VSB (eliminates row-15 VBI gain-step line)
                    if (active_rx_mode == RX_MODE_NTSC_AM) {
                        // Guard against idle-noise PLL rail drift: if FPGA AM-VSB visual-carrier PLL
                        // is unlocked for >=1.0s, briefly pulse REG_CTRL=0->active to recenter vc_freq
                        // at -1.500 MHz so any freshly keyed TX (or TC70-10) snaps into vc_locked in <1 ms!
                        static int ntsc_vc_miss = 0;
                        if (fpga.ntsc_hw_active && fpga.regs) {
                            uint32_t ns = fpga.regs[REG_NTSC_AUD_STAT];
                            if ((ns >> 16) & 1U) {
                                ntsc_vc_miss = 0;
                            } else if (++ntsc_vc_miss >= 2) {
                                ntsc_vc_miss = 0;
                                uint32_t c_save = fpga.regs[REG_CTRL];
                                fpga.regs[REG_CTRL] = 0U;
                                struct timespec rsl = {0, 20000L}; // 20 us clean CDC reset
                                nanosleep(&rsl, NULL);
                                fpga.regs[REG_CTRL] = c_save;
                            }
                        } else {
                            ntsc_vc_miss = 0;
                        }
                        ntsc_keyed_agc_update(&ntsc_ka, &g_web,
                                              ntsc_dem->hsync_locked, ntsc_dem->vsync_locked,
                                              now, ntsc_entered_ts);
                    }

                    // If entered NTSC automatically from RX: Auto, require BOTH HSYNC & VSYNC lock
                    // and return cleanly to DVB-T/T2 if sync fails to establish (1.5 s) or drops (2.5 s)
                    if (__atomic_load_n(&g_ntsc_auto_active, __ATOMIC_ACQUIRE)) {
                        if (ntsc_dem->hsync_locked && ntsc_dem->vsync_locked) {
                            ntsc_last_lock_ts = now;
                        } else {
                            double no_lock_age = (ntsc_last_lock_ts > 0.0) ? (now - ntsc_last_lock_ts) : (now - ntsc_entered_ts);
                            double limit_s = (ntsc_last_lock_ts > 0.0) ? 2.5 : 1.5;
                            if (no_lock_age >= limit_s) {
                                fprintf(stderr, "[auto-ntsc] NTSC HSYNC/VSYNC absent %.1f s — returning RX to DVB-T/T2 Auto\n", no_lock_age);
                                ntsc_keyed_agc_release(&ntsc_ka, &g_web, "auto-return", 1);
                                __atomic_store_n(&g_ntsc_auto_active, 0, __ATOMIC_RELEASE);
                                long long rest_f = g_cached_freq_hz;
                                if (rest_f < 70000000LL) rest_f = 435250000LL;
                                char rbuf[48];
                                if (!tx_lo_is_active()) {
                                    (void)sysfs_write_str("in_voltage_sampling_frequency", "6857143");
                                    (void)sysfs_write_str("out_voltage_sampling_frequency", "6857143");
                                    g_cached_fs_hz = 6857143L;
                                }
                                (void)sysfs_write_str("in_voltage_rf_bandwidth", fpga.decim3 ? "2500000" : "6500000");
                                g_cached_bw_hz = fpga.decim3 ? 2500000L : 6500000L;
                                snprintf(rbuf, sizeof(rbuf), "%lld", rest_f);
                                (void)sysfs_write_str("out_altvoltage0_RX_LO_frequency", rbuf);
                                sysfs_cache_invalidate(&g_web);
                                __atomic_store_n(&g_rx_mode, RX_MODE_DVBT, __ATOMIC_RELEASE);
                                __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                            }
                        }
                    }
                }
                continue;
            }

            if (rx_in.use_dma) {
                const void* ptr = NULL;
                uint32_t bid = 0, blen = 0;
                int rc = iio_dma_rx_acquire(&rx_in.dma, &bid, &ptr, &blen, 40);
                if (rc == 0 && ptr && blen > 0) {
                    const uint8_t* src = (const uint8_t*)ptr;
                    size_t off = 0;
                    while (off < blen) {
                        size_t space = sizeof(ts_acc) - acc_len;
                        size_t take = (blen - off < space) ? (blen - off) : space;
                        memcpy(ts_acc + acc_len, src + off, take);
                        acc_len += take;
                        off += take;

                        size_t pos = 0;
                        while (pos + 188 <= acc_len) {
                            if (ts_acc[pos] == 0x47 &&
                                (pos + 376 > acc_len || ts_acc[pos + 188] == 0x47)) {
                                ts.ok_pkts++;
                                ts_emit_packet(&ts, ts_acc + pos);
                                pos += 188;
                            } else {
                                pos++;
                            }
                        }
                        if (pos > 0) {
                            size_t rem = acc_len - pos;
                            if (rem > 0) memmove(ts_acc, ts_acc + pos, rem);
                            acc_len = rem;
                        }
                    }
                    (void)iio_dma_rx_release(&rx_in.dma, bid);
                } else if (rc < 0 && !g_stop) {
                    struct timespec sl = {0, 20000000L};
                    nanosleep(&sl, NULL);
                }
            } else {
                uint8_t buf[3008];
                size_t nb = fread(buf, 1, sizeof(buf), rx_in.fin);
                if (nb == 0) break;
                size_t off = 0;
                while (off < nb) {
                    size_t space = sizeof(ts_acc) - acc_len;
                    size_t take = (nb - off < space) ? (nb - off) : space;
                    memcpy(ts_acc + acc_len, buf + off, take);
                    acc_len += take;
                    off += take;
                    size_t pos = 0;
                    while (pos + 188 <= acc_len) {
                        if (ts_acc[pos] == 0x47 &&
                            (pos + 376 > acc_len || ts_acc[pos + 188] == 0x47)) {
                            ts.ok_pkts++;
                            ts_emit_packet(&ts, ts_acc + pos);
                            pos += 188;
                        } else {
                            pos++;
                        }
                    }
                    if (pos > 0) {
                        size_t rem = acc_len - pos;
                        if (rem > 0) memmove(ts_acc, ts_acc + pos, rem);
                        acc_len = rem;
                    }
                }
            }

            double now = now_sec();
            // Acquisition (TPS, FEC restart on EQ lock, GI search) every 50 ms
            if (now - t_last_acq >= 0.05) {
                t_last_acq = now;
                uint32_t st = fpga.regs[REG_STATUS];
                int hw_ts_l = (int)((st >> 16) & 1U);
                int hw_eq_l = (int)((st >> 1) & 1U);

                tps_poll(&fpga, hw_eq_l, now);
                if (web_port > 0) {
                    int tps_gi = -1;
                    if (tps_auto_apply(&fpga, hw_ts_l, &tps_gi, now) && tps_gi >= 0) {
                        pthread_mutex_lock(&g_web.stats_lock);
                        g_web.gi_sel = tps_gi;
                        pthread_mutex_unlock(&g_web.stats_lock);
                    }
                }

                // Reset AGC baseline when RX port switches (RX1 and RX2 have independent antennas/noise floors)
                if (__atomic_exchange_n(&g_rx_port_switched, 0, __ATOMIC_ACQ_REL)) {
                    gain_ref = -1000.0;
                    sig_edge_fired = 0;
                    t_unlock_start = 0.0;
                    t_gi_search = now;
                    gi_step = 0;
                }

                // Signal arrival: AGC gain drop >= 6 dB on noise jumps straight to last good (BW, GI) or primary wideband tier
                if (web_port > 0 && fpga.tps_ok) {
                    char gb[32], ga[48];
                    snprintf(ga, sizeof(ga), "in_voltage%d_hardwaregain", (g_rf_port == 2) ? 1 : 0);
                    if (sysfs_read_str(ga, gb, sizeof(gb)) == 0) {
                        double g = strtod(gb, NULL);
                        if (gain_ref < -500.0 || g > gain_ref) gain_ref = g;
                        else gain_ref += (g - gain_ref) * 0.01;
                        if (g >= gain_ref - 2.0) sig_edge_fired = 0;
                        if (!hw_eq_l && !sig_edge_fired && g <= gain_ref - 6.0) {
                            sig_edge_fired = 1;
                            int bw_auto_sig = __atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE);
                            long long cf;
                            int cbw;
                            rx_cur_tuning(&cf, &cbw);
                            RxLastLock last = {0};
                            if (rx_last_for(cf, bw_auto_sig ? 0 : cbw, &last)) {
                                int want_d3 = bw_auto_sig ? rx_bw_uses_decim3((double)last.bw_mhz) : fpga.decim3;
                                int want_nb = bw_auto_sig ? (want_d3 ? dvbt_nb_div_for_bw((double)last.bw_mhz, fpga.nb_hb_ok) : 0) : fpga.nb_div;
                                fprintf(stderr, "[gi] signal at t=%.3f (gain %.0f -> %.0f dB): jumping to %s GI %s (last good)\n",
                                        now, gain_ref, g, rx_rate_label(want_d3, want_nb), dvbt_tps_gi_str(last.gi));
                                if (want_d3 != fpga.decim3 || want_nb != fpga.nb_div) {
                                    rx_switch_duplex_bw(&fpga, want_d3, want_nb, last.gi);
                                    sysfs_cache_invalidate(&g_web);
                                } else if (fpga.gi_sel != last.gi) {
                                    fpga_apply_gi(&fpga, last.gi);
                                }
                                pthread_mutex_lock(&g_web.stats_lock);
                                g_web.gi_sel = last.gi;
                                pthread_mutex_unlock(&g_web.stats_lock);
                                t_gi_search = now;
                                gi_step = 0;
                            } else if (bw_auto_sig && (fpga.nb_div != 0 || fpga.gi_sel != 0 || fpga.decim3 != ((cf >= 900000000LL) ? 0 : 1))) {
                                int want_d3 = (cf >= 900000000LL) ? 0 : 1;
                                fprintf(stderr, "[gi] signal at t=%.3f (gain %.0f -> %.0f dB): jumping to primary %s GI 1/32\n",
                                        now, gain_ref, g, rx_rate_label(want_d3, 0));
                                rx_switch_duplex_bw(&fpga, want_d3, 0, 0);
                                sysfs_cache_invalidate(&g_web);
                                pthread_mutex_lock(&g_web.stats_lock);
                                g_web.gi_sel = 0;
                                pthread_mutex_unlock(&g_web.stats_lock);
                                t_gi_search = now;
                                gi_step = 0;
                            }
                        }
                    }
                }

                if (hw_eq_l && !prev_eq_l) {
                    fprintf(stderr, "[lock] EQ lock at t=%.3f (GI %s)%s\n", now, dvbt_tps_gi_str(fpga.gi_sel),
                            hw_ts_l ? "" : ", restarting the FEC");
                    if (!hw_ts_l) fpga_restart_fec(&fpga);
                }
                if (hw_ts_l && !prev_ts_l) fprintf(stderr, "[lock] TS lock at t=%.3f\n", now);
                prev_ts_l = hw_ts_l;
                prev_eq_l = hw_eq_l;

                if (web_port > 0 && fpga.tps_ok) {
                    if (hw_eq_l) t_unlock_start = 0.0;
                    else if (t_unlock_start == 0.0) {
                        t_unlock_start = now;
                        rx_last_hint_current(&fpga);
                    }
                    if (hw_eq_l || t_gi_search == 0.0 || g_gi_search_restart) {
                        t_gi_search = now;
                        g_gi_search_restart = 0;
                        gi_step = 0;
                    } else {
                        int bw_auto_now = __atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE);
                        int tx_d3 = 0, tx_nb = 0;
                        int have_local_tx = bw_auto_now ? rx_local_tx_rate_hint(&fpga, &tx_d3, &tx_nb) : 0;
                        double cur_eff_fs = rx_eff_fs_hz(g_cached_fs_hz > 0L ? g_cached_fs_hz : 6857143L, fpga.decim3, fpga.nb_div);
                        double dwell_s = (cur_eff_fs < 400000.0) ? 2.8 :
                                         (cur_eff_fs < 900000.0) ? 2.2 :
                                         (fpga.decim3 ? 1.8 : GI_SEARCH_S);
                        if (have_local_tx && (tx_d3 != fpga.decim3 || tx_nb != fpga.nb_div)) {
                            fprintf(stderr, "[bw] auto-bw: matching local same-LO TX %s (d3=%d, nb=%d)\n",
                                    rx_rate_label(tx_d3, tx_nb), tx_d3, tx_nb);
                            rx_switch_duplex_bw(&fpga, tx_d3, tx_nb, fpga.gi_sel);
                            sysfs_cache_invalidate(&g_web);
                            t_gi_search = now;
                            gi_step = 0;
                        } else if (now - t_gi_search >= dwell_s) {
                            long long cf;
                            int cbw;
                            rx_cur_tuning(&cf, &cbw);
                            RxLastLock last = {0};
                            int have = rx_last_for(cf, bw_auto_now ? 0 : cbw, &last);
                            int ng = fpga.gi_sel;
                            int nd3 = fpga.decim3;
                            int nnb = fpga.nb_div;
                            if (bw_auto_now) {
                                if (have_local_tx) {
                                    // Local same-LO TX owns the exact rate; only cycle GI while unlocked
                                    nd3 = tx_d3;
                                    nnb = tx_nb;
                                    ng = (fpga.gi_sel + 1) & 3;
                                } else if (g_cached_fs_hz > 0L && g_cached_fs_hz < 3000000L) {
                                    // Legacy sub-3 MSPS narrowband always uses 3x FPGA FIR (decim3=1, nb_div=0)
                                    nd3 = 1;
                                    nnb = 0;
                                    ng = (fpga.decim3 == 1 && fpga.nb_div == 0) ? ((fpga.gi_sel + 1) & 3) : fpga.gi_sel;
                                } else {
                                    // Fast-first Auto-BW: on GI 1/32 scan all 5 rates (pref -> other -> 1M -> 500k -> 250k);
                                    // on GI 1/16, 1/8, 1/4 scan only the 2 wideband tiers (6M / 2M) so a missed 6M/2M
                                    // repeater returns to GI 1/32 in ~19 s instead of 42 s while keeping full sub-1 MHz scan.
                                    int n_rates = (fpga.nb_hb_ok && fpga.gi_sel == 0) ? 5 : 2;
                                    int pref_d3 = have ? rx_bw_uses_decim3((double)last.bw_mhz) : ((cf >= 900000000LL) ? 0 : 1);
                                    ++gi_step;
                                    if (gi_step >= n_rates) {
                                        gi_step = 0;
                                        if (have && (now - t_unlock_start) < RX_LAST_HOLD_S) {
                                            ng = last.gi;
                                        } else {
                                            ng = (fpga.gi_sel + 1) & 3;
                                        }
                                        rx_auto_bw_step(&fpga, pref_d3, 0, &nd3, &nnb);
                                    } else {
                                        ng = fpga.gi_sel;
                                        rx_auto_bw_step(&fpga, pref_d3, gi_step, &nd3, &nnb);
                                    }
                                }
                            } else {
                                ng = (fpga.gi_sel + 1) & 3;
                                if (have && (now - t_unlock_start) < RX_LAST_HOLD_S) {
                                    ng = last.gi;
                                } else if (have) {
                                    ++gi_step;
                                    if (gi_step & 1) {
                                        int k = (gi_step >> 1) % 3, o = 0;
                                        for (int g = 0; g < 4; ++g)
                                            if (g != last.gi) { if (o == k) ng = g; ++o; }
                                    } else {
                                        ng = last.gi;
                                    }
                                }
                            }
                            if (ng == fpga.gi_sel && nd3 == fpga.decim3 && nnb == fpga.nb_div) {
                                fpga_restart_core(&fpga);
                            } else if (nd3 != fpga.decim3 || nnb != fpga.nb_div) {
                                fprintf(stderr, "[bw] auto-bw: no lock for %.1f s (%s, GI %s): trying %s, GI %s\n",
                                        now - t_gi_search,
                                        rx_rate_label(fpga.decim3, fpga.nb_div), dvbt_tps_gi_str(fpga.gi_sel),
                                        rx_rate_label(nd3, nnb), dvbt_tps_gi_str(ng));
                                rx_switch_duplex_bw(&fpga, nd3, nnb, ng);
                                sysfs_cache_invalidate(&g_web);
                                pthread_mutex_lock(&g_web.stats_lock);
                                g_web.gi_sel = ng;
                                pthread_mutex_unlock(&g_web.stats_lock);
                            } else {
                                fprintf(stderr, "[gi] no lock for %.1f s with GI %s: trying GI %s%s\n",
                                        now - t_gi_search, dvbt_tps_gi_str(fpga.gi_sel), dvbt_tps_gi_str(ng),
                                        (have && ng == last.gi) ? " (last good)" : "");
                                fpga_apply_gi(&fpga, ng);
                                pthread_mutex_lock(&g_web.stats_lock);
                                g_web.gi_sel = ng;
                                pthread_mutex_unlock(&g_web.stats_lock);
                            }
                            t_gi_search = now;
                        }
                    }
                }
            }
            if (now - t_last_stat >= 0.5) {
                double dt = now - t_last_stat;
                t_last_stat = now;
                rx_refresh_cached_fs();
                if (__atomic_load_n(&g_bw_auto, __ATOMIC_ACQUIRE) &&
                    g_cached_fs_hz > 0L && g_cached_fs_hz < 3000000L && !fpga.decim3) {
                    fprintf(stderr, "[bw] narrowband fs=%ld Hz -> switching Auto-BW to 3x FIR immediately\n",
                            g_cached_fs_hz);
                    rx_switch_duplex_bw(&fpga, 1, 0, fpga.gi_sel);
                    sysfs_cache_invalidate(&g_web);
                    t_gi_search = now;
                }

                uint32_t st = fpga.regs[REG_STATUS];
                int hw_ts_l = (int)((st >> 16) & 1U);
                int hw_r23  = (int)((st >> 17) & 1U);
                if (hw_ts_l) g_fec_rate_23 = hw_r23;
                // CAP_VER[5]: STATUS[22:20] = code rate in use (0..4), reported while TS-locked
                g_fec_code_act = (hw_ts_l && fpga.all_rates_ok) ? (int)((st >> 20) & 7U) : -1;

                uint32_t cur_ok  = fpga.regs[REG_TS_OK_PKTS];
                uint32_t cur_bad = fpga.regs[REG_TS_BAD_PKTS];
                uint32_t cur_fix = fpga.regs[REG_TS_RS_FIXES];
                // Guard against FPGA soft-reset (fpga_restart_core zeroes HW counters -> cur < prev)
                uint32_t hw_ok_delta  = (cur_ok  >= prev_hw_ok)  ? (cur_ok  - prev_hw_ok)  : cur_ok;
                uint32_t hw_bad_delta = (cur_bad >= prev_hw_bad) ? (cur_bad - prev_hw_bad) : cur_bad;
                uint32_t hw_fix_delta = (cur_fix >= prev_hw_fix) ? (cur_fix - prev_hw_fix) : cur_fix;
                tot_hw_ok  += hw_ok_delta;
                tot_hw_bad += hw_bad_delta;
                tot_hw_fix += hw_fix_delta;
                prev_hw_ok = cur_ok; prev_hw_bad = cur_bad; prev_hw_fix = cur_fix;

                uint64_t pkts_delta = ts.ok_pkts - last_rx_pkts;
                last_rx_pkts = ts.ok_pkts;
                double ts_mbps = (double)pkts_delta * 188.0 * 8.0 / dt / 1e6;

                // Track actual decoded-packet progress so a retained HW lock bit without packets times out after 1.5 s
                if (hw_ts_l && (pkts_delta > 0 || hw_ok_delta > 0 || hw_bad_delta > 0)) {
                    g_rx_last_stats = now;
                }
                int eff_locked = hw_ts_l && (g_rx_last_stats > 0.0) && ((now - g_rx_last_stats) <= 1.5);
                if (eff_locked) {
                    if (t_ts_lock_start == 0.0) t_ts_lock_start = now;
                    if (!last_recorded && (now - t_ts_lock_start) >= RX_LAST_SETTLE_S) {
                        long long cf;
                        int cbw;
                        rx_cur_tuning(&cf, &cbw);
                        int code = (fpga.all_rates_ok) ? (int)((st >> 20) & 7U) : (hw_r23 ? 1 : 0);
                        if (cf > 0 && cbw > 0 && code <= 4) rx_last_record(cf, cbw, fpga.gi_sel, code, g_constel);
                        last_recorded = 1;
                    }
                } else {
                    t_ts_lock_start = 0.0;
                    last_recorded = 0;
                }
                if (!eff_locked) ts_mbps = 0.0;

                struct rusage ru_now;
                getrusage(RUSAGE_SELF, &ru_now);
                double ru_sec = (double)ru_now.ru_utime.tv_sec + (double)ru_now.ru_utime.tv_usec * 1e-6
                              + (double)ru_now.ru_stime.tv_sec + (double)ru_now.ru_stime.tv_usec * 1e-6;
                double proc_cpu_pct = (dt > 1e-6) ? ((ru_sec - last_ru_sec) / dt * 100.0) : 0.0;
                last_ru_sec = ru_sec;

                // /api/perf receiver block (tmpfs) in HW FEC mode too; no Viterbi / pipe stages here
                if (now - t_last_perf >= 0.95) {
                    t_last_perf = now;
                    rx_write_perf_file(eff_locked, (tot_hw_ok > 0) ? tot_hw_ok : ts.ok_pkts, tot_hw_bad, tot_hw_fix,
                                       ts_mbps, ts_mbps * (204.0 / 188.0), 0.0, 0.0, 0, 0, 0,
                                       proc_cpu_pct, ru_now.ru_maxrss);
                }

                pthread_mutex_lock(&g_web.stats_lock);
                g_web.ts_locked        = eff_locked;
                g_web.ok_pkts          = (tot_hw_ok > 0) ? tot_hw_ok : ts.ok_pkts;
                g_web.bad_pkts         = tot_hw_bad;
                g_web.rs_fixes         = tot_hw_fix;
                g_web.ts_mbps          = ts_mbps;
                g_web.fec_mbps         = ts_mbps * (204.0 / 188.0);
                g_web.pipe_slots_used  = 0;
                g_web.pipe_slots_max   = 0;
                g_web.pipe_slots_cap   = 0;
                g_web.pipe_full_stalls = 0;
                g_web.vit_mbps         = 0.0;
                g_web.stage2_mbps      = 0.0;
                g_web.proc_cpu_pct     = proc_cpu_pct;
                g_web.rss_kb           = ru_now.ru_maxrss;
                pthread_mutex_unlock(&g_web.stats_lock);

                if (rx_in.use_dma) {
                    rx_refresh_cached_fs();
                    uint32_t want_blk = hw_fec_rx_blk_bytes(fpga.decim3);
                    if (want_blk != rx_in.dma.block_size) {
                        iio_dma_close(&rx_in.dma);
                        if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, want_blk, 6) == 0) {
                            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
                            acc_len = 0;
                            fprintf(stderr, "[rx_dma] resized HW-FEC DMA -> %u x %u B (%u TS pkts/blk, fs=%.3f MSPS, d3=%d, nb=%d)\n",
                                    rx_in.dma.num_blocks, rx_in.dma.block_size, rx_in.dma.block_size / 188U,
                                    (double)g_cached_fs_hz / 1e6, fpga.decim3, fpga.nb_div);
                        }
                    }
                }

                if (web_port > 0) {
                    // Unlock-triggered Auto-NTSC Detector (RX: Auto only):
                    // Runs BEFORE P1 auto-switch when triggered by auto_ntsc_probe_now (false P1 hits from
                    // periodic 15.734 kHz NTSC AM-VSB), or when DVB-T/T2 stay unlocked >=2.5 s.
                    // Never changes AD9361 sample rate while local DVB-T/T2 TX is active!
                    // Only skip Auto-NTSC when genuine RS-verified DVB-T TS lock (eff_locked) is active;
                    // a strong analog FM-ATV carrier can spuriously toggle eq_l_now with 0 TS packets.
                    int p1_now = fpga.t2_ok ? (int)(fpga.regs[REG_T2_P1_STAT] & 1U) : 0;
                    if (eff_locked || __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) != 0) {
                        auto_ntsc_unlocked_since = now;
                        auto_ntsc_probe_now = 0;
                    } else if (rx_in.use_dma && __atomic_load_n(&g_rx_mode, __ATOMIC_ACQUIRE) == RX_MODE_DVBT &&
                               (auto_ntsc_probe_now || (!p1_now && (now - auto_ntsc_unlocked_since) >= 2.5 && (now - auto_ntsc_last_probe) >= 3.5))) {
                        auto_ntsc_probe_now = 0;
                        char fs_buf[32] = "";
                        long cur_fs = (sysfs_read_str("in_voltage_sampling_frequency", fs_buf, sizeof(fs_buf)) == 0)
                                    ? atol(fs_buf) : 6857143L;
                        int tx_on = tx_lo_is_active();
                        int fs_is_am = (cur_fs >= 9200000L && cur_fs <= 10000000L);
                        int fs_is_fm = (cur_fs >= 14000000L && cur_fs <= 14800000L);
                        // Skip probing when local DVB-T/T2 TX owns the shared 6.857 MSPS clock
                        if (!(tx_on && !fs_is_am && !fs_is_fm)) {
                            auto_ntsc_last_probe = now;
                            long long cur_disp_f = g_cached_freq_hz;
                            if (cur_disp_f < 70000000LL) {
                                char lf_buf[32] = "";
                                if (sysfs_read_str("out_altvoltage0_RX_LO_frequency", lf_buf, sizeof(lf_buf)) == 0)
                                    cur_disp_f = atoll(lf_buf);
                            }
                            if (cur_disp_f < 70000000LL) cur_disp_f = 434000000LL;
                            int probe_is_fm = 0;
                            int need_fs_sw = 0;
                            if (fs_is_am)      { probe_is_fm = 0; need_fs_sw = 0; }
                            else if (fs_is_fm) { probe_is_fm = 1; need_fs_sw = 0; }
                            else {
                                need_fs_sw = 1;
                                // On 23 cm+ (>=900 MHz), prioritize FM-ATV (2:1); on 70 cm (<900 MHz), prioritize AM-VSB (2:1)
                                probe_is_fm = (cur_disp_f >= 900000000LL) ? ((auto_ntsc_probe_alt % 3) != 2) : ((auto_ntsc_probe_alt % 3) == 2);
                                auto_ntsc_probe_alt++;
                            }
                            // CRITICAL RF SAFETY: NEVER change AD9363A sampling_frequency during idle Auto-NTSC
                            // probing! Writing sampling_frequency triggers the AD9361 kernel driver's internal
                            // TX quadrature calibration, which briefly pulses TX1 and trips external RF-sense PAs!
                            // Instead, probe directly at the CURRENT sample rate (6.857 MSPS when idle, or
                            // 9.6/14.4 MSPS if local NTSC TX is active), touching ONLY RX_LO_frequency (pure RX).
                            // Only switch sampling_frequency to 9.6/14.4 MSPS AFTER genuine 2/2-block NTSC confirms!
                            long probe_fs = (cur_fs > 1000000L) ? cur_fs : 6857143L;
                            long target_fs = probe_is_fm ? (long)NTSC_FM_FS_HZ : (long)NTSC_AM_FS_HZ;
                            long target_bw = probe_is_fm ? 14000000L : 7000000L;
                            long long p_lo = probe_is_fm ? cur_disp_f : (cur_disp_f + (long long)NTSC_AM_CARRIER_OFF_HZ);
                            int ch_base = (g_rf_port == 2) ? 2 : 0;
                            char sbuf[48];

                            iio_dma_close(&rx_in.dma);
                            fpga.t2_rx_en = 0;
                            if (fpga.regs) fpga.regs[REG_CTRL] = 0U;
                            // CRITICAL RF SAFETY: Touch ONLY RX_LO_frequency (pure RX synthesizer).
                            // NEVER write in_voltage_rf_bandwidth or sampling_frequency during idle probe
                            // (both trigger ad9361_tx_quad_calib in the kernel driver -> TX1 RF spike!).
                            if (g_cached_bw_hz < 6000000L) {
                                (void)sysfs_write_str("in_voltage_rf_bandwidth", "6500000");
                                g_cached_bw_hz = 6500000L;
                            }
                            snprintf(sbuf, sizeof(sbuf), "%lld", p_lo);
                            (void)sysfs_write_str("out_altvoltage0_RX_LO_frequency", sbuf);
                            // Wait 40 ms for AD9363A RX LO PLL & AGC to lock after +1.50 MHz retune
                            { struct timespec pll_ts = {0, 40000000L}; nanosleep(&pll_ts, NULL); }

                            int ntsc_consec = 0;
                            int ntsc_hit = 0;
                            NtscProbeMetrics best_m;
                            memset(&best_m, 0, sizeof(best_m));
                            IioDma p_dma;
                            memset(&p_dma, 0, sizeof(p_dma));
                            p_dma.fd = -1;
                            if (iio_dma_open_ch(&p_dma, "cf-ad9361-lpc", 0, 65536U, 4, ch_base) == 0) {
                                const void* pptr = NULL;
                                uint32_t pbid = 0, pblen = 0;
                                // Discard 1 initial settling block, then require 2 consecutive blocks
                                // (out of up to 3 blocks) to pass ALL physical NTSC invariants
                                // (sharp 1H/2H HSYNC + 4.7 us folded pulse shape + AM visual carrier peak).
                                if (iio_dma_rx_acquire(&p_dma, &pbid, &pptr, &pblen, 80) == 0) {
                                    (void)iio_dma_rx_release(&p_dma, pbid);
                                }
                                for (int pb = 0; pb < 3 && !ntsc_hit; ++pb) {
                                    if (iio_dma_rx_acquire(&p_dma, &pbid, &pptr, &pblen, 80) == 0 && pptr && pblen >= 32768U) {
                                        NtscProbeMetrics bm;
                                        int ok_b = rx_probe_ntsc_iq((const int16_t*)pptr, pblen / 4U, (double)probe_fs, probe_is_fm, &bm);
                                        if (ok_b) {
                                            ntsc_consec++;
                                            best_m = bm;
                                            if (ntsc_consec >= 2) ntsc_hit = 1;
                                        } else {
                                            ntsc_consec = 0;
                                        }
                                        (void)iio_dma_rx_release(&p_dma, pbid);
                                    }
                                }
                                iio_dma_close(&p_dma);
                            }

                            if (ntsc_hit) {
                                fprintf(stderr, "[auto-ntsc] Analog NTSC %s confirmed @ %.3f MSPS (2/2 blks: r1=%.2f r2=%.2f side=%.2f w=%.1fus vc=%.1fdB, %.3f MHz) — switching RX to %s\n",
                                        probe_is_fm ? "FM-ATV" : "AM-VSB", (double)probe_fs / 1e6,
                                        best_m.r1, best_m.r2, best_m.r_side,
                                        best_m.pulse_us, best_m.vc_peak_db, (double)cur_disp_f / 1e6,
                                        probe_is_fm ? "ntsc_fm" : "ntsc_am");
                                // Switch sample rate ONCE only after genuine NTSC is confirmed (and never if TX active)
                                if (need_fs_sw && !tx_lo_is_active()) {
                                    snprintf(sbuf, sizeof(sbuf), "%ld", target_fs);
                                    (void)sysfs_write_str("in_voltage_sampling_frequency", sbuf);
                                    (void)sysfs_write_str("out_voltage_sampling_frequency", sbuf);
                                }
                                snprintf(sbuf, sizeof(sbuf), "%ld", target_bw);
                                (void)sysfs_write_str("in_voltage_rf_bandwidth", sbuf);
                                g_cached_freq_hz = cur_disp_f;
                                g_cached_fs_hz = target_fs;
                                g_cached_bw_hz = target_bw;
                                g_ntsc_audio_mhz = probe_is_fm ? 6.0 : 4.5;
                                __atomic_store_n(&g_ntsc_auto_active, 1, __ATOMIC_RELEASE);
                                __atomic_store_n(&g_rx_mode, probe_is_fm ? RX_MODE_NTSC_FM : RX_MODE_NTSC_AM, __ATOMIC_RELEASE);
                                __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                                sysfs_cache_invalidate(&g_web);
                                continue;
                            } else {
                                // No NTSC: restore RX LO, FPGA, and 188B TS DMA (zero BW/clock/TX touch!)
                                snprintf(sbuf, sizeof(sbuf), "%lld", cur_disp_f);
                                (void)sysfs_write_str("out_altvoltage0_RX_LO_frequency", sbuf);
                                fpga_apply_ctrl(&fpga, fpga.gi_sel, fpga.decim3);
                                (void)iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, hw_fec_rx_blk_bytes(fpga.decim3), 6);
                                acc_len = 0;
                                if (fpga.t2_ok) auto_p1_prev = (uint16_t)((fpga.regs[REG_T2_P1_STAT] >> 16) & 0xFFFFU);
                            }
                        }
                    }

                    // Always-on FPGA v9.1 P1 Auto-Detector: switch DVB-T -> DVB-T2 when P1 hits >= 2 while unlocked.
                    // Guard against strong DVB-T OFDM false-triggers: never hijack when DVB-T EQ/TS is locked,
                    // honor post-failure cooldown, and scale max plausible P1 burst rate to live eff_fs
                    // (HW-FEC L_data=16 frames run at 43..173 frames/s across 2..8 MHz, i.e. 22..87 hits/0.5 s!).
                    if (rx_in.use_dma && fpga.t2_ok && __atomic_load_n(&g_rx_std_mode, __ATOMIC_ACQUIRE) == 0) {
                        uint32_t p1st = fpga.regs[REG_T2_P1_STAT];
                        int p1_det = (int)(p1st & 1U);
                        uint16_t p1_cnt = (uint16_t)((p1st >> 16) & 0xFFFFU);
                        uint16_t dp1 = (uint16_t)(p1_cnt - auto_p1_prev);
                        auto_p1_prev = p1_cnt;
                        double eff_fs_p1 = rx_eff_fs_hz(g_cached_fs_hz > 0L ? g_cached_fs_hz : 6857143L, fpga.decim3, fpga.nb_div);
                        uint32_t max_dp1 = (uint32_t)(eff_fs_p1 * (dt > 0.1 ? dt : 0.5) / 22000.0) + 16U;
                        int dvbt_locked_now = (eff_locked || hw_ts_l || (((st >> 1) & 1U) != 0U));
                        if (!dvbt_locked_now && now >= auto_t2_cooldown_until && p1_det) {
                            if (dp1 > 0 && dp1 <= max_dp1) {
                                auto_p1_hits += dp1;
                                auto_p1_last_ts = now;
                            } else if (dp1 > max_dp1) {
                                auto_p1_hits = 0;
                            }
                            if (auto_p1_hits >= 2) {
                                fprintf(stderr, "[auto-t2] DVB-T2 P1 preamble detected (%u hits, max=%u) — switching RX to DVB-T2\n",
                                        auto_p1_hits, max_dp1);
                                auto_p1_hits = 0;
                                __atomic_store_n(&g_rx_mode, RX_MODE_DVBT2, __ATOMIC_RELEASE);
                                __atomic_add_fetch(&g_rx_mode_seq, 1U, __ATOMIC_RELEASE);
                            }
                        } else if (dvbt_locked_now || (auto_p1_last_ts > 0.0 && (now - auto_p1_last_ts) > 2.0)) {
                            auto_p1_hits = 0;
                        }
                    }

                    int gi_l = (int)(st & 1U);
                    if (gi_l && pkts_delta == 0 && !tps_unsupported_now(now)) {
                        if (t_gi_stall == 0.0) t_gi_stall = now;
                        if ((now - t_gi_stall) >= 3.0 && (now - t_last_reacq) >= 4.0) {
                            fprintf(stderr, "[rx_wd] GI locked 3s with 0 HW-FEC TS pkts — forcing clean FPGA re-acquisition\n");
                            rx_park_for_reacquire(&fpga, 1);
                            fpga_restart_core(&fpga);
                            t_last_reacq = now;
                            t_gi_stall = 0.0;
                        }
                    } else {
                        t_gi_stall = 0.0;
                    }
                }
            }
        }

        ntsc_keyed_agc_release(&ntsc_ka, &g_web, "shutdown", 1);
        ntsc_burst_worker_destroy(&ntsc_worker);
        if (ntsc_dem) { free(ntsc_dem); ntsc_dem = NULL; }
        t2_plp_worker_destroy(&t2_plp, t2_rx);
        if (t2_rx) { free(t2_rx); t2_rx = NULL; }
        ntsc_hub_wake_all();
        rx_input_close(&rx_in);
        ts_flush_tx(&ts);
        if (ts.out_file && ts.out_file != stdout) fclose(ts.out_file);
        if (ts.udp_sock >= 0) close(ts.udp_sock);
        RX_CLEANUP_THREADS();
        fpga_close(&fpga);
        fprintf(stderr, "\n=== dvbt_rx_daemon (FPGA-HW-FEC) Summary ===\n"
                        "HW RS(204,188) OK  : %llu pkts | UNCORR: %llu | RS byte fixes: %llu\n",
                (unsigned long long)tot_hw_ok, (unsigned long long)tot_hw_bad, (unsigned long long)tot_hw_fix);
        return (tot_hw_ok > 0 && tot_hw_bad == 0) ? 0 : 1;
    }

    int8_t* cur_buf  = (int8_t*)malloc(CHUNK_PAIRS * 2);
    int8_t* next_buf = (int8_t*)malloc(CHUNK_PAIRS * 2);
    int8_t  pre_buf[VIT_PRE * 2];

    double t_start = now_sec();
    uint64_t total_pairs = 0;

    // Launch 2 parallel NEON Viterbi workers + Stage-2 (Forney + RS + PRBS + UDP/HTTP)
    DualCorePipe* pipe2 = (DualCorePipe*)malloc(sizeof(DualCorePipe));
    pipe_init(pipe2, &ts, web_port, t_start);
    pthread_t vit_tids[NUM_VIT_WORKERS];
    pthread_t stage2_tid;
    for (int w = 0; w < NUM_VIT_WORKERS; ++w) {
        if (pthread_create(&vit_tids[w], NULL, vit_worker_fn, pipe2) != 0) {
            perror("[vit] pthread_create");
            RX_CLEANUP_THREADS();
            fpga_close(&fpga);
            return 1;
        }
    }
    if (pthread_create(&stage2_tid, NULL, stage2_thread_fn, pipe2) != 0) {
        perror("[stage2] pthread_create");
        RX_CLEANUP_THREADS();
        fpga_close(&fpga);
        return 1;
    }

    for (int iter = 0; (bench_iters == 0 || iter < bench_iters) && !g_stop; ++iter) {
        RxInput rx_in;
        g_soft_off = 0;   // new input stream: soft values start on the symbol grid
        memset(&rx_in, 0, sizeof(rx_in));
        rx_in.dma.fd = -1;
        if (direct_dma) {
            // 6 x 32,768 B direct zero-copy FPGA RX DMA blocks:
            // 1 block = 3.34 ms @ 6 MHz (10.0 ms @ 2 MHz) steady-state latency, 20 ms overrun margin!
            if (iio_dma_open(&rx_in.dma, "cf-ad9361-lpc", 0, CHUNK_PAIRS * 2, 6) != 0) {
                fprintf(stderr, "[rx_dma] ERROR: failed to open direct IIO RX DMA (cf-ad9361-lpc, errno=%d)\n", errno);
                break;
            }
            rx_in.use_dma = 1;
            g_rx_direct_dma = 1;
            g_rx_dma_ring_bytes = rx_in.dma.num_blocks * rx_in.dma.block_size;
            iio_dma_set_realtime(40);
            fprintf(stderr, "[rx_dma] Direct zero-copy FPGA RX DMA active: %u x %u B (%.2f ms/blk @ 6 MHz)\n",
                    rx_in.dma.num_blocks, rx_in.dma.block_size,
                    (double)rx_in.dma.block_size / 9818180.0 * 1000.0);
        } else {
            rx_in.fin = (strcmp(in_path, "-") == 0) ? stdin : fopen(in_path, "rb");
            if (!rx_in.fin) { perror("fopen input"); break; }
#ifdef F_SETPIPE_SZ
            if (rx_in.fin == stdin) {
                (void)fcntl(STDIN_FILENO, F_SETPIPE_SZ, 1048576);
                setvbuf(rx_in.fin, NULL, _IONBF, 0); // Direct unbuffered pipe reads
            }
#endif
        }

        int need_reset = (iter > 0) ? 1 : 0;
        int cur_fec_23 = g_fec_rate_23;
        int cur_buf_fec_23 = cur_fec_23;
        int seen_cfg_seq = g_cfg_seq;
        int ph_tries = 0;
        uint64_t next_phase_check_seq = 6; // Wait for Stage-2 to process chunks before shifting phase/rate
        size_t pre_len = 0;
        size_t cur_len = read_soft_pairs(&rx_in, cur_buf, CHUNK_PAIRS, cur_fec_23, 0);

        while (cur_len > 0 && !g_stop) {
            int shift_ph = 0;
            int want_fec_23 = g_fec_rate_23;
            int cur_cfg_seq = g_cfg_seq;
            if (want_fec_23 != cur_fec_23 || cur_cfg_seq != seen_cfg_seq) {
                cur_fec_23 = want_fec_23;
                seen_cfg_seq = cur_cfg_seq;
                ph_tries = 0;
                need_reset = 1;
                pre_len = 0;
            }
            pthread_mutex_lock(&pipe2->mtx);
            uint64_t consumed = pipe2->next_consume;
            uint64_t submitted = pipe2->next_submit;
            pthread_mutex_unlock(&pipe2->mtx);
            if (ts.locked) {
                ph_tries = 0;
                next_phase_check_seq = submitted + (cur_fec_23 ? 6 : 10);
            } else if (consumed >= next_phase_check_seq) {
                if (cur_fec_23) {
                    if (web_port > 0 && ++ph_tries >= 3 && !tps_rate_applied()) {
                        // All 3 rate-2/3 puncture phases tried -> auto-try rate-1/2 (unless TPS gave the rate)
                        g_fec_rate_23 = 0;
                        cur_fec_23 = 0;
                        ph_tries = 0;
                        need_reset = 1;
                        pre_len = 0;
                        next_phase_check_seq = submitted + 10;
                    } else {
                        if (ph_tries >= 3) ph_tries = 0;
                        shift_ph = 1;
                        next_phase_check_seq = submitted + 5;
                    }
                } else if (web_port > 0 && !tps_rate_applied()) {
                    // Rate-1/2 unlocked -> auto-try rate-2/3 (unless TPS gave the rate)
                    g_fec_rate_23 = 1;
                    cur_fec_23 = 1;
                    ph_tries = 0;
                    need_reset = 1;
                    pre_len = 0;
                    next_phase_check_seq = submitted + 5;
                }
            }
            size_t next_len = read_soft_pairs(&rx_in, next_buf, CHUNK_PAIRS, cur_fec_23, shift_ph);
            double main_cpu = thread_cpu_s();
            pthread_mutex_lock(&g_pv_mtx);
            g_cpu_main_s = main_cpu;
            pthread_mutex_unlock(&g_pv_mtx);
            size_t post_len = (next_len >= VIT_POST) ? VIT_POST : next_len;
            total_pairs += cur_len;

            // Wait for free pipeline slot (track depth & full-stall events for load testing)
            pthread_mutex_lock(&pipe2->mtx);
            int cur_used = (int)(pipe2->next_submit - pipe2->next_consume);
            if (cur_used > pipe2->max_slots_used) pipe2->max_slots_used = cur_used;
            if (cur_used >= PIPE_SLOTS) pipe2->full_stalls++;
            while ((pipe2->next_submit - pipe2->next_consume) >= PIPE_SLOTS && !g_stop) {
                pthread_cond_wait(&pipe2->can_submit, &pipe2->mtx);
            }
            if (g_stop) {
                pthread_mutex_unlock(&pipe2->mtx);
                break;
            }
            uint64_t seq = pipe2->next_submit;
            PipeSlot* s = &pipe2->slots[seq % PIPE_SLOTS];
            pthread_mutex_unlock(&pipe2->mtx);

            // Pack [pre_overlap | payload | post_lookahead] for stateless parallel Viterbi
            if (pre_len > 0) memcpy(s->soft_xy, pre_buf, pre_len * 2);
            memcpy(s->soft_xy + pre_len * 2, cur_buf, cur_len * 2);
            if (post_len > 0) memcpy(s->soft_xy + (pre_len + cur_len) * 2, next_buf, post_len * 2);
            s->pre_len     = pre_len;
            s->payload_len = cur_len;
            s->post_len    = post_len;
            s->fec_rate_23 = cur_buf_fec_23;
            s->reset_sync  = need_reset;
            need_reset     = 0;

            pthread_mutex_lock(&pipe2->mtx);
            s->state = SLOT_PENDING;
            pipe2->next_submit++;
            pipe2->pairs_processed_hint = total_pairs;
            pthread_cond_signal(&pipe2->can_work);
            pthread_mutex_unlock(&pipe2->mtx);

            // Save trailing VIT_PRE pairs of cur_buf as pre-overlap for next chunk
            if (cur_len >= VIT_PRE) {
                memcpy(pre_buf, cur_buf + (cur_len - VIT_PRE) * 2, VIT_PRE * 2);
                pre_len = VIT_PRE;
            } else {
                size_t keep = (pre_len + cur_len > VIT_PRE) ? (VIT_PRE - cur_len) : pre_len;
                if (keep > 0) memmove(pre_buf, pre_buf + (pre_len - keep) * 2, keep * 2);
                memcpy(pre_buf + keep * 2, cur_buf, cur_len * 2);
                pre_len = keep + cur_len;
            }

            // Swap cur_buf <-> next_buf
            int8_t* tmp = cur_buf;
            cur_buf = next_buf;
            next_buf = tmp;
            cur_len = next_len;
            cur_buf_fec_23 = cur_fec_23;

            // In looped file preview mode (-b 0), pace smoothly to ~4.91 Mbps DVB-T real-time rate
            if (!direct_dma && bench_iters == 0) {
                double target_t = t_start + (double)total_pairs / 4909090.0;
                double rem = target_t - now_sec();
                if (rem > 0.001) {
                    struct timespec ts_slp = {(time_t)rem, (long)((rem - (time_t)rem) * 1e9)};
                    nanosleep(&ts_slp, NULL);
                }
            }
        }

        rx_input_close(&rx_in);
    }

    // Signal EOF and drain workers + Stage-2 cleanly
    pthread_mutex_lock(&pipe2->mtx);
    pipe2->eof = 1;
    pthread_cond_broadcast(&pipe2->can_work);
    pthread_cond_broadcast(&pipe2->can_consume);
    pthread_mutex_unlock(&pipe2->mtx);

    for (int w = 0; w < NUM_VIT_WORKERS; ++w) {
        pthread_join(vit_tids[w], NULL);
    }
    pthread_mutex_lock(&pipe2->mtx);
    pthread_cond_broadcast(&pipe2->can_consume);
    pthread_mutex_unlock(&pipe2->mtx);
    pthread_join(stage2_tid, NULL);

    double t_vit_cpu  = pipe2->t_vit_cpu_total;
    double t_ts_total = pipe2->t_stage2_total;
    pipe_destroy(pipe2);
    free(pipe2);

    ts_flush_tx(&ts);
    if (ts.out_file && ts.out_file != stdout) fclose(ts.out_file);
    if (ts.udp_sock >= 0) close(ts.udp_sock);
    RX_CLEANUP_THREADS();
#undef RX_CLEANUP_THREADS
    fpga_close(&fpga);
    free(cur_buf);
    free(next_buf);

    double elapsed = now_sec() - t_start;
    double vit_1core_mbps = (t_vit_cpu > 0.0) ? ((double)total_pairs / t_vit_cpu / 1e6) : 0.0;
    double ts_mbps  = (t_ts_total > 0.0)  ? ((double)total_pairs / t_ts_total  / 1e6) : 0.0;
    double full_mbps = (elapsed > 0.0) ? ((double)total_pairs / elapsed / 1e6) : 0.0;
#ifdef __ARM_NEON
    const char* arch = "ARM-NEON-DualCore";
#else
    const char* arch = "Scalar-DualCore";
#endif
    fprintf(stderr,
            "\n=== dvbt_rx_daemon (%s) Summary ===\n"
            "Decoded soft pairs : %llu (%.3f s -> %.2f Mbps sustained | 1-Core-Viterbi=%.2f Mbps, Forney+RS=%.2f Mbps)\n"
            "RS(204,188) OK     : %llu pkts | UNCORR: %llu | RS byte fixes: %llu\n",
            arch, (unsigned long long)total_pairs, elapsed, full_mbps, vit_1core_mbps, ts_mbps,
            (unsigned long long)ts.ok_pkts,
            (unsigned long long)ts.bad_pkts,
            (unsigned long long)ts.rs_bytes);
    fprintf(stderr, "Pre-Viterbi BER   : %.3e (%llu / %llu coded bits)\n",
            g_pv_bits ? (double)g_pv_err / (double)g_pv_bits : 0.0,
            (unsigned long long)g_pv_err, (unsigned long long)g_pv_bits);

    return (ts.ok_pkts > 0 && ts.bad_pkts == 0) ? 0 : 1;
}
