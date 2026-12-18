// ============================================================================
// Zero-Dependency Real-Time Analog NTSC (AM-VSB & FM-ATV) IQ Test-Card Encoder
// ============================================================================
// Generates broadcast-grade NTSC SMPTE 7-bar color test pattern + FM audio
// subcarrier (4.5 MHz for AM-VSB, 4.5/6.0 MHz for FM-ATV) over AD9363A raw IQ
// bypass (TX CTRL=0) on LibreSDR / PlutoSky R2.
//
// Works on ALL Tezuka FPGA cores (v9, Hybrid v1, Dedicated HW-FEC T2, Hybrid v2)
// with zero FPGA rebuild.
//
// RF Safety:
//   - Defaults strictly to TX2 (--port 2) with TX1 forced to -89.0 dB muted.
//   - Always restores TX1 & TX2 to -89.0 dB muted on SIGINT/SIGTERM/exit.
// ============================================================================
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "iio_dma.h"
#include "ntsc_demod.h"
#include "ntsc_tx_core.h"

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

// ============================================================================
// AD9361 Sysfs + TX FPGA Bypass Helpers (TX1 ALWAYS safety muted!)
// ============================================================================
static char g_phy_dir[128] = "";

static int find_ad9361_phy(void) {
    int idx = iio_dma_find_device("ad9361-phy");
    if (idx < 0) return -1;
    snprintf(g_phy_dir, sizeof(g_phy_dir), "/sys/bus/iio/devices/iio:device%d", idx);
    return 0;
}

static int phy_write(const char* attr, const char* val) {
    if (!g_phy_dir[0]) return -1;
    char p[256];
    snprintf(p, sizeof(p), "%s/%s", g_phy_dir, attr);
    return iio_dma_write_sysfs(p, val);
}

static void tx_safety_mute_all(void) {
    if (!g_phy_dir[0]) return;
    (void)phy_write("out_voltage0_hardwaregain", "-89.0");
    (void)phy_write("out_voltage1_hardwaregain", "-89.0");
    (void)phy_write("out_altvoltage1_TX_LO_powerdown", "1");
}

static void tx_fpga_set_bypass(void) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) return;
    volatile uint32_t* regs = (volatile uint32_t*)mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x43C40000UL);
    if (regs != MAP_FAILED) {
        if (regs[1] == 0x44565458U) { // "DVTX"
            regs[0] = 0U; // Raw IQ bypass!
        }
        munmap((void*)regs, 0x1000);
    }
    close(fd);
}

// ============================================================================
// Offline Self-Test Against sw/ntsc_demod.h
// ============================================================================
typedef struct {
    int     frames;
    size_t  last_jpeg_len;
    uint8_t last_jpeg[NTSC_JPEG_MAX_SZ];
    int16_t pcm[16000];
    size_t  pcm_n;
} SimSink;

static void sim_on_frame(const uint8_t* jpg, size_t len, void* u) {
    SimSink* s = (SimSink*)u;
    if (len <= sizeof(s->last_jpeg)) {
        memcpy(s->last_jpeg, jpg, len);
        s->last_jpeg_len = len;
    }
    s->frames++;
}

static void sim_on_audio(const int16_t* pcm, size_t n, void* u) {
    SimSink* s = (SimSink*)u;
    for (size_t i = 0; i < n && s->pcm_n < 16000; ++i) s->pcm[s->pcm_n++] = pcm[i];
}

static double goertzel_pwr(const int16_t* pcm, size_t n, double fs, double f_hz) {
    double w = 2.0 * M_PI * f_hz / fs;
    double c = 2.0 * cos(w), s1 = 0.0, s2 = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double s0 = (double)pcm[i] + c * s1 - s2;
        s2 = s1; s1 = s0;
    }
    return s1 * s1 + s2 * s2 - c * s1 * s2;
}

static int run_sim_test(NtscMode mode, double fs_hz, double audio_mhz, double tone_hz, const char* jpg_out) {
    size_t n_iq = 0;
    int16_t* buf = ntsc_build_iq_buffer(mode, fs_hz, audio_mhz, tone_hz, &n_iq);
    if (!buf) { fprintf(stderr, "OOM\n"); return 1; }

    NtscDemod dem;
    SimSink sink;
    memset(&sink, 0, sizeof(sink));
    ntsc_demod_init(&dem, mode, fs_hz, 1, 0, audio_mhz, sim_on_frame, &sink, sim_on_audio, &sink);

    // Feed 3 loops (~100 ms) of the circular buffer to verify seamless wrap!
    for (int rep = 0; rep < 3; ++rep) {
        for (size_t off = 0; off < n_iq; off += 4096) {
            size_t chunk = (n_iq - off < 4096) ? (n_iq - off) : 4096;
            ntsc_demod_process_iq(&dem, buf + 2 * off, chunk);
        }
    }
    free(buf);

    size_t skip = sink.pcm_n / 4;
    double p_sig = (sink.pcm_n > skip + 64) ? goertzel_pwr(sink.pcm + skip, sink.pcm_n - skip, NTSC_AUDIO_SR, tone_hz) : 0.0;
    double p_ref = (sink.pcm_n > skip + 64) ? goertzel_pwr(sink.pcm + skip, sink.pcm_n - skip, NTSC_AUDIO_SR, 2300.0) + 1.0 : 1.0;
    double snr_db = (p_sig > 0.0) ? 10.0 * log10(p_sig / p_ref) : -99.0;

    printf("[NTSC_TX SIM %s] iq_buf=%zu (%.1f ms) hsync=%d vsync=%d color=%d frames=%d jpeg=%zuB audio_1kHz_SNR=%.1f dB\n",
           mode == NTSC_MODE_AM_VSB ? "AM-VSB" : "FM-ATV",
           n_iq, (double)n_iq / fs_hz * 1e3,
           dem.hsync_locked, dem.vsync_locked, dem.color_locked,
           sink.frames, sink.last_jpeg_len, snr_db);
    if (jpg_out && jpg_out[0] && sink.last_jpeg_len > 0) {
        FILE* f = fopen(jpg_out, "wb");
        if (f) { fwrite(sink.last_jpeg, 1, sink.last_jpeg_len, f); fclose(f); }
    }
    return (dem.hsync_locked && dem.vsync_locked && dem.color_locked && sink.frames >= 2 && snr_db >= 20.0) ? 0 : 1;
}

int main(int argc, char** argv) {
    NtscMode mode = NTSC_MODE_AM_VSB;
    double freq_mhz = 434.0;
    double audio_mhz = 4.5;
    double atten_db = -22.0;
    double tone_hz = 1000.0;
    double duration_s = 15.0;
    int port = 2; // Strictly TX2 by default!
    int sim_test = 0;
    int set_fs = 0;
    const char* sim_jpg = "/tmp/ntsc_tx_sim.jpg";

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-m") == 0 && i + 1 < argc) {
            ++i;
            mode = (strcmp(argv[i], "fm") == 0 || strcmp(argv[i], "fm_atv") == 0) ? NTSC_MODE_FM_ATV : NTSC_MODE_AM_VSB;
            if (mode == NTSC_MODE_FM_ATV && audio_mhz == 4.5) audio_mhz = 6.0;
        } else if (strcmp(argv[i], "-f") == 0 && i + 1 < argc) {
            freq_mhz = atof(argv[++i]);
        } else if (strcmp(argv[i], "-a") == 0 && i + 1 < argc) {
            audio_mhz = atof(argv[++i]);
        } else if (strcmp(argv[i], "--atten") == 0 && i + 1 < argc) {
            atten_db = atof(argv[++i]);
            if (atten_db > 0.0) atten_db = -atten_db;
            if (atten_db < -89.0) atten_db = -89.0;
        } else if (strcmp(argv[i], "--tone") == 0 && i + 1 < argc) {
            tone_hz = atof(argv[++i]);
        } else if (strcmp(argv[i], "-d") == 0 && i + 1 < argc) {
            duration_s = atof(argv[++i]);
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--set-fs") == 0) {
            set_fs = 1;
        } else if (strcmp(argv[i], "--sim-test") == 0) {
            sim_test = 1;
        } else if (strcmp(argv[i], "--sim-jpg") == 0 && i + 1 < argc) {
            sim_jpg = argv[++i];
        }
    }

    const double fs_hz = (mode == NTSC_MODE_AM_VSB) ? (double)NTSC_AM_FS_HZ : (double)NTSC_FM_FS_HZ;
    if (sim_test) {
        int r1 = run_sim_test(NTSC_MODE_AM_VSB, (double)NTSC_AM_FS_HZ, 4.5, tone_hz, sim_jpg);
        int r2 = run_sim_test(NTSC_MODE_FM_ATV, (double)NTSC_FM_FS_HZ, 6.0, tone_hz, NULL);
        return (r1 == 0 && r2 == 0) ? 0 : 1;
    }

    if (port != 2) {
        fprintf(stderr, "[ntsc_tx] SAFETY BLOCK: only TX2 (--port 2) is permitted for bench NTSC TX.\n");
        return 1;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    if (find_ad9361_phy() != 0) {
        fprintf(stderr, "[ntsc_tx] ERROR: ad9361-phy IIO device not found\n");
        return 1;
    }

    // Immediate RF safety mute before touching anything
    tx_safety_mute_all();
    tx_fpga_set_bypass();

    fprintf(stderr, "[ntsc_tx] Precomputing %s SMPTE color-bar + %.1f MHz FM audio (%.0f Hz tone) @ %.1f MSPS...\n",
            mode == NTSC_MODE_AM_VSB ? "AM-VSB" : "FM-ATV", audio_mhz, tone_hz, fs_hz / 1e6);
    size_t n_iq = 0;
    int16_t* iq_buf = ntsc_build_iq_buffer(mode, fs_hz, audio_mhz, tone_hz, &n_iq);
    if (!iq_buf) {
        fprintf(stderr, "[ntsc_tx] ERROR: OOM allocating IQ buffer\n");
        return 1;
    }

    // Configure AD9363A TX LO + RF BW (keep TX1 strictly -89.0 dB!)
    long long lo_hz = (mode == NTSC_MODE_AM_VSB)
                    ? (long long)llround(freq_mhz * 1e6 + NTSC_AM_CARRIER_OFF_HZ)
                    : (long long)llround(freq_mhz * 1e6);
    long bw_hz = (mode == NTSC_MODE_AM_VSB) ? 7000000L : 14000000L;
    char tmp[64];
    if (set_fs) {
        snprintf(tmp, sizeof(tmp), "%ld", (long)fs_hz);
        (void)phy_write("out_voltage_sampling_frequency", tmp);
    }
    snprintf(tmp, sizeof(tmp), "%ld", bw_hz);
    (void)phy_write("out_voltage_rf_bandwidth", tmp);
    snprintf(tmp, sizeof(tmp), "%lld", lo_hz);
    (void)phy_write("out_altvoltage1_TX_LO_frequency", tmp);

    // Open TX2 DMA (chan_base = 2 -> out_voltage2 & out_voltage3 ONLY!)
    const uint32_t blk_iq = 32768; // 128 KB per block (~3.4 ms @ 9.6 MSPS)
    const uint32_t blk_bytes = blk_iq * 4U;
    IioDma dma;
    if (iio_dma_open_ch(&dma, "cf-ad9361-dds-core-lpc", 1, blk_bytes, 4, 2) != 0) {
        fprintf(stderr, "[ntsc_tx] ERROR: failed to open TX2 DMA (errno=%d)\n", errno);
        free(iq_buf);
        tx_safety_mute_all();
        return 1;
    }

    // Unmute TX2 ONLY (TX1 explicitly re-verified -89.0 dB!)
    (void)phy_write("out_voltage0_hardwaregain", "-89.0");
    snprintf(tmp, sizeof(tmp), "%.2f", atten_db);
    (void)phy_write("out_voltage1_hardwaregain", tmp);
    (void)phy_write("out_altvoltage1_TX_LO_powerdown", "0");

    fprintf(stderr, "[ntsc_tx] ON AIR %s on TX2: visual=%.3f MHz (LO=%.3f MHz), audio=%.1f MHz, TX2=%.1f dB, TX1=-89.0 dB, dur=%.1fs\n",
            mode == NTSC_MODE_AM_VSB ? "NTSC AM-VSB" : "NTSC FM-ATV",
            freq_mhz, (double)lo_hz / 1e6, audio_mhz, atten_db, duration_s);

    iio_dma_set_realtime(45);
    const double t_start = now_sec();
    size_t pos = 0;
    uint64_t blks = 0;

    int16_t* chunk_buf = (int16_t*)malloc(dma.block_size);
    if (!chunk_buf) {
        tx_safety_mute_all();
        iio_dma_close(&dma);
        free(iq_buf);
        return 1;
    }
    const size_t need_iq = dma.block_size / 4U;

    while (!g_stop) {
        if (duration_s > 0.0 && (now_sec() - t_start) >= duration_s) break;
        size_t done = 0;
        while (done < need_iq) {
            size_t avail = n_iq - pos;
            size_t take = (need_iq - done < avail) ? (need_iq - done) : avail;
            memcpy(chunk_buf + 2 * done, iq_buf + 2 * pos, take * 4U);
            done += take;
            pos += take;
            if (pos >= n_iq) pos = 0;
        }
        if (iio_dma_tx_push(&dma, chunk_buf, dma.block_size, 1000) != 0) {
            if (!g_stop) fprintf(stderr, "[ntsc_tx] DMA push error (%d)\n", errno);
            break;
        }
        blks++;
    }

    tx_safety_mute_all();
    iio_dma_close(&dma);
    free(chunk_buf);
    free(iq_buf);
    fprintf(stderr, "[ntsc_tx] Stopped cleanly after %.2f s (%llu DMA blocks); TX1 & TX2 muted (-89.0 dB)\n",
            now_sec() - t_start, (unsigned long long)blks);
    return 0;
}
