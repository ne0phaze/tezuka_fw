// ============================================================================
// MiSTer-Style Plugin FPGA Core Registry & Zero-Reboot Zynq Hot-Swap Engine
// ============================================================================
// Discovers drop-in radio core manifests (/boot/dvbt/cores/<id>.json + .bin)
// and hot-swaps the Zynq-7020 PL fabric in ~2s via Linux fpga_manager
// (/sys/class/fpga_manager/fpga0/firmware) with clean ADI AD9361 / AXI-DMAC
// driver unbind/rebind, RF safety mute, and daemon handoff — ZERO reboot!
// ============================================================================
#ifndef DVBT_FPGA_CORES_H
#define DVBT_FPGA_CORES_H

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#define FPGA_CORES_DIR      "/boot/dvbt/cores"
#define FPGA_ACTIVE_FILE    "/boot/dvbt/active_core.txt"
#define FPGA_MGR_DIR        "/sys/class/fpga_manager/fpga0"
#define FPGA_CORES_MAX      16

typedef struct {
    char     id[48];
    char     name[96];
    char     version[16];
    char     description[192];
    char     bin_path[256];
    char     util_path[256];
    char     rx_modes[96];     // JSON array string, e.g. "[\"dvbt\",\"ntsc_am\",\"ntsc_fm\"]"
    char     tx_modes[96];     // JSON array string, e.g. "[\"dvbt\"]"
    int      hybrid;           // 1 = Hybrid Combined DVB-T / DVB-T2 core
    int      maia;             // 1 = core contains maia_sdr waterfall (bind uio & run maia-httpd)
    int      dvbt_rx_axi;      // 1 = core contains 0x43C30000 DVBT RX AXI
    int      dvbt_tx_axi;      // 1 = core contains 0x43C40000 DVTX TX AXI
    uint64_t size_bytes;
    int      valid;
} FpgaCoreInfo;

static int fpga_core_id_safe(const char* id) {
    if (!id || !id[0] || strlen(id) > 40) return 0;
    for (const char* p = id; *p; ++p) {
        if (!(isalnum((unsigned char)*p) || *p == '_' || *p == '-')) return 0;
    }
    return 1;
}

static void fpga_spawn_daemon(const char* cmd, const char* log_path) {
    pid_t p1 = fork();
    if (p1 < 0) return;
    if (p1 == 0) {
        (void)setsid();
        pid_t p2 = fork();
        if (p2 == 0) {
            int dn = open("/dev/null", O_RDWR);
            if (dn >= 0) {
                dup2(dn, STDIN_FILENO);
                if (!log_path) {
                    dup2(dn, STDOUT_FILENO);
                    dup2(dn, STDERR_FILENO);
                }
                if (dn > 2) close(dn);
            }
            if (log_path) {
                int lf = open(log_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
                if (lf >= 0) {
                    dup2(lf, STDOUT_FILENO);
                    dup2(lf, STDERR_FILENO);
                    if (lf > 2) close(lf);
                }
            }
            long maxfd = sysconf(_SC_OPEN_MAX);
            if (maxfd < 64 || maxfd > 4096) maxfd = 1024;
            for (int fd = 3; fd < (int)maxfd; ++fd) close(fd);
            execl("/bin/sh", "sh", "-c", cmd, (char*)NULL);
            _exit(127);
        }
        _exit(0);
    }
    int st = 0;
    (void)waitpid(p1, &st, 0);
}

static int fpga_core_write_text(const char* path, const char* txt) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = write(fd, txt, strlen(txt));
    close(fd);
    return (n >= 0) ? 0 : -1;
}

static int fpga_core_read_text(const char* path, char* out, size_t sz) {
    if (!out || sz == 0) return -1;
    out[0] = '\0';
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, out, sz - 1);
    close(fd);
    if (n <= 0) return -1;
    out[n] = '\0';
    while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r' || out[n - 1] == ' ')) {
        out[--n] = '\0';
    }
    return 0;
}

// Verify file is a genuine Zynq-7000 raw bitstream (.bin) containing sync word 0xAA995566 (either endianness)
static int fpga_core_verify_bin(const char* bin_path, uint64_t* out_size) {
    struct stat st;
    if (!bin_path || stat(bin_path, &st) != 0 || !S_ISREG(st.st_mode)) return 0;
    if (st.st_size < 131072 || st.st_size > 8 * 1024 * 1024) return 0;
    int fd = open(bin_path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    uint8_t hdr[256];
    ssize_t n = read(fd, hdr, sizeof(hdr));
    close(fd);
    if (n < 64) return 0;
    int found = 0;
    for (ssize_t i = 0; i + 4 <= n; ++i) {
        if ((hdr[i] == 0x66 && hdr[i+1] == 0x55 && hdr[i+2] == 0x99 && hdr[i+3] == 0xAA) ||
            (hdr[i] == 0xAA && hdr[i+1] == 0x99 && hdr[i+2] == 0x55 && hdr[i+3] == 0x66)) {
            found = 1;
            break;
        }
    }
    if (found && out_size) *out_size = (uint64_t)st.st_size;
    return found;
}

static int fpga_core_json_str(const char* src, const char* key, char* out, size_t sz) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) return -1;
    p = strchr(p + strlen(pat), ':');
    if (!p) return -1;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (*p != '"') return -1;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < sz) {
        if (*p == '\\' && p[1]) p++;
        out[i++] = *p++;
    }
    out[i] = '\0';
    return 0;
}

static int fpga_core_json_bool(const char* src, const char* key, int def_val) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) return def_val;
    p = strchr(p + strlen(pat), ':');
    if (!p) return def_val;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (strncmp(p, "true", 4) == 0 || *p == '1') return 1;
    if (strncmp(p, "false", 5) == 0 || *p == '0') return 0;
    return def_val;
}

static int fpga_core_json_arr(const char* src, const char* key, char* out, size_t sz, const char* def_arr) {
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(src, pat);
    if (!p) { snprintf(out, sz, "%s", def_arr); return -1; }
    p = strchr(p + strlen(pat), ':');
    if (!p) { snprintf(out, sz, "%s", def_arr); return -1; }
    p = strchr(p, '[');
    if (!p) { snprintf(out, sz, "%s", def_arr); return -1; }
    const char* e = strchr(p, ']');
    if (!e) { snprintf(out, sz, "%s", def_arr); return -1; }
    size_t len = (size_t)(e - p + 1);
    if (len >= sz) { snprintf(out, sz, "%s", def_arr); return -1; }
    memcpy(out, p, len);
    out[len] = '\0';
    return 0;
}

static int fpga_core_copy_file(const char* src, const char* dst) {
    int in_fd = open(src, O_RDONLY | O_CLOEXEC);
    if (in_fd < 0) return -1;
    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%s.tmp", dst);
    int out_fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (out_fd < 0) { close(in_fd); return -1; }
    uint8_t buf[32768];
    ssize_t n;
    int ok = 1;
    while ((n = read(in_fd, buf, sizeof(buf))) > 0) {
        ssize_t woff = 0;
        while (woff < n) {
            ssize_t w = write(out_fd, buf + woff, (size_t)(n - woff));
            if (w <= 0) { ok = 0; break; }
            woff += w;
        }
        if (!ok) break;
    }
    if (n < 0) ok = 0;
    if (ok) (void)fsync(out_fd);
    close(out_fd);
    close(in_fd);
    if (!ok) { unlink(tmp); return -1; }
    return rename(tmp, dst);
}

// Auto-seed default core manifests in /boot/dvbt/cores/ on first run (non-destructive)
static void fpga_cores_seed_defaults(void) {
    if (access("/boot/dvbt", W_OK) != 0) return;
    (void)mkdir(FPGA_CORES_DIR, 0755);

    // 1. Seed current Tezuka DVB-T core from /boot/system_top.bin if not yet registered
    const char* m_dvbt = FPGA_CORES_DIR "/tezuka_dvbt.json";
    const char* b_dvbt = FPGA_CORES_DIR "/tezuka_dvbt.bin";
    uint64_t bsz = 0;
    if (access(m_dvbt, F_OK) != 0 && fpga_core_verify_bin("/boot/system_top.bin", &bsz)) {
        if (access(b_dvbt, F_OK) != 0) {
            (void)fpga_core_copy_file("/boot/system_top.bin", b_dvbt);
        }
        if (access("/boot/dvbt/fpga_util.json", F_OK) == 0 &&
            access(FPGA_CORES_DIR "/tezuka_dvbt_util.json", F_OK) != 0) {
            (void)fpga_core_copy_file("/boot/dvbt/fpga_util.json", FPGA_CORES_DIR "/tezuka_dvbt_util.json");
        }
        FILE* f = fopen(m_dvbt, "w");
        if (f) {
            fprintf(f,
                "{\n"
                "  \"id\": \"tezuka_dvbt\",\n"
                "  \"name\": \"Tezuka DVB-T Full-Duplex (v9 + Maia)\",\n"
                "  \"description\": \"Hardware RX/TX DVB-T (QPSK/16/64-QAM, MER/TPS) + Analog NTSC + Maia Waterfall\",\n"
                "  \"bin\": \"%s\",\n"
                "  \"util\": \"%s/tezuka_dvbt_util.json\",\n"
                "  \"rx_modes\": [\"dvbt\", \"ntsc_am\", \"ntsc_fm\"],\n"
                "  \"tx_modes\": [\"dvbt\"],\n"
                "  \"maia\": true,\n"
                "  \"dvbt_rx_axi\": true,\n"
                "  \"dvbt_tx_axi\": true\n"
                "}\n", b_dvbt, FPGA_CORES_DIR);
            fclose(f);
        }
    }

    // 2. Seed Stock Tezuka (DVB-S/S2 + Maia) from /boot/system_top.bin.orig if present!
    const char* m_stock = FPGA_CORES_DIR "/tezuka_stock.json";
    const char* b_stock = FPGA_CORES_DIR "/tezuka_stock.bin";
    if (access(m_stock, F_OK) != 0 && fpga_core_verify_bin("/boot/system_top.bin.orig", &bsz)) {
        if (access(b_stock, F_OK) != 0) {
            (void)fpga_core_copy_file("/boot/system_top.bin.orig", b_stock);
        }
        FILE* f = fopen(m_stock, "w");
        if (f) {
            fprintf(f,
                "{\n"
                "  \"id\": \"tezuka_stock\",\n"
                "  \"name\": \"Stock Tezuka (DVB-S/S2 + Maia Waterfall)\",\n"
                "  \"description\": \"Upstream F5OEO Tezuka core with native DVB-S/S2 modulator & Maia SDR waterfall\",\n"
                "  \"bin\": \"%s\",\n"
                "  \"util\": \"\",\n"
                "  \"rx_modes\": [\"dvbs\", \"dvbs2\", \"raw_iq\"],\n"
                "  \"tx_modes\": [\"dvbs\", \"dvbs2\"],\n"
                "  \"maia\": true,\n"
                "  \"dvbt_rx_axi\": false,\n"
                "  \"dvbt_tx_axi\": false\n"
                "}\n", b_stock);
            fclose(f);
        }
    }
}

static int fpga_cores_scan(FpgaCoreInfo* list, int max_n) {
    fpga_cores_seed_defaults();
    DIR* dir = opendir(FPGA_CORES_DIR);
    if (!dir) return 0;
    int count = 0;
    struct dirent* de;
    while ((de = readdir(dir)) != NULL && count < max_n) {
        size_t nl = strlen(de->d_name);
        if (nl < 6 || strcmp(de->d_name + nl - 5, ".json") != 0) continue;
        if (strcmp(de->d_name, "config.json") == 0) continue;
        if (nl > 10 && strcmp(de->d_name + nl - 10, "_util.json") == 0) continue;

        char jpath[320];
        snprintf(jpath, sizeof(jpath), "%s/%s", FPGA_CORES_DIR, de->d_name);
        char jbuf[4096];
        if (fpga_core_read_text(jpath, jbuf, sizeof(jbuf)) != 0) continue;

        FpgaCoreInfo c;
        memset(&c, 0, sizeof(c));
        if (fpga_core_json_str(jbuf, "id", c.id, sizeof(c.id)) != 0 || !fpga_core_id_safe(c.id)) {
            size_t stem = nl - 5;
            if (stem >= sizeof(c.id)) stem = sizeof(c.id) - 1;
            memcpy(c.id, de->d_name, stem);
            c.id[stem] = '\0';
            if (!fpga_core_id_safe(c.id)) continue;
        }
        if (fpga_core_json_str(jbuf, "name", c.name, sizeof(c.name)) != 0) {
            snprintf(c.name, sizeof(c.name), "%s", c.id);
        }
        (void)fpga_core_json_str(jbuf, "version", c.version, sizeof(c.version));
        (void)fpga_core_json_str(jbuf, "description", c.description, sizeof(c.description));
        if (fpga_core_json_str(jbuf, "bin", c.bin_path, sizeof(c.bin_path)) != 0 || !c.bin_path[0]) {
            snprintf(c.bin_path, sizeof(c.bin_path), "%s/%s.bin", FPGA_CORES_DIR, c.id);
        }
        (void)fpga_core_json_str(jbuf, "util", c.util_path, sizeof(c.util_path));
        fpga_core_json_arr(jbuf, "rx_modes", c.rx_modes, sizeof(c.rx_modes), "[]");
        fpga_core_json_arr(jbuf, "tx_modes", c.tx_modes, sizeof(c.tx_modes), "[]");
        int is_hyb_def = (strstr(c.rx_modes, "dvbt2") != NULL || strstr(c.tx_modes, "dvbt2") != NULL) ? 1 : 0;
        c.hybrid      = fpga_core_json_bool(jbuf, "hybrid", is_hyb_def);
        c.maia        = fpga_core_json_bool(jbuf, "maia", 0);
        c.dvbt_rx_axi = fpga_core_json_bool(jbuf, "dvbt_rx_axi", 0);
        c.dvbt_tx_axi = fpga_core_json_bool(jbuf, "dvbt_tx_axi", 0);
        if (!c.version[0]) snprintf(c.version, sizeof(c.version), "%s", c.hybrid ? "1.0" : (c.dvbt_rx_axi ? "9.0" : "stock"));
        c.valid       = fpga_core_verify_bin(c.bin_path, &c.size_bytes);
        if (!c.valid) continue;

        list[count++] = c;
    }
    closedir(dir);

    // Deterministic alphabetical sort with tezuka_* first
    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            int wi = (strncmp(list[i].id, "tezuka", 6) == 0) ? 0 : 1;
            int wj = (strncmp(list[j].id, "tezuka", 6) == 0) ? 0 : 1;
            if (wi > wj || (wi == wj && strcmp(list[i].id, list[j].id) > 0)) {
                FpgaCoreInfo tmp = list[i];
                list[i] = list[j];
                list[j] = tmp;
            }
        }
    }
    return count;
}

static int fpga_cores_mgr_available(void) {
    return (access(FPGA_MGR_DIR "/firmware", W_OK) == 0) ? 1 : 0;
}

// Optional in-process hook so dvbt_tx_daemon binds/releases :80/:443 directly without spawning socat
static void (*g_fpga_web_proxy_hook)(int start) = NULL;

static void fpga_stop_web_proxies(void) {
    if (g_fpga_web_proxy_hook) g_fpga_web_proxy_hook(0);
    const char* pidfiles[2] = { "/tmp/dvbt_web80.pid", "/tmp/dvbt_web443.pid" };
    for (int i = 0; i < 2; ++i) {
        char buf[32] = {0};
        if (fpga_core_read_text(pidfiles[i], buf, sizeof(buf)) == 0) {
            int pid = atoi(buf);
            if (pid > 1) {
                (void)kill(pid, SIGTERM);
            }
        }
        (void)unlink(pidfiles[i]);
    }
}

static void fpga_start_web_proxies(void) {
    fpga_stop_web_proxies();
    if (g_fpga_web_proxy_hook) {
        g_fpga_web_proxy_hook(1);
        return;
    }
    fpga_spawn_daemon(
        "echo $$ > /tmp/dvbt_web80.pid; "
        "exec socat TCP-LISTEN:80,reuseaddr,fork,nodelay TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay",
        NULL);
    if (access("/mnt/jffs2/maia-httpd.crt", R_OK) == 0 &&
        access("/mnt/jffs2/maia-httpd.key", R_OK) == 0) {
        fpga_spawn_daemon(
            "echo $$ > /tmp/dvbt_web443.pid; "
            "[ -f /tmp/dvbt_openssl.cnf ] && export OPENSSL_CONF=/tmp/dvbt_openssl.cnf; "
            "exec socat OPENSSL-LISTEN:443,reuseaddr,fork,nodelay,"
            "cert=/mnt/jffs2/maia-httpd.crt,key=/mnt/jffs2/maia-httpd.key,verify=0 "
            "TCP:127.0.0.1:8089,bind=127.0.0.2,nodelay",
            NULL);
    }
}

// Execute live Zynq fpga_manager hot-swap (zero reboot!). Returns 0 on success, <0 with err_out on failure.
static int fpga_core_execute_hotswap(const FpgaCoreInfo* target, int set_boot_default,
                                     int rx_port, char* err_out, size_t err_sz) {
    if (!target || !target->valid) {
        snprintf(err_out, err_sz, "Target FPGA core bitstream not found or invalid");
        return -1;
    }
    if (!fpga_cores_mgr_available()) {
        snprintf(err_out, err_sz, "Linux fpga_manager (%s/firmware) is not available on this host", FPGA_MGR_DIR);
        return -2;
    }

    // Save current AD9363A RX LO & BW before unbinding spi0.0 (which resets AD9363A defaults on rebind)
    char saved_rx_lo[32] = "1255000000";
    char saved_rx_bw[32] = "6500000";
    char saved_gmode0[32] = "slow_attack";
    char saved_gmode1[32] = "slow_attack";
    (void)fpga_core_read_text("/sys/bus/iio/devices/iio:device0/out_altvoltage0_RX_LO_frequency", saved_rx_lo, sizeof(saved_rx_lo));
    (void)fpga_core_read_text("/sys/bus/iio/devices/iio:device0/in_voltage_rf_bandwidth", saved_rx_bw, sizeof(saved_rx_bw));
    (void)fpga_core_read_text("/sys/bus/iio/devices/iio:device0/in_voltage0_gain_control_mode", saved_gmode0, sizeof(saved_gmode0));
    (void)fpga_core_read_text("/sys/bus/iio/devices/iio:device0/in_voltage1_gain_control_mode", saved_gmode1, sizeof(saved_gmode1));

    // 1. Stop userspace consumers holding PL / IIO / UIO descriptors (and port 80/443 web proxies)
    fpga_stop_web_proxies();
    if (system("killall -q dvbt_rx_daemon maia-httpd iiod iio_readdev iio_writedev 2>/dev/null || true") < 0) {}
    usleep(350000);
    if (system("killall -9 -q dvbt_rx_daemon maia-httpd iiod 2>/dev/null || true") < 0) {}
    usleep(150000);

    // 2. Unbind AD9361 SPI + PL AXI cores cleanly so no AXI transactions hang during PL reload
    (void)fpga_core_write_text("/sys/bus/spi/drivers/ad9361/unbind", "spi0.0");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/cf_axi_dds/unbind", "79024000.cf-ad9361-dds-core-lpc");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/cf_axi_adc/unbind", "79020000.cf-ad9361-lpc");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/dma-axi-dmac/unbind", "7c400000.dma");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/dma-axi-dmac/unbind", "7c420000.dma");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/maia-sdr/unbind", "7c460000.maia-sdr");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/uio_pdrv_genirq/unbind", "7c460000.maia-sdr");
    usleep(50000);

    // 3. Hot-swap FPGA bitstream via Linux Zynq fpga_manager (~80 ms!)
    (void)unlink("/lib/firmware/dvbt_active_core.bin");
    if (symlink(target->bin_path, "/lib/firmware/dvbt_active_core.bin") != 0) {
        snprintf(err_out, err_sz, "Failed to link bitstream into /lib/firmware (%s)", strerror(errno));
        return -3;
    }
    (void)fpga_core_write_text(FPGA_MGR_DIR "/flags", "0");
    int fw_rc = fpga_core_write_text(FPGA_MGR_DIR "/firmware", "dvbt_active_core.bin");
    char st_buf[64] = "";
    (void)fpga_core_read_text(FPGA_MGR_DIR "/state", st_buf, sizeof(st_buf));
    if (fw_rc != 0 || strcmp(st_buf, "operating") != 0) {
        snprintf(err_out, err_sz, "fpga_manager load failed (rc=%d, state=%s)", fw_rc, st_buf[0] ? st_buf : "unknown");
        return -4;
    }

    // 4. Rebind PL AXI & AD9361 drivers (spi0.0 auto-recalibrates LVDS and binds cf_axi_adc/dds)
    if (target->maia) {
        (void)fpga_core_write_text("/sys/bus/platform/drivers/maia-sdr/bind", "7c460000.maia-sdr");
        (void)fpga_core_write_text("/sys/bus/platform/drivers/uio_pdrv_genirq/bind", "7c460000.maia-sdr");
    }
    (void)fpga_core_write_text("/sys/bus/platform/drivers/dma-axi-dmac/bind", "7c400000.dma");
    (void)fpga_core_write_text("/sys/bus/platform/drivers/dma-axi-dmac/bind", "7c420000.dma");
    (void)fpga_core_write_text("/sys/bus/spi/drivers/ad9361/bind", "spi0.0");
    if (access("/sys/bus/platform/drivers/cf_axi_adc/79020000.cf-ad9361-lpc", F_OK) != 0) {
        (void)fpga_core_write_text("/sys/bus/platform/drivers/cf_axi_adc/bind", "79020000.cf-ad9361-lpc");
    }
    if (access("/sys/bus/platform/drivers/cf_axi_dds/79024000.cf-ad9361-dds-core-lpc", F_OK) != 0) {
        (void)fpga_core_write_text("/sys/bus/platform/drivers/cf_axi_dds/bind", "79024000.cf-ad9361-dds-core-lpc");
    }
    usleep(300000);

    // 5. Immediate RF TX safety mute + restore AD9363A clocks & saved RX tuning
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/out_voltage0_hardwaregain", "-89.75");
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/out_voltage1_hardwaregain", "-89.75");
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/out_altvoltage1_TX_LO_powerdown", "1");
    if (target->dvbt_rx_axi || target->dvbt_tx_axi) {
        (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/in_voltage_sampling_frequency", "6857143");
        (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/out_voltage_sampling_frequency", "6857143");
    }
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/in_voltage_rf_bandwidth", saved_rx_bw);
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/out_altvoltage0_RX_LO_frequency", saved_rx_lo);
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/in_voltage0_gain_control_mode", saved_gmode0);
    (void)fpga_core_write_text("/sys/bus/iio/devices/iio:device0/in_voltage1_gain_control_mode", saved_gmode1);

    // 6. Persist active core metadata, utilization report, and optional boot default (/boot/system_top.bin)
    {
        FILE* af = fopen(FPGA_ACTIVE_FILE, "w");
        if (af) { fprintf(af, "%s\n", target->id); fclose(af); }
    }
    if (target->util_path[0] && access(target->util_path, F_OK) == 0) {
        (void)fpga_core_copy_file(target->util_path, "/boot/dvbt/fpga_util.json");
    }
    if (set_boot_default) {
        (void)fpga_core_copy_file(target->bin_path, "/boot/system_top.bin");
        if (system("sync") < 0) {}
    }

    // 7. Relaunch appropriate board daemons for the newly loaded radio core (zero leaked FDs!)
    if (access("/usr/sbin/iiod", X_OK) == 0) {
        fpga_spawn_daemon("exec /usr/sbin/iiod -D -n 1", NULL);
    }
    if (target->maia && access("/usr/bin/maia-httpd", X_OK) == 0) {
        if (access("/mnt/jffs2/maia-httpd.crt", R_OK) == 0 &&
            access("/mnt/jffs2/maia-httpd.key", R_OK) == 0) {
            fpga_spawn_daemon(
                "cd /root && exec /usr/bin/maia-httpd --listen 0.0.0.0:80 "
                "--ssl-cert /mnt/jffs2/maia-httpd.crt "
                "--ssl-key /mnt/jffs2/maia-httpd.key "
                "--ca-cert /mnt/jffs2/maia-sdr-ca.crt",
                NULL);
        } else {
            fpga_spawn_daemon("cd /root && exec /usr/bin/maia-httpd --listen 0.0.0.0:80", NULL);
        }
    } else {
        // Maia-free core (e.g. Hybrid DVB-T / DVB-T2 Core v1.0): serve local HTTP :80 & HTTPS :443
        // via dvbt_tx_daemon (:8089) so http://<sdr-ip>/ and https://<sdr-ip>/ stay reachable on LAN.
        fpga_start_web_proxies();
    }
    if (target->dvbt_rx_axi) {
        const char* rx_bin = (access("/usr/bin/dvbt_rx_daemon", X_OK) == 0)
            ? "/usr/bin/dvbt_rx_daemon"
            : ((access("/boot/dvbt/dvbt_rx_daemon", X_OK) == 0) ? "/boot/dvbt/dvbt_rx_daemon" : NULL);
        if (rx_bin) {
            char cmd[384];
            snprintf(cmd, sizeof(cmd),
                     "exec nice -n -10 %s -D -f 0x43C30000 -g 0 -r 1/2 -w %d -s 8488 -W /root/dvbt-web",
                     rx_bin, rx_port > 0 ? rx_port : 8088);
            fpga_spawn_daemon(cmd, "/tmp/dvbt_rx.log");
        }
    }
    usleep(300000);
    return 0;
}

#endif // DVBT_FPGA_CORES_H
