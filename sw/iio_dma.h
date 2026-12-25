#ifndef DVBT_IIO_DMA_H
#define DVBT_IIO_DMA_H

// ============================================================================
// Direct In-Process Zero-Copy Linux IIO High-Speed DMA Helper (ADI axi_dmac)
// ============================================================================
// Talks directly to /dev/iio:deviceX via ADI's kernel IIO_BUFFER_BLOCK_*
// MMAP ioctls — eliminating the iio_writedev / iio_readdev subprocesses,
// 128 KB..1 MB Linux pipes, and oversized default kernel DMA rings.
//
// Pure Linux syscalls + sysfs (zero libiio link dependency; stays 100% static).
// ============================================================================

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

struct iio_block_alloc_req {
    uint32_t type;
    uint32_t size;
    uint32_t count;
    uint32_t id;
};

struct iio_block {
    uint32_t id;
    uint32_t size;
    uint32_t bytes_used;
    uint32_t type;
    uint32_t flags;
    union {
        uint32_t offset;
    } data;
    uint64_t timestamp;
};

#define IIO_BLOCK_ALLOC_IOCTL    _IOWR('i', 0xa0, struct iio_block_alloc_req)
#define IIO_BLOCK_FREE_IOCTL     _IO('i', 0xa1)
#define IIO_BLOCK_QUERY_IOCTL    _IOWR('i', 0xa2, struct iio_block)
#define IIO_BLOCK_ENQUEUE_IOCTL  _IOWR('i', 0xa3, struct iio_block)
#define IIO_BLOCK_DEQUEUE_IOCTL  _IOWR('i', 0xa4, struct iio_block)

#define IIO_DMA_MAX_BLOCKS 8

typedef struct {
    int      fd;
    int      dev_idx;
    int      is_tx;
    uint32_t block_size;
    uint32_t num_blocks;
    uint32_t tx_queued;
    uint32_t tx_next_id;
    int chan_base;      // first enabled scan element: 0 = voltage0/1, 2 = voltage2/3
    void*    addrs[IIO_DMA_MAX_BLOCKS];
    struct iio_block blocks[IIO_DMA_MAX_BLOCKS];
    char     sys_dir[96];
} IioDma;

static inline int iio_dma_write_sysfs(const char* path, const char* val) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = write(fd, val, strlen(val));
    close(fd);
    return (n > 0) ? 0 : -1;
}

static inline int iio_dma_read_sysfs(const char* path, char* buf, size_t sz) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, buf, sz - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || buf[n - 1] == ' ')) {
        buf[--n] = '\0';
    }
    return 0;
}

static inline void iio_dma_set_realtime(int prio) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    (void)sched_setscheduler(0, SCHED_FIFO, &sp);
}

static inline void iio_dma_set_normal(void) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    (void)sched_setscheduler(0, SCHED_OTHER, &sp);
}

// Pin calling thread to a specific CPU core on multi-core Linux (e.g. Zynq-7020 CPU 0 vs CPU 1).
// Pass cpu < 0 to unpin across all online CPUs. No-ops safely on 1-core hosts.
static inline int iio_dma_pin_cpu(int cpu) {
#if defined(__linux__) && defined(CPU_ZERO)
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    if (ncpu < 2) return 0;
    cpu_set_t set;
    CPU_ZERO(&set);
    if (cpu < 0) {
        for (long i = 0; i < ncpu && i < CPU_SETSIZE; ++i) CPU_SET((int)i, &set);
    } else if (cpu < (int)ncpu && cpu < CPU_SETSIZE) {
        CPU_SET(cpu, &set);
    } else {
        return -1;
    }
    return sched_setaffinity(0, sizeof(set), &set);
#else
    (void)cpu;
    return 0;
#endif
}

static inline int iio_dma_find_device(const char* target_name) {
    char path[128], name[96];
    for (int i = 0; i < 16; ++i) {
        snprintf(path, sizeof(path), "/sys/bus/iio/devices/iio:device%d/name", i);
        if (iio_dma_read_sysfs(path, name, sizeof(name)) == 0 && strcmp(name, target_name) == 0) {
            return i;
        }
    }
    return -1;
}

static inline void iio_dma_close(IioDma* d) {
    if (!d) return;
    char p[160];
    if (d->sys_dir[0]) {
        snprintf(p, sizeof(p), "%s/buffer/enable", d->sys_dir);
        (void)iio_dma_write_sysfs(p, "0");
    }
    for (uint32_t i = 0; i < d->num_blocks && i < IIO_DMA_MAX_BLOCKS; ++i) {
        if (d->addrs[i] && d->addrs[i] != MAP_FAILED) {
            munmap(d->addrs[i], d->blocks[i].size);
            d->addrs[i] = NULL;
        }
    }
    if (d->fd >= 0) {
        (void)ioctl(d->fd, IIO_BLOCK_FREE_IOCTL);
        close(d->fd);
        d->fd = -1;
    }
    if (d->is_tx && d->sys_dir[0]) {
        snprintf(p, sizeof(p), "%s/scan_elements/out_voltage%d_en", d->sys_dir, d->chan_base);
        (void)iio_dma_write_sysfs(p, "0");
        snprintf(p, sizeof(p), "%s/scan_elements/out_voltage%d_en", d->sys_dir, d->chan_base + 1);
        (void)iio_dma_write_sysfs(p, "0");
    }
    d->num_blocks = 0;
    d->tx_queued = 0;
    d->tx_next_id = 0;
}

// chan_base selects the I/Q scan-element pair: 0 = voltage0/1 (TX1/RX1),
// 2 = voltage2/3 (TX2/RX2 on a 2R2T AD9363). Only that pair is enabled.
static inline int iio_dma_open_ch(IioDma* d, const char* dev_name, int is_tx,
                                  uint32_t block_bytes, uint32_t num_blocks, int chan_base) {
    memset(d, 0, sizeof(*d));
    d->fd = -1;
    d->chan_base = (chan_base == 2) ? 2 : 0;
    d->dev_idx = -1;
    d->is_tx = is_tx ? 1 : 0;
    if (num_blocks < 2) num_blocks = 2;
    if (num_blocks > IIO_DMA_MAX_BLOCKS) num_blocks = IIO_DMA_MAX_BLOCKS;

    int idx = iio_dma_find_device(dev_name);
    if (idx < 0) return -1;
    d->dev_idx = idx;
    snprintf(d->sys_dir, sizeof(d->sys_dir), "/sys/bus/iio/devices/iio:device%d", idx);

    char p[160], v[32];
    // 1. Ensure buffer is disabled while configuring scan elements & length
    snprintf(p, sizeof(p), "%s/buffer/enable", d->sys_dir);
    (void)iio_dma_write_sysfs(p, "0");

    // 2. Align block size up to kernel's length_align_bytes (typically 8 bytes)
    uint32_t align = 8;
    snprintf(p, sizeof(p), "%s/buffer/length_align_bytes", d->sys_dir);
    if (iio_dma_read_sysfs(p, v, sizeof(v)) == 0) {
        long a = strtol(v, NULL, 10);
        if (a > 0 && a <= 4096) align = (uint32_t)a;
    }
    block_bytes = ((block_bytes + align - 1U) / align) * align;

    // 3. Enable exactly one I/Q pair (4 bytes/sample): voltage<base> (I) + voltage<base+1> (Q)
    // Disable the other pair on both RX and TX so a prior 2R2T SDR app never leaves 4 channels active
    const char* dir_pfx = is_tx ? "out" : "in";
    for (int ch = 0; ch < 4; ++ch) {
        if (ch == d->chan_base || ch == d->chan_base + 1) continue;
        snprintf(p, sizeof(p), "%s/scan_elements/%s_voltage%d_en", d->sys_dir, dir_pfx, ch);
        (void)iio_dma_write_sysfs(p, "0");
    }
    snprintf(p, sizeof(p), "%s/scan_elements/%s_voltage%d_en", d->sys_dir, dir_pfx, d->chan_base);
    if (iio_dma_write_sysfs(p, "1") != 0) return -1;
    snprintf(p, sizeof(p), "%s/scan_elements/%s_voltage%d_en", d->sys_dir, dir_pfx, d->chan_base + 1);
    if (iio_dma_write_sysfs(p, "1") != 0) return -1;

    snprintf(p, sizeof(p), "%s/buffer/length", d->sys_dir);
    snprintf(v, sizeof(v), "%u", block_bytes / 4U);
    (void)iio_dma_write_sysfs(p, v);

    // 4. Open /dev/iio:deviceX directly
    char dev_path[64];
    snprintf(dev_path, sizeof(dev_path), "/dev/iio:device%d", idx);
    d->fd = open(dev_path, O_RDWR | O_CLOEXEC);
    if (d->fd < 0) return -1;

    // 5. Allocate kernel DMA blocks (high-speed zero-copy MMAP)
    struct iio_block_alloc_req req;
    memset(&req, 0, sizeof(req));
    req.type  = 0;
    req.size  = block_bytes;
    req.count = num_blocks;
    if (ioctl(d->fd, IIO_BLOCK_ALLOC_IOCTL, &req) < 0 || req.count < 2) {
        iio_dma_close(d);
        return -1;
    }
    d->num_blocks = (req.count > IIO_DMA_MAX_BLOCKS) ? IIO_DMA_MAX_BLOCKS : req.count;
    d->block_size = req.size;

    for (uint32_t i = 0; i < d->num_blocks; ++i) {
        memset(&d->blocks[i], 0, sizeof(d->blocks[i]));
        d->blocks[i].id = i;
        if (ioctl(d->fd, IIO_BLOCK_QUERY_IOCTL, &d->blocks[i]) < 0) {
            iio_dma_close(d);
            return -1;
        }
        d->addrs[i] = mmap(NULL, d->blocks[i].size,
                           is_tx ? (PROT_READ | PROT_WRITE) : PROT_READ,
                           MAP_SHARED, d->fd, (off_t)d->blocks[i].data.offset);
        if (d->addrs[i] == MAP_FAILED) {
            d->addrs[i] = NULL;
            iio_dma_close(d);
            return -1;
        }
    }

    // 6. For RX, enqueue all DMA blocks before enabling the buffer
    if (!is_tx) {
        for (uint32_t i = 0; i < d->num_blocks; ++i) {
            d->blocks[i].bytes_used = d->blocks[i].size;
            d->blocks[i].flags = 0;
            if (ioctl(d->fd, IIO_BLOCK_ENQUEUE_IOCTL, &d->blocks[i]) < 0) {
                iio_dma_close(d);
                return -1;
            }
        }
    }

    // 7. Enable DMA buffer
    snprintf(p, sizeof(p), "%s/buffer/enable", d->sys_dir);
    if (iio_dma_write_sysfs(p, "1") != 0) {
        iio_dma_close(d);
        return -1;
    }

    return 0;
}

// TX: Push one block (len <= d->block_size) directly into FPGA TX DMA.
// First `num_blocks` pushes fill the DMA ring immediately; subsequent pushes
// dequeue the next completed block (blocking up to timeout_ms) and re-enqueue.
// Returns: 0 = pushed, 1 = timed out waiting for free block, -1 = fatal error.
static inline int iio_dma_tx_push(IioDma* d, const void* data, uint32_t len, int timeout_ms) {
    if (!d || d->fd < 0 || !d->is_tx || len == 0 || len > d->block_size) return -1;
    uint32_t id = 0;
    if (d->tx_queued < d->num_blocks) {
        id = d->tx_next_id++;
        d->tx_queued++;
    } else {
        struct pollfd pfd = {.fd = d->fd, .events = POLLOUT, .revents = 0};
        int pr;
        do {
            pr = poll(&pfd, 1, timeout_ms);
        } while (pr < 0 && errno == EINTR);
        if (pr == 0) return 1;
        if (pr < 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) return -1;
        struct iio_block blk;
        memset(&blk, 0, sizeof(blk));
        while (ioctl(d->fd, IIO_BLOCK_DEQUEUE_IOCTL, &blk) < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        id = blk.id;
        if (id >= d->num_blocks) return -1;
    }
    memcpy(d->addrs[id], data, len);
    d->blocks[id].bytes_used = len;
    d->blocks[id].flags = 0;
    while (ioctl(d->fd, IIO_BLOCK_ENQUEUE_IOCTL, &d->blocks[id]) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

// RX: Dequeue one completed FPGA RX DMA block (returns pointer & byte count).
// Caller MUST call iio_dma_rx_release(d, block_id) after consuming the data!
// Returns: 0 = block acquired, 1 = timed out (no data yet), -1 = fatal error.
static inline int iio_dma_rx_acquire(IioDma* d, uint32_t* out_id, const void** out_ptr,
                                     uint32_t* out_len, int timeout_ms) {
    if (!d || d->fd < 0 || d->is_tx) return -1;
    struct pollfd pfd = {.fd = d->fd, .events = POLLIN, .revents = 0};
    int pr;
    do {
        pr = poll(&pfd, 1, timeout_ms);
    } while (pr < 0 && errno == EINTR);
    if (pr == 0) return 1;
    if (pr < 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) return -1;
    struct iio_block blk;
    memset(&blk, 0, sizeof(blk));
    while (ioctl(d->fd, IIO_BLOCK_DEQUEUE_IOCTL, &blk) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    if (blk.id >= d->num_blocks) return -1;
    *out_id  = blk.id;
    *out_ptr = d->addrs[blk.id];
    *out_len = blk.bytes_used ? blk.bytes_used : d->blocks[blk.id].size;
    return 0;
}

static inline int iio_dma_rx_release(IioDma* d, uint32_t id) {
    if (!d || d->fd < 0 || d->is_tx || id >= d->num_blocks) return -1;
    d->blocks[id].bytes_used = d->blocks[id].size;
    d->blocks[id].flags = 0;
    while (ioctl(d->fd, IIO_BLOCK_ENQUEUE_IOCTL, &d->blocks[id]) < 0) {
        if (errno == EINTR) continue;
        return -1;
    }
    return 0;
}

static inline int iio_dma_open(IioDma* d, const char* dev_name, int is_tx,
                               uint32_t block_bytes, uint32_t num_blocks) {
    return iio_dma_open_ch(d, dev_name, is_tx, block_bytes, num_blocks, 0);
}

#endif // DVBT_IIO_DMA_H
