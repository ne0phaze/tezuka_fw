// Native macOS Vision.framework Person Segmentation for Tezuka DVB-T Webcam
// Uses Apple's VNGeneratePersonSegmentationRequest (macOS 12.0+) at Balanced quality
// with automatic CPU-only fallback if legacy/OCLP Metal GPU shaders return a blank matte.

#import <Foundation/Foundation.h>
#import <Vision/Vision.h>
#import <CoreGraphics/CoreGraphics.h>
#import <CoreVideo/CoreVideo.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static pthread_mutex_t g_vision_mu = PTHREAD_MUTEX_INITIALIZER;
static VNGeneratePersonSegmentationRequest *g_seg_req = nil;
static BOOL g_force_cpu = NO;
// Use Balanced quality on both Apple Silicon and Intel: Fast drops dark shirts ("floating head").
static BOOL g_use_fast = NO;
static int g_slow_streak = 0;
static char g_vision_diag[256] = "";
static int g_vision_diag_ver = 0;
static uint64_t g_frame_idx = 0;

static VNGeneratePersonSegmentationRequest *vision_make_req(BOOL cpu_only, BOOL fast_q) {
    VNGeneratePersonSegmentationRequest *seg = [[VNGeneratePersonSegmentationRequest alloc] init];
    seg.qualityLevel = fast_q
        ? VNGeneratePersonSegmentationRequestQualityLevelFast
        : VNGeneratePersonSegmentationRequestQualityLevelBalanced;
    seg.outputPixelFormat = kCVPixelFormatType_OneComponent8;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    seg.usesCPUOnly = cpu_only;
#pragma clang diagnostic pop
    return seg;
}

static bool vision_extract_mask(
    CVPixelBufferRef pb,
    int dst_w,
    int dst_h,
    uint8_t *mask_out,
    uint8_t *out_max_val,
    int *out_fg_cnt,
    OSType *out_pb_fmt
) {
    if (!pb || !mask_out || dst_w <= 0 || dst_h <= 0) return false;
    if (CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess) return false;

    OSType fmt = CVPixelBufferGetPixelFormatType(pb);
    size_t mw = CVPixelBufferGetWidth(pb);
    size_t mh = CVPixelBufferGetHeight(pb);
    size_t bpr = CVPixelBufferGetBytesPerRow(pb);
    const uint8_t *base = (const uint8_t *)CVPixelBufferGetBaseAddress(pb);
    if (out_pb_fmt) *out_pb_fmt = fmt;

    bool ok = false;
    uint8_t maxv = 0;
    int fg = 0;

    if (base && mw > 0 && mh > 0) {
        if (fmt == kCVPixelFormatType_OneComponent8 && bpr >= mw) {
            if ((int)mw == dst_w && (int)mh == dst_h) {
                for (int y = 0; y < dst_h; y++) {
                    const uint8_t *srow = base + (size_t)y * bpr;
                    uint8_t *drow = mask_out + (size_t)y * (size_t)dst_w;
                    for (int x = 0; x < dst_w; x++) {
                        uint8_t v = srow[x];
                        drow[x] = v;
                        if (v > maxv) maxv = v;
                        if (v >= 128) fg++;
                    }
                }
            } else {
                // Direct CPU bilinear resample (zero CoreGraphics gamma distortion)
                for (int y = 0; y < dst_h; y++) {
                    float fy = ((float)y + 0.5f) * ((float)mh / (float)dst_h) - 0.5f;
                    if (fy < 0.0f) fy = 0.0f;
                    int y0 = (int)fy;
                    int y1 = y0 + 1;
                    if (y0 >= (int)mh) y0 = (int)mh - 1;
                    if (y1 >= (int)mh) y1 = (int)mh - 1;
                    float wy = fy - (float)y0;
                    const uint8_t *r0 = base + (size_t)y0 * bpr;
                    const uint8_t *r1 = base + (size_t)y1 * bpr;
                    uint8_t *drow = mask_out + (size_t)y * (size_t)dst_w;
                    for (int x = 0; x < dst_w; x++) {
                        float fx = ((float)x + 0.5f) * ((float)mw / (float)dst_w) - 0.5f;
                        if (fx < 0.0f) fx = 0.0f;
                        int x0 = (int)fx;
                        int x1 = x0 + 1;
                        if (x0 >= (int)mw) x0 = (int)mw - 1;
                        if (x1 >= (int)mw) x1 = (int)mw - 1;
                        float wx = fx - (float)x0;
                        float top = (float)r0[x0] * (1.0f - wx) + (float)r0[x1] * wx;
                        float bot = (float)r1[x0] * (1.0f - wx) + (float)r1[x1] * wx;
                        int iv = (int)(top * (1.0f - wy) + bot * wy + 0.5f);
                        uint8_t v = (uint8_t)(iv < 0 ? 0 : (iv > 255 ? 255 : iv));
                        drow[x] = v;
                        if (v > maxv) maxv = v;
                        if (v >= 128) fg++;
                    }
                }
            }
            ok = true;
        } else if (fmt == kCVPixelFormatType_OneComponent32Float && bpr >= mw * sizeof(float)) {
            for (int y = 0; y < dst_h; y++) {
                size_t sy = ((size_t)y * mh) / (size_t)dst_h;
                if (sy >= mh) sy = mh - 1;
                const float *srow = (const float *)(base + sy * bpr);
                uint8_t *drow = mask_out + (size_t)y * (size_t)dst_w;
                for (int x = 0; x < dst_w; x++) {
                    size_t sx = ((size_t)x * mw) / (size_t)dst_w;
                    if (sx >= mw) sx = mw - 1;
                    float fv = srow[sx];
                    int iv = (int)(fv * 255.0f + 0.5f);
                    uint8_t v = (uint8_t)(iv < 0 ? 0 : (iv > 255 ? 255 : iv));
                    drow[x] = v;
                    if (v > maxv) maxv = v;
                    if (v >= 128) fg++;
                }
            }
            ok = true;
        }
    }

    CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    if (out_max_val) *out_max_val = maxv;
    if (out_fg_cnt) *out_fg_cnt = fg;
    return ok;
}

static bool vision_input_is_non_black(const uint8_t *rgba, int w, int h) {
    uint64_t sum = 0;
    int cnt = 0;
    int total = w * h;
    for (int i = 0; i < total; i += 23) {
        int j = i * 4;
        sum += (uint64_t)rgba[j] + (uint64_t)rgba[j + 1] + (uint64_t)rgba[j + 2];
        cnt++;
    }
    return cnt > 0 && (sum / (uint64_t)(cnt * 3)) > 8;
}

static void vision_fourcc(OSType fmt, char out[5]) {
    out[0] = (char)((fmt >> 24) & 0xFF);
    out[1] = (char)((fmt >> 16) & 0xFF);
    out[2] = (char)((fmt >> 8) & 0xFF);
    out[3] = (char)(fmt & 0xFF);
    for (int i = 0; i < 4; i++) {
        if ((unsigned char)out[i] < 0x20 || (unsigned char)out[i] > 0x7E) out[i] = '?';
    }
    out[4] = '\0';
}

int dvbt_macos_vision_diag(char *buf, int cap) {
    int ver = 0;
    pthread_mutex_lock(&g_vision_mu);
    ver = g_vision_diag_ver;
    if (buf && cap > 0) {
        strncpy(buf, g_vision_diag, (size_t)(cap - 1));
        buf[cap - 1] = '\0';
    }
    pthread_mutex_unlock(&g_vision_mu);
    return ver;
}

// Runs person segmentation on a tightly packed w*h*4 RGBA buffer and writes a
// w*h 8-bit grayscale foreground matte (0 = background, 255 = person) into mask_out.
// Returns w*h on success, <= 0 on failure.
int dvbt_macos_person_mask(
    const uint8_t *rgba_in,
    int w,
    int h,
    uint8_t *mask_out,
    int out_cap
) {
    if (!rgba_in || !mask_out || w < 32 || h < 32 || w > 512 || h > 512) {
        return -1;
    }
    int need = w * h;
    if (out_cap < need) {
        return -2;
    }

    int ret = -3;
    pthread_mutex_lock(&g_vision_mu);
    @autoreleasepool {
        if (!g_seg_req) {
            g_seg_req = vision_make_req(g_force_cpu, g_use_fast);
        }

        CGColorSpaceRef csRgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        CGDataProviderRef prov = CGDataProviderCreateWithData(
            NULL,
            rgba_in,
            (size_t)w * (size_t)h * 4,
            NULL
        );
        CGImageRef srcImg = NULL;
        if (csRgb && prov) {
            srcImg = CGImageCreate(
                (size_t)w,
                (size_t)h,
                8,
                32,
                (size_t)w * 4,
                csRgb,
                (CGBitmapInfo)(kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big),
                prov,
                NULL,
                false,
                kCGRenderingIntentDefault
            );
        }

        if (srcImg) {
            bool nonBlack = vision_input_is_non_black(rgba_in, w, h);
            g_frame_idx++;

            uint8_t maxv = 0;
            int fgCnt = 0;
            OSType pbFmt = 0;
            bool extracted = false;
            bool switchedToCpu = false;

            CFAbsoluteTime t0 = CFAbsoluteTimeGetCurrent();
            NSError *err = nil;
            VNImageRequestHandler *handler = [[VNImageRequestHandler alloc]
                initWithCGImage:srcImg
                        options:@{}];
            BOOL ok = [handler performRequests:@[g_seg_req] error:&err];
            if (ok && g_seg_req.results.count > 0) {
                VNPixelBufferObservation *obs = (VNPixelBufferObservation *)g_seg_req.results.firstObject;
                extracted = vision_extract_mask(obs.pixelBuffer, w, h, mask_out, &maxv, &fgCnt, &pbFmt);
            }

            // Legacy/OCLP Intel GPUs can silently return an all-zero matte or fail on Metal shaders.
            // Immediately retry on CPU (keeping Balanced quality so dark shirts stay solid!) and latch usesCPUOnly=YES.
            if (!g_force_cpu && nonBlack && (!extracted || maxv < 16)) {
                g_force_cpu = YES;
                switchedToCpu = true;
                g_seg_req = vision_make_req(YES, g_use_fast);
                err = nil;
                t0 = CFAbsoluteTimeGetCurrent();
                VNImageRequestHandler *cpuHandler = [[VNImageRequestHandler alloc]
                    initWithCGImage:srcImg
                            options:@{}];
                ok = [cpuHandler performRequests:@[g_seg_req] error:&err];
                if (ok && g_seg_req.results.count > 0) {
                    VNPixelBufferObservation *obs = (VNPixelBufferObservation *)g_seg_req.results.firstObject;
                    extracted = vision_extract_mask(obs.pixelBuffer, w, h, mask_out, &maxv, &fgCnt, &pbFmt);
                }
            }

            double dtMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000.0;
            if (extracted) {
                ret = need;
                if (!g_use_fast && g_frame_idx > 5) {
                    if (dtMs > 260.0) {
                        g_slow_streak++;
                        if (g_slow_streak >= 3) {
                            g_use_fast = YES;
                            g_seg_req = vision_make_req(g_force_cpu, YES);
                        }
                    } else {
                        g_slow_streak = 0;
                    }
                }
            }

            if (g_vision_diag_ver == 0 || switchedToCpu || (g_frame_idx == 6 && g_vision_diag_ver < 3)) {
                char fcc[5];
                vision_fourcc(pbFmt, fcc);
                double fgPct = need > 0 ? (100.0 * (double)fgCnt / (double)need) : 0.0;
                snprintf(
                    g_vision_diag,
                    sizeof(g_vision_diag),
                    "mode=%s qual=%s pb=%s max=%u fg=%.1f%% dt=%.1fms%s",
                    g_force_cpu ? (switchedToCpu ? "CPU(auto-fallback)" : "CPU") : "GPU/ANE",
                    g_use_fast ? "Fast" : "Balanced",
                    fcc,
                    (unsigned)maxv,
                    fgPct,
                    dtMs,
                    err ? " err" : ""
                );
                g_vision_diag_ver++;
            }

            CGImageRelease(srcImg);
        }

        if (prov) CGDataProviderRelease(prov);
        if (csRgb) CGColorSpaceRelease(csRgb);
    }
    pthread_mutex_unlock(&g_vision_mu);
    return ret;
}
