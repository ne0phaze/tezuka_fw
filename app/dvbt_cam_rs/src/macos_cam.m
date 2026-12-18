// Native macOS AVFoundation Camera Capture for Studio FX (Tezuka DVB-T Webcam)
// Requests raw native YUV (NV12 / 420v / 420f / 2vuy / yuvs) from AVCaptureSession and
// converts YUV -> sRGB on the CPU in pure integer C, completely bypassing broken GPU/Metal
// YUV->BGRA shaders on legacy/OCLP Intel Macs as well as WKWebView's getUserMedia stripe bug.

#import <Foundation/Foundation.h>
#import <AVFoundation/AVFoundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <ImageIO/ImageIO.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdatomic.h>

typedef void (*DvbtFxCamFrameCb)(const uint8_t *jpeg_bytes, int jpeg_len);

static NSObject *get_fxcam_lock(void) {
    static NSObject *lockObj = nil;
    static dispatch_once_t once;
    dispatch_once(&once, ^{ lockObj = [[NSObject alloc] init]; });
    return lockObj;
}

static dispatch_queue_t get_fxcam_queue(void) {
    static dispatch_queue_t q = nil;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        q = dispatch_queue_create("org.tezuka.dvbt-cam.fxcam", DISPATCH_QUEUE_SERIAL);
    });
    return q;
}

static void fxcam_copy_cstr(char *dst, int cap, NSString *src) {
    if (!dst || cap <= 0) return;
    const char *u = src ? src.UTF8String : "";
    if (!u) u = "";
    strncpy(dst, u, (size_t)(cap - 1));
    dst[cap - 1] = '\0';
}

static inline uint8_t fxcam_clamp_u8(int v) {
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static inline void fxcam_yuv_to_rgb(
    uint8_t y, uint8_t cb, uint8_t cr,
    bool full_range, bool use_709,
    uint8_t *out_rgbx
) {
    int d = (int)cb - 128;
    int e = (int)cr - 128;
    int r, g, b;
    if (full_range) {
        int y256 = ((int)y << 8) + 128;
        if (use_709) {
            r = (y256 + 403 * e) >> 8;
            g = (y256 - 48 * d - 120 * e) >> 8;
            b = (y256 + 475 * d) >> 8;
        } else {
            r = (y256 + 359 * e) >> 8;
            g = (y256 - 88 * d - 183 * e) >> 8;
            b = (y256 + 454 * d) >> 8;
        }
    } else {
        int c = (int)y - 16;
        if (c < 0) c = 0;
        int y298 = 298 * c + 128;
        if (use_709) {
            r = (y298 + 459 * e) >> 8;
            g = (y298 - 55 * d - 136 * e) >> 8;
            b = (y298 + 541 * d) >> 8;
        } else {
            r = (y298 + 409 * e) >> 8;
            g = (y298 - 100 * d - 208 * e) >> 8;
            b = (y298 + 516 * d) >> 8;
        }
    }
    out_rgbx[0] = fxcam_clamp_u8(r);
    out_rgbx[1] = fxcam_clamp_u8(g);
    out_rgbx[2] = fxcam_clamp_u8(b);
    out_rgbx[3] = 255;
}

static void fxcam_fourcc_str(OSType fmt, char out[5]) {
    out[0] = (char)((fmt >> 24) & 0xFF);
    out[1] = (char)((fmt >> 16) & 0xFF);
    out[2] = (char)((fmt >> 8) & 0xFF);
    out[3] = (char)(fmt & 0xFF);
    for (int i = 0; i < 4; i++) {
        if ((unsigned char)out[i] < 0x20 || (unsigned char)out[i] > 0x7E) out[i] = '?';
    }
    out[4] = '\0';
}

static char g_fxcam_diag[256] = "";

void dvbt_macos_fxcam_diag(char *buf, int cap) {
    if (!buf || cap <= 0) return;
    @synchronized(get_fxcam_lock()) {
        strncpy(buf, g_fxcam_diag, (size_t)(cap - 1));
        buf[cap - 1] = '\0';
    }
}

@interface DvbtFxCamDelegate : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate> {
@public
    _Atomic(DvbtFxCamFrameCb) _frameCb;
    _Atomic(bool) _active;
    int _maxW;
    int _maxH;
    uint8_t *_rgbBuf;
    size_t _rgbCap;
    bool _diagLogged;
}
@end

@implementation DvbtFxCamDelegate

- (void)dealloc {
    if (_rgbBuf) {
        free(_rgbBuf);
        _rgbBuf = NULL;
        _rgbCap = 0;
    }
}

- (void)captureOutput:(AVCaptureOutput *)output
didOutputSampleBuffer:(CMSampleBufferRef)sampleBuffer
       fromConnection:(AVCaptureConnection *)connection {
    (void)output;
    (void)connection;
    DvbtFxCamFrameCb cb = atomic_load_explicit(&_frameCb, memory_order_acquire);
    if (!atomic_load_explicit(&_active, memory_order_acquire) || !cb) return;
    if (!sampleBuffer || !CMSampleBufferIsValid(sampleBuffer)) return;

    CVImageBufferRef imgBuf = CMSampleBufferGetImageBuffer(sampleBuffer);
    if (!imgBuf) return;

    @autoreleasepool {
        if (CVPixelBufferLockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess) return;

        OSType fmt = CVPixelBufferGetPixelFormatType(imgBuf);
        size_t w = CVPixelBufferGetWidth(imgBuf);
        size_t h = CVPixelBufferGetHeight(imgBuf);
        if (w < 16 || h < 16) {
            CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
            return;
        }

        // Detect YCbCr matrix attachment (BT.709 vs BT.601)
        bool use709 = (w >= 1280);
        CFTypeRef matRef = CVBufferCopyAttachment(imgBuf, kCVImageBufferYCbCrMatrixKey, NULL);
        if (matRef) {
            if (CFEqual(matRef, kCVImageBufferYCbCrMatrix_ITU_R_601_4)) {
                use709 = false;
            } else if (CFEqual(matRef, kCVImageBufferYCbCrMatrix_ITU_R_709_2)) {
                use709 = true;
            }
            CFRelease(matRef);
        }

        // Fast 2x downscale if camera still delivers > maxW (e.g. 1920x1080 -> 960x540)
        size_t step = 1;
        if (_maxW > 0 && w > (size_t)_maxW && (w / 2) >= 320 && (h / 2) >= 180) {
            step = 2;
        }
        size_t outW = (w / step) & ~(size_t)1;
        size_t outH = (h / step) & ~(size_t)1;
        if (outW < 16 || outH < 16) {
            CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
            return;
        }

        size_t needBytes = outW * outH * 4;
        if (needBytes > _rgbCap) {
            uint8_t *nb = (uint8_t *)realloc(_rgbBuf, needBytes);
            if (!nb) {
                CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
                return;
            }
            _rgbBuf = nb;
            _rgbCap = needBytes;
        }

        bool converted = false;
        if (fmt == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
            fmt == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) {
            bool fullRange = (fmt == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange);
            if (CVPixelBufferIsPlanar(imgBuf) && CVPixelBufferGetPlaneCount(imgBuf) >= 2) {
                const uint8_t *yPlane = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(imgBuf, 0);
                size_t yBpr = CVPixelBufferGetBytesPerRowOfPlane(imgBuf, 0);
                const uint8_t *uvPlane = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(imgBuf, 1);
                size_t uvBpr = CVPixelBufferGetBytesPerRowOfPlane(imgBuf, 1);
                if (yPlane && uvPlane && yBpr >= w && uvBpr >= w) {
                    for (size_t oy = 0; oy < outH; oy++) {
                        size_t sy = oy * step;
                        const uint8_t *yRow = yPlane + sy * yBpr;
                        const uint8_t *uvRow = uvPlane + (sy >> 1) * uvBpr;
                        uint8_t *dst = _rgbBuf + oy * outW * 4;
                        for (size_t ox = 0; ox < outW; ox++) {
                            size_t sx = ox * step;
                            size_t uvIdx = sx & ~(size_t)1;
                            fxcam_yuv_to_rgb(yRow[sx], uvRow[uvIdx], uvRow[uvIdx + 1], fullRange, use709, dst + ox * 4);
                        }
                    }
                    converted = true;
                }
            }
        } else if (fmt == kCVPixelFormatType_422YpCbCr8 ||
                   fmt == kCVPixelFormatType_422YpCbCr8_yuvs) {
            bool isYuvs = (fmt == kCVPixelFormatType_422YpCbCr8_yuvs);
            const uint8_t *base = (const uint8_t *)CVPixelBufferGetBaseAddress(imgBuf);
            size_t bpr = CVPixelBufferGetBytesPerRow(imgBuf);
            if (base && bpr >= w * 2) {
                for (size_t oy = 0; oy < outH; oy++) {
                    size_t sy = oy * step;
                    const uint8_t *row = base + sy * bpr;
                    uint8_t *dst = _rgbBuf + oy * outW * 4;
                    for (size_t ox = 0; ox < outW; ox++) {
                        size_t sx = ox * step;
                        size_t pair = (sx >> 1) * 4;
                        uint8_t yv, cbv, crv;
                        if (isYuvs) {
                            yv  = row[pair + ((sx & 1) ? 2 : 0)];
                            cbv = row[pair + 1];
                            crv = row[pair + 3];
                        } else {
                            cbv = row[pair + 0];
                            yv  = row[pair + ((sx & 1) ? 3 : 1)];
                            crv = row[pair + 2];
                        }
                        fxcam_yuv_to_rgb(yv, cbv, crv, false, use709, dst + ox * 4);
                    }
                }
                converted = true;
            }
        } else if (fmt == kCVPixelFormatType_32BGRA) {
            const uint8_t *base = (const uint8_t *)CVPixelBufferGetBaseAddress(imgBuf);
            size_t bpr = CVPixelBufferGetBytesPerRow(imgBuf);
            if (base && bpr >= w * 4) {
                for (size_t oy = 0; oy < outH; oy++) {
                    size_t sy = oy * step;
                    const uint8_t *row = base + sy * bpr;
                    uint8_t *dst = _rgbBuf + oy * outW * 4;
                    for (size_t ox = 0; ox < outW; ox++) {
                        size_t sx = ox * step;
                        const uint8_t *p = row + sx * 4;
                        dst[ox * 4 + 0] = p[2];
                        dst[ox * 4 + 1] = p[1];
                        dst[ox * 4 + 2] = p[0];
                        dst[ox * 4 + 3] = 255;
                    }
                }
                converted = true;
            }
        }

        CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
        if (!converted) return;

        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        CGContextRef ctx = CGBitmapContextCreate(
            _rgbBuf,
            outW,
            outH,
            8,
            outW * 4,
            cs,
            (CGBitmapInfo)(kCGBitmapByteOrder32Big | kCGImageAlphaNoneSkipLast)
        );
        CGImageRef cgImg = ctx ? CGBitmapContextCreateImage(ctx) : NULL;
        if (ctx) CGContextRelease(ctx);
        if (cs) CGColorSpaceRelease(cs);
        if (!cgImg) return;

        NSMutableData *jpgData = [NSMutableData dataWithCapacity:131072];
        CGImageDestinationRef dst = CGImageDestinationCreateWithData(
            (__bridge CFMutableDataRef)jpgData,
            (__bridge CFStringRef)@"public.jpeg",
            1,
            NULL
        );
        if (dst) {
            NSDictionary *props = @{ (id)kCGImageDestinationLossyCompressionQuality: @0.84 };
            CGImageDestinationAddImage(dst, cgImg, (__bridge CFDictionaryRef)props);
            BOOL ok = CGImageDestinationFinalize(dst);
            CFRelease(dst);
            if (ok && jpgData.length > 2) {
                if (!_diagLogged) {
                    _diagLogged = true;
                    uint64_t sr = 0, sg = 0, sb = 0, cnt = 0;
                    for (size_t y = 0; y < outH; y += 8) {
                        const uint8_t *row = _rgbBuf + y * outW * 4;
                        for (size_t x = 0; x < outW; x += 8) {
                            sr += row[x * 4 + 0];
                            sg += row[x * 4 + 1];
                            sb += row[x * 4 + 2];
                            cnt++;
                        }
                    }
                    char fcc[5];
                    fxcam_fourcc_str(fmt, fcc);
                    @synchronized(get_fxcam_lock()) {
                        snprintf(
                            g_fxcam_diag,
                            sizeof(g_fxcam_diag),
                            "fmt=%s in=%zux%zu out=%zux%zu mat=%s rgb=(%llu,%llu,%llu) jpg=%luB",
                            fcc, w, h, outW, outH, use709 ? "709" : "601",
                            cnt ? (unsigned long long)(sr / cnt) : 0ULL,
                            cnt ? (unsigned long long)(sg / cnt) : 0ULL,
                            cnt ? (unsigned long long)(sb / cnt) : 0ULL,
                            (unsigned long)jpgData.length
                        );
                    }
                }
                DvbtFxCamFrameCb cb2 = atomic_load_explicit(&_frameCb, memory_order_acquire);
                if (atomic_load_explicit(&_active, memory_order_acquire) && cb2) {
                    cb2((const uint8_t *)jpgData.bytes, (int)jpgData.length);
                }
            }
        }
        CGImageRelease(cgImg);
    }
}

@end

static AVCaptureSession *g_fxcam_session = nil;
static DvbtFxCamDelegate *g_fxcam_delegate = nil;

void dvbt_macos_stop_fx_cam(void) {
    @autoreleasepool {
        AVCaptureSession *sess = nil;
        @synchronized(get_fxcam_lock()) {
            if (g_fxcam_delegate) {
                atomic_store_explicit(&g_fxcam_delegate->_active, false, memory_order_release);
                atomic_store_explicit(&g_fxcam_delegate->_frameCb, (DvbtFxCamFrameCb)NULL, memory_order_release);
            }
            sess = g_fxcam_session;
            g_fxcam_session = nil;
            g_fxcam_delegate = nil;
        }
        if (sess) {
            [sess stopRunning];
        }
    }
}

static NSArray<AVCaptureDevice *> *fxcam_video_devices(void) {
    NSMutableArray<AVCaptureDeviceType> *types = [NSMutableArray arrayWithObject:AVCaptureDeviceTypeBuiltInWideAngleCamera];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    if (AVCaptureDeviceTypeExternalUnknown) {
        [types addObject:AVCaptureDeviceTypeExternalUnknown];
    }
#pragma clang diagnostic pop
    AVCaptureDeviceDiscoverySession *disc = [AVCaptureDeviceDiscoverySession
        discoverySessionWithDeviceTypes:types
                              mediaType:AVMediaTypeVideo
                               position:AVCaptureDevicePositionUnspecified];
    if (disc && disc.devices.count > 0) {
        return disc.devices;
    }
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    return [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo] ?: @[];
#pragma clang diagnostic pop
}

static OSType fxcam_pick_pixel_format(AVCaptureVideoDataOutput *output) {
    const OSType preferred[] = {
        kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, // '420v' (NV12 video range - same as ffmpeg nv12)
        kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,  // '420f' (NV12 full range)
        kCVPixelFormatType_422YpCbCr8,                   // '2vuy' (UYVY 4:2:2)
        kCVPixelFormatType_422YpCbCr8_yuvs,              // 'yuvs' (YUY2 4:2:2)
        kCVPixelFormatType_32BGRA,                       // 'BGRA' (last resort)
    };
    NSArray<NSNumber *> *avail = output.availableVideoCVPixelFormatTypes;
    if (avail && avail.count > 0) {
        for (size_t i = 0; i < sizeof(preferred) / sizeof(preferred[0]); i++) {
            for (NSNumber *n in avail) {
                if ((OSType)n.unsignedIntValue == preferred[i]) {
                    return preferred[i];
                }
            }
        }
    }
    return kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
}

int dvbt_macos_start_fx_cam(
    const char *dev_name,
    int max_w,
    int max_h,
    DvbtFxCamFrameCb cb,
    char *err_buf,
    int err_cap
) {
    @autoreleasepool {
        if (!cb) {
            fxcam_copy_cstr(err_buf, err_cap, @"Missing FX camera frame callback.");
            return 0;
        }
        dvbt_macos_stop_fx_cam();
        @synchronized(get_fxcam_lock()) {
            g_fxcam_diag[0] = '\0';
        }

        NSArray<AVCaptureDevice *> *devs = fxcam_video_devices();
        if (devs.count == 0) {
            fxcam_copy_cstr(err_buf, err_cap, @"No macOS video capture devices found.");
            return 0;
        }

        NSString *want = (dev_name && dev_name[0]) ? [NSString stringWithUTF8String:dev_name] : @"";
        NSString *wantLo = want.lowercaseString;
        AVCaptureDevice *chosen = nil;

        if (want.length > 0) {
            for (AVCaptureDevice *d in devs) {
                if ([d.localizedName.lowercaseString isEqualToString:wantLo]) {
                    chosen = d;
                    break;
                }
            }
            if (!chosen) {
                for (AVCaptureDevice *d in devs) {
                    if ([d.localizedName.lowercaseString containsString:wantLo]) {
                        chosen = d;
                        break;
                    }
                }
            }
            if (!chosen) {
                NSCharacterSet *nonDigits = [[NSCharacterSet decimalDigitCharacterSet] invertedSet];
                if ([want rangeOfCharacterFromSet:nonDigits].location == NSNotFound) {
                    NSInteger idx = [want integerValue];
                    if (idx >= 0 && (NSUInteger)idx < devs.count) {
                        chosen = devs[(NSUInteger)idx];
                    }
                }
            }
        }
        if (!chosen) {
            chosen = devs.firstObject;
        }

        NSError *inErr = nil;
        AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:chosen error:&inErr];
        if (!input || inErr) {
            fxcam_copy_cstr(err_buf, err_cap, inErr.localizedDescription ?: @"Failed to open camera input.");
            return 0;
        }

        AVCaptureSession *session = [[AVCaptureSession alloc] init];
        [session beginConfiguration];

        if (![session canAddInput:input]) {
            [session commitConfiguration];
            fxcam_copy_cstr(err_buf, err_cap, @"Cannot attach camera to AVCaptureSession.");
            return 0;
        }
        [session addInput:input];

        AVCaptureVideoDataOutput *output = [[AVCaptureVideoDataOutput alloc] init];
        output.alwaysDiscardsLateVideoFrames = YES;
        OSType pixFmt = fxcam_pick_pixel_format(output);
        output.videoSettings = @{
            (id)kCVPixelBufferPixelFormatTypeKey: @(pixFmt)
        };

        DvbtFxCamDelegate *del = [[DvbtFxCamDelegate alloc] init];
        del->_maxW = max_w > 0 ? max_w : 1280;
        del->_maxH = max_h > 0 ? max_h : 720;
        del->_rgbBuf = NULL;
        del->_rgbCap = 0;
        del->_diagLogged = false;
        atomic_store_explicit(&del->_frameCb, cb, memory_order_release);
        atomic_store_explicit(&del->_active, true, memory_order_release);

        [output setSampleBufferDelegate:del queue:get_fxcam_queue()];
        if (![session canAddOutput:output]) {
            [session commitConfiguration];
            atomic_store_explicit(&del->_active, false, memory_order_release);
            atomic_store_explicit(&del->_frameCb, (DvbtFxCamFrameCb)NULL, memory_order_release);
            fxcam_copy_cstr(err_buf, err_cap, @"Cannot attach video output to AVCaptureSession.");
            return 0;
        }
        [session addOutput:output];

        // Set sessionPreset AFTER input+output are attached so canSetSessionPreset checks the real device!
        if (max_w >= 1280 && [session canSetSessionPreset:AVCaptureSessionPreset1280x720]) {
            session.sessionPreset = AVCaptureSessionPreset1280x720;
        } else if ([session canSetSessionPreset:AVCaptureSessionPresetHigh]) {
            session.sessionPreset = AVCaptureSessionPresetHigh;
        }

        [session commitConfiguration];

        [session startRunning];
        if (!session.isRunning) {
            atomic_store_explicit(&del->_active, false, memory_order_release);
            atomic_store_explicit(&del->_frameCb, (DvbtFxCamFrameCb)NULL, memory_order_release);
            fxcam_copy_cstr(err_buf, err_cap, @"AVCaptureSession failed to start running.");
            return 0;
        }

        @synchronized(get_fxcam_lock()) {
            g_fxcam_delegate = del;
            g_fxcam_session = session;
        }
        return 1;
    }
}
