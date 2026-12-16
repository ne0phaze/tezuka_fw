#import <Foundation/Foundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <ImageIO/ImageIO.h>
#import <ScreenCaptureKit/ScreenCaptureKit.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdatomic.h>

typedef void (*DvbtScreenFrameCb)(const uint8_t *jpeg_bytes, int jpeg_len);

static NSObject *get_sc_lock(void) {
    static NSObject *lockObj = nil;
    static dispatch_once_t once;
    dispatch_once(&once, ^{ lockObj = [[NSObject alloc] init]; });
    return lockObj;
}

static void sc_copy_cstr(char *dst, int cap, NSString *src) {
    if (!dst || cap <= 0) return;
    const char *u = src ? src.UTF8String : "";
    if (!u) u = "";
    strncpy(dst, u, (size_t)(cap - 1));
    dst[cap - 1] = '\0';
}

@interface DvbtScreenCaptureDelegate : NSObject <SCStreamOutput, SCStreamDelegate> {
@public
    _Atomic(DvbtScreenFrameCb) _frameCb;
    _Atomic(bool) _active;
}
@end

@implementation DvbtScreenCaptureDelegate

- (void)stream:(SCStream *)stream
didOutputSampleBuffer:(CMSampleBufferRef)sampleBuffer
        ofType:(SCStreamOutputType)type {
    (void)stream;
    DvbtScreenFrameCb cb = atomic_load_explicit(&_frameCb, memory_order_acquire);
    if (!atomic_load_explicit(&_active, memory_order_acquire) || !cb || type != SCStreamOutputTypeScreen) return;
    if (!sampleBuffer || !CMSampleBufferIsValid(sampleBuffer)) return;

    // Only emit complete frames (skip idle/blank status updates)
    CFArrayRef attachments = CMSampleBufferGetSampleAttachmentsArray(sampleBuffer, false);
    if (attachments && CFArrayGetCount(attachments) > 0) {
        CFDictionaryRef att = CFArrayGetValueAtIndex(attachments, 0);
        if (att) {
            CFNumberRef statusRef = CFDictionaryGetValue(att, SCStreamFrameInfoStatus);
            if (statusRef) {
                NSInteger st = [(__bridge NSNumber *)statusRef integerValue];
                if (st != SCFrameStatusComplete) return;
            }
        }
    }

    CVImageBufferRef imgBuf = CMSampleBufferGetImageBuffer(sampleBuffer);
    if (!imgBuf) return;

    @autoreleasepool {
        CVPixelBufferLockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
        void *base = CVPixelBufferGetBaseAddress(imgBuf);
        size_t w = CVPixelBufferGetWidth(imgBuf);
        size_t h = CVPixelBufferGetHeight(imgBuf);
        size_t bpr = CVPixelBufferGetBytesPerRow(imgBuf);
        if (!base || w < 16 || h < 16 || bpr < w * 4) {
            CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);
            return;
        }

        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        // kCGImageAlphaNoneSkipFirst | kCGBitmapByteOrder32Little on 32BGRA forces opaque RGB
        // (ignores alpha channel completely so rounded window corners never bleed green/transparent)
        CGContextRef ctx = CGBitmapContextCreate(
            base,
            w,
            h,
            8,
            bpr,
            cs,
            (CGBitmapInfo)(kCGBitmapByteOrder32Little | kCGImageAlphaNoneSkipFirst)
        );
        CGImageRef cgImg = ctx ? CGBitmapContextCreateImage(ctx) : NULL;
        if (ctx) CGContextRelease(ctx);
        if (cs) CGColorSpaceRelease(cs);
        CVPixelBufferUnlockBaseAddress(imgBuf, kCVPixelBufferLock_ReadOnly);

        if (!cgImg) return;

        NSMutableData *jpgData = [NSMutableData dataWithCapacity:131072];
        CGImageDestinationRef dst = CGImageDestinationCreateWithData(
            (__bridge CFMutableDataRef)jpgData,
            (__bridge CFStringRef)@"public.jpeg",
            1,
            NULL
        );
        if (dst) {
            NSDictionary *props = @{ (id)kCGImageDestinationLossyCompressionQuality: @0.85 };
            CGImageDestinationAddImage(dst, cgImg, (__bridge CFDictionaryRef)props);
            BOOL ok = CGImageDestinationFinalize(dst);
            CFRelease(dst);
            if (ok && jpgData.length > 2) {
                DvbtScreenFrameCb cb2 = atomic_load_explicit(&_frameCb, memory_order_acquire);
                if (atomic_load_explicit(&_active, memory_order_acquire) && cb2) {
                    cb2((const uint8_t *)jpgData.bytes, (int)jpgData.length);
                }
            }
        }
        CGImageRelease(cgImg);
    }
}

- (void)stream:(SCStream *)stream didStopWithError:(NSError *)error {
    (void)stream;
    (void)error;
    atomic_store_explicit(&_active, false, memory_order_release);
}

@end

static id g_sc_stream = nil;
static id g_sc_delegate = nil;
static dispatch_queue_t g_sc_queue = nil;

static dispatch_queue_t get_sc_queue(void) {
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        g_sc_queue = dispatch_queue_create("org.tezuka.dvbt-cam.screencap", DISPATCH_QUEUE_SERIAL);
    });
    return g_sc_queue;
}

void dvbt_macos_stop_screen_capture(void) {
    @autoreleasepool {
        SCStream *st = nil;
        @synchronized(get_sc_lock()) {
            DvbtScreenCaptureDelegate *del = (DvbtScreenCaptureDelegate *)g_sc_delegate;
            st = (SCStream *)g_sc_stream;
            if (del) {
                atomic_store_explicit(&del->_active, false, memory_order_release);
                atomic_store_explicit(&del->_frameCb, (DvbtScreenFrameCb)NULL, memory_order_release);
            }
            g_sc_stream = nil;
            g_sc_delegate = nil;
        }
        if (st) {
            dispatch_semaphore_t sem = dispatch_semaphore_create(0);
            [st stopCaptureWithCompletionHandler:^(NSError * _Nullable err) {
                (void)err;
                dispatch_semaphore_signal(sem);
            }];
            dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2 * NSEC_PER_SEC)));
        }
    }
}

int dvbt_macos_list_screen_sources(char *out_json, int out_cap) {
    @autoreleasepool {
        if (!out_json || out_cap < 32) return 0;
        if (!CGPreflightScreenCaptureAccess()) {
            CGRequestScreenCaptureAccess();
            NSDictionary *err = @{
                @"ok": @NO,
                @"supported": @YES,
                @"denied": @YES,
                @"error": @"Screen Recording permission required. Allow Tezuka DVB-T Webcam in System Settings -> Privacy & Security -> Screen & System Audio Recording, then click Refresh."
            };
            NSData *d = [NSJSONSerialization dataWithJSONObject:err options:0 error:nil];
            sc_copy_cstr(out_json, out_cap, d ? [[NSString alloc] initWithData:d encoding:NSUTF8StringEncoding] : @"{\"ok\":false}");
            return 0;
        }

        dispatch_semaphore_t sem = dispatch_semaphore_create(0);
        __block SCShareableContent *content = nil;
        __block NSError *fetchErr = nil;
        [SCShareableContent getShareableContentExcludingDesktopWindows:YES
                                                   onScreenWindowsOnly:YES
                                                     completionHandler:^(SCShareableContent * _Nullable sc, NSError * _Nullable err) {
            content = sc;
            fetchErr = err;
            dispatch_semaphore_signal(sem);
        }];
        dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(5 * NSEC_PER_SEC)));

        if (!content) {
            NSString *msg = fetchErr.localizedDescription ?: @"Failed to enumerate displays and windows (check Screen Recording permission).";
            NSDictionary *err = @{ @"ok": @NO, @"supported": @YES, @"error": msg };
            NSData *d = [NSJSONSerialization dataWithJSONObject:err options:0 error:nil];
            sc_copy_cstr(out_json, out_cap, d ? [[NSString alloc] initWithData:d encoding:NSUTF8StringEncoding] : @"{\"ok\":false}");
            return 0;
        }

        NSMutableArray<NSDictionary *> *sources = [NSMutableArray array];
        NSUInteger dIdx = 0;
        for (SCDisplay *disp in content.displays) {
            dIdx++;
            NSInteger dw = (NSInteger)disp.width;
            NSInteger dh = (NSInteger)disp.height;
            NSString *sid = [NSString stringWithFormat:@"display:%u", (unsigned int)disp.displayID];
            NSString *lbl = [NSString stringWithFormat:@"Display %lu (%ld×%ld)", (unsigned long)dIdx, (long)dw, (long)dh];
            [sources addObject:@{
                @"id": sid,
                @"kind": @"display",
                @"label": lbl,
                @"width": @(dw),
                @"height": @(dh)
            }];
        }

        NSSet<NSString *> *skipApps = [NSSet setWithObjects:
            @"Dock", @"Window Server", @"SystemUIServer", @"Control Center",
            @"Notification Center", @"Spotlight", @"Wallpaper", nil];

        for (SCWindow *win in content.windows) {
            if (!win.isOnScreen) continue;
            if (win.windowLayer != 0) continue;
            NSInteger ww = (NSInteger)win.frame.size.width;
            NSInteger wh = (NSInteger)win.frame.size.height;
            if (ww < 120 || wh < 80) continue;
            NSString *appName = win.owningApplication.applicationName ?: @"";
            if (appName.length == 0 || [skipApps containsObject:appName]) continue;
            NSString *title = win.title ?: @"";
            if (title.length > 60) {
                title = [[title substringToIndex:57] stringByAppendingString:@"..."];
            }
            NSString *lbl = title.length > 0
                ? [NSString stringWithFormat:@"%@ — %@ (%ld×%ld)", appName, title, (long)ww, (long)wh]
                : [NSString stringWithFormat:@"%@ (%ld×%ld)", appName, (long)ww, (long)wh];
            NSString *sid = [NSString stringWithFormat:@"window:%u", (unsigned int)win.windowID];
            [sources addObject:@{
                @"id": sid,
                @"kind": @"window",
                @"label": lbl,
                @"width": @(ww),
                @"height": @(wh)
            }];
        }

        NSDictionary *resp = @{
            @"ok": @YES,
            @"supported": @YES,
            @"sources": sources
        };
        NSData *data = [NSJSONSerialization dataWithJSONObject:resp options:0 error:nil];
        sc_copy_cstr(out_json, out_cap, data ? [[NSString alloc] initWithData:data encoding:NSUTF8StringEncoding] : @"{\"ok\":false}");
        return 1;
    }
}

int dvbt_macos_start_screen_capture(
    const char *source_id,
    int max_w,
    int max_h,
    DvbtScreenFrameCb cb,
    char *err_buf,
    int err_cap
) {
    @autoreleasepool {
        if (err_buf && err_cap > 0) err_buf[0] = '\0';
        if (!source_id || !source_id[0] || !cb) {
            sc_copy_cstr(err_buf, err_cap, @"Invalid screen/window source.");
            return 0;
        }
        dvbt_macos_stop_screen_capture();

        if (!CGPreflightScreenCaptureAccess()) {
            CGRequestScreenCaptureAccess();
            sc_copy_cstr(err_buf, err_cap, @"Screen Recording permission required in System Settings -> Privacy & Security.");
            return 0;
        }

        NSString *sid = [NSString stringWithUTF8String:source_id];
        BOOL isDisplay = [sid hasPrefix:@"display:"];
        BOOL isWindow = [sid hasPrefix:@"window:"];
        if (!isDisplay && !isWindow) {
            sc_copy_cstr(err_buf, err_cap, @"Unknown source ID format.");
            return 0;
        }
        uint32_t targetNum = (uint32_t)strtoul([sid substringFromIndex:(isDisplay ? 8 : 7)].UTF8String, NULL, 10);

        dispatch_semaphore_t sem = dispatch_semaphore_create(0);
        __block SCShareableContent *content = nil;
        __block NSError *fetchErr = nil;
        [SCShareableContent getShareableContentExcludingDesktopWindows:YES
                                                   onScreenWindowsOnly:YES
                                                     completionHandler:^(SCShareableContent * _Nullable sc, NSError * _Nullable err) {
            content = sc;
            fetchErr = err;
            dispatch_semaphore_signal(sem);
        }];
        dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(5 * NSEC_PER_SEC)));

        if (!content) {
            sc_copy_cstr(err_buf, err_cap, fetchErr.localizedDescription ?: @"Failed to query ScreenCaptureKit.");
            return 0;
        }

        SCContentFilter *filter = nil;
        double srcW = 1920.0, srcH = 1080.0;
        if (isDisplay) {
            for (SCDisplay *d in content.displays) {
                if (d.displayID == (CGDirectDisplayID)targetNum) {
                    filter = [[SCContentFilter alloc] initWithDisplay:d excludingWindows:@[]];
                    srcW = (double)d.width;
                    srcH = (double)d.height;
                    break;
                }
            }
        } else {
            for (SCWindow *w in content.windows) {
                if (w.windowID == (CGWindowID)targetNum) {
                    filter = [[SCContentFilter alloc] initWithDesktopIndependentWindow:w];
                    srcW = (double)w.frame.size.width;
                    srcH = (double)w.frame.size.height;
                    break;
                }
            }
        }

        if (!filter) {
            sc_copy_cstr(err_buf, err_cap, @"Selected display or window is no longer available. Click Refresh.");
            return 0;
        }

        int capW = (max_w > 160 && max_w <= 1920) ? (max_w & ~1) : 1920;
        int capH = (max_h > 90 && max_h <= 1080) ? (max_h & ~1) : 1080;
        if (srcW > 16.0 && srcH > 16.0) {
            double scale = fmin((double)capW / srcW, (double)capH / srcH);
            if (scale > 2.0) scale = 2.0;
            capW = ((int)llround(srcW * scale)) & ~1;
            capH = ((int)llround(srcH * scale)) & ~1;
            if (capW < 160) capW = 160;
            if (capH < 90) capH = 90;
        }

        SCStreamConfiguration *cfg = [[SCStreamConfiguration alloc] init];
        cfg.width = (size_t)capW;
        cfg.height = (size_t)capH;
        cfg.pixelFormat = kCVPixelFormatType_32BGRA;
        cfg.colorSpaceName = kCGColorSpaceSRGB;
        cfg.backgroundColor = CGColorGetConstantColor(kCGColorBlack);
        cfg.minimumFrameInterval = CMTimeMake(1, 30);
        cfg.queueDepth = 3;
        cfg.showsCursor = YES;
        cfg.scalesToFit = YES;

        DvbtScreenCaptureDelegate *del = [[DvbtScreenCaptureDelegate alloc] init];
        atomic_store_explicit(&del->_frameCb, cb, memory_order_release);
        atomic_store_explicit(&del->_active, true, memory_order_release);

        SCStream *stream = [[SCStream alloc] initWithFilter:filter configuration:cfg delegate:del];
        NSError *addErr = nil;
        if (![stream addStreamOutput:del type:SCStreamOutputTypeScreen sampleHandlerQueue:get_sc_queue() error:&addErr]) {
            atomic_store_explicit(&del->_active, false, memory_order_release);
            atomic_store_explicit(&del->_frameCb, (DvbtScreenFrameCb)NULL, memory_order_release);
            sc_copy_cstr(err_buf, err_cap, addErr.localizedDescription ?: @"Failed to attach ScreenCaptureKit output.");
            return 0;
        }

        dispatch_semaphore_t startSem = dispatch_semaphore_create(0);
        __block NSError *startErr = nil;
        [stream startCaptureWithCompletionHandler:^(NSError * _Nullable err) {
            startErr = err;
            dispatch_semaphore_signal(startSem);
        }];
        long timedOut = dispatch_semaphore_wait(startSem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(5 * NSEC_PER_SEC)));

        if (timedOut != 0 || startErr) {
            atomic_store_explicit(&del->_active, false, memory_order_release);
            atomic_store_explicit(&del->_frameCb, (DvbtScreenFrameCb)NULL, memory_order_release);
            [stream stopCaptureWithCompletionHandler:^(NSError * _Nullable e) { (void)e; }];
            sc_copy_cstr(err_buf, err_cap,
                         timedOut != 0
                             ? @"Timed out starting ScreenCaptureKit capture."
                             : (startErr.localizedDescription ?: @"Failed to start ScreenCaptureKit capture."));
            return 0;
        }

        @synchronized(get_sc_lock()) {
            g_sc_delegate = del;
            g_sc_stream = stream;
        }
        return 1;
    }
}
