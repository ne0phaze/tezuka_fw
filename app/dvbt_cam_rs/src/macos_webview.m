#import <Cocoa/Cocoa.h>
#import <WebKit/WebKit.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static atomic_bool g_macos_app_running = false;

typedef bool (*DvbtStopCheckFn)(void *ctx);

static BOOL is_loopback_url(NSURL *url) {
    if (!url || !url.host) return NO;
    NSString *h = url.host.lowercaseString;
    return [h isEqualToString:@"127.0.0.1"] || [h isEqualToString:@"localhost"];
}

@interface DvbtChildWinDelegate : NSObject <NSWindowDelegate>
@property (nonatomic, weak) NSMutableArray<NSWindow *> *ownerList;
@property (nonatomic, weak) NSMutableArray<DvbtChildWinDelegate *> *delegateList;
@end

@implementation DvbtChildWinDelegate
- (void)windowWillClose:(NSNotification *)notification {
    NSWindow *w = notification.object;
    if (w && self.ownerList) {
        [self.ownerList removeObject:w];
    }
    if (self.delegateList) {
        [self.delegateList removeObject:self];
    }
}
@end

@interface DvbtAppDelegate : NSObject <NSApplicationDelegate, NSWindowDelegate, WKUIDelegate, WKNavigationDelegate>
@property (nonatomic, copy) NSString *initialUrl;
@property (nonatomic, assign) int initW;
@property (nonatomic, assign) int initH;
@property (nonatomic, assign) DvbtStopCheckFn stopFn;
@property (nonatomic, assign) void *stopCtx;
@property (nonatomic, strong) NSWindow *mainWindow;
@property (nonatomic, strong) WKWebView *mainWebView;
@property (nonatomic, strong) NSMutableArray<NSWindow *> *popoutWindows;
@property (nonatomic, strong) NSMutableArray<DvbtChildWinDelegate *> *popoutDelegates;
@property (nonatomic, strong) NSTimer *stopTimer;
@end

@implementation DvbtAppDelegate

- (void)buildMenuBar {
    NSMenu *bar = [[NSMenu alloc] init];

    // App menu
    NSMenuItem *appItem = [[NSMenuItem alloc] init];
    NSMenu *appMenu = [[NSMenu alloc] initWithTitle:@"Tezuka DVB-T Webcam"];
    [appMenu addItemWithTitle:@"Hide Tezuka DVB-T Webcam" action:@selector(hide:) keyEquivalent:@"h"];
    [appMenu addItem:[NSMenuItem separatorItem]];
    [appMenu addItemWithTitle:@"Quit Tezuka DVB-T Webcam" action:@selector(terminate:) keyEquivalent:@"q"];
    appItem.submenu = appMenu;
    [bar addItem:appItem];

    // Edit menu (required for Cmd+C / Cmd+V / Cmd+A inside WKWebView inputs)
    NSMenuItem *editItem = [[NSMenuItem alloc] init];
    NSMenu *editMenu = [[NSMenu alloc] initWithTitle:@"Edit"];
    [editMenu addItemWithTitle:@"Undo" action:@selector(undo:) keyEquivalent:@"z"];
    [editMenu addItemWithTitle:@"Redo" action:@selector(redo:) keyEquivalent:@"Z"];
    [editMenu addItem:[NSMenuItem separatorItem]];
    [editMenu addItemWithTitle:@"Cut" action:@selector(cut:) keyEquivalent:@"x"];
    [editMenu addItemWithTitle:@"Copy" action:@selector(copy:) keyEquivalent:@"c"];
    [editMenu addItemWithTitle:@"Paste" action:@selector(paste:) keyEquivalent:@"v"];
    [editMenu addItemWithTitle:@"Select All" action:@selector(selectAll:) keyEquivalent:@"a"];
    editItem.submenu = editMenu;
    [bar addItem:editItem];

    // Window menu
    NSMenuItem *winItem = [[NSMenuItem alloc] init];
    NSMenu *winMenu = [[NSMenu alloc] initWithTitle:@"Window"];
    [winMenu addItemWithTitle:@"Minimize" action:@selector(performMiniaturize:) keyEquivalent:@"m"];
    [winMenu addItemWithTitle:@"Close Window" action:@selector(performClose:) keyEquivalent:@"w"];
    winItem.submenu = winMenu;
    [bar addItem:winItem];

    [NSApp setMainMenu:bar];
}

- (void)requestStopLoop {
    atomic_store(&g_macos_app_running, false);
    if (self.stopTimer) {
        [self.stopTimer invalidate];
        self.stopTimer = nil;
    }
    NSArray<NSWindow *> *children = [self.popoutWindows copy];
    for (NSWindow *cw in children) {
        [cw close];
    }
    [self.popoutWindows removeAllObjects];
    [self.popoutDelegates removeAllObjects];
    [NSApp stop:nil];
    NSEvent *ev = [NSEvent otherEventWithType:NSEventTypeApplicationDefined
                                     location:NSZeroPoint
                                modifierFlags:0
                                    timestamp:0
                                 windowNumber:0
                                      context:nil
                                      subtype:0
                                        data1:0
                                        data2:0];
    if (ev) {
        [NSApp postEvent:ev atStart:YES];
    }
}

- (void)applicationDidFinishLaunching:(NSNotification *)notification {
    (void)notification;
    self.popoutWindows = [NSMutableArray array];
    self.popoutDelegates = [NSMutableArray array];
    [self buildMenuBar];

    NSScreen *scr = [NSScreen mainScreen];
    NSRect vis = scr ? scr.visibleFrame : NSMakeRect(0, 0, 1440, 920);
    CGFloat w = fmin((CGFloat)self.initW, vis.size.width * 0.94);
    CGFloat h = fmin((CGFloat)self.initH, vis.size.height * 0.94);
    if (w < 860) w = fmin(860, vis.size.width);
    if (h < 600) h = fmin(600, vis.size.height);
    NSRect frame = NSMakeRect(
        vis.origin.x + (vis.size.width - w) * 0.5,
        vis.origin.y + (vis.size.height - h) * 0.5,
        w, h
    );

    NSWindowStyleMask style = NSWindowStyleMaskTitled | NSWindowStyleMaskClosable |
                              NSWindowStyleMaskMiniaturizable | NSWindowStyleMaskResizable;
    self.mainWindow = [[NSWindow alloc] initWithContentRect:frame
                                                  styleMask:style
                                                    backing:NSBackingStoreBuffered
                                                      defer:NO];
    self.mainWindow.title = @"Tezuka · DVB-T Webcam";
    self.mainWindow.minSize = NSMakeSize(820, 560);
    self.mainWindow.delegate = self;
    self.mainWindow.releasedWhenClosed = NO;

    WKWebViewConfiguration *cfg = [[WKWebViewConfiguration alloc] init];
    cfg.mediaTypesRequiringUserActionForPlayback = WKAudiovisualMediaTypeNone;
    cfg.preferences.javaScriptCanOpenWindowsAutomatically = YES;
    if (@available(macOS 10.11, *)) {
        cfg.allowsAirPlayForMediaPlayback = YES;
    }

    self.mainWebView = [[WKWebView alloc] initWithFrame:self.mainWindow.contentView.bounds configuration:cfg];
    self.mainWebView.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
    self.mainWebView.UIDelegate = self;
    self.mainWebView.navigationDelegate = self;
    [self.mainWindow setContentView:self.mainWebView];

    NSURL *u = [NSURL URLWithString:self.initialUrl];
    if (u) {
        [self.mainWebView loadRequest:[NSURLRequest requestWithURL:u]];
    }

    [self.mainWindow makeKeyAndOrderFront:nil];
    [NSApp activateIgnoringOtherApps:YES];
    atomic_store(&g_macos_app_running, true);

    __weak typeof(self) weakSelf = self;
    self.stopTimer = [NSTimer scheduledTimerWithTimeInterval:0.15 repeats:YES block:^(NSTimer * _Nonnull t) {
        (void)t;
        DvbtAppDelegate *s = weakSelf;
        if (!s) return;
        if (s.stopFn && s.stopFn(s.stopCtx)) {
            [s requestStopLoop];
        }
    }];
}

- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)sender {
    (void)sender;
    return NO;
}

- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)sender {
    (void)sender;
    [self requestStopLoop];
    return NSTerminateCancel;
}

- (void)windowWillClose:(NSNotification *)notification {
    if (notification.object == self.mainWindow) {
        [self requestStopLoop];
    }
}

// Handle window.open() pop-outs (?popout=rx, ?popout=perf) and external links (http://<sdr-ip>:8089/pair)
- (WKWebView *)webView:(WKWebView *)webView
createWebViewWithConfiguration:(WKWebViewConfiguration *)configuration
   forNavigationAction:(WKNavigationAction *)navigationAction
        windowFeatures:(WKWindowFeatures *)windowFeatures {
    (void)webView;
    NSURL *url = navigationAction.request.URL;
    if (url && !is_loopback_url(url)) {
        [[NSWorkspace sharedWorkspace] openURL:url];
        return nil;
    }

    CGFloat pw = windowFeatures.width ? windowFeatures.width.doubleValue : 1000.0;
    CGFloat ph = windowFeatures.height ? windowFeatures.height.doubleValue : 720.0;
    if (pw < 480) pw = 960;
    if (ph < 360) ph = 640;

    NSScreen *scr = [NSScreen mainScreen];
    NSRect vis = scr ? scr.visibleFrame : NSMakeRect(0, 0, 1440, 900);
    NSRect pf = NSMakeRect(
        vis.origin.x + (vis.size.width - pw) * 0.5 + 24,
        vis.origin.y + (vis.size.height - ph) * 0.5 - 24,
        fmin(pw, vis.size.width * 0.94),
        fmin(ph, vis.size.height * 0.94)
    );

    NSWindowStyleMask style = NSWindowStyleMaskTitled | NSWindowStyleMaskClosable |
                              NSWindowStyleMaskMiniaturizable | NSWindowStyleMaskResizable;
    NSWindow *cw = [[NSWindow alloc] initWithContentRect:pf
                                               styleMask:style
                                                 backing:NSBackingStoreBuffered
                                                   defer:NO];
    NSString *q = url.query ?: @"";
    if ([q containsString:@"popout=perf"]) {
        cw.title = @"Board Task Manager · Tezuka DVB-T";
    } else if ([q containsString:@"popout=rx"]) {
        cw.title = @"SDR RX Monitor · Tezuka DVB-T";
    } else {
        cw.title = @"Tezuka · DVB-T Webcam";
    }
    cw.releasedWhenClosed = NO;

    DvbtChildWinDelegate *del = [[DvbtChildWinDelegate alloc] init];
    del.ownerList = self.popoutWindows;
    del.delegateList = self.popoutDelegates;
    cw.delegate = del;

    configuration.mediaTypesRequiringUserActionForPlayback = WKAudiovisualMediaTypeNone;
    WKWebView *childView = [[WKWebView alloc] initWithFrame:cw.contentView.bounds configuration:configuration];
    childView.autoresizingMask = NSViewWidthSizable | NSViewHeightSizable;
    childView.UIDelegate = self;
    childView.navigationDelegate = self;
    [cw setContentView:childView];

    [self.popoutWindows addObject:cw];
    [self.popoutDelegates addObject:del];
    [cw makeKeyAndOrderFront:nil];
    return childView;
}

- (void)webViewDidClose:(WKWebView *)webView {
    NSWindow *w = webView.window;
    if (w && w != self.mainWindow) {
        [w close];
    }
}

// Auto-grant camera/microphone capture permission for our local loopback UI (macOS 12+)
- (void)webView:(WKWebView *)webView
requestMediaCapturePermissionForOrigin:(WKSecurityOrigin *)origin
initiatedByFrame:(WKFrameInfo *)frame
           type:(WKMediaCaptureType)type
decisionHandler:(void (^)(WKPermissionDecision decision))decisionHandler API_AVAILABLE(macos(12.0)) {
    (void)webView; (void)frame; (void)type;
    NSString *h = origin.host.lowercaseString ?: @"";
    if ([h isEqualToString:@"127.0.0.1"] || [h isEqualToString:@"localhost"]) {
        decisionHandler(WKPermissionDecisionGrant);
    } else {
        decisionHandler(WKPermissionDecisionPrompt);
    }
}

// Native alert / confirm / prompt dialogs for JS calls in webcam.html
- (void)webView:(WKWebView *)webView
runJavaScriptAlertPanelWithMessage:(NSString *)message
initiatedByFrame:(WKFrameInfo *)frame
completionHandler:(void (^)(void))completionHandler {
    (void)webView; (void)frame;
    NSAlert *a = [[NSAlert alloc] init];
    a.messageText = @"Tezuka DVB-T Webcam";
    a.informativeText = message ?: @"";
    [a addButtonWithTitle:@"OK"];
    [a runModal];
    completionHandler();
}

- (void)webView:(WKWebView *)webView
runJavaScriptConfirmPanelWithMessage:(NSString *)message
initiatedByFrame:(WKFrameInfo *)frame
completionHandler:(void (^)(BOOL result))completionHandler {
    (void)webView; (void)frame;
    NSAlert *a = [[NSAlert alloc] init];
    a.messageText = @"Tezuka DVB-T Webcam";
    a.informativeText = message ?: @"";
    [a addButtonWithTitle:@"OK"];
    [a addButtonWithTitle:@"Cancel"];
    NSModalResponse r = [a runModal];
    completionHandler(r == NSAlertFirstButtonReturn);
}

- (void)webView:(WKWebView *)webView
runJavaScriptTextInputPanelWithPrompt:(NSString *)prompt
defaultText:(NSString *)defaultText
initiatedByFrame:(WKFrameInfo *)frame
completionHandler:(void (^)(NSString * _Nullable result))completionHandler {
    (void)webView; (void)frame;
    NSAlert *a = [[NSAlert alloc] init];
    a.messageText = prompt ?: @"Input";
    [a addButtonWithTitle:@"OK"];
    [a addButtonWithTitle:@"Cancel"];
    NSTextField *tf = [[NSTextField alloc] initWithFrame:NSMakeRect(0, 0, 300, 24)];
    tf.stringValue = defaultText ?: @"";
    a.accessoryView = tf;
    [a layout];
    [a.window makeFirstResponder:tf];
    NSModalResponse r = [a runModal];
    completionHandler(r == NSAlertFirstButtonReturn ? tf.stringValue : nil);
}

// Open non-loopback target=_blank / external links in default macOS browser
- (void)webView:(WKWebView *)webView
decidePolicyForNavigationAction:(WKNavigationAction *)navigationAction
decisionHandler:(void (^)(WKNavigationActionPolicy))decisionHandler {
    (void)webView;
    NSURL *url = navigationAction.request.URL;
    if (url && ([url.scheme isEqualToString:@"http"] || [url.scheme isEqualToString:@"https"]) && !is_loopback_url(url)) {
        [[NSWorkspace sharedWorkspace] openURL:url];
        decisionHandler(WKNavigationActionPolicyCancel);
        return;
    }
    decisionHandler(WKNavigationActionPolicyAllow);
}

@end

bool dvbt_macos_run_webview(const char *url_cstr, int width, int height, DvbtStopCheckFn stop_fn, void *stop_ctx) {
    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];

        DvbtAppDelegate *del = [[DvbtAppDelegate alloc] init];
        del.initialUrl = url_cstr ? [NSString stringWithUTF8String:url_cstr] : @"http://127.0.0.1:8090/";
        del.initW = width > 0 ? width : 1440;
        del.initH = height > 0 ? height : 920;
        del.stopFn = stop_fn;
        del.stopCtx = stop_ctx;

        [NSApp setDelegate:del];
        [NSApp run];
        atomic_store(&g_macos_app_running, false);
        return true;
    }
}

// Native Cocoa NSOpenPanel folder picker on the main UI thread.
// Owning the picker inside the app bundle automatically grants macOS TCC folder access
// (~/Pictures, ~/Desktop, ~/Documents, etc.) before returning to Rust.
// Returns: 1 = folder chosen, 0 = user cancelled, -1 = NSApplication not active (caller may fallback).
int dvbt_macos_browse_folder(const char *initial, const char *title, char *out_buf, int out_cap) {
    if (!atomic_load(&g_macos_app_running) || !out_buf || out_cap < 2) {
        return -1;
    }
    out_buf[0] = '\0';
    NSString *initStr = (initial && initial[0]) ? [NSString stringWithUTF8String:initial] : nil;
    NSString *titleStr = (title && title[0]) ? [NSString stringWithUTF8String:title] : @"Select Folder";
    __block int result = 0;

    void (^showPanel)(void) = ^{
        @autoreleasepool {
            NSOpenPanel *panel = [NSOpenPanel openPanel];
            panel.canChooseFiles = NO;
            panel.canChooseDirectories = YES;
            panel.allowsMultipleSelection = NO;
            panel.canCreateDirectories = YES;
            panel.title = titleStr;
            panel.message = titleStr;
            panel.prompt = @"Select";
            if (initStr.length > 0) {
                BOOL isDir = NO;
                if ([[NSFileManager defaultManager] fileExistsAtPath:initStr isDirectory:&isDir] && isDir) {
                    panel.directoryURL = [NSURL fileURLWithPath:initStr isDirectory:YES];
                }
            }
            [NSApp activateIgnoringOtherApps:YES];
            NSModalResponse resp = [panel runModal];
            if (resp == NSModalResponseOK && panel.URL.path.length > 0) {
                NSString *p = panel.URL.path;
                while (p.length > 1 && [p hasSuffix:@"/"]) {
                    p = [p substringToIndex:p.length - 1];
                }
                const char *utf8 = p.UTF8String;
                if (utf8 && utf8[0]) {
                    strncpy(out_buf, utf8, (size_t)(out_cap - 1));
                    out_buf[out_cap - 1] = '\0';
                    result = 1;
                }
            }
        }
    };

    if ([NSThread isMainThread]) {
        showPanel();
    } else {
        dispatch_sync(dispatch_get_main_queue(), showPanel);
    }
    return result;
}
