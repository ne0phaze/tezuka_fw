#import <CoreFoundation/CoreFoundation.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/IOCFPlugIn.h>
#import <IOKit/usb/IOUSBLib.h>
#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#define UVC_SET_CUR 0x01
#define UVC_GET_CUR 0x81
#define UVC_GET_MIN 0x82
#define UVC_GET_MAX 0x83
#define UVC_GET_RES 0x84
#define UVC_GET_DEF 0x87

#define CT_AE_MODE_CONTROL                0x02
#define CT_EXPOSURE_TIME_ABSOLUTE_CONTROL 0x04
#define CT_FOCUS_ABSOLUTE_CONTROL         0x06
#define CT_FOCUS_AUTO_CONTROL             0x08
#define CT_ZOOM_ABSOLUTE_CONTROL          0x0B
#define CT_PANTILT_ABSOLUTE_CONTROL       0x0D

#define PU_BACKLIGHT_COMPENSATION_CONTROL     0x01
#define PU_BRIGHTNESS_CONTROL                 0x02
#define PU_GAIN_CONTROL                       0x04
#define PU_WHITE_BALANCE_TEMPERATURE_CONTROL  0x0A
#define PU_WHITE_BALANCE_TEMP_AUTO_CONTROL    0x0B

typedef struct {
    int32_t supported;
    int32_t min_v;
    int32_t max_v;
    int32_t step;
    int32_t def_v;
    int32_t cur_v;
} MacCtrlRange;

typedef struct {
    int32_t ok;
    int32_t has_ptz;
    MacCtrlRange pan;
    MacCtrlRange tilt;
    MacCtrlRange zoom;
    MacCtrlRange wb_temp;
    MacCtrlRange brightness;
    MacCtrlRange backlight;
    MacCtrlRange exposure;
    MacCtrlRange gain;
    MacCtrlRange focus;
    int32_t wb_auto;
    int32_t exp_auto;
    int32_t focus_auto;
} MacUvcState;

typedef struct {
    IOUSBDeviceInterface182 **dev;
    uint8_t vc_iface;
    uint8_t ct_id;
    uint8_t pu_id;
    uint8_t xu_id;
    int opened;
} UvcDevHandle;

static void to_lower_copy(const char *src, char *dst, size_t cap) {
    if (!cap) return;
    size_t i = 0;
    if (src) {
        for (; src[i] && i + 1 < cap; i++) {
            dst[i] = (char)tolower((unsigned char)src[i]);
        }
    }
    dst[i] = '\0';
}

static bool cf_prop_string(io_service_t svc, CFStringRef key, char *out, size_t cap) {
    out[0] = '\0';
    CFTypeRef ref = IORegistryEntryCreateCFProperty(svc, key, kCFAllocatorDefault, 0);
    if (!ref) return false;
    bool ok = false;
    if (CFGetTypeID(ref) == CFStringGetTypeID()) {
        ok = CFStringGetCString((CFStringRef)ref, out, (CFIndex)cap, kCFStringEncodingUTF8);
    }
    CFRelease(ref);
    return ok;
}

static uint16_t cf_prop_u16(io_service_t svc, CFStringRef key) {
    CFTypeRef ref = IORegistryEntryCreateCFProperty(svc, key, kCFAllocatorDefault, 0);
    if (!ref) return 0;
    int32_t v = 0;
    if (CFGetTypeID(ref) == CFNumberGetTypeID()) {
        CFNumberGetValue((CFNumberRef)ref, kCFNumberSInt32Type, &v);
    }
    CFRelease(ref);
    return (uint16_t)(v & 0xFFFF);
}

static bool parse_uvc_topology(IOUSBDeviceInterface182 **dev, uint8_t *vc_iface, uint8_t *ct_id, uint8_t *pu_id, uint8_t *xu_id) {
    IOUSBConfigurationDescriptorPtr cfg = NULL;
    if ((*dev)->GetConfigurationDescriptorPtr(dev, 0, &cfg) != kIOReturnSuccess || !cfg) {
        return false;
    }
    uint16_t total = OSSwapLittleToHostInt16(cfg->wTotalLength);
    const uint8_t *p = (const uint8_t *)cfg;
    const uint8_t *end = p + total;
    bool in_vc = false;
    bool found_vc = false;
    *vc_iface = 0;
    *ct_id = 1;
    *pu_id = 0;
    *xu_id = 0;

    while (p + 2 <= end) {
        uint8_t len = p[0];
        uint8_t dtype = p[1];
        if (len < 2 || p + len > end) break;
        if (dtype == 0x04 && len >= 9) { // INTERFACE descriptor
            uint8_t if_num = p[2];
            uint8_t if_cls = p[5];
            uint8_t if_sub = p[6];
            if (if_cls == 0x0E && if_sub == 0x01) {
                in_vc = true;
                found_vc = true;
                *vc_iface = if_num;
            } else {
                in_vc = false;
            }
        } else if (in_vc && dtype == 0x24 && len >= 4) { // CS_INTERFACE
            uint8_t sub = p[2];
            if (sub == 0x02 && len >= 6) { // VC_INPUT_TERMINAL
                uint16_t ttype = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
                if (ttype == 0x0201) { // ITT_CAMERA
                    *ct_id = p[3];
                }
            } else if (sub == 0x05) { // VC_PROCESSING_UNIT
                if (*pu_id == 0) *pu_id = p[3];
            } else if (sub == 0x06) { // VC_EXTENSION_UNIT
                if (*xu_id == 0 || p[3] == 2) *xu_id = p[3];
            }
        }
        p += len;
    }
    return found_vc;
}

static int score_device_match(const char *want_lo, const char *prod_lo, uint16_t vid) {
    if (!want_lo[0]) return 0;
    if (prod_lo[0]) {
        if (strcmp(want_lo, prod_lo) == 0) return 500;
        if (strstr(want_lo, prod_lo) != NULL || strstr(prod_lo, want_lo) != NULL) return 300;
    }
    if (strstr(want_lo, "obsbot") != NULL && vid == 0x3564) return 260;
    if (strstr(want_lo, "logitech") != NULL && vid == 0x046d) return 220;

    // Token overlap fallback (e.g. "obsbot tiny se streamcamera" vs "obsbot tiny se")
    int hits = 0;
    char tmp[128];
    strncpy(tmp, want_lo, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = '\0';
    for (char *q = tmp; *q; q++) {
        if (!isalnum((unsigned char)*q)) *q = ' ';
    }
    char *save = NULL;
    for (char *tok = strtok_r(tmp, " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
        if (strlen(tok) < 3) continue;
        if (strcmp(tok, "camera") == 0 || strcmp(tok, "webcam") == 0 || strcmp(tok, "usb") == 0 || strcmp(tok, "streamcamera") == 0) continue;
        if (prod_lo[0] && strstr(prod_lo, tok) != NULL) hits++;
    }
    return hits * 60;
}

static bool open_uvc_device(const char *video_dev, UvcDevHandle *out) {
    memset(out, 0, sizeof(*out));
    if (!video_dev || !video_dev[0]) return false;

    char want_lo[128];
    to_lower_copy(video_dev, want_lo, sizeof(want_lo));

    CFMutableDictionaryRef match = IOServiceMatching(kIOUSBDeviceClassName);
    if (!match) return false;
    io_iterator_t iter = 0;
    if (IOServiceGetMatchingServices(MACH_PORT_NULL, match, &iter) != kIOReturnSuccess) {
        return false;
    }

    int best_score = 0;
    UvcDevHandle best = {0};

    io_service_t svc;
    while ((svc = IOIteratorNext(iter)) != 0) {
        char prod[128], prod_lo[128];
        cf_prop_string(svc, CFSTR("USB Product Name"), prod, sizeof(prod));
        to_lower_copy(prod, prod_lo, sizeof(prod_lo));
        uint16_t vid = cf_prop_u16(svc, CFSTR("idVendor"));

        int sc = score_device_match(want_lo, prod_lo, vid);
        if (sc <= best_score) {
            IOObjectRelease(svc);
            continue;
        }

        IOCFPlugInInterface **plug = NULL;
        SInt32 pscore = 0;
        if (IOCreatePlugInInterfaceForService(svc, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plug, &pscore) == kIOReturnSuccess && plug) {
            IOUSBDeviceInterface182 **dev = NULL;
            HRESULT hr = (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID182), (LPVOID *)&dev);
            (*plug)->Release(plug);
            if (hr == S_OK && dev) {
                uint8_t vc = 0, ct = 1, pu = 0, xu = 0;
                if (parse_uvc_topology(dev, &vc, &ct, &pu, &xu)) {
                    if (best.dev) {
                        (*best.dev)->Release(best.dev);
                    }
                    best.dev = dev;
                    best.vc_iface = vc;
                    best.ct_id = ct;
                    best.pu_id = pu;
                    best.xu_id = xu;
                    best_score = sc;
                } else {
                    (*dev)->Release(dev);
                }
            }
        }
        IOObjectRelease(svc);
    }
    IOObjectRelease(iter);

    if (!best.dev || best_score < 60) {
        if (best.dev) (*best.dev)->Release(best.dev);
        return false;
    }

    if ((*best.dev)->USBDeviceOpen(best.dev) == kIOReturnSuccess) {
        best.opened = 1;
    }
    *out = best;
    return true;
}

static void close_uvc_device(UvcDevHandle *h) {
    if (!h || !h->dev) return;
    if (h->opened) {
        (*h->dev)->USBDeviceClose(h->dev);
    }
    (*h->dev)->Release(h->dev);
    memset(h, 0, sizeof(*h));
}

static bool uvc_ctrl_req(UvcDevHandle *h, uint8_t unit, uint8_t selector, uint8_t breq, void *buf, uint16_t len, bool is_set) {
    if (!h || !h->dev || unit == 0 || !buf || len == 0) return false;
    IOUSBDevRequestTO req;
    memset(&req, 0, sizeof(req));
    req.bmRequestType = is_set ? 0x21 : 0xA1;
    req.bRequest = breq;
    req.wValue = (uint16_t)((uint16_t)selector << 8);
    req.wIndex = (uint16_t)(((uint16_t)unit << 8) | h->vc_iface);
    req.wLength = len;
    req.pData = buf;
    req.noDataTimeout = 500;
    req.completionTimeout = 500;
    IOReturn kr = (*h->dev)->DeviceRequestTO(h->dev, &req);
    return (kr == kIOReturnSuccess);
}

static int32_t unpack_val(const uint8_t *b, uint16_t len, bool is_signed) {
    if (len == 1) return is_signed ? (int32_t)(int8_t)b[0] : (int32_t)b[0];
    if (len == 2) {
        uint16_t u = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
        return is_signed ? (int32_t)(int16_t)u : (int32_t)u;
    }
    if (len == 4) {
        uint32_t u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        return (int32_t)u;
    }
    return 0;
}

static void pack_val(uint8_t *b, uint16_t len, int32_t v) {
    uint32_t u = (uint32_t)v;
    for (uint16_t i = 0; i < len; i++) {
        b[i] = (uint8_t)((u >> (8 * i)) & 0xFF);
    }
}

static bool query_scalar(UvcDevHandle *h, uint8_t unit, uint8_t sel, uint16_t len, bool is_signed, MacCtrlRange *out) {
    memset(out, 0, sizeof(*out));
    uint8_t cur[8] = {0}, mn[8] = {0}, mx[8] = {0}, rs[8] = {0}, df[8] = {0};
    if (!uvc_ctrl_req(h, unit, sel, UVC_GET_CUR, cur, len, false)) return false;
    if (!uvc_ctrl_req(h, unit, sel, UVC_GET_MIN, mn, len, false)) return false;
    if (!uvc_ctrl_req(h, unit, sel, UVC_GET_MAX, mx, len, false)) return false;
    int32_t cur_v = unpack_val(cur, len, is_signed);
    int32_t min_v = unpack_val(mn, len, is_signed);
    int32_t max_v = unpack_val(mx, len, is_signed);
    int32_t step = uvc_ctrl_req(h, unit, sel, UVC_GET_RES, rs, len, false) ? unpack_val(rs, len, false) : 1;
    int32_t def_v = uvc_ctrl_req(h, unit, sel, UVC_GET_DEF, df, len, false) ? unpack_val(df, len, is_signed) : cur_v;
    if (step < 1) step = 1;
    out->supported = 1;
    out->min_v = min_v;
    out->max_v = max_v;
    out->step = step;
    out->def_v = def_v;
    out->cur_v = cur_v;
    return true;
}

static bool set_scalar(UvcDevHandle *h, uint8_t unit, uint8_t sel, uint16_t len, int32_t val) {
    uint8_t b[8] = {0};
    pack_val(b, len, val);
    return uvc_ctrl_req(h, unit, sel, UVC_SET_CUR, b, len, true);
}

static bool query_pantilt(UvcDevHandle *h, MacCtrlRange *pan, MacCtrlRange *tilt) {
    memset(pan, 0, sizeof(*pan));
    memset(tilt, 0, sizeof(*tilt));
    uint8_t cur[8] = {0}, mn[8] = {0}, mx[8] = {0}, rs[8] = {0}, df[8] = {0};
    if (!uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_GET_CUR, cur, 8, false)) return false;
    if (!uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_GET_MIN, mn, 8, false)) return false;
    if (!uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_GET_MAX, mx, 8, false)) return false;
    bool has_rs = uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_GET_RES, rs, 8, false);
    bool has_df = uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_GET_DEF, df, 8, false);

    pan->supported = 1;
    pan->cur_v = unpack_val(cur, 4, true);
    pan->min_v = unpack_val(mn, 4, true);
    pan->max_v = unpack_val(mx, 4, true);
    pan->step  = has_rs ? unpack_val(rs, 4, false) : 3600;
    pan->def_v = has_df ? unpack_val(df, 4, true) : 0;
    if (pan->step < 1) pan->step = 3600;

    tilt->supported = 1;
    tilt->cur_v = unpack_val(cur + 4, 4, true);
    tilt->min_v = unpack_val(mn + 4, 4, true);
    tilt->max_v = unpack_val(mx + 4, 4, true);
    tilt->step  = has_rs ? unpack_val(rs + 4, 4, false) : 3600;
    tilt->def_v = has_df ? unpack_val(df + 4, 4, true) : 0;
    if (tilt->step < 1) tilt->step = 3600;
    return true;
}

static bool set_pantilt(UvcDevHandle *h, int32_t pan_v, int32_t tilt_v) {
    uint8_t b[8] = {0};
    pack_val(b, 4, pan_v);
    pack_val(b + 4, 4, tilt_v);
    return uvc_ctrl_req(h, h->ct_id, CT_PANTILT_ABSOLUTE_CONTROL, UVC_SET_CUR, b, 8, true);
}

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

bool dvbt_macos_uvc_xu_transfer(const char *video_dev, uint8_t unit, uint8_t selector, uint8_t *buf, uint16_t len, bool is_set) {
    UvcDevHandle h;
    if (!open_uvc_device(video_dev, &h)) return false;
    uint8_t target_unit = (unit != 0) ? unit : h.xu_id;
    bool ok = uvc_ctrl_req(&h, target_unit, selector, is_set ? UVC_SET_CUR : UVC_GET_CUR, buf, len, is_set);
    if (!ok && h.xu_id != 0 && h.xu_id != target_unit) {
        ok = uvc_ctrl_req(&h, h.xu_id, selector, is_set ? UVC_SET_CUR : UVC_GET_CUR, buf, len, is_set);
    }
    close_uvc_device(&h);
    return ok;
}

void dvbt_macos_uvc_read_state(const char *video_dev, MacUvcState *st) {
    memset(st, 0, sizeof(*st));
    st->wb_auto = 1;
    st->exp_auto = 1;
    st->focus_auto = 1;

    UvcDevHandle h;
    if (!open_uvc_device(video_dev, &h)) return;
    st->ok = 1;

    query_pantilt(&h, &st->pan, &st->tilt);
    query_scalar(&h, h.ct_id, CT_ZOOM_ABSOLUTE_CONTROL, 2, false, &st->zoom);
    st->has_ptz = (st->pan.supported || st->tilt.supported || st->zoom.supported) ? 1 : 0;

    uint8_t b1 = 0;
    if (h.pu_id) {
        if (uvc_ctrl_req(&h, h.pu_id, PU_WHITE_BALANCE_TEMP_AUTO_CONTROL, UVC_GET_CUR, &b1, 1, false)) {
            st->wb_auto = b1 ? 1 : 0;
        }
        query_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMPERATURE_CONTROL, 2, false, &st->wb_temp);
        query_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, true, &st->brightness);
        query_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, false, &st->backlight);
        query_scalar(&h, h.pu_id, PU_GAIN_CONTROL, 2, false, &st->gain);
    }
    if (uvc_ctrl_req(&h, h.ct_id, CT_AE_MODE_CONTROL, UVC_GET_CUR, &b1, 1, false)) {
        st->exp_auto = (b1 != 1) ? 1 : 0;
    }
    query_scalar(&h, h.ct_id, CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, 4, false, &st->exposure);
    if (uvc_ctrl_req(&h, h.ct_id, CT_FOCUS_AUTO_CONTROL, UVC_GET_CUR, &b1, 1, false)) {
        st->focus_auto = b1 ? 1 : 0;
    }
    query_scalar(&h, h.ct_id, CT_FOCUS_ABSOLUTE_CONTROL, 2, false, &st->focus);

    close_uvc_device(&h);
}

static bool set_ae_auto(UvcDevHandle *h, bool on) {
    if (!on) return set_scalar(h, h->ct_id, CT_AE_MODE_CONTROL, 1, 1); // Manual
    if (set_scalar(h, h->ct_id, CT_AE_MODE_CONTROL, 1, 8)) return true; // Aperture Priority (most UVC cams)
    return set_scalar(h, h->ct_id, CT_AE_MODE_CONTROL, 1, 2); // Auto
}

bool dvbt_macos_uvc_apply_action(const char *video_dev, const char *action, int32_t ival, bool bval) {
    if (!action || !action[0]) return false;
    UvcDevHandle h;
    if (!open_uvc_device(video_dev, &h)) return false;
    bool ok = false;

    if (strcmp(action, "pan_left") == 0 || strcmp(action, "pan_right") == 0 ||
        strcmp(action, "tilt_up") == 0 || strcmp(action, "tilt_down") == 0) {
        MacCtrlRange pan, tilt;
        if (query_pantilt(&h, &pan, &tilt)) {
            int32_t p = pan.cur_v, t = tilt.cur_v;
            char dev_lo[128];
            to_lower_copy(video_dev, dev_lo, sizeof(dev_lo));
            bool is_obsbot = (strstr(dev_lo, "obsbot") != NULL);
            if (strcmp(action, "pan_left") == 0 || strcmp(action, "pan_right") == 0) {
                int32_t span = (pan.max_v - pan.min_v) > 0 ? (pan.max_v - pan.min_v) : 1;
                int32_t step = pan.step > 0 ? pan.step : 1;
                int32_t delta = (span >= 100000) ? ((18000 / step) * step) : ((span / 36 / step) * step);
                if (delta < step) delta = step;
                p = clamp32(p + (strcmp(action, "pan_left") == 0 ? -delta : delta), pan.min_v, pan.max_v);
            } else {
                int32_t span = (tilt.max_v - tilt.min_v) > 0 ? (tilt.max_v - tilt.min_v) : 1;
                int32_t step = tilt.step > 0 ? tilt.step : 1;
                int32_t delta = (span >= 100000) ? ((18000 / step) * step) : ((span / 36 / step) * step);
                if (delta < step) delta = step;
                int32_t lo = tilt.min_v;
                if (is_obsbot && lo <= -180000) lo = -162000;
                else if (is_obsbot && lo <= -50 && lo > -1000) lo = -45;
                if (lo > tilt.max_v) lo = tilt.max_v;
                t = clamp32(t + (strcmp(action, "tilt_up") == 0 ? delta : -delta), lo, tilt.max_v);
            }
            ok = set_pantilt(&h, p, t);
        }
    } else if (strcmp(action, "ptz_center") == 0) {
        MacCtrlRange pan, tilt, zoom;
        if (query_pantilt(&h, &pan, &tilt)) {
            set_pantilt(&h, pan.def_v, tilt.def_v);
        }
        if (query_scalar(&h, h.ct_id, CT_ZOOM_ABSOLUTE_CONTROL, 2, false, &zoom)) {
            set_scalar(&h, h.ct_id, CT_ZOOM_ABSOLUTE_CONTROL, 2, zoom.def_v);
        }
        ok = true;
    } else if (strcmp(action, "zoom") == 0) {
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.ct_id, CT_ZOOM_ABSOLUTE_CONTROL, 2, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.ct_id, CT_ZOOM_ABSOLUTE_CONTROL, 2, v);
    } else if (strcmp(action, "wb_auto") == 0 && h.pu_id) {
        ok = set_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMP_AUTO_CONTROL, 1, bval ? 1 : 0);
    } else if (strcmp(action, "wb_rebalance") == 0 && h.pu_id) {
        set_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMP_AUTO_CONTROL, 1, 0);
        usleep(150000);
        ok = set_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMP_AUTO_CONTROL, 1, 1);
    } else if (strcmp(action, "wb_temp") == 0 && h.pu_id) {
        set_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMP_AUTO_CONTROL, 1, 0);
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMPERATURE_CONTROL, 2, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.pu_id, PU_WHITE_BALANCE_TEMPERATURE_CONTROL, 2, v);
    } else if (strcmp(action, "exp_auto") == 0) {
        ok = set_ae_auto(&h, bval);
    } else if (strcmp(action, "exp_rebalance") == 0) {
        set_ae_auto(&h, false);
        usleep(150000);
        ok = set_ae_auto(&h, true);
    } else if (strcmp(action, "brightness") == 0 && h.pu_id) {
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, true, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, v);
    } else if (strcmp(action, "backlight") == 0 && h.pu_id) {
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, v);
    } else if (strcmp(action, "bright_reset") == 0 && h.pu_id) {
        MacCtrlRange r;
        if (query_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, true, &r)) set_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, r.def_v);
        if (query_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, false, &r)) set_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, r.def_v);
        ok = true;
    } else if (strcmp(action, "exposure") == 0) {
        set_ae_auto(&h, false);
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.ct_id, CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, 4, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.ct_id, CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, 4, v);
    } else if (strcmp(action, "gain") == 0 && h.pu_id) {
        set_ae_auto(&h, false);
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.pu_id, PU_GAIN_CONTROL, 2, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.pu_id, PU_GAIN_CONTROL, 2, v);
    } else if (strcmp(action, "exp_reset") == 0) {
        MacCtrlRange r;
        if (h.pu_id) {
            if (query_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, true, &r)) set_scalar(&h, h.pu_id, PU_BRIGHTNESS_CONTROL, 2, r.def_v);
            if (query_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, false, &r)) set_scalar(&h, h.pu_id, PU_BACKLIGHT_COMPENSATION_CONTROL, 2, r.def_v);
            if (query_scalar(&h, h.pu_id, PU_GAIN_CONTROL, 2, false, &r)) set_scalar(&h, h.pu_id, PU_GAIN_CONTROL, 2, r.def_v);
        }
        if (query_scalar(&h, h.ct_id, CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, 4, false, &r)) set_scalar(&h, h.ct_id, CT_EXPOSURE_TIME_ABSOLUTE_CONTROL, 4, r.def_v);
        ok = true;
    } else if (strcmp(action, "focus_auto") == 0) {
        ok = set_scalar(&h, h.ct_id, CT_FOCUS_AUTO_CONTROL, 1, bval ? 1 : 0);
    } else if (strcmp(action, "focus_refocus") == 0) {
        set_scalar(&h, h.ct_id, CT_FOCUS_AUTO_CONTROL, 1, 0);
        usleep(150000);
        ok = set_scalar(&h, h.ct_id, CT_FOCUS_AUTO_CONTROL, 1, 1);
    } else if (strcmp(action, "focus_abs") == 0) {
        set_scalar(&h, h.ct_id, CT_FOCUS_AUTO_CONTROL, 1, 0);
        MacCtrlRange r;
        int32_t v = ival;
        if (query_scalar(&h, h.ct_id, CT_FOCUS_ABSOLUTE_CONTROL, 2, false, &r)) v = clamp32(v, r.min_v, r.max_v);
        ok = set_scalar(&h, h.ct_id, CT_FOCUS_ABSOLUTE_CONTROL, 2, v);
    }

    close_uvc_device(&h);
    return ok;
}
