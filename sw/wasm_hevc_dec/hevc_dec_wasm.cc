/*
 * Minimal WebAssembly wrapper around libde265 (LGPLv3) for real-time
 * client-side H.265/HEVC decoding in browsers lacking native HEVC MSE.
 */
#include "libde265/de265.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define WASM_EXPORT(name) __attribute__((export_name(#name)))

struct HevcDecState {
  de265_decoder_context* dec;
  uint8_t* in_buf;
  uint32_t in_cap;
  uint8_t* rgba_buf;
  uint32_t rgba_cap;

  const de265_image* cur_img;
  int width;
  int height;
  int y_stride;
  int uv_stride;
  const uint8_t* y_ptr;
  const uint8_t* u_ptr;
  const uint8_t* v_ptr;
  int64_t pts;
  int last_err;
};

static inline uint8_t clamp_u8(int v) {
  return (v < 0) ? 0 : (v > 255 ? 255 : (uint8_t)v);
}

extern "C" {

WASM_EXPORT(dec_create)
HevcDecState* dec_create(void) {
  HevcDecState* s = (HevcDecState*)calloc(1, sizeof(HevcDecState));
  if (!s) return nullptr;
  s->dec = de265_new_decoder();
  if (!s->dec) { free(s); return nullptr; }
  de265_set_parameter_bool(s->dec, DE265_DECODER_PARAM_BOOL_SEI_CHECK_HASH, 0);
  de265_set_parameter_bool(s->dec, DE265_DECODER_PARAM_SUPPRESS_FAULTY_PICTURES, 1);
  s->in_cap = 2 * 1024 * 1024; /* 2 MB Annex-B staging buffer */
  s->in_buf = (uint8_t*)malloc(s->in_cap);
  if (!s->in_buf) {
    de265_free_decoder(s->dec);
    free(s);
    return nullptr;
  }
  return s;
}

WASM_EXPORT(dec_destroy)
void dec_destroy(HevcDecState* s) {
  if (!s) return;
  if (s->dec) de265_free_decoder(s->dec);
  free(s->in_buf);
  free(s->rgba_buf);
  free(s);
}

WASM_EXPORT(dec_reset)
void dec_reset(HevcDecState* s) {
  if (!s || !s->dec) return;
  de265_reset(s->dec);
  s->cur_img = nullptr;
  s->y_ptr = s->u_ptr = s->v_ptr = nullptr;
  s->width = s->height = 0;
  s->last_err = 0;
}

WASM_EXPORT(dec_get_in_ptr)
uint8_t* dec_get_in_ptr(HevcDecState* s) {
  return s ? s->in_buf : nullptr;
}

WASM_EXPORT(dec_get_in_cap)
uint32_t dec_get_in_cap(HevcDecState* s) {
  return s ? s->in_cap : 0;
}

WASM_EXPORT(dec_push_data)
int dec_push_data(HevcDecState* s, uint32_t len, uint32_t pts_lo, uint32_t pts_hi) {
  if (!s || !s->dec || len > s->in_cap) return -1;
  int64_t pts = ((int64_t)pts_hi << 32) | (int64_t)pts_lo;
  de265_error err = de265_push_data(s->dec, s->in_buf, (int)len, (de265_PTS)pts, nullptr);
  s->last_err = (int)err;
  return (err == DE265_OK) ? 0 : -(int)err;
}

WASM_EXPORT(dec_push_nal)
int dec_push_nal(HevcDecState* s, uint32_t len, uint32_t pts_lo, uint32_t pts_hi) {
  if (!s || !s->dec || len > s->in_cap) return -1;
  int64_t pts = ((int64_t)pts_hi << 32) | (int64_t)pts_lo;
  de265_error err = de265_push_NAL(s->dec, s->in_buf, (int)len, (de265_PTS)pts, nullptr);
  s->last_err = (int)err;
  return (err == DE265_OK) ? 0 : -(int)err;
}

WASM_EXPORT(dec_flush)
int dec_flush(HevcDecState* s) {
  if (!s || !s->dec) return -1;
  de265_error err = de265_flush_data(s->dec);
  s->last_err = (int)err;
  return (err == DE265_OK) ? 0 : -(int)err;
}

/* Decode until one picture is ready (returns 1), need more input (returns 0),
 * or fatal error (returns < 0). */
WASM_EXPORT(dec_step)
int dec_step(HevcDecState* s) {
  if (!s || !s->dec) return -1;

  for (int guard = 0; guard < 128; guard++) {
    const de265_image* img = de265_get_next_picture(s->dec);
    if (img) {
      s->cur_img = img;
      s->width = de265_get_image_width(img, 0);
      s->height = de265_get_image_height(img, 0);
      int ys = 0, us = 0, vs = 0;
      s->y_ptr = de265_get_image_plane(img, 0, &ys);
      s->u_ptr = de265_get_image_plane(img, 1, &us);
      s->v_ptr = de265_get_image_plane(img, 2, &vs);
      s->y_stride = ys;
      s->uv_stride = us;
      s->pts = (int64_t)de265_get_image_PTS(img);
      return 1;
    }

    int more = 1;
    de265_error err = de265_decode(s->dec, &more);
    s->last_err = (int)err;
    if (err == DE265_ERROR_WAITING_FOR_INPUT_DATA) return 0;
    if (err == DE265_ERROR_IMAGE_BUFFER_FULL) {
      /* Drain next picture on next iteration */
      continue;
    }
    if (!de265_isOK(err)) {
      /* Non-fatal stream corruption recovery: keep stepping if more==1 */
      if (!more) return 0;
    }
    if (!more) {
      img = de265_get_next_picture(s->dec);
      if (img) {
        s->cur_img = img;
        s->width = de265_get_image_width(img, 0);
        s->height = de265_get_image_height(img, 0);
        int ys = 0, us = 0, vs = 0;
        s->y_ptr = de265_get_image_plane(img, 0, &ys);
        s->u_ptr = de265_get_image_plane(img, 1, &us);
        s->v_ptr = de265_get_image_plane(img, 2, &vs);
        s->y_stride = ys;
        s->uv_stride = us;
        s->pts = (int64_t)de265_get_image_PTS(img);
        return 1;
      }
      return 0;
    }
  }
  return 0;
}

WASM_EXPORT(dec_get_width)      int dec_get_width(HevcDecState* s)      { return s ? s->width : 0; }
WASM_EXPORT(dec_get_height)     int dec_get_height(HevcDecState* s)     { return s ? s->height : 0; }
WASM_EXPORT(dec_get_y_ptr)      const uint8_t* dec_get_y_ptr(HevcDecState* s)  { return s ? s->y_ptr : nullptr; }
WASM_EXPORT(dec_get_u_ptr)      const uint8_t* dec_get_u_ptr(HevcDecState* s)  { return s ? s->u_ptr : nullptr; }
WASM_EXPORT(dec_get_v_ptr)      const uint8_t* dec_get_v_ptr(HevcDecState* s)  { return s ? s->v_ptr : nullptr; }
WASM_EXPORT(dec_get_y_stride)   int dec_get_y_stride(HevcDecState* s)   { return s ? s->y_stride : 0; }
WASM_EXPORT(dec_get_uv_stride)  int dec_get_uv_stride(HevcDecState* s)  { return s ? s->uv_stride : 0; }
WASM_EXPORT(dec_get_pts_lo)     uint32_t dec_get_pts_lo(HevcDecState* s){ return s ? (uint32_t)(s->pts & 0xFFFFFFFFu) : 0; }
WASM_EXPORT(dec_get_pts_hi)     uint32_t dec_get_pts_hi(HevcDecState* s){ return s ? (uint32_t)((uint64_t)s->pts >> 32) : 0; }
WASM_EXPORT(dec_get_last_err)   int dec_get_last_err(HevcDecState* s)   { return s ? s->last_err : 0; }

/* Fast BT.709 limited-range YUV420p -> RGBA fallback for non-WebGL 2D canvas */
WASM_EXPORT(dec_to_rgba)
uint8_t* dec_to_rgba(HevcDecState* s) {
  if (!s || !s->y_ptr || !s->u_ptr || !s->v_ptr || s->width <= 0 || s->height <= 0) return nullptr;
  uint32_t need = (uint32_t)s->width * (uint32_t)s->height * 4u;
  if (s->rgba_cap < need) {
    uint8_t* nb = (uint8_t*)realloc(s->rgba_buf, need);
    if (!nb) return nullptr;
    s->rgba_buf = nb;
    s->rgba_cap = need;
  }
  const int w = s->width;
  const int h = s->height;
  const int ys = s->y_stride;
  const int uvs = s->uv_stride;
  const uint8_t* yp = s->y_ptr;
  const uint8_t* up = s->u_ptr;
  const uint8_t* vp = s->v_ptr;
  uint8_t* dst = s->rgba_buf;

  for (int y = 0; y < h; y++) {
    const uint8_t* yr = yp + y * ys;
    const uint8_t* ur = up + (y >> 1) * uvs;
    const uint8_t* vr = vp + (y >> 1) * uvs;
    uint8_t* dr = dst + y * w * 4;
    for (int x = 0; x < w; x++) {
      int c = (int)yr[x] - 16;
      int d = (int)ur[x >> 1] - 128;
      int e = (int)vr[x >> 1] - 128;
      int c298 = 298 * c;
      dr[0] = clamp_u8((c298 + 459 * e + 128) >> 8);
      dr[1] = clamp_u8((c298 - 55 * d - 136 * e + 128) >> 8);
      dr[2] = clamp_u8((c298 + 541 * d + 128) >> 8);
      dr[3] = 255;
      dr += 4;
    }
  }
  return s->rgba_buf;
}

} /* extern "C" */
