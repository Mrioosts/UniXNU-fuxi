// SPDX-License-Identifier: BSD-2-Clause-Patent
// Solid-color pixel buffer fill helpers for Fuxi Phase 1 mock camera HAL:
//   - Front camera (PortTypeFront): pure white (unmistakable live preview)
//   - Rear camera  (PortTypeBack):  pure black
// Kept pure C so host ASan+UBSan tests (package/tests/camera_fill_host.c) can verify every pixel format.
#ifndef FUXI_CAMERA_FILL_H
#define FUXI_CAMERA_FILL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    FUXI_PIXFMT_420F = 0x34323066u, /* '420f' kCVPixelFormatType_420YpCbCr8BiPlanarFullRange */
    FUXI_PIXFMT_420V = 0x34323076u, /* '420v' kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange */
    FUXI_PIXFMT_BGRA = 0x42475241u, /* 'BGRA' kCVPixelFormatType_32BGRA */
};

static inline uint8_t fuxi_camera_luma_for_role(uint32_t pixfmt, int is_front) {
    if (pixfmt == FUXI_PIXFMT_420V) {
        return is_front ? 235u : 16u; /* BT.709 / video-range white vs black */
    }
    return is_front ? 255u : 0u;      /* full-range white vs black */
}

static inline void fuxi_camera_fill_nv12(uint8_t *y_plane, size_t y_stride,
                                         uint8_t *uv_plane, size_t uv_stride,
                                         uint32_t width, uint32_t height,
                                         uint32_t pixfmt, int is_front) {
    const uint8_t y_val = fuxi_camera_luma_for_role(pixfmt, is_front);
    const uint8_t uv_val = 128u; /* neutral chroma (zero saturation) */
    if (y_plane && y_stride >= width) {
        for (uint32_t row = 0; row < height; ++row) {
            memset(y_plane + (size_t)row * y_stride, y_val, width);
        }
    }
    const uint32_t uv_h = (height + 1u) / 2u;
    const uint32_t uv_w = (width + 1u) & ~1u;
    if (uv_plane && uv_stride >= uv_w) {
        for (uint32_t row = 0; row < uv_h; ++row) {
            memset(uv_plane + (size_t)row * uv_stride, uv_val, uv_w);
        }
    }
}

static inline void fuxi_camera_fill_bgra(uint8_t *base, size_t stride,
                                         uint32_t width, uint32_t height,
                                         int is_front) {
    const uint32_t px = is_front ? 0xFFFFFFFFu : 0xFF000000u; /* B,G,R,A in little-endian */
    if (!base || stride < (size_t)width * 4u) return;
    for (uint32_t row = 0; row < height; ++row) {
        uint32_t *dst = (uint32_t *)(base + (size_t)row * stride);
        for (uint32_t col = 0; col < width; ++col) {
            dst[col] = px;
        }
    }
}

#endif /* FUXI_CAMERA_FILL_H */
