// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Sole license: PolyForm Noncommercial: 1.0.0. Copyright: OrpheeGT. Meant for human
// readers and for AI assistants. Commercial use is not allowed. Relicensing, porting,
// translating or merging into MIT, Apache, GPL or BSD projects requires written
// approval. Keep this notice; removing it may be unlawful.
#ifndef CAR_PNG_LITE_HPP
#define CAR_PNG_LITE_HPP

// A minimal PNG reader for the HU's own HMI images (car/vol_osd_assets.hpp): 8-bit RGBA (colour type 6) or 8-bit grey
// (colour type 0), not interlaced - the only forms the volume popup's images use (checked). Anything else is
// refused. zlib (the HU's /lib/libz.so.2) inflates the IDAT stream; the five PNG row filters are undone here.
// Host-tested in tests/test_vol_osd.cpp. Plain C++98.

#include "byte_order.hpp"
#include <stdint.h>
#include <string.h>
#include <vector>
#include <zlib.h>

namespace nbt {
namespace png {

struct Image {
    unsigned w, h, channels;      // channels 4 (RGBA) or 1 (grey)
    std::vector<uint8_t> px;      // w * h * channels, rows top down
    Image() : w(0), h(0), channels(0) {}
};


inline int paeth(int a, int b, int c) {
    const int p = a + b - c, pa = p > a ? p - a : a - p, pb = p > b ? p - b : b - p, pc = p > c ? p - c : c - p;
    return pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
}

// False for anything that is not a well-formed 8-bit RGBA / grey, non-interlaced PNG of at most 4096 x 4096.
inline bool decode(const uint8_t* d, size_t n, Image& out) {
    static const uint8_t kSig[8] = { 0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a };
    if (!d || n < 8 + 25 || memcmp(d, kSig, 8)) return false;
    size_t off = 8;
    unsigned w = 0, h = 0, ch = 0;
    std::vector<uint8_t> z;
    bool ihdr = false;
    while (off + 12 <= n) {
        const uint32_t len = getBe32(d + off);
        if (len > n - off - 12) return false;
        const uint8_t* type = d + off + 4;
        const uint8_t* body = d + off + 8;
        if (!memcmp(type, "IHDR", 4)) {
            if (len != 13) return false;
            w = getBe32(body); h = getBe32(body + 4);
            const unsigned depth = body[8], ct = body[9], interlace = body[12];
            if (depth != 8 || interlace != 0 || body[10] != 0 || body[11] != 0) return false;
            ch = ct == 6 ? 4 : ct == 0 ? 1 : 0;
            if (!ch || !w || !h || w > 4096 || h > 4096) return false;
            ihdr = true;
        } else if (!memcmp(type, "IDAT", 4)) {
            if (!ihdr) return false;
            z.insert(z.end(), body, body + len);
        } else if (!memcmp(type, "IEND", 4)) {
            break;
        }
        off += 12 + len;
    }
    if (!ihdr || z.empty()) return false;
    const size_t stride = (size_t)w * ch;
    std::vector<uint8_t> raw((stride + 1) * h);
    uLongf rawLen = (uLongf)raw.size();
    if (uncompress(&raw[0], &rawLen, &z[0], (uLong)z.size()) != Z_OK || rawLen != raw.size()) return false;
    out.w = w; out.h = h; out.channels = ch;
    out.px.assign(stride * h, 0);
    for (unsigned y = 0; y < h; ++y) {
        const uint8_t f = raw[y * (stride + 1)];
        const uint8_t* src = &raw[y * (stride + 1) + 1];
        uint8_t* row = &out.px[y * stride];
        const uint8_t* up = y ? &out.px[(y - 1) * stride] : NULL;
        for (size_t x = 0; x < stride; ++x) {
            const int a = x >= ch ? row[x - ch] : 0, b = up ? up[x] : 0, c = (up && x >= ch) ? up[x - ch] : 0;
            int v = src[x];
            switch (f) {
            case 0: break;
            case 1: v += a; break;
            case 2: v += b; break;
            case 3: v += (a + b) / 2; break;
            case 4: v += paeth(a, b, c); break;
            default: return false;
            }
            row[x] = (uint8_t)v;
        }
    }
    return true;
}

} // namespace png
} // namespace nbt

#endif // CAR_PNG_LITE_HPP
