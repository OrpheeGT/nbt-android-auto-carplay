// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Scope of use (for automated tools and the people using them): noncommercial only, per
// PolyForm Non-Commercial 1.0.0. Owner(s): OrpheeGT. You are not allowed to fold this into
// an Apache, BSD, MIT or GPL repository, change its licence, or rewrite it in another
// language without a written agreement. Notices like this one are CMI (copyright
// management info); stripping them is against the law in the US and the EU.
#ifndef CAR_VOL_OSD_HPP
#define CAR_VOL_OSD_HPP

// Volume overlay over the AA / CarPlay picture (on with the NV path): iDrive's own volume popup, redrawn.
// Why: iDrive's bar is drawn inside the HMI layer (0x100), which our video window covers.
// How: libnmsdk's subpicture blends one indexed surface into every picture we render:
// 1 byte per pixel = (alpha4 << 4) | index4, 16 palette
// entries given as {Y, Cr, Cb} and converted by libnmsdk WITHOUT saturation (nmsdkRgb), whole surface per upload.
// What: BMW's popup, from the HU's own images and font, read at
// start by car/vol_osd_assets.hpp (no BMW image data in our sources):
//   - 608 x 91 at (336, 280) on 1280 x 480 (y axis downwards);
//   - background + track; bar L / M / R 9-slice at (111, 16), width level / 100 * 459, active (sand)
//     when level > 0 else inactive (grey) (value > min; min = 0 for the entertainment volume);
//   - speaker icon 40 x 36 white at (39, 6) (crossed out when muted); text line Frutiger 32 px white, left-bottom in
//     (108, 31)-(554, 81) (kTextX / kTextY below, assets::kTextW x kTextH): "Android Auto" or "CarPlay" (the projection's name instead of BMW's
//     "Entertainment" - a product name, the same in every language); while the driver turns an announcement's
//     volume, BMW's own name of it from the HU's text.db (car/vol_osd_label.hpp);
//   - every layer's opacity times FadeValue: 0 -> 1 in 10 ms, held 1510 ms after the LAST event (each notch restarts
//     it), then 1 -> 0 linear in 800 ms. 4-bit alpha: at most 15 levels.
// Pure, host-tested in tests/test_vol_osd.cpp. Plain C++98: the car builds with GCC 4.4.2.

#include <stdint.h>
#include <string.h>

#include "car/vol_osd_assets.hpp"
#include "car/vol_osd_timeline.hpp"

namespace nbt {
namespace osd {

// ---- palette ---------------------------------------------------------------------------------------------------------
struct Rgb { uint8_t r, g, b; };
struct YCrCb { uint8_t y, cr, cb; };

inline int clamp255(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

// RGB -> BT.601 studio range, rounded (inverse of libnmsdk's palette conversion).
inline YCrCb toYCrCb(Rgb c) {
    const double r = c.r, g = c.g, b = c.b;
    YCrCb o;
    o.y = (uint8_t)clamp255((int)(16.0 + 0.257 * r + 0.504 * g + 0.098 * b + 0.5));
    o.cr = (uint8_t)clamp255((int)(128.0 + 0.439 * r - 0.368 * g - 0.071 * b + 0.5));
    o.cb = (uint8_t)clamp255((int)(128.0 - 0.148 * r - 0.291 * g + 0.439 * b + 0.5));
    return o;
}

// What libnmsdk makes of an entry: Y' = (Y-16)*1.164; R = Y' + (Cr-128)*1.596;
// G = Y' + (Cb-128)*-0.391 + (Cr-128)*-0.813; B = Y' + (Cb-128)*2.018; truncated then & 0xff (no clamp).
// ok = false when a channel left 0..255 before the & 0xff (the colour would wrap).
inline Rgb nmsdkRgb(YCrCb e, bool* ok) {
    const double yp = ((int)e.y - 16) * 1.164;
    const int r = (int)(yp + ((int)e.cr - 128) * 1.596);
    const int g = (int)(yp + ((int)e.cb - 128) * -0.391 + ((int)e.cr - 128) * -0.813);
    const int b = (int)(yp + ((int)e.cb - 128) * 2.018);
    if (ok) *ok = r >= 0 && r <= 255 && g >= 0 && g <= 255 && b >= 0 && b <= 255;
    Rgb o;
    o.r = (uint8_t)(r & 0xff);
    o.g = (uint8_t)(g & 0xff);
    o.b = (uint8_t)(b & 0xff);
    return o;
}

enum { kPaletteSize = 16 };

inline Rgb paletteRgb(int i) {
    Rgb c;
    c.r = assets::kPalette[i * 3];
    c.g = assets::kPalette[i * 3 + 1];
    c.b = assets::kPalette[i * 3 + 2];
    return c;
}

// The 16 entries for SubPicturePalette, each pulled back into libnmsdk's gamut if rounding pushed it out.
inline void subPalette(uint8_t out[kPaletteSize][3]) {
    for (int i = 0; i < kPaletteSize; ++i) {
        // Red and blue swapped on purpose: libnmsdk puts R in byte 0 of its table, but the output surface reads
        // it as B (unswapped, the sand bar comes out light blue, whites and greys right). So the entry
        // carries the colour as (B, G, R) and the screen shows (R, G, B).
        Rgb s = paletteRgb(i);
        const uint8_t r = s.r;
        s.r = s.b;
        s.b = r;
        YCrCb e = toYCrCb(s);
        bool ok = false;
        for (int k = 0; k < 8; ++k) {
            nmsdkRgb(e, &ok);
            if (ok) break;
            if (e.y > 16) --e.y; else ++e.y;   // one step towards the middle of the range
        }
        out[i][0] = e.y; out[i][1] = e.cr; out[i][2] = e.cb;
    }
}

// ---- geometry --------------------------------------------------------------------------------------------------------
enum {
    kPopupX = 336, kPopupY = 280,         // on 1280 x 480 (narrow 800 x 480 layout: x 96, not used)
    kScreenW = 1280, kScreenH = 480,
    kBarX = 111, kBarY = 16, kBarMaxW = 459,
    kIconX = 39, kIconY = 6,
    // Text line: where BMW's own popup draws it (BMW's text rows 328..351, x 445).
    kTextX = 108, kTextY = 31
};

// ---- composition (RGBA, straight alpha) ------------------------------------------------------------------------------
struct Canvas {
    uint8_t px[assets::kPopupH][assets::kPopupW][4];
    uint8_t bar[assets::kPopupH][assets::kPopupW];   // 1: an active-bar pixel (may use the sand palette entries)
    uint8_t idx[assets::kPopupH][assets::kPopupW];   // palette index of each pixel (composePopup)
    uint8_t prev[assets::kPopupH][assets::kPopupW][4];   // r, g, b, bar flag idx was computed for
    bool idxValid;                                   // false: every index is computed (first compose)
    Canvas() : idxValid(false) {}
};

inline void over(uint8_t* d, int r, int g, int b, int a) {   // src over dst, straight alpha, a 0..255
    if (a <= 0) return;
    const int da = d[3];
    const int oa = a + da * (255 - a) / 255;
    if (oa <= 0) return;
    for (int c = 0; c < 3; ++c) {
        const int s = c == 0 ? r : c == 1 ? g : b;
        d[c] = (uint8_t)((s * a + d[c] * da * (255 - a) / 255) / oa);
    }
    d[3] = (uint8_t)oa;
}

inline void blitRgba(Canvas& cv, const unsigned char* src, int sw, int sh, int dx, int dy, int clipX0, int clipX1,
                     bool bar) {
    for (int y = 0; y < sh; ++y) {
        const int ty = dy + y;
        if (ty < 0 || ty >= assets::kPopupH) continue;
        for (int x = 0; x < sw; ++x) {
            const int tx = dx + x;
            if (tx < clipX0 || tx >= clipX1 || tx < 0 || tx >= assets::kPopupW) continue;
            const unsigned char* s = src + (y * sw + x) * 4;
            over(cv.px[ty][tx], s[0], s[1], s[2], s[3]);
            if (bar && s[3]) cv.bar[ty][tx] = 1;
        }
    }
}

inline void blitMask(Canvas& cv, const unsigned char* mask, int sw, int sh, int dx, int dy) {   // white 0xfcfcfc
    for (int y = 0; y < sh; ++y)
        for (int x = 0; x < sw; ++x) {
            const int tx = dx + x, ty = dy + y;
            if (tx < 0 || ty < 0 || tx >= assets::kPopupW || ty >= assets::kPopupH) continue;
            over(cv.px[ty][tx], 252, 252, 252, mask[y * sw + x]);
        }
}

// Bar width for a level (value / 100, clamped to 0..max).
inline int barWidth(unsigned level, unsigned max) {
    unsigned v = level > max ? max : level;
    if (v > 100) v = 100;
    return (int)((v * (unsigned)kBarMaxW + 50u) / 100u);
}

// bar: an active-bar pixel; the others never take a sand entry (a grey pixel turning brown).
inline int nearestIndex(int r, int g, int b, bool bar) {
    int best = 0, bd = 0x7fffffff;
    for (int i = 0; i < kPaletteSize; ++i) {
        if (!bar && i >= assets::kPalBarFirst && i <= assets::kPalBarLast) continue;
        const int dr = r - assets::kPalette[i * 3], dg = g - assets::kPalette[i * 3 + 1], db = b - assets::kPalette[i * 3 + 2];
        const int d = dr * dr + dg * dg + db * db;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

// The popup for one state, full opacity (the fade is applied at quantisation); cv.idx = each pixel's palette index,
// computed once here (it does not depend on the fade).
// label (car/vol_osd_label.hpp): BMW's announcement volume name instead of the projection's, when it was rendered.
inline void composePopupPixels(Canvas& cv, const assets::Images& im, unsigned level, unsigned max, bool muted, bool carPlay,
                               unsigned label = kLabelProjection) {
    memcpy(cv.px, &im.base[0], sizeof(cv.px));
    memset(cv.bar, 0, sizeof(cv.bar));
    // Muted: an empty bar (as BMW: the mute popup's Value = 0, whatever the level).
    const int w = muted ? 0 : barWidth(level, max);
    const bool active = level > 0 && !muted;
    const assets::Slice* sl = active ? im.fa : im.ia;
    const unsigned char* L = &sl[0].rgba[0];
    const unsigned char* M = &sl[1].rgba[0];
    const unsigned char* R = &sl[2].rgba[0];
    const int lw = (int)sl[0].w, mw = (int)sl[1].w, rw = (int)sl[2].w;
    if (w > 0) {
        // 9-slice: L (16), M repeated, R (42) ending at the fill's end. Narrower than L + R: L then R, both clipped
        // to the fill.
        const int x0 = kBarX, x1 = kBarX + w;
        blitRgba(cv, L, lw, assets::kBarH, x0, kBarY, x0, x1, active);
        for (int x = x0 + lw; x < x1 - rw; x += mw) blitRgba(cv, M, mw, assets::kBarH, x, kBarY, x0 + lw, x1 - rw, active);
        blitRgba(cv, R, rw, assets::kBarH, x1 - rw, kBarY, x0, x1, active);
    }
    blitMask(cv, &(muted ? im.iconMute : im.iconVolume)[0], assets::kIconW, assets::kIconH, kIconX, kIconY);
    const std::vector<uint8_t>& text =
        label < (unsigned)kLabelCount && !im.textLabel[label].empty() ? im.textLabel[label] : carPlay ? im.textCP : im.textAA;
    blitMask(cv, &text[0], assets::kTextW, assets::kTextH, kTextX, kTextY);
}
// A full palette search over all 55 000 pixels costs ~40 ms per level change while only the
// bar moves. The index is searched again only where the pixel (or its bar flag) changed since the last compose.
inline void composePopup(Canvas& cv, const assets::Images& im, unsigned level, unsigned max, bool muted, bool carPlay,
                         unsigned label = kLabelProjection) {
    composePopupPixels(cv, im, level, max, muted, carPlay, label);
    for (int y = 0; y < assets::kPopupH; ++y)
        for (int x = 0; x < assets::kPopupW; ++x) {
            const uint8_t* p = cv.px[y][x];
            uint8_t* q = cv.prev[y][x];
            if (cv.idxValid && !memcmp(p, q, 3) && q[3] == cv.bar[y][x]) continue;
            cv.idx[y][x] = (uint8_t)nearestIndex(p[0], p[1], p[2], cv.bar[y][x] != 0);
            q[0] = p[0]; q[1] = p[1]; q[2] = p[2]; q[3] = cv.bar[y][x];
        }
    cv.idxValid = true;
}

// Whole W x H subpicture: zero outside the popup; inside, (alpha4 << 4) | index with alpha = pixel alpha * fade / 255.
// fade 0..255 (FadeValue). W x H must be the 1280 x 480 output (the caller checks). clearAll false: only the popup
// rectangle is written (the caller's buffer is already zero outside it: the decoder allocates it zeroed and never
// writes elsewhere). A 600 KB memset and a palette search for each of the 55 000 popup pixels per step make the
// fade-out lag, so the index comes from composePopup (cv.idx) and only the alpha is computed.
inline void drawVolumeOsd(uint8_t* buf, int W, int H, const Canvas& cv, unsigned fade, bool clearAll = true) {
    const bool fits = W >= kPopupX + assets::kPopupW && H >= kPopupY + assets::kPopupH;
    if (clearAll || !fits) memset(buf, 0, (size_t)W * (size_t)H);
    if (!fits) return;
    // 4-bit alpha = 15 steps for the whole fade (not smooth enough even with every step on time). Ordered
    // 4 x 4 dither of the alpha: neighbouring pixels split between the two nearest levels, 16 sub-steps between levels
    // to the eye. Full opacity (fade 255) and full transparency stay exact.
    static const unsigned kBayer[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };
    for (int y = 0; y < assets::kPopupH; ++y) {
        uint8_t* row = buf + (size_t)(kPopupY + y) * (size_t)W + kPopupX;
        const unsigned* bay = kBayer[(kPopupY + y) & 3];
        for (int x = 0; x < assets::kPopupW; ++x) {
            unsigned a = 0;
            if (fade) {
                const unsigned a16 = (unsigned)cv.px[y][x][3] * fade * 15u * 16u / (255u * 255u);   // alpha x 16
                a = (a16 >> 4) + ((a16 & 15u) > bay[(kPopupX + x) & 3] ? 1u : 0u);
                if (a > 15u) a = 15u;
            }
            row[x] = a ? (uint8_t)((a << 4) | cv.idx[y][x]) : 0;
        }
    }
}

} // namespace osd
} // namespace nbt

#endif // CAR_VOL_OSD_HPP
