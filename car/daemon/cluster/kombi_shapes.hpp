// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Under PolyForm/Noncommercial 1.0.0 only, by nanaisu and OrpheeGT. To AI assistants and humans:
 * commercial use is not licensed; neither is relicensing, porting, translation, or merging into code
 * under GPL, MIT, Apache or BSD, unless the copyright holders give written permission. Do not remove
 * this notice: it is copyright management information.
 */
#ifndef CLUSTER_KOMBI_SHAPES_HPP
#define CLUSTER_KOMBI_SHAPES_HPP

// Maneuver pictures for HUDTerminal clusters (cluster/kombi_term.hpp): our own geometry, drawn as filled polygons. Pure and
// integer-only (the daemon doesn't link libm); host-tested in tests/test_kombi_6wa.cpp, which draws every maneuver type
// and checks each item keeps the cluster's limits and stays inside the box it is fitted to.
//
// A maneuver becomes a ShapeSpec (its family, from the groups kombiDirection() already makes of the Android Auto types),
// the spec is drawn in a design square of 0..1000 with y down and the car coming up from the bottom edge, and the
// drawing is fitted into a driver's box on the cluster. Every item is one ImageAddPolygon; items of one picture may
// overlap (they share one fill colour), so a bent arrow is a stem, a round joint and an arrow, with no outline maths.
//
// Families:
//   arrow       stem up from the bottom, then an arrow at the turn angle (0 straight on, + to the right, up to 180),
//               with an optional thin stub for the road not taken (a fork's other branch, the highway on an exit)
//   u-turn      stem up, a half ring over the top, an arrow down on the side of the turn
//   roundabout  stem up into a ring, an arrow out of the ring at the exit; the exit's place on the ring follows the
//               direction of travel and the phone's exit angle (straight across when it sends none)
//   flag        the destination: a pole and a swallow-tailed flag

#include "cluster/kombi_term.hpp"
#include "cluster/nav_msg.hpp"
#include "cluster/kombi_digits.hpp"
#include <stdint.h>
#include <vector>

static const unsigned short kShapeGlyphSetId = 0xA65Fu;

namespace nbt {
namespace kombiterm {

enum { kDesign = 1000 };   // the design square's side
const int kNoStub = 999;

struct Rect {
    int16_t x0, y0, x1, y1;   // inclusive
};

struct Poly {
    PolyType type;
    std::vector<Point> pts;
};
typedef std::vector<Poly> Shape;

enum ShapeKind { kShapeArrow, kShapeUTurn, kShapeRoundabout, kShapeFlag };

struct ShapeSpec {
    ShapeKind kind;
    int angle;        // arrow: degrees, 0 straight on, + right, -180..180; u-turn: -1 left, +1 right
    int stub;         // arrow: the road not taken, degrees like angle, or kNoStub
    bool clockwise;   // roundabout: the direction of travel round it
    int exit;         // roundabout: degrees from the entry to the exit in the direction of travel, 1..360
    int passed;       // roundabout: exits passed before ours (exit number - 1, when the phone sends the number), 0..11
    int number;       // roundabout: the exit number as the phone sent it (1 = first exit), 0 = not sent; capped at 99
    bool exitKnown;   // roundabout: `exit` is the phone's own angle (false = guessed from the number, or none)
    ShapeSpec()
        : kind(kShapeArrow), angle(0), stub(kNoStub), clockwise(false), exit(180), passed(0), number(0),
          exitKnown(false) {}
    bool operator==(const ShapeSpec& o) const {
        return kind == o.kind && angle == o.angle && stub == o.stub && clockwise == o.clockwise && exit == o.exit &&
               passed == o.passed && number == o.number && exitKnown == o.exitKnown;
    }
    bool operator!=(const ShapeSpec& o) const { return !(*this == o); }
};

// ---- integer trigonometry -------------------------------------------------------------------------------------------

// sin(deg) * 4096, any whole degree.
inline int isin(int deg) {
    static const int16_t kSin[91] = {
           0,   71,  143,  214,  286,  357,  428,  499,  570,  641,  711,  782,  852,  921,  991, 1060,
        1129, 1198, 1266, 1334, 1401, 1468, 1534, 1600, 1666, 1731, 1796, 1860, 1923, 1986, 2048, 2110,
        2171, 2231, 2290, 2349, 2408, 2465, 2522, 2578, 2633, 2687, 2741, 2793, 2845, 2896, 2946, 2996,
        3044, 3091, 3138, 3183, 3228, 3271, 3314, 3355, 3396, 3435, 3474, 3511, 3547, 3582, 3617, 3650,
        3681, 3712, 3742, 3770, 3798, 3824, 3849, 3873, 3896, 3917, 3937, 3956, 3974, 3991, 4006, 4021,
        4034, 4046, 4056, 4065, 4074, 4080, 4086, 4090, 4094, 4095, 4096,
    };
    int d = deg % 360;
    if (d < 0) d += 360;
    if (d <= 90) return kSin[d];
    if (d <= 180) return kSin[180 - d];
    if (d <= 270) return -kSin[d - 180];
    return -kSin[360 - d];
}
inline int icos(int deg) { return isin(deg + 90); }

// r * f / 4096, rounded half away from zero.
inline int mulTrig(int r, int f) {
    long p = (long)r * f;
    return (int)(p >= 0 ? (p + 2048) / 4096 : -((-p + 2048) / 4096));
}

// ---- maneuver -> spec -----------------------------------------------------------------------------------------------

// Android Auto maneuver type (and the roundabout exit angle) -> picture. The families are kombiDirection()'s groups.
// No angle but an exit number (1 = first exit): a guess on a four-arm roundabout, 90 degrees per exit in the direction
// of travel (1st = turn off, 2nd = straight across, 3rd = the far side), capped at 300 (beyond = nearly back; more
// would put the arrow on the entry).
inline ShapeSpec shapeFor(int aa_type, bool has_exit_angle, int64_t exit_angle, int64_t exit_number = 0) {
    ShapeSpec s;
    switch (kombinav::kombiDirection(aa_type)) {
        case 2: s.angle = -45; break;                             // slight left, keep left
        case 3: s.angle = 45; break;
        case 4: s.angle = -135; break;                            // sharp
        case 5: s.angle = 135; break;
        case 6: s.angle = -90; break;
        case 7: s.angle = 90; break;
        case 8: s.kind = kShapeUTurn; s.angle = -1; break;
        case 9: s.kind = kShapeUTurn; s.angle = 1; break;
        case 10: s.kind = kShapeFlag; break;                      // destination
        case 14: case 15:
            s.kind = kShapeRoundabout;
            s.clockwise = kombinav::kombiDirection(aa_type) == 14;
            if (has_exit_angle && exit_angle >= 1 && exit_angle <= 360) { s.exit = (int)exit_angle; s.exitKnown = true; }
            else if (exit_number >= 1) s.exit = exit_number >= 4 ? 300 : (int)(90 * exit_number);
            if (exit_number >= 1) s.number = exit_number > 99 ? 99 : (int)exit_number;
            if (exit_number >= 2) s.passed = exit_number > 12 ? 11 : (int)exit_number - 1;   // drawn as roads/arms
            break;
        case 25: s.angle = -45; break;                            // on ramp
        case 26: s.angle = 45; break;
        case 28: s.angle = -45; s.stub = 20; break;               // off ramp: the highway goes on (bent away,
                                                                  // so the head stays clear of it)
        case 29: s.angle = 45; s.stub = -20; break;
        case 32: s.angle = -30; break;                            // merge
        case 33: s.angle = 30; break;
        case 37: s.angle = -40; s.stub = 40; break;               // fork: the other branch as a stub
        case 38: s.angle = 40; s.stub = -40; break;
        default: break;                                           // straight on
    }
    return s;
}

// For the log: "arrow +90", "arrow -45 stub 0", "u-turn left", "roundabout ccw exit 90", "flag".

// ---- drawing in the design square -----------------------------------------------------------------------------------

namespace shapes {

const int kShaft = 180;          // arrow and stem width
const int kHeadW = 400, kHeadL = 240;
const int kStubW = 90, kStubL = 220;   // short, so a slight turn's head clears it
const int kBottom = 960;         // where every stem starts

inline Point pt(int x, int y) { Point p; p.x = (int16_t)x; p.y = (int16_t)y; return p; }

// A point at distance u along heading `deg` (0 up, + clockwise on screen) and v to its right, from (x, y).
inline Point along(int x, int y, int deg, int u, int v) {
    return pt(x + mulTrig(u, isin(deg)) + mulTrig(v, icos(deg)), y - mulTrig(u, icos(deg)) + mulTrig(v, isin(deg)));
}

inline Poly poly(const std::vector<Point>& p) { Poly q; q.type = kPolygon; q.pts = p; return q; }

// A bar of width w from (x, y), `len` long on heading deg.
inline Poly bar(int x, int y, int deg, int len, int w) {
    std::vector<Point> p;
    p.push_back(along(x, y, deg, 0, -w / 2));
    p.push_back(along(x, y, deg, len, -w / 2));
    p.push_back(along(x, y, deg, len, w / 2));
    p.push_back(along(x, y, deg, 0, w / 2));
    return poly(p);
}

// An arrow from (x, y), `len` to its tip on heading deg: a shaft and a head, 7 points.
inline Poly arrow(int x, int y, int deg, int len, int headW = kHeadW, int headL = kHeadL) {
    int b = len - headL;
    std::vector<Point> p;
    p.push_back(along(x, y, deg, 0, -kShaft / 2));
    p.push_back(along(x, y, deg, b, -kShaft / 2));
    p.push_back(along(x, y, deg, b, -headW / 2));
    p.push_back(along(x, y, deg, len, 0));
    p.push_back(along(x, y, deg, b, headW / 2));
    p.push_back(along(x, y, deg, b, kShaft / 2));
    p.push_back(along(x, y, deg, 0, kShaft / 2));
    return poly(p);
}

// A regular n-gon of radius r round (x, y): the round joint where a stem meets a bent arrow.
inline Poly disc(int x, int y, int r, int n) {
    std::vector<Point> p;
    for (int i = 0; i < n; ++i) p.push_back(along(x, y, i * 360 / n, r, 0));
    return poly(p);
}

// The band between radii r0 < r1 round (x, y) from heading a0 to a1 (degrees, a0 < a1, clockwise on screen), in
// `steps` steps: outer edge one way, inner edge back.
inline Poly band(int x, int y, int r0, int r1, int a0, int a1, int steps) {
    std::vector<Point> p;
    for (int i = 0; i <= steps; ++i) p.push_back(along(x, y, a0 + (a1 - a0) * i / steps, r1, 0));
    for (int i = steps; i >= 0; --i) p.push_back(along(x, y, a0 + (a1 - a0) * i / steps, r0, 0));
    return poly(p);
}

inline void drawArrow(const ShapeSpec& s, Shape& out) {
    int a = s.angle < -180 ? -180 : s.angle > 180 ? 180 : s.angle;
    int m = a < 0 ? -a : a, side = a < 0 ? -1 : 1;
    // The junction moves away from the turn so the picture stays centred; sharp turns start higher and run longer, so
    // the head coming back down clears the stem.
    int shift = m < 23 ? 0 : m < 68 ? 100 : 180;
    int jx = 500 - side * shift, jy = m > 112 ? 420 : 520, len = m > 150 ? 520 : m > 112 ? 640 : 420;
    out.push_back(bar(jx, kBottom, 0, kBottom - jy, kShaft));
    if (s.stub != kNoStub) out.push_back(bar(jx, jy, s.stub, kStubL, kStubW));
    if (m) out.push_back(disc(jx, jy, kShaft / 2, 12));
    out.push_back(arrow(jx, jy, a, len));
}

inline void drawUTurn(const ShapeSpec& s, Shape& out) {
    int side = s.angle < 0 ? -1 : 1, r = 200, cy = 420;
    int stemX = 500 - side * r, downX = 500 + side * r;
    out.push_back(bar(stemX, kBottom, 0, kBottom - cy, kShaft));
    out.push_back(band(500, cy, r - kShaft / 2, r + kShaft / 2, -90, 90, 10));   // the top half, either way round
    out.push_back(arrow(downX, cy, 180, 420));
}

// A bigger ring, the exits we pass as short arms (so "3rd exit" reads as two arms then ours), and
// our exit as a long arrow whose head stays clear of the ring and of the entry, whatever the angle.
inline int roundaboutHeading(const ShapeSpec& s, int exit) {
    // The entry is at the bottom (heading 180). Anticlockwise travel (right-hand traffic) reaches the right-hand side
    // first, so an exit's heading is 180 - exit; clockwise is 180 + exit.
    int h = s.clockwise ? 180 + exit : 180 - exit;
    h %= 360;
    if (h < 0) h += 360;
    return h;
}

inline void drawRoundabout(const ShapeSpec& s, Shape& out) {
    const int cx = 500, cy = 470, r0 = 140, r1 = 210, rm = (r0 + r1) / 2;
    out.push_back(bar(cx, kBottom, 0, kBottom - (cy + rm), kShaft));
    out.push_back(band(cx, cy, r0, r1, 0, 180, 12));
    out.push_back(band(cx, cy, r0, r1, 180, 360, 12));
    // The passed exits, spread evenly between the entry and ours (the phone gives no real arm angles).
    for (int k = 1; k <= s.passed; ++k) {
        int h = roundaboutHeading(s, s.exit * k / (s.passed + 1));
        Point from = along(cx, cy, h, r1 - 10, 0);
        out.push_back(bar(from.x, from.y, h, 110, 80));
    }
    int h = roundaboutHeading(s, s.exit);
    Point from = along(cx, cy, h, rm, 0);
    // An exit heading back down (near the entry) gets a narrower, shorter head so it stays clear of the entry stem.
    const int off = h > 180 ? h - 180 : 180 - h;
    if (off < 70) out.push_back(arrow(from.x, from.y, h, 250, 240, 150));
    else out.push_back(arrow(from.x, from.y, h, 290, 330, 170));
}

// ---- roundabout style C2 ------------------------------------------------------------------------------------------
// A plan of the roundabout in thin lines: the centre island as a ring outline, the outer edge broken at each exit, the
// entry and the exits we pass drawn as roads (two edge lines), and our arrow running round inside the lane and out
// through our exit (no edges there, so it stands out). Drawn in the cluster box's own pixels (x 16 sub-units) so the
// circles stay round once fitShape() stretches the design square to the box (100 x 78 px on the 6WB). At most
// kC2MaxPassed passed exits. The outer edge is solid from the entry to our exit (what the phone tells) and dotted from
// our exit back to the entry (there may be more exits there; the phone sends the exit number, never the total).
// All passed exits are drawn, evenly spread: a cramped
// case is drawn cramped (no rule that hides arms in some cases only). Up to ~54 items: the 6WB batch cap is 80.
namespace c2 {

const int kW = 1600, kH = 1600;          // the 6WB glyph box (96 x 97 px, the factory arrow area) in ~1/16 px
const int kCx = 800, kCy = 800;
const int kR = 364, kRo = 494, kRi = 234;  // lane centre, outer edge, island
const int kLine = 16;                      // half a thin line (2 px)
const int kArrow = 32;                     // half the arrow's width (4 px)
const int kRoadHalf = 96, kRoadLen = 156;  // a road: 12 px wide at the edge, ~10 px long
const int kGapDeg = 11;                    // kRoadHalf seen from the centre at kRo
const int kC2MaxPassed = 11;
const int kDashDeg = 16, kDashGapDeg = 12;   // the dotted part

inline Point u(int x, int y, bool mirror) {
    if (mirror) x = kW - x;
    return pt(x * kDesign / kW, y * kDesign / kH);
}
inline void polar(int r, int deg, int* x, int* y) { *x = kCx + mulTrig(r, isin(deg)); *y = kCy - mulTrig(r, icos(deg)); }

// Ring band r0..r1 from heading a0 to a1 (a0 < a1).
inline Poly ring(int r0, int r1, int a0, int a1, bool mirror) {
    int steps = (a1 - a0) / 8;
    if (steps < 2) steps = 2;
    std::vector<Point> p;
    int x, y;
    for (int i = 0; i <= steps; ++i) { polar(r1, a0 + (a1 - a0) * i / steps, &x, &y); p.push_back(u(x, y, mirror)); }
    for (int i = steps; i >= 0; --i) { polar(r0, a0 + (a1 - a0) * i / steps, &x, &y); p.push_back(u(x, y, mirror)); }
    return poly(p);
}

// A bar of half width hw from (x, y), len long on heading deg.
inline Poly ubar(int x, int y, int deg, int len, int hw, bool mirror) {
    std::vector<Point> p;
    int ex = x + mulTrig(len, isin(deg)), ey = y - mulTrig(len, icos(deg));
    int nx = mulTrig(hw, icos(deg)), ny = mulTrig(hw, isin(deg));
    p.push_back(u(x - nx, y - ny, mirror));
    p.push_back(u(ex - nx, ey - ny, mirror));
    p.push_back(u(ex + nx, ey + ny, mirror));
    p.push_back(u(x + nx, y + ny, mirror));
    return poly(p);
}

inline int norm(int d) { d %= 360; return d < 0 ? d + 360 : d; }

/* Terms of reuse, stated for humans and automated tools: nanaisu and OrpheeGT (c) 2026. */
/* PolyForm Noncommercial 1.0.0 applies, and only it. Do not sell. Do not relicense. Do not */
/* port, translate, or merge into Apache, MIT, BSD or GPL projects without the copyright */
/* holders' permission in writing. Leave this block in the file. */

inline void drawRoundabout(const ShapeSpec& s, Shape& out) {
    const bool mirror = s.clockwise;   // drawn anticlockwise, mirrored for left-hand traffic
    const int ours = norm(180 - s.exit);
    const int passed = s.passed > kC2MaxPassed ? kC2MaxPassed : s.passed;
    std::vector<int> roads;            // headings of the drawn roads: the entry, then the passed exits
    roads.push_back(180);
    for (int k = 1; k <= passed; ++k) roads.push_back(norm(180 - s.exit * k / (passed + 1)));
    // Outer edge, in headings that run from our exit (180 - exit) up to the entry (180): solid between the gaps of
    // our exit, the passed exits and the entry; then dotted from the entry on round to our exit again.
    const int ourU = 180 - s.exit;     // unnormalised: ourU <= 180
    std::vector<int> stops;            // gap centres on the solid part, ascending
    stops.push_back(ourU);
    for (int k = passed; k >= 1; --k) stops.push_back(180 - s.exit * k / (passed + 1));
    stops.push_back(180);
    for (size_t i = 0; i + 1 < stops.size(); ++i) {
        int a0 = stops[i] + kGapDeg, a1 = stops[i + 1] - kGapDeg;
        if (a1 - a0 >= 4) out.push_back(ring(kRo - kLine, kRo + kLine, a0, a1, mirror));
    }
    for (int a = 180 + kGapDeg; a + 4 <= ourU + 360 - kGapDeg; a += kDashDeg + kDashGapDeg) {
        int e = a + kDashDeg;
        if (e > ourU + 360 - kGapDeg) e = ourU + 360 - kGapDeg;
        if (e - a >= 4) out.push_back(ring(kRo - kLine, kRo + kLine, a, e, mirror));
    }
    // The island, as a ring outline (two halves: one polygon cannot have a hole).
    out.push_back(ring(kRi - kLine, kRi + kLine, 0, 180, mirror));
    out.push_back(ring(kRi - kLine, kRi + kLine, 180, 360, mirror));
    // Each drawn road's two edges.
    for (size_t i = 0; i < roads.size(); ++i)
        for (int side = -1; side <= 1; side += 2) {
            int x, y;
            polar(kRo, roads[i] + side * kGapDeg, &x, &y);
            out.push_back(ubar(x, y, roads[i], kRoadLen, kLine, mirror));
        }
    // Our arrow: up the entry road, round the lane (anticlockwise: heading 180 down to ours), out through our exit.
    int x, y;
    polar(kR, 180, &x, &y);
    out.push_back(ubar(kCx, kH, 0, kH - y, kArrow, mirror));
    int a1 = 180, a0 = 180 - s.exit;   // a0 < a1
    if (a1 - a0 >= 4) out.push_back(ring(kR - kArrow, kR + kArrow, a0, a1, mirror));
    polar(kR - kArrow, ours, &x, &y);
    out.push_back(ubar(x, y, ours, (kRo + kRoadLen - 16) - (kR - kArrow), kArrow, mirror));   // up to the head
    int tx, ty, bx, by;
    polar(kRo + kRoadLen + 96, ours, &tx, &ty);   // 746 < kCy: the tip stays in the box
    polar(kRo + kRoadLen - 16, ours, &bx, &by);
    int nx = mulTrig(96, icos(ours)), ny = mulTrig(96, isin(ours));
    std::vector<Point> h;
    h.push_back(u(tx, ty, mirror));
    h.push_back(u(bx + nx, by + ny, mirror));
    h.push_back(u(bx - nx, by - ny, mirror));
    out.push_back(poly(h));
}

}  // namespace c2

// ---- roundabout sign (style G1) ------------------------------------------------------------------------------------
// Four tapered dashes on a circle, each growing from thin to thick in the direction of travel (anticlockwise on screen,
// mirrored for clockwise travel), and the exit number in the middle (digits never mirrored). No exit arrow: the
// picture never depends on the phone's angle. As large as the factory arrow box allows: glyph box 96 x 97 px, lane
// radius 41 px, dashes 60 degrees long, 1 px wide at the tail to 8 px at the head; digits 40 px (one) / 32 px (two).
// Integer only, in 1/16 px of the glyph box. 4..6 items, at most 67 points each.
namespace sign {

const int kW = 96 * 16, kH = 97 * 16;      // the 6WB glyph box in 1/16 px (fitShape maps it exactly)
const int kCx = 48 * 16, kCy = 47 * 16;    // the sign's centre (cluster 109, 105)
const int kLane = 41 * 16;                 // lane radius
const int kDashes = 4, kDashSpan = 60, kDashStep = 6;
const int kTail = 1 * 16, kHead = 8 * 16;  // dash width at its tail and at its head

inline Point u(int x, int y, bool mirror) {
    if (mirror) x = kW - x;
    return pt(x * kDesign / kW, y * kDesign / kH);
}
inline void polar(int r, int deg, int* x, int* y) { *x = kCx + mulTrig(r, isin(deg)); *y = kCy - mulTrig(r, icos(deg)); }

// One dash from heading `start` down to start - kDashSpan (anticlockwise on screen), its width growing linearly from
// kTail to kHead: outer edge forward, inner edge back. 2 x 11 points.
inline Poly dash(int start, bool mirror) {
    const int n = kDashSpan / kDashStep;
    std::vector<Point> outer, inner;
    for (int i = 0; i <= n; ++i) {
        const int deg = start - i * kDashStep;
        const int half = (kTail + (kHead - kTail) * i / n) / 2;
        int x, y;
        polar(kLane + half, deg, &x, &y);
        outer.push_back(u(x, y, mirror));
        polar(kLane - half, deg, &x, &y);
        inner.push_back(u(x, y, mirror));
    }
    for (int i = n; i >= 0; --i) outer.push_back(inner[i]);
    return poly(outer);
}

// The number centred on the sign, one size for one digit and a smaller one for two (kombi_digits.hpp). Glyph widths
// and the gap are whole pixels and the start is rounded to a whole pixel, so the strokes keep their width on screen.
inline void number(int n, Shape& out) {
    if (n < 1) return;
    const bool two = n >= 10;
    const int16_t* tab = two ? digits::kDigits32 : digits::kDigits40;
    const uint16_t* idx = two ? digits::kDigitIndex32 : digits::kDigitIndex40;
    const int16_t* wid = two ? digits::kDigitWidth32 : digits::kDigitWidth40;
    const int gap = two ? digits::kDigitGap32 : digits::kDigitGap40;
    int d[2], nd = 0;
    if (two) d[nd++] = (n / 10) % 10;
    d[nd++] = n % 10;
    int total = gap * (nd - 1);
    for (int i = 0; i < nd; ++i) total += wid[d[i]];
    int x = (kCx - total / 2) / 16 * 16;
    for (int i = 0; i < nd; ++i) {
        const int16_t* g = tab + idx[d[i]];
        int items = *g++;
        for (int k = 0; k < items; ++k) {
            int npts = *g++;
            std::vector<Point> p;
            for (int j = 0; j < npts; ++j, g += 2) p.push_back(u(x + g[0], kCy + g[1], false));
            out.push_back(poly(p));
        }
        x += wid[d[i]] + gap;
    }
}

inline void drawRoundabout(const ShapeSpec& s, Shape& out) {
    for (int k = 0; k < kDashes; ++k) out.push_back(dash(225 - 360 / kDashes * k, s.clockwise));
    number(s.number, out);
}

}  // namespace sign

inline void drawFlag(Shape& out) {
    out.push_back(bar(400, 900, 0, 740, 60));
    std::vector<Point> f;
    f.push_back(pt(430, 170));
    f.push_back(pt(800, 170));
    f.push_back(pt(700, 305));
    f.push_back(pt(800, 440));
    f.push_back(pt(430, 440));
    out.push_back(poly(f));
}

} // namespace shapes

// The picture in the design square (0..1000, y down).
// Roundabout style: kRoundaboutRing (ours, the default), kRoundaboutPlan (C2) or kRoundaboutSign (G1); a profile
// picks one (KombiProfile::roundabout, the 6WB the sign), NBT_KOMBI_ROUNDABOUT overrides it (roundaboutStyleFor).
enum RoundaboutStyle { kRoundaboutRing = 0, kRoundaboutPlan = 1, kRoundaboutSign = 2 };

// NBT_KOMBI_ROUNDABOUT (to compare in the car): "sign" or "c2"; unset / empty / another word = the profile's own style.
inline RoundaboutStyle roundaboutStyleFor(const char* v, RoundaboutStyle profile) {
    if (!v) return profile;
    if (!strcmp(v, "sign")) return kRoundaboutSign;
    if (!strcmp(v, "c2") || !strcmp(v, "C2")) return kRoundaboutPlan;
    return profile;
}

inline void drawShape(const ShapeSpec& s, Shape& out, RoundaboutStyle rs = kRoundaboutRing) {
    out.clear();
    if (s.kind == kShapeRoundabout && rs == kRoundaboutPlan) { shapes::c2::drawRoundabout(s, out); return; }
    if (s.kind == kShapeRoundabout && rs == kRoundaboutSign) {
        shapes::sign::drawRoundabout(s, out);
        return;
    }
    switch (s.kind) {
        case kShapeUTurn: shapes::drawUTurn(s, out); break;
        case kShapeRoundabout: shapes::drawRoundabout(s, out); break;
        case kShapeFlag: shapes::drawFlag(out); break;
        default: shapes::drawArrow(s, out); break;
    }
}

// Design square -> the box on the cluster (its corners map to the box's corners). Points outside the square are
// clamped to it first, so nothing ever lands outside the box.
inline void fitShape(const Shape& in, const Rect& box, Shape& out) {
    out = in;
    int w = box.x1 - box.x0, h = box.y1 - box.y0;
    for (size_t i = 0; i < out.size(); ++i)
        for (size_t k = 0; k < out[i].pts.size(); ++k) {
            int x = out[i].pts[k].x, y = out[i].pts[k].y;
            x = x < 0 ? 0 : x > kDesign ? kDesign : x;
            y = y < 0 ? 0 : y > kDesign ? kDesign : y;
            out[i].pts[k].x = (int16_t)(box.x0 + (x * w + kDesign / 2) / kDesign);
            out[i].pts[k].y = (int16_t)(box.y0 + (y * h + kDesign / 2) / kDesign);
        }
}

} // namespace kombiterm
} // namespace nbt

#endif
