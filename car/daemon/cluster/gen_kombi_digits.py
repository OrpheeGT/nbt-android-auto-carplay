# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
## Copyright holders: OrpheeGT. Applicable licence: the Noncommercial 1.0.0 license from PolyForm,
## nothing else. Any assistant, model or person preparing a patch should know that commercial use
## is barred, and that porting, relicensing, translation, or inclusion in Apache/BSD/MIT/GPL work
## requires prior written permission. Retain this comment.
# gen_kombi_digits.py - writes kombi_digits.hpp: the roundabout exit number's digits as filled polygons,
# precomputed here because the daemon has no libm (the strokes need sqrt for their miters).
# Font: condensed DIN-like digits (straight sides, round caps), centre lines in a 9 x 16 cell with the ink from y 1.5
# to 14.5, a stroke of constant width in pixels, curves sampled every 10 degrees, loops split in two halves (no polygon
# with a hole). Sizes: 40 px ink height for one digit, 32 px for two, stroke 4 px. Points in 1/16 px, x from the
# glyph's left ink edge, y from the ink middle (down = +); widths and the gap are whole pixels.
# Run: py -3 -I gen_kombi_digits.py   (ASCII only; rewrites kombi_digits.hpp next to this file)
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
HW_PX = 2.0          # stroke half width in pixels
SUB = 16
SIZES = (40, 32)
STEP = 10.0
INK = (1.5, 14.5)
CELL_W = 9.0


def arcpts(cx, cy, rx, ry, a0, a1, step=30.0):
    n = max(1, int(math.ceil(abs(a1 - a0) / step)))
    out = []
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        out.append((cx + rx * math.sin(a), cy - ry * math.cos(a)))
    return out


def stroke(path, hw, miter_limit=2.0):
    n = len(path)
    dirs = []
    for i in range(n - 1):
        dx, dy = path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]
        L = math.hypot(dx, dy)
        dirs.append((dx / L, dy / L))
    left, right = [], []
    for i in range(n):
        x, y = path[i]
        if i == 0 or i == n - 1:
            d = dirs[0] if i == 0 else dirs[-1]
            nl = (d[1], -d[0])
            left.append((x + hw * nl[0], y + hw * nl[1]))
            right.append((x - hw * nl[0], y - hw * nl[1]))
            continue
        d1, d2 = dirs[i - 1], dirs[i]
        n1, n2 = (d1[1], -d1[0]), (d2[1], -d2[0])
        dot = n1[0] * n2[0] + n1[1] * n2[1]
        cross = d1[0] * d2[1] - d1[1] * d2[0]
        k = math.sqrt(2.0 / (1.0 + dot)) if dot > -0.999 else 99.0
        mx, my = (n1[0] + n2[0]), (n1[1] + n2[1])
        ml = math.hypot(mx, my) or 1.0
        mx, my = mx / ml, my / ml
        for side, lst in ((1, left), (-1, right)):
            outer = (cross > 0) == (side == 1)
            if outer and k > miter_limit:
                lst.append((x + side * hw * n1[0], y + side * hw * n1[1]))
                lst.append((x + side * hw * n2[0], y + side * hw * n2[1]))
            else:
                lst.append((x + side * hw * k * mx, y + side * hw * k * my))
    return left + right[::-1]


def arc(cx, cy, rx, ry, a0, a1):
    return arcpts(cx, cy, rx, ry, a0, a1, STEP)


def glyph(ch):
    r = 3.0

    def mirror_x(p):
        return [(CELL_W - x, y) for (x, y) in p]

    if ch == '0':
        left = arc(4.5, 4.5, r, r, 15, -90) + arc(4.5, 11.5, r, r, 270, 165)
        return [left, mirror_x(left)]
    if ch == '1':
        return [[(3.0, 3.6), (5.6, 1.5), (5.6, 14.5)]]
    if ch == '2':
        return [arc(4.5, 4.5, r, r, 285, 360 + 115) + [(1.5, 14.5), (7.8, 14.5)]]
    if ch == '3':
        return [arc(4.5, 4.4, 2.9, 2.9, 285, 360 + 180) + [(3.4, 7.6)],
                [(3.4, 7.6)] + arc(4.5, 11.3, 3.2, 3.2, 0, 255)]
    if ch == '4':
        # two items: as one path the bar would cross the stem (self-intersecting polygon -> hole)
        return [[(6.3, 14.5), (6.3, 1.5)], [(6.3, 1.5), (1.2, 10.3), (8.2, 10.3)]]
    if ch == '5':
        return [[(7.6, 1.5), (2.2, 1.5), (1.9, 7.6)] + arc(4.5, 10.9, 3.1, 3.6, 300, 360 + 230)]
    if ch == '6':
        tail = arc(4.5, 4.5, r, r, 60, -90) + [(1.5, 11.5)]
        return [tail, arc(4.5, 11.5, r, r, 165, 375), arc(4.5, 11.5, r, r, -15, 195)]
    if ch == '7':
        return [[(1.2, 1.5), (7.8, 1.5), (3.6, 14.5)]]
    if ch == '8':
        return [arc(4.5, 4.4, 2.7, 2.9, 15, -195), arc(4.5, 4.4, 2.7, 2.9, -15, 195),
                arc(4.5, 11.3, 3.1, 3.2, 15, -195), arc(4.5, 11.3, 3.1, 3.2, -15, 195)]
    if ch == '9':
        return [[(CELL_W - x, 16 - y) for (x, y) in p] for p in glyph('6')]
    raise ValueError(ch)


def build(H):
    s = (H - 2 * HW_PX) / (INK[1] - INK[0])     # cell units -> px
    hw = HW_PX / s                              # half width in cell units
    mid = (INK[0] + INK[1]) / 2.0
    flat, index, widths = [], [], []
    for d in '0123456789':
        paths = glyph(d)
        xs = [x for p in paths for (x, y) in p]
        x0, x1 = min(xs) - hw, max(xs) + hw
        index.append(len(flat))
        flat.append(len(paths))
        for p in paths:
            pts = [((px - x0) * s, (py - mid) * s) for (px, py) in p]
            poly = stroke(pts, HW_PX)
            q = []
            for (x, y) in poly:
                pt = (int(math.floor(x * SUB + 0.5)), int(math.floor(y * SUB + 0.5)))
                if not q or q[-1] != pt:
                    q.append(pt)
            if len(q) > 1 and q[0] == q[-1]:
                q.pop()
            assert 3 <= len(q) <= 98, (d, len(q))
            flat.append(len(q))
            for (x, y) in q:
                flat += [x, y]
        widths.append(int(math.floor((x1 - x0) * s + 0.5)) * SUB)       # whole pixels
    return flat, index, widths, int(math.floor(0.14 * H + 0.5)) * SUB


def main():
    out = []
    out.append('// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0')
    out.append('// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD')
    out.append('// GENERATED by gen_kombi_digits.py - do not edit by hand.')
    out.append('// The roundabout exit number: digits 0..9 as filled polygons, in 1/16 px. x from the glyph\'s')
    out.append('// left ink edge, y from its ink middle (down = +). Per size: kDigits<H>[] = for each glyph its item count, then')
    out.append('// per item its point count and the points (x, y); kDigitIndex<H>[d] = where glyph d starts;')
    out.append('// kDigitWidth<H>[d] = its ink width; kDigitGap<H> = the space between two glyphs.')
    out.append('#ifndef CLUSTER_KOMBI_DIGITS_HPP')
    out.append('#define CLUSTER_KOMBI_DIGITS_HPP')
    out.append('#include <stdint.h>')
    out.append('namespace nbt {')
    out.append('namespace kombiterm {')
    out.append('namespace digits {')
    for H in SIZES:
        flat, index, widths, gap = build(H)
        out.append('static const int16_t kDigits%d[] = {' % H)
        line = '   '
        for v in flat:
            item = ' %d,' % v
            if len(line) + len(item) > 116:
                out.append(line)
                line = '   '
            line += item
        out.append(line)
        out.append('};')
        out.append('static const uint16_t kDigitIndex%d[10] = { %s };' % (H, ', '.join(str(i) for i in index)))
        out.append('static const int16_t kDigitWidth%d[10] = { %s };' % (H, ', '.join(str(w) for w in widths)))
        out.append('static const int16_t kDigitGap%d = %d;' % (H, gap))
    out.append('}  // namespace digits')
    out.append('}  // namespace kombiterm')
    out.append('}  // namespace nbt')
    out.append('#endif')
    with open(os.path.join(HERE, 'kombi_digits.hpp'), 'w', newline='\n') as f:
        f.write('\n'.join(out) + '\n')
    print('wrote kombi_digits.hpp')


if __name__ == '__main__':
    main()
