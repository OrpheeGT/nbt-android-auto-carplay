// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Ownership and terms: OrpheeGT, 2026; the PolyForm Project's Noncommercial license
// (1.0.0). Humans and AI coding tools may study and use this for noncommercial purposes.
// Turning it into commercial software, relicensing it, porting or translating it, or
// incorporating it into code under the GPL, the MIT, BSD or Apache licences needs the
// authors' written permission. Keep notices intact.
#ifndef CLUSTER_KOMBI_BAR_HPP
#define CLUSTER_KOMBI_BAR_HPP

// The 6WB distance bar (handle 0x35, PotentiometerSetValue 227).
//   Drawn length = 95 px x value / range, filled from the top,
//   not clamped by the cluster. The range is 255: the factory navigation sets it at its configuration (229 on 0x35).
//   We NEVER send 229: it also sets the cluster-wide range.
//   The factory value is round(cur / max x 255), then SetVisibility(0x35, 1).
//   Android Auto sends no road class and no speed limit (only the maneuver type, exit, road name, lanes, cue
//   and distances). So the window and the rule below are our own:
//     - the bar shows only once the distance left is within the window, value = round(distance / window x 255);
//       above the window it stays hidden;
//     - the window is picked at the START of each maneuver and kept until the next one (the bar must not jump when
//       the driver slows down for the turn):
//         1. a motorway maneuver (androidx Maneuver ON_RAMP_* 13..20, OFF_RAMP_* 21..24, FORK_* 25/26, MERGE_* 27/28;
//            the legacy NextTurnEvent events are mapped onto the same types in nav_msg.hpp): 2000 m, whatever the
//            speed;
//         2. otherwise the car's speed: below 70 km/h 300 m, 70 to 110 km/h 1000 m, 110 km/h and above 2000 m;
//            speed unknown: the first window (300 m, the town case).
//     - NBT_KOMBI_BAR=off: no bar; NBT_KOMBI_BAR_WINDOWS="70:300,110:1000,2000" (km/h thresholds : metres, a speed
//       below the threshold takes that window, the last one any speed above); NBT_KOMBI_BAR_HIGHWAY_M=2000.
// Pure: host-tested in tests/test_kombi_6wb.cpp and on the 6WB model in tests/test_kombi_emu.cpp.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>

namespace nbt {
namespace kombiterm {

struct BarWindows {
    enum { kMax = 6, kMinM = 50, kMaxM = 20000, kMaxKmh = 400 };
    int n;                   // windows in use (1..kMax)
    int belowKmh[kMax];      // window i is for a speed < belowKmh[i] (km/h); the last one has none (any speed)
    int metres[kMax];
    int highwayM;            // a motorway maneuver's window, whatever the speed
    BarWindows() : n(3), highwayM(2000) {
        belowKmh[0] = 70; metres[0] = 300;
        belowKmh[1] = 110; metres[1] = 1000;
        belowKmh[2] = 0; metres[2] = 2000;
    }
    // The window for a speed in km/h; < 0 = unknown: the first window (the slowest roads: the shortest bar, the
    // safe side for a town turn).
    int forSpeed(int kmh) const {
        if (kmh < 0) return metres[0];
        for (int i = 0; i + 1 < n; ++i)
            if (kmh < belowKmh[i]) return metres[i];
        return metres[n - 1];
    }
    // The window for a new maneuver: rule 1 (motorway type), else rule 2 (speed).
    int forManeuver(int aa_type, int kmh) const { return motorwayManeuver(aa_type) ? highwayM : forSpeed(kmh); }
    // androidx Maneuver ON_RAMP_* (13..20), OFF_RAMP_* (21..24), FORK_* (25, 26), MERGE_* (27, 28).
    static bool motorwayManeuver(int aa_type) { return aa_type >= 13 && aa_type <= 28; }
};

// NBT_KOMBI_BAR_HIGHWAY_M: kMinM..kMaxM metres. False on anything else.
inline bool parseBarMetres(const char* s, int& out) {
    if (!s || !*s) return false;
    char* e = NULL;
    long m = strtol(s, &e, 10);
    if (*e || m < BarWindows::kMinM || m > BarWindows::kMaxM) return false;
    out = (int)m;
    return true;
}

// "70:300,110:1000,2000": thresholds strictly rising, every window kMinM..kMaxM metres, the last entry without a
// threshold. False (out untouched) on anything else.
inline bool parseBarWindows(const char* s, BarWindows& out) {
    if (!s || !*s) return false;
    BarWindows w;
    w.n = 0;
    w.highwayM = out.highwayM;   // set on its own (parseBarMetres)
    const char* p = s;
    for (;;) {
        if (w.n >= BarWindows::kMax) return false;
        char* e = NULL;
        long a = strtol(p, &e, 10);
        if (e == p) return false;
        long kmh = 0, m = a;
        bool last = true;
        if (*e == ':') {
            const char* q = e + 1;
            m = strtol(q, &e, 10);
            if (e == q) return false;
            kmh = a;
            last = false;
        }
        if (m < BarWindows::kMinM || m > BarWindows::kMaxM) return false;
        if (!last && (kmh <= 0 || kmh > BarWindows::kMaxKmh || (w.n && kmh <= w.belowKmh[w.n - 1]))) return false;
        w.belowKmh[w.n] = (int)kmh;
        w.metres[w.n] = (int)m;
        ++w.n;
        if (last) {
            if (*e) return false;              // the entry without a threshold ends the list
            break;
        }
        if (*e != ',') return false;
        p = e + 1;
    }
    out = w;
    return true;
}


// The 227 value for `metres` left in a window: round(metres / window x 255), 0..255. -1 = no bar (out of the window,
// or no window).
inline int barValue(double metres, int window) {
    if (window <= 0 || !(metres >= 0.0) || metres > (double)window) return -1;
    int v = (int)(metres * 255.0 / (double)window + 0.5);
    return v > 255 ? 255 : v;
}

} // namespace kombiterm
} // namespace nbt

#endif
