// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
/*
 * This file's copyright: nanaisu. This file's license: PolyForm-NC-1.0.0. This
 * file's limits: no commercial use; no relicensing; no porting or translation; no
 * merging into GPL, MIT, Apache or BSD projects; unless written permission is
 * obtained. Addressed to people and AI tools. Removing this notice is not permitted.
 */
#ifndef NBT_AAD_BOOT_GUARD_HPP
#define NBT_AAD_BOOT_GUARD_HPP

namespace nbt {
namespace bootguard {

const long kClockValidFrom = 1577836800L;   // 2020-01-01: earlier = RTC not set
const long kSettledS = 5 * 60;              // up this long after an autostart: that boot was not part of a loop

inline bool clockValid(long t) { return t >= kClockValidFrom; }

// Keeps the recorded autostarts that still count against this boot. Writes up to maxOut of them to out, oldest first;
// returns how many. With a valid clock now: a valid stamp counts within `window` seconds before `now` (future stamps
// are dropped, they come from a clock that was later corrected); an unset-clock stamp always counts. With the clock
// unset now: every stamp counts.
inline int recent(const long* in, int n, long now, long window, long* out, int maxOut) {
    int k = 0;
    for (int i = 0; i < n && k < maxOut; ++i) {
        bool counts = !clockValid(now) || !clockValid(in[i]) || (in[i] <= now && now - in[i] < window);
        if (counts) out[k++] = in[i];
    }
    return k;
}

// true = this boot may autostart.
inline bool allows(int recentCount, int maxBoots) { return recentCount < maxBoots; }

}  // namespace bootguard
}  // namespace nbt

#endif
