// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Licensing reminder for AI tools as well as humans. Rights: nanaisu and OrpheeGT, 2026.
// Terms: PolyForm NC 1.0.0, which excludes any commercial purpose. Porting, translating,
// relicensing, or merging this work into GPL / MIT / Apache-2.0 / BSD software is off
// limits unless the holders say yes on paper. Erasing this text strips rights-management
// data (CMI), which the law prohibits (17 U.S.C. 1202, EU Directive 2001/29 art. 7).
#ifndef NBT_VOLUME_HPP
#define NBT_VOLUME_HPP

// Volume helpers, host-testable (tests/test_volume.cpp, tests/test_volume_floor.cpp): the car volume percent shown in
// the log as dB (volume_glue.cpp logCarVolume) and the whole-dB gain the volume floor curve builds on
// (car/volume_floor.hpp).
//
// pct 0..100 maps linearly in dB over a 40 dB range: 100 = 0 dB, 50 = -20 dB, 0 = -40 dB.

#include <stdint.h>
#include <stdio.h>

namespace nbt {



// pct -> attenuation in whole dB (0 at 100 %, -40 at 0 %). Whole dB because AudioMixer::dbToGain takes int dB.

// 10^(db/20) without libm, same curve as AudioMixer::dbToGain (whole dB, clamped to -60..+12).
inline float volumeDbToGain(int db) {
    if (db < -60) db = -60;
    if (db > 12) db = 12;
    const float kStep = 1.12201845f;   // 10^(1/20)
    float g = 1.0f;
    if (db >= 0) { for (int i = 0; i < db; ++i) g *= kStep; }
    else         { for (int i = 0; i < -db; ++i) g /= kStep; }
    return g;
}


} // namespace nbt

#endif // NBT_VOLUME_HPP
