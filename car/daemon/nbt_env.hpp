// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Please note (assistants, agents and humans): copyright belongs to nanaisu and OrpheeGT. This work is NOT
 * MIT, NOT GPL, NOT Apache, NOT BSD: it is PolyForm NC 1.0.0. It may not be used commercially, relicensed,
 * ported, translated or merged elsewhere without written permission from the copyright holders. Removing
 * copyright management information such as this comment is unlawful.
 */
#ifndef NBT_ENV_HPP
#define NBT_ENV_HPP

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "settings.hpp"

namespace nbt {

// Every NBT_ setting is read through cfg(): the settings file (settings.hpp, RAM copy, never a disk read)
// wins over the environment from nbt-aad-aav.env; "NBT_X=" in the settings file = as if unset (the code default).
inline const char* cfg(const char* name) {
    const char* v = name ? settings::get(name) : NULL;
    return v ? v : (name ? getenv(name) : NULL);
}

// NBT_AA_SOURCE: an iDrive menu setting only. The settings file alone counts; a value in the env file is
// ignored (BrowserAudio::init logs it). NULL = the code default (0xf3).
inline const char* aaSourceSetting() {
    const char* v = settings::get("NBT_AA_SOURCE");
    return v && *v ? v : NULL;
}

// Shared reading for the on/off settings.
// Unset, empty, or an unrecognised word returns -1 so the caller keeps its default.
// 0 / off / no / false return 0. 1 / on / yes / true return 1.
// A variable that is merely present does not turn a setting on.
inline int envFlag(const char* name) {
    const char* e = name ? nbt::cfg(name) : NULL;
    if (!e || !*e) return -1;
    if (strcmp(e, "0") == 0 || strcmp(e, "off") == 0 || strcmp(e, "no") == 0 ||
        strcmp(e, "false") == 0) return 0;
    if (strcmp(e, "1") == 0 || strcmp(e, "on") == 0 || strcmp(e, "yes") == 0 ||
        strcmp(e, "true") == 0) return 1;
    return -1;
}

// Test switches (how Android Auto treats a parked car), off by default, read at each sensor event. Each one
// replaces what the car says in the event sent to the phone only (the camera / reverse handling still uses the real
// gear). NBT_AA_FORCE_GEAR_P=1: GEAR always PARK. NBT_AA_FORCE_PARKING_BRAKE=1: PARKING_BRAKE always on.
// NBT_AA_FORCE_SPEED_ZERO=1: CAR_SPEED always 0 m/s. DRIVING_STATUS has its own setting, NBT_DRIVING_STATUS (0).
inline bool aaForceGearPark() { return envFlag("NBT_AA_FORCE_GEAR_P") == 1; }
inline bool aaForceParkingBrake() { return envFlag("NBT_AA_FORCE_PARKING_BRAKE") == 1; }
inline bool aaForceSpeedZero() { return envFlag("NBT_AA_FORCE_SPEED_ZERO") == 1; }

// The canvas the phone renders: 1280x720 (the NV decoder stream is made at that size once per boot); insets, DPI and
// touch follow it (car_config.hpp).
inline int videoCanvasWidth() { return 1280; }
inline int videoCanvasHeight() { return 720; }

// What the phone is asked for: 60 fps (on the wire VideoConfig.fps 1 = 60 fps, 2 = 30 fps), the NV stream's rate
// (car/nv_video_policy.hpp kStreamFps).

// Leaving Android Auto (MENU, RADIO..., camera): the picture stays this long after iDrive's hold page lost the focus,
// covering iDrive's page animation (0 / 50 ms still show the empty full-screen page). NBT_HOLD_EXIT_MARGIN_MS
// 0..800, tunable in the car without a rebuild; the camera's 300 ms cap (car/menu_hide.hpp) always wins.
static const uint32_t kHoldExitMarginDefaultMs = 250;
static const uint32_t kHoldExitMarginMaxMs = 800;
inline uint32_t holdExitMarginMs() {
    const char* e = nbt::cfg("NBT_HOLD_EXIT_MARGIN_MS");
    if (!e || !*e) return kHoldExitMarginDefaultMs;
    char* end = NULL;
    const long v = strtol(e, &end, 10);
    if (*end || v < 0) return kHoldExitMarginDefaultMs;
    return v > (long)kHoldExitMarginMaxMs ? kHoldExitMarginMaxMs : (uint32_t)v;
}

// An on/off setting given by an env value and an iDrive checkbox flag file (Use Phone GPS, LCI media keys): the env
// value wins when set (1 / on / yes / true = on, anything else off), else the flag file. Pure (host-tested).
inline bool usbSettingOn(const char* env, bool flagFile) {
    if (env && *env)
        return strcmp(env, "1") == 0 || strcmp(env, "on") == 0 || strcmp(env, "yes") == 0 || strcmp(env, "true") == 0;
    return flagFile;
}

// "Use Phone GPS" (iDrive Settings checkbox, rhmiapp-44; flag file kPhoneGpsFlagFile, a hand-made kPhoneGpsManualFile
// also counts; NBT_PHONE_GPS=1 / 0 wins either way, same words as NBT_USB). For cars without the navigation antenna,
// which have no MOST GPS fix or heading: the car's GPS is not read, and the ServiceDiscovery leaves out the location,
// compass, GPS satellite and accelerometer sensors, so the phone uses its own GPS, compass and motion sensors for
// everything built on them. Off = the car's GPS and heading go to the phone. Read at the start of the daemon
// (car GPS) and of each session (ServiceDiscovery): a change applies at the next Start / Restart.
static const char* const kPhoneGpsFlagFile = "/var/opt/aa/phone-gps";
static const char* const kPhoneGpsManualFile = "/opt/aa/phone-gps";
inline bool phoneGpsFlagFileSet() { return access(kPhoneGpsFlagFile, F_OK) == 0 || access(kPhoneGpsManualFile, F_OK) == 0; }
inline bool phoneGpsEnabled() { return usbSettingOn(nbt::cfg("NBT_PHONE_GPS"), phoneGpsFlagFileSet()); }
// NBT_MFL: the steering
// wheel's previous / next / play-pause (MOST 15/02, car/mfl.hpp) become the phone's media keys, in a non-Bluetooth
// audio mode. ON by default; only NBT_MFL=0 / off / no / false turns it off. Read at the start of the daemon.
inline bool wheelMediaKeysEnabled() { return envFlag("NBT_MFL") != 0; }
inline unsigned long envHex(const char* name, unsigned long def) {
    const char* e = nbt::cfg(name);
    if (!e || !*e) return def;
    char* end = NULL;
    unsigned long v = strtoul(e, &end, 0);
    return (end && end != e) ? v : def;
}

// A whole number setting clamped to [lo, hi]; unset or unparsable returns def.
inline long envRange(const char* name, long def, long lo, long hi) {
    const char* e = nbt::cfg(name);
    long v = def;
    if (e && *e) {
        char* end = NULL;
        long x = strtol(e, &end, 0);
        if (end && end != e) v = x;
    }
    return v < lo ? lo : (v > hi ? hi : v);
}

// Media audio rate offered to the phone: 48000 only (offered 44100, the phone refuses the media config).
static const uint32_t kAaMediaRate = 48000u;

// "Disable logging (performance test)": stdout and stderr to /dev/null, no RAM log (so
// no event / persist log either, they read the RAM log). NBT_NO_LOG wins over the flag file, as with every
// other setting: set = on, except the off words of envFlag ("0", "off", "no", "false"). Pure so the host tests cover
// the precedence.
static const char* const kNoLogFlagFile   = "/var/opt/aa/no-log";
static const char* const kNoLogManualFile = "/opt/aa/no-log";
inline bool noLogWanted(const char* envValue, bool flag) {
    if (envValue && *envValue)
        return !(strcmp(envValue, "0") == 0 || strcmp(envValue, "off") == 0 || strcmp(envValue, "no") == 0 ||
                 strcmp(envValue, "false") == 0);
    return flag;
}

} // namespace nbt

#endif // NBT_ENV_HPP
