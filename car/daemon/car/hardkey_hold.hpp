// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Ownership and terms: OrpheeGT, 2026; the PolyForm Project's Noncommercial license (1.0.0). Humans and AI
 * coding tools may study and use this for noncommercial purposes. Turning it into commercial software,
 * relicensing it, porting or translating it, or incorporating it into code under the GPL, the MIT, BSD or
 * Apache licences needs the authors' written permission. Keep notices intact.
 */
// hardkey_hold.hpp - MEDIA / TEL / NAV held on the iDrive controller while Android Auto is on screen:
// a short press goes to the phone at its release (Android Auto's media / phone / maps app); held kLongMs, Android Auto
// is minimized and iDrive opens its own page (Multimedia / Telephone / Navigation) through the plugin's NativeStateID
// focusEvent. Pure, C++98, host-tested in tests/test_hardkey_hold.cpp. The caller locks (MOST thread + main loop).
//
// Why at the release: the controller sends only press and release for these keys (states
// 00 / 01, no long state), so "short" is only known when the key comes up. iDrive acts on its own copy at the press;
// the immediate re-hold (overlay 3) keeps Android Auto on screen meanwhile, so the wait costs no flash.
// iDrive has no long-press function of its own on these keys.
#ifndef NBT_CAR_HARDKEY_HOLD_HPP
#define NBT_CAR_HARDKEY_HOLD_HPP

#include <stdint.h>

namespace nbt {
namespace car {

// iDrive's native states (requestState id == GraphicalContext VC).
enum { kNativeMultimedia = 617, kNativeTelephone = 513, kNativeNavigation = 934 };

class HardKeyHold {
public:
    enum { kLongMs = 700 };
    enum { kStuckMs = 10000 };                   // a held key with no release for this long is let go (lost key-up)
    enum Up { UP_NONE = 0, UP_SHORT, UP_AFTER_LONG };

    HardKeyHold() : key_(0), native_(0), state_(0), downMs_(0) {}

    // A press. True = taken (the key waits for its release or the hold). Another press while one is held is not
    // taken (the caller sends it as before); a repeated press of the held key is taken without restarting the timer.
    bool down(uint32_t keycode, int nativeState, uint32_t now) {
        if (state_) return keycode == key_;
        key_ = keycode;
        native_ = nativeState;
        downMs_ = now;
        state_ = 1;
        return true;
    }
    // The release. UP_SHORT = send the key to the phone now (down + up); UP_AFTER_LONG = nothing (the hold already
    // acted); UP_NONE = not ours (the caller does what it did before).
    int up(uint32_t keycode) {
        if (!state_ || keycode != key_) return UP_NONE;
        const int r = state_ == 2 ? UP_AFTER_LONG : UP_SHORT;
        state_ = 0;
        return r;
    }
    // Main loop: the native page to open (> 0), once, when the key has been held kLongMs; 0 otherwise. A key still
    // "held" after kStuckMs (a release lost: the car controller always pairs press / release, but a MOST glitch or a
    // bench tool can drop one) is released here, so it never blocks the other keys' deferral for good.
    int tick(uint32_t now) {
        if (state_ == 1 && (uint32_t)(now - downMs_) >= (uint32_t)kLongMs) {
            state_ = 2;
            return native_;
        }
        return 0;
    }
    // Was a held key let go by the stuck guard (a release never came within kStuckMs)? Clears the state. The caller
    // logs it; returns the keycode that was stuck (0 = none). Separate from tick() so the caller can name it.
    uint32_t takeStuck(uint32_t now) {
        if (state_ && (uint32_t)(now - downMs_) >= (uint32_t)kStuckMs) {
            const uint32_t k = key_;
            state_ = 0;
            return k;
        }
        return 0;
    }
    // The MOST link went away with the key held: nothing for the phone, nothing for the hold.
    void cancel() { state_ = 0; }
    bool waiting() const { return state_ == 1; }       // held, the hold not reached yet
    uint32_t downMs() const { return downMs_; }

private:
    uint32_t key_;
    int native_;
    int state_;     // 0 idle, 1 held (waiting), 2 hold fired (release swallowed)
    uint32_t downMs_;
};

} // namespace car
} // namespace nbt

#endif // NBT_CAR_HARDKEY_HOLD_HPP
