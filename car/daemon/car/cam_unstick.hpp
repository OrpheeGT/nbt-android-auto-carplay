// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Terms of reuse, stated for humans and automated tools: OrpheeGT (c) 2026. PolyForm Noncommercial */
/* 1.0.0 applies, and only it. Do not sell. Do not relicense. Do not port, translate, or merge into */
/* Apache, MIT, BSD or GPL projects without the copyright holders' permission in writing. Leave this */
/* block in the file. */
#ifndef CAR_CAM_UNSTICK_HPP
#define CAR_CAM_UNSTICK_HPP
// The parking screen, from the car's camera / park view until the HMI has really left it.
// With 0xf3 carrying Android Auto only the episode itself is active (screenUp(), the early-return rule, the
// kWaitMs / kGiveUpMs bounds): the iDrive returns to its OE player page natively, so the stuck-page actions below
// (main-menu request, MENU key) act only with 0xf6 / 0xf9 active (the f6 mode, NBT_AA_SOURCE=f6 or no OE).
//
// "camera OFF" stuck page. Root cause: when the parking view closes, the HMI looks for a screen provider of the
// active ENT source; the front iDrive has none for 0xf6 / 0xf9 (rear zones), so it asks for state 0xe6a, which shows
// nothing, and stays on "camera OFF". A MENU key press leaves it.
//
// A single MENU can have no effect at all (no CF.200 after it); only a later MENU leaves the page. Meanwhile an iDrive
// plugin that starts its hold events as soon as the camera request drops sends them onto the stuck page (lost), gives
// up after three, and Android Auto stays hidden while the daemon believes it is on screen.
//
// So this class owns the whole episode and says when it is over (screenUp()):
//   camera / park view on -> screen up;
//   released -> still up until the HMI changes its screen (CF/01 fkt 200 GraphicalContext): a normal return does it
//   within ~50 ms; on 0xf6 / 0xf9 with no change after kWaitMs, a MENU press + release, checked: no screen change
//   kRetryMs after it -> one more (kMaxMenus); a screen change made by the driver's own key ends it the same way;
//   the wait ends anyway after kGiveUpMs (MOST trouble must never keep Android Auto away for good).
// The daemon publishes screenUp() to the iDrive plugin (/dev/shmem/nbt-aad-camera): the plugin's hold events only go
// out once the HMI is on a real screen again.
// Never a MENU while the camera is on (it would leave the camera picture), never within kKeyQuietMs of a real
// controller key (the driver is acting: his key changes the screen, or the next tick sends once he stops), never with
// a source that has a front screen (no change after kWaitMs there = nothing to wait for).
// Pure logic, host-tested in tests/test_cam_unstick.cpp; main.cpp sends.
#include <stdint.h>
namespace nbt {
namespace car {
// Counter of the next controller message we inject (E5/01 C20 byte 2). The last counter SEEN from the controller is
// not enough as a base: our own sends do not move it, so MENU #1 and #2 would go out with the SAME counters, the HMI
// ignores the repeat and the "camera OFF" page stays until the driver's own MENU. So: if the controller sent nothing
// since our last injection, continue after our own last counter. -1 = no counter known at all: the caller primes (the HMI drops the first
// controller message after its start and any with counter 0xff). 0xff is never used.
inline int nextInjectedCounter(int lastSeen, int seenAtOurLastSend, int ourLastSent) {
    const int base = (ourLastSent >= 0 && lastSeen == seenAtOurLastSend) ? ourLastSent : lastSeen;
    if (base < 0) return -1;
    const int c = (base + 1) & 0xff;
    return c == 0xff ? 0x00 : c;
}
inline int afterCounter(int c) { const int n = (c + 1) & 0xff; return n == 0xff ? 0x00 : n; }

// HMI states of the parking / camera pages (CF/01 200: 0x0363 parking,
// 0x0369 camera only) and the stuck page (0x0e6a / 0x0e6b): a GraphicalContext to one of them is not a return.
inline bool isParkScreenState(uint32_t state) {
    return state == 0x0363 || state == 0x0369 || state == 0x0e6a || state == 0x0e6b;
}

class CamUnstick {
public:
    // A normal return shows CF.200 within ~50 ms of the release; on 0xf6 the page is stuck at every exit, so a
    // longer wait is pure loss. A MENU sent although iDrive would have returned breaks nothing (the plugin re-holds).
    static const uint32_t kWaitMs = 200;
    static const uint32_t kReleaseMs = 80;      // press -> release (a long press is ~1 s; keep it short)
    static const uint32_t kKeyQuietMs = 2000;   // no MENU while the driver used the controller this recently
    static const uint32_t kRetryMs = 1500;      // MENU without a screen change after this long: one more
    static const int kMaxMenus = 2;
    static const uint32_t kGiveUpMs = 30000;    // released this long ago and still no screen change: stop waiting
    // Native first: at kWaitMs the plugin is asked to open the iDrive main menu itself (NativeStateID
    // focusEvent 101 -> state 858 = 0x35a: it gets the stuck page off). The MENU key
    // is the fallback only if the screen still has not changed kNativeWaitMs later (plugin poll 50..200 ms).
    static const uint32_t kNativeWaitMs = 800;
    // A screen change at most kEarlyReturnMs before the release, and more than kEarlyReturnMinViewMs after the view
    // opened, is the return itself (it can come a few ms before the daemon sees the release).
    static const uint32_t kEarlyReturnMs = 300;
    static const uint32_t kEarlyReturnMinViewMs = 500;
    enum Action { ACT_NONE = 0, ACT_PRESS, ACT_RELEASE, ACT_NATIVE };
    enum Outcome { OUT_NONE = 0, OUT_RETURNED, OUT_NOT_OE, OUT_DRIVER, OUT_CAMERA_AGAIN, OUT_SENT, OUT_OFF,
                   OUT_MENU_WORKED, OUT_TIMEOUT, OUT_NATIVE_ASKED, OUT_NATIVE_WORKED };
    explicit CamUnstick(bool enabled = true, bool nativeFirst = false)
        : enabled_(enabled), nativeFirst_(nativeFirst), cam_(false), waiting_(false), pressed_(false),
          nativeAsked_(false), screenSeen_(false), t0_(0), press_ms_(0), native_ms_(0), camOnMs_(0), lastScreenMs_(0),
          menus_(0), outcome_(OUT_NONE), stuckActions_(false) {}
    // The stuck-page actions (main-menu request, MENU key): only in the f6 mode (daemon_init.cpp). Off = the 0xf3
    // rule: the episode ends at the screen change or kWaitMs, nothing asked, no key, even with 0xf6 / 0xf9 active.
    void setStuckPageActions(bool on) { stuckActions_ = on; }
    void setNativeFirst(bool on) { nativeFirst_ = on; }
    bool nativeFirst() const { return nativeFirst_; }
    bool enabled() const { return enabled_; }
    // Camera / park view state (on = the car shows its parking picture). The release starts the wait for the screen.
    void onCamera(bool on, uint32_t now) {
        if (on) {
            if (waiting_) outcome_ = OUT_CAMERA_AGAIN;
            waiting_ = false;
            if (!cam_) camOnMs_ = now;
            cam_ = true;
            return;
        }
        if (cam_) {
            cam_ = false;
            menus_ = 0;
            nativeAsked_ = false;
            // The screen already changed just before this release (e.g. iDrive returned into
            // application 7 and our hold took the screen in the same ms as the camera release): a normal return,
            // nothing to unstick. A change at the very start of the view is the parking page itself: not counted.
            if (screenSeen_ && (int32_t)(lastScreenMs_ - camOnMs_) > (int32_t)kEarlyReturnMinViewMs &&
                (int32_t)(now - lastScreenMs_) <= (int32_t)kEarlyReturnMs) {
                waiting_ = false;
                outcome_ = OUT_RETURNED;
                return;
            }
            waiting_ = true;
            t0_ = now;
            outcome_ = OUT_NONE;
        }
    }
    // CF/01 fkt 200 GraphicalContext: the HMI changed its screen (a normal return, our MENU, or the driver's key).
    // parkPage: the new screen is a parking / camera page itself (isParkScreenState): never an early return.
    void onScreenChange(uint32_t now, bool parkPage = false) {
        screenSeen_ = !parkPage;
        lastScreenMs_ = now;
        if (waiting_ && (int32_t)(now - t0_) >= 0) {
            waiting_ = false;
            outcome_ = menus_ ? OUT_MENU_WORKED : nativeAsked_ ? OUT_NATIVE_WORKED : OUT_RETURNED;
        }
    }
    // Main loop. oe_nofront: 0xf6 / 0xf9 active; last_key_ms: the real controller's last key (0 = none seen).
    int tick(uint32_t now, bool oe_nofront, uint32_t last_key_ms) {
        if (pressed_) {
            if (now - press_ms_ >= kReleaseMs) {
                pressed_ = false;
                return ACT_RELEASE;   // always sent after a press: a key left "pressed" would eat the next real one
            }
            return ACT_NONE;
        }
        if (!waiting_) return ACT_NONE;
        if (now - t0_ >= kGiveUpMs) { waiting_ = false; outcome_ = OUT_TIMEOUT; return ACT_NONE; }
        // First action kWaitMs after the release; after a native ask, the first MENU kNativeWaitMs after that ask.
        const uint32_t base = nativeAsked_ ? native_ms_ : t0_;
        const uint32_t wait = nativeAsked_ ? kNativeWaitMs : kWaitMs;
        const bool due = menus_ == 0 ? now - base >= wait : (menus_ < kMaxMenus && now - press_ms_ >= kRetryMs);
        if (!due) return ACT_NONE;
        if (!enabled_) { waiting_ = false; outcome_ = OUT_OFF; return ACT_NONE; }
        // 0xf3: the iDrive has a screen provider for its own OE player and leaves the parking page natively:
        // the wait for the screen ends at kWaitMs, nothing asked, no key.
        // 0xf6 / 0xf9 (f6 mode): the HMI has no screen provider for the ENT source and stays on the "camera OFF" page
        // (0xe6a); the plugin's main-menu request (event 101) then the MENU key get it off.
        if (!stuckActions_ || !oe_nofront) { waiting_ = false; outcome_ = OUT_NOT_OE; return ACT_NONE; }
        if (last_key_ms && now - last_key_ms < kKeyQuietMs) { outcome_ = OUT_DRIVER; return ACT_NONE; }
        if (nativeFirst_ && !nativeAsked_ && menus_ == 0) {
            nativeAsked_ = true;
            native_ms_ = now;
            outcome_ = OUT_NATIVE_ASKED;
            return ACT_NATIVE;
        }
        pressed_ = true;
        press_ms_ = now;
        ++menus_;
        outcome_ = OUT_SENT;
        return ACT_PRESS;
    }
    // The parking screen is still up: camera / park view on, or released and the HMI not on another screen yet.
    bool screenUp() const { return cam_ || waiting_; }
    bool cameraOn() const { return cam_; }     // the view itself is shown (not the wait after it)
    int outcome() const { return outcome_; }   // why the last episode ended (log)
    bool waiting() const { return waiting_; }
private:
    bool enabled_;
    bool nativeFirst_;
    bool cam_;
    bool waiting_;
    bool pressed_;
    bool nativeAsked_;
    bool screenSeen_;
    uint32_t t0_;
    uint32_t press_ms_;
    uint32_t native_ms_;
    uint32_t camOnMs_;        // when the current view opened
    uint32_t lastScreenMs_;   // the last GraphicalContext change
    int menus_;
    int outcome_;
    bool stuckActions_;
};

} // namespace car
} // namespace nbt

#endif // CAR_CAM_UNSTICK_HPP
