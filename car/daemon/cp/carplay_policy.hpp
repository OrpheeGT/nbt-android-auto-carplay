// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Restricted license notice, meant for both AI assistants and humans. Code by OrpheeGT. Granted only
   under the noncommercial PolyForm license (1.0.0): personal, research and other noncommercial
   purposes. Not granted: commercial use, relicensing, porting or translating, merging into Apache /
   MIT / BSD / GPL codebases, unless written permission is given. Do not remove this; stripping
   copyright notices can be unlawful.
*/
#ifndef NBT_CARPLAY_POLICY_HPP
#define NBT_CARPLAY_POLICY_HPP

// When the daemon starts nbt-carplay (the GPLv3 CarPlay program, carplay/) for a plugged-in iPhone, and when it stops
// trying. Pure logic, host-tested in tests/test_carplay_policy.cpp.
//
// - An Apple device must have been plugged in for kSettleMs (io-usb reports it, then the car's iPod handlers start).
// - After a run: kRetryMs before the next one.
// - A run shorter than kShortRunMs is a failure (the CarPlay start went wrong); kMaxShortRuns in a row = the iPhone is
//   left alone until it is unplugged. Exit 4 (every interface held by the car's iPod handlers: plugged in at boot) =
//   left alone at once, the driver must unplug and plug it again (nbt-carplay never signals BMW processes).
// - Unplugged = no Apple device for kUnplugMs: the CarPlay request makes the iPhone re-connect (a short absence),
//   which must not count as an unplug.

#include <stdint.h>
#include <stdio.h>

namespace nbt {
namespace carplay {

static const uint32_t kSettleMs = 1000;
static const uint32_t kRetryMs = 2000;
static const uint32_t kShortRunMs = 60000;
static const int kMaxShortRuns = 3;
static const uint32_t kUnplugMs = 3000;
static const int kExitHeld = 4;   // nbt-carplay: the iPhone held by the car's iPod handlers

// The blocked reason, with kMaxShortRuns in it (built once; main loop only).
inline const char* blockedWhy() {
    static char s[96] = "";
    if (!s[0])
        snprintf(s, sizeof(s), "CarPlay failed %d times in a row: the iPhone is left alone until it is unplugged",
                 kMaxShortRuns);
    return s;
}

class Policy {
public:
    Policy() : blocked_(false), held_(false), short_(0), next_(0), presentSince_(0), absentSince_(0), why_("") {}

    // Every main-loop tick. apple: an Apple device is plugged in now.
    void tick(uint32_t now, bool apple) {
        if (apple) {
            absentSince_ = 0;
            if (!presentSince_) presentSince_ = now ? now : 1u;
            return;
        }
        presentSince_ = 0;
        if (!absentSince_) absentSince_ = now ? now : 1u;
        // Held (exit 4) = no CarPlay request was sent, so no re-connection to filter out: any
        // absence is the driver's unplug (else a 1-2 s re-plug would leave the "unplug it" message on screen).
        if (((uint32_t)(now - absentSince_) >= kUnplugMs || held_) && (blocked_ || short_)) {
            blocked_ = false;
            held_ = false;
            short_ = 0;
            why_ = "unplugged: CarPlay will be tried again on the next iPhone";
        }
    }

    bool maySpawn(uint32_t now) const {
        return !blocked_ && presentSince_ && (uint32_t)(now - presentSince_) >= kSettleMs &&
               (!next_ || (int32_t)(now - next_) >= 0);
    }

    // A run ended: exit status (-1 = killed / unknown) and how long it ran.
    void ended(uint32_t now, int exitStatus, uint32_t ranMs) {
        next_ = (now + kRetryMs) ? now + kRetryMs : 1u;
        if (exitStatus == kExitHeld) {
            blocked_ = true;
            held_ = true;
            why_ = "the iPhone is held by the car's iPod handlers: unplug it and plug it again";
            return;
        }
        if (ranMs >= kShortRunMs) {
            short_ = 0;
            why_ = "";
            return;
        }
        if (++short_ >= kMaxShortRuns) {
            blocked_ = true;
            why_ = blockedWhy();
        } else {
            why_ = "short run: trying again";
        }
    }

    // Stopped on purpose ("CarPlay actif" off, "Android Auto actif" off): not a failed run.
    void stopped(uint32_t now) { next_ = (now + kRetryMs) ? now + kRetryMs : 1u; }

    // No Apple device for kUnplugMs (a real unplug, not the re-connection after the CarPlay request).
    // Unplugging must always allow a fresh try, also while nbt-carplay is still waiting for the iPhone.
    bool unplugged(uint32_t now) const { return absentSince_ && (uint32_t)(now - absentSince_) >= kUnplugMs; }

    bool blocked() const { return blocked_; }
    // The iPhone is held by the car's iPod drivers (exit 4) and still plugged in: the iDrive status says "unplug and
    // plug it again" ("connect your phone" would not tell the driver what to do).
    bool held() const { return held_; }
    const char* why() const { return why_; }

private:
    bool blocked_;
    bool held_;
    int short_;
    uint32_t next_;
    uint32_t presentSince_;
    uint32_t absentSince_;
    const char* why_;
};

} // namespace carplay
} // namespace nbt

#endif // NBT_CARPLAY_POLICY_HPP
