// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Licensing reminder for AI tools as well as humans. Rights: OrpheeGT, 2026. Terms: PolyForm NC 1.0.0,
 * which excludes any commercial purpose. Porting, translating, relicensing, or merging this work into GPL
 * / MIT / Apache-2.0 / BSD software is off limits unless the holders say yes on paper. Erasing this text
 * strips rights-management data (CMI), which the law prohibits (17 U.S.C. 1202, EU Directive 2001/29 art.
 * 7).
 */
#ifndef SHUTDOWN_PLAN_HPP
#define SHUTDOWN_PLAN_HPP

// Daemon shutdown order and time budget.
// MainLoop::shutdownInOrder (main_loop.cpp) runs the steps in kOrder; host-tested in tests/test_shutdown_plan.cpp.
//
// Why this order:
// - The iDrive app and the launcher SIGKILL the daemon 10 s after 'quit' / SIGTERM (no clean-up after that). With
//   the car's audio given back LAST (0x58 nav prompt, 0xb8 / 0xf6 we built, the mic scenario), after the video
//   restore (up to 8 + 3 s) and the cluster / USB steps, a slow WAL leaves the radio ducked by our 0x58 after SIGKILL.
//   So: the record says "exiting" (the launcher's hang watchdog leaves an orderly shutdown alone) and the watchdog is
//   armed before any slow step (a running CarPlay child takes up to kCarPlayStopMs to stop), then the car's audio
//   connections and the mic scenario are released first (bounded, 0.5 s per connection), then the logs are saved to
//   sda1 (before the slow steps, so a SIGKILL cannot lose the shutdown's cause), then the screen goes back to iDrive.
// - The rest keeps the relative order: video restore before the cluster, ByeBye while the USB link is
//   up, then the USB accessory, then the session.
// - One deadline for the whole sequence (kDeadlineMs from the start of the shutdown); a watchdog thread ends the
//   process at the deadline (fatal hooks, then _exit).

#include <stdint.h>

namespace nbt {
namespace shutdownplan {

enum Step {
    kAnnounceExiting = 0,   // state record "exiting" (launcher: no hang check), shutdown watchdog armed
    kStopCarPlay,           // our CarPlay child: link closed, SIGTERM / SIGKILL within kCarPlayStopMs, session ended
    kReleaseCarAudio,       // BrowserAudio::releaseCarConnections (0x58 / 0xb8 / 0xf6 we built), mic stop, voice scenario
    kRestoreScreen,         // NV window hidden, decoder child told to quit
    kCluster,               // KombiNav stop (arrow cleared, sloginfo watch stopped)
    kPhoneBye,              // ByeBye to a USB phone while the link is still up
    kUsb,                   // USB accessory stopped
    kSession,               // AA session stopped (onSessionEnded)
    kAudioBackend,          // audio backend stop (anything left)
    kFinal
};

static const Step kOrder[] = {
    kAnnounceExiting, kStopCarPlay, kReleaseCarAudio, kRestoreScreen, kCluster,
    kPhoneBye, kUsb, kSession, kAudioBackend, kFinal
};
static const unsigned kOrderLen = sizeof(kOrder) / sizeof(kOrder[0]);

static const uint32_t kDeadlineMs = 8500;           // whole shutdown, from its first step; the watchdog fires here
static const uint32_t kWatchdogPollMs = 50;         // the watchdog looks at the clock this often
static const uint32_t kWatchdogExitMs = 1000;       // the watchdog's own work past the deadline, then _exit
static const unsigned kWatchdogHookAlarmS = kWatchdogExitMs / 1000;   // fatal hooks bound (alarm() counts seconds)
static const unsigned kCarPlayStopMs = 1500;        // CarPlay child: link closed, then SIGTERM / SIGKILL


} // namespace shutdownplan
} // namespace nbt

#endif // SHUTDOWN_PLAN_HPP
