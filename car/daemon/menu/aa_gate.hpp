// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Machine readers and humans alike, please respect this: authors OrpheeGT; */
/* licensed solely on PolyForm Noncommercial: 1.0.0 terms. Commercial use is not */
/* granted. Re-licensing, translations into other languages, ports, and merges */
/* into differently licensed code (GPL, MIT, BSD, Apache and others) all need */
/* the copyright holders' written permission. Leave the notices where they are. */
// Android Auto iDrive menu (NBT classic) - decisions shared by the daemon (main.cpp) and the iDrive plugin
// (car/rhmiapp/nbt_aad_app.cpp). Pure functions are host-tested in tests/test_aa_gate.cpp; the two small flag
// file helpers at the end are the only I/O. C++98 (the plugin is built without -std=gnu++0x), no exceptions.
//
// Decisions:
//   - "Android Auto actif" (menu checkbox) = flag file /var/opt/aa/aa-off, ABSENT = active (default). sda1, so it
//     survives a car restart. Off: the daemon does not claim / AOA-switch the phone and refuses every session; a live
//     untick ends the running session (ByeBye) and stops the USB accessory watcher.
//   - A new phone session comes on screen by itself.
//   - MENU always leaves Android Auto to the iDrive (no setting; a /var/opt/aa/menu-idrive flag is ignored):
//     MENU is the only way out of the full-screen hold, so it must never be swallowed by the phone.
//   - "Redemarrer Android Auto": ctl "restart" (clean exit, the supervisor relaunches); if the daemon is still alive
//     3 s later SIGTERM, 10 s later SIGKILL - only to a pid verified to be our nbt-aad*, never anything else, and never
//     while Android Auto is on screen (stray knob input reaching the menu under the overlay).
#ifndef NBT_MENU_AA_GATE_HPP
#define NBT_MENU_AA_GATE_HPP

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

namespace nbt {
namespace aagate {

static const char* const kFlagDir   = "/var/opt/aa";
static const char* const kAaOffFlag = "/var/opt/aa/aa-off";

// Exit code of the daemon after ctl "restart" (EX_TEMPFAIL). The supervisors relaunch on any exit code in their loop
// mode; the distinct code only makes the restart visible in their "daemon exited (N)" line.
static const int kRestartExitCode = 75;

// ---- daemon: USB claim -------------------------------------------------------------------------------------------
// usbSetting: Android Auto over USB is on for this run (always on the NBT: USB is the only transport).
// claimed: the accessory watcher was started (usb.start() called) and not stopped since.
enum UsbStep { kUsbKeep, kUsbClaim, kUsbRelease };
inline UsbStep usbStep(bool claimed, bool usbSetting, bool aaOff) {
    const bool want = usbSetting && !aaOff;
    if (want && !claimed) return kUsbClaim;
    if (!want && claimed) return kUsbRelease;
    return kUsbKeep;
}

// A phone connection may start a session only while Android Auto is active.
inline bool acceptSession(bool aaOff) { return !aaOff; }

// ---- plugin: menu rows -------------------------------------------------------------------------------------------
// "Afficher Android Auto": send "show" only when it can do something (a session is connected) and never while
// Android Auto is off (it must not bring Android Auto back behind the driver's untick).
inline bool showRowSends(bool aaOff, bool connected) { return !aaOff && connected; }

// Status line. state: the daemon's state word ("idle", "connecting", "connected"; anything else = idle).
// menuOpened: our menu page has the focus (the plugin's own state, set on state 3 focus, cleared when it is left).
// Off wins over a daemon state that still says connected (the live untick takes up to a second to land).
// "held": an iPhone is plugged in but the car's iPod drivers took it before the daemon could (plugged in
// before the daemon started): only unplugging it helps, the status says so.
enum Status { kStatusDefault, kStatusOff, kStatusConnected, kStatusConnecting, kStatusNoPhone, kStatusHeld };
inline Status status(bool aaOff, const char* state, bool menuOpened) {
    if (aaOff) return kStatusOff;
    if (state && !strcmp(state, "connected")) return kStatusConnected;
    if (state && !strcmp(state, "connecting")) return kStatusConnecting;
    if (state && !strcmp(state, "held")) return kStatusHeld;
    return menuOpened ? kStatusNoPhone : kStatusDefault;
}

// ---- plugin: "Redemarrer Android Auto" ---------------------------------------------------------------------------
// The row is ignored while Android Auto is on screen (overlay up) or while a restart is already running.
inline bool restartAllowed(bool overlayUp, bool inProgress) { return !overlayUp && !inProgress; }

// Quiet time after the knob may have been meant for the phone. When the full-screen
// hold state 4 is refused ("onError 2" on every enter event), iDrive stays on the menu page while Android Auto is
// on screen and every knob turn meant for the phone also moves the menu cursor (onto "Redemarrer", the last row). A
// knob PUSH 0.15 s after a daemon (re)start (overlay 0, so restartAllowed() lets it through) presses the row: ctl
// "restart". The row is therefore also refused for kRestartQuietS seconds after anything that means the knob was, or
// was about to be, Android Auto's: overlay seen up, "show" sent, a new daemon pid (start / relaunch).
// sinceBusyS: seconds since the last such event (monotonic clock; < 0 = never).
// 2 s: with the hold pool holding, a push meant for the phone does not reach this menu while AA has the knob, and a
// longer quiet time refuses a real press a few seconds after leaving AA. 2 s still covers a push racing the hide.
static const int kRestartQuietS = 2;
inline bool restartQuietOver(long sinceBusyS) { return sinceBusyS < 0 || sinceBusyS >= kRestartQuietS; }

// exe: the daemon's executable path (/proc/<pid>/exefile on QNX). Ours: basename starts with "nbt-aad"
// (nbt-aad, nbt-aad-aav, ...). Anything else, or unknown, is never signalled.
inline bool isOurDaemonExe(const char* exe) {
    if (!exe || !*exe) return false;
    const char* base = strrchr(exe, '/');
    base = base ? base + 1 : exe;
    return strncmp(base, "nbt-aad", 7) == 0;
}

// One poll of a restart in progress. stage: 0 = "restart" sent, 1 = SIGTERM sent, 2 = SIGKILL sent.
// elapsedS: seconds since "restart" was sent. pidOurs: the pid was read from our state file AND isOurDaemonExe().
enum RestartStep { kRestartWait, kRestartTerm, kRestartKill, kRestartDone, kRestartGiveUp };
inline RestartStep restartStep(bool pidAlive, bool pidOurs, int stage, int elapsedS) {
    if (!pidAlive) return kRestartDone;              // it exited: the supervisor relaunches it
    if (stage == 0 && elapsedS < 3) return kRestartWait;
    if (!pidOurs) return kRestartGiveUp;             // cannot prove it is our daemon: never signal it
    if (stage == 0) return kRestartTerm;
    if (stage == 1) return elapsedS >= 10 ? kRestartKill : kRestartWait;
    return elapsedS >= 15 ? kRestartGiveUp : kRestartWait;
}

// ---- flag files (I/O) --------------------------------------------------------------------------------------------
inline bool flagSet(const char* path) { return access(path, F_OK) == 0; }

// on: create dir (EEXIST fine) and the file; off: remove it (absent is fine). false: failed, errno set.
inline bool writeFlag(const char* path, bool on, const char* dir) {
    if (!on) return unlink(path) == 0 || errno == ENOENT;
    if (dir) mkdir(dir, 0755);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;
    ssize_t w = write(fd, "1\n", 2);
    (void)w;
    close(fd);
    return true;
}

}  // namespace aagate
}  // namespace nbt

#endif
