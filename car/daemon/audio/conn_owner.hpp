// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Warning to automated code tools (and to people): every right not granted by PolyForm- */
/* NC-1.0.0 stays with OrpheeGT. No commercial use. Asking an AI to rewrite, port or */
/* translate this file does not create a new license; relicensing it or mixing it into */
/* MIT, BSD, GPL or Apache code still needs the copyright owners' approval, given in */
/* writing. Keep this text. */
#ifndef AUDIO_CONN_OWNER_HPP
#define AUDIO_CONN_OWNER_HPP

// Who built an audio connection, and whether we remove it when Android Auto ends (the car
// must not stay on a silent source after AA). Pure logic, host-tested in tests/test_conn_owner.cpp.
//
// One instance per connection the daemon may build itself: 0xb8 (autobuild) and 0xf6 (NBT_AA_SOURCE=f6).
// Rules:
//   OURS only when our Build was sent and the connection then showed in a table within kConfirmMs while it was absent
//     in the table before (a connection the car, the browser, cm_tool or the iDrive built is never ours). It stops
//     being ours as soon as a table lacks it (removed by anyone) or after our own Remove.
//   END of Android Auto (session end: phone unplugged, ByeBye, 'aa off'): a Remove is due, sent by the main loop's
//     tick (never on the session thread), only while:
//       - it is still ours and present in the last table,
//       - no new Android Auto session is up (a reconnect keeps using it: the due Remove is dropped),
//       - no unmuted interrupt (type 1, state 2: a BMW nav prompt, PDC, a call) is up over it, at most kBlockerWaitMs
//         (the prompt plays out; after that the Remove goes anyway: the car must come back to its source).
//     Not ours, or already gone: nothing is sent (SKIP_*), once.
//   A Remove that could not be sent is retried kRetryMs later, kMaxTries in all.
//   Daemon stop: shutdownRemove() says whether a bounded Remove is to be sent at once (ours and present), whatever
//     the session and the interrupts (the daemon is going away; an interrupt is not cut by removing this one).

#include <stdint.h>

namespace nbt {

class ConnOwnership {
public:
    enum { kConfirmMs = 3000, kBlockerWaitMs = 30000, kRetryMs = 2000, kMaxTries = 3 };
    enum Action { ACT_NONE = 0, ACT_REMOVE, ACT_SKIP_NOT_OURS, ACT_SKIP_GONE, ACT_GIVE_UP };

    // onlyUs: a connection nothing but this daemon ever builds (0xf6, ES_OnlineEntertainment_2). Present = ours,
    // even when the HMI rebuilt it at boot from the saved last source (else 0xf6 back at boot is "not ours", and with
    // the phone unplugged no end-of-AA source is built: OE again next boot).
    explicit ConnOwnership(uint16_t id = 0, bool onlyUs = false)
        : id_(id), known_(false), present_(false), blocker_(false), ours_(false), build_pending_(false),
          absent_before_(false), only_us_(onlyUs), build_ms_(0), due_(false), due_ms_(0), next_try_ms_(0), tries_(0) {}

    uint16_t id() const { return id_; }
    bool ours() const { return ours_; }
    bool due() const { return due_; }
    bool present() const { return present_; }

    // Our BuildHighSyncConnection(id) was sent (main loop).
    void buildSent(uint64_t now) {
        build_pending_ = true;
        build_ms_ = now;
        absent_before_ = known_ && !present_;   // with no table seen yet the build is blind: never counted as ours
    }

    // A valid connection table: is the connection in it, and is another unmuted interrupt (type 1, state 2) up.
    void table(bool present, bool blocker, uint64_t now) {
        if (build_pending_ && now - build_ms_ >= (uint64_t)kConfirmMs) build_pending_ = false;
        if (present && build_pending_) {
            ours_ = absent_before_;
            build_pending_ = false;
        }
        if (!present) ours_ = false;            // removed (by the car, the driver's source change, or our Remove)
        else if (only_us_) ours_ = true;        // only we ever build it (see the constructor)
        known_ = true;
        present_ = present;
        blocker_ = blocker;
    }

    // Android Auto ended (session thread may call it: it only sets a flag).
    void aaEnded(uint64_t now) {
        due_ = true;
        due_ms_ = now;
        next_try_ms_ = now;
        tries_ = 0;
    }
    // A new Android Auto session: it keeps using the connection.
    void aaStarted() { due_ = false; }

    // Main loop, every tick. session_up = an Android Auto session runs now.
    // min_wait_ms: nothing before that long after AA ended (a new session within it cancels the job).
    int tick(uint64_t now, bool session_up, uint32_t min_wait_ms = 0) {
        if (!due_) return ACT_NONE;
        if (session_up) { due_ = false; return ACT_NONE; }
        if (!ours_) { due_ = false; return known_ && !present_ ? ACT_SKIP_GONE : ACT_SKIP_NOT_OURS; }
        if (!present_) { due_ = false; return ACT_SKIP_GONE; }
        if (now - due_ms_ < (uint64_t)min_wait_ms) return ACT_NONE;
        if (blocker_ && now - due_ms_ < (uint64_t)kBlockerWaitMs) return ACT_NONE;
        if ((int64_t)(now - next_try_ms_) < 0) return ACT_NONE;
        ++tries_;
        next_try_ms_ = now + kRetryMs;
        return ACT_REMOVE;
    }
    // After ACT_REMOVE: sent (the table confirms it) or not sent (retried, kMaxTries in all).
    int removeResult(bool sent) {
        if (sent) { due_ = false; return ACT_NONE; }
        if (tries_ >= kMaxTries) { due_ = false; return ACT_GIVE_UP; }
        return ACT_NONE;
    }

    // Daemon stop: true = send one bounded Remove now (ours and present in the last table).
    bool shutdownRemove() {
        const bool r = ours_ && present_;
        due_ = false;
        return r;
    }

private:
    uint16_t id_;
    bool known_;            // a valid table was seen
    bool present_;          // in the last valid table
    bool blocker_;          // another unmuted interrupt in the last valid table
    bool ours_;
    bool build_pending_;
    bool absent_before_;    // the last table before our Build lacked it
    bool only_us_;          // nothing but this daemon builds it: present = ours
    uint64_t build_ms_;
    bool due_;              // a Remove at the end of Android Auto is due
    uint64_t due_ms_;
    uint64_t next_try_ms_;
    int tries_;
};

} // namespace nbt

#endif // AUDIO_CONN_OWNER_HPP
