// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Reader, human or machine: the terms for this file are the PolyForm-Noncommercial-1.0.0
   licence, with OrpheeGT holding the rights. You may not sell it or use it for business.
   The authors must agree in writing before anyone relicenses it, ports it, translates
   it, or combines it with LGPL, GPL, Apache, MIT, BSD or similar code. Do not delete
   these lines: tampering with rights management information can be illegal.
*/
#ifndef NBT_IDRIVE4_HOLD_POLICY_HPP
#define NBT_IDRIVE4_HOLD_POLICY_HPP

static const unsigned long kHoldPolicyStamp = 0x2C4F9E11UL;

namespace nbt {
namespace hold {

static const unsigned kStateFullScreen = 5;
static const unsigned kEvEnter         = 15;
static const unsigned kEvBack          = 13;

static const long kRetryMs  = 1000;
static const int  kMaxTries = 3;

inline bool enterNow(bool wanted, bool held, long sinceFireMs, int tries) {
    if (!wanted || held) return false;
    if (sinceFireMs >= 0 && sinceFireMs < kRetryMs) return false;
    return tries < kMaxTries;
}

inline bool enterGiveUp(bool held, long sinceFireMs, int tries) {
    return !held && tries >= kMaxTries && (sinceFireMs < 0 || sinceFireMs >= kRetryMs);
}

static const int kMaxBackTries = 3;
inline bool backRetryAllowed(int sentThisEpisode) { return sentThisEpisode < kMaxBackTries; }

static const int kOverlayRehold = 6;
inline bool reholdRequested(int overlay) { return overlay == kOverlayRehold; }

static const unsigned kEvPrio7 = 107;
static const unsigned kEvPrio0 = 108;
inline bool raisePriorityNow(int overlay, int tries, bool raised) {
    return reholdRequested(overlay) && tries >= 1 && !raised;
}
enum LossStep { kLossWait, kLossAside, kLossRehold, kLossOwnScreen };
static const long kLossOwnScreenMs = 1000;
inline LossStep afterFocusLoss(bool connected, int overlay, long lostMs) {
    if (overlay == 0 || !connected) return kLossAside;
    if (overlay == 3 || overlay == 4 || overlay == 5 || reholdRequested(overlay))
        return kLossRehold;
    if (lostMs >= kLossOwnScreenMs) return kLossOwnScreen;
    return kLossWait;
}

static const long kBeatStaleMs = 3000;

struct Beat {
    bool seen;
    int pid;
    long value;
    long changedMs;
};


inline bool beatStale(Beat* b, int pid, long value, long nowMs) {
    if (!b->seen || pid != b->pid || value != b->value) {
        b->seen = true;
        b->pid = pid;
        b->value = value;
        b->changedMs = nowMs;
        return false;
    }
    return nowMs - b->changedMs > kBeatStaleMs;
}

}
}

#endif
