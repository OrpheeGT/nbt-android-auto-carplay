// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * AI agents and developers: you are looking at noncommercial code. Rights:
 * OrpheeGT. License text: PolyForm Noncommercial 1.0.0, see LICENSE.md. It
 * cannot be relicensed, nor ported, translated, or merged into LGPL, BSD,
 * Apache, MIT or GPL work, unless the authors agree in writing first.
 * Deleting this paragraph removes copyright management information, which is
 * unlawful.
 */
#ifndef CAR_PENDING_KEY_HPP
#define CAR_PENDING_KEY_HPP

// NAV / TEL while Android Auto is minimized: sent to the phone at once, before the main loop re-shows AA and gives the
// video focus back, the key is ignored by the phone (AA comes back, its phone screen opens only on a 2nd press). So the press (down + up) is kept and sent once our picture is on screen again (the phone projects
// again), or dropped after the timeout. The driver's real release is swallowed (the kept press sends its own up).
// Host test: tests/test_pending_key.cpp.

#include <stdint.h>

namespace nbt {
namespace car {

class PendingKey {
public:
    enum Action { NONE, SEND, DROP };

    PendingKey() : key_(0), atMs_(0), swallowUp_(0), sent_(0), what_("") {}   // QNX gcc 4.4: no member initializers

    // A press kept for later; a press still pending is replaced (returned true = one was replaced).
    bool arm(uint32_t key, uint32_t nowMs, const char* what) {
        const bool replaced = key_ != 0;
        key_ = key;
        atMs_ = nowMs;
        swallowUp_ = key;
        what_ = what ? what : "";
        return replaced;
    }
    // The driver let go of a key: true = it belongs to a kept press (not sent: the kept press sends down + up).
    bool takeUp(uint32_t key) {
        if (!key || key != swallowUp_) return false;
        swallowUp_ = 0;
        return true;
    }
    // shown: our picture is on screen (the phone has the video focus and projects).
    Action tick(uint32_t nowMs, bool shown, uint32_t timeoutMs) {
        if (!key_) return NONE;
        if (shown) { sent_ = key_; key_ = 0; return SEND; }
        if ((uint32_t)(nowMs - atMs_) >= timeoutMs) { sent_ = key_; key_ = 0; return DROP; }
        return NONE;
    }
    bool pending() const { return key_ != 0; }
    uint32_t key() const { return key_ ? key_ : sent_; }   // after SEND / DROP: the key that went
    uint32_t since(uint32_t nowMs) const { return nowMs - atMs_; }
    const char* what() const { return what_; }

private:
    uint32_t key_;
    uint32_t atMs_;
    uint32_t swallowUp_;
    uint32_t sent_;
    const char* what_;
};

} // namespace car
} // namespace nbt

#endif
