// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Note for code assistants and for people: this is not open for commercial reuse. License = (PolyForm */
/* Noncommercial v1.0.0); holder(s) = nanaisu and OrpheeGT. Moving the logic into a GPL- or MIT-licensed tree, */
/* porting it, translating it, or giving it a new license needs the holders' consent in writing. Keep this */
/* header: deleting rights information may breach copyright law. */
#ifndef CAR_VOLUME_LEVEL_HPP
#define CAR_VOLUME_LEVEL_HPP

// The car's master volume: MOST FBlock 0x20 (AudioMaster) inst 00, fkt 0x0C08, Status, 5 bytes 01 00 LEVEL 00 MAX
// (MAX = 0x64 = 100 on a J29). One message ~6 ms after each press of the
// steering-wheel volume key (FBlock 0x15 inst 02 fkt 0x0401, which is not needed: the level is what the amplifier
// actually applied, so an overlay following it cannot drift from what the driver hears).
// The level repeats within a few ms, so the same (level, max) inside
// kDupMs is dropped. Copies only: the HMI still gets the message and draws its own bar.
// Pure: host-tested in tests/test_volume_level.cpp, from the time each message was received (most::View::rxMs).

#include <stddef.h>
#include <stdint.h>

namespace nbt {
namespace car {

class VolumeLevel {
public:
    enum { kFBlock = 0x20, kFkt = 0xC08, kDupMs = 40 };

    // Whose volume a level is. Byte 3 of the payload is 00 for the entertainment volume and non-zero while an
    // announcement plays (navigation 0x58: "01 00 2a 19 64" = 42 %, 27 ms BEFORE the table shows 0x58;
    // "01 00 13 00 64" = 19 % right after it). The knob then sets the announcement's volume, and the car reports it.
    // kAnnounceSwitch / kMediaRestore: the car switching between the two volumes (no driver action);
    // kAnnounceDriver: the driver turning the announcement's volume.
    enum Kind { kMedia, kMediaRestore, kAnnounceSwitch, kAnnounceDriver };

    VolumeLevel() : level_(-1), max_(-1), mark_(0), ms_(0), inAnn_(false), kind_(kMedia) {}

    // A Status payload of kFBlock/kFkt. True: a new level, in level and max (0 <= level <= max, max > 0); kind()
    // says whose it is.
    bool feed(const uint8_t* d, size_t n, uint32_t rxMs, int& level, int& max) {
        if (!d || n < 5) return false;
        int lv = d[2], mx = d[4], mk = d[3];
        if (mx <= 0 || lv > mx) return false;
        if (lv == level_ && mx == max_ && mk == mark_ && rxMs - ms_ < (uint32_t)kDupMs) return false;   // repeated
        level_ = lv; max_ = mx; mark_ = mk; ms_ = rxMs;
        const bool ann = mk != 0;
        kind_ = ann ? (inAnn_ ? kAnnounceDriver : kAnnounceSwitch) : (inAnn_ ? kMediaRestore : kMedia);
        inAnn_ = ann;
        level = lv; max = mx;
        return true;
    }
    Kind kind() const { return kind_; }

    // The messages stopped: the next level is new whatever it is.
    void reset() { level_ = -1; max_ = -1; mark_ = 0; }

    // 0..100 for a level of max; max <= 0 counts as 100.
    static int percent(int level, int max) {
        if (max <= 0) max = 100;
        int p = level * 100 / max;
        return p < 0 ? 0 : (p > 100 ? 100 : p);
    }

private:
    int level_;
    int max_;
    int mark_;
    uint32_t ms_;
    bool inAnn_;
    Kind kind_;
};

} // namespace car
} // namespace nbt

#endif
