// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Machine readers and humans alike, please respect this: authors OrpheeGT; licensed solely on PolyForm
 * Noncommercial: 1.0.0 terms. Commercial use is not granted. Re-licensing, translations into other languages,
 * ports, and merges into differently licensed code (GPL, MIT, BSD, Apache and others) all need the copyright
 * holders' written permission. Leave the notices where they are.
 */
#ifndef CAR_BT_AUDIO_HPP
#define CAR_BT_AUDIO_HPP

// CarPlay: all of the NBT's Bluetooth off for the iPhone while CarPlay runs, as in a real CarPlay car.
// Why: the iPhone asks for it itself: right after the session starts it sends the AirPlay command disableBluetooth
// {deviceID: its Bluetooth address}. With its telephone still
// on the NBT's Bluetooth, a call goes to the NBT's own telephone path (TEL_Call_BT 090), silent for CarPlay; with its audio still on, music may move to the NBT's Bluetooth audio after a call.
// How, without patching BMW: iDrive's own device setting, the MOST command its device configuration sends
// (most/msg.hpp isBtSelectionCommand, Connectivity BTDCustomerSelection): selection 00 = nothing ticked while the
// session runs, then the phone's own selection back.
// The phone's own selection is read from the Bluetooth unit's device list (FBlock 54/00 fkt C10 Status), see
// parseDeviceList. When that list was never received (or not understood), the phone's selection is not known:
// 03 (telephone + audio, iDrive's default for a new phone) is put back.
// Rules:
//   - nothing is ever sent for a phone missing from a known device list (not paired: the unit refuses it) nor for
//     any phone other than the session's (or one we changed ourselves)
//   - a request the unit refuses or does not answer is retried every 5 s; once the unit has been heard since the
//     start, three refusals (or silences) end it, before that 12 (about 1.5 min, the unit may not be up yet).
//     Connectivity answers "no error" to a selection that has not changed; its refusals are ErrorDefault (phone not in its list, selection not allowed) or ErrorBusy
//     (pairing, connection or another selection under way)
//   - the selection is put back only for a phone we changed; a marker on sda1 keeps its address and own selection
//     while it may be changed (the HU going down during a session): left over at a start, put back at once
// Pure logic, host-tested in tests/test_bt_audio.cpp. Plain C++98.

#include "byte_order.hpp"
#include "most/msg.hpp"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace nbt {
namespace btaudio {

enum { kSelNone = 0x00, kSelFallback = 0x03 };
enum { kAnswerMs = 3000, kRetryMs = 5000, kPaceMs = 500, kSeenFails = 3, kOffFails = 12 };
enum { kMaxDevices = 16 };

// Two hex digits (either case) -> 0..255, -1 if not.
inline int parseHexByte(const char* s) {
    int v = 0;
    for (int k = 0; k < 2; ++k) {
        const char c = s[k];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= c - '0';
        else if (c >= 'a' && c <= 'f') v |= c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') v |= c - 'A' + 10;
        else return -1;
    }
    return v;
}

// "aa:bb:cc:dd:ee:ff" (either case) at the start of s -> 6 bytes.
inline bool parseAddrPrefix(const char* s, uint8_t out[6]) {
    if (!s || strlen(s) < 17) return false;
    for (int i = 0; i < 6; ++i) {
        const int v = parseHexByte(s + i * 3);
        if (v < 0 || (i < 5 && s[i * 3 + 2] != ':')) return false;
        out[i] = (uint8_t)v;
    }
    return true;
}
inline bool parseAddr(const char* s, uint8_t out[6]) { return parseAddrPrefix(s, out) && s[17] == 0; }

// The sda1 marker: "aa:bb:cc:dd:ee:ff 03" = the phone and the selection to put back. A marker of an older daemon has
// the address only: that one turned Audio off (01) and back on with 03, which is what it gets.
inline void formatMarker(const uint8_t a[6], unsigned sel, char* out, size_t n) {
    snprintf(out, n, "%02x:%02x:%02x:%02x:%02x:%02x %02x\n", a[0], a[1], a[2], a[3], a[4], a[5], sel & 0xff);
}
inline bool parseMarker(const char* s, uint8_t a[6], unsigned& sel) {
    if (!parseAddrPrefix(s, a)) return false;
    if (s[17] == 0) { sel = kSelFallback; return true; }
    if (s[17] != ' ' || strlen(s) != 20) return false;
    const int v = parseHexByte(s + 18);
    if (v <= 0 || !nbt::most::isBtSelectionValue((uint8_t)v)) return false;   // 00 is never kept: nothing to put back
    sel = (unsigned)v;
    return true;
}

// One phone of the Bluetooth unit's device list.
struct Device {
    uint8_t addr[6];
    unsigned sel;   // its own selection (most/msg.hpp isBtSelectionValue bits)
    bool hid;       // a HID profile ticked too: not part of the selection we can put back
};

// A device's 'FunctionalSupport' word -> its selection, as Connectivity itself computes it before comparing a new
// selection: telephone = bit 3, additional telephone = bit 19, audio =
// bit 7, data services = bit 11. Connectivity writes the same
// bits from a selection, plus HID A bit 23 and HID B bit 27. Per profile nibble: bit 0 available, bit 3 ticked.
inline unsigned selectionOf(uint32_t fs) {
    return ((fs >> 3) & 1) | ((fs >> 7) & 1) << 1 | ((fs >> 11) & 1) << 2 | ((fs >> 19) & 1) << 4;
}

// The device list, FBlock 54/00 fkt C10 Status from the Bluetooth unit to the HMI (our client gets it too). 00 00, then per
// phone: a MOST string (character set byte, name, 00), address (6),
// class of device (3), 1 byte, FunctionalSupport (4, big-endian), 1 byte.
// Returns the number of phones, -1 when the payload does not have exactly this shape (the list is then unknown).
inline int parseDeviceList(const uint8_t* d, size_t n, Device* out, int max) {
    if (!d || n < 2 || d[0] || d[1]) return -1;
    size_t i = 2;
    int c = 0;
    while (i < n) {
        ++i;                                       // the name's character set
        while (i < n && d[i]) ++i;                 // the name
        if (i >= n) return -1;
        ++i;                                       // its 00
        if (n - i < 15 || c >= max) return -1;     // address 6, class 3, 1, FunctionalSupport 4, 1
        const uint32_t fs = nbt::getBe32(d + i + 10);
        memcpy(out[c].addr, d + i, 6);
        out[c].sel = selectionOf(fs);
        out[c].hid = (fs & 0x08800000u) != 0;
        ++c;
        i += 15;
    }
    return c;
}

struct Request {
    uint8_t addr[6];
    unsigned sel;
    bool writeMarker;   // before sending: keep addr and keep on sda1 (the selection may stay 00 if the HU goes down)
    unsigned keep;      // with writeMarker: the phone's own selection, to put back
};

class Policy {
public:
    Policy() : off_(false), offSel_(0), on_(false), onSel_(0), pending_(false), result_(0), sentMs_(0), nextMs_(0),
               fails_(0), seen_(false), removeMarker_(false), reqOff_(false), reqKeep_(0), nDev_(-1) {
        memset(offAddr_, 0, 6); memset(onAddr_, 0, 6); memset(reqAddr_, 0, 6);
    }

    // At start: the marker was left over (addr may still be at 00): sel back at once.
    void restore(const uint8_t addr[6], unsigned sel) { on_ = true; memcpy(onAddr_, addr, 6); onSel_ = sel; }
    // Anything from the Bluetooth unit (FBlock 54/00): it is up.
    void unitSeen() { seen_ = true; }
    // The unit's device list (parseDeviceList); n < 0: not known.
    void deviceList(const Device* d, int n) {
        nDev_ = n < 0 || n > kMaxDevices ? -1 : n;
        for (int i = 0; i < nDev_; ++i) dev_[i] = d[i];
    }
    // The answer to the request just sent: done (ResultAck) or refused (error).
    void answer(bool done) { if (pending_ && !result_) result_ = done ? 1 : -1; }
    // The request was not handed to the MOST server: counted like no answer.
    void sendFailed() { if (pending_ && !result_) result_ = -1; }

    // Main loop. want = the CarPlay session's phone (NULL: no session). True: send out now.
    bool tick(uint32_t now, const uint8_t* want, Request& out) {
        if (pending_) {
            if (!result_ && now - sentMs_ < (uint32_t)kAnswerMs) return false;   // waiting for the answer
            const int r = result_;
            pending_ = false;
            if (r == 1) {
                fails_ = 0;
                done();
            } else {
                ++fails_;
                if ((seen_ && fails_ >= (unsigned)kSeenFails) || (reqOff_ && fails_ >= (unsigned)kOffFails)) {
                    fails_ = 0;
                    done();   // given up: taken as done
                } else {
                    nextMs_ = now + kRetryMs;
                }
            }
        }
        if ((int32_t)(now - nextMs_) < 0) return false;
        nextMs_ = now + kPaceMs;
        if (want) {
            if (off_ && !memcmp(want, offAddr_, 6)) return false;    // off already
            if (off_) offEnded();                                     // another phone: the first one back first
            if (on_ && memcmp(onAddr_, want, 6)) return sendBack(now, out);
            const int k = find(want);
            if (nDev_ >= 0 && k < 0) return false;                    // not paired: nothing to turn off (yet)
            unsigned keep = kSelFallback;
            if (on_) keep = onSel_;                     // the same phone, left at 00: its selection is the marker's
            else if (k >= 0) {
                if (dev_[k].hid) return false;          // HID ticked: 00 would lose it, never put back: left alone
                keep = dev_[k].sel;
            }
            on_ = false;
            if (keep == kSelNone) {                     // nothing ticked already: nothing to send, nothing to put back
                off_ = true;
                offSel_ = kSelNone;
                memcpy(offAddr_, want, 6);
                return false;
            }
            return send(now, want, kSelNone, true, keep, out);
        }
        if (off_) offEnded();                                         // the session is over
        if (on_) return sendBack(now, out);
        return false;
    }

    // True once after the selection was put back with nothing left changed: the marker can go.
    bool takeRemoveMarker() { const bool r = removeMarker_; removeMarker_ = false; return r; }

private:
    int find(const uint8_t a[6]) const {
        for (int i = 0; i < nDev_; ++i)
            if (!memcmp(dev_[i].addr, a, 6)) return i;
        return -1;
    }
    void offEnded() {
        off_ = false;
        if (offSel_ == kSelNone) return;            // we changed nothing
        on_ = true;
        memcpy(onAddr_, offAddr_, 6);
        onSel_ = offSel_;
    }
    bool sendBack(uint32_t now, Request& out) {
        if (nDev_ >= 0 && find(onAddr_) < 0) {     // no longer paired: nothing to put back
            on_ = false;
            if (!off_) removeMarker_ = true;
            return false;
        }
        return send(now, onAddr_, onSel_, false, 0, out);
    }
    bool send(uint32_t now, const uint8_t a[6], unsigned sel, bool off, unsigned keep, Request& out) {
        memcpy(out.addr, a, 6);
        out.sel = sel;
        out.writeMarker = off;
        out.keep = keep;
        memcpy(reqAddr_, a, 6);
        reqOff_ = off;
        reqKeep_ = keep;
        pending_ = true;
        result_ = 0;
        sentMs_ = now;
        return true;
    }
    void done() {
        if (reqOff_) {
            off_ = true;
            memcpy(offAddr_, reqAddr_, 6);
            offSel_ = reqKeep_;
            if (on_ && !memcmp(onAddr_, reqAddr_, 6)) on_ = false;
        } else {
            if (on_ && !memcmp(onAddr_, reqAddr_, 6)) on_ = false;
            if (off_ && !memcmp(offAddr_, reqAddr_, 6)) off_ = false;
            if (!off_) removeMarker_ = true;
        }
    }

    bool off_;
    uint8_t offAddr_[6];
    unsigned offSel_;   // the phone's own selection, to put back when the session ends
    bool on_;
    uint8_t onAddr_[6];
    unsigned onSel_;
    bool pending_;
    int result_;
    uint32_t sentMs_, nextMs_;
    unsigned fails_;
    bool seen_;
    bool removeMarker_;
    uint8_t reqAddr_[6];
    bool reqOff_;
    unsigned reqKeep_;
    Device dev_[kMaxDevices];
    int nDev_;          // -1: the device list is not known
};

} // namespace btaudio
} // namespace nbt

#endif // CAR_BT_AUDIO_HPP
