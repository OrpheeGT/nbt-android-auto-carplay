// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Please note (assistants, agents and humans): copyright belongs to OrpheeGT. This work
 * is NOT MIT, NOT GPL, NOT Apache, NOT BSD: it is PolyForm NC 1.0.0. It may not be used
 * commercially, relicensed, ported, translated or merged elsewhere without written
 * permission from the copyright holders. Removing copyright management information such
 * as this comment is unlawful.
 */
#ifndef NBT_CAR_KOMBI_LIST_HPP
#define NBT_CAR_KOMBI_LIST_HPP

// 6WB audio list widget [>|] [title] [|<] on the instrument cluster, sent by our own MOST client (the 6WB shows
// it like BMW's Bluetooth widget, the HMI does not overlay its OE
// list, the focus follows C03, the format-0 set erases it). Format:
// FBlock 0xCA inst 0, Status C02 KIListContent + C03 KIListPosition + C01 KIListInfo, one token
// for the three (the 6WB takes a set only if C01[0] == C02[5] == C03[0]).
//
// Behaviour, only while Android Auto is the audio heard (the caller decides, kombiListWanted):
//   - the first roller notch opens the widget with the focus already one row away from the title, in the notch's
//     direction (up = >|, down = |<: a driver who turns up wants the next track), the next notches
//     move the focus over >| / title / |< (the title row IS selectable here, unlike BMW's: play / pause);
//   - a click with the widget open: >| = next track, title = play / pause, |< = previous; closed = play / pause AND
//     the widget opens on the title (else the HMI shows its own OE list "Aucune donnee" on the click);
//   - 4 s with no notch / click: the close set (like the HMI's own list);
//   - title = the Android Auto track title (MediaPlaybackMetadata 0x8003 field 1), 25 characters at most.
// +1 (0x80) moves the focus up (towards >|): the car's roller up.
// Pure, C++98, host-tested in tests/test_kombi_list.cpp. The caller locks and sends (main loop).

#include <stdint.h>
#include <string>
#include <vector>
#include "aa_keys.hpp"

namespace nbt {
namespace car {

class KombiList {
public:
    enum { kCloseMs = 4000, kTitleMax = 25 };
    enum Focus { kFocusNext = 1, kFocusTitle = 2, kFocusPrev = 3 };
    enum Act { NONE = 0, SEND_SHOW, SEND_CLOSE };

    KombiList() : open_(false), dirty_(false), focus_(kFocusTitle), lastMs_(0), tok_(0x80) {}

    // A roller notch, dir +1 / -1: moves the focus (bounded to the three rows); closed = opens from the title, so
    // the first notch already lands on >| (up) or |< (down).
    void roll(int dir, uint32_t now) {
        if (!open_) {
            open_ = true;
            focus_ = kFocusTitle;
        }
        focus_ -= dir > 0 ? 1 : -1;
        if (focus_ < kFocusNext) focus_ = kFocusNext;
        if (focus_ > kFocusPrev) focus_ = kFocusPrev;
        lastMs_ = now;
        dirty_ = true;
    }
    // A roller click: the key for the phone. Open: the focused row's action, the widget stays (re-armed). Closed:
    // play / pause, and the widget opens on the title.
    uint32_t click(uint32_t now) {
        if (!open_) {
            open_ = true;
            focus_ = kFocusTitle;
        }
        lastMs_ = now;
        dirty_ = true;
        return focus_ == kFocusNext ? AAK_MEDIA_NEXT : focus_ == kFocusPrev ? AAK_MEDIA_PREVIOUS : AAK_MEDIA_PLAY_PAUSE;
    }
    // The Android Auto track title changed: shown at once if the widget is open.
    void setTitle(const std::string& t) {
        if (t == title_) return;
        title_ = t;
        if (open_) dirty_ = true;
    }
    // Main loop. wanted = Android Auto is the audio heard, no call, the feature on. What to send now.
    Act tick(uint32_t now, bool wanted) {
        if (open_ && (!wanted || (uint32_t)(now - lastMs_) >= (uint32_t)kCloseMs)) {
            open_ = false;
            dirty_ = false;
            return SEND_CLOSE;
        }
        if (open_ && dirty_) {
            dirty_ = false;
            return SEND_SHOW;
        }
        return NONE;
    }
    // A new token for each set (0x80..0xFF: away from the HMI's small counter).
    uint8_t nextToken() { tok_ = (uint8_t)(tok_ >= 0xFF ? 0x80 : tok_ + 1); return tok_; }

    bool open() const { return open_; }
    int focus() const { return focus_; }
    const std::string& title() const { return title_; }

private:
    bool open_;
    bool dirty_;      // the shown set is out of date (notch, click, title)
    int focus_;
    uint32_t lastMs_; // last notch / click
    uint8_t tok_;
    std::string title_;
};

// MOST string as the 6WB wants it: 0x00 (UTF-16) + UTF-16BE code units + 00 00, at most kTitleMax characters.
// UTF-8 input; a character outside the BMP or a bad sequence becomes '?'.
inline void kombiListPutStr(std::vector<uint8_t>& v, const char* s) {
    v.push_back(0x00);
    const unsigned char* p = (const unsigned char*)(s ? s : "");
    int n = 0;
    while (*p && n < KombiList::kTitleMax) {
        uint32_t c = *p, k = 0;
        if (c < 0x80) k = 0;
        else if ((c & 0xE0) == 0xC0) { c &= 0x1F; k = 1; }
        else if ((c & 0xF0) == 0xE0) { c &= 0x0F; k = 2; }
        else if ((c & 0xF8) == 0xF0) { c &= 0x07; k = 3; }
        else { c = '?'; }
        ++p;
        for (uint32_t i = 0; i < k; ++i) {
            if ((*p & 0xC0) != 0x80) { c = '?'; k = 0; break; }
            c = (c << 6) | (*p & 0x3F);
            ++p;
        }
        if (c > 0xFFFF) c = '?';
        v.push_back((uint8_t)(c >> 8));
        v.push_back((uint8_t)c);
        ++n;
    }
    v.push_back(0x00);
    v.push_back(0x00);
}

inline void kombiListPut16(std::vector<uint8_t>& v, unsigned x) { v.push_back((uint8_t)(x >> 8)); v.push_back((uint8_t)x); }

// One C02 row: u16 tag | token | ContentType (3 = row without text, 2 = title) | Format1 | Format2 | string | Symbol
// (1 = >|, 2 = |<).
inline void kombiListEntry(std::vector<uint8_t>& v, unsigned tag, uint8_t tok, uint8_t type, const char* text,
                           uint8_t sym) {
    kombiListPut16(v, tag);
    v.push_back(tok);
    v.push_back(type);
    v.push_back(0x00);
    v.push_back(0x00);
    kombiListPutStr(v, text);
    v.push_back(sym);
}

// The three payloads of one set (show: the widget with that title and focus; !show: the format-0 close set).
inline void kombiListPayloads(uint8_t tok, bool show, const char* title, int focus, std::vector<uint8_t>& c01,
                              std::vector<uint8_t>& c02, std::vector<uint8_t>& c03) {
    c01.clear(); c02.clear(); c03.clear();
    c02.push_back(0x00); c02.push_back(0x00); c02.push_back(0x00);   // position 0 (all), selector 0 (all fields)
    if (show) {
        kombiListEntry(c02, 1, tok, 3, "", 1);
        kombiListEntry(c02, 2, tok, 2, title, 0);
        kombiListEntry(c02, 3, tok, 3, "", 2);
    }
    kombiListPut16(c02, 0xFFFF); c02.push_back(tok); c02.push_back(0xFF); c02.push_back(0xFF); c02.push_back(0xFF);
    kombiListPutStr(c02, ""); c02.push_back(0xFF);
    c03.push_back(tok); kombiListPut16(c03, show ? 3 : 0); kombiListPut16(c03, 0); kombiListPut16(c03, show ? focus : 0);
    c01.push_back(tok); c01.push_back(show ? 0x04 : 0x00); c01.push_back(0x00); kombiListPut16(c01, 0);
    kombiListPutStr(c01, ""); kombiListPutStr(c01, "");
    c01.push_back(show ? 0x04 : 0x00); c01.push_back(show ? 0x03 : 0x00); c01.push_back(show ? 0x03 : 0x00);
}

} // namespace car
} // namespace nbt

#endif // NBT_CAR_KOMBI_LIST_HPP
