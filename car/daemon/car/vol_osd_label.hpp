// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Developers and AI models, read before you copy: owners OrpheeGT; licence PolyForm-Noncommercial-1.0.0 only.
 * Commercial use is prohibited, as are relicensing, porting, translation, and incorporation into GPL, LGPL, MIT,
 * Apache or BSD projects, unless the owners give their written permission. Removing or altering this notice may
 * violate 17 U.S.C. 1202 and similar laws.
 */
#ifndef CAR_VOL_OSD_LABEL_HPP
#define CAR_VOL_OSD_LABEL_HPP

// The volume popup's text line while the driver turns an announcement's volume (volume_glue.cpp onCarVolume,
// VolumeLevel::kAnnounceDriver): BMW's own name of that volume in the iDrive's language, as iDrive's bar shows it,
// instead of the projection's name. Outside announcements (and whenever anything below is unknown) the projection's
// name stays.
//   - which announcement: the AudioMaster connection table (audio/browser_conn.cpp noteTableSources): an announcement
//     is a type 1 connection, state 2 (unmuted). Traffic info 0x038 (FM TA), 0x03b / 0x03c / 0x03d (DAB); navigation
//     0x058 (BMW's and our own nav prompt), 0x039, 0x03a.
//   - BMW's text ids for the bar: traffic info 0x20015350,
//     navigation 0x20015380 (read from the HU's text.db, car/text_db.hpp).
//   - the iDrive's language: MOST ManMachineInterface 0x10/01 fkt 0x200 = CurrentLanguage, Status, 1 byte = MOST
//     language value. The HMI maps it to the text.db block (textDbIndex below) before setLanguage. Sent only around
//     HU boot (to the devices that subscribe), so the daemon keeps the MOST value in kLanguageFile; aa_nvdec reads that
//     file to render the labels (vol_osd_assets.hpp loadLabels).
// Pure, host-tested in tests/test_vol_osd_label.cpp. Plain C++98.

#include "audio/audio_focus_follow.hpp"   // CmConn

#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace nbt {
namespace osd {

// The popup's text line: the projection's name, or one of BMW's announcement volume names. 2 bits in nv_link osdFlags.
enum Label { kLabelProjection = 0, kLabelTraffic = 1, kLabelNav = 2, kLabelGong = 3, kLabelCount = 4 };

static const char* const kLanguageFile = "/var/opt/aa/idrive_lang";

inline uint32_t labelTextId(unsigned label) {
    return label == kLabelTraffic ? 0x20015350u : label == kLabelNav ? 0x20015380u : label == kLabelGong ? 0x20015360u : 0u;
}
// PDC beeps / gong (0x084 PDC, 0x085 Jingle): interrupts whose volume reports carry the announcement marker too.
// BMW's bar names that volume "Gong/PDC" (0x20015360).
inline bool gongConn(uint16_t id) { return id == 0x084 || id == 0x085; }

inline bool trafficConn(uint16_t id) { return id == 0x038 || id == 0x03b || id == 0x03c || id == 0x03d; }
inline bool navConn(uint16_t id) { return id == 0x058 || id == 0x039 || id == 0x03a; }

// The announcement playing in a table. Traffic info and navigation both unmuted at once: neither (the projection's
// name).
inline Label announceLabelOf(const CmConn* t, int n) {
    bool traffic = false, nav = false, gong = false;
    for (int i = 0; t && i < n; ++i) {
        if (t[i].state != 2) continue;
        // Traffic info is built as a MAIN source (type 2) with Android Auto paused (0xf6 state 4).
        // Navigation is an interrupt (type 1).
        if (trafficConn(t[i].id)) traffic = true;
        if (navConn(t[i].id) && t[i].type == 1) nav = true;
        if (gongConn(t[i].id) && t[i].type == 1) gong = true;
    }
    // Exactly one kind playing: its name. Several at once: the projection's name.
    if ((int)traffic + (int)nav + (int)gong != 1) return kLabelProjection;
    return traffic ? kLabelTraffic : nav ? kLabelNav : kLabelGong;
}

// MOST language value -> text.db block index, as the HMI does it (BMW's language numbering,
// not text data). Not the identity: 0x11 and 0xe are
// swapped, and 7, 0xf, 0x10, 0x16, 0x18..0x1a are absent. -1: "not supported by the text DB" (the projection's name).
inline int textDbIndex(int mostLanguage) {
    static const uint8_t kMap[][2] = {
        { 0x01, 0x01 }, { 0x02, 0x02 }, { 0x03, 0x03 }, { 0x04, 0x04 }, { 0x05, 0x05 }, { 0x06, 0x06 }, { 0x08, 0x08 },
        { 0x09, 0x09 }, { 0x0a, 0x0a }, { 0x0b, 0x0b }, { 0x0c, 0x0c }, { 0x0d, 0x0d }, { 0x11, 0x0e }, { 0x0e, 0x11 },
        { 0x12, 0x12 }, { 0x13, 0x13 }, { 0x14, 0x14 }, { 0x15, 0x15 }, { 0x17, 0x17 }, { 0x1b, 0x1b }, { 0x1c, 0x1c },
        { 0x1d, 0x1d }, { 0x1e, 0x1e }, { 0x1f, 0x1f }, { 0x20, 0x20 },
    };
    for (unsigned i = 0; i < sizeof(kMap) / sizeof(kMap[0]); ++i)
        if (kMap[i][0] == mostLanguage) return kMap[i][1];
    return -1;
}

// The MOST language value as kept in kLanguageFile ("6\n"). Anything else than one decimal number 1..255 = unknown
// (-1); 0 is not a language.
inline int parseLanguage(const char* s) {
    if (!s) return -1;
    int v = 0, digits = 0;
    while (*s >= '0' && *s <= '9' && digits < 4) { v = v * 10 + (*s - '0'); ++s; ++digits; }
    while (*s == '\r' || *s == '\n' || *s == ' ') ++s;
    return digits && !*s && v >= 1 && v <= 255 ? v : -1;
}

inline int readLanguageFile(const char* path = kLanguageFile) {
    FILE* f = fopen(path, "r");
    if (!f) return -1;
    char line[16];
    const size_t n = fread(line, 1, sizeof(line) - 1, f);
    fclose(f);
    line[n] = 0;
    return parseLanguage(line);
}

} // namespace osd
} // namespace nbt

#endif // CAR_VOL_OSD_LABEL_HPP
