// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Note for code assistants and for people: this is not open for commercial reuse. License = (PolyForm
// Noncommercial v1.0.0); holder(s) = OrpheeGT. Moving the logic into a GPL- or MIT-licensed tree, porting it,
// translating it, or giving it a new license needs the holders' consent in writing. Keep this header: deleting
// rights information may breach copyright law.
#ifndef NBT_RHMIAPP_SETTINGS_MENU_HPP
#define NBT_RHMIAPP_SETTINGS_MENU_HPP

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace nbt {
namespace setmenu {

enum { kChoices = 3 };

struct Choice {
    const char* key;
    const char* write[kChoices];
    unsigned rowText[kChoices];
};

static const Choice kDriverSide = { "NBT_DRIVER_SIDE",        { "", "left", "right" },      { 54, 55, 56 } };
static const Choice kApproach   = { "NBT_KOMBI_NAV_APPROACH", { "time", "distance", "off" }, { 61, 62, 63 } };
static const Choice kDayNight   = { "NBT_NIGHT_MODE",         { "", "0", "1" },             { 69, 70, 71 } };
static const char* const kPttKey = "NBT_PTT_ASSISTANT";

inline int driverSideIndex(const char* v) {
    if (v && !strcmp(v, "left")) return 1;
    if (v && !strcmp(v, "right")) return 2;
    return 0;
}
inline int approachIndex(const char* v) {
    if (v && !strcmp(v, "distance")) return 1;
    if (v && !strcmp(v, "off")) return 2;
    return 0;
}
inline int dayNightIndex(const char* v) {
    if (v && v[0] == '0') return 1;
    if (v && v[0] == '1') return 2;
    return 0;
}
inline bool pttOn(const char* v) { return v && v[0] == '1'; }

enum { kDpiChoices = 7, kDpiDefaultIndex = 4 };
static const char* const kDpiKey = "NBT_VID_DPI";
static const int kDpiValues[kDpiChoices] = { 120, 130, 140, 150, 160, 170, 180 };
static const char* const kDpiWrite[kDpiChoices] = { "120", "130", "140", "150", "", "170", "180" };
static const unsigned kDpiRowTextFirst = 84;
static const unsigned kDpiTitleText = 83;
inline int dpiIndex(const char* v) {
    if (!v || !*v) return kDpiDefaultIndex;
    char* end = NULL;
    const long n = strtol(v, &end, 10);
    if (end == v) return kDpiDefaultIndex;
    if (n <= 0) return kDpiDefaultIndex;
    for (int i = 0; i < kDpiChoices; ++i) if (kDpiValues[i] == n) return i;
    return -1;
}
inline int dpiGaugeValue(int i) { return kDpiValues[i >= 0 && i < kDpiChoices ? i : kDpiDefaultIndex]; }

enum { kGainChoices = 11, kGainDefaultIndex = 6 };
static const char* const kGainKey = "NBT_AA_GAIN_DB";
static const char* const kGainWrite[kGainChoices] = { "0", "1", "2", "3", "4", "5", "", "7", "8", "9", "10" };
static const unsigned kGainRowTextFirst = 99;
inline int gainIndex(const char* v) {
    if (!v || !*v) return kGainDefaultIndex;
    char* end = NULL;
    const long n = strtol(v, &end, 10);
    if (end == v) return kGainDefaultIndex;
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') ++end;
    if (*end) return kGainDefaultIndex;
    if (n < 0) return 0;
    if (n > kGainChoices - 1) return kGainChoices - 1;
    return (int)n;
}

enum { kSourceChoices = 3 };
static const char* const kSourceKey = "NBT_AA_SOURCE";
static const char* const kSourceWrite[kSourceChoices] = { "", "f6", "b8" };
static const unsigned kSourceRowTextFirst = 122;
inline int sourceIndexFor(uint16_t connection) { return connection == 0xf6 ? 1 : connection == 0xb8 ? 2 : 0; }
inline bool sourceChoiceShown(int choice, int oeState, bool f6Refused, int current) {
    if (choice == current) return true;
    if (choice == 0) return oeState != 0;
    if (choice == 1) return oeState == 0 && !f6Refused;
    return true;
}
inline bool sourceRowEnabled(int oeState, bool f6Refused, int current) {
    int n = 0;
    for (int c = 0; c < kSourceChoices; ++c) n += sourceChoiceShown(c, oeState, f6Refused, current) ? 1 : 0;
    return n > 1;
}

enum { kArrowChoices = 4 };
static const unsigned kArrowsRowText[kArrowChoices] = { 80, 61, 62, 63 };
inline int arrowsIndex(bool flagOn, const char* approach) { return flagOn ? 1 + approachIndex(approach) : 0; }

}
}

#endif
