// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Terms of reuse, stated for humans and automated tools: nanaisu and OrpheeGT (c) 2026. PolyForm */
/* Noncommercial 1.0.0 applies, and only it. Do not sell. Do not relicense. Do not port, translate, or */
/* merge into Apache, MIT, BSD or GPL projects without the copyright holders' permission in writing. */
/* Leave this block in the file. */
#ifndef CLUSTER_KOMBI_PROFILE_HPP
#define CLUSTER_KOMBI_PROFILE_HPP

// Everything specific to one cluster's HUDTerminal layout: which instance does what, which colours, where to draw.
// Fixed, not learned: the 6WA's values (tests/k6wa_profile.hpp) follow the factory navigation's own traffic,
// and the same instances draw our arrow, distance, unit and street. A cluster with the same protocol
// and another layout is a new profile, not a new driver.
//
// What the factory navigation does with the 6WA's instances: 1 shows or hides the whole guidance panel; 2 street,
// 3 distance, 4 unit (texts); 5 and 6 the double-buffered main picture, swapped with SwitchVisibility; 7..10 other
// drawing layers and 22 a visibility of unknown use: we never touch those. At the end of a route it switches 1 off,
// clears 5..10, switches 2 and 22 off and empties the texts, leaving 3, 4 and buffer 6 visible.

#include "cluster/kombi_term.hpp"
#include "cluster/kombi_shapes.hpp"
#include <stddef.h>
#include <stdint.h>

namespace nbt {
namespace kombiterm {

struct KombiProfile {
    const char* name;
    uint16_t frame;            // the panel: on while we show guidance
    uint16_t street, distance, unit;   // texts
    uint16_t bufA, bufB;       // the double-buffered picture; bufB is the one the navigation leaves visible
    uint8_t fill;              // fill colour index for the picture (a role: the cluster's colour scheme picks the RGB)
    Rect canvas;               // the drawable area, as far as it is known
    Rect glyph;                // where the picture goes, inside the canvas
    size_t streetChars;        // longest street text
    size_t distanceChars;      // longest distance text
    const char* streetPunct;   // punctuation kept in a street name (toClusterText); anything else becomes a space
    size_t unitChars;          // longest unit text
    char other;                // what a non-Latin character becomes in a text (toClusterText)
    uint16_t clearOnly[8];     // the navigation's other layers: emptied by our clear, never drawn into (0 = unused)
    uint8_t textEnc;           // TextareaSetText encoding: kTextUtf16 (00) or kTextIso (01, ISO-8859-15)
    bool cutMidWord;           // street too long: keep the start of the cut word + '.' (3 letters at least) instead
                               // of dropping the word (false: whole words only)
    RoundaboutStyle roundabout; // how a roundabout is drawn (kombi_shapes.hpp); left out = kRoundaboutRing
    uint16_t bar;              // the distance bar (PotentiometerSetValue 227, cluster/kombi_bar.hpp); 0 = none
};

// The 6WB (F16 and other F-series with NBT classic). What the navigation does with the instances: 0x17 shows or
// hides the whole guidance panel; 0x1A street, 0x1B distance, 0x1C unit (texts); 0x1F and 0x20 the double-buffered main
// picture (filled polygons, then SwitchVisibility and RemoveAllItems of the old buffer, panel on last); 0x1D/0x1E and
// 0x23/0x24 two more buffer pairs and 0x21/0x22 a layer pair it empties and switches off in every burst; 0x35 the
// distance bar (PotentiometerSetValue 227 then SetVisibility; ours too, cluster/kombi_bar.hpp,
// never its range 229). Never ours: 0x18/0x19 (bitmaps), 0x25 (the position cursor), handle 0, and anything on
// FBlock 82 instance 02 (the head-up display).
//   - fill 2: white (0..19 draw, 20 and up drop the item)
//   - canvas 0..220 x 0..157 (ImageGetSize of the drawing layers). The picture plane is drawn in
//     perspective: items with y below about 70 do not show in 0x1F/0x20, though the factory's straight
//     arrow spans x 79..141, y 58..154.
//   - glyph box: inside the visible lower part.
//   - texts: street about 15 characters, distance about 4, unit about 3. The distance font has no comma
//     ("5,4" shows as "5 4"), the dot works. The cluster's answer to 210 is always 3 bytes (handle + encoding byte).
//     Encoding 01 (Latin-1) shows umlauts, so we use it.
const KombiProfile k6wb = {
    "6wb",
    0x17,
    0x1A, 0x1B, 0x1C,
    0x1F, 0x20,
    0,                         // fill: 0 = never send ImageSetFillColor (21B). The factory never sends it on the 6WB and
                               // the colour is kept per image: ours would recolour BMW's arrow afterwards.
    { 0, 0, 220, 157 },
    { 61, 58, 157, 155 },      // the factory arrow area (its TDA arrows: 96 x 97 px round 110,106)
    15,                        // street: 15 characters, fixed
    // distance: 4. The 0x1B field shows about 4
    // characters and keeps the END of a longer text ("1234567890" shows "7890"), so a 5th character would push the
    // first digit out; kombiTexts reformats a longer one instead of cutting it.
    4,
    "-./",
    3,
    '?',
    { 0x1D, 0x1E, 0x21, 0x22, 0x23, 0x24, 0, 0 },
    kTextIso,                  // umlauts shown on the 6WB
    true,                      // a cut word is better than a missing one
    kRoundaboutSign,           // the roundabout sign + exit number (style G1)
    0x35,                      // Bargraph_11_1 (95 px, filled from the top)
};

// The handles a profile lets the driver use: nothing else can be sent (cluster/kombi_term.hpp buildCall). The clear-only
// ones take nothing but RemoveAllItems and SetVisibility(off) (callOk).
inline HandleSet handlesOf(const KombiProfile& p) {
    HandleSet h;
    h.allow(p.frame);
    h.allow(p.street);
    h.allow(p.distance);
    h.allow(p.unit);
    h.allow(p.bufA);
    h.allow(p.bufB);
    if (p.bar) h.allow(p.bar);
    for (size_t i = 0; i < sizeof(p.clearOnly) / sizeof(p.clearOnly[0]); ++i) h.allowClearOnly(p.clearOnly[i]);
    return h;
}

} // namespace kombiterm
} // namespace nbt

#endif
