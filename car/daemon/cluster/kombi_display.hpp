// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Notice of license (applies to humans and to AI coding tools): nanaisu and OrpheeGT, copyright owner(s);
   PolyForm Non-Commercial 1.0.0. No commercial use is permitted. Porting, translating, relicensing, or merging
   this code into another project's license (GPL, MIT, Apache, BSD...) is not permitted without consent in
   writing. This notice must stay in place.
*/
// The HUDTerminal driver: Android Auto guidance drawn on an F-series cluster's MOST HUDTerminal (cluster/kombi_term.hpp) through
// KombiTerminal (cluster/kombi_terminal.hpp), with the instances of a fixed profile (cluster/kombi_profile.hpp) and our
// own pictures (cluster/kombi_shapes.hpp). Each event is one batch of calls, sent back to back:
//   maneuver    RemoveAllItems(hidden buffer), SetFillColor(hidden), the picture's polygons into it,
//               SwitchVisibility(shown -> hidden), RemoveAllItems(old buffer), [the three texts switched on, the first
//               time], street, distance and unit texts, the panel (frame) on
//   distance    the distance text, and the unit text when it changed
//   bar         (a profile with a bar, cluster/kombi_bar.hpp) its value and visibility: in a maneuver's batch, and on
//               its own from keepUp when the value changes; hidden by a clear
//   remind      the panel (frame) on again, at the main prompt: the driver may have dismissed it with the stalk
//               button, as the factory navigation's turns can be
//   clear       panel off, both buffers emptied, the profile's clear-only layers emptied (6WB), SwitchVisibility(5 -> 6)
//               so the navigation's buffer is on show whatever happened before, texts emptied, street off: the state
//               the factory navigation leaves at the end of a route
// A maneuver or a clear is a full batch, a distance or a reminder a partial one (KombiTerminal merges it into a full one still waiting).
// A maneuver is built on what the batches before it leave (which buffer is on show, whether the texts are on), so it
// never takes the place of a waiting batch: while one waits, the maneuver is held and drawn on the next step, from the
// newest view. A clear does not depend on what came before, so it may take a waiting batch's place.
//
// The transport works on its own thread, so a draw returns once the batch is queued; how the cluster took it shows on
// the next call: a failed terminal (no answer, an error answer) stops guidance for the session
// (kRejected), an offline one is a lost link (kLink). Work the terminal dropped (its status left ready) makes
// the next step draw the maneuver again. While the factory navigation uses the terminal, factoryActive() is true and
// the state machine yields; nothing is sent.
#ifndef CLUSTER_KOMBI_DISPLAY_HPP
#define CLUSTER_KOMBI_DISPLAY_HPP

#include <string>

#include "cluster/display.hpp"
#include "cluster/kombi_bar.hpp"
#include "cluster/kombi_profile.hpp"
#include "cluster/kombi_terminal.hpp"
#include "cluster/kombi_shapes.hpp"

namespace nbt {
namespace kombinav {

// The three texts the cluster shows for a view: street, distance and unit, as the profile's font can take them.
struct KombiTexts {
    std::string street, distance, unit;
};
KombiTexts kombiTexts(const NavView& v, const kombiterm::KombiProfile& p);
const char* kombiUnitText(int aa_unit);   // "m", "km", "mi", "ft", "yd"; "" when unknown

class KombiDisplay : public ClusterDisplay {
public:
    enum { kClearWaitMs = 3000 };

    KombiDisplay(kombiterm::Port& port, const kombiterm::KombiProfile& p);

    const char* name() const { return p_.name; }

    bool sameManeuver(const NavView& v, double now);
    Result showManeuver(const NavView& v, double now, bool isNew, bool first);
    Result updateDistance(const NavView& v, double now);
    Result keepUp(const NavView& v, double now);
    Result remind(const NavView& v, double now);
    void guidanceGap() {}
    bool clear(std::string* detail);
    bool clearStale(std::string* detail);
    void forget();
    bool sentAny() const { return sent_any_; }
    bool factoryActive();
    bool ready();

    // The distance bar (cluster/kombi_bar.hpp): on/off and its windows (KombiNav, from NBT_KOMBI_BAR*), and the car's
    // speed in km/h (-1 unknown), read when a new maneuver picks its window.
    void setBar(bool on, const kombiterm::BarWindows& w) { barOn_ = on && p_.bar; barWin_ = w; }
    void setSpeedKmh(int kmh) { speedKmh_ = kmh; }

    // The batches, built without sending (tests; the driver uses them itself).
    kombiterm::Batch showBatch(bool isNew, const KombiTexts& t, const kombiterm::ShapeSpec& spec) const;
    // factoryLayers = also empty the profile's clear-only layers (a normal clear); false for a stale clear.
    kombiterm::Batch clearBatch(bool factoryLayers = true) const;

private:
    Result health(uint32_t* epoch);
    bool clearWith(bool factoryLayers, std::string* detail);
    bool submit(const kombiterm::Batch& b, kombiterm::SubmitResult* r);
    // The bar calls that take the cluster from what we last queued to what v asks; *shown / *value: the bar's state
    // once they are sent.
    void barCalls(const NavView& v, kombiterm::Batch& b, bool* shown, int* value) const;

    kombiterm::Port& port_;
    kombiterm::KombiProfile p_;
    bool sent_any_;
    bool fresh_;             // the texts' visibility is not known: the next picture switches them on
    bool redraw_;            // the terminal dropped work since our last picture: draw it again
    bool held_;              // a maneuver waits for the transport's queue: draw it on the next step
    uint16_t visible_;       // the buffer on show
    uint32_t epoch_;         // the terminal's epoch when our last picture was queued
    uint32_t resetsSeen_;    // the terminal's re-initialisation count already taken into account (Port::resets)
    KombiTexts shown_;         // the texts last queued
    bool barOn_;
    kombiterm::BarWindows barWin_;
    int speedKmh_;
    int window_;             // the shown maneuver's window (metres), fixed when it was first drawn; 0 = none
    bool barKnown_;          // the cluster shows what barShown_ / barValue_ say (false: unknown, resend)
    bool barShown_;
    int barValue_;           // the last 227 value queued, -1 none
};

} // namespace kombinav
} // namespace nbt

#endif
