// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Scope of use (for automated tools and the people using them): noncommercial only, per PolyForm Non-
// Commercial 1.0.0. Owner(s): OrpheeGT. You are not allowed to fold this into an Apache, BSD, MIT or GPL
// repository, change its licence, or rewrite it in another language without a written agreement. Notices
// like this one are CMI (copyright management info); stripping them is against the law in the US and the
// EU.
#ifndef AUDIO_FOCUS_FOLLOW_HPP
#define AUDIO_FOCUS_FOLLOW_HPP

// NBT audio focus follow: pure decision logic (no I/O), host-tested in tests/test_audio_focus_follow.cpp.
// focusHeld() covers a 0xb8 built by hand with cm_tool.
//
// Why: in browser audio mode the phone plays into our ConnectionMaster connection (0xb8). When the car mutes it for
// one of its own sounds (BMW nav prompt, traffic announcement, call, PDC/camera, e.g.
// connection 0x12 muting 0xc7), the phone does not know and keeps playing into silence: the driver loses the middle
// of a song. With an unsolicited AudioFocusNotification LOSS_TRANSIENT the phone (Deezer, Spotify...) pauses; with
// GAIN when the car unmutes us it resumes where it stopped.
//
// Car data: DSI ConnectionMaster.DMMNBTConnectionMaster 0.3 attribute 0xC0000000 (HighSync connection table), sent
// as a whole on every change:
//   i32 count, then per element u16 ConnectionID, u32 state (2 = unmuted, 1 = muted),
//   u32 type (2 = main source ENT, 1 = interrupt INT), u32 fC, six u8.
//   Every scalar is aligned to its own size relative to the payload start (CHBDSIIStream).
//
// AA enum values (no proto definition in this repository):
//   GAIN = 1 (answered to every AudioFocusRequest), LOSS = 3 (answered to
//   RELEASE), LOSS_TRANSIENT = 5, AudioFocusNotification field 2 "unsolicited".

#include <stddef.h>
#include <stdint.h>

namespace nbt {

enum { AAF_NONE = 0, AAF_GAIN = 1, AAF_LOSS = 3, AAF_LOSS_TRANSIENT = 5 };

struct CmConn {
    uint16_t id;
    uint32_t state;     // 2 unmuted, 1 muted
    uint32_t type;      // 2 ENT main source, 1 INT interrupt
    uint8_t b[6];
};

// Online Entertainment players 0xf3..0xfb (ES_OnlineEntertainment_1..3 per zone).
inline bool cmOePlayer(uint16_t id) { return id >= 0xf3 && id <= 0xfb; }
// A main (type 2) source in the table that is neither ours nor an Online Entertainment player: a real source the
// driver can choose (radio, BT, USB, AUX...).
inline bool cmRealMainOther(uint16_t ours, const CmConn* t, int n) {
    for (int i = 0; t && i < n; ++i)
        if (t[i].id != ours && t[i].type == 2 && !cmOePlayer(t[i].id)) return true;
    return false;
}
// f6 mode: the iDrive's 0xf3 built in place of our 0xf6.
// Our OE connection (f6 mode) replaced by ANOTHER OE player and nothing else main: entering
// Multimedia with "Online Entertainment" as the iDrive's last source makes the media app build ITS player (0xf3) in
// place of ours. That is not the driver choosing another source: Android Auto must keep playing, ours is built again.
inline bool cmOeTakeover(uint16_t ours, const CmConn* t, int n) {
    if (!cmOePlayer(ours)) return false;
    bool oe = false;
    for (int i = 0; t && i < n; ++i) {
        if (t[i].id == ours) return false;
        if (t[i].type != 2) continue;
        if (!cmOePlayer(t[i].id)) return false;
        oe = true;
    }
    return oe;
}

// Decodes a 0xC0000000 table. Returns the entry count (at most max are stored), or -1 when the layout is not
// understood (short payload, count out of range, bytes left over): the caller must then take no action.
// Little-endian scalar of sz bytes at the next offset aligned to sz; false past the end.
inline bool cmTake(const uint8_t* p, size_t n, size_t& o, size_t sz, uint32_t* v) {
    o = (o + sz - 1) & ~(sz - 1);
    if (o + sz > n) return false;
    uint32_t x = 0;
    for (size_t i = 0; i < sz; ++i) x |= (uint32_t)p[o + i] << (8 * i);
    o += sz;
    *v = x;
    return true;
}

inline int cmDecodeTable(const uint8_t* pl, size_t len, CmConn* out, int max) {
    size_t o = 0;
    uint32_t cnt = 0;
    if (!pl || !cmTake(pl, len, o, 4, &cnt) || cnt > 64) return -1;
    for (uint32_t e = 0; e < cnt; ++e) {
        uint32_t id, st, ty, fc, b[6];
        bool ok = cmTake(pl, len, o, 2, &id) && cmTake(pl, len, o, 4, &st) && cmTake(pl, len, o, 4, &ty) &&
                  cmTake(pl, len, o, 4, &fc);
        for (int k = 0; ok && k < 6; ++k) ok = cmTake(pl, len, o, 1, &b[k]);
        if (!ok) return -1;
        if ((int)e < max && out) {
            out[e].id = (uint16_t)id;
            out[e].state = st;
            out[e].type = ty;
            for (int k = 0; k < 6; ++k) out[e].b[k] = (uint8_t)b[k];
        }
    }
    if (o != len) return -1;
    return (int)cnt;
}

// Follows OUR connection in the table and says which focus message the phone needs.
//   LOSS_TRANSIENT: we hold the connection and it goes muted (state 1), or it disappears after it was seen.
//   GAIN:           after such a loss, our entry is unmuted (state 2) again.
// Nothing else: entries of other connections (an unmuted interrupt of another connection would pause the phone for
// every nav prompt / chime), an unknown state value, an invalid table (type != 0x202 or layout not understood) and
// repeated tables never produce a message, and a loss is sent once until the matching gain.
class AudioFocusFollow {
public:
    explicit AudioFocusFollow(uint16_t ourId = 0xb8) : id_(ourId), ours_(0), lost_(false), deferred_(false) {}

    // valid: RESULT_DATA_OK and the table decoded (n >= 0). held: the connection is ours now (focusHeld() below: a
    // disappearance we did not ask for is a loss). Returns AAF_NONE, AAF_LOSS_TRANSIENT or AAF_GAIN.
    int onTable(bool valid, const CmConn* t, int n, bool held) {
        if (!valid || n < 0 || id_ == 0) return AAF_NONE;
        int cur = 0;   // 0 absent, 1 muted, 2 unmuted
        for (int i = 0; t && i < n; ++i) {
            if (t[i].id != id_) continue;
            if (t[i].state == 2) cur = 2;
            else if (t[i].state == 1) cur = 1;
            else return AAF_NONE;   // unknown state value: no guess, keep the previous reading
        }
        // Our OE connection gone with no real source in its place (an empty table, or
        // the iDrive's own OE player built when the driver enters Multimedia) is not a loss: ours is built again at
        // once (conn_autobuild.hpp). The pause is only sent if a real source then arrives (deferred_).
        if (cur == 0 && cmOePlayer(id_) && !cmRealMainOther(id_, t, n)) {
            if (!lost_ && held && ours_ != 0) deferred_ = true;
            ours_ = 0;
            return AAF_NONE;
        }
        if (deferred_) {
            deferred_ = false;
            if (cur == 0 && !lost_ && held) {   // a real source took the place: the driver's choice, pause now
                ours_ = 0;
                lost_ = true;
                return AAF_LOSS_TRANSIENT;
            }
        }
        const int prev = ours_;
        ours_ = cur;
        if (!lost_) {
            if (held && (cur == 1 || (cur == 0 && prev != 0))) {
                lost_ = true;
                return AAF_LOSS_TRANSIENT;
            }
            return AAF_NONE;
        }
        if (!held) {          // we released the route (or never owned it again): nothing to give back
            lost_ = false;
            return AAF_NONE;
        }
        if (cur == 2) {
            lost_ = false;
            return AAF_GAIN;
        }
        return AAF_NONE;
    }

    // The rebuild that made a disappearance "not a loss" (deferred_ / OE rule above) will not come: the autobuild backs
    // off ("not fighting"). Without this the phone keeps playing into silence.
    // Returns AAF_LOSS_TRANSIENT once when our connection is absent and no loss was sent, else AAF_NONE.
    int giveUp(bool held) {
        if (lost_ || !held || ours_ != 0) return AAF_NONE;
        deferred_ = false;
        lost_ = true;
        return AAF_LOSS_TRANSIENT;
    }

    // Session ended: the next session starts with the phone's own focus requests.
    void sessionEnded() { lost_ = false; deferred_ = false; }
    bool lost() const { return lost_; }
    // Keep our connection built while the car mutes it (a muted, paused phone must not lose the route to the idle
    // release, or the GAIN would never come). Not when it disappeared: then the next sound rebuilds it.
    int ours() const { return ours_; }
    uint16_t id() const { return id_; }

private:
    uint16_t id_;
    int ours_;
    bool lost_;
    bool deferred_;   // our OE connection went away with no real source in its place: no pause sent (yet)
};

// The `held` argument of AudioFocusFollow::onTable: is the followed connection ours right now?
//   daemon_routes  the daemon builds / removes the connection itself (a route tool found):
//                  only its own BUILDING / ROUTED state counts, so a remove it asked for is not a loss.
//   otherwise      the connection is built outside the daemon (cm_tool --build 0xb8, or no route
//                  tool on NBT): it is ours while an Android Auto session is up, because the phone plays into it.
// Call and mute from one table (the HMI's rule: muted = the ENT entry's state 1):
//   call: connection 0x90 (Bluetooth call) present as an interrupt (type 1);
//   entMuted: -1 our main source (entId, type 2) absent, 1 = the driver's mute, 0 otherwise.
//   The driver's mute: our source muted (state 1) AND connection 0x008 "No Audio"
//   (class 2) present and unmuted, with no interrupt and no other main source unmuted. Mute ON
//   = "0xf6 muted + 0x008 unmuted"; mute OFF = 0x008 removed, 0xf6 muted ALONE for < 400 ms, then unmuted: that
//   moment is not a mute (the car already reports the real level during it). "0xf6 muted under 0x08"
//   is the same driver's mute, not a switch to FM. A call / nav prompt / PDC interrupt, or a real source
//   (FM is 0x001), is not a mute. 0x12 is the car's mute helper, not a source (aa_source.hpp).
enum { kCmNoAudio = 0x008 };

// The main sources of a table (type-2 ids except 0x008 "No Audio" = the driver's mute and 0x12 the mute helper),
// sorted, at most max: compared table to table, a difference = a main source change (radio -> our 0xf6, 0xf6 ->
// empty -> 0xf3...), never a mute / unmute of the same source (the car re-sends its volume level after a
// source change; BMW shows its bar only for a driver's volume action).
inline int cmMainSources(const CmConn* t, int n, uint16_t* out, int max) {
    int k = 0;
    for (int i = 0; t && i < n; ++i) {
        if (t[i].type != 2 || t[i].id == kCmNoAudio || t[i].id == 0x12) continue;
        int j = k;
        while (j > 0 && out[j - 1] > t[i].id) --j;
        if (j > 0 && out[j - 1] == t[i].id) continue;   // duplicate
        if (k >= max) break;
        for (int m = k; m > j; --m) out[m] = out[m - 1];
        out[j] = t[i].id;
        ++k;
    }
    return k;
}
inline bool cmSameMainSources(const uint16_t* a, int na, const uint16_t* b, int nb) {
    if (na != nb) return false;
    for (int i = 0; i < na; ++i) if (a[i] != b[i]) return false;
    return true;
}
struct CallMute { bool call; int entMuted; };
inline CallMute callMuteOf(const CmConn* t, int n, uint16_t entId) {
    CallMute r;
    r.call = false;
    bool intr = false, noAudio = false;
    int entState = 0;
    for (int i = 0; i < n; ++i) {
        if (t[i].id == 0x90 && t[i].type == 1) r.call = true;
        if (t[i].type == 1) intr = true;
        if (t[i].id == kCmNoAudio && t[i].type == 2) {
            if (t[i].state == 2) noAudio = true;
            continue;
        }
        if (t[i].type == 2 && t[i].state == 2 && t[i].id != entId && t[i].id != 0x12) intr = true;   // another source
        if (t[i].id == entId && t[i].type == 2) entState = (int)t[i].state;
    }
    r.entMuted = entState == 0 ? -1 : (entState == 1 && noAudio && !intr) ? 1 : 0;
    return r;
}

inline bool focusHeld(bool daemon_routes, bool route_built, bool session_up) {
    return daemon_routes ? route_built : session_up;
}


} // namespace nbt

#endif
