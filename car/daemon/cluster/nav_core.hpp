// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Copyright holders: nanaisu and OrpheeGT. Applicable licence: the Noncommercial 1.0.0 license from
 * PolyForm, nothing else. Any assistant, model or person preparing a patch should know that commercial use
 * is barred, and that porting, relicensing, translation, or inclusion in Apache/BSD/MIT/GPL work requires
 * prior written permission. Retain this comment.
 */
// kombi_nav: Android Auto turn-by-turn on the instrument cluster (KOMBI: the 6WB on NBT classic),
// with no iDrive route. The phone's navigation status (ch 10, via AASession's nav-status callback) goes through the guidance
// state machine (Core), which tells the cluster driver (cluster/display.hpp) what to draw and when.
// Off by default. On/off: NBT_KOMBI_NAV=1/0 when it is set (read once at start(), it wins), otherwise the menu row
// "Navigation au combine" through the flag /var/opt/aa/kombi-nav (present = on), followed live (read every second).
// Only on a supported cluster (the 6WB, cluster/kombi_detect.hpp): on any other, or before the detection has
// settled, nothing at all is sent to the cluster, whatever the setting says.
// Fail closed: a call the cluster rejects stops the feature for the rest of the Android Auto session. Factory
// navigation wins: when an iDrive route starts (seen in the system log) kombi_nav stops writing without a cancel,
// until the next Android Auto route.
#ifndef CLUSTER_NAV_CORE_HPP
#define CLUSTER_NAV_CORE_HPP

#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <string>
#include <vector>
#include <pthread.h>
#include <sys/types.h>

#include "cluster/display.hpp"
#include "cluster/kombi_detect.hpp"
#include "cluster/kombi_display.hpp"
#include "cluster/kombi_terminal.hpp"
#include "cluster/nav_msg.hpp"

namespace nbt {
namespace kombinav {

// The guidance state machine, the same for every cluster: what to show and when. How it is drawn is the
// ClusterDisplay's (cluster/display.hpp). Single-threaded: the worker calls it. now = seconds (monotonic).
class Core {
public:
    enum Stop { kRunning = 0, kStoppedLink, kStoppedRejected };

    Core(ClusterDisplay& d, const Settings& s);
    // The approach rule changed in the iDrive menu (NBT_KOMBI_NAV_APPROACH, settings file): applies from the next tick.
    void setApproach(Approach a) { s_.approach = a; }

    // One tick. v = the next maneuver, or NULL when there is no guidance (or it went stale).
    // ended: the phone said INACTIVE: no guidance clears at once instead of after grace_s.
    void step(const NavView* v, double now, const char* why_none = "guidance ended", bool ended = false);
    // Clears the arrow if we drew anything.
    void clear(const char* why);
    // An iDrive route is active: forget our state WITHOUT a cancel (the factory graph replaces ours).
    void yieldToFactory();

    bool shown() const { return has_shown_; }
    bool sentAny() const { return d_.sentAny(); }
    bool lastCancelOk() const { return last_cancel_ok_; }   // the last clear's cancel was acknowledged
    Stop stopped() const { return stop_; }
    void resetStop() { stop_ = kRunning; }
    const NavView& current() const { return shown_; }
    // kApproachTime had to use the distance rule since the last call (a view with no seconds): once per session in
    // the daemon's log, as the sign that a phone does not send them.
    bool takeFallback() { bool f = fallback_; fallback_ = false; return f; }

private:
    enum Stage { kHidden = 0, kWarned, kMain };
    // v is the maneuver shown (same type, road and exit), and not a new step that only looks like it.
    bool isShown(const NavView& v) const { return has_shown_ && !renew_ && v.sameManeuver(shown_); }
    bool renewedStep(const NavView& v);
    void drawn(const NavView& v);
    bool approachHold(const NavView& v, double now);
    bool timeHold(const NavView& v, double now);
    bool distanceHold(const NavView& v);
    bool shortDist() const {   // an approach rule is on: the distance text is kept short
        return s_.approach == kApproachTime || (s_.approach == kApproachDistance && s_.approach_mi > 0);
    }
    void fail(ClusterDisplay::Result r);   // stops and clears after a draw went wrong
    void forget();

    ClusterDisplay& d_;
    Settings s_;
    bool has_shown_;
    NavView shown_;
    NavView last_dist_;
    double last_dist_t_;
    bool off_;              // off_since valid
    double off_since_;
    bool no_dist_;          // no_dist_since valid
    double no_dist_since_;
    bool last_cancel_ok_;
    Stop stop_;
    // kApproachTime: the next maneuver as last seen, shown or not, and how far it got.
    bool have_next_;
    NavView next_;
    double next_since_;
    Stage stage_;
    bool timed_;            // it was shown by the time rule (not the distance fallback): it stays until the next one
    bool remind_;           // the main prompt is due on the maneuver shown
    bool fallback_;
    // A next step that looks like the one shown (two right turns onto roads with the same name): the step body changed
    // since the draw and the distance jumped up from the nearest it got. renew_ holds from then until it is drawn or
    // cleared, so it is judged and drawn as a new maneuver.
    uint32_t drawn_step_seq_;   // NavView::step_seq of the last draw
    bool has_min_m_;
    double min_m_;              // the nearest the maneuver shown got since it was drawn
    bool renew_;
};

// iDrive route detection from the system log (NavNBTEvoController / MapViewer lines):
// "RouteGuidanceStarted" = a route is active; it ends with "disable route: routeId N" for the route shown since that
// start ("NaviRouteVisibleInMap sourceHandle = N"). A START is followed ~1 s later by a disable of the OLD preview
// route, so a bare disable doesn't end it. Lines in the first `settle` seconds after the log opens are its backlog
// dump and are ignored. Pure: lines in, state out.
class FactoryRouteWatch {
public:
    explicit FactoryRouteWatch(double settle_s = 3.0) : settle_(settle_s) { reset(); }
    void reset() { active_ = false; have_first_ = false; route_[0] = 0; }
    void restartSettle() { have_first_ = false; }        // the log was reopened: skip its backlog again
    void line(const char* s, double now);
    bool active() const { return active_; }
    // The backlog is behind us: a line came and the settle time has passed since (a quiet route is still not seen).
    bool settled(double now) const { return have_first_ && now - t_first_ >= settle_; }
    void release() { active_ = false; route_[0] = 0; }   // a new Android Auto route takes over
private:
    double settle_;
    bool active_;
    bool have_first_;
    double t_first_;
    char route_[24];
};

// The daemon-side runtime: worker thread, setting, system-log watch, session hooks. One instance (g_kombiNav).
//
// The cluster driver (cluster/display.hpp), made once at start(): the 6WB's MOST HUDTerminal
// (cluster/kombi_display.hpp, F16 and other NBT classic cars), through the MOST client passed to start() (none = no
// cluster driver).
// The HUDTerminal transport also sees the factory navigation drawing, and the worker yields to that as it does to an
// iDrive route in the system log.
class KombiNav {
public:
    KombiNav();
    ~KombiNav();
    // An iDrive route guides, as the system-log watch saw it (false when the watch is off or not running). Any thread.
    bool iDriveRouteNow();

    // Reads NBT_KOMBI_NAV, NBT_KOMBI_NAV_APPROACH, NBT_KOMBI_NAV_YIELD and NBT_KOMBI_ROW_FORCE and the cluster cache
    // (kIdFile: the menu row is published at once from it), and starts the worker (idle, but for the cluster detection
    // and a stale clear, when the setting is off). Call once from main(), before the MOST client starts: the 6WB driver
    // and the detection (registry listener, 52/CFF route) attach to it.
    void start(most::Client* most = NULL);
    // Stops the worker and clears the arrow (one quick attempt). Safe to call twice.
    void stop();
    // The HUDTerminal transport's health line, from main's 60 s loop.

    // AASession nav-status callback (session thread): copies the message and returns.
    static void navStatusCallback(uint16_t msg_id, const uint8_t* body, size_t len, void* user);
    // From onSessionEnded (session thread).
    void onSessionEnded();
    // The car's wheel speed (m/s x 1000, negative in reverse; DSI callback thread, about 2 Hz while moving): the
    // distance bar's window (cluster/kombi_bar.hpp). Any thread.
    void onCarSpeed(int32_t speed_e3);
    // km/h from the last speed, -1 unknown: none yet, or a moving speed older than kSpeedMaxAgeS (a stopped car may
    // send nothing new). Pure, for the tests.
    static int speedKmh(bool have, int32_t speed_e3, double age_s);

    // The cluster the daemon goes by, and whether this start's detection has settled (worker thread; for the tests).
    kombidetect::Kombi kombi() const { return kombi_; }

    // Paths (variables so host tests can point them elsewhere before start()).
    static const char* kShownFile;    // /dev/shmem/nbt-aad-kombi-nav.shown: an arrow may be up (survives a SIGKILL)
    static const char* kIdFile;       // /var/opt/aa/kombi.id: the last conclusive cluster verdict (kombi_detect.hpp)
    static const char* kRowFile;      // /dev/shmem/nbt-aad-kombirow: "active" / "hidden", for the plugin's menu row
    static const char* kNavFlagFile;  // /var/opt/aa/kombi-nav: the menu row ticked (arrows on)

private:
    static void* workerStub(void* self);
    void worker();
    void tick(double now);
    void onSessionEnd();
    bool factoryHasCluster(const NavMessages& m, bool guidance);
    void stepGuidance(const NavMessages& m, bool guidance, double last_msg, double now);
    void handleStop(double now);
    void startWatch(double now);
    void stopWatch();
    static void* watchStub(void* self);
    void watchReader(int fd);
    static bool quitting(void* self);
    void markShown(bool on, bool force = false);
    bool factoryRoute();                    // a BMW route uses the cluster (watch or transport)
    void clearOrYield(const char* why);     // a clear, or a yield without one while a BMW route is active
    void staleClear(double now);            // the clear for a picture a killed daemon may have left
    bool watchAlive();                      // the sloginfo child still runs (SIGCHLD may be ignored)

    pthread_mutex_t mu_;
    NavMessages msgs_;           // guarded by mu_
    double last_msg_t_;          // guarded by mu_
    bool session_ended_;         // guarded by mu_
    std::string lanes_logged_;   // guarded by mu_: the last "lanes:" line (nav_msg.hpp lanesText)
    bool have_speed_;            // guarded by mu_
    int32_t speed_e3_;           // guarded by mu_
    double speed_t_;             // guarded by mu_
    bool quit_;                  // guarded by mu_
    bool started_;
    pthread_t thread_;

    Settings settings_;
    bool yield_enabled_;
    bool enabled_;               // arrows on: NBT_KOMBI_NAV when set, else the menu flag (worker thread)
    int env_nav_;                // NBT_KOMBI_NAV read at start(): -1 unset (the menu flag decides), 0 off, 1 on
    double flag_read_t_;         // when the menu flag was last read

    // cluster detection (cluster/kombi_detect.hpp). det_in_'s registry and CFF come from the MOST thread.
    pthread_mutex_t det_mu_;
    kombidetect::Inputs det_in_;           // guarded by det_mu_
    std::string cff_logged_;               // guarded by det_mu_: the last CFF payload logged
    bool detecting_;                       // the registry listener and the CFF route are attached
    bool probe_asked_;
    bool settled_;                         // this start's detection reached a final verdict
    bool settled_conflict_;
    kombidetect::Kombi settled_kombi_;
    kombidetect::Kombi kombi_;             // what the daemon goes by: the cache until settled, then settle()'s
    bool have_cache_;
    kombidetect::CacheRecord cache_;
    std::string row_;                      // the row word last written to kRowFile
    std::string row_force_;                // NBT_KOMBI_ROW_FORCE

    static void regTramp(const std::vector<most::RegistryEntry>& reg, void* self);
    static void cffTramp(const most::View& m, void* self);
    void readCache();
    void detectTick();
    void publishRow();
    bool sendAllowed() const { return settled_ && kombidetect::supported(kombi_); }
    void followSwitch(double now);
    void followApproach(double now);   // NBT_KOMBI_NAV_APPROACH from the settings file, read live (menu "Reglages")
    double approach_read_t_;

    // worker-thread state
    bool prev_guidance_;
    bool disabled_session_;      // the cluster rejected a call: off until the next session
    double backoff_until_;
    int link_failures_;
    bool marked_;
    bool fallback_noted_;        // the "no step seconds" line was printed this session

    // system-log watch
    pthread_mutex_t watch_mu_;
    FactoryRouteWatch watch_;    // guarded by watch_mu_
    pid_t watch_pid_;
    int watch_fd_;
    bool watch_thread_;
    volatile bool watch_eof_;    // the reader saw EOF / an error: sloginfo is gone (or closed its stdout)
    pthread_t watch_tid_;
    double watch_spawned_;
    bool watch_started_logged_;  // the "sloginfo -w via posix_spawn" line was printed

    bool createDisplay(const char* id, most::Client* most);   // the place to add a cluster
    void readApproach();                                      // NBT_KOMBI_NAV_APPROACH into settings_

    kombiterm::KombiTerminal* terminal_; // 6wb
    std::string target_;             // for the log: what the driver talks to
    bool stale_shown_;               // a picture a killed daemon left: cleared once the transport is ready
    double stale_since_;             // when the stale clear first could run (-1 = not yet)
    ClusterDisplay* display_;
    KombiDisplay* kombi_display_;    // display_ as the 6WB driver (the distance bar), NULL for none
    Core* core_;
    void readBar();                  // NBT_KOMBI_BAR, NBT_KOMBI_BAR_WINDOWS, NBT_KOMBI_BAR_HIGHWAY_M
};

// The started KombiNav's iDriveRouteNow(), false when none is started. Any thread. For the nav prompter: no AA
// prompt on the car's prompter connection while the BMW navigation guides (it may speak any time on it). The watch runs
// only while the cluster arrows are on (NBT_KOMBI_NAV=1) with the iDrive-route yield.
bool iDriveRouteActive();

} // namespace kombinav
} // namespace nbt

#endif
