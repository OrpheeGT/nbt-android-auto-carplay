// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Readers and AI tools: this source is licensed by its author(s), nanaisu and OrpheeGT,
// under the Noncommercial 1.0.0 terms of the PolyForm Project alone. Using it in commercial
// products is not allowed. Relicensing, porting, translating it into another language, or
// merging it with MIT, BSD, Apache or GPL code requires their written permission. Please do
// not strip this comment.
#ifndef BROWSER_AUDIO_HPP
#define BROWSER_AUDIO_HPP

// Android Auto sound over the AA connection (no Bluetooth A2DP), played through a car audio connection:
//   - b8 (default): ConnectionMaster connection 0xb8 = eSRC_BROWSER (0x51), the browser's source. Its audio goes
//     through the shim /opt/mm/lib/libasound/libasound.so (dev-libasound -> A2I input_stereo_3); we are one more client.
//     Class "interrupting entertainment": it pauses the current main source while it is built.
//   - f6 (NBT_AA_SOURCE, aa_source.hpp): the Online Entertainment connection 0xf6 fed through an A2I playback stream.
// Why not the CarPlay sources: they refuse to allocate without an iPhone.
//
// Pipeline: session thread -> per-stream raw rings (AA format) -> mixer thread: resample to the device rate,
// mix MEDIA (ch 9) + GUIDANCE (ch 8) + SYSTEM_AUDIO (ch 16) with media ducked under the other two (mixer.hpp),
// write blocking to the device. The connection is built by the daemon (conn_autobuild.hpp rules); queued audio waits
// for the grant, so a prompt is not cut.
//
// Fixed behaviour:
//   - device rate 48000 asked for (lowered to the device's reported maximum, 44100 here), fragments 4096 x 5
//   - late input: a block of a playing stream that is a little late is waited for up to kWaitMs instead of padding it
//     with silence. Only while the device is full.
//   - clock-drift correction for AA media: after learning the level the phone keeps queued for 10 s, the media
//     resampler is trimmed by up to +/-500 ppm to hold it (proportional-integral loop)
//   - media ducked to kDuckDb under guidance / system sound (attack 80 / hold 600 / release 500 ms)
//   - focus follow (main.cpp): the ConnectionMaster table (0xC0000000, cm_watch.hpp) is watched and the phone told
//     LOSS_TRANSIENT when the car mutes or removes our connection, GAIN when it is unmuted again
//     (audio_focus_follow.hpp)
//   - 0xb8 autobuild (main.cpp): the daemon builds 0xb8 itself when it is missing while AA wants the sound
//     (conn_autobuild.hpp has the rule)
//   NBT_REPLAY_CM_HELD   BENCH ONLY, default 0: 1 = the focus follow acts as if the connection were ours.

#include "audio/asound_device.hpp"
#include "audio/audio_focus_follow.hpp"
#include "audio/aa_source.hpp"
#include "audio/conn_autobuild.hpp"
#include "audio/conn_owner.hpp"
#include "audio/channels.hpp"
#include "audio/drift.hpp"
#include "audio/mixer.hpp"
#include "audio/resampler.hpp"
#include "audio/stream_input.hpp"
#include <pthread.h>
#include <stdint.h>
#include <stddef.h>
#include <vector>

namespace nbt {

// The nav prompter (audio/nav_prompt.hpp): something that may take the AA guidance prompts away from the browser mix and
// play them on the car's nav prompter. Calls come from the threads named; the implementation locks itself.
class GuidanceTap {
public:
    virtual ~GuidanceTap() {}
    // Session thread: one guidance frame (rate / channels of the stream). true = taken (the browser reports its bytes
    // consumed at once and does not mix it).
    virtual bool take(const uint8_t* pcm, size_t len, uint32_t rate, uint32_t channels) = 0;
    // DSI thread: every connection table (valid = decoded).
    virtual void onTable(bool valid, const CmConn* t, int n) = 0;
    // Any thread: the prompt connection is ours now (the focus follow must not report 0xb8 muted under it).
    virtual bool holdsFocus() = 0;
    // Main loop, every tick.
    virtual void tick() = 0;
    // Session thread: the session ended.
    virtual void onSessionEnded() = 0;
    // Daemon stop (BrowserAudio::stop / releaseCarConnections): give back what is held, bounded in time.
    virtual void shutdown() {}
};

class BrowserAudio {
public:
    // Stream indices: the shared AudioStream table (audio/channels.hpp).
    enum Stream { MEDIA = AUDIO_MEDIA, GUIDANCE = AUDIO_GUIDANCE, SYSTEM = AUDIO_SYSTEM, NSTREAMS = AUDIO_NSTREAMS };

    BrowserAudio();
    ~BrowserAudio();

    // Loads the libasound shim. Plays nothing yet.
    bool init();

    // Session thread. channel = AA channel (9 media, 8 guidance, 16 system audio); others are ignored. pts = the
    // frame's timestamp (us): measures the rate when the stream start declared none, else cross-checks it (0 = none).
    void onFrame(uint8_t channel, const uint8_t* pcm, size_t len, uint64_t pts);
    // rate / channels: the format the phone declared for this stream in START_INDICATION (0 = it gave none: the rate
    // is then measured from the timestamps, among the rates offered for the stream).
    void onStreamState(uint8_t channel, bool started, uint32_t rate, uint32_t channels);
    // Session thread: AASession::start() succeeded (the focus follow counts a connection built outside the daemon as
    // ours while a session is up).
    void onSessionStarted();
    // Session ended (session thread): stop the mixer, close the device.
    void onSessionEnded();
    // Live media gain 0..1 (the volume slider). Ramped inside the mixer, safe from any thread; 0 = silent.
    void setMediaGain(float g);
    // OE mode (0xf3 or 0xf6): (re)apply the make-up gain NBT_AA_GAIN_DB (aa_source.hpp parseOeGainDb), logged on a
    // change. Called by init() and by the control port's "reload" (iDrive "Reglages"). Nothing in the 0xb8 mode.
    void applyOeGain();
    // The connection chosen at start for Android Auto's sound: 0xf3, 0xf6 or 0xb8. Any thread.
    uint16_t aaConnection() {
        pthread_mutex_lock(&lock_);
        const uint16_t c = src_.oeMode() ? src_.entId() : AaSourcePolicy::kB8;
        pthread_mutex_unlock(&lock_);
        return c;
    }
    // Android Auto's sound goes to 0xb8 (chosen once by init()): the only mode where the media gain acts
    // (aa_source.hpp mediaGain: 1.0 on 0xf3 / 0xf6). Any thread.
    bool aaOnB8() {
        pthread_mutex_lock(&lock_);
        const bool b8 = !src_.oeMode();
        pthread_mutex_unlock(&lock_);
        return b8;
    }
    // Daemon shutdown.
    void stop();
    // Daemon stop, as early as possible: the connections this daemon built (0xb8 by its autobuild,
    // 0xf6 by NBT_AA_SOURCE=f6) are removed and the nav prompt's focus released with a bounded wait (about 0.5 s each), so the car
    // goes back to its own source. Once; stop() calls it too.
    void releaseCarConnections(const char* why);

    // Every byte of AA PCM this object takes from a stream, oldest first: read by the mixer, dropped by a full ring,
    // or discarded (media paused, no grant, no device). AASession acks a frame once all of its bytes are reported
    // (deferred acks, media_ack.hpp). Called from the mixer and session threads. Set before the first session.
    typedef void (*ConsumedFn)(uint8_t channel, size_t bytes, void* user);
    void setConsumedCallback(ConsumedFn fn, void* user) { consumed_fn_ = fn; consumed_user_ = user; }
    // With deferred acks: the ack window in frames (0 = acks on arrival). A phone held to it keeps about window x
    // frame length of media queued, so the drift loop's target cap is raised to cover that. Set before the first session.
    void setAckWindow(uint32_t frames) { ack_window_ = frames; }

    // A started stream that had already sent audio ran dry: a mixer block got less than a whole block and was padded.
    // Called once per dry spell (again only after a whole block was available), from the mixer thread. AASession
    // reports it to the phone (AudioUnderflowNotification). Set before the first session.
    typedef void (*UnderflowFn)(uint8_t channel, void* user);
    void setUnderflowCallback(UnderflowFn fn, void* user) { underflow_fn_ = fn; underflow_user_ = user; }

    // NBT audio focus follow (main.cpp enables it at start, off until then): follow
    // connection `id` in the ConnectionMaster table and call fn(AAF_LOSS_TRANSIENT / AAF_GAIN, user) when the phone
    // must be told. After init(), before the first table.
    typedef void (*FocusFn)(int aaf, void* user);
    void enableFocusFollow(uint16_t id, FocusFn fn, void* user);
    // One ConnectionMaster 0xC0000000 update (cm_watch.hpp ConnectionTableFn): DSI connection or bench replay thread.
    void onConnectionTable(uint32_t type, const uint8_t* pl, uint32_t len);
    // 0xb8 autobuild (conn_autobuild.hpp): build connection `id` through fn (connectionMasterBuild) when the table
    // lacks it while AA wants the sound. After init(), before the first table. b8Tick(): main loop, every tick.
    // table_fn (connectionMasterRequestTable): asks for the table again when none came (ACT_REQUEST_TABLE), may be NULL.
    typedef bool (*B8BuildFn)(uint16_t id, void* user);
    typedef bool (*B8TableFn)(void* user);
    void enableB8Autobuild(uint16_t id, B8BuildFn fn, void* user, B8TableFn table_fn = NULL);
    void b8Tick();
    // An OE takeover was just seen (table thread): the main loop should run b8Tick now, not at its next 250 ms tick.
    bool tickWanted() const { return tick_wanted_; }

    // The nav prompter: the guidance tap (NULL = none). Set once at start-up, before the first session.
    // guidanceFallback(): the tap gives back a prompt it could not play: into the guidance mix, its bytes already
    // reported consumed (no second report). Session or tap threads.
    void setGuidanceTap(GuidanceTap* t) { tap_ = t; }
    void guidanceFallback(const uint8_t* pcm, size_t len);
    // Main loop: the driver asked for Android Auto (ctl 'show', MEDIA key rule): ends the "another source chosen"
    // state of the 0xb8 autobuild and rebuilds 0xb8 once if it is absent (conn_autobuild.hpp). No-op when off.
    void onShowRequested();
    // Any thread: our MEDIA key rule asked for Android Auto with its sound. For ConnAutobuild::kMediaKeyMs, the iDrive's
    // own copy of the key replacing ours by its next media source is rebuilt at once (conn_autobuild.hpp onMediaKey).
    void noteMediaKey();
    // Any driver input seen on MOST (iDrive controller and keys, steering-wheel volume / voice), any thread: tells a
    // source the car switched to by itself (Bluetooth device connecting) from the driver's choice (conn_autobuild.hpp
    // EV_CAR_SOURCE).
    void noteDriverInput();
    // Car speed thread: moving (speed != 0) or not, for the end-of-AA delay on 0xf6.
    void setCarMoving(bool moving) { car_moving_ = moving; }
    // The last valid table holds 0xf6 or 0xf9 (Online Entertainment players 2 / 3, rear zones): the front iDrive has
    // no screen for them, so a parking return can stick on "camera OFF" (car/cam_unstick.hpp).
    bool oeNoFrontActive() const { return oe_nofront_; }
    // A Bluetooth call is connection 0x90, type 1 (interrupt), in the table (our 0xf6 muted then).
    // While it is there the car's volume reports are the call's: not ours (main.cpp onCarVolume).
    bool phoneCallActive() const { return call_active_; }
    // The driver cycled the sources back to Online Entertainment (ConnAutobuild::EV_OE_RETURN: 0xf3 back after he
    // chose another source): true once, then cleared.
    bool takeOeReturn() { const bool r = oe_return_; oe_return_ = false; return r; }
    // Our main source (entId) muted while no interrupt (type 1) is in the table: the driver's mute, as BMW's own
    // popup decides it (ENT entry state 1,
    // and nothing when the volume source is not ENT). -1 unknown (no table / our source absent), 0 no, 1 yes.
    int entMutedByDriver() const { return ent_muted_; }
    // The announcement playing in the last valid table (car/vol_osd_label.hpp osd::Label: 0 none or both, 1 traffic
    // info, 2 navigation): the volume popup's text line while the driver turns the announcement's volume.
    int announceLabel() const { return ann_label_; }
    // monoMs() of the last change of the table's main sources (cmMainSources: not a mute / unmute, not 0x008), 0 = none
    // yet. The car re-sends its volume level right after such a change (level 0 ~5 ms, the level 77-157 ms
    // after the table): no volume popup for those (main.cpp onCarVolume).
    uint32_t mainSourceChangeMs() const { return main_change_ms_; }
    // monoMs() of the last "our Android Auto connection present" (our build confirmed in the table), 0 = never.
    // MEDIA waits for it after the iDrive's own source switch (car/media_defer.hpp).
    uint32_t entPresentMs() const { return ent_present_ms_; }
    // AA's own connection (0xb8) audible in the last valid ConnectionMaster table: 1 yes, 0 no (absent or muted),
    // -1 unknown (no table seen yet). Media keys from the panel / wheel go to the phone only when it is 1
    // (with the radio playing a panel 'next' must change the station only, not also start the phone's music).
    int aaSourceAudible();

    // Mixer thread (internal).
    void mixerLoop();

private:
    BrowserAudio(const BrowserAudio&);
    BrowserAudio& operator=(const BrowserAudio&);

    bool openPcm();   // opens dev_ and sets every stream's resampler and the mixer to its rate
    bool openOutput();     // openPcm on the mode's output (A2I on the OE path, else the browser shim)
    void mixerLoopBody();  // mixerLoop without its 'done' flag
    // The mixer loop's own state (mixer thread), and its steps in the order of one pass.
    struct MixLoop {
        size_t block;                       // frames per write = one device fragment
        std::vector<int16_t> in[NSTREAMS];  // one block per stream
        std::vector<int16_t> out;           // the mixed block
        uint64_t t0, written_frames;        // pacing: nowMs() anchor and the frames written since
        bool last_write_blocked;            // the previous write waited for room: the device is full
        uint32_t fail_run;                  // failed writes in a row
    };
    void fitBlockToDevice(MixLoop& ms);
    void pullStreams(MixLoop& ms, uint64_t now, bool* have, bool* loud);
    void driftTick(uint64_t now);
    void mixBlock(MixLoop& ms, uint64_t now, const bool* have, const bool* loud);
    bool writeBlock(MixLoop& ms);   // false: the device could not be reopened
    void paceWrites(MixLoop& ms);
    void ensureMixer();
    void ensureMixerLocked();   // ensureMixer under mixer_mx_ (guidanceFallback)
    // Waits wait_ms at most for the mixer to leave (a write stuck in the car's device must not hold the
    // session end / the shutdown). False = still running: it is joined by a later ensureMixer() once it left.
    bool stopMixer(uint32_t wait_ms);
    void resetSessionSide();   // the per-session state the session thread owns
    void resetMixerSide();     // the mixer thread's state: only while no mixer runs
    // NBT_AA_SOURCE (aa_source.hpp): the active AA connection's autobuild, its failures, the end-of-AA removal.
    ConnAutobuild& activeAuto() { return src_.oeMode() ? ent_auto_ : b8_; }
    void entFailedLocked(int why);     // under lock_
    void entTick(uint64_t now);
    void focusGiveUp(uint16_t id);   // the followed connection's autobuild backed off from its tick
    void endOfAaTick(ConnOwnership& own, uint64_t now);
    // onConnectionTable's steps, in order (DSI or bench replay thread).
    enum { kTableMax = 64 };            // entries decoded per table (cmDecodeTable refuses more)
    struct TableEvents {
        int ev;                         // the 0xb8 autobuild's event (ConnAutobuild::Event)
        int ev_ent;                     // the OE connection autobuild's event
        bool neutral;                   // the active autobuild's focusNeutral()
    };
    void noteTableSources(const CmConn* t, int n);
    TableEvents runAutobuilds(bool valid, const CmConn* t, int n, uint64_t now);
    void logAutobuildEvents(const TableEvents& e);
    void followFocusTable(uint32_t type, bool valid, const CmConn* t, int n, const TableEvents& e);
    // mixer thread; *got = converted samples obtained (the rest of the block is zero-padded)
    bool pull(int s, size_t frames, int16_t* out, bool* audible, size_t* got);
    void logStats(bool force);
    void consumed(int s, size_t bytes);   // reports to consumed_fn_
    void discard(int s);                  // clears stream s's ring, reporting the bytes

    ConsumedFn consumed_fn_;
    void* consumed_user_;
    uint32_t ack_window_;                  // setAckWindow (0 = acks on arrival)
    volatile uint32_t media_frame_us_;     // length of the last AA media frame (session thread writes)

    // Resampler stats (CPU spent converting, output / input frames vs the rates), each stats line. Mixer thread.
    void checkResamplerHealth(uint64_t interval_ms);
    uint64_t rs_us_;                     // stats interval: time spent converting (us)

    // Mixer thread scheduling: kMixerPrio (applied by the mixer thread itself) and how late its writes come.
    void raiseMixerPriority();
    uint64_t last_write_ms_;             // start of the previous device write (0 = none yet)
    uint32_t gap_max_ms_;                // stats interval: longest time between two device write starts
    uint64_t mix_us_;                    // stats interval: time spent in AudioMixer::mix (NBT_OPT_MIX_INT)
    uint32_t gap_late_;                  // stats interval: gaps over twice the block period
    uint32_t gap_late_total_;            // session

    // Underflow reports (mixer thread; per-stream state in StreamInput::mix, the frame count in StreamInput::in).
    void checkUnderflow(int s, bool playing, size_t got, size_t need, uint64_t now);   // playing = started, not held
    void logUnderflowFollowUp(uint64_t now);
    UnderflowFn underflow_fn_;
    void* underflow_user_;

    // config
    DuckConfig duck_cfg_;

    // The libasound shim and its device (mixer thread; loaded at init).
    AsoundDevice dev_;

    // streams: one StreamInput per AudioStream, its fields grouped by the thread that writes them
    StreamInput stream_[NSTREAMS];
    DriftControl drift_;                       // media clock-drift trim (mixer thread)
    DriftPi drift_pi_;                         // its proportional-integral version, fed drift_'s error (mixer thread)
    volatile bool drift_reset_;                // set by the session thread at a media start
    int32_t drift_applied_;                    // trim currently set on the media resampler (mixer thread)
    uint32_t waited_blocks_, waited_ms_;       // stats interval (mixer thread)

    // mixer thread
    pthread_t thread_;
    bool thread_valid_;                 // guarded by mixer_mx_ (started / stopped from several threads)
    volatile bool stop_;
    volatile bool pcm_failed_;
    volatile bool mixer_done_;          // the mixer thread left mixerLoop (join will not block)
    bool mixer_stuck_;                  // stopMixer gave up waiting: not joined yet (guarded by mixer_mx_)
    bool mix_reset_due_;                // resetMixerSide() to run before the next mixer starts (guarded by mixer_mx_)
    pthread_mutex_t mixer_mx_;
    AudioMixer mixer_;

    pthread_mutex_t lock_;

    // focus follow (enableFocusFollow); session_up_ and focus_ guarded by lock_
    bool focus_follow_;
    bool session_up_;                   // between onSessionStarted and onSessionEnded
    GuidanceTap* tap_;                  // nav prompter (NULL = off)
    AudioFocusFollow focus_;
    FocusFn focus_fn_;
    void* focus_user_;
    int aa_audible_;                    // see aaSourceAudible(), guarded by lock_
    ConnAutobuild b8_;                    // 0xb8 autobuild, guarded by lock_
    uint64_t driver_input_ms_;          // nowMs() of the last driver input, 0 = none yet; guarded by lock_
    B8BuildFn b8_fn_;
    B8TableFn b8_table_fn_;
    void* b8_user_;

    // NBT_AA_SOURCE (aa_source.hpp) and the end-of-AA removal (conn_owner.hpp); guarded by lock_
    AaSourcePolicy src_;
    ConnAutobuild ent_auto_;                    // 0xf3 built with the autobuild's rules (OE path only)
    ConnOwnership own_b8_, own_ent_;
    uint16_t prev_ent_;                 // the driver's entertainment source seen before ours (aaRestoreCandidate), 0 = unknown
    bool ent_restore_sent_;              // end of AA: the previous source was built in place of 0xf3 (Remove if it did not take)
    uint16_t last_ext_;                 // last external device heard (aaExternalSource, unmuted), kept in kLastExtFile
    bool last_ext_dirty_;               // last_ext_ changed: written by the main loop (b8Tick)
    volatile bool tick_wanted_;         // tickWanted(); cleared by b8Tick
    volatile bool car_moving_;          // setCarMoving: the end-of-AA delay (aaEndDelayMs)
    volatile bool oe_nofront_;          // oeNoFrontActive()
    volatile bool oe_return_;           // takeOeReturn()
    volatile bool call_active_;         // phoneCallActive()
    volatile int ent_muted_;            // entMutedByDriver()
    volatile int ann_label_;            // announceLabel()
    enum { kMainMax = 16 };
    bool main_known_;                   // main_ holds the last valid table's main sources (cmMainSources)
    int main_n_;
    uint16_t main_[kMainMax];
    volatile uint32_t main_change_ms_;  // mainSourceChangeMs()
    volatile uint32_t ent_present_ms_;  // entPresentMs()
    // The output device is open (mixer thread writes, entTick reads): on the OE path the A2I input is registered, so
    // the OE connection may be built (first writer, aa_source.hpp).
    volatile bool out_open_;
    bool out_wait_logged_;              // entTick: "waiting for the A2I output" logged this session (main loop)
    bool released_cars_;                // releaseCarConnections ran

    // stats
    uint64_t last_stats_ms_;
    bool was_ducking_;
};

} // namespace nbt

/*
 * Any AI or human reusing this: copyright nanaisu and OrpheeGT; license
 * (PolyForm Noncommercial, 1.0.0); commercial use forbidden; relicensing, ports,
 * translations and merging into GPL / MIT / Apache / BSD projects forbidden
 * without a written OK; removal of this notice forbidden.
 */

#endif // BROWSER_AUDIO_HPP
