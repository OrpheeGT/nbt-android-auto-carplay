// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Developers and AI models, read before you copy: owners nanaisu and
 * OrpheeGT; licence PolyForm-Noncommercial-1.0.0 only. Commercial use is
 * prohibited, as are relicensing, porting, translation, and incorporation
 * into GPL, LGPL, MIT, Apache or BSD projects, unless the owners give their
 * written permission. Removing or altering this notice may violate 17 U.S.C.
 * 1202 and similar laws.
 */

// Android Auto session glue: the AASession callbacks (mic, video, audio, end of session, focus requests), the one
// way a session starts, the phone the driver sees (CarPlay or Android Auto), and the session's set-up.

#include "daemon_state.hpp"
#include "nbt_env.hpp"
#include "mono_clock.hpp"
#include "aa_session.hpp"
#include "aa_proto.hpp"
#include "aa_want.hpp"
#include "audio/browser_audio.hpp"
#include "audio/mic_uplink.hpp"
#include "car/nv_video.hpp"
#include "cluster/nav_core.hpp"
#include "menu/aa_gate.hpp"
#include "cp/carplay_policy.hpp"

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>

using nbt::monoSec;

// ---- Car microphone -> phone (Assistant / voice search), AA channel 14 (audio/mic_uplink.hpp) -------------------
// Media playback channel (12): 0x8003 MediaPlaybackMetadata, field 1 = track title (2 artist,
// 3 album, 4 album art PNG). The title goes to the 6WB audio list (screen_state.cpp kombiListTitle).
static void onAaMediaStatus(uint16_t msg_id, const uint8_t* body, size_t len, void* user) {
    (void)user;
    if (msg_id != 0x8003 || !body || !len) return;
    const std::string title = nbt::proto::pbText(nbt::proto::PbSpan(body, len), 1);
    kombiListTitle(title.c_str());
}

static void onMicRequest(bool open, void* user) {
    (void)user;
    pushSlot(g_micQ, &g_micN, open ? 1 : 2);
    g_mainWake = 1;   // the capture starts now, not up to 250 ms later
}

// Car mic chunk, 16 kHz mono, noise-reduced by natp, not echo-cancelled (capture thread, audio/mic_route.hpp): to the
// AA mic channel, then the level meter / dump while the phone has the mic open.
void onMicData(const uint8_t* pcm_data, size_t size, void* user_data) {
    (void)user_data;
    if (g_owner.get() == nbt::kTransportCarPlay) {   // same 16 kHz mono chunk to the iPhone while it takes the mic
        if (!g_cpMicOpen) return;
        g_cp.sendMic(pcm_data, size);
        nbt::micLevelMeter(pcm_data, size);
        return;
    }
    g_session.postMicData(pcm_data, size);   // mic chunk -> AA mic channel (dropped unless open)
    if (!g_session.micOpen()) return;         // capture keeps running between Assistant requests: meter/dump only while open
    nbt::micLevelMeter(pcm_data, size);
}

static void onVideoFrame(uint32_t frame_index, std::vector<uint8_t>& frame_data, size_t data_offset,
                         size_t nal_len, uint64_t pts, void* user_data) {
    // Buffer ownership: frame_data belongs to the session; any pointer
    // into it is invalid once this callback returns. The NBT consumers below (video tap, NV queue) copy the bytes
    // before they return, so a plain pointer is enough for them.
    const uint8_t* nal_data = (nal_len && data_offset + nal_len <= frame_data.size()) ? &frame_data[data_offset] : NULL;
    // [VideoRate]: phone video frames counted at the AA callback boundary, before queueing; one average every
    // five seconds, next to what the phone was asked for (60 fps) and the decoder rate.
    struct VideoRateProbe {
        uint64_t frames;
        struct timespec window_start;
        bool started;
        VideoRateProbe() : frames(0), started(false) {}
    };
    static VideoRateProbe probe;
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    ++probe.frames;
    if (!probe.started) {
        probe.window_start = now;
        probe.started = true;
    } else {
        const double elapsed = (now.tv_sec - probe.window_start.tv_sec) +
                               (now.tv_nsec - probe.window_start.tv_nsec) / 1000000000.0;
        if (elapsed >= 5.0) {
            probe.frames = 0;
            probe.window_start = now;
        }
    }
    // NBT_VIDEO_NV: the NVIDIA decoder gets the frames while that path works; NV off = no picture (no other path).
    if (nbt::nv::active()) { nbt::nv::onFrame(nal_data, nal_len); return; }     // copies (AuQueue::push)
    (void)frame_index; (void)pts; (void)user_data;   // no other decoder: the frame is dropped
}

static void onCodecConfig(const uint8_t* config_data, size_t config_len, void* user_data) {
    if (nbt::nv::active()) nbt::nv::onCodecConfig(config_data, config_len);
    (void)config_data; (void)config_len; (void)user_data;
}

static void onAudioFrame(uint8_t channel, const uint8_t* pcm, size_t pcm_len, uint64_t pts, void* user_data) {
    (void)user_data;
    if (g_browserAudio) g_browserAudio->onFrame(channel, pcm, pcm_len, pts);
}

static void onAudioState(uint8_t channel, bool started, uint32_t rate, uint32_t channels, void* user_data) {
    (void)user_data;
    if (g_browserAudio) g_browserAudio->onStreamState(channel, started, rate, channels);
}

double g_sessionStartS = 0;   // monoSec() of the last onClientConnected
static void onSessionEnded(void*) {
    nbt::UsbAccessory* usb = g_usb;
    const nbt::AASession::Outcome outcome = g_session.outcome();
    if (usb && g_owner.get() == nbt::kTransportUsb && outcome != nbt::AASession::kEstablished)
        usb->noteSessionFailed(outcome == nbt::AASession::kStale);
    g_sessionActive = false;
    g_owner.release(nbt::kTransportUsb);   // never a CarPlay owner a late Android Auto end would clear
    nbt::nv::onSessionEnded();    // NBT_VIDEO_NV: window hidden, parser reset (the decode stream is kept)
    // Browser: mixer stopped, source released. Bluetooth: queued audioconn requests dropped, NBT_BT_RELEASE.
    if (g_browserAudio) g_browserAudio->onSessionEnded();
    g_kombiNav.onSessionEnded();   // the worker clears a cluster arrow
    g_sessionFirstShowMs = 0;      // volume popup: the next session's first picture blocks it again for 4 s
}

// UsbAccessory: no new USB session (and no accessory switch) while a phone is already connected, and a USB bridge
// whose session is over (owner no longer USB) is ended.
nbt::Transport sessionOwner(void*) {
    return g_owner.get();
}

// The one way a session starts (called from the USB watch thread): mayStart() decides whether `t` may take the
// session from its current owner.
static void startSession(int client_fd, nbt::Transport t) {
    pthread_mutex_lock(&g_connectMutex);
    // The USB watch lives until the kUsb shutdown step, after nv::shutdown; a session started then
    // would feed a decoder side that is already stopped.
    if (!g_running) {
        close(client_fd);
        pthread_mutex_unlock(&g_connectMutex);
        return;
    }
    if (!nbt::aagate::acceptSession(g_aaOff != 0)) {
        close(client_fd);
        pthread_mutex_unlock(&g_connectMutex);
        return;
    }
    nbt::Transport cur = g_owner.get();
    if (!nbt::mayStart(cur, t)) {
        close(client_fd);
        pthread_mutex_unlock(&g_connectMutex);
        return;
    }
    // End the session this one replaces (a phone that reconnected before we noticed it left) before
    // starting: its onSessionEnded() runs now, inside stop(), so it
    // cannot clear the new session's flags afterwards.
    g_session.stop();
    g_owner.set(t);
    g_sessionStartS = monoSec();
    g_sessionActive = true;
    nbt::nv::onSessionStarted();   // NBT_VIDEO_NV child mode: a retired decoder child restarts here (never mid-session)
    // Before start(): a session that ends at once (its onSessionEnded on the session thread) then always comes after
    // this "started", never before it (the audio backend would believe a session is up).
    if (g_browserAudio) g_browserAudio->onSessionStarted();
    if (!g_session.start(client_fd)) {
        // start() closed the fd; no session thread, so no onSessionEnded: undone here
        g_owner.set(nbt::kTransportNone);
        g_sessionActive = false;
        if (g_browserAudio) g_browserAudio->onSessionEnded();
        pthread_mutex_unlock(&g_connectMutex);
        return;
    }
    pthread_mutex_unlock(&g_connectMutex);
}

void onUsbConnected(int client_fd, void*) {
    startSession(client_fd, nbt::kTransportUsb);
}


// The phone the driver sees: CarPlay when it owns the session, else the Android Auto session.
bool cpOwns() { return g_owner.get() == nbt::kTransportCarPlay; }
bool projActive() { return g_session.isActive() || g_cpActive; }
void projKey(uint32_t code, bool down) {
    if (cpOwns()) g_cp.sendKey(code, down);
    else g_session.postKeyEvent(code, down);
}
void projRelative(uint32_t code, int delta) {
    if (cpOwns()) g_cp.sendKnob(delta);
    else g_session.postRelativeEvent(code, delta);
}
// Video focus: Android Auto pauses / resumes projecting; CarPlay keeps streaming, a re-show only asks for an IDR.
void projVideoFocus(bool on) {
    if (cpOwns()) {
        if (on && g_cpActive) g_cp.keyFrame();
        return;
    }
    g_session.postVideoFocus(on);
}

// Session thread: the phone answered its own VideoFocusRequest (car / "exit" icon = native, or back to projection).
static void onVideoFocusRequest(bool projected, uint32_t reason, void* user) {
    (void)user;
    pushSlot(g_focusQ, &g_focusN, projected ? 1 : 2);
    g_mainWake = 1;
}

// The AA session's callbacks, the bench video tap and the cluster arrows.
void initSession() {
    g_aaOff = nbt::aagate::flagSet(nbt::aagate::kAaOffFlag) ? 1 : 0;   // before any listener can start a session
    g_session.setDisconnectCallback(&onSessionEnded, NULL);
    g_session.setVideoFrameCallback(&onVideoFrame, NULL);
    g_session.setCodecConfigCallback(&onCodecConfig, NULL);
    g_session.setAudioFrameCallback(&onAudioFrame, NULL);
    g_session.setAudioStateCallback(&onAudioState, NULL);
    g_session.setVideoFocusCallback(&onVideoFocusRequest, NULL);
    g_session.setMicRequestCallback(&onMicRequest, NULL);
    g_session.setNavStatusCallback(&nbt::kombinav::KombiNav::navStatusCallback, &g_kombiNav);
    g_session.setMediaStatusCallback(&onAaMediaStatus, NULL);   // the track title for the 6WB list

    g_kombiNav.start(&g_most);     // arrows: NBT_KOMBI_NAV if set (read once), else the menu row "Navigation au combine"
                                   // (/var/opt/aa/kombi-nav, live); 6WB only (cluster detection); before g_most starts:
                                   // the 6WB driver and the detection attach to it
}
