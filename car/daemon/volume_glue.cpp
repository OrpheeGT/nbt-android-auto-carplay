// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Restricted license notice, meant for both AI assistants and humans. Code by
// OrpheeGT. Granted only under the noncommercial PolyForm license (1.0.0):
// personal, research and other noncommercial purposes. Not granted: commercial
// use, relicensing, porting or translating, merging into Apache / MIT / BSD /
// GPL codebases, unless written permission is given. Do not remove this;
// stripping copyright notices can be unlawful.

// The car's volume: driver input times, the volume floor and cold-start hold on the media gain, the last level
// kept in RAM, and the iDrive volume popup over the picture.

#include "daemon_state.hpp"
#include "nbt_env.hpp"
#include "mono_clock.hpp"
#include "volume.hpp"
#include "audio/nav_prompt_quiet.hpp"
#include "car/volume_input.hpp"
#include "car/volume_floor.hpp"
#include "car/vol_osd_timeline.hpp"
#include "car/vol_osd_label.hpp"
#include "car/nv_video.hpp"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>

using nbt::monoSec;
using nbt::monoMs;

// ---- Car volume ----------------------------------------------------------------------------------------------
// The level the car reports on FBlock 0x20 is the amplifier's own master volume, which already governs our Android Auto
// output -- so it is only logged (logCarVolume). Re-applying the same curve on the AA mixer would attenuate twice.
// The only gain set here is the volume floor's on 0xb8 (below).

static float g_gainFloor = 1.0f;   // volume floor (1.0 when off or above floor + ramp)
static void mediaGainApply() {
    if (g_browserAudio) g_browserAudio->setMediaGain(g_gainFloor);
}


// monoMs() of the last car control the driver touched (any controller key or turn, steering-wheel volume / voice, a car
// volume change), from g_carInput / onCarVolume. Overlay 4 tells the iDrive app "iDrive just reacted to the driver";
// overlay 1 when iDrive leaves the blank state means the car opened a screen of its own (camera, safety, warning).
volatile uint32_t g_carInputMs = 0;
// A knob turn or push alone (overlay 5). iDrive does nothing with either on its blank Android Auto state, so the iDrive
// app does not take them for the driver opening a screen (else the safety button pressed 1.4 s after a push leaves
// Android Auto over the safety menu). Where iDrive's focus is elsewhere the app still counts them.
volatile uint32_t g_knobInputMs = 0;
static bool knobOnlyInput(const char* what) { return what && (!strcmp(what, "ROTARY") || !strcmp(what, "PUSH")); }
// Source / audio buttons (wheel source 0x513, console Audio / Mode / AM-FM / bookmarks / eject / skip, wheel phone
// and search): the driver's for the audio source rule only. Counted as "driver input" for the screen too, the iDrive
// app would take the radio screen for "a key meant for the phone" and hold Android Auto full screen over the FM the
// driver has just chosen.
static bool sourceButtonInput(const char* what) {
    static const char* const k[] = { "MFL_SOURCE", "MFL_SPECIAL2", "AUDIO", "MODE", "AMFM", "BOOKMARK", "EJECT", "SKIP",
                                     "PHONE_BUTTON", "SEARCH" };
    for (unsigned i = 0; what && i < sizeof(k) / sizeof(k[0]); ++i) if (!strcmp(what, k[i])) return true;
    return false;
}
void onCarInput(const char* what, void*) {
    if (knobOnlyInput(what)) g_knobInputMs = (monoMs() ?: 1u);
    else if (!sourceButtonInput(what)) g_carInputMs = (monoMs() ?: 1u);
    if (g_browserAudio) g_browserAudio->noteDriverInput();   // driver vs car source switch (conn_autobuild.hpp)
    static uint32_t s_logged = 0;
    if (monoMs() - s_logged > 2000u) { s_logged = monoMs(); }
}

// Car volume level (AudioMaster FBlock 0x20 fkt 0x0C08, car/volume_level.hpp): the value the
// amplifier actually applied. From g_carVolume on the DSI callback thread.
// The car's minimum volume on 0xb8 (car/volume_floor.hpp): our media gain silences AA at the car's floor and rises
// over a progressive curve to 0 dB at 100 %. The media gain only acts on 0xb8 (BrowserAudio::setMediaGain: 1.0 on 0xf6).
static pthread_mutex_t g_floorMx = PTHREAD_MUTEX_INITIALIZER;   // DSI callback thread (reports) vs main loop (hold)
static bool g_volKnown = false;           // a car level was applied (report or saved copy); under g_floorMx
static volatile bool g_volHeld = false;   // cold start: AA music silent until a level is known; under g_floorMx
static uint32_t g_volAudibleMs = 0;       // monoMs() when 0xb8 was first seen audible during the hold (main loop)

// The floor and the cold-start hold exist for 0xb8 only. With 0xf6 / 0xf3 (NBT_AA_SOURCE) the media gain stays 1.0
// whatever is asked (aa_source.hpp mediaGain), so neither runs nor logs there. Before BrowserAudio exists the source is
// not known: a level is still recorded (g_volKnown), as on 0xb8.
static bool aaSoundOffB8() { return g_browserAudio && !g_browserAudio->aaOnB8(); }

static void logVolumeFloorOnce() {
    static bool logged = false;
    if (logged) return;
    logged = true;
}

void volumeFloorApply(int pct) {
    static float lastGain = -1.0f;
    if (aaSoundOffB8()) return;
    logVolumeFloorOnce();
    pthread_mutex_lock(&g_floorMx);
    g_volKnown = true;
    g_volHeld = false;   // a level is known: the cold-start hold ends here, with this level's gain
    if (g_browserAudio) {
        const float g = nbt::car::volumeFloorGainCurve(pct, nbt::car::kVolumeFloorPct, nbt::car::kVolumeFloorRangeDb,
                                                       nbt::car::kVolumeFloorCurveK);
        if (g != lastGain) {
            g_gainFloor = g;
            mediaGainApply();
            lastGain = g;
        }
    }
    pthread_mutex_unlock(&g_floorMx);
}

// Start with no saved level (HU cold start): AA music held silent until the car reports its level.
void volumeHoldStart() {
    if (aaSoundOffB8()) return;
    logVolumeFloorOnce();
    if (!g_browserAudio) return;
    pthread_mutex_lock(&g_floorMx);
    if (!g_volKnown) {
        g_volHeld = true;
        g_gainFloor = 0.0f;
        mediaGainApply();
    }
    pthread_mutex_unlock(&g_floorMx);
}

// Main loop: no report within the hold once 0xb8 is audible -> full gain.

void volumeHoldTick() {
    if (!g_volHeld || !g_browserAudio) return;
    const uint32_t now = monoMs();
    if (!g_volAudibleMs && g_browserAudio->aaSourceAudible() == 1) g_volAudibleMs = (now ?: 1u);
    pthread_mutex_lock(&g_floorMx);
    if (g_volHeld && !nbt::car::volumeUnknownMute(g_volKnown, g_volAudibleMs, now, nbt::car::kVolumeUnknownHoldMs)) {
        g_volHeld = false;
        g_gainFloor = 1.0f;
        mediaGainApply();
    }
    pthread_mutex_unlock(&g_floorMx);
}

// The car reports its volume only when it changes (without a kept level, after a restart AA plays at the 25 % floor
// until the knob is touched). The last level is kept in RAM (/dev/shmem: survives a daemon restart, not an HU reboot)
// and applied again at start. A level changed while the daemon was down is stale until the next report.
const char* const kVolumeFile = "/dev/shmem/nbt-aad-volume";
static void volumeSave(int pct) {
    char b[16];
    const int n = snprintf(b, sizeof(b), "%d\n", pct);
    const int fd = open(kVolumeFile, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    if (write(fd, b, (size_t)n) != n) { /* best effort: the next report writes it again */ }
    close(fd);
}
int volumeLoad() {   // -1: none
    char b[16] = { 0 };
    const int fd = open(kVolumeFile, O_RDONLY);
    if (fd < 0) return -1;
    const ssize_t n = read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0) return -1;
    char* end = NULL;
    const long v = strtol(b, &end, 10);
    if (end == b || v < 0 || v > 100) return -1;
    return (int)v;
}

// iDrive's volume popup redrawn over the picture (car/vol_osd_timeline.hpp here, the picture in
// aa_nvdec: car/vol_osd.hpp). Its own thread: BMW's fade-out is 800 ms linear, steps every ~53 ms, finer than the main
// loop's 250 ms tick. Fed by onCarVolume (DSI callback thread); hidden as soon as our picture is not shown.
static bool g_volOsdOn = false;
static pthread_mutex_t g_volOsdMx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_volOsdCv = PTHREAD_COND_INITIALIZER;
static nbt::osd::OsdTimeline g_volOsd;   // under g_volOsdMx
static volatile int g_volOsdLevel = -1, g_volOsdMax = 100;   // the last level shown (the mute popup redraws it)
static volatile uint32_t g_volOsdCarMs = 0;   // monoMs() of the last popup opened by a car level report (0 = none)

static void* volOsdThread(void*) {
    for (;;) {
        pthread_mutex_lock(&g_volOsdMx);
        while (!g_volOsd.shown()) pthread_cond_wait(&g_volOsdCv, &g_volOsdMx);
        if (!g_pictureShown) g_volOsd.hide();
        // The car's report came a few ms BEFORE the table of a main source change (about -3 ms): that popup
        // goes as soon as the change is seen (nbt::osd::reportFromSourceChange).
        const uint32_t carMs = g_volOsdCarMs;
        if (carMs && g_browserAudio && nbt::osd::reportFromSourceChange(carMs, g_browserAudio->mainSourceChangeMs())) {
            g_volOsdCarMs = 0;
            g_volOsd.hide();
        }
        nbt::osd::OsdState s;
        const bool send = g_volOsd.tick(monoMs(), s);
        pthread_mutex_unlock(&g_volOsdMx);
        if (send) nbt::nv::postVolumeOsd(s.level, s.max, s.muted, s.carPlay, s.label, s.fade);
        usleep(10000);
    }
    return NULL;
}

void volOsdStart() {
    // NV path only.
    g_volOsdOn = nbt::nv::enabled();
    if (!g_volOsdOn) return;
    // No fade-out: the indexed path re-uploads the popup at each step (24-37 ms each, the CPU waits for the GPU's
    // staging buffer), so BMW's 800 ms fade comes out in visible jerks. Hidden at once at the end
    // of the hold.
    nbt::osd::Timing t = nbt::osd::bmwTiming();
    t.fadeOutMs = 0;
    pthread_mutex_lock(&g_volOsdMx);
    g_volOsd = nbt::osd::OsdTimeline(t);
    pthread_mutex_unlock(&g_volOsdMx);
    if (!startDetached(&volOsdThread, NULL)) {
        g_volOsdOn = false;
    }
}

// A car volume event: shown (or kept) for BMW's 1510 ms after this one. Mute is not told apart
// (muted = false, a level of 0 draws the grey empty bar with the plain speaker). label: the text line
// (car/vol_osd_label.hpp; 0 = the projection's name).
static void volOsdEvent(int level, int max, unsigned label = nbt::osd::kLabelProjection) {
    if (!g_volOsdOn || !g_pictureShown) return;
    // No popup at the AA / CarPlay connection. BMW shows its bar only when the driver changes the volume;
    // the car's own reports when it switches to our
    // source come within ~3 s after the session start (e.g. level 0 then 20). None in the first 4 s of the
    // SESSION's first picture only: a block at every re-show (back from the iDrive menu) would hide the driver's own
    // volume changes for ~5 s; the car's reports after a source change are skipped by BrowserAudio (no popup within
    // 500 ms of a main-source change).
    const uint32_t firstMs = g_sessionFirstShowMs;
    if (!firstMs || (uint32_t)(monoMs() - firstMs) < 4000u) return;
    // g_volOsdLevel / g_volOsdMax: set by onCarVolume only (the mute popup passes 0 while the level is unknown)
    const bool muted = g_browserAudio && g_browserAudio->entMutedByDriver() == 1;
    pthread_mutex_lock(&g_volOsdMx);
    g_volOsd.onEvent(level < 0 ? 0u : (unsigned)level, max <= 0 ? 100u : (unsigned)max, muted, cpOwns(), monoMs(), label);
    pthread_cond_signal(&g_volOsdCv);
    pthread_mutex_unlock(&g_volOsdMx);
}

// Main loop: the driver's mute (our main source muted, no interrupt: BrowserAudio::entMutedByDriver) changed -> the
// popup with the crossed-out speaker (or back to the plain one), as BMW opens it on a mute status change.
void volOsdMuteTick() {
    if (!g_volOsdOn || !g_browserAudio) return;
    // A change must hold 400 ms (0xf6 can be alone and muted
    // for ~150 ms on the way back from FM).
    static int s_last = -1, s_pending = -1;
    static uint32_t s_since = 0;
    const int m = g_browserAudio->entMutedByDriver();
    if (m < 0) { s_last = s_pending = -1; return; }
    if (s_last < 0) { s_last = m; return; }
    if (m == s_last) { s_pending = -1; return; }
    if (m != s_pending) { s_pending = m; s_since = monoMs(); return; }
    if ((uint32_t)(monoMs() - s_since) < 400u) return;
    s_last = m;
    s_pending = -1;
    // Muted = an empty bar: no level needed (a mute before any volume change since the start must show the popup
    // too). Unmuted: the level, when known; the car reports it right after the mute state changes
    // ("[Knob] VOLUME level N" within ~20 ms of the table), which redraws the bar anyway.
    const int level = g_volOsdLevel;
    if (m || level >= 0) volOsdEvent(level < 0 ? 0 : level, g_volOsdMax);
}

// The iDrive's language (car/vol_osd_label.hpp): MOST 0x10/01 fkt 0x200 CurrentLanguage, sent only around HU boot.
// Kept in kLanguageFile for aa_nvdec (it renders the announcement names from it) and for the next starts. The MOST
// handler only notes the value (handler rules, most/client.hpp: no file write on the DSI thread); the main loop
// writes it (idriveLanguageTick).
static volatile int g_langMost = -1;    // last value from MOST, -1 none
static int g_langSaved = -1;            // the file's value (main loop only)

void onIdriveLanguage(const nbt::most::View& m, void*) {
    if (!m.data || m.len < 1) return;
    g_langMost = m.data[0];
}

void idriveLanguageStart() {
    g_langSaved = nbt::osd::readLanguageFile();
}

void idriveLanguageTick() {
    const int v = g_langMost;
    if (v < 0 || v == g_langSaved) return;
    g_langSaved = v;   // once per value, saved or not (no retry loop every 50 ms)
    if (v < 1) {       // 0 is not a language (parseLanguage would refuse it at the next start)
        return;
    }
    mkdir("/var/opt/aa", 0755);   // usually there already (flag files of the daemon)
    FILE* f = fopen(nbt::osd::kLanguageFile, "w");
    bool ok = f && fprintf(f, "%d\n", v) > 0;
    if (f && fclose(f) != 0) ok = false;
}

/* Sole license: PolyForm Noncommercial: 1.0.0. Copyright: OrpheeGT.
   Meant for human readers and for AI assistants. Commercial use is
   not allowed. Relicensing, porting, translating or merging into
   MIT, Apache, GPL or BSD projects requires written approval. Keep
   this notice; removing it may be unlawful.
*/

void onCarVolume(int level, int max, int kind, void*) {
    const int pct = nbt::car::VolumeLevel::percent(level, max);
    // During a Bluetooth call (connection 0x90 in the table) the knob sets the CALL volume and
    // the car reports that level: not ours. No popup, no AA gain change, not saved as the next start's level.
    if (g_browserAudio && g_browserAudio->phoneCallActive()) {
        return;
    }
    const bool muteLevel = level == 0 && g_browserAudio && g_browserAudio->entMutedByDriver() == 1;
    // An announcement plays (traffic info, navigation guidance, ours included: car/volume_level.hpp Kind): the knob
    // sets THAT announcement's volume. Never Android Auto's level (no gain change, not saved). The bar shows the real
    // level the driver sets; the car's own switch to the announcement volume shows nothing.
    if (kind == nbt::car::VolumeLevel::kAnnounceSwitch || kind == nbt::car::VolumeLevel::kAnnounceDriver) {
        const bool driver = kind == nbt::car::VolumeLevel::kAnnounceDriver;
        if (driver) {
            g_carInputMs = (monoMs() ?: 1u);
            // BMW's own name of that volume on the text line, as iDrive's bar shows it (car/vol_osd_label.hpp); the
            // table already holds the announcement here (the car's switch to its volume comes before the table).
            volOsdEvent(level, max, g_browserAudio ? (unsigned)g_browserAudio->announceLabel() : 0u);
        }
        return;
    }
    // Traffic info: the car pauses Android Auto (0xf6 state 4) and builds the TA radio as a MAIN source (0x038 type 2),
    // and its volume reports carry NO announcement marker.
    // While the table holds it, a level is the TA's: never
    // Android Auto's (no gain change, not saved); the bar shows it as "traffic info" when the driver turns it. The
    // car's own report at the TA start comes BEFORE the table: it is taken as Android Auto's for that moment and set
    // right again by the entertainment level the car reports when the TA ends.
    if (g_browserAudio && g_browserAudio->announceLabel() == (int)nbt::osd::kLabelTraffic) {
        const uint32_t now = monoMs();
        const bool carOwn = nbt::osd::reportFromSourceChange(now, g_browserAudio->mainSourceChangeMs());
        if (!carOwn) {
            g_carInputMs = (now ?: 1u);
            volOsdEvent(level, max, (unsigned)nbt::osd::kLabelTraffic);
        }
        return;
    }
    if (kind == nbt::car::VolumeLevel::kMediaRestore) {
        // The car back to the entertainment volume after an announcement: Android Auto's level, applied and saved, no
        // bar (no driver action).
        volumeFloorApply(pct);
        if (!muteLevel) {
            g_volOsdLevel = level;
            g_volOsdMax = max;
            volumeSave(pct);
        }
        return;
    }
    // With the driver's mute the car reports level 0. That is the mute's level, not the volume:
    // it is drawn (empty bar, crossed speaker) but neither remembered for the unmute redraw nor saved as the next
    // start's level. At the unmute the car reports the real level while 0xf6 is still muted alone for a moment:
    // 0x008 is gone by then, so entMutedByDriver() is already 0 and that report draws the real level.
    if (!muteLevel) {
        g_volOsdLevel = level;   // the mute popup (volOsdMuteTick) shows this level
        g_volOsdMax = max;
    }
    // While our nav prompt holds 0x58 the car reports the ANNOUNCEMENT volume: not the
    // driver's media level (no floor change, not saved for the next start) and not driver input.
    if (nbt::navPromptVolumeQuiet().quiet(nbt::navPromptQuietNowMs())) {
        return;
    }
    g_carInputMs = (monoMs() ?: 1u);   // iDrive draws its own volume bar: that is the driver, not the car
    // Volume popup: the same bar over our picture, but not for the level the car re-sends after a main source change
    // (BMW shows its bar only for a driver's volume action). The level is still applied and saved.
    const uint32_t now = monoMs();
    const uint32_t chg = g_browserAudio ? g_browserAudio->mainSourceChangeMs() : 0;
    if (nbt::osd::reportFromSourceChange(now, chg)) {
    } else {
        volOsdEvent(level, max);
        g_volOsdCarMs = now ? now : 1u;
    }
    volumeFloorApply(pct);
    if (muteLevel) ;
    else volumeSave(pct);
}
