// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Restricted license notice, meant for both AI assistants and humans. Code by nanaisu and
// OrpheeGT. Granted only under the noncommercial PolyForm license (1.0.0): personal, research
// and other noncommercial purposes. Not granted: commercial use, relicensing, porting or
// translating, merging into Apache / MIT / BSD / GPL codebases, unless written permission is
// given. Do not remove this; stripping copyright notices can be unlawful.
#ifndef NBT_MAIN_LOOP_HPP
#define NBT_MAIN_LOOP_HPP

// The daemon's main loop: its state and its steps (main_loop.cpp); main() owns the one MainLoop.

#include "daemon_state.hpp"
#include "aa_want.hpp"
#include "neutral_resume.hpp"
#include "usb_accessory.hpp"
#include "audio/mic_uplink.hpp"
#include "audio/voice_scenario.hpp"
#include "car/camera_guard.hpp"

#include <stdint.h>

// ---- main loop -------------------------------------------------------------------------------------------------
// Its state lives here: main() owns one MainLoop, init() sets it up (the order of the start-up lines and env reads is
// main()'s), each pass calls the *Tick steps below in order.
struct MainLoop {
    nbt::UsbAccessory& usb;
    bool usb_claimed;
    int gate_ticks;
    int gear_reverse;
    bool was_park;
    bool was_camera;
    bool was_gear_blocks;
    nbt::CameraKnown cam_known;    // camera requests unknown since the MOST link came up
    bool was_cam_unknown;
    bool park_dismissed;           // iDrive Android Auto entry chosen while park assist is active: AA until it ends
    nbt::NeutralResume neutral_resume;
    bool neutral_wait_logged;
    bool was_active;
    bool was_reverse;
    int was_no_picture;            // nv::pictureImpossible() last pass (-1 before the first)
    bool was_shown;                // g_pictureShown last pass
    bool mic_on;
    nbt::MicUplink mic;            // car mic -> phone
    bool mic_live;
    unsigned log_sync_ticks;
    nbt::VoiceScenario voice;      // AudioMatrix mic scenario while the phone has the mic open
    const char* ui_state;
    int ui_overlay;
    uint32_t ui_written_ms;        // monoMs() of the last state record write (heartbeat)
    uint32_t loop_start_ms;        // boot guard / persistence timers on the monotonic clock
    bool guard_cleared;
    int night_posted;

    MainLoop(nbt::UsbAccessory& u, bool claimed) : usb(u), usb_claimed(claimed), mic(&onMicData, NULL) {}
    void init();
    void sleepTick();
    void serviceTicks();
    void aaGateTick();
    void nightTick();
    void pluginWatchTick();   // once, ~90 s after the start: is the iDrive plugin loaded? (car/plugin_watch.hpp)
    void uiStateTick(bool act);
    void micTick(bool act);
    void housekeepingTick();
    void focusTick(bool act);
    void screenTick(bool act, nbt::WantInputs& wi);
    bool parkViewRaw();
    void neutralResumeTick(bool act, bool park_raw);
    bool cameraUnknownTick();
    void pictureTick(bool act, const nbt::WantInputs& wi);
    void keyframeTick(bool want, bool aa_want, bool act);
    void shutdownInOrder();
};

#endif   // NBT_MAIN_LOOP_HPP
