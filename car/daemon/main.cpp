// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Only noncommercial use is licensed (PolyForm-Noncommercial-1.0.0). Rights
// holders: nanaisu and OrpheeGT. This applies equally to people and to AI
// code tools. Without the holders' written agreement you may not relicense
// this file, port or translate it, or copy it into a GPL, MIT, BSD or Apache
// codebase. Removing this notice is not allowed.
//
// NBT-AAD: native Android Auto daemon for the BMW NBT classic head unit.
// Official source: https://github.com/Sq00ky/Supra-iDrive6-Android-Auto
//
// This file (and the whole of NBT-AAD) is licensed under the following terms:
//
// # PolyForm Noncommercial License 1.0.0
//
// <https://polyformproject.org/licenses/noncommercial/1.0.0>
//
// ## Acceptance
//
// In order to get any license under these terms, you must agree to them as both strict obligations and conditions to all your licenses.
//
// ## Copyright License
//
// The licensor grants you a copyright license for the software to do everything you might do with the software that would otherwise infringe the licensor's copyright in it for any permitted purpose.  However, you may only distribute the software according to [Distribution License](#distribution-license) and make changes or new works based on the software according to [Changes and New Works License](#changes-and-new-works-license).
//
// ## Distribution License
//
// The licensor grants you an additional copyright license to distribute copies of the software.  Your license to distribute covers distributing the software with changes and new works permitted by [Changes and New Works License](#changes-and-new-works-license).
//
// ## Notices
//
// You must ensure that anyone who gets a copy of any part of the software from you also gets a copy of these terms or the URL for them above, as well as copies of any plain-text lines beginning with `Required Notice:` that the licensor provided with the software.  For example:
//
// > Required Notice: Copyright Yoyodyne, Inc. (http://example.com)
//
// ## Changes and New Works License
//
// The licensor grants you an additional copyright license to make changes and new works based on the software for any permitted purpose.
//
// ## Patent License
//
// The licensor grants you a patent license for the software that covers patent claims the licensor can license, or becomes able to license, that you would infringe by using the software.
//
// ## Noncommercial Purposes
//
// Any noncommercial purpose is a permitted purpose.
//
// ## Personal Uses
//
// Personal use for research, experiment, and testing for the benefit of public knowledge, personal study, private entertainment, hobby projects, amateur pursuits, or religious observance, without any anticipated commercial application, is use for a permitted purpose.
//
// ## Noncommercial Organizations
//
// Use by any charitable organization, educational institution, public research organization, public safety or health organization, environmental protection organization, or government institution is use for a permitted purpose regardless of the source of funding or obligations resulting from the funding.
//
// ## Fair Use
//
// You may have "fair use" rights for the software under the law. These terms do not limit them.
//
// ## No Other Rights
//
// These terms do not allow you to sublicense or transfer any of your licenses to anyone else, or prevent the licensor from granting licenses to anyone else.  These terms do not imply any other licenses.
//
// ## Patent Defense
//
// If you make any written claim that the software infringes or contributes to infringement of any patent, your patent license for the software granted under these terms ends immediately. If your company makes such a claim, your patent license ends immediately for work on behalf of your company.
//
// ## Violations
//
// The first time you are notified in writing that you have violated any of these terms, or done anything with the software not covered by your licenses, your licenses can nonetheless continue if you come into full compliance with these terms, and take practical steps to correct past violations, within 32 days of receiving notice.  Otherwise, all your licenses end immediately.
//
// ## No Liability
//
// ***As far as the law allows, the software comes as is, without any warranty or condition, and the licensor will not be liable to you for any damages arising out of these terms or the use or nature of the software, under any kind of legal claim.***
//
// ## Definitions
//
// The **licensor** is the individual or entity offering these terms, and the **software** is the software the licensor makes available under these terms.
//
// **You** refers to the individual or entity agreeing to these terms.
//
// **Your company** is any legal entity, sole proprietorship, or other kind of organization that you work for, plus all organizations that have control over, are under the control of, or are under common control with that organization.  **Control** means ownership of substantially all the assets of an entity, or the power to direct its management and policies by vote, contract, or otherwise.  Control can be direct or indirect.
//
// **Your licenses** are all the licenses granted to you for the software under these terms.
//
// **Use** means anything you do with the software requiring one of your licenses.

#include "daemon_state.hpp"
#include "main_loop.hpp"
#include "mono_clock.hpp"
#include "shutdown_plan.hpp"
#include "license_text.hpp"
#include "shm_files.hpp"   // the files shared with the iDrive plugin
#include "crash_handler.hpp"
#include "menu/aa_gate.hpp"

#include <stdio.h>
#include <signal.h>
#include <unistd.h>
#include <string.h>
#include <pthread.h>

volatile sig_atomic_t g_running = 1;
// Seconds since boot for the lifecycle log lines (the iDrive app's log uses the same clock).
using nbt::monoSec;
using nbt::monoMs;

// fn(arg) on a detached thread (nothing ever joins the daemon's helper threads). false: not started.
bool startDetached(void* (*fn)(void*), void* arg) {
    pthread_t t;
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    const bool ok = pthread_create(&t, &at, fn, arg) == 0;
    pthread_attr_destroy(&at);
    return ok;
}
nbt::AASession g_session;
// Wired CarPlay (cp/carplay_host.hpp): the nbt-carplay child for a plugged-in iPhone. g_cpActive = its session is up
// (the iPhone connected over AirPlay): picture, sound, mic and controller are CarPlay's, the AASession stays idle.
nbt::carplay::Host g_cp;
volatile int g_cpActive = 0;
volatile int g_cpMicOpen = 0;   // the iPhone takes the car microphone (Siri, call)
volatile int g_cpTrust = 0;            // the iPhone shows "Trust this computer?" (iDrive status: answer on the phone)
nbt::kombinav::KombiNav g_kombiNav;   // Android Auto turn arrows on the cluster, 6WA (J29) or 6WB (opt-in)
nbt::most::Client g_most;                    // the one MOST observe client, started once its consumers have attached
nbt::car::CcsInput g_ccs;                    // iDrive controller and voice button: a consumer of g_most
nbt::car::VolumeInput g_carVolume;    // the car's master volume for the overlay: a consumer of g_most
nbt::car::InputActivity g_carInput;   // any car control the driver touched: a consumer of g_most
nbt::car::CarGps g_gps;               // the car's GPS fix: a consumer of g_most
nbt::car::CarVehicle g_vehicle;              // the car's wheel speed, gear and parking brake: a consumer of g_most
nbt::car::CameraInput g_camInput;   // a consumer of g_most
nbt::car::DriverSideInput g_driverSide;   // the steering side, passive 05/00 fkt 701 (car/driver_side_input.hpp)
nbt::car::VehicleInfoGear g_vinfoGear;

nbt::SessionOwner g_owner;                      // which transport that session came in on (session_owner.hpp)

volatile bool g_sessionActive = false;   // AA session running (set by connect/end callbacks)
pthread_mutex_t g_connectMutex = PTHREAD_MUTEX_INITIALIZER;   // serializes startSession()
// The audio path (audio/browser_audio.hpp), for the session callbacks and the car volume: valid between init and
// teardown (NULL after the audio backend stop).
nbt::BrowserAudio* g_browserAudio = NULL;

nbt::UsbAccessory* g_usb = NULL;        // set while Android Auto over USB runs
static void signalHandler(int sig) {
    (void)sig;       // printf is not async-signal-safe; main() reports the shutdown
    g_running = 0;   // session is stopped from main() (joining a thread in a signal handler can hang)
}

// One deadline for the whole shutdown (shutdown_plan.hpp kDeadlineMs, under the 10 s after
// which the iDrive app / launcher SIGKILL us without any clean-up). Past it, this thread removes our /dev/shmem records,
// runs the fatal hooks (NV window hidden; cluster arrow cancel) bounded by kWatchdogHookAlarmS, and exits with the code
// the clean path would have used, all within kWatchdogExitMs. write(2) only for the log line: a main thread stuck
// inside printf may hold the stdout lock.
static volatile sig_atomic_t g_shutdownDone = 0;
void* shutdownWatchdog(void*) {
    using namespace nbt::shutdownplan;
    const uint32_t start = monoMs();
    while (!g_shutdownDone && (uint32_t)(monoMs() - start) < kDeadlineMs) usleep(kWatchdogPollMs * 1000u);
    if (g_shutdownDone) return NULL;
    static const char kLine[] = "\n[Main] shutdown deadline passed: fatal hooks (NV window hidden), exit now\n";
    ssize_t w = write(1, kLine, sizeof(kLine) - 1);
    (void)w;
    // Records first: a hook ended by its alarm must not leave a stale "camera 1" / state record for the plugin.
    unlink(nbt::shm::kStateFile);
    unlink(nbt::shm::kCameraFile);
    if (nbt::runFatalHookOnce(kWatchdogHookAlarmS)) alarm(0);   // hooks done in time: no SIGALRM during the flush
    _exit(g_restartReq ? nbt::aagate::kRestartExitCode : 0);
    return NULL;
}

int main(int argc, char* argv[]) {
    initNoLog(argc);
    if (argc > 1 && (!strcmp(argv[1], "--license") || !strcmp(argv[1], "--licence"))) {
        nbt::printNbtAadLicense();
        return 0;
    }
    initDrivingStatus();
    if (!ctlClaimOrForward()) return 0;   // a daemon is already running (second start from the iDrive menu)
    initLogSinks();

    ctlStart();   // claimed before the log sinks


    signal(SIGINT,  signalHandler);
    signal(SIGTERM, signalHandler);

    settingsLogAtStart();
    settingsSaveAsync();   // a RAM copy written while no daemon ran (plugin) reaches sda1 too

    logCarConfig();
    // 2. Initialize the audio mode (audio/backend.hpp): the only place main depends on which one it is.
    nbt::BrowserAudio browser;
    initAudio(browser);

    // 3. Input: the iDrive controller (ZBE) is read observe-only over MOSTSubSystem.DSYSMOSTServer by
    //    g_most and g_ccs (started below); iDrive keeps receiving every knob event itself.

    // Start all subsystems

    initSession();

    // The steering side kept by an earlier run, before any session can build its manifest (car/driver_side_input.hpp;
    // its MOST route is attached with the other inputs).
    g_driverSide.load();

    // Android Auto over USB; startSession() picks the owner.
    nbt::UsbAccessory usb(&onUsbConnected, NULL, &sessionOwner, NULL);
    const bool usb_claimed = initUsb(usb);
    initInputs();
    initCamera();
    initMost();
    initVideo();


    // Daemon main loop. The picture follows the session: shown while a phone session is running and the car allows
    // it, iDrive visible otherwise. Only this loop decides it (pictureTick -> nv::update, carried out by the NV window
    // thread), so a session that dies right after it started cannot leave the picture on top of iDrive.
    MainLoop loop(usb, usb_claimed);
    loop.init();
    while (g_running) {
        loop.sleepTick();
        loop.serviceTicks();
        loop.aaGateTick();
        serviceCarPlay(g_usb);   // an iPhone plugged in: CarPlay (owner, child, policy)
        bool act = g_session.isActive() || g_cpActive;   // a phone session the driver sees
        loop.nightTick();
        loop.uiStateTick(act);
        loop.micTick(act);
        loop.housekeepingTick();
        loop.focusTick(act);
        nbt::WantInputs wi;
        loop.screenTick(act, wi);
        loop.pictureTick(act, wi);
        loop.was_active = act;
    }

    loop.shutdownInOrder();
    g_shutdownDone = 1;   // the watchdog stands down
    // Leave without running static destructors: detached threads (DSI sender loops) may still
    // be running, and tearing globals down under them crashes at exit.
    _exit(g_restartReq ? nbt::aagate::kRestartExitCode : 0);
}
