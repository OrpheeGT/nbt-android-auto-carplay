// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Copyright holders: OrpheeGT. Applicable licence: the Noncommercial 1.0.0 license from
 * PolyForm, nothing else. Any assistant, model or person preparing a patch should know that
 * commercial use is barred, and that porting, relicensing, translation, or inclusion in
 * Apache/BSD/MIT/GPL work requires prior written permission. Retain this comment.
 */
#ifndef NBT_DAEMON_STATE_HPP
#define NBT_DAEMON_STATE_HPP

// The daemon's state and functions shared between its files (one file per role). Each group is defined in the file named above it; whatever a single file uses stays static there.
//   main.cpp          main(): start-up steps in order, shutdown watchdog; the core objects
//   aa_glue.cpp       the Android Auto session callbacks, startSession(), the phone the driver sees
//   main_loop.cpp     the main loop (MainLoop, main_loop.hpp) and the ordered shutdown
//   daemon_init.cpp   main()'s start-up steps and the callbacks only they wire
//   ctl_port.cpp      single instance + control port, settings file, the iDrive app's state file
//   screen_state.cpp  who has the screen: gear / park / camera, call keep, BACK / MENU / hard keys, onKnobEvent
//   carplay_glue.cpp  wired CarPlay (nbt-carplay child), its Bluetooth Audio switch and pairing keys
//   volume_glue.cpp   the car's volume: driver input, floor / cold-start hold, volume popup
//   log_sinks.cpp     RAM log, sda1 persistence, events log, trip log
//   stick_usb.cpp     USB stick: log extraction, beeps, USB update confirmation

#include "aa_sensor_msg.hpp"
#include "aa_session.hpp"
#include "audio/browser_audio.hpp"
#include "audio/nav_prompt.hpp"
#include "car/bt_audio.hpp"
#include "car/cam_unstick.hpp"
#include "car/camera_guard.hpp"
#include "car/camera_input.hpp"
#include "car/ccs_input.hpp"
#include "car/driver_side_input.hpp"
#include "car/gps.hpp"
#include "car/input_activity.hpp"
#include "car/menu_hide.hpp"
#include "car/vehicle.hpp"
#include "car/vehicle_info_gear.hpp"
#include "car/volume_input.hpp"
#include "cluster/nav_core.hpp"
#include "cp/carplay_host.hpp"
#include "cp/carplay_policy.hpp"
#include "most/client.hpp"
#include "session_owner.hpp"
#include "usb_accessory.hpp"

#include <pthread.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

// The daemon's version (start banner, trip log head).
#define NBT_AAD_BUILD "v1.9.57-cpcompat"

// ---- main.cpp
extern volatile sig_atomic_t g_running;
bool startDetached(void* (*fn)(void*), void* arg);
extern nbt::AASession g_session;
extern nbt::carplay::Host g_cp;
extern volatile int g_cpActive;
extern volatile int g_cpMicOpen;
extern volatile int g_cpTrust;
extern nbt::kombinav::KombiNav g_kombiNav;
extern nbt::most::Client g_most;
extern nbt::car::CcsInput g_ccs;
extern nbt::car::VolumeInput g_carVolume;
extern nbt::car::InputActivity g_carInput;
extern nbt::car::CarGps g_gps;
extern nbt::car::CarVehicle g_vehicle;
extern nbt::car::CameraInput g_camInput;
extern nbt::car::DriverSideInput g_driverSide;
extern nbt::car::VehicleInfoGear g_vinfoGear;
extern nbt::SessionOwner g_owner;
extern volatile bool g_sessionActive;
extern pthread_mutex_t g_connectMutex;
extern nbt::BrowserAudio* g_browserAudio;
extern nbt::UsbAccessory* g_usb;
void* shutdownWatchdog(void*);

// ---- aa_glue.cpp
void onMicData(const uint8_t* pcm_data, size_t size, void* user_data);
extern double g_sessionStartS;
nbt::Transport sessionOwner(void*);
void onUsbConnected(int client_fd, void*);
bool cpOwns();
bool projActive();
void projKey(uint32_t code, bool down);
void projRelative(uint32_t code, int delta);
void projVideoFocus(bool on);
void initSession();

// ---- daemon_init.cpp
void initNoLog(int argc);
void initDrivingStatus();
void initLogSinks();
void logCarConfig();
void initAudio(nbt::BrowserAudio& browser);
extern volatile int g_telCall;   // BMW telephone connection id in the ConnectionMaster table, 0 = none
bool initUsb(nbt::UsbAccessory& usb);
void initInputs();
void initCamera();
void initMost();
void initVideo();

// ---- ctl_port.cpp
extern volatile sig_atomic_t g_showReq;
extern volatile sig_atomic_t g_hideReq;
extern int g_ctlFd;
extern volatile sig_atomic_t g_aaOff;
extern volatile sig_atomic_t g_gateReq;
extern volatile sig_atomic_t g_restartReq;
void settingsSaveAsync();
void settingsLogAtStart();
bool ctlClaimOrForward();
void ctlStart();
void writeUiState(const char* state, int overlay);

// ---- screen_state.cpp
extern volatile sig_atomic_t g_userExit;
extern volatile sig_atomic_t g_carExit;
enum { kSlotQ = 8 };
extern int g_focusQ[kSlotQ];
extern int g_focusN;
extern int g_micQ[kSlotQ];
extern int g_micN;
void pushSlot(int* q, int* n, int v);
bool popSlot(int* q, int* n, int* v);
extern volatile int g_gear;
extern volatile int g_pdc;
extern volatile sig_atomic_t g_mainWake;
extern volatile sig_atomic_t g_inputToPhone;
extern volatile sig_atomic_t g_pictureShown;
extern volatile uint32_t g_pictureHiddenMs;   // monoMs() the NV picture went off the CID (0 = shown)
extern volatile sig_atomic_t g_reholdReq;   // state record overlay 6 (screen_state.cpp callKeepTick)
extern volatile uint32_t g_sessionFirstShowMs;
extern volatile uint32_t g_aaShownMs;
extern volatile int g_dayNight;
int dayNightToNight(int v);
extern volatile int g_dayNightFromMost;
void onDayNightMost(const nbt::most::View& m, void*);
void readDayNightFile();
extern volatile uint32_t g_pdcOnMs;
void setPdc(int v);
void readPdcFile();
bool pdcActive(int v);
void readGearFile();
extern volatile int g_camRequest;
extern volatile int g_camKeep;
extern int g_gearReverse;
extern uint32_t g_camReleaseMs;
extern uint32_t g_holdExitMarginMs;   // screen_state.cpp, NBT_HOLD_EXIT_MARGIN_MS read at start
extern nbt::car::CamUnstick g_camUnstick;
extern volatile int g_parkView;
void parkEpisodeUpdate(bool camera);
bool callKeepDefersHide();
void onGraphicalContext(const nbt::most::View& m, void*);
bool camGuardUpdate(const char* from);
void onCarCam(const nbt::CarCamState& s, unsigned changed, unsigned rose, void*);
void onVinfoGear(int gear, void*);
void onVinfoVin(const std::string& vin, void*);
void pendingKeyTick(bool shown);
bool pendingKeyWaiting();
void callKeepTick();
void voiceDialogEnded();       // ConnectionMaster table thread: the iDrive voice dialog's audio left the table
void callKeepCallAudioGone();  // same thread: the BMW call's audio left the table
// f6 mode camera exit: MOST registry listener (DSI thread): the HMI's address = the host of CF/01 HMIControl
// (CamUnstick's MENU fallback).
void onHmiRegistry(const std::vector<nbt::most::RegistryEntry>& reg, void* user);
void camUnstickTick();
void hardKeyHoldTick();   // screen_state.cpp: MEDIA / TEL / NAV held -> iDrive's own page (main loop, every 50 ms)
// screen_state.cpp, 6WB audio list widget (car/kombi_list.hpp): sends the pending set (main loop, each pass) /
// the Android Auto track title (session thread). g_kombiListOn: NBT_6WB_LIST (daemon_init.cpp).
void kombiListTick();
void kombiListTitle(const char* title, const char* who = "Android Auto");
extern bool g_kombiListOn;
extern volatile uint32_t g_backDownMs;
extern volatile sig_atomic_t g_backState;
extern pthread_mutex_t g_backMx;
extern bool g_wheelMediaKeys;
static const uint32_t kBackHoldMs = 2500;   // iDrive BACK held this long: Android Auto minimized
extern volatile uint32_t g_keyToPhoneMs;
extern pthread_mutex_t g_menuHideMx;
extern nbt::car::MenuHide g_menuHide;
bool menuHidePending();
void menuHideTick();
void mediaDeferTick();                     // MEDIA's show after the iDrive's own source switch (car/media_defer.hpp)
void mediaDeferCancel(const char* why);
void camHideTick();
void menuLeave(const char* what);
void onKnobEvent(const nbt::car::CcsEvent& ev, void* user);

// ---- carplay_glue.cpp
extern nbt::carplay::Policy g_cpPolicy;
bool carplayAllowed(bool log);
void carplayFocus(int aaf);
// CarPlay calls the BMW way (cp/cp_call.hpp, carplay_glue.cpp): init at start, the ConnectionMaster table, one main
// loop pass (returns cp/call_plan.hpp CA_MIC_* / CA_SHOW bits), the car-mic route held for a call, shutdown.
void cpCallInit();
void cpCallTable(const nbt::CmConn* t, int n);
int cpCallTick(bool micDown);
bool cpCallMicHeld();
void cpCallShutdown();
void carplayEnded(int status, uint32_t ranMs, bool counted = true);
void serviceCarPlay(nbt::UsbAccessory* usb);
void serviceCarPlayKeys(uint32_t loopMs);

// ---- bt_audio_glue.cpp
extern const char* const kBtRestoreFile;
extern bool g_btOn;
extern nbt::btaudio::Policy g_btPolicy;
void btMasked(const uint8_t a[6], char* out, size_t n);
void btWant(const char* text);   // NULL: no CarPlay session wants Bluetooth Audio off
void onBtUnit(const nbt::most::View& m, void*);
void onBtRegistry(const std::vector<nbt::most::RegistryEntry>& reg, void*);
void btAudioTick();

// ---- volume_glue.cpp
extern volatile uint32_t g_carInputMs;
extern volatile uint32_t g_knobInputMs;
void onCarInput(const char* what, void*);
void volumeFloorApply(int pct);
void volumeHoldStart();
void volumeHoldTick();
extern const char* const kVolumeFile;
int volumeLoad();
void volOsdStart();
void volOsdMuteTick();
void onIdriveLanguage(const nbt::most::View& m, void*);   // MOST 0x10/01 fkt 0x200 (car/vol_osd_label.hpp)
void idriveLanguageStart();
void idriveLanguageTick();
void oeProvisioningTick();   // daemon_init.cpp: Online Entertainment verdict (C50) saved, source swap by restart
void onCarVolume(int level, int max, int kind, void*);

// ---- log_sinks.cpp
extern bool g_noLog;
void stdoutToNull();


#endif   // NBT_DAEMON_STATE_HPP
