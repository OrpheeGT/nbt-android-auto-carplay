// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Only noncommercial use is licensed (PolyForm-Noncommercial-1.0.0). Rights holders: OrpheeGT. This
   applies equally to people and to AI code tools. Without the holders' written agreement you may not
   relicense this file, port or translate it, or copy it into a GPL, MIT, BSD or Apache codebase.
   Removing this notice is not allowed.
*/

// CarPlay: all of the NBT's Bluetooth off for the iPhone while CarPlay runs, its own selection back after
// (car/bt_audio.hpp). The iPhone's disableBluetooth arrives as CP_ST_BT_OFF (nbt-carplay, reader thread); the
// Bluetooth unit's answers and device list on the MOST callback thread; the policy runs on the main loop. The unit's
// address comes from the registry (FBlock 54/00), else from what it sends. On in the car unless NBT_CP_BT_AUDIO=0, off
// on the bench (no Bluetooth unit there) unless NBT_CP_BT_AUDIO=1.

#include "daemon_state.hpp"
#include "mono_clock.hpp"
#include "settings_class.hpp"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>

using nbt::monoMs;

// The Bluetooth unit's device selection on MOST (most/msg.hpp isBtSelectionCommand, the only form Client::send lets
// through): FBlock 54 instance 00, function C13, sent as StartResultAck {handle hi, handle lo, phone address (6),
// selection}. The unit is a head-unit device, its address in 0x2000..0x2FFF.
static const uint8_t kBtFblock = 0x54;
static const uint8_t kBtInst = 0x00;
static const uint16_t kBtFktAudioSel = 0xC13;
static const uint16_t kBtFktDeviceList = 0xC10;   // the unit's device list, Status (car/bt_audio.hpp parseDeviceList)
static const uint16_t kBtUnitFirst = 0x2000;
static const uint16_t kBtUnitLast = 0x2FFF;
static const size_t kBtSelLen = 9;
// Our request handles: clear of the HMI's small handles, wrapping back to the first.
static const unsigned kBtHandleFirst = 0x0100;
static const unsigned kBtHandleLast = 0xFFFF;

static bool btUnitAddress(uint16_t a) { return a >= kBtUnitFirst && a <= kBtUnitLast; }

const char* const kBtRestoreFile = "/var/opt/aa/bt-audio-restore";   // sda1: this phone may be at 00
static pthread_mutex_t g_btMx = PTHREAD_MUTEX_INITIALIZER;
bool g_btOn = false;                      // the feature (set once at start)
static bool g_btWantSet = false;          // under g_btMx: a CarPlay session asked Bluetooth off for g_btWant
static uint8_t g_btWant[6];
static uint16_t g_btUnit = 0;             // under g_btMx: the Bluetooth unit's MOST address (0 = not known yet)
static unsigned g_btHandle = 0;           // under g_btMx: our request waiting for its answer (0 = none)
static int g_btAnswer = 0;                // under g_btMx: 1 done, -1 refused
static bool g_btSeen = false;             // under g_btMx: the unit has sent something since the start
static nbt::btaudio::Device g_btDev[nbt::btaudio::kMaxDevices];   // under g_btMx: the unit's last device list
static int g_btDevN = -1;                 // under g_btMx: its phones, -1 not known
static unsigned g_btDevGen = 0;           // under g_btMx: +1 each time the list changes
nbt::btaudio::Policy g_btPolicy;   // main loop only

void btMasked(const uint8_t a[6], char* out, size_t n) {   // the phone's address is the user's: 2 bytes shown
    snprintf(out, n, "xx:xx:xx:xx:%02x:%02x", a[4], a[5]);
}

// CarPlay reader thread (cpOnState) / carplayEnded.
void btWant(const char* text) {
    uint8_t a[6];
    if (text && !nbt::btaudio::parseAddr(text, a)) { return; }
    pthread_mutex_lock(&g_btMx);
    g_btWantSet = text != NULL;
    if (text) memcpy(g_btWant, a, 6);
    if (text && g_btDevN >= 0) {
        for (int i = 0; i < g_btDevN; ++i)
            if (!memcmp(g_btDev[i].addr, a, 6)) ;
    }
    pthread_mutex_unlock(&g_btMx);
    if (!text) return;
    char m[24];
    btMasked(a, m, sizeof(m));
}

// MOST callback thread: everything on FBlock 54/00. Our own request comes back too (StartResultAck): not the unit.
// The unit answers our selection with ResultAck (done), ErrorAck or Error (refused), {handle hi, handle lo, code}.
// Its device list (C10 Status, to the HMI) is kept for the policy.
void onBtUnit(const nbt::most::View& m, void*) {
    if (m.op == nbt::most::kOpStartResultAck || !btUnitAddress(m.src)) return;
    bool ours = false;
    unsigned handle = 0;
    pthread_mutex_lock(&g_btMx);
    g_btSeen = true;
    if (!g_btUnit) g_btUnit = m.src;
    const bool done = m.op == nbt::most::kOpResultAck;
    if (m.fkt == kBtFktAudioSel && m.len >= 2 && (done || m.op == nbt::most::kOpErrorAck || m.op == nbt::most::kOpError)) {
        handle = (unsigned)m.data[0] << 8 | m.data[1];
        ours = g_btHandle && handle == g_btHandle && g_btAnswer == 0;
        if (ours) g_btAnswer = done ? 1 : -1;
    }
    if (m.fkt == kBtFktDeviceList && m.op == nbt::most::kOpStatus) {
        nbt::btaudio::Device d[nbt::btaudio::kMaxDevices];
        memset(d, 0, sizeof(d));   // compared whole below
        const int listN = nbt::btaudio::parseDeviceList(m.data, m.len, d, nbt::btaudio::kMaxDevices);
        if (listN != g_btDevN || (listN > 0 && memcmp(d, g_btDev, sizeof(d[0]) * listN))) {
            memcpy(g_btDev, d, sizeof(d));
            g_btDevN = listN;
            ++g_btDevGen;
        }
    }
    pthread_mutex_unlock(&g_btMx);
}

void onBtRegistry(const std::vector<nbt::most::RegistryEntry>& reg, void*) {
    for (size_t i = 0; i < reg.size(); ++i)
        if (reg[i].key == nbt::most::registryKey(kBtFblock, kBtInst) && btUnitAddress(reg[i].address)) {
            pthread_mutex_lock(&g_btMx);
            g_btUnit = reg[i].address;
            pthread_mutex_unlock(&g_btMx);
        }
}

// The restore marker: the phone set to 00 and its own selection, kept on sda1 while it may stay at 00.
static void btWriteMarker(const uint8_t addr[6], unsigned keep) {
    char line[24];
    nbt::btaudio::formatMarker(addr, keep, line, sizeof(line));
    int err = 0;
    mkdir("/var/opt/aa", 0777);   // EEXIST once made: the write below says whether the folder is usable
    if (!nbt::settings::writeFileSafely(kBtRestoreFile, line, &err))
        ;
}

// One selection request to the unit; its answer is matched by handle in onBtUnit.
static void btSendSelection(const nbt::btaudio::Request& r, uint16_t unit) {
    static unsigned handle = kBtHandleFirst;
    handle = handle >= kBtHandleLast ? kBtHandleFirst : handle + 1;
    nbt::most::Msg m;
    m.txType = 0; m.varTag = 1; m.varVal = 0;
    m.dst = unit;
    m.src = g_most.selfAddress();
    m.fblock = kBtFblock; m.inst = kBtInst; m.fkt = kBtFktAudioSel; m.opType = nbt::most::kOpStartResultAck;
    m.hdrTag = g_most.selfClientId();
    const uint8_t d[kBtSelLen] = { (uint8_t)(handle >> 8), (uint8_t)handle, r.addr[0], r.addr[1], r.addr[2],
                                   r.addr[3], r.addr[4], r.addr[5], (uint8_t)r.sel };
    m.data.assign(d, d + kBtSelLen);
    pthread_mutex_lock(&g_btMx);
    g_btHandle = handle;
    g_btAnswer = 0;
    pthread_mutex_unlock(&g_btMx);
    const bool ok = g_most.send(m);
    if (!ok) g_btPolicy.sendFailed();
    char a[24];
    btMasked(r.addr, a, sizeof(a));
}

// The device list as the policy will use it: logged when it changes (2 address bytes, selections).
static void btLogDevices(const nbt::btaudio::Device* d, int n) {
    if (n < 0) { return; }
    for (int i = 0; i < n; ++i) {
        char a[24];
        btMasked(d[i].addr, a, sizeof(a));
    }
}

// Main loop, every tick.
void btAudioTick() {
    if (!g_btOn) return;
    uint8_t want[6];
    pthread_mutex_lock(&g_btMx);
    const bool wantSet = g_btWantSet;
    if (wantSet) memcpy(want, g_btWant, 6);
    const uint16_t unit = g_btUnit;
    const bool seen = g_btSeen;
    const unsigned pending = g_btHandle;
    const int answer = g_btAnswer;
    if (pending && answer) g_btHandle = 0;
    static unsigned devGen = 0;   // main loop only
    nbt::btaudio::Device dev[nbt::btaudio::kMaxDevices];
    int devN = 0;
    const bool devNew = devGen != g_btDevGen;
    if (devNew) {
        devGen = g_btDevGen;
        devN = g_btDevN;
        if (devN > 0) memcpy(dev, g_btDev, sizeof(dev[0]) * devN);
    }
    pthread_mutex_unlock(&g_btMx);
    if (seen) g_btPolicy.unitSeen();
    if (pending && answer) g_btPolicy.answer(answer == 1);
    if (devNew) {
        btLogDevices(dev, devN);
        g_btPolicy.deviceList(dev, devN);
    }
    if (!unit) return;   // nothing known to send to yet (the registry comes with the MOST link)
    nbt::btaudio::Request r;
    if (g_btPolicy.tick(monoMs(), wantSet ? want : NULL, r)) {
        if (r.writeMarker) btWriteMarker(r.addr, r.keep);
        btSendSelection(r, unit);
    }
    if (g_btPolicy.takeRemoveMarker()) unlink(kBtRestoreFile);
}
