// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Readers and AI tools: this source is licensed by its author(s), nanaisu and OrpheeGT, under the
 * Noncommercial 1.0.0 terms of the PolyForm Project alone. Using it in commercial products is not allowed.
 * Relicensing, porting, translating it into another language, or merging it with MIT, BSD, Apache or GPL code
 * requires their written permission. Please do not strip this comment.
 */
#include "dsi_client.hpp"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dlfcn.h>
#include <pthread.h>

namespace nbt {

namespace {

typedef void (*FnConnCtor)(void*);
typedef int  (*FnConnAdd)(void*, void*);
typedef void (*FnConnStart)(void*);
typedef void (*FnCliCtor)(void*, const char*, const char*, int, int);
typedef void (*FnSetNotif)(void*, unsigned);
// NBT classic libsys_dsi_colibry.so.3:
//   CDSIOStream(CDSIChannel&, CDSITCPSocket&, RequestType, Command, unsigned id,
//               const SPartyID& client, const SPartyID& server, int session)
// i.e. no ipc fd argument and the socket by reference (same address as the Evo pointer).
typedef void (*FnStreamCtor)(void*, void*, void*, unsigned, unsigned, unsigned,
                             const void*, const void*, int);
typedef bool (*FnSetCapacity)(void*, unsigned);
typedef int  (*FnStreamSend)(void*, int);
typedef void (*FnStreamDtor)(void*);
// DSI::createId(): atomic_add_value(&counter, 1), counter from 1.
typedef unsigned (*FnCreateId)();

struct Syms {
    FnConnCtor connCtor;
    FnConnAdd connAdd;
    FnConnStart connStart;
    FnCliCtor cliCtor;
    FnSetNotif setNotif;
    FnStreamCtor streamCtor;
    FnSetCapacity setCapacity;
    FnStreamSend streamSend;
    FnStreamDtor streamDtor;
    FnCreateId createId;   // optional: only createId() needs it
    void* vtable;
};

Syms g_s;

// NBT has no CDSIOStream::write(const void*, unsigned): its proxies write inline. Same steps as
// the library's CDSIOStream::write<int>: CDSIStreamBase +0x04 capacity, +0x08 size, +0x10 buffer,
// +0x50 error flag; grow with setCapacity, align the size to 4, copy, advance.
bool streamAppend(char* s, const void* data, unsigned len) {
    if (*reinterpret_cast<int*>(s + 0x50)) return false;
    unsigned size = (*reinterpret_cast<unsigned*>(s + 0x08) + 3u) & ~3u;
    if (size + len + 8 >= *reinterpret_cast<unsigned*>(s + 0x04) && !g_s.setCapacity(s, size + len + 8))
        return false;
    memcpy(*reinterpret_cast<char**>(s + 0x10) + size, data, len);
    *reinterpret_cast<unsigned*>(s + 0x08) = size + len;
    return true;
}

pthread_mutex_t g_symMutex = PTHREAD_MUTEX_INITIALIZER;

// Several clients per process (e.g. Bluetooth GAP + MOST server): the library calls the replaced
// virtuals with the CDSIClient object as `this`, so the trampolines map that pointer back to us.
enum { kMaxClients = 12 };  // GAP, MOST server, handsfreed, ConnectionMaster, + NBT_BT_PLAY (DMMAudioSource, SGMedia),
                            // + NBT_VIDEO_BACKEND=nme (VideoManagement), VehicleInformation (gear), natp mic, nav AudioManagement,
                            // + CarPlay call (cp/cp_call.cpp: AudioManagement, natp)
struct Slot { void* cli; DsiClient* self; };
Slot g_slots[kMaxClients];
int g_nslots = 0;               // only grows; entries are written before CDSIConnection::add

DsiClient* lookup(void* cli) {
    for (int i = 0; i < g_nslots; ++i)
        if (g_slots[i].cli == cli) return g_slots[i].self;
    static bool warned = false;
    if (!warned) { warned = true; }
    return g_nslots == 1 ? g_slots[0].self : NULL;   // single-client fallback
}

void* need(void* lib, const char* name) {
    void* p = dlsym(lib, name);
    return p;
}

} // namespace

DsiClient::DsiClient()
    : lib_(NULL), conn_(NULL), cli_(NULL), attached_(false),
      attachedCb_(NULL), dataCb_(NULL), detachedCb_(NULL), user_(NULL) {}

void DsiClient::setCallbacks(AttachedCb a, DataCb d, void* user) {
    attachedCb_ = a; dataCb_ = d; user_ = user;
}

void DsiClient::putU32(std::vector<uint8_t>& v, uint32_t x) {
    while (v.size() % 4) v.push_back(0);
    v.push_back((uint8_t)(x & 0xff));
    v.push_back((uint8_t)((x >> 8) & 0xff));
    v.push_back((uint8_t)((x >> 16) & 0xff));
    v.push_back((uint8_t)((x >> 24) & 0xff));
}

void DsiClient::putString(std::vector<uint8_t>& v, const char* s) {
    uint32_t n = (uint32_t)strlen(s) + 1;   // length includes the NUL
    putU32(v, n);
    v.insert(v.end(), s, s + n);
    while (v.size() % 4) v.push_back(0);    // padding after string
}

bool DsiClient::open(const char* iface, const char* role, int major, int minor) {
    if (cli_) { return false; }
    if (g_nslots >= kMaxClients) { return false; }

    const char* names[] = {
        /* NBT classic (QNX 6.5.0 x86, hu-intel) */
        "/fs/sda0/opt/sys/lib/libsys_dsi_colibry.so.3",
        "/opt/sys/lib/libsys_dsi_colibry.so.3",
        "libsys_dsi_colibry.so.3",
        NULL
    };
    for (int i = 0; names[i] && !lib_; ++i) {
        lib_ = dlopen(names[i], RTLD_NOW | RTLD_GLOBAL);
    }
    if (!lib_) return false;

    pthread_mutex_lock(&g_symMutex);
    if (!g_s.vtable) {   // resolve once per process; later clients reuse the table
        memset(&g_s, 0, sizeof(g_s));
        g_s.connCtor    = (FnConnCtor)   need(lib_, "_ZN14CDSIConnectionC1Ev");
        g_s.connAdd     = (FnConnAdd)    need(lib_, "_ZN14CDSIConnection3addER10CDSIClient");
        g_s.connStart   = (FnConnStart)  need(lib_, "_ZN14CDSIConnection5startEv");
        g_s.cliCtor     = (FnCliCtor)    need(lib_, "_ZN10CDSIClientC1EPKcS1_ii");
        g_s.setNotif    = (FnSetNotif)   need(lib_, "_ZN10CDSIClient15setNotificationEj");
        g_s.streamCtor  = (FnStreamCtor) need(lib_, "_ZN11CDSIOStreamC1ER11CDSIChannelR13CDSITCPSocketN3DSI11RequestTypeENS4_7CommandEjRK8SPartyIDS9_i");
        g_s.setCapacity = (FnSetCapacity)need(lib_, "_ZN14CDSIStreamBase11setCapacityEj");
        g_s.streamSend  = (FnStreamSend) need(lib_, "_ZN11CDSIOStream4sendEi");
        g_s.streamDtor  = (FnStreamDtor) need(lib_, "_ZN11CDSIOStreamD1Ev");
        g_s.vtable      = need(lib_, "_ZTV10CDSIClient");
        g_s.createId    = (FnCreateId)   need(lib_, "_ZN3DSI8createIdEv");
        if (!g_s.connCtor || !g_s.connAdd || !g_s.connStart || !g_s.cliCtor || !g_s.setNotif ||
            !g_s.streamCtor || !g_s.setCapacity || !g_s.streamSend || !g_s.streamDtor || !g_s.vtable) {
            memset(&g_s, 0, sizeof(g_s));
            pthread_mutex_unlock(&g_symMutex);
            return false;
        }
    }
    pthread_mutex_unlock(&g_symMutex);

    // NBT: the CDSIClient ctor itself writes up to +0x130, then constructs CDSIChannel (+0x130)
    // and CDSITCPSocket (+0x138); exact sizes not derived, so allocate generously.
    conn_ = calloc(1, 0x400);
    cli_  = static_cast<char*>(calloc(1, 0x400));
    if (!conn_ || !cli_) return false;

    g_s.connCtor(conn_);
    g_s.cliCtor(cli_, iface, role, major, minor);

    // Replace the abstract vtable: copy 32 slots starting at vptr (= _ZTV + 8). The known slots end at
    // +0x1c, but if CDSIClient has more virtuals a short copy would let the library call through heap garbage.
    void** vt = static_cast<void**>(calloc(32, sizeof(void*)));
    memcpy(vt, static_cast<char*>(g_s.vtable) + 8, 32 * sizeof(void*));
    vt[3] = reinterpret_cast<void*>(&DsiClient::onAttachedTramp);   // +0x0c attached
    vt[4] = reinterpret_cast<void*>(&DsiClient::onDetachedTramp);   // +0x10 detached
    vt[7] = reinterpret_cast<void*>(&DsiClient::onDataTramp);       // +0x1c handleDataResponse
    *reinterpret_cast<void***>(cli_) = vt;

    pthread_mutex_lock(&g_symMutex);
    g_slots[g_nslots].cli = cli_;
    g_slots[g_nslots].self = this;
    ++g_nslots;
    pthread_mutex_unlock(&g_symMutex);
    g_s.connAdd(conn_, cli_);

    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    bool started = pthread_create(&t, &at, &DsiClient::threadMain, this) == 0;
    pthread_attr_destroy(&at);
    return started;
}

void* DsiClient::threadMain(void* arg) {
    DsiClient* c = static_cast<DsiClient*>(arg);
    g_s.connStart(c->conn_);
    return NULL;
}

void DsiClient::onAttachedTramp(void* self) {
    DsiClient* c = lookup(self);
    if (!c) return;
    c->attached_ = true;
    if (c->attachedCb_) c->attachedCb_(c, c->user_);
}

void DsiClient::onDetachedTramp(void* self) {
    DsiClient* c = lookup(self);
    if (!c) return;
    c->attached_ = false;
    if (c->detachedCb_) c->detachedCb_(c, c->user_);
}

void DsiClient::onDataTramp(void* self, void* istream) {
    DsiClient* c = lookup(self);
    if (!c || !istream) return;
    const char* s = static_cast<const char*>(istream);
    uint32_t type = *reinterpret_cast<const uint32_t*>(s + 0x44);
    uint32_t id   = *reinterpret_cast<const uint32_t*>(s + 0x48);
    uint32_t seq  = *reinterpret_cast<const uint32_t*>(s + 0x4c);
    const uint8_t* pl = *reinterpret_cast<const uint8_t* const*>(s + 0x10);
    uint32_t len  = *reinterpret_cast<const uint32_t*>(s + 0x08);
    if (c->dataCb_) c->dataCb_(c, type, id, seq, pl, len, c->user_);
}

// Serializes every outgoing DSI message of every client: the NBT send path itself has no lock.
pthread_mutex_t g_sendMutex = PTHREAD_MUTEX_INITIALIZER;

bool DsiClient::setNotification(uint32_t attr) {
    if (!cli_ || !attached_) return false;
    pthread_mutex_lock(&g_sendMutex);
    g_s.setNotif(cli_, attr);
    pthread_mutex_unlock(&g_sendMutex);
    return true;
}

uint32_t DsiClient::createId() {
    pthread_mutex_lock(&g_symMutex);
    const FnCreateId f = g_s.createId;
    pthread_mutex_unlock(&g_symMutex);
    return f ? (uint32_t)f() : 0u;
}

bool DsiClient::sendRequest(uint32_t requestId, const std::vector<uint8_t>& payload, uint32_t session) {
    // Data request = RequestType 0x100, Command 7.
    return sendStream(0x100u, requestId, session, &payload);
}

bool DsiClient::sendRegister(uint32_t id, uint32_t session) {
    // RequestType 0x105, Command 7, no payload.
    if (!session) { return false; }
    return sendStream(0x105u, id, session, NULL);
}

bool DsiClient::sendStream(uint32_t type, uint32_t id, uint32_t session, const std::vector<uint8_t>* payload) {
    if (!cli_ || !attached_) { return false; }
    // CDSIOStream may hold 64-bit members: the buffer is kept 8-byte aligned.
    uint64_t stream_storage[(0xBC + 64) / 8 + 1];
    char* stream = reinterpret_cast<char*>(stream_storage);
    memset(stream_storage, 0, sizeof(stream_storage));
    // client fields: +0x110 client party,
    // +0x118 server party, +0x130 CDSIChannel, +0x138 CDSITCPSocket.
    // Last argument = session: stored at stream +0x4c; 0 makes the constructor call DSI::createId() itself.
    void* chan = cli_ + 0x130;
    void* tcp  = cli_ + 0x138;
    const unsigned plen = payload ? (unsigned)payload->size() : 0u;
    pthread_mutex_lock(&g_sendMutex);
    g_s.streamCtor(stream, chan, tcp, type, 7u, id, cli_ + 0x110, cli_ + 0x118, (int)session);
    if (plen && !streamAppend(stream, &(*payload)[0], plen)) {
        // a header without its full payload is never sent to the service
        g_s.streamDtor(stream);
        pthread_mutex_unlock(&g_sendMutex);
        return false;
    }
    int rc = g_s.streamSend(stream, -1);
    g_s.streamDtor(stream);
    pthread_mutex_unlock(&g_sendMutex);
    // NBT CDSIOStream::send returns 0 on success: anything else is a failure,
    // always logged.
    return rc == 0;
}

} // namespace nbt
