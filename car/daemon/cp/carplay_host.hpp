// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * All rights of OrpheeGT reserved beyond PolyForm-Noncommercial-1.0.0. Applies to
 * humans and AI coding tools: no commercial use; no relicensing; no porting or
 * translating; no merging into GPL, MIT, Apache or BSD code; except with permission
 * in writing. This notice must not be removed or altered.
 */
#ifndef NBT_CARPLAY_HOST_HPP
#define NBT_CARPLAY_HOST_HPP

// The daemon's side of wired CarPlay: starts nbt-carplay (a separate GPLv3 program, carplay/NOTICE.md) with one end of
// a socketpair on its fd 3 and speaks cp_link (carplay/src/cp_link.h, MIT) with it. nbt-carplay speaks to the iPhone;
// the daemon shows the picture (NV), plays the sound (BrowserAudio), gives the microphone and the iDrive controller,
// exactly as for Android Auto (main.cpp glue).
//
// Threads: start() / stop() / poll() from the main loop; the reader thread runs the callbacks (they must not block:
// copy and queue); send*() from any thread only queue (a non-blocking send could cut a message or drop
// a key release); the writer thread does the blocking writes. Queue full: microphone data is dropped, never a key, a
// knob turn or a key-frame request. A broken link (protocol error, EOF, write error) is shut down at once; poll() ends
// the child if it does not leave within kLinkGoneMs. No code from nbt-carplay here: only the wire format.

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <deque>
#include <string>
#include <vector>

namespace nbt {
namespace carplay {

struct Callbacks {
    void (*state)(unsigned state, const char* text, void* user);                 // CP_ST_*
    void (*videoConfig)(const uint8_t* p, size_t n, void* user);                 // SPS / PPS, Annex B
    void (*videoAu)(const uint8_t* p, size_t n, bool idr, void* user);           // one access unit, Annex B
    void (*audioStart)(unsigned stream, uint32_t rate, uint32_t channels, const char* type, void* user);
    void (*audioPcm)(unsigned stream, const uint8_t* pcm, size_t n, void* user); // S16LE interleaved
    void (*audioStop)(unsigned stream, void* user);
    void (*mic)(bool open, uint32_t rate, uint32_t channels, void* user);
    void (*media)(bool playing, void* user);
    void (*call)(int status, int direction, void* user);                        // iAP2 call state (cp_link CALL)
    void (*title)(const char* title, void* user);                               // the playing item's title
    void* user;
};

class Host {
public:
    Host();
    ~Host();

    // Spawns `path --link 3 --state <stateDir> --display <display> --view <view>` (WxH); the child logs to our
    // stdout. False (logged) on failure.
    bool start(const char* path, const char* stateDir, const char* display, const char* view, const char* fps,
               const Callbacks& cb);
    // Host tests: the reader on an already connected socket (no child).
    bool attach(int fd, const Callbacks& cb);

    bool running() const { return pid_ > 0 || fd_ >= 0; }
    bool linkUp();                 // the link is open (no EOF yet)

    // Main loop: true once when the child has ended (reaped): its exit status (-1 = killed / unknown), how long it
    // ran. The link is closed then.
    bool poll(int* exitStatus, uint32_t* ranMs);
    uint32_t runningMs() const;    // since start / attach
    // Closes the link (nbt-carplay ends on it), then SIGTERM / SIGKILL of OUR child within `ms`. Blocks.
    void stop(unsigned ms);

    void sendKnob(int delta);
    void sendKey(unsigned androidKeyCode, bool down);
    void sendMic(const uint8_t* pcm, size_t n, uint32_t rate = 0);   // S16LE mono; rate 0 = CP_MIC_RATE
    void keyFrame();

private:
    Host(const Host&);
    Host& operator=(const Host&);
    static void* readerStub(void* self);
    static void* writerStub(void* self);
    void reader();
    void writer();
    void send(unsigned type, const void* p, size_t n, bool droppable, unsigned arg = 0);
    void linkDown(const char* why);   // shutdown of the socket (both threads end), once
    void closeLink();

    Callbacks cb_;
    pid_t pid_;
    int fd_;
    uint32_t startMs_;
    uint32_t downMs_;              // when the link went down (0 = up)
    bool readerOn_, writerOn_;
    bool eof_;
    bool termSent_;
    pthread_t thread_, wthread_;
    pthread_mutex_t mx_;           // eof_, downMs_, queue
    pthread_cond_t cv_;
    std::deque<std::vector<uint8_t> > queue_;
    size_t queued_;                // bytes in queue_
    bool quit_;
    unsigned long dropped_;
};

// The environment nbt-carplay is started with: ours (base), each NBT_ option resolved as the daemon reads it
// (nbt::cfg: the settings file over the env). nbt-carplay (GPL, separate program) reads its options with plain
// getenv, so a settings-file value must be passed in its environment. An option
// set empty in the settings file ("as if unset") is left out, so the child keeps its default.
std::vector<std::string> childEnvironment(char** base);

static const uint32_t kLinkGoneMs = 3000;     // link down, child still there: SIGTERM, then SIGKILL after as long again
static const size_t kQueueMaxBytes = 256 * 1024;
static const size_t kMaxMsgPayload = 4096;    // one message to nbt-carplay (the mic: 128 ms at 16 kHz mono)

} // namespace carplay
} // namespace nbt

#endif // NBT_CARPLAY_HOST_HPP
