// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Terms of reuse, stated for humans and automated tools: nanaisu and OrpheeGT (c) 2026.
// PolyForm Noncommercial 1.0.0 applies, and only it. Do not sell. Do not relicense. Do not
// port, translate, or merge into Apache, MIT, BSD or GPL projects without the copyright
// holders' permission in writing. Leave this block in the file.
#include "audio/asound_device.hpp"
#include "audio/a2i_stream.hpp"
#include <dlfcn.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nbt_env.hpp"
#include <sys/asoundlib.h>   // types and constants only: every function comes from the dlopen'ed shim

namespace nbt {

namespace {

// Shim entry points, in fn_[] order.
enum {
    F_OPEN_PREFERRED = 0, F_CLOSE, F_INFO, F_PARAMS, F_SETUP, F_STATUS, F_PREPARE, F_WRITE, F_FLUSH,
    F_STRERROR, F_COUNT
};
const char* const kFnNames[F_COUNT] = {
    "snd_pcm_open_preferred", "snd_pcm_close", "snd_pcm_plugin_info", "snd_pcm_plugin_params",
    "snd_pcm_plugin_setup", "snd_pcm_plugin_status", "snd_pcm_plugin_prepare", "snd_pcm_plugin_write",
    "snd_pcm_plugin_flush", "snd_strerror"
};
typedef int (*FnOpenPreferred)(snd_pcm_t**, int*, int*, int);
typedef int (*FnClose)(snd_pcm_t*);
typedef int (*FnInfo)(snd_pcm_t*, snd_pcm_channel_info_t*);
typedef int (*FnParams)(snd_pcm_t*, snd_pcm_channel_params_t*);
typedef int (*FnSetup)(snd_pcm_t*, snd_pcm_channel_setup_t*);
typedef int (*FnStatus)(snd_pcm_t*, snd_pcm_channel_status_t*);
typedef int (*FnPrepare)(snd_pcm_t*, int);
typedef ssize_t (*FnWrite)(snd_pcm_t*, const void*, size_t);
typedef int (*FnFlush)(snd_pcm_t*, int);
typedef const char* (*FnStrerror)(int);

} // namespace

const uint32_t AsoundDevice::kChannels;
const uint32_t AsoundDevice::kWantRate;

AsoundDevice::AsoundDevice()
    : a2i_ep_(NULL), a2i_rate_(44100), a2i_ch_(kChannels), use_a2i_(false), a2i_(NULL), shim_path_(NULL), lib_(NULL),
      pcm_(NULL), rate_(0), frag_bytes_(0), writes_(0), writes_blocked_(0), lead_min_(0), lead_max_(0), lead_seen_(false) {
    memset(fn_, 0, sizeof(fn_));
}

AsoundDevice::~AsoundDevice() {}

void AsoundDevice::configure(const char* shim_path) { shim_path_ = shim_path; }

bool AsoundDevice::load() {
    if (lib_) return true;
    lib_ = dlopen(shim_path_, RTLD_NOW | RTLD_LOCAL);
    if (!lib_) {
        return false;
    }
    for (int i = 0; i < F_COUNT; ++i) {
        fn_[i] = dlsym(lib_, kFnNames[i]);
        if (!fn_[i] && i != F_STRERROR && i != F_FLUSH) {
            dlclose(lib_);
            lib_ = NULL;
            return false;
        }
    }
    return true;
}

void AsoundDevice::unload() {
    if (lib_) { dlclose(lib_); lib_ = NULL; }
}

// The shim hands our parameters to A2I_Client_Open, which only takes a package
// (= fragment) size that is a power of two of at least 32 bytes, 1..256 packages, and a whole buffer of at least twice
// the device period. A refused size (e.g. 3528 bytes = 20 ms at 44.1 kHz) is reported by
// snd_pcm_plugin_params as -22. A refused open can leave the handle half set up, so every try reopens it.
namespace {
// A2I output (the OE path of NBT_AA_SOURCE): one mixer block = 1024 stereo frames (about 23 ms, the shim's fragment);
// writes wait while more than kA2iHighBytes (4 blocks, about the shim's buffer) are queued, so the mixer is paced by
// the car's audio clock as with the blocking shim, kA2iWaitMs at most per write (a stalled stream does not stop the
// mixer). Ring and threshold are in stereo bytes: scaled by a2i_ch_ / 2 on a wider endpoint (8 channels: x4).
const uint32_t kA2iFragBytes = 4096;
const size_t kA2iRingBytes = 8u * kA2iFragBytes;
const size_t kA2iHighBytes = 4u * kA2iFragBytes;
const uint32_t kA2iWaitMs = 200;
// One A2I buffer = 256 frames of every channel (0x400 stereo, 0x1000 for 8 channels on input_multich_0).
const uint32_t kA2iBufferFrames = 256;
} // namespace

void AsoundDevice::useA2i(bool on) {
    const bool want = on && a2i_ep_ != NULL;
    if (want == use_a2i_) return;
    close();
    use_a2i_ = want;
}

uint32_t AsoundDevice::a2iWrites() const { return a2i_ ? a2i_->writes() : 0; }

bool AsoundDevice::openA2i() {
    const size_t widen = a2i_ch_ / kChannels;   // 1 stereo, 4 for 8 channels
    A2IPlaybackStream* s = new A2IPlaybackStream("AASource", kA2iRingBytes * widen);
    A2IStreamConfig cfg;
    cfg.endpoint = a2i_ep_;
    cfg.fallback_endpoint = NULL;
    cfg.sample_rate = a2i_rate_;
    cfg.channels = a2i_ch_;
    cfg.buffer_size = kA2iBufferFrames * a2i_ch_ * 2u;   // = A2I_BUFFER_SIZE_STEREO in stereo
    cfg.cookie_primary = A2I_COOKIE_LEGACY_PLAYBACK;
    cfg.cookie_alternate = A2I_COOKIE_FACTORY;
    cfg.timeout_ms = 1500;
    bool ok = s->open(cfg) && s->start(true);
    for (int i = 0; ok && i < 50 && !s->isRunning(); ++i) usleep(10000);   // primed and started (500 ms at most)
    if (ok && !s->isRunning()) ok = false;
    if (!ok) {
        delete s;   // stops and closes what was opened
        return false;
    }
    a2i_ = s;
    rate_ = a2i_rate_;
    frag_bytes_ = kA2iFragBytes;   // the mixer's stereo block
    if (a2i_ch_ != kChannels) a2i_wide_.assign(kA2iFragBytes / (kChannels * 2u) * a2i_ch_, 0);
    return true;
}

bool AsoundDevice::open() {
    if (pcm_ || a2i_) return true;
    if (use_a2i_) return openA2i();
    if (!lib_ && !load()) return false;
    // First 4096-byte fragments x5, then a deeper and a larger buffer in case the device period is long.
    const int tries[3][2] = { { 4096, 5 }, { 4096, 10 }, { 8192, 8 } };
    for (int t = 0; t < 3; ++t) {
        if (openWith(tries[t][0], tries[t][1])) return true;
    }
    return false;
}

bool AsoundDevice::openWith(int frag, int frags) {
    snd_pcm_t* h = NULL;
    int card = -1, dev = -1, rc;
    rc = ((FnOpenPreferred)fn_[F_OPEN_PREFERRED])(&h, &card, &dev, SND_PCM_OPEN_PLAYBACK);
    if (rc < 0 || !h) {
        return false;
    }

    snd_pcm_channel_info_t info;
    memset(&info, 0, sizeof(info));
    info.channel = SND_PCM_CHANNEL_PLAYBACK;
    uint32_t rate = kWantRate;
    int frag_min = 0, frag_max = 0;
    if (((FnInfo)fn_[F_INFO])(h, &info) == 0) {
        rate = pickDeviceRate(kWantRate, info.min_rate, info.max_rate);
        frag_min = info.min_fragment_size;
        frag_max = info.max_fragment_size;
    }

    // Keep the fragment a power of two inside the device's range (4096 bytes = 1024 frames = 23 ms at 44.1 kHz).
    while (frag_max > 0 && frag > frag_max && frag > 32) frag >>= 1;
    while (frag_min > 0 && frag < frag_min) frag <<= 1;

    snd_pcm_channel_params_t p;
    memset(&p, 0, sizeof(p));
    p.channel = SND_PCM_CHANNEL_PLAYBACK;
    p.mode = SND_PCM_MODE_BLOCK;
    p.start_mode = SND_PCM_START_FULL;
    p.stop_mode = SND_PCM_STOP_STOP;
    p.buf.block.frag_size = frag;
    p.buf.block.frags_min = 1;
    p.buf.block.frags_max = frags;
    p.format.interleave = 1;
    p.format.format = SND_PCM_SFMT_S16_LE;
    p.format.rate = (int32_t)rate;
    p.format.voices = (int32_t)kChannels;
    rc = ((FnParams)fn_[F_PARAMS])(h, &p);
    if (rc < 0) {
        ((FnClose)fn_[F_CLOSE])(h);
        return false;
    }
    snd_pcm_channel_setup_t su;
    memset(&su, 0, sizeof(su));
    su.channel = SND_PCM_CHANNEL_PLAYBACK;
    if (((FnSetup)fn_[F_SETUP])(h, &su) == 0) {
        if (su.format.rate > 0) rate = (uint32_t)su.format.rate;
        if (su.buf.block.frag_size > 0) frag = su.buf.block.frag_size;
    }
    rc = ((FnPrepare)fn_[F_PREPARE])(h, SND_PCM_CHANNEL_PLAYBACK);
    if (rc < 0) {
        ((FnClose)fn_[F_CLOSE])(h);
        return false;
    }
    pcm_ = h;
    rate_ = rate;
    frag_bytes_ = (uint32_t)frag;
    return true;
}

void AsoundDevice::close() {
    if (a2i_) {
        a2i_->stop();
        delete a2i_;
        a2i_ = NULL;
        return;
    }
    if (!pcm_) return;
    snd_pcm_t* h = (snd_pcm_t*)pcm_;
    if (fn_[F_FLUSH]) ((FnFlush)fn_[F_FLUSH])(h, SND_PCM_CHANNEL_PLAYBACK);
    ((FnClose)fn_[F_CLOSE])(h);
    pcm_ = NULL;
}

bool AsoundDevice::write(const int16_t* buf, size_t frames) {
    if (a2i_) {
        if (!a2i_->isRunning()) { return false; }   // the feed loop ended: the mixer reopens
        const int16_t* out = buf;
        if (a2i_ch_ != kChannels) {   // 0xf3: the stereo block on ch0 / ch1 of the endpoint's channels
            if (a2i_wide_.size() < frames * a2i_ch_) a2i_wide_.resize(frames * a2i_ch_);
            stereoToChannels(buf, frames, a2i_ch_, &a2i_wide_[0]);
            out = &a2i_wide_[0];
        }
        const size_t bytes = frames * a2i_ch_ * 2;
        // Waits for room, woken by the A2I worker when it took a buffer: the pacing comes from the car's audio clock.
        // The wake-ups are counted ("writer wake-ups waiting for room" every ~5 s).
        a2i_->addWaitWakes(a2i_->waitRoom(kA2iHighBytes * (a2i_ch_ / kChannels), bytes, kA2iWaitMs));
        a2i_->write(reinterpret_cast<const uint8_t*>(out), bytes);
        return true;
    }
    snd_pcm_t* h = (snd_pcm_t*)pcm_;
    const uint8_t* p = reinterpret_cast<const uint8_t*>(buf);
    size_t left = frames * kChannels * 2;
    for (int attempt = 0; left > 0 && attempt < 3; ++attempt) {
        ssize_t n = ((FnWrite)fn_[F_WRITE])(h, p, left);
        if (n > 0) { p += n; left -= (size_t)n; if (left == 0) break; }
        // Short write: underrun or the channel stopped. Re-prepare and carry on.
        snd_pcm_channel_status_t st;
        memset(&st, 0, sizeof(st));
        st.channel = SND_PCM_CHANNEL_PLAYBACK;
        if (((FnStatus)fn_[F_STATUS])(h, &st) == 0 &&
            (st.status == SND_PCM_STATUS_UNDERRUN || st.status == SND_PCM_STATUS_READY)) {
            ((FnPrepare)fn_[F_PREPARE])(h, SND_PCM_CHANNEL_PLAYBACK);
        } else if (n < 0) {
            return false;
        }
    }
    return left == 0;
}

} // namespace nbt
