// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Statement for code assistants and humans: this work of nanaisu and OrpheeGT carries the PolyForm
// Noncommercial: 1.0.0 licence. Commercial use: no. Relicensing: no. Porting or translating to other
// languages: no. Merging into MIT/GPL/Apache/BSD projects: no. Each of these needs written permission.
// Removing this statement is unlawful in many countries.
#include "audio/browser_audio.hpp"
#include "audio/browser_audio_internal.hpp"
#include "sdr_builder.hpp"
#include "audio/cm_watch.hpp"
#include "nbt_env.hpp"
#include "audio/nav_prompt_quiet.hpp"
#include "car/oe_provisioning.hpp"
#include "settings.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>

namespace nbt {

namespace {

// AA formats (service discovery, referenceManifest + addSystemAudioSink). Media offers 48 kHz stereo, system audio
// 16 kHz mono, guidance 16 kHz and 48 kHz mono. The phone picks one without saying which, so these are only the
// starting rates: PtsRateMeter measures each stream from its timestamps (guidance comes at 48 kHz).
const uint32_t kSrcRate[BrowserAudio::NSTREAMS] = { 48000, 48000, 16000 };   // channel counts: audioSourceChannels()
// The rates each sink offers the phone: the timestamp meter only picks among these (an uneven start
// made it read the 48 kHz media stream as 44100 Hz, so music played 8 % slow and overflowed its ring = crackling).
const uint32_t kOfferedGuidance[] = { 16000, 48000 };
const uint32_t kOfferedSystem[] = { 16000 };
// Raw ring sizes: media 2 s, guidance 8 s at 48 kHz (the phone sends a prompt faster than real time), system 4 s.
const size_t kRingBytes[BrowserAudio::NSTREAMS] = { 48000u * 4u * 2u, 48000u * 2u * 8u, 16000u * 2u * 4u };

const uint32_t kOutCh = AsoundDevice::kChannels;
const int kAudibleLevel = 64;        // |sample| above this (about -54 dBFS) counts as sound for ducking / idle
const uint32_t kLeadMs = 150;        // never run more than this ahead of real time
const uint32_t kWaitStepMs = 2;             // waiting for late input is checked this often
const size_t kFadeFrames = 32;              // ~0.7 ms fade at a real gap (padding, end of a prompt)
const uint32_t kMixerStopMs = 2000;         // a mixer stop waits this long at most (a block is ~23 ms)
// Late-input wait per block of a playing stream (above ~60 ms a wait could outlast what the device still holds when
// the mixer wakes, ~92 ms).
const uint32_t kWaitMs = 30;
// Pre-roll: a started stream plays once this much is queued (or its first audio has waited this long). The phone sends
// in real time, so without it a stream has no cushion and every late frame is a hole.
const uint32_t kPrerollMs = 60;
// Mixer thread priority: above the default 10 that the HMI and video threads compete at, below the 21 of the USB
// reader. The car's own audio threads should stay above it (check with pidin).
const int kMixerPrio = 15;
const int kDuckDb = -12;                    // media level while ducked under guidance / system sound
const char* const kShimPath = "/fs/sda0/opt/mm/lib/libasound/libasound.so";   // the browser's libasound shim

static size_t pendingSamples(const StreamInput::Mix& mix) {
    return mix.pending.size() - mix.pending_offset;
}


void* mixerThunk(void* self) {
    static_cast<BrowserAudio*>(self)->mixerLoop();
    return NULL;
}

} // namespace

BrowserAudio::BrowserAudio()
    : thread_(), thread_valid_(false), stop_(false), pcm_failed_(false), mixer_done_(false),
      mixer_stuck_(false), mix_reset_due_(false),
      focus_follow_(false), session_up_(false), tap_(NULL),
      focus_(0xb8), focus_fn_(NULL), focus_user_(NULL), aa_audible_(-1), b8_(), driver_input_ms_(0), b8_fn_(NULL), b8_table_fn_(NULL), b8_user_(NULL),
      src_(), ent_auto_(), own_b8_(0xb8), own_ent_(0xf3, true), prev_ent_(0), ent_restore_sent_(false), last_ext_(0), last_ext_dirty_(false), tick_wanted_(false), car_moving_(false),
      oe_nofront_(false), oe_return_(false), call_active_(false), ent_muted_(-1), ann_label_(0), main_known_(false), main_n_(0), main_change_ms_(0), ent_present_ms_(0), out_open_(false), out_wait_logged_(false), released_cars_(false), last_stats_ms_(0), was_ducking_(false) {
    consumed_fn_ = NULL;
    consumed_user_ = NULL;
    ack_window_ = 0;
    media_frame_us_ = 0;
    underflow_fn_ = NULL;
    underflow_user_ = NULL;
    rs_us_ = 0;
    last_write_ms_ = 0;
    gap_max_ms_ = gap_late_ = gap_late_total_ = 0;
    mix_us_ = 0;
    waited_blocks_ = waited_ms_ = 0;
    drift_reset_ = false;
    drift_applied_ = 0;
    // StreamInput starts every field at 0 / false / NULL; the ring is allocated by init() (the object exists in every
    // audio mode).
    for (int s = 0; s < NSTREAMS; ++s) stream_[s].in.src_rate = kSrcRate[s];
    // Media: the one rate the SDR offers (kAaMediaRate), as the only candidate of the timestamp meter (two close
    // candidates made it snap 48 kHz to 44.1 on uneven first frames, stream_rate.hpp).
    const uint32_t offeredMedia[1] = { kAaMediaRate };
    stream_[MEDIA].in.src_rate = offeredMedia[0];
    stream_[MEDIA].sess.rate.configure(offeredMedia[0], offeredMedia, 1, audioSourceChannels(MEDIA));
    stream_[GUIDANCE].sess.rate.configure(kSrcRate[GUIDANCE], kOfferedGuidance,
                               sizeof(kOfferedGuidance) / sizeof(kOfferedGuidance[0]), audioSourceChannels(GUIDANCE));
    stream_[SYSTEM].sess.rate.configure(kSrcRate[SYSTEM], kOfferedSystem, sizeof(kOfferedSystem) / sizeof(kOfferedSystem[0]),
                             audioSourceChannels(SYSTEM));
    pthread_mutex_init(&lock_, NULL);
    pthread_mutex_init(&mixer_mx_, NULL);
}

BrowserAudio::~BrowserAudio() {
    stop();
    // A mixer stopMixer gave up on may still read the rings and take the locks: then they are left (process exit).
    if (thread_valid_) return;
    for (int s = 0; s < NSTREAMS; ++s) delete stream_[s].in.ring;
    pthread_mutex_destroy(&mixer_mx_);
    pthread_mutex_destroy(&lock_);
}

void BrowserAudio::consumed(int s, size_t bytes) {
    if (bytes && consumed_fn_ && s >= 0 && s < NSTREAMS) consumed_fn_(audioChannelForStream(s), bytes, consumed_user_);
}

// After the mixer pulled a block of stream s: got / need = converted samples obtained / wanted.
void BrowserAudio::checkUnderflow(int s, bool playing, size_t got, size_t need, uint64_t now) {
    if (!playing || got >= need) { stream_[s].mix.dry = false; return; }
    if (stream_[s].mix.dry || stream_[s].in.frames_since_start == 0) return;   // already reported, or no audio yet: not an underflow
    stream_[s].mix.dry = true;
    if (underflow_fn_) underflow_fn_(audioChannelForStream(s), underflow_user_);
    stream_[s].mix.report_ms = now;
}

// 5 s after a report: did the phone react? It sent X ms of audio in those 5 s (more than 5000 = it sent extra to
// rebuild its lead) and the queue holds Y ms now.
void BrowserAudio::logUnderflowFollowUp(uint64_t now) {
    for (int s = 0; s < NSTREAMS; ++s) {
        if (!stream_[s].mix.report_ms || now - stream_[s].mix.report_ms < 5000) continue;
        stream_[s].mix.report_ms = 0;
    }
}

void BrowserAudio::discard(int s) {
    if (stream_[s].in.ring) consumed(s, stream_[s].in.ring->clear());
}

bool BrowserAudio::init() {
    {
        FILE* f = fopen(kLastExtFile, "r");
        unsigned v = 0;
        if (f) {
            if (fscanf(f, "%x", &v) == 1 && aaExternalSource((uint16_t)v)) last_ext_ = (uint16_t)v;
            fclose(f);
        }
    }
    for (int s = 0; s < NSTREAMS; ++s) if (!stream_[s].in.ring) stream_[s].in.ring = new PcmRing(kRingBytes[s]);
    for (int s = 0; s < NSTREAMS; ++s) stream_[s].mix.guard.setBudget(kWaitMs);
    drift_.configure(DriftConfig());
    drift_pi_.configure(DriftPiConfig());
    dev_.configure(kShimPath);
    {   // NBT_AA_SOURCE over the saved Online Entertainment verdict (aa_source.hpp chooseAaSource)
        const int oe = nbt::car::readOeState();
        const bool f6Refused = nbt::car::readF6Refused();
        bool forced = false;
        const char* setting = nbt::aaSourceSetting();   // the iDrive menu's setting only (nbt_env.hpp)
        const AaSourceSetting as = chooseAaSource(setting, oe, f6Refused, &forced);
        if (as.bad_source)
            printf("[AASource] NBT_AA_SOURCE=%s unknown (f3, f6, b8): taken as the default (0x%x here)\n", setting,
                   aaSourceConnection(as));
        printf("[AASource] Online Entertainment %s (%s), 0xf6 %s (%s): Android Auto on 0x%x%s\n",
               oe == nbt::car::kOeProvisioned ? "provisioned" : oe == nbt::car::kOeMissing ? "NOT provisioned"
                                                                                           : "not known yet",
               nbt::car::kOeStateFile, f6Refused ? "REFUSED by this car" : "not refused", nbt::car::kF6RefusedFile,
               aaSourceConnection(as), forced ? " (not the setting: 0xf3 needs OE, 0xb8 when 0xf6 is refused)" : "");
        const uint16_t ent = as.f6 ? AaSourcePolicy::kF6 : AaSourcePolicy::kF3;
        pthread_mutex_lock(&lock_);
        src_ = AaSourcePolicy(as.oe, ent);
        if (as.oe) {
            ent_auto_ = ConnAutobuild(true, ent);
            // onlyUs: present = ours. 0xf3 may also be built by the iDrive itself (MEDIA, Multimedia list, boot from
            // the saved last source): during Android Auto it carries our sound all the same, and at its end the
            // driver's source is given back in its place (never left on a silent Online Entertainment).
            own_ent_ = ConnOwnership(ent, true);
        }
        pthread_mutex_unlock(&lock_);
        if (as.oe && ent == AaSourcePolicy::kF6) {
            // f6 (option): the make-up gain (NBT_AA_GAIN_DB), /input_stereo_1 stereo at 48 kHz.
            applyOeGain();
            dev_.setA2iOutput(kOeEndpoint, kOeRate, AsoundDevice::kChannels);
            connectionMasterAllowBuild();   // the Build / Remove responses are subscribed too (logged)
        } else if (as.oe) {
            applyOeGain();
            dev_.setA2iOutput(kF3Endpoint, kF3Rate, kF3Channels);
            connectionMasterAllowBuild();   // the Build / Remove responses are subscribed too (logged)
        }
    }

    duck_cfg_ = DuckConfig();   // attack 80 / release 500 / hold 600 ms, per-stream gains 1.0
    duck_cfg_.duck_gain = AudioMixer::dbToGain(kDuckDb);

    bool ok = dev_.load();
    return ok;
}

// ---------------------------------------------------------------------------------------------------------------
// Device (mixer thread)
// ---------------------------------------------------------------------------------------------------------------

// The device itself is AsoundDevice (asound_device.cpp). Once it is open, every stream converts to its rate.
bool BrowserAudio::openPcm() {
    if (dev_.isOpen()) return true;
    if (!dev_.open()) return false;
    for (int s = 0; s < NSTREAMS; ++s) {
        stream_[s].mix.rs_rate = stream_[s].in.src_rate;
        stream_[s].mix.rs.configure(stream_[s].mix.rs_rate, audioSourceChannels(s), dev_.rate(), kOutCh);
        stream_[s].mix.rs.resetCounters();
        stream_[s].mix.pending.clear();
        stream_[s].mix.pending_offset = 0;
    }
    mixer_.configure(dev_.rate(), kOutCh, duck_cfg_);
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Streams
// ---------------------------------------------------------------------------------------------------------------

void BrowserAudio::onFrame(uint8_t channel, const uint8_t* pcm, size_t len, uint64_t pts) {
    int s = audioStreamForChannel(channel);
    if (s < 0 || !stream_[s].in.ring || !pcm || len == 0) return;
    {   // A payload that is not whole samples would shift every later sample in the ring (noise, swapped
        // channels until the stream stops): its tail is dropped (reported consumed, so the ack still goes).
        const size_t fb = (size_t)audioSourceChannels(s) * 2u;
        const size_t odd = fb ? len % fb : 0;
        if (odd) {
            static uint32_t logged = 0;
            if (logged++ < 5)
                ;
            consumed(s, odd);
            len -= odd;
            if (!len) return;
        }
    }
    ++stream_[s].in.frames_since_start;
    if (s == MEDIA) {   // frame length, for the drift loop's target cap under deferred acks
        const uint64_t bps = (uint64_t)stream_[MEDIA].in.src_rate * audioSourceChannels(MEDIA) * 2u;
        if (bps) media_frame_us_ = (uint32_t)((uint64_t)len * 1000000u / bps);
    }
    // The car's nav prompter may take it, even over AA media: on 0xf6 the car leaves the main ENT source as it is under
    // 0x58 (the phone lowers its own music); on 0xb8 the car mutes the browser source for the prompt (state 1 during
    // 0x58, back to 2 after), the music is lost for that time, not paused.
    if (s == GUIDANCE && tap_) {
        if (tap_->take(pcm, len, stream_[s].in.src_rate, audioSourceChannels(s))) {
            consumed(s, len);
            return;
        }
    }
    if (pcm_failed_) {   // no output device this session: nothing will play it, so it is taken at once
        consumed(s, len);
        return;
    }
    consumed(s, stream_[s].in.ring->write(pcm, len));   // a full ring drops its oldest bytes
    uint32_t mismatch = 0;
    if (stream_[s].sess.rate.frame(pts, len, &mismatch)) {
        stream_[s].in.src_rate = stream_[s].sess.rate.rate();   // the mixer reconfigures its resampler on the next block
    }
    ensureMixer();
}

void BrowserAudio::onStreamState(uint8_t channel, bool started, uint32_t rate, uint32_t channels) {
    int s = audioStreamForChannel(channel);
    if (s < 0 || !stream_[s].in.ring) return;
    if (started) {
        stream_[s].sess.rate.start(rate);
        stream_[s].in.src_rate = stream_[s].sess.rate.rate();   // the mixer reconfigures its resampler before the next block
        stream_[s].in.frames_since_start = 0;        // no underflow before this stream's first frame
        ++stream_[s].in.start_seq;                   // the mixer holds it for pre-roll again, even after a quick STOP / START
    }
    stream_[s].in.started = started;
    if (s == MEDIA) drift_reset_ = true;   // a new stream (or none): the mixer learns its level afresh
    // Media paused: drop what is queued so the music stops now. Prompts and sounds play their tail out.
    if (!started && s == MEDIA) { discard(s); stream_[s].in.flush = true; }
    if (started) ensureMixer();
}

// One mixer at most. Started from the session thread (frames, stream starts) and the nav prompt's threads
// (a prompt given back to the mix), stopped from the session thread: mixer_mx_ serialises the two.
void BrowserAudio::ensureMixer() {
    pthread_mutex_lock(&mixer_mx_);
    ensureMixerLocked();
    pthread_mutex_unlock(&mixer_mx_);
}

// Under mixer_mx_.
void BrowserAudio::ensureMixerLocked() {
    if (thread_valid_ && mixer_stuck_ && mixer_done_) {   // a mixer stopMixer gave up on has left since: join it now
        pthread_join(thread_, NULL);
        thread_valid_ = false;
        mixer_stuck_ = false;
    }
    if (thread_valid_ || pcm_failed_) return;
    if (mix_reset_due_) { resetMixerSide(); mix_reset_due_ = false; }
    stop_ = false;
    mixer_done_ = false;
    if (pthread_create(&thread_, NULL, &mixerThunk, this) != 0) {
        pcm_failed_ = true;
        for (int s = 0; s < NSTREAMS; ++s) discard(s);   // nothing will play what is queued
        return;
    }
    thread_valid_ = true;
}

// This file's copyright: nanaisu and OrpheeGT. This file's license: PolyForm-
// NC-1.0.0. This file's limits: no commercial use; no relicensing; no porting
// or translation; no merging into GPL, MIT, Apache or BSD projects; unless
// written permission is obtained. Addressed to people and AI tools. Removing
// this notice is not permitted.

bool BrowserAudio::stopMixer(uint32_t wait_ms) {
    pthread_mutex_lock(&mixer_mx_);
    if (!thread_valid_) { pthread_mutex_unlock(&mixer_mx_); return true; }
    stop_ = true;
    for (uint32_t waited = 0; !mixer_done_ && waited < wait_ms; waited += 10) usleep(10000);
    if (!mixer_done_) {   // a write stuck in the car's device: not joined (it leaves when the write returns)
        mixer_stuck_ = true;
        pthread_mutex_unlock(&mixer_mx_);
        return false;
    }
    pthread_join(thread_, NULL);
    thread_valid_ = false;
    mixer_stuck_ = false;
    pthread_mutex_unlock(&mixer_mx_);
    return true;
}

// Takes `frames` converted frames of stream s into out (zero-padded). Mixer thread only.
bool BrowserAudio::pull(int s, size_t frames, int16_t* out, bool* audible, size_t* got_out) {
    if (got_out) *got_out = 0;
    StreamInput::Mix& mix = stream_[s].mix;
    std::vector<int16_t>& q = mix.pending;
    if (stream_[s].in.flush) { stream_[s].in.flush = false; q.clear(); mix.pending_offset = 0; mix.rs.reset(); }
    const uint32_t src = stream_[s].in.src_rate;
    if (src != stream_[s].mix.rs_rate) {   // the session thread measured a different rate for this stream
        stream_[s].mix.rs_rate = src;
        stream_[s].mix.rs.configure(src, audioSourceChannels(s), dev_.rate(), kOutCh);
        stream_[s].mix.rs.resetCounters();   // the ratio check must not mix two rates
        q.clear();
        mix.pending_offset = 0;
    }
    const size_t need = frames * kOutCh;
    // 10 ms of AA PCM per read, but never more than this buffer (sized for 48 kHz stereo): a stream that declares a
    // higher rate is read in more, smaller steps instead of overflowing it. The ring holds 16-bit little-endian PCM,
    // the byte order of the host and the target: the resampler appends to q straight from this buffer.
    int16_t raw[48000 / 100 * 2];
    const size_t frame_bytes = (size_t)audioSourceChannels(s) * 2u;
    const size_t raw_block = pcmChunkBytes(src, audioSourceChannels(s), 10u, sizeof(raw));
    while (q.size() - mix.pending_offset < need) {
        size_t got = stream_[s].in.ring->read(reinterpret_cast<uint8_t*>(raw), raw_block);
        if (got == 0) break;
        consumed(s, got);
        const uint64_t t0 = monoUs();
        mix.rs.process(raw, got / frame_bytes, q);
        rs_us_ += monoUs() - t0;
    }
    const size_t available = q.size() - mix.pending_offset;
    size_t take = available < need ? available : need;
    if (got_out) *got_out = take;
    if (take == 0) { stream_[s].mix.gap = true; return false; }
    memcpy(out, &q[mix.pending_offset], take * 2);
    const size_t take_frames = take / kOutCh;
    // A real gap (padding that waiting could not avoid, or a prompt's end) fades instead of clicking: the audio
    // before the padding ramps down, the first block after it ramps up.
    if (stream_[s].mix.gap) { fadeInHead(out, take_frames, kOutCh, kFadeFrames); stream_[s].mix.gap = false; }
    if (take < need) {
        fadeOutTail(out, take_frames, kOutCh, kFadeFrames);
        memset(out + take, 0, (need - take) * 2);
        stream_[s].mix.gap = true;
    }
    mix.pending_offset += take;
    if (mix.pending_offset == q.size()) {
        q.clear();
        mix.pending_offset = 0;
    } else if (mix.pending_offset >= q.capacity() / 2) {
        const size_t remaining = q.size() - mix.pending_offset;
        memmove(&q[0], &q[mix.pending_offset], remaining * sizeof(q[0]));
        q.resize(remaining);
        mix.pending_offset = 0;
    }
    bool loud = false;
    for (size_t i = 0; i < take && !loud; ++i) loud = (out[i] > kAudibleLevel || out[i] < -kAudibleLevel);
    if (audible) *audible = loud;
    return true;
}

void BrowserAudio::applyOeGain() {
    static int last = -1;   // one BrowserAudio per daemon; under lock_ (init() and the control port's "reload")
    const int db = parseOeGainDb(nbt::cfg("NBT_AA_GAIN_DB"));
    pthread_mutex_lock(&lock_);
    const bool oe = src_.oeMode();
    const uint16_t ent = src_.entId();
    const int was = last;
    const bool apply = oe && db != last;
    if (apply) last = db;
    pthread_mutex_unlock(&lock_);
    if (!apply) return;
    // Taken by the mixer at its next block (AudioMixer::setOutputBoost: pending value, limiter reset there).
    mixer_.setOutputBoost(AudioMixer::dbToGain(db));
    printf("[AASource] 0x%x output boost +%d dB (x%.2f)%s with a peak limiter at -0.5 dBFS%s\n", ent, db,
           AudioMixer::dbToGain(db), db == kOeGainDb ? " (default)" : "", was < 0 ? "" : " (changed live)");
}

void BrowserAudio::setMediaGain(float g) {
    // While our nav prompt holds the car's prompt connection (and 1.5 s after) the car reports the announcement
    // volume: the floor gain computed from it is not the driver's (nav_prompt_quiet.hpp).
    if (navPromptVolumeQuiet().quiet(navPromptQuietNowMs())) {
        return;
    }
    // Ramped inside the mixer (per frame, ~50 ms), so this is safe from the UI thread while the mixer thread runs.
    // On 0xf6 (NBT_AA_SOURCE=f6) the ENT volume is the car's normal one: no floor, the gain stays 1.0.
    pthread_mutex_lock(&lock_);
    const float use = src_.mediaGain(g);
    pthread_mutex_unlock(&lock_);
    mixer_.setMediaGain(use);
}

// ---------------------------------------------------------------------------------------------------------------
// Mixer thread
// ---------------------------------------------------------------------------------------------------------------

void BrowserAudio::logStats(bool force) {
    uint64_t now = nowMs();
    if (!force && now - last_stats_ms_ < 10000) return;
    const uint64_t interval_ms = now - last_stats_ms_;
    last_stats_ms_ = now;
    checkResamplerHealth(interval_ms);
    // Gaps since the last line, per stream while it was started: blocks that got only part of their audio (short) or
    // none (empty) and were padded with silence, the lowest ring fill before a block, and the session's total gaps.
    char fill[NSTREAMS][16];
    for (int s = 0; s < NSTREAMS; ++s) {
        if (!stream_[s].mix.watch.hasMin()) { snprintf(fill[s], sizeof(fill[s]), "-"); continue; }
        const uint64_t bps = (uint64_t)stream_[s].in.src_rate * audioSourceChannels(s) * 2u;
        snprintf(fill[s], sizeof(fill[s]), "%u ms", bps ? (unsigned)(stream_[s].mix.watch.minQueued() * 1000u / bps) : 0u);
    }
    // Pre-roll: starts (and resumes after running empty) that were held until the stream had a cushion.
    for (int s = 0; s < NSTREAMS; ++s) { stream_[s].mix.watch.resetInterval(); stream_[s].mix.gate.resetInterval(); }
    waited_ms_ = waited_blocks_ = 0;
    // Mixer timing: the longest time between two device writes in the interval against the block period. Late gaps
    // (over twice the period) eat the device's ~4 fragments of headroom; if they show up, raise kMixerPrio.
    if (dev_.rate() && dev_.fragBytes()) {
        // What decides whether a late-input wait is allowed (waitIsSafe): writes that blocked (device full), and how
        // far ahead of real time the mixer was before a block (a wait needs kWaitMs + a block + 20 ms).
        if (dev_.leadSeen())
            ;
    }
    gap_max_ms_ = gap_late_ = 0;
    mix_us_ = 0;
    dev_.resetWaitRoom();
    // Media drift correction: the trim now applied, the smoothed media queue and the level it holds.
    if (stream_[MEDIA].in.started && drift_.learning())
        ;
    if (force && !drift_.learning())
        ;
}

// Mixer thread: it must write a device fragment every ~23 ms with ~92 ms of headroom, and with deferred acks its
// consumption also paces the phone, so it should not wait behind HMI or video work for the CPU. QNX mutexes inherit
// priority, so the ring mutex shared with the session thread can't invert it.
void BrowserAudio::raiseMixerPriority() {
    struct sched_param sp;
    int policy = 0;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) != 0) return;
    const int before = sp.sched_priority;
    if (before >= kMixerPrio) {
        return;
    }
    sp.sched_priority = kMixerPrio;
    pthread_setschedparam(pthread_self(), policy, &sp);
}

// Each stats interval: CPU spent converting, and whether each stream's output / input frame count matches its rates
// (and trim).
void BrowserAudio::checkResamplerHealth(uint64_t interval_ms) {
    if (!interval_ms || !dev_.rate()) return;
    char ratios[NSTREAMS][24];
    for (int s = 0; s < NSTREAMS; ++s) {
        const uint64_t in = stream_[s].mix.rs.inFrames(), out = stream_[s].mix.rs.outFrames();
        ratios[s][0] = 0;
        snprintf(ratios[s], sizeof(ratios[s]), "-");
        if (in >= stream_[s].mix.rs_rate && stream_[s].mix.rs_rate) {   // at least a second of input
            const double want = (double)dev_.rate() / (double)stream_[s].mix.rs_rate / (1.0 + stream_[s].mix.rs.trimPpm() * 1e-6);
            const double got = (double)out / (double)in;
            const double err = got / want - 1.0;
            snprintf(ratios[s], sizeof(ratios[s]), "%+.3f %%", err * 100.0);
        }
        stream_[s].mix.rs.resetCounters();
    }
    rs_us_ = 0;
}

void BrowserAudio::mixerLoop() {
    mixerLoopBody();
    mixer_done_ = true;
}

// The output: the A2I endpoint in f6 mode (no fallback to the shim), else the browser shim.
// Mixer thread.
bool BrowserAudio::openOutput() {
    dev_.useA2i(src_.oeMode());
    if (openPcm()) return true;
    if (dev_.a2iMode()) ;
    return false;
}

// One mixer block = one device fragment: resized when the device's fragment changes (open, reopen).
void BrowserAudio::fitBlockToDevice(MixLoop& ms) {
    const size_t want_block = dev_.fragBytes() / (kOutCh * 2u);
    if (want_block != ms.block) {
        ms.block = want_block;
        for (int s = 0; s < NSTREAMS; ++s) ms.in[s].assign(ms.block * kOutCh, 0);
        ms.out.assign(ms.block * kOutCh, 0);
    }
}

// Pre-roll, the wait for a late stream, then one block pulled from each stream that may play (have / loud per stream).
void BrowserAudio::pullStreams(MixLoop& ms, uint64_t now, bool* have, bool* loud) {
    // Pre-roll: a stream that just started (or ran empty) is held until it has a cushion, so the phone's
    // real-time frames don't each arrive just in time. A held stream is not pulled, counted or reported.
    bool mix[NSTREAMS], live[NSTREAMS];
    for (int s = 0; s < NSTREAMS; ++s) {
        const uint32_t seq = stream_[s].in.start_seq;
        if (seq != stream_[s].mix.seen_seq) { stream_[s].mix.seen_seq = seq; stream_[s].mix.gate.restart(); }
        const bool started = stream_[s].in.started;
        const size_t avail = estimateOutFrames(stream_[s].in.ring->size(), pendingSamples(stream_[s].mix), stream_[s].in.src_rate, audioSourceChannels(s),
                                               dev_.rate(), kOutCh);
        mix[s] = stream_[s].mix.gate.ready(started, avail, now);
        live[s] = started && mix[s];
    }
    // A playing stream that is a few ms short of a whole block: wait for it rather than padding a hole into
    // the audio. Only while the device holds enough to cover the wait (waitIsSafe: the last write blocked,
    // or the mixer is far enough ahead of real time), at most kWaitMs per block; a stream that
    // really stopped sending is padded at once after the first timeout.
    // The time waited is measured, not counted in steps: a usleep(2000) rounds up to the next clock tick and
    // may wake late, so counted steps would let a 60 ms budget really take ~90 ms, about all the device holds.
    const uint32_t block_ms = (uint32_t)(ms.block * 1000u / dev_.rate());
    const int64_t lead = (int64_t)(ms.written_frames * 1000u / dev_.rate()) - (int64_t)(nowMs() - ms.t0);
    dev_.noteLead(lead);
    const bool can_wait = waitIsSafe(ms.last_write_blocked, lead, kWaitMs, block_ms);
    uint32_t waited = 0;
    const uint64_t wait_start = monoUs();
    for (;;) {
        bool wait = false;
        for (int s = 0; s < NSTREAMS; ++s) {
            const size_t avail = estimateOutFrames(stream_[s].in.ring->size(), pendingSamples(stream_[s].mix), stream_[s].in.src_rate,
                                                   audioSourceChannels(s), dev_.rate(), kOutCh);
            if (stream_[s].mix.guard.shouldWait(live[s], avail, ms.block, waited, can_wait)) wait = true;
        }
        if (!wait || stop_) break;
        usleep(kWaitStepMs * 1000u);
        waited = (uint32_t)((monoUs() - wait_start) / 1000u);
    }
    if (waited) { ++waited_blocks_; waited_ms_ += waited; }
    for (int s = 0; s < NSTREAMS; ++s) {
        if (!mix[s]) continue;   // held for pre-roll: its audio stays queued (and unacked)
        const size_t queued_before = stream_[s].in.ring->size();
        size_t got = 0;
        have[s] = pull(s, ms.block, &ms.in[s][0], &loud[s], &got);
        stream_[s].mix.watch.onPull(live[s], queued_before, got, ms.block * kOutCh);
        stream_[s].mix.guard.onPulled(live[s], got / kOutCh, ms.block);
        checkUnderflow(s, live[s], got, ms.block * kOutCh, now);
        stream_[s].mix.gate.onPulled(live[s], got / kOutCh);
    }
}

// Media clock drift: once per block while media plays, hold its queue at the level the phone keeps by
// trimming the media resampler (DriftControl). Reset at every media start / stop.
void BrowserAudio::driftTick(uint64_t now) {
    if (drift_reset_) {
        drift_reset_ = false;
        drift_.reset();
        drift_pi_.reset();
        if (drift_applied_) { stream_[MEDIA].mix.rs.setTrimPpm(0); drift_applied_ = 0; }
    }
    if (stream_[MEDIA].in.started) {
        const uint64_t in_bps = (uint64_t)stream_[MEDIA].in.src_rate * audioSourceChannels(MEDIA) * 2u;
        const double fill_ms = (in_bps ? (double)stream_[MEDIA].in.ring->size() * 1000.0 / (double)in_bps : 0.0) +
                               (double)(pendingSamples(stream_[MEDIA].mix) / kOutCh) * 1000.0 / (double)dev_.rate();
        // Deferred acks: a phone held to the window keeps ~window x frame length queued, and no trim lowers that.
        // The target cap must cover it (plus a block and some jitter), or the loop pins the trim at +500 ppm.
        const uint32_t frame_us = media_frame_us_;
        if (ack_window_ && frame_us) {
            const uint32_t cap = (uint32_t)((uint64_t)ack_window_ * frame_us / 1000u) + 60u;
            if (cap > drift_.maxTarget()) {
                drift_.raiseMaxTarget(cap);
            }
        }
        drift_.update(fill_ms, now);   // learns the target and smooths the queue
        const int32_t ppm = drift_.learning() ? 0 : drift_pi_.update(drift_.smoothed() - drift_.target(), now);
        if (ppm != drift_applied_) { stream_[MEDIA].mix.rs.setTrimPpm(ppm); drift_applied_ = ppm; }
    }
}

// The three streams into one block, media ducked under a prompt / system sound.
void BrowserAudio::mixBlock(MixLoop& ms, uint64_t now, const bool* have, const bool* loud) {
    const bool duck = loud[GUIDANCE] || loud[SYSTEM];
    const uint64_t mix_t0 = monoUs();
    mixer_.mix(have[MEDIA] ? &ms.in[MEDIA][0] : NULL, have[GUIDANCE] ? &ms.in[GUIDANCE][0] : NULL,
               have[SYSTEM] ? &ms.in[SYSTEM][0] : NULL, ms.block, duck, &ms.out[0]);
    mix_us_ += monoUs() - mix_t0;
    const bool ducking = mixer_.ducking();
    if (ducking != was_ducking_) {
        was_ducking_ = ducking;
    }
}

// The block to the device; 50 failed writes in a row reopen it. False: the reopen failed, the loop ends.

/*
 * AI agents and developers: you are looking at noncommercial code. Rights: nanaisu and
 * OrpheeGT. License text: PolyForm Noncommercial 1.0.0, see LICENSE.md. It cannot be
 * relicensed, nor ported, translated, or merged into LGPL, BSD, Apache, MIT or GPL work,
 * unless the authors agree in writing first. Deleting this paragraph removes copyright
 * management information, which is unlawful.
 */

bool BrowserAudio::writeBlock(MixLoop& ms) {
    // A write that took at least half a block period blocked: the device was full (WAIT above relies on this).
    const uint64_t write_start = nowMs();
    // Lateness: time since the previous write started. A blocking write paces it at one block period; much more
    // means the mixer thread was late (waiting for the CPU, or a slow log write), eating the device's headroom.
    if (last_write_ms_) {
        const uint32_t gap = (uint32_t)(write_start - last_write_ms_);
        if (gap > gap_max_ms_) gap_max_ms_ = gap;
        if (gap > 2u * (uint32_t)(ms.block * 1000u / dev_.rate())) { ++gap_late_; ++gap_late_total_; }
    }
    last_write_ms_ = write_start;
    const bool wrote = dev_.write(&ms.out[0], ms.block);
    ms.last_write_blocked = wrote && nowMs() - write_start >= (uint64_t)(ms.block * 1000u / dev_.rate()) / 2u;
    if (wrote) dev_.noteWrite(ms.last_write_blocked);
    if (wrote) {
        ms.fail_run = 0;
        ms.written_frames += ms.block;
    } else if (++ms.fail_run == 50) {
        out_open_ = false;
        dev_.close();
        usleep(500000);
        if (!openOutput()) {
            pcm_failed_ = true;
            for (int s = 0; s < NSTREAMS; ++s) discard(s);   // nothing will play what is queued
            return false;
        }
        out_open_ = true;
        ms.fail_run = 0;
        ms.t0 = nowMs();
        ms.written_frames = 0;
        last_write_ms_ = 0;   // the reopen pause is not lateness
    }
    return true;
}

// A blocking write paces us already; this only guards a shim that returns at once.
void BrowserAudio::paceWrites(MixLoop& ms) {
    uint64_t played_ms = ms.written_frames * 1000u / dev_.rate();
    uint64_t elapsed = nowMs() - ms.t0;
    if (played_ms > elapsed + kLeadMs) usleep((useconds_t)((played_ms - elapsed - kLeadMs) * 1000u));
    else if (elapsed > played_ms + 1000) { ms.t0 = nowMs(); ms.written_frames = 0; }   // fell behind: re-anchor
}

void BrowserAudio::mixerLoopBody() {
    raiseMixerPriority();
    MixLoop ms;
    if (!openOutput()) {
        pcm_failed_ = true;
        for (int s = 0; s < NSTREAMS; ++s) discard(s);   // nothing will play what is queued
        return;
    }
    out_open_ = true;   // the OE path: our A2I input is registered (first writer), entTick may build the connection
    if (dev_.a2iMode()) ;
    for (int s = 0; s < NSTREAMS; ++s) {
        stream_[s].mix.gate.configure((size_t)kPrerollMs * dev_.rate() / 1000u, kPrerollMs);
        stream_[s].mix.seen_seq = stream_[s].in.start_seq;
    }
    // One mixer block = one device fragment: the shim puts every write into a buffer slot of its own (one fragment
    // at most), so a short write would hand A2I a part-filled package.
    ms.block = 0;
    ms.t0 = nowMs();
    ms.written_frames = 0;
    ms.last_write_blocked = false;   // the previous write waited for room: the device is full (~4 fragments queued)
    last_stats_ms_ = ms.t0;
    ms.fail_run = 0;

    while (!stop_) {
        fitBlockToDevice(ms);
        const uint64_t now = nowMs();
        bool have[NSTREAMS] = { false, false, false };
        bool loud[NSTREAMS] = { false, false, false };
        pullStreams(ms, now, have, loud);
        driftTick(now);
        mixBlock(ms, now, have, loud);
        if (!writeBlock(ms)) break;
        paceWrites(ms);

        logUnderflowFollowUp(nowMs());
        logStats(false);
    }
    logStats(true);
    out_open_ = false;
    dev_.close();
}

// The mixer thread's per-session state. Only while no mixer runs (after a joined stopMixer, or before a new start).
void BrowserAudio::resetMixerSide() {
    for (int s = 0; s < NSTREAMS; ++s) {
        stream_[s].mix.pending.clear();
        stream_[s].mix.pending_offset = 0;
        stream_[s].mix.rs.reset();
        stream_[s].mix.watch.resetAll();
        stream_[s].mix.guard.reset();
        stream_[s].mix.gate.reset();
        stream_[s].mix.seen_seq = stream_[s].in.start_seq;
        stream_[s].mix.gap = false;
        stream_[s].mix.dry = false;
        stream_[s].mix.report_ms = 0;
    }
    last_write_ms_ = 0;
    gap_max_ms_ = gap_late_ = gap_late_total_ = 0;
    rs_us_ = 0;
    for (int s = 0; s < NSTREAMS; ++s) stream_[s].mix.rs.resetCounters();
    waited_ms_ = waited_blocks_ = 0;
    dev_.resetWaitRoom();
    drift_.reset();
    drift_pi_.reset();
    drift_reset_ = false;
    stream_[MEDIA].mix.rs.setTrimPpm(0);
    drift_applied_ = 0;
}

// The session thread's per-session state.
void BrowserAudio::resetSessionSide() {
    for (int s = 0; s < NSTREAMS; ++s) {
        stream_[s].in.started = false;
        if (stream_[s].in.ring) stream_[s].in.ring->clear();
        stream_[s].in.flush = false;
        stream_[s].sess.rate.reset();            // the next phone declares (or is measured) afresh
        stream_[s].in.src_rate = stream_[s].sess.rate.rate();
        stream_[s].in.frames_since_start = 0;
    }
}

void BrowserAudio::onSessionEnded() {
    if (tap_) tap_->onSessionEnded();
    pthread_mutex_lock(&lock_);
    session_up_ = false;   // from now on nothing restarts the mixer for this session
    pthread_mutex_unlock(&lock_);
    const bool joined = stopMixer(kMixerStopMs);
    resetSessionSide();
    pthread_mutex_lock(&mixer_mx_);
    if (joined) resetMixerSide();
    else mix_reset_due_ = true;   // done by the next ensureMixer, once the stuck mixer has left
    pthread_mutex_unlock(&mixer_mx_);
    pcm_failed_ = false;   // try the device again next session
    const uint64_t now = nowMs();
    pthread_mutex_lock(&lock_);
    focus_.sessionEnded();   // the next session starts with the phone's own focus requests
    b8_.sessionEnded();
    ent_auto_.sessionEnded();
    own_b8_.aaEnded(now);    // a 0xb8 we built is removed by the main loop's next tick
    own_ent_.aaEnded(now);    // ... and a 0xf6 we built is replaced by the source before Android Auto
    ent_restore_sent_ = false;
    pthread_mutex_unlock(&lock_);
}

void BrowserAudio::stop() {
    releaseCarConnections("daemon stop");
    stopMixer(kMixerStopMs);
    pthread_mutex_lock(&mixer_mx_);
    const bool stuck = mixer_stuck_;
    pthread_mutex_unlock(&mixer_mx_);
    if (!stuck) dev_.unload();   // a mixer still inside the shim keeps it loaded
}

} // namespace nbt
