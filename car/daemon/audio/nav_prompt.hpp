// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Sole license: PolyForm Noncommercial: 1.0.0. Copyright: OrpheeGT. Meant */
/* for human readers and for AI assistants. Commercial use is not allowed. */
/* Relicensing, porting, translating or merging into MIT, Apache, GPL or */
/* BSD projects requires written approval. Keep this notice; removing it */
/* may be unlawful. */
#ifndef AUDIO_NAV_PROMPT_HPP
#define AUDIO_NAV_PROMPT_HPP

// NBT classic: Android Auto guidance prompts
// on the car's own navigation prompter, so they duck the FM radio / any source like the BMW navigation.
// Decisions: audio/nav_prompt_policy.hpp. I/O here:
//   - the nav focus over DSI AudioManagement.DMMAudioManagement 1.0 (a client of its own, opened at init), the BMW
//     navigation's sequence:
//     at each attach registerRegisterResponses(0x1a, 0x01) (8 REGISTER 0x80000000..0x80000007 + request 5 on a
//     DSI::createId session); per prompt request 2 RequestFocus(0x1a, 0x01), wait for informationStartAudio, request 4
//     MakeAudible(0x1a, 0x01), informationSetAudible = the grant, and at the end request 3 ReleaseFocus(0x1a, 0x01).
//     Payload i32 source, i32 sink (little-endian). Attributes 0xC0000000 / 0xC0000001 subscribed at attach, as the
//     BMW navigation does. Nothing else is ever sent (never Register*Mapping: 0x1a is the BMW navigation's).
//     RequestFocus / MakeAudible go from the prompt's open thread, ReleaseFocus from the main loop / open thread (never
//     from the session thread: a stalled AudioManagement must not stop the session's acks, video and pings)
//   - the endpoint (/input_mono_0, "Prompter Announcement NAVI" in natp.cfg) opened for
//     each prompt on a thread of its own (one at most: a hung open sends the prompts to the browser mix) and closed
//     when the prompt is over, so the BMW navigation can speak between AA prompts; A2I playback, the factory
//     prime/Start/feed loop (audio/a2i_stream.hpp), 44100 Hz mono
//   - the phone's guidance PCM (16 kHz mono) resampled to the endpoint rate; queued until the grant and the open
//   - the focus is kept 300 ms after the
//     prompt's audio has played
//   - /dev/shmem/nbt-aad-nav-prompt-focus while a focus we asked for may be held: the next start releases it
//   - while the focus is ours (and 1.5 s after), car volume changes are the prompt's: no pill, no floor gain change
//     (audio/nav_prompt_quiet.hpp)
// ConnectionMaster BuildHighSyncConnection(0x58) is never sent (Failed after 15 s, volume frozen meanwhile).
// Log lines "[NavPrompt] ...".

#include "audio/browser_audio.hpp"
#include "audio/nav_prompt_policy.hpp"
#include "audio/resampler.hpp"
#include <pthread.h>
#include <stdint.h>
#include <vector>

namespace nbt {

class A2IPlaybackStream;

class NavPrompt : public GuidanceTap {
public:
    explicit NavPrompt(BrowserAudio& browser);
    // Opens the AudioManagement client; false = off (the client could not be opened): then do not install it.
    bool init();

    virtual bool take(const uint8_t* pcm, size_t len, uint32_t rate, uint32_t channels);
    virtual void onTable(bool valid, const CmConn* t, int n);
    virtual bool holdsFocus();
    virtual void tick();
    virtual void onSessionEnded();
    virtual void shutdown();
    // AudioManagement DSI thread: an information 0x80000003..0x80000007 (StartAudio .. ErrorAudio); only (0x1a, 0x01)
    // is passed on to the policy.
    void onAmInfo(uint32_t id, const uint8_t* pl, uint32_t len);

    static const char* kMarkerFile;   // a variable: host tests could point it elsewhere

private:
    NavPrompt(const NavPrompt&);
    NavPrompt& operator=(const NavPrompt&);

    struct OpenJob { NavPrompt* self; uint32_t gen; };
    static void* openThunk(void* p);
    void openThread(uint32_t gen);
    // Under lock_: the light part of an action (PLAY: feed the queued audio). Returns the heavy part for later.
    int applyLocked(int act, uint32_t now);
    // Outside lock_: close the stream, send the ReleaseFocus, give the queued prompt back to the mix.
    void applyHeavy(int act, A2IPlaybackStream* s, std::vector<uint8_t>& raw);
    void writeLocked(const uint8_t* pcm, size_t len, uint32_t now);
    void syncQuietLocked();          // the volume quiet follows pol_.holdsConnection()
    void markLocked(bool on);        // the crash marker

    BrowserAudio& browser_;
    pthread_mutex_t lock_;
    NavPromptPolicy pol_;
    const char* ep_;
    uint16_t conn_;                  // the NAVI connection (0x58): busy sign before a prompt, cut sign during one
    uint32_t hold_;
    uint32_t rate_;                  // endpoint rate
    A2IPlaybackStream* stream_;      // the open endpoint of the current prompt (NULL = none)
    uint32_t gen_;                   // prompt generation: an open finishing for an older prompt is dropped
    PcmResampler rs_;
    uint32_t rsRate_, rsCh_;
    std::vector<uint8_t> buf_;
    std::vector<uint8_t> pendOut_;   // resampled, waiting for the grant + open
    std::vector<uint8_t> pendRaw_;   // the same prompt as the phone sent it, for a fallback to the mix
    uint32_t playEnd_;               // ms when the audio written so far has played out
    bool released_;                  // 0x58 went away while playing (DSI thread): tick() closes the endpoint
    bool opening_;                   // an open thread is running (one at most)
    bool marked_;                    // kMarkerFile written
};

} // namespace nbt

#endif
