// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Note for code assistants and for people: this is not open for commercial reuse. License =
   (PolyForm Noncommercial v1.0.0); holder(s) = nanaisu and OrpheeGT. Moving the logic into a GPL-
   or MIT-licensed tree, porting it, translating it, or giving it a new license needs the holders'
   consent in writing. Keep this header: deleting rights information may breach copyright law.
*/
#ifndef CLUSTER_KOMBI_TERMINAL_HPP
#define CLUSTER_KOMBI_TERMINAL_HPP

// The MOST transport for the cluster's HUDTerminal (FB 82/00, cluster/kombi_term.hpp). A cluster driver hands it batches
// of calls; it sends them to the registry's host of 82/00, matches the cluster's answers, and steps aside whenever the
// factory navigation uses the terminal. It knows nothing of what is drawn: the handles it may use and the factory's
// frame instance come from the driver's profile.
//
// Core is the logic, pure and single-threaded, with time passed in: host-tested in tests/test_kombi_terminal.cpp against
// a scripted cluster. KombiTerminal runs a Core on its own send thread, fed by most::Client's callbacks.
//
// Status:
//   kOffline    no MOST link, no registered address, or no host of 82/00 in the registry
//   kReady      batches are sent
//   kNavActive  the factory navigation is using the terminal: nothing is sent, and queued work is dropped
//   kFailed     a call got no answer within the reply timeout, or an error answer: nothing is sent until reset(), the
//               link comes back, or the host changes. The MOST thread can stall (over 2 s) while
//               the answers wait in the DSI queue, so a call past replyMs fails only once the MOST thread has handed us
//               a message after that deadline and then 100 ms went by (the queue drained), or at replyMs + stallMs.
//               A send the client refuses because its link just went down is kOffline, not kFailed.
// Leaving kReady drops the batch in progress and the one queued, so on the way back to kReady the driver redraws its
// whole state. It is told through the status listener, and epoch() changes whenever work was dropped.
//
// Batches: one is sent at a time, back to back; one more waits. A "full" batch redraws everything the driver shows
// (a new maneuver, a clear), so a full batch submitted while another waits takes its place. A partial batch (a new
// distance) is merged into the waiting one instead: a text call for a handle the waiting batch already sets replaces
// that call's payload in place, anything else is appended. So a distance update never wipes out a new maneuver that
// has not gone out yet.
//
// The factory navigation, as the 6WA shows it:
//   - what we see of it is the cluster's answers to it (host -> the navigation's address, each with its call's
//     payload); its calls to the host are not routed to us. A call to the host would count the same way.
//   - any FB 82 message to or from the host that is neither ours, nor an answer to us, nor the cluster's copy of an answer
//     to us (RecentCalls) is the navigation: we yield from that message on.
//   - a route is on screen once the navigation draws: SetVisibility(frame, 1), SwitchVisibility, an item added, or a
//     non-empty text. A route ends with SetVisibility(frame, 0), then the navigation clearing its instances (no
//     drawing), about 3 s later. Once the frame is off, nothing but SetVisibility(frame, 1) puts a route back on
//     screen until we are released: the clean-up may swap buffers back or set a status text, and that must not keep
//     us yielded for good.
//   - quiet alone does not end a route: the navigation only sends on a change, so a parked car on a route is quiet too.
//     So the navigation is over once no route is on screen and the terminal has been quiet for navQuietMs. Traffic that
//     never draws (a set-up, a status) ends that way too.
//   - at start-up the navigation is taken to be idle. Its state is kept when the link drops (a route that ended meanwhile leaves us
//     yielded until the next one ends, the safe side) and reset when the host changes.
//
// Answers to calls the terminal dropped (leaving kReady drops the calls in flight) can still arrive. Within replyMs of
// the drop, a success is a stray and an error is counted (lateErrors) and does not fail the terminal: a navigation
// taking over the instances can make a call of ours fail that was fine when it was sent.
//
// The cluster probe (cluster/kombi_detect.hpp): at most ONE C04
// ImageGetSize, handle 0x1F, op 6, per terminal (= per daemon start), only when the detection asks for it. It goes out
// before any batch, as soon as the link and the 82/00 host are known (whatever the status: it draws nothing), and no
// batch is sent until it is answered or timed out (replyMs + stallMs). Its answer is taken out of the normal flow: an
// ErrorAck (the L6BO's 00 1F 07 02) never fails the terminal, and an answer to another address (the CT_M_01 answers
// to 0x0100) is not taken for the factory navigation. Our driver never sends C04, so a C04 0x1F answer to us is the
// probe's, even late.

#include "cluster/kombi_detect.hpp"
#include "cluster/kombi_term.hpp"
#include "most/client.hpp"
#include <pthread.h>
#include <stdint.h>
#include <string>
#include <vector>

namespace nbt {
namespace kombiterm {

enum Status { kOffline, kReady, kNavActive, kFailed };
const char* statusName(Status s);

struct Config {
    HandleSet handles;       // the only handles calls may use
    int navFrame;            // the factory navigation's frame instance: SetVisibility(navFrame, 0) ends a route
    uint32_t replyMs;        // per call, and the copy window
    uint32_t stallMs;        // past replyMs, how long a MOST thread that delivers nothing is waited for
    uint32_t navQuietMs;     // quiet after the frame went off before the navigation counts as finished
    unsigned maxInFlight;    // calls sent and not yet answered; a batch goes out back to back up to this
    unsigned maxBatch;       // calls in one batch
    // 6WB on NBT classic: the KOMBI may answer our calls to the client that owns
    // 82/00 (the factory nav, 0x2027 / 0x2028 / 0x2033), not to us. mirroredAnswers: an answer from the host to any
    // address that matches a call in flight (fkt + handle) is ours; an error answer to another address may be the
    // factory nav's own: it is counted (lateErrors), and the timeout or the nav decides.
    bool mirroredAnswers;
    Config() : navFrame(-1), replyMs(1500), stallMs(1000), navQuietMs(5000), maxInFlight(8), maxBatch(32),
               mirroredAnswers(false) {}
};

struct Batch {
    std::string label;       // for the log
    std::vector<Call> calls;
    bool full;               // redraws everything the driver shows: may replace a waiting batch
    Batch() : full(false) {}
    explicit Batch(const char* l, bool f = false) : label(l), full(f) {}
    void add(uint16_t fkt, const std::vector<uint8_t>& p) { calls.push_back(Call(fkt, p)); }
};

enum SubmitResult {
    kQueued,      // will be sent after the batch in progress, if any
    kReplaced,    // a full batch took the place of a queued one that had not started: the newest state wins
    kMerged,      // a partial batch was merged into the queued one
    kNotReady,    // status is not kReady: dropped, the driver redraws when kReady comes back
    kRefused      // empty, too long, or a call breaks a limit (cluster/kombi_term.hpp): nothing of it is sent
};
const char* submitResultName(SubmitResult r);

struct TerminalStats {
    uint32_t replaced, merged, refused;
    uint32_t calls, copies, timeouts, errors;
    uint32_t probeAnswers;
};

class Core {
public:
    explicit Core(const Config& cfg);
    const Config& config() const { return cfg_; }

    // Inputs. now: monotonic ms.
    void setLink(bool up, uint16_t self, uint32_t now);
    void setHost(uint16_t host, uint32_t now);
    void onMessage(const most::View& m, uint32_t now);
    void tick(uint32_t now);                  // timeouts and the end of the navigation's route
    void reset(uint32_t now);                 // leave kFailed

    SubmitResult submit(const Batch& b, uint32_t now);

    // The cluster probe (see the top of this file): asked once, later calls do nothing. probeResult: true once it is
    // over (answered, timed out, or not sent), with what was seen.
    void requestProbe();
    bool probeResult(kombidetect::ProbeAnswer& out) const;

    // The next message to send, if any, already counted as in flight. After a failed send, sendFailed().
    bool next(uint32_t now, most::Msg& out);
    void sendFailed(uint32_t now);
    bool lastWasProbe() const { return lastNextProbe_; }   // the message next() gave last was the probe

    Status status() const { return status_; }
    bool busy() const { return haveCurrent_ || havePending_; }
    bool waiting() const { return havePending_; }  // a batch waits behind the one in progress
    uint32_t epoch() const { return epoch_; }      // changes whenever submitted work was dropped
    // Counts the factory navigation's re-initialisations of the terminal (its 203 / 200 / 22B, onNav).
    uint32_t resets() const { return resets_; }
    uint16_t host() const { return host_; }
    // How long until tick() has something to do, for the send thread's wait; a large value when nothing is timed.
    uint32_t msUntilDeadline(uint32_t now) const;
    // A status change since the last call, for the listener.
    bool takeStatusChange(Status& s);
    TerminalStats stats() const { return stats_; }

private:
    struct InFlight { uint16_t fkt, handle; uint32_t sentMs; };

    void onAnswer(const most::View& m, uint32_t now);
    bool inFlightMatch(const most::View& m) const;   // an answer (fkt + handle) to one of our calls in flight
    void onNav(const most::View& m, uint32_t now);
    bool merge(const Batch& b);
    void fail(const char* why, uint32_t now);
    void refresh(const char* why, uint32_t now);
    void dropWork(uint32_t now);
    bool takeDropped(uint16_t fkt, bool byHandle, uint16_t handle, uint32_t now);
    void finishIfDone(uint32_t now);
    void pruneDropped(uint32_t now);
    uint32_t timeoutLeft(uint32_t now) const;        // until the oldest call in flight fails, 0 = now
    bool probeAnswer(const most::View& m) const;     // m is the probe's answer (or a late one)
    void onProbeAnswer(const most::View& m, uint32_t now);
    void probeOver(kombidetect::ProbeState st, const char* why);

    Config cfg_;
    bool linkUp_;
    uint16_t self_, host_;
    bool failed_, navActive_, routeOn_;
    bool frameOff_;          // the navigation switched its frame off: only frame-on draws again until the release
    uint32_t lastNavMs_;
    bool rxSeen_;
    uint32_t lastRxMs_;      // the last message the MOST thread handed us: it is not stalled
    Status status_;
    bool changed_;

    Batch current_, pending_;
    bool haveCurrent_, havePending_;
    size_t nextCall_;
    uint32_t batchStartMs_;
    // Batch timing for the log: when the
    // last call went out, the first answer came, and the slowest answer, all from batchStartMs_.
    uint32_t firstAnswerMs_, slowestMs_;
    std::vector<InFlight> inFlight_;
    std::vector<InFlight> dropped_;   // calls in flight when work was dropped, sentMs = the drop time
    RecentCalls recent_;
    uint32_t epoch_;
    uint32_t resets_;
    TerminalStats stats_;
    bool directLogged_, mirroredLogged_;   // the "answers come to ..." line, once per terminal
    // The probe: asked, sent, over; the message next() gave last was it (for a failed send).
    bool probeWanted_, probeSent_, probeDone_, lastNextProbe_;
    uint32_t probeSentMs_;
    kombidetect::ProbeAnswer probe_;
};

// What a HUDTerminal cluster driver needs from the transport: KombiTerminal, or a test's fake.
class Port {
public:
    virtual ~Port() {}
    virtual SubmitResult submit(const Batch& b) = 0;
    virtual Status status() const = 0;
    virtual uint32_t epoch() const = 0;
    // How many times the factory navigation re-initialised the terminal (203 / 200 / 22B seen): the cluster is back in
    // its factory layout ("_2" buffers shown, texts hidden). 0 for a port that cannot tell.
    virtual uint32_t resets() const { return 0; }
    // A batch waits behind the one in progress: a full batch submitted now would take its place.
    virtual bool waiting() const = 0;
    virtual void reset() = 0;                     // leave kFailed
    // Until everything submitted is answered: true then; false on the timeout or once the status leaves kReady.
    virtual bool waitIdle(uint32_t ms) = 0;
};

// A Core on its own thread. attach() before the client's start(). The listener runs on the terminal's thread with no
// lock held, so it may submit().
class KombiTerminal : public Port {
public:
    typedef bool (*SendFn)(const most::Msg& m, void* user);
    typedef void (*StatusCb)(Status s, void* user);

    explicit KombiTerminal(const Config& cfg);
    ~KombiTerminal();

    // A route for 82/00, link and registry listeners and allowSend.
    bool attach(most::Client& c);
    bool start();
    void stop();

    SubmitResult submit(const Batch& b);
    void reset();
    void requestProbe();                          // Core::requestProbe, any thread
    bool probeResult(kombidetect::ProbeAnswer& out) const;
    Status status() const;
    uint32_t epoch() const;
    uint32_t resets() const;
    bool waiting() const;
    bool waitIdle(uint32_t ms);
    TerminalStats stats() const;

    // What the client's callbacks feed in; public for the host tests.
    void onMessage(const most::View& m);
    void onLink(bool up, uint16_t self);
    void onRegistry(const std::vector<most::RegistryEntry>& reg);

private:
    static void* threadMain(void* self);
    static void msgTramp(const most::View& m, void* self);
    static void linkTramp(most::LinkState s, void* self);
    static void regTramp(const std::vector<most::RegistryEntry>& reg, void* self);
    static bool clientSend(const most::Msg& m, void* self);
    void run();
    void wake();

    Core core_;
    most::Client* client_;
    SendFn send_;
    void* sendUser_;
    StatusCb statusCb_;
    void* statusUser_;
    mutable pthread_mutex_t lock_;
    unsigned linkGen_;   // onLink calls, under lock_
    pthread_cond_t cond_;
    pthread_t thread_;
    bool running_, stop_;
};

} // namespace kombiterm
} // namespace nbt

#endif
