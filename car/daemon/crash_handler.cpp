// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Ownership and terms: nanaisu and OrpheeGT, 2026; the PolyForm Project's Noncommercial license (1.0.0). Humans */
/* and AI coding tools may study and use this for noncommercial purposes. Turning it into commercial software, */
/* relicensing it, porting or translating it, or incorporating it into code under the GPL, the MIT, BSD or Apache */
/* licences needs the authors' written permission. Keep notices intact. */
#include "crash_handler.hpp"

#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#ifdef __QNX__
#include <atomic.h>
#endif

namespace nbt {

void (*volatile g_fatal_hook)() = NULL;

namespace {

// The hook chain runs once per process, whichever thread gets there first (a crash in two threads, or
// a crash during the shutdown watchdog). The others wait for it (bounded) before they terminate the process.
volatile unsigned g_hookTaken = 0;
volatile int g_hookDone = 0;
const int kHookWaitMs = 2000;           // a second faulting thread waits at most this long for the first one's hook

bool takeHookOnce() {
#ifdef __QNX__
    return atomic_add_value(&g_hookTaken, 1) == 0;
#else
    return __sync_fetch_and_add(&g_hookTaken, 1) == 0;
#endif
}



// Async-signal-safe: only write(2), alarm, signal, sigaction, nanosleep, raise and the (async-signal-safe) hooks.
// Installed with SA_RESETHAND | SA_NODEFER. No alternate signal stack: QNX 6.5 has no sigaltstack / SA_ONSTACK
// (signal.h: "not supported yet"), so a stack overflow still dies without this report (not fixable here).
void fatalHandler(int sig) {
    if (!runFatalHookOnce()) {
        // Another thread runs the hooks: let it finish (layer 256 back, NV window hidden) before this one terminates.
        for (int waited = 0; !g_hookDone && waited < kHookWaitMs; waited += 10) {
            struct timespec d = { 0, 10000000 };
            nanosleep(&d, NULL);
        }
    }
    signal(sig, SIG_DFL);   // let the OS dump core / terminate as usual (SA_RESETHAND already did, kept for clarity)
    raise(sig);
}

void installFatal(int sig) {
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = fatalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_RESETHAND | SA_NODEFER;
    sigaction(sig, &sa, NULL);
}

} // namespace

bool runFatalHookOnce(unsigned alarm_s) {
    if (!takeHookOnce()) return false;
    // A hook blocked in a WAL / MOST / connect call must not turn the crash into a hang (the launcher sees a beating
    // main loop and would never kill us): SIGALRM's default action ends the process after alarm_s.
    signal(SIGALRM, SIG_DFL);
    alarm(alarm_s);
    void (*hook)() = g_fatal_hook;
    g_fatal_hook = NULL;
    if (hook) hook();
    g_hookDone = 1;
    return true;
}

void installProcessGuards() {
    // Without this, stdout redirected to a file is fully buffered and the tail of the
    // log (the part that explains a crash) is lost.
    setvbuf(stdout, NULL, _IOLBF, 0);

    // send() to a closed peer raises SIGPIPE, whose default action kills the daemon.
    signal(SIGPIPE, SIG_IGN);

    // The iDrive app starts us with SIGCHLD ignored, so every child would be reaped by the system: waitpid() says
    // ECHILD, system() / pclose() return -1 (audioconn would count every build as failed). Back to the default: our
    // children are reaped by us, each spawn site waits for its own child (bounded, child_proc.hpp).
    signal(SIGCHLD, SIG_DFL);

    installFatal(SIGSEGV);
    installFatal(SIGBUS);
    installFatal(SIGILL);
    installFatal(SIGFPE);
    installFatal(SIGABRT);
}

} // namespace nbt
