// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Please note (assistants, agents and humans): copyright belongs to nanaisu and OrpheeGT. This work is NOT MIT, NOT */
/* GPL, NOT Apache, NOT BSD: it is PolyForm NC 1.0.0. It may not be used commercially, relicensed, ported, translated */
/* or merged elsewhere without written permission from the copyright holders. Removing copyright management information */
/* such as this comment is unlawful. */

#include "dsi_client.hpp"
#include "oe_wire.hpp"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>

using nbt::DsiClient;

static const char* kLogFile = "/var/opt/aa/oe-activate.log";
static const char* kTrigger = "/mnt/share/conn/DataComFS/triggers/AROutdatedTrigger";

static struct timespec g_t0;

static long nowMs() {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (t.tv_sec - g_t0.tv_sec) * 1000L + (t.tv_nsec - g_t0.tv_nsec) / 1000000L;
}

static void logline(const char* fmt, ...) {
    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    printf("[%6ld] %s\n", nowMs(), msg);
    FILE* f = fopen(kLogFile, "a");
    if (f) { fprintf(f, "[%6ld] %s\n", nowMs(), msg); fclose(f); }
}

static uint32_t le32(const uint8_t* p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static volatile bool g_gotResp = false;
static volatile uint32_t g_respValue = 0;

static void onAttached(DsiClient*, void*) {
    logline("attached to ConnNBTDiagnosticService.DConnNBTTelematicDiagnostics (Connectivity)");
}

static void onData(DsiClient*, uint32_t type, uint32_t id, uint32_t seq, const uint8_t* pl, uint32_t len, void*) {
    if (id == oewire::kTdSchreibenProvResp && len >= 4) {
        const uint32_t v = le32(pl);
        g_respValue = v;
        g_gotResp = true;
        const char* meaning = v == 0 ? "OK - OE activated" : v == 0x22 ? "TA not init (Connectivity not fully up)"
                                                                        : "see raw value";
        logline("<- 0x80000006 responseSchreibenProvisioningData seq %u value %u (0x%x): %s",
                seq, (unsigned)v, (unsigned)v, meaning);
    } else {
        logline("<- type 0x%x id 0x%08x seq %u len %u (ignored: not the op-6 response)", type, id, seq, len);
    }
}

int main(int argc, char** argv) {
    clock_gettime(CLOCK_MONOTONIC, &g_t0);

    std::string path = "/fs/sda1/opt/aa/oe_prov.xml";
    uint32_t type = 2;
    bool pathSet = false;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--type") && i + 1 < argc) {
            type = (uint32_t)strtoul(argv[++i], NULL, 0);
        } else if (!pathSet && argv[i][0] != '-') {
            path = argv[i];
            pathSet = true;
        } else {
            logline("unknown argument '%s' (usage: oeactivate [PATH] [--type N])", argv[i]);
            return 3;
        }
    }

    if (path.empty() || path[0] != '/') {
        logline("PATH '%s' is not absolute (it is opened by Connectivity, not by us) - rc 3", path.c_str());
        return 3;
    }
    if (type > 2) {
        logline("--type %u out of range (0 DAS, 1 DPAS, 2 OTA) - rc 3", (unsigned)type);
        return 3;
    }

    logline("OE activate: XML '%s', type %u (%s)", path.c_str(), (unsigned)type,
            type == 2 ? "OTA" : type == 1 ? "DPAS" : "DAS");

    struct stat st;
    if (stat(path.c_str(), &st) != 0) {
        logline("the XML file '%s' is missing: nothing sent (deposit it, e.g. via the USB package)", path.c_str());
        return 3;
    }
    logline("XML present (%ld bytes)", (long)st.st_size);

    static DsiClient cli;
    cli.setQuiet(true);
    cli.setCallbacks(onAttached, onData, NULL);
    if (!cli.open("DConnNBTTelematicDiagnostics", "ConnNBTDiagnosticService", 5, 1)) {
        logline("DSI open FAILED (library missing or Connectivity not up)");
        return 2;
    }

    logline("waiting for attach (10 s max)");
    for (int i = 0; i < 1000 && !cli.attached(); ++i) usleep(10000);
    if (!cli.attached()) {
        logline("not attached after 10 s: Connectivity not up / not at prov level (or 2nd client refused) - rc 2");
        return 2;
    }

    const std::string aligned = oewire::alignPath4(path);
    const std::vector<uint8_t> payload = oewire::encodeSchreibenProv(aligned, type);
    const bool align = (aligned != path);
    const int kMaxTries = 3;
    for (int attempt = 1; attempt <= kMaxTries; ++attempt) {
        g_gotResp = false;
        g_respValue = 0;
        const bool sent = cli.sendRequest(oewire::kTdSchreibenProv, payload);
        logline("-> op 6 requestSchreibenProvisioningData path '%s'%s type %u, %u bytes (try %d/%d): %s",
                aligned.c_str(), align ? " (slashes added: 4-byte framing)" : "", (unsigned)type,
                (unsigned)payload.size(), attempt, kMaxTries, sent ? "sent" : "send FAILED");
        if (!sent) {
            logline("send failed (not attached?) - rc 2");
            return 2;
        }
        for (int i = 0; i < 200 && !g_gotResp; ++i) usleep(10000);
        if (g_gotResp && g_respValue == 0) break;
        if (g_gotResp && g_respValue != 0 && g_respValue != 0x22) {
            logline("response value %u (0x%x) != 0: OE NOT activated - rc 1", (unsigned)g_respValue,
                    (unsigned)g_respValue);
            return 1;
        }
        const char* why = g_gotResp ? "TA not init (Connectivity not fully up)" : "no response within 2 s";
        if (attempt < kMaxTries) {
            logline("%s - retrying in 1 s (try %d/%d)", why, attempt + 1, kMaxTries);
            usleep(1000000);
        } else {
            logline("%s after %d tries: outcome unknown - rc 1", why, kMaxTries);
            return 1;
        }
    }

    logline("OE activated (response value 0)");

    if (unlink(kTrigger) == 0) {
        logline("removed the stale expiry trigger %s", kTrigger);
    } else {
        logline("expiry trigger %s not present (nothing to remove)", kTrigger);
    }
    return 0;
}
