/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "psa/crypto.h"
#include "cp.h"
#include "cp_link.h"
#include "cp_lockdown.h"
#include "cp_usb.h"

struct cp_options g_opt;
volatile int g_stop;

static volatile long long g_reached_at;

void cp_reached(int step)
{
    if (g_opt.stop_after == step && !g_reached_at) {
        g_reached_at = ms_now();
    }
}

static void* watch(void* arg)
{
    (void)arg;
    while (!g_stop) {
        if (g_reached_at && ms_now() - g_reached_at >= g_opt.seconds * 1000LL) {
            g_stop = 1;
        }
        if (usb_gone())
            g_stop = 1;
        sleep_ms(200);
    }
    return 0;
}

static void stopped(int s)
{
    (void)s;
    g_stop = 1;
}

static struct usb g_usb;

static unsigned long long g_send_errors;

static int ncm_send(void* ctx, const unsigned char* block, unsigned n)
{
    unsigned actual = 0;
    const int rc = usb_xfer(&g_usb.ncm_out, (void*)block, n, 1000, &actual);
    (void)ctx;
    if (rc || actual != n) {
        if (++g_send_errors <= 5)
            say("ncm: send of %u bytes: result %d, status %08x, %u sent", n, rc, g_usb.ncm_out.status, actual);
        return -1;
    }
    return 0;
}

static void* ncm_rx(void* arg)
{
    static unsigned char b[65536];
    unsigned long long reads = 0, empty = 0, bytes = 0, fin, fout;
    unsigned last_status = 0, logged = 0;
    long long next = ms_now() + 10000;
    (void)arg;
    while (!g_stop && !usb_gone()) {
        unsigned actual = 0;
        const int rc = usb_xfer(&g_usb.ncm_in, b, g_usb.ntb_in + 2048, 1000, &actual);
        if (actual) {
            if (!reads++)
                hexdump("ncm: first transfer in", b, actual < 48 ? actual : 48);
            bytes += actual;
            ncm_input(b, actual);
        } else {
            ++empty;
            if (g_usb.ncm_in.status != last_status && logged < 8) {
                ++logged;
                say("ncm: read ended without data: result %d, status %08x", rc, g_usb.ncm_in.status);
            }
            last_status = g_usb.ncm_in.status;
            if (rc && rc != ETIMEDOUT)
                sleep_ms(100);
        }
        if (ms_now() >= next) {
            next = ms_now() + 10000;
            ncm_counts(&fin, &fout);
            say("ncm: %llu transfers in (%llu bytes), %llu empty, frames %llu in / %llu out, %llu send errors", reads,
                bytes, empty, fin, fout, g_send_errors);
        }
    }
    return 0;
}

static void* ncm_notify(void* arg)
{
    unsigned char b[64];
    unsigned n = 0;
    (void)arg;
    while (!g_stop && !usb_gone()) {
        unsigned actual = 0;
        const int rc = usb_xfer(&g_usb.ncm_int, b, sizeof(b), 1000, &actual);
        if (actual && n++ < 10)
            hexdump("ncm: notification", b, actual);
        else if (!actual && rc && rc != ETIMEDOUT)
            sleep_ms(500);
    }
    return 0;
}

static int usage(void)
{
    return 2;
}

static const char* const steps[] = {"", "usb", "iap2", "net", "airplay", "video"};

static int parse_args(int argc, char** argv, int* link, int* make_keys)
{
    int i;
    g_opt.width = 1280;
    g_opt.height = 480;
    g_opt.fps = 60;
    g_opt.width_mm = 243;   /* 10.25 inch, 8:3 */
    g_opt.height_mm = 91;
    g_opt.seconds = 15;
    g_opt.state_dir = "/var/opt/aa/carplay";
    g_opt.audio = g_opt.mic = 1;
    for (i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const char* v = i + 1 < argc ? argv[i + 1] : 0;
        if (!strcmp(a, "--stop-after") && v) {
            unsigned k;
            for (k = 1; k < sizeof(steps) / sizeof(steps[0]) && strcmp(v, steps[k]); ++k) {
            }
            if (k == sizeof(steps) / sizeof(steps[0]))
                return -1;
            g_opt.stop_after = (int)k;
            ++i;
        } else if (!strcmp(a, "--seconds") && v) {
            g_opt.seconds = atoi(v);
            ++i;
        } else if (!strcmp(a, "--pcap") && v) {
            g_opt.pcap = v;
            ++i;
        } else if (!strcmp(a, "--dump") && v) {
            g_opt.dump = v;
            ++i;
        } else if (!strcmp(a, "--audio-dump") && v) {
            g_opt.audio_dump = v;
            ++i;
        } else if (!strcmp(a, "--state") && v) {
            g_opt.state_dir = v;
            ++i;
        } else if (!strcmp(a, "--display") && v) {
            if (sscanf(v, "%dx%d", &g_opt.width, &g_opt.height) != 2)
                return -1;
            ++i;
        } else if (!strcmp(a, "--view") && v) {
            if (sscanf(v, "%dx%d", &g_opt.view_width, &g_opt.view_height) != 2)
                return -1;
            ++i;
        } else if (!strcmp(a, "--link") && v) {
            char* end = 0;
            *link = strcmp(v, "none") ? (int)strtol(v, &end, 10) : -1;
            if (*link >= 0 && (!end || *end || *link < 3))
                return -1;
            ++i;
        } else if (!strcmp(a, "--fps") && v) {
            g_opt.fps = atoi(v);
            ++i;
        } else if (!strcmp(a, "--no-audio"))
            g_opt.audio = g_opt.mic = 0;
        else if (!strcmp(a, "--no-mic"))
            g_opt.mic = 0;
        else if (!strcmp(a, "--knob-invert"))
            g_opt.knob_invert = 1;
        else if (!strcmp(a, "--right-hand-drive"))
            g_opt.right_hand_drive = 1;
        else if (!strcmp(a, "--name") && v) {
            if (strlen(v) < 2 || strlen(v) > 32)
                return -1;
            g_opt.name = v;
            ++i;
        }
        else if (!strcmp(a, "--make-keys"))
            *make_keys = 1;
        else
            return -1;
    }
    if (!g_opt.view_width)
        g_opt.view_width = g_opt.width;
    if (!g_opt.view_height)
        g_opt.view_height = g_opt.height;
    if (g_opt.fps < 15 || g_opt.fps > 60 || g_opt.seconds < 0 || g_opt.width < 320 || g_opt.height < 240 ||
        g_opt.view_width > g_opt.width || g_opt.view_height > g_opt.height || g_opt.view_width < 320 ||
        g_opt.view_height < 240)
        return -1;
    return 0;
}

static int make_keys_only(void)
{
    struct sched_param sp;
    int pol;
    if (!pthread_getschedparam(pthread_self(), &pol, &sp)) {
        sp.sched_priority = sched_get_priority_min(pol);
        pthread_setschedparam(pthread_self(), pol, &sp);
    }
    if (cp_random_init() || psa_crypto_init() != PSA_SUCCESS) {
        return 1;
    }
    return pair_prepare_keys() ? 1 : 0;
}

static int run_session(void)
{
    struct iap2_carplay cp;
    struct stream* carkit;
    char mac[20];
    pthread_t t_rx, t_notify;
    int notify_on = 0, rx_on = 0, r;
    r = usb_open(&g_usb, 60);
    if (r) {
        if (r == USB_HELD)
            link_state(CP_ST_HELD, 0);
        return r == USB_HELD ? 4 : 1;
    }
    link_state(CP_ST_USB, 0);
    if (g_opt.pcap)
        ncm_pcap(g_opt.pcap);
    r = -1;
    ncm_ntb_max(g_usb.ntb_max);
    if (net_init() || ncm_start(g_usb.mac, ncm_send, 0) || pthread_create(&t_rx, 0, ncm_rx, 0))
        goto end;
    rx_on = 1;
    if (g_usb.have_int && pthread_create(&t_notify, 0, ncm_notify, 0) == 0)
        notify_on = 1;
    cp_reached(STOP_USB);
    if (airplay_start(AIRPLAY_PORT))
        goto end;
    snprintf(mac, sizeof(mac), "%02x:%02x:%02x:%02x:%02x:%02x", g_usb.mac[0], g_usb.mac[1], g_usb.mac[2],
             g_usb.mac[3], g_usb.mac[4], g_usb.mac[5]);
    memset(&cp, 0, sizeof(cp));
    cp.address = ncm_address();
    cp.port = AIRPLAY_PORT;
    cp.mac = mac;
    cp.public_key = airplay_public_hex();
    cp.source_version = SOURCE_VERSION;
    cp.ncm_interface = g_usb.ncm_ctrl;
    if (!g_stop && !carkit_connect(&g_usb, &carkit))
        r = iap2_run(carkit, &cp);
end:
    g_stop = 1;
    carkit_close();
    if (rx_on)
        pthread_join(t_rx, 0);
    if (notify_on)
        pthread_join(t_notify, 0);
    usb_close(&g_usb);
    audio_stream_close(-1);
    mic_stop();
    return r ? 1 : 0;
}

int main(int argc, char** argv)
{
    pthread_t t;
    int link = CP_LINK_FD, make_keys = 0;
    struct sigaction sa;
    setvbuf(stdout, 0, _IOLBF, 0);
    if (parse_args(argc, argv, &link, &make_keys))
        return usage();
    g_opt.height_mm = g_opt.height_mm * g_opt.height / 480;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = stopped;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, 0);
    sigaction(SIGINT, &sa, 0);
    sa.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &sa, 0);
    if (make_keys)
        return make_keys_only();
    if (link >= 0 && link_start(link)) {
        return 1;
    }
    if (cp_random_init() || psa_crypto_init() != PSA_SUCCESS) {
        return 1;
    }
    if (acp_open()) {
        return 1;
    }
    airplay_identity();
    if (pthread_create(&t, 0, watch, 0))
        return 1;
    return run_session();
}
