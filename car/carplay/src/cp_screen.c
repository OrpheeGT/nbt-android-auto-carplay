/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "cp.h"
#include "cp_crypto.h"
#include "cp_link.h"

static pthread_mutex_t g_m = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_thread;
static int g_on, g_listen = -1, g_conn = -1;
static volatile int g_closing;
static unsigned char g_key[32];
static FILE* g_dump;
static unsigned char g_params[4096];   /* SPS and PPS in Annex B */
static unsigned g_params_n, g_nal_len = 4;
static unsigned long long g_frames;

static void dump(const unsigned char* b, unsigned n)
{
    if (g_dump)
        fwrite(b, 1, n, g_dump);
}

/* the avcC record in a configuration body: its SPS and PPS as Annex B */
static void config(const unsigned char* b, unsigned n)
{
    unsigned i, at, count, k, out = 0;
    const unsigned char* c = 0;
    unsigned cn = 0;
    for (i = 0; i + 4 <= n; ++i)
        if (!memcmp(b + i, "avcC", 4)) {
            c = b + i + 4;
            cn = n - i - 4;
            break;
        }
    if (!c) {   /* the record itself */
        c = b;
        cn = n;
    }
    if (cn < 7 || c[0] != 1) {
        say("screen: configuration without an avcC record (%u bytes); HEVC is not offered", n);
        hexdump("configuration", b, n < 64 ? n : 64);
        return;
    }
    g_nal_len = (c[4] & 3) + 1u;
    at = 5;
    for (k = 0; k < 2 && at < cn; ++k) {   /* SPS list, then PPS list */
        count = k == 0 ? c[at] & 0x1f : c[at];
        ++at;
        for (i = 0; i < count && at + 2 <= cn; ++i) {
            const unsigned len = get16(c + at);
            at += 2;
            if (at + len > cn || out + 4 + len > sizeof(g_params))
                break;
            memcpy(g_params + out, "\0\0\0\1", 4);
            memcpy(g_params + out + 4, c + at, len);
            out += 4 + len;
            at += len;
        }
    }
    g_params_n = out;
    say("screen: H.264 profile %u level %u, %u-byte NAL lengths, %u bytes of SPS/PPS", c[1], c[3], g_nal_len, out);
    hexdump("screen: SPS/PPS, Annex B", g_params, out < 160 ? out : 160);
    link_send(CP_VIDEO_CONFIG, 0, g_params, g_params_n);
}

static unsigned annexb(const unsigned char* in, unsigned n, unsigned char* out, unsigned cap, int* key)
{
    unsigned at = 0, o = 0;
    *key = 0;
    while (at + g_nal_len <= n) {
        unsigned len = 0, i;
        for (i = 0; i < g_nal_len; ++i)
            len = len << 8 | in[at + i];
        at += g_nal_len;
        if (!len || at + len > n || o + 4 + len > cap)
            break;
        if ((in[at] & 0x1f) == 5)
            *key = 1;
        memcpy(out + o, "\0\0\0\1", 4);
        memcpy(out + o + 4, in + at, len);
        o += 4 + len;
        at += len;
    }
    return o;
}

static int read_all(int s, unsigned char* b, unsigned n)
{
    while (n) {
        const int r = net_recv(s, b, (int)n, 1000);
        if (r == -2) {
            if (g_closing || g_stop)
                return -1;
            continue;
        }
        if (r <= 0)
            return -1;
        b += r;
        n -= (unsigned)r;
    }
    return 0;
}

struct screen_rx {
    unsigned char *body, *plain, *out;
    unsigned cap;
    unsigned long long counter, bytes, last_frames;
    long long last, first, last_frame, asked;
    int heartbeats;
};

static int wait_connection(void)
{
    struct net_addr peer;
    int c = -1;
    while (!g_closing && !g_stop) {
        c = net_accept(g_listen, &peer, 1000);
        if (c >= 0 || c == -1)
            break;
    }
    if (c < 0)
        return -1;
    pthread_mutex_lock(&g_m);
    g_conn = c;
    pthread_mutex_unlock(&g_m);
    say("screen: the iPhone connected");
    return c;
}

static int frame_out(struct screen_rx* r, const unsigned char* head, unsigned size)
{
    unsigned char nonce[12];
    unsigned on;
    int key;
    nonce_counter(nonce, r->counter++);
    if (aead_open(g_key, nonce, head, 128, r->body, size, r->plain)) {
        return -1;
    }
    on = annexb(r->plain, size - 16, r->out, r->cap * 2, &key);
    if (key && g_params_n)
        dump(g_params, g_params_n);
    if (on) {
        dump(r->out, on);
        link_send(CP_VIDEO_AU, key ? 1u : 0u, r->out, on);
    }
    ++g_frames;
    r->bytes += on;
    if (!r->first) {
        r->first = ms_now();
        say("screen: first frame (%u bytes, %s)", on, key ? "key frame" : "not a key frame");
        link_state(CP_ST_STREAMING, 0);
    }
    return 0;
}

static void log_rate(struct screen_rx* r)
{
    if (ms_now() - r->last < 10000)
        return;
    r->last = ms_now();
    r->last_frames = g_frames;
    r->bytes = 0;
}

static void* screen_thread(void* arg)
{
    unsigned char head[128];
    struct screen_rx r;
    int c;
    (void)arg;
    memset(&r, 0, sizeof(r));
    r.last = r.last_frame = ms_now();
    c = wait_connection();
    if (c < 0)
        return 0;
    while (!g_closing && !g_stop) {
        unsigned size, op;
        if (read_all(c, head, sizeof(head)))
            break;
        size = get32le(head);
        op = head[4];
        if (size > CP_LINK_MAX) {
            say("screen: message of %u bytes: stopping", size);
            break;
        }
        if (size + 64 > r.cap) {
            r.cap = size + 65536;
            free(r.body);
            free(r.plain);
            free(r.out);
            r.body = (unsigned char*)malloc(r.cap);
            r.plain = (unsigned char*)malloc(r.cap);
            r.out = (unsigned char*)malloc(r.cap * 2);
            if (!r.body || !r.plain || !r.out)
                break;
        }
        if (size && read_all(c, r.body, size))
            break;
        if (op != 0 && ms_now() - r.last_frame >= 3000 && ms_now() - r.asked >= 3000) {
            r.asked = ms_now();
            airplay_key_frame();
        }
        if (op == 1) {
            config(r.body, size);
            continue;
        }
        if (op != 0) {
            if (op != 2 || !r.heartbeats++)
                say("screen: message type %u (%u bytes) ignored%s", op, size, op == 2 ? " (comes every second)" : "");
            continue;
        }
        if (size < 16) {
            continue;
        }
        r.last_frame = ms_now();
        if (frame_out(&r, head, size))
            break;
        log_rate(&r);
        if (g_opt.stop_after == STOP_VIDEO && g_frames >= 60)
            cp_reached(STOP_VIDEO);
    }
    say("screen: stream ended after %llu frames", g_frames);
    free(r.body);
    free(r.plain);
    free(r.out);
    pthread_mutex_lock(&g_m);
    g_conn = -1;
    pthread_mutex_unlock(&g_m);
    net_close(c);
    return 0;
}

static pthread_mutex_t g_open_m = PTHREAD_MUTEX_INITIALIZER;

static int open_locked(const unsigned char key[32], unsigned short* port);

static void close_locked(void)
{
    if (!g_on)
        return;
    g_closing = 1;
    pthread_join(g_thread, 0);
    g_on = 0;
    net_close(g_listen);
    g_listen = -1;
    if (g_dump)
        fflush(g_dump);
}

int screen_open(const unsigned char key[32], unsigned short* port)
{
    int r;
    pthread_mutex_lock(&g_open_m);
    close_locked();
    r = open_locked(key, port);
    pthread_mutex_unlock(&g_open_m);
    return r;
}

void screen_close(void)
{
    pthread_mutex_lock(&g_open_m);
    close_locked();
    pthread_mutex_unlock(&g_open_m);
}

static int open_locked(const unsigned char key[32], unsigned short* port)
{
    memcpy(g_key, key, 32);
    g_listen = net_tcp_listen(0, port);
    if (g_listen < 0) {
        say("screen: no port");
        return -1;
    }
    if (g_opt.dump && !g_dump) {
        g_dump = fopen(g_opt.dump, "wb");
        if (!g_dump)
            say("screen: %s: %s", g_opt.dump, strerror(errno));
    }
    signal(SIGPIPE, SIG_IGN);
    g_closing = 0;
    g_frames = 0;
    g_params_n = 0;
    g_nal_len = 4;
    if (pthread_create(&g_thread, 0, screen_thread, 0)) {
        net_close(g_listen);
        g_listen = -1;
        return -1;
    }
    g_on = 1;
    return 0;
}
