/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "cp.h"
#include "cp_clock.h"
#include "cp_crypto.h"
#include "cp_link.h"

static pthread_t g_thread;
static int g_on;
static volatile int g_closing;
static struct net_addr g_to;
static unsigned char g_key[32];
static int g_rate, g_channels, g_frames, g_payload_type;

#define RING (CP_MIC_RATE)
static short g_ring[RING];
static unsigned g_rd, g_count;
static unsigned long long g_dropped;
static pthread_mutex_t g_rm = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_rc;
static int g_rc_ready;
static unsigned g_in_rate = CP_MIC_RATE;

void mic_feed(const short* pcm, unsigned samples, unsigned rate)
{
    unsigned i;
    pthread_mutex_lock(&g_rm);
    if (g_on && rate >= 8000 && rate <= 48000) {
        if (rate != g_in_rate) {
            g_dropped += g_count;
            g_rd = g_count = 0;
            g_in_rate = rate;
        }
        for (i = 0; i < samples; ++i) {
            if (g_count == RING) {
                g_rd = (g_rd + 1) % RING;
                --g_count;
                ++g_dropped;
            }
            g_ring[(g_rd + g_count) % RING] = pcm[i];
            ++g_count;
        }
        pthread_cond_signal(&g_rc);
    }
    pthread_mutex_unlock(&g_rm);
}

static unsigned take(short* out, unsigned max, unsigned* rate)
{
    unsigned n = 0;
    pthread_mutex_lock(&g_rm);
    *rate = g_in_rate;
    if (!g_count && !g_closing) {
        struct timespec t;
        deadline_mono(&t, 20);
        pthread_cond_timedwait(&g_rc, &g_rm, &t);
    }
    while (n < max && g_count) {
        out[n++] = g_ring[g_rd];
        g_rd = (g_rd + 1) % RING;
        --g_count;
    }
    pthread_mutex_unlock(&g_rm);
    return n;
}

static void* mic_thread(void* arg)
{
    unsigned in_rate = CP_MIC_RATE, got_rate = CP_MIC_RATE;
    const unsigned per_packet = g_frames > 0 ? (unsigned)g_frames : (unsigned)g_rate / 50;   /* 20 ms */
    short* pkt = (short*)malloc(per_packet * 2 * (unsigned)g_channels);
    unsigned char* wire = (unsigned char*)malloc(12 + per_packet * 2 * (unsigned)g_channels + 16 + 8);
    short in[320];
    unsigned n = 0, pos = 0, seq = 0, ts = 0;
    unsigned long long counter = 0, sent = 0;
    int prev = 0, s = -1;
    int decimate = in_rate == 2u * (unsigned)g_rate;
    struct cp_lp16 lp;
    long long quiet_since = ms_now();
    unsigned long long padded = 0;
#ifdef CP_BENCH
    const char* inj_path = getenv("NBT_CP_MIC_INJECT");
    FILE* inj = inj_path && *inj_path ? fopen(inj_path, "rb") : 0;
    long long inj_t0 = 0;
    unsigned long long inj_blocks = 0;
    if (inj_path && *inj_path)
        ;
#endif
    lp16_reset(&lp);
    (void)arg;
    if (!pkt || !wire) {
        goto out;
    }
    s = net_udp(0, 0);
    if (s < 0)
        goto out;
    while (!g_closing && !g_stop) {
        unsigned count, f;
#ifdef CP_BENCH
        if (inj) {
            size_t got;
            long long ahead;
            if (!inj_t0)
                inj_t0 = ms_now();
            ahead = inj_t0 + (long long)inj_blocks * 20 - ms_now();
            if (ahead > 0)
                sleep_ms((unsigned)ahead);
            ++inj_blocks;
            got = fread(in, 2, sizeof(in) / sizeof(in[0]), inj);
            if (got < sizeof(in) / sizeof(in[0])) {
                rewind(inj);
                got += fread(in + got, 2, sizeof(in) / sizeof(in[0]) - got, inj);
            }
            count = (unsigned)got;
        } else
#endif
            count = take(in, sizeof(in) / sizeof(in[0]), &got_rate);
        if (got_rate != in_rate) {
            in_rate = got_rate;
            decimate = in_rate == 2u * (unsigned)g_rate;
            lp16_reset(&lp);
            pos = 0;
        }
        if (count) {
            quiet_since = ms_now();
        } else if (ms_now() - quiet_since >= 40) {
            count = in_rate / 50u;
            if (count > sizeof(in) / sizeof(in[0]))
                count = sizeof(in) / sizeof(in[0]);
            memset(in, 0, count * sizeof(in[0]));
            padded += count;
        }
        for (f = 0; f < count; ++f) {
            const int cur = decimate ? lp16_step(&lp, in[f]) : in[f];
            while (pos < (unsigned)g_rate) {   /* outputs between prev and cur */
                int v = prev + (int)((long long)(cur - prev) * pos / g_rate), k;
                if (v > 32767)
                    v = 32767;
                if (v < -32768)
                    v = -32768;
                for (k = 0; k < g_channels; ++k)
                    pkt[n * g_channels + k] = (short)v;
                if (++n == per_packet) {
                    unsigned char nonce[12];
                    const unsigned bytes = per_packet * 2 * (unsigned)g_channels;
                    unsigned char* body = (unsigned char*)pkt;
                    swap16_buf(body, bytes);   /* to big-endian */
                    wire[0] = 0x80;
                    wire[1] = (unsigned char)(g_payload_type & 0x7f);
                    put16(wire + 2, seq & 0xffff);
                    put32(wire + 4, ts);
                    memset(wire + 8, 0, 4);
                    nonce_counter(nonce, counter);
                    aead_seal(g_key, nonce, wire + 4, 8, body, bytes, wire + 12);
                    put64le(wire + 12 + bytes + 16, counter);
                    net_sendto(s, wire, (int)(12 + bytes + 16 + 8), &g_to);
                    ++counter;
                    ++seq;
                    ts += per_packet;
                    ++sent;
                    n = 0;
                }
                pos += in_rate;
            }
            pos -= (unsigned)g_rate;
            prev = cur;
        }
    }
out:
#ifdef CP_BENCH
    if (inj)
        fclose(inj);
#endif
    net_close(s);
    free(pkt);
    free(wire);
    return 0;
}

void mic_start(const struct net_addr* to, const unsigned char key[32], int rate, int channels, int payload_type,
               int frames_per_packet)
{
    mic_stop();
    if (rate < 8000 || channels < 1 || channels > 2) {
        say("mic: the iPhone's format %d Hz %d ch is not taken", rate, channels);
        return;
    }
    g_to = *to;
    memcpy(g_key, key, 32);
    g_rate = rate;
    g_channels = channels;
    g_payload_type = payload_type;
    g_frames =frames_per_packet > 0 && frames_per_packet <= 4096 ? frames_per_packet : 0;
    if (!g_rc_ready) {
        cond_init_mono(&g_rc);
        g_rc_ready = 1;
    }
    pthread_mutex_lock(&g_rm);
    g_rd = g_count = 0;
    g_in_rate = CP_MIC_RATE;
    g_dropped = 0;
    g_closing = 0;
    g_on = 1;
    pthread_mutex_unlock(&g_rm);
    if (pthread_create(&g_thread, 0, mic_thread, 0)) {
        g_on = 0;
        return;
    }
    {
        unsigned char h[6];
        cp_link_put32(h, (unsigned)rate);
        cp_link_put16(h + 4, (unsigned)channels);
        link_send(CP_MIC_START, 0, h, 6);
    }
}

static pthread_mutex_t g_stop_m = PTHREAD_MUTEX_INITIALIZER;

void mic_stop(void)
{
    pthread_mutex_lock(&g_stop_m);
    if (!g_on) {
        pthread_mutex_unlock(&g_stop_m);
        return;
    }
    link_send(CP_MIC_STOP, 0, 0, 0);
    pthread_mutex_lock(&g_rm);
    g_closing = 1;
    pthread_cond_signal(&g_rc);
    pthread_mutex_unlock(&g_rm);
    pthread_join(g_thread, 0);
    pthread_mutex_lock(&g_rm);
    g_on = 0;
    pthread_mutex_unlock(&g_rm);
    pthread_mutex_unlock(&g_stop_m);
}
