/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "cp.h"
#include "cp_bplist.h"
#include "cp_crypto.h"
#include "cp_link.h"

/* ---- streams ---- */

struct audio_stream {
    int on, type, link, rate, channels;
    char audio_type[32];
    unsigned long long format, connection;
    unsigned char key[32];
    int data, control;
    unsigned short data_port, control_port;
    pthread_t thread;
    volatile int closing;
    /* feedback */
    int started;
    unsigned first_sample;
    long long origin_ms;
    unsigned long long packets, bad;
    FILE* wav;
    unsigned wav_bytes;
};

static struct audio_stream g_s[STREAM_AUDIO_LAST - STREAM_MAIN_AUDIO + 1];

int audio_rate(unsigned long long format, int* channels)
{
    static const int rates[5] = {8000, 16000, 24000, 32000, 44100};
    int bit;
    for (bit = 2; bit < 16; ++bit)
        if (format >> bit & 1)
            break;
    if (bit <= 11) {
        *channels = bit % 2 ? 2 : 1;
        return rates[(bit - 2) / 2];
    }
    if (bit == 14 || bit == 15) {
        *channels = bit == 15 ? 2 : 1;
        return 48000;
    }
    *channels = 0;
    return 0;   /* AAC, Opus, ...: not taken */
}

static void wav_header(FILE* f, int rate, int channels, unsigned bytes)
{
    unsigned char h[44];
    memcpy(h, "RIFF", 4);
    put32le(h + 4, 36 + bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    put32le(h + 16, 16);
    put16le(h + 20, 1);
    put16le(h + 22, (unsigned)channels);
    put32le(h + 24, (unsigned)rate);
    put32le(h + 28, (unsigned)(rate * channels * 2));
    put16le(h + 32, (unsigned)channels * 2);
    put16le(h + 34, 16);
    memcpy(h + 36, "data", 4);
    put32le(h + 40, bytes);
    fseek(f, 0, SEEK_SET);
    fwrite(h, 1, 44, f);
    fseek(f, 0, SEEK_END);
}

static void* stream_thread(void* arg)
{
    struct audio_stream* s = (struct audio_stream*)arg;
    unsigned char p[8192], pcm[8192], nonce[12];
    struct net_addr from;
    long long last_log = ms_now();
    while (!s->closing && !g_stop) {
        const int n = net_recvfrom(s->data, p, sizeof(p), 500, &from);
        unsigned m;
        if (n == -2)
            continue;
        if (n < 0)
            break;
        if (n < 12 + 16 + 8)
            continue;
        memset(nonce, 0, 4);
        memcpy(nonce + 4, p + n - 8, 8);
        m = (unsigned)n - 12 - 8;
        if (aead_open(s->key, nonce, p + 4, 8, p + 12, m, pcm)) {
            if (!s->bad++)
                say("audio %d: packet not authentic", s->type);
            continue;
        }
        m -= 16;
        ++s->packets;
        if (!s->started) {
            s->started = 1;
            s->first_sample = get32(p + 4);
            s->origin_ms = ms_now();
            say("audio %d (%s): first packet, %u Hz %u channel(s), %u bytes", s->type, s->audio_type, s->rate,
                s->channels, m);
        }
        swap16_buf(pcm, m);   /* big-endian samples */
        if (s->wav) {
            fwrite(pcm, 1, m & ~1u, s->wav);
            s->wav_bytes += m & ~1u;
        }
        m -= m % (2u * (unsigned)s->channels);
        if (m)
            link_send(CP_AUDIO_PCM, (unsigned)s->link, pcm, m);
        if (ms_now() - last_log > 30000) {
            last_log = ms_now();
            say("audio %d: %llu packets, %llu not authentic", s->type, s->packets, s->bad);
        }
    }
    return 0;
}

int audio_stream_open(int type, const char* audio_type, unsigned long long format, unsigned long long connection,
                      const unsigned char key[32], unsigned short* data_port, unsigned short* control_port)
{
    struct audio_stream* s;
    if (type < STREAM_MAIN_AUDIO || type > STREAM_AUDIO_LAST)
        return -1;
    audio_stream_close(type);
    s = &g_s[type - STREAM_MAIN_AUDIO];
    memset(s, 0, sizeof(*s));
    s->type = type;
    snprintf(s->audio_type, sizeof(s->audio_type), "%s", audio_type);
    s->format = format;
    s->connection = connection;
    s->rate = audio_rate(format, &s->channels);
    if (!s->rate) {
        say("audio %d (%s): format 0x%llx not taken (not LPCM)", type, audio_type, format);
        return -1;
    }
    s->link = type == STREAM_ALT_AUDIO ? CP_AUDIO_ALT : !strcmp(audio_type, "media") ? CP_AUDIO_MEDIA : CP_AUDIO_MAIN;
    memcpy(s->key, key, 32);
    s->data = net_udp(0, &s->data_port);
    s->control = net_udp(0, &s->control_port);
    if (s->data < 0 || s->control < 0) {
        net_close(s->data);
        net_close(s->control);
        return -1;
    }
    if (g_opt.audio_dump) {
        char path[300];
        const char* name = s->audio_type;
        const char* c;
        for (c = name; *c; ++c)
            if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9')))
                break;
        if (*c || !*name)
            name = "x";
        snprintf(path, sizeof(path), "%s/carplay-%d-%s-%lld.wav", g_opt.audio_dump, type, name, ms_now());
        s->wav = fopen(path, "wb");
        if (s->wav)
            wav_header(s->wav, s->rate, s->channels, 0);
    }
    if (pthread_create(&s->thread, 0, stream_thread, s)) {
        net_close(s->data);
        net_close(s->control);
        return -1;
    }
    s->on = 1;
    {
        unsigned char h[8];
        cp_link_put32(h, (unsigned)s->rate);
        cp_link_put16(h + 4, (unsigned)s->channels);
        cp_link_put16(h + 6, 0);
        link_send2(CP_AUDIO_START, (unsigned)s->link, h, 8, audio_type, (unsigned)strlen(audio_type));
    }
    *data_port = s->data_port;
    *control_port = s->control_port;
    return 0;
}

static pthread_mutex_t g_close_m = PTHREAD_MUTEX_INITIALIZER;

void audio_stream_close(int type)
{
    int i;
    pthread_mutex_lock(&g_close_m);
    for (i = 0; i < (int)(sizeof(g_s) / sizeof(g_s[0])); ++i) {
        struct audio_stream* s = &g_s[i];
        if (!s->on || (type >= 0 && s->type != type))
            continue;
        s->closing = 1;
        pthread_join(s->thread, 0);
        net_close(s->data);
        net_close(s->control);
        if (s->wav) {
            wav_header(s->wav, s->rate, s->channels, s->wav_bytes);
            fclose(s->wav);
        }
        say("audio %d (%s): closed after %llu packets", s->type, s->audio_type, s->packets);
        link_send(CP_AUDIO_STOP, (unsigned)s->link, 0, 0);
        s->on = 0;
    }
    pthread_mutex_unlock(&g_close_m);
}

void audio_feedback(struct bp* streams, unsigned long long ntp)
{
    int i;
    for (i = 0; i < (int)(sizeof(g_s) / sizeof(g_s[0])); ++i) {
        const struct audio_stream* s = &g_s[i];
        struct bp* e;
        if (!s->on)
            continue;
        e = bp_add(streams, bp_dict());
        bp_set(e, "type", bp_int(s->type));
        bp_set(e, "sampleRate", bp_int(s->rate));
        if (s->started) {
            const long long elapsed = ms_now() - s->origin_ms;
            bp_set(e, "streamConnectionID", bp_uint(s->connection));
            bp_set(e, "timestamp", bp_uint(ntp));
            bp_set(e, "timestampRawNs", bp_int(ms_now() * 1000000LL));
            bp_set(e, "sampleTime", bp_uint((s->first_sample + (unsigned long long)elapsed * (unsigned)s->rate / 1000) &
                                            0xffffffffULL));
        }
    }
}
