/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include "cp.h"
#include "cp_link.h"
#include "cp_bplist.h"
#include "cp_crypto.h"
#include "cp_airplay_int.h"
#include "mbedtls/platform_util.h"

#define MIC_PAYLOAD_TYPE 100

/* ---- one session (the control connection) ---- */

static pthread_mutex_t g_m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_users_c = PTHREAD_COND_INITIALIZER;
static struct session* g_cur;

/* ---- encrypted frames: {u16 LE length, ciphertext, 16-byte tag}, AAD = the length, nonce = counter ---- */

static unsigned char* seal_frames(struct cipher* c, const unsigned char* in, unsigned n, unsigned* out_n)
{
    const unsigned frames = n ? (n + 0x3fff) / 0x4000 : 1;
    unsigned char* out = (unsigned char*)malloc(n + frames * 18);
    unsigned off = 0, at = 0;
    if (!out)
        return 0;
    do {
        unsigned char nonce[12];
        const unsigned k = n - off > 0x4000 ? 0x4000 : n - off;
        put16le(out + at, k);
        nonce_counter(nonce, c->n_write++);
        aead_seal(c->key_write, nonce, out + at, 2, in + off, k, out + at + 2);
        at += 2 + k + 16;
        off += k;
    } while (off < n);
    *out_n = at;
    return out;
}

/* whole frames from buf (moved out of it) into plain; -1 = not authentic */
static int open_frames(struct cipher* c, unsigned char* buf, unsigned* bufn, unsigned char* plain, unsigned* plainn,
                       unsigned plain_size)
{
    unsigned at = 0;
    while (*bufn - at >= 2) {
        const unsigned k = get16le(buf + at);
        unsigned char nonce[12];
        if (*bufn - at < 2 + k + 16)
            break;
        if (*plainn + k > plain_size)
            return -1;
        nonce_counter(nonce, c->n_read++);
        if (aead_open(c->key_read, nonce, buf + at, 2, buf + at + 2, k + 16, plain + *plainn))
            return -1;
        *plainn += k;
        at += 2 + k + 16;
    }
    memmove(buf, buf + at, *bufn - at);
    *bufn -= at;
    return 0;
}

/* ---- RTSP messages ---- */

/* one whole request at the start of buf: its length, 0 = not complete yet, -1 = garbage */
static int parse_request(const unsigned char* buf, unsigned n, struct request* r)
{
    const char* end = 0;
    unsigned i, head, clen = 0;
    char line[512];
    for (i = 0; i + 3 < n; ++i)
        if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n') {
            end = (const char*)buf + i;
            break;
        }
    if (!end)
        return n > 16384 ? -1 : 0;
    head = (unsigned)(end - (const char*)buf) + 4;
    memset(r, 0, sizeof(*r));
    {
        const char* p = (const char*)buf;
        while (p < end) {
            const char* e = p;
            unsigned k;
            while (e < end && *e != '\r')
                ++e;
            k = (unsigned)(e - p) < sizeof(line) - 1 ? (unsigned)(e - p) : sizeof(line) - 1;
            memcpy(line, p, k);
            line[k] = 0;
            if (p == (const char*)buf) {
                if (sscanf(line, "%15s %127s %15s", r->method, r->path, r->protocol) < 2)
                    return -1;
                if (!r->protocol[0])
                    strcpy(r->protocol, "RTSP/1.0");
            } else if (!strncasecmp(line, "content-length:", 15))
                clen = (unsigned)strtoul(line + 15, 0, 10);
            else if (!strncasecmp(line, "cseq:", 5)) {
                r->cseq = (unsigned)strtoul(line + 5, 0, 10);
                r->has_cseq = 1;
            }
            p = e + 2;
        }
    }
    if (clen > 4 * 1024 * 1024)
        return -1;
    if (n < head + clen)
        return 0;
    r->body = buf + head;
    r->body_n = clen;
    return (int)(head + clen);
}

static unsigned char* build_response(const struct request* q, const struct response* a, unsigned* n)
{
    char head[512];
    int k = snprintf(head, sizeof(head), "%s %d %s\r\n", q->protocol, a->status,
                     a->status == 200   ? "OK"
                     : a->status == 400 ? "Bad Request"
                     : a->status == 403 ? "Forbidden"
                     : a->status == 404 ? "Not Found"
                                        : "Internal Server Error");
    unsigned char* out;
    if (a->type)
        k += snprintf(head + k, sizeof(head) - k, "Content-Type: %s\r\n", a->type);
    if (q->has_cseq)
        k += snprintf(head + k, sizeof(head) - k, "CSeq: %u\r\n", q->cseq);
    k += snprintf(head + k, sizeof(head) - k, "Content-Length: %u\r\n\r\n", a->body_n);
    out = (unsigned char*)malloc((unsigned)k + a->body_n);
    if (!out)
        return 0;
    memcpy(out, head, (unsigned)k);
    if (a->body_n)
        memcpy(out + k, a->body, a->body_n);
    *n = (unsigned)k + a->body_n;
    return out;
}

static void plist_answer(struct response* a, struct bp* v)
{
    a->body = bp_encode(v, &a->body_n);
    a->type = PLIST;
    if (!a->body)
        a->status = 500;
    bp_free(v);
}

static void log_plist(const char* what, const struct bp* v)
{
    char b[1200];
    bp_print(v, b, sizeof(b));
    say("airplay: %s %s", what, b);
}

/* ---- the event connection ---- */

/* a command to the current session's iPhone over the event connection (any thread); takes command */
static int event_send(struct bp* command)
{
    char head[200];
    unsigned char *body, *plain, *wire;
    unsigned bn, wn;
    int k, r = -1;
    struct session* s;
    body = bp_encode(command, &bn);
    bp_free(command);
    if (!body)
        return -1;
    pthread_mutex_lock(&g_m);
    s = g_cur;
    if (!s || s->ev_s < 0) {
        pthread_mutex_unlock(&g_m);
        free(body);
        return -1;
    }
    ++s->ev_users;
    pthread_mutex_unlock(&g_m);
    pthread_mutex_lock(&s->ev_send_m);
    if (s->ev_s >= 0) {
        k = snprintf(head, sizeof(head), "POST /command RTSP/1.0\r\nContent-Type: " PLIST
                                         "\r\nContent-Length: %u\r\nCSeq: %u\r\n\r\n",
                     bn, ++s->ev_cseq);
        plain = (unsigned char*)malloc((unsigned)k + bn);
        if (plain) {
            memcpy(plain, head, (unsigned)k);
            memcpy(plain + k, body, bn);
            wire = seal_frames(&s->ev, plain, (unsigned)k + bn, &wn);
            if (wire) {
                r = net_send(s->ev_s, wire, (int)wn);
                free(wire);
            }
            free(plain);
        }
    }
    pthread_mutex_unlock(&s->ev_send_m);
    pthread_mutex_lock(&g_m);
    if (!--s->ev_users)
        pthread_cond_broadcast(&g_users_c);
    pthread_mutex_unlock(&g_m);
    free(body);
    return r;
}

static void set_event_socket(struct session* s, int c)
{
    pthread_mutex_lock(&s->ev_send_m);
    pthread_mutex_lock(&g_m);
    s->ev_s = c;
    pthread_mutex_unlock(&g_m);
    pthread_mutex_unlock(&s->ev_send_m);
}

static int g_siri;

static void siri_state(int on)
{
    if (on == g_siri)
        return;
    g_siri = on;
    link_state(on ? CP_ST_SIRI_ON : CP_ST_SIRI_OFF, 0);
}

static void handle_command(struct session* s, const struct bp* body);

static void* event_thread(void* arg)
{
    struct session* s = (struct session*)arg;
    unsigned char* buf = s->ev_raw;
    unsigned char* plain = s->ev_plain;
    unsigned bn = 0, pn = 0;
    struct net_addr peer;
    int c = -1;
    while (!s->closing && !g_stop) {
        c = net_accept(s->ev_listen, &peer, 1000);
        if (c >= 0)
            break;
        if (c == -1)
            return 0;
    }
    if (c < 0)
        return 0;
    hkdf512(s->shared, 32, "Events-Salt", "Events-Write-Encryption-Key", s->ev.key_write, 32);
    hkdf512(s->shared, 32, "Events-Salt", "Events-Read-Encryption-Key", s->ev.key_read, 32);
    s->ev.n_read = s->ev.n_write = 0;
    set_event_socket(s, c);
    say("airplay: event connection up");
    link_state(CP_ST_AIRPLAY, 0);
    while (!s->closing && !g_stop) {
        struct request q;
        int used;
        const int r = net_recv(c, buf + bn, (int)(sizeof(s->ev_raw) - bn), 1000);
        if (r == -2)
            continue;
        if (r <= 0)
            break;
        bn += (unsigned)r;
        if (open_frames(&s->ev, buf, &bn, plain, &pn, sizeof(s->ev_plain))) {
            say("airplay: event connection: frame not authentic");
            break;
        }
        while ((used = parse_request(plain, pn, &q)) > 0) {
            if (strncmp(q.method, "RTSP/", 5) && strncmp(q.method, "HTTP/", 5)) {   /* a request, not an answer */
                struct response a;
                unsigned char* wire;
                unsigned wn;
                memset(&a, 0, sizeof(a));
                a.status = 200;
                if (!strcmp(q.method, "POST") && strstr(q.path, "/command")) {
                    struct bp* body = bp_decode(q.body, q.body_n);
                    handle_command(s, body);
                    bp_free(body);
                }
                wire = build_response(&q, &a, &wn);
                if (wire) {
                    unsigned sealed_n;
                    unsigned char* sealed;
                    pthread_mutex_lock(&s->ev_send_m);
                    sealed = seal_frames(&s->ev, wire, wn, &sealed_n);
                    if (sealed) {
                        net_send(c, sealed, (int)sealed_n);
                        free(sealed);
                    }
                    pthread_mutex_unlock(&s->ev_send_m);
                    free(wire);
                }
            }
            memmove(plain, plain + used, pn - (unsigned)used);
            pn -= (unsigned)used;
        }
        if (used < 0) {
            say("airplay: event connection: unreadable message");
            break;
        }
    }
    say("airplay: event connection closed");
    set_event_socket(s, -1);
    net_close(c);
    return 0;
}

void airplay_hid(unsigned uid, const unsigned char* report, unsigned n)
{
    struct bp* c = bp_dict();
    char id[16];
    snprintf(id, sizeof(id), "%x", uid);
    bp_set(c, "type", bp_str("hidSendReport"));
    bp_set(c, "uuid", bp_str(id));
    bp_set(c, "hidReport", bp_data(report, n));
    event_send(c);
}

static void send_simple(const char* type, struct bp* params)
{
    struct bp* c = bp_dict();
    bp_set(c, "type", bp_str(type));
    bp_set(c, "params", params ? params : bp_dict());
    event_send(c);
}

void airplay_siri(void)
{
    struct bp* p = bp_dict();
    bp_set(p, "siriAction", bp_int(2));
    send_simple("requestSiri", p);
    p = bp_dict();
    bp_set(p, "siriAction", bp_int(3));
    send_simple("requestSiri", p);
}

void airplay_key_frame(void)
{
    send_simple("forceKeyFrame", 0);
}

int airplay_connected(void)
{
    int r;
    pthread_mutex_lock(&g_m);
    r = g_cur && g_cur->ev_s >= 0;
    pthread_mutex_unlock(&g_m);
    return r;
}

/* ---- SETUP ---- */

void airplay_make_current(struct session* s)
{
    pthread_mutex_lock(&g_m);
    g_cur = s;
    pthread_mutex_unlock(&g_m);
}

static int is_current(const struct session* s)
{
    int r;
    pthread_mutex_lock(&g_m);
    r = g_cur == s;
    pthread_mutex_unlock(&g_m);
    return r;
}

static void stream_key(const struct session* s, unsigned long long connection, const char* label, unsigned char key[32])
{
    char salt[64];
    snprintf(salt, sizeof(salt), "DataStream-Salt%llu", connection);
    hkdf512(s->shared, 32, salt, label, key, 32);
}

static void setup_session(struct session* s, const struct bp* d, struct response* a)
{
    struct bp *answer = bp_dict(), *features;
    const struct bp* asked = bp_get(d, "features");
    unsigned short ev_port = 0, ntp_port = 0;
    unsigned i;
    const char* name = bp_text(d, "name");
    const char* model = bp_text(d, "model");
    if (name || model)
        say("airplay: iPhone \"%s\" (%s, %s)", name ? name : "?", model ? model : "?",
            bp_text(d, "deviceID") ? bp_text(d, "deviceID") : "?");
    s->ntp_peer_port = (unsigned short)bp_num_or(d, "timingPort", 0);
    if (s->ev_listen < 0) {
        s->ev_listen = net_tcp_listen(0, &ev_port);
        if (s->ev_listen >= 0 && !pthread_create(&s->ev_thread, 0, event_thread, s))
            s->ev_thread_on = 1;
    }
    if (s->ntp_s < 0) {
        s->ntp_s = net_udp(0, &ntp_port);
        if (s->ntp_s >= 0 && !pthread_create(&s->ntp_rx, 0, airplay_timing_rx, s)) {
            s->ntp_on = 1;   /* answers the iPhone's requests */
            if (s->ntp_peer_port && !pthread_create(&s->ntp_tx, 0, airplay_timing_tx, s))
                s->ntp_on = 2;   /* and asks it every second */
        }
    }
    bp_set(answer, "timingPort", bp_int(ntp_port));
    bp_set(answer, "eventPort", bp_int(ev_port));
    if (bp_num_or(d, "keepAliveLowPower", 0) && s->keepalive_s < 0) {
        unsigned short kp = 0;
        s->keepalive_s = net_udp(0, &kp);   /* never read: what comes is dropped once its queue is full */
        bp_set(answer, "keepAlivePort", bp_int(kp));
    }
    features = bp_set(answer, "enabledFeatures", bp_array());
    if (asked && asked->type == BP_ARRAY)
        for (i = 0; i < asked->n; ++i)
            if (asked->items[i]->type == BP_STR && !strcmp(asked->items[i]->s, "viewAreas"))
                bp_add(features, bp_str("viewAreas"));
    log_plist("SETUP answer", answer);
    plist_answer(a, answer);
}

static void setup_streams(struct session* s, const struct bp* list, struct response* a)
{
    struct bp *answer, *streams;
    unsigned i;
    if (!is_current(s)) {
        a->status = 403;
        return;
    }
    answer = bp_dict();
    streams = bp_set(answer, "streams", bp_array());
    for (i = 0; i < list->n; ++i) {
        const struct bp* st = list->items[i];
        const long long type = bp_num_or(st, "type", -1);
        const struct bp* idv = bp_get(st, "streamConnectionID");
        const unsigned long long connection = idv && idv->type == BP_INT ? idv->u : 0;
        unsigned char key[32];
        if (!s->have_shared) {
            say("airplay: SETUP of a stream before pair-verify");
            break;
        }
        stream_key(s, connection, "DataStream-Output-Encryption-Key", key);
        if (type == STREAM_SCREEN) {
            unsigned short port = 0;
            if (screen_open(key, &port))
                continue;
            s->screen = 1;
            {
                struct bp* e = bp_add(streams, bp_dict());
                bp_set(e, "type", bp_int(STREAM_SCREEN));
                bp_set(e, "dataPort", bp_int(port));
            }
            say("airplay: screen stream on port %u", port);
        } else if (type >= STREAM_MAIN_AUDIO && type <= STREAM_AUDIO_LAST) {
            unsigned short dp = 0, cport = 0;
            const char* audio_type = bp_text(st, "audioType");
            const unsigned long long fmt = (unsigned long long)bp_num_or(st, "audioFormat", 0);
            if (!g_opt.audio ||
                audio_stream_open((int)type, audio_type ? audio_type : "default", fmt, connection, key, &dp, &cport))
                continue;
            s->audio[type - STREAM_MAIN_AUDIO] = 1;
            {
                struct bp* e = bp_add(streams, bp_dict());
                bp_set(e, "type", bp_int(type));
                bp_set(e, "dataPort", bp_int(dp));
                bp_set(e, "controlPort", bp_int(cport));
                bp_set(e, "streamConnectionID", bp_uint(connection));
            }
            /* the microphone: the iPhone gives its port in the main audio stream's SETUP */
            if (type == STREAM_MAIN_AUDIO && g_opt.mic && bp_num_or(st, "dataPort", 0) > 0) {
                int ch = 1;
                s->mic_to = s->peer;
                s->mic_to.port = (unsigned short)bp_num_or(st, "dataPort", 0);
                stream_key(s, connection, "DataStream-Input-Encryption-Key", s->mic_key);
                s->mic_rate = audio_rate(fmt, &ch);
                s->mic_channels = ch;
                s->mic_frames = (int)bp_num_or(st, "framesPerPacket", 0);
                s->mic_pending = 1;
            }
        } else
            say("airplay: stream type %lld not offered", type);
    }
    log_plist("SETUP streams answer", answer);
    plist_answer(a, answer);
    if (s->screen)
        cp_reached(STOP_AIRPLAY);
}

static void teardown(struct session* s, const struct bp* d)
{
    const struct bp* list = bp_get(d, "streams");
    unsigned i;
    if (!is_current(s)) {
        return;
    }
    if (!list || list->type != BP_ARRAY || !list->n) {
        say("airplay: TEARDOWN of everything");
        screen_close();
        audio_stream_close(-1);
        mic_stop();
        s->screen = 0;
        memset(s->audio, 0, sizeof(s->audio));
        return;
    }
    for (i = 0; i < list->n; ++i) {
        const long long type = bp_num_or(list->items[i], "type", -1);
        say("airplay: TEARDOWN of stream %lld", type);
        if (type == STREAM_SCREEN) {
            screen_close();
            s->screen = 0;
        } else if (type >= STREAM_MAIN_AUDIO && type <= STREAM_AUDIO_LAST) {
            if (type == STREAM_MAIN_AUDIO)
                mic_stop();
            audio_stream_close((int)type);
            s->audio[type - STREAM_MAIN_AUDIO] = 0;
        }
    }
}

static void handle_command(struct session* s, const struct bp* body)
{
    const char* type = bp_text(body, "type");
    const struct bp* params = bp_get(body, "params");
    (void)s;
    if (!type)
        return;
    log_plist("command", body);
    if (!strcmp(type, "modesChanged") && params) {
        const struct bp* states = bp_get(params, "appStates");
        unsigned i;
        if (states && states->type == BP_ARRAY)
            for (i = 0; i < states->n; ++i)
                if (bp_num_or(states->items[i], "appStateID", -1) == 1) {
                    const long long mode = bp_num_or(states->items[i], "speechMode", -1);
                    siri_state(mode == 1 || mode == 2);
                }
    } else if (!strcmp(type, "requestUI")) {
        link_state(CP_ST_REQUEST_UI, 0);
    } else if (!strcmp(type, "disableBluetooth") && params) {
        const char* id = bp_text(params, "deviceID");
        if (id && strlen(id) == 17)
            link_state(CP_ST_BT_OFF, id);
    } else if (!strcmp(type, "requestViewArea") && params) {
        struct bp* p = bp_dict();
        bp_set(p, "uuid", bp_str(MAIN_UUID));
        bp_set(p, "viewAreaIndex", bp_int(0));
        bp_set(p, "adjacentViewAreas", bp_array());
        bp_set(p, "animationDurationMillis", bp_int(0));
        send_simple("updateViewArea", p);
    }
}

/* ---- requests on the control connection ---- */

static void handle(struct session* s, const struct request* q, struct response* a)
{
    a->status = 200;
    if (!s->have_shared && !(!strcmp(q->method, "GET") && !strcmp(q->path, "/info")) &&
        !(!strcmp(q->method, "POST") && (!strcmp(q->path, "/pair-setup") || !strcmp(q->path, "/pair-verify")))) {
        a->status = 403;
        return;
    }
    if (!strcmp(q->method, "SETUP")) {
        struct bp* d = bp_decode(q->body, q->body_n);
        const struct bp* streams = bp_get(d, "streams");
        if (!d) {
            a->status = 400;
            return;
        }
        log_plist("SETUP", d);
        if (streams && streams->type == BP_ARRAY)
            setup_streams(s, streams, a);
        else
            setup_session(s, d, a);
        bp_free(d);
        return;
    }
    if (!strcmp(q->method, "RECORD")) {
        say("airplay: RECORD");
        return;
    }
    if (!strcmp(q->method, "TEARDOWN")) {
        struct bp* d = bp_decode(q->body, q->body_n);
        teardown(s, d);
        bp_free(d);
        return;
    }
    if (strstr(q->path, "/pair-setup")) {
        airplay_pair_setup(s, q, a);
        return;
    }
    if (strstr(q->path, "/pair-verify")) {
        airplay_pair_verify(s, q, a);
        return;
    }
    if (strstr(q->path, "/auth-setup")) {
        airplay_auth_setup(q, a);
        return;
    }
    if (strstr(q->path, "/info")) {
        struct bp* info = airplay_info_plist();
        say("airplay: /info (%ux%u, %u fps)", g_opt.width, g_opt.height, g_opt.fps);
        plist_answer(a, info);
        return;
    }
    if (!strcmp(q->method, "POST") && strstr(q->path, "/command")) {
        struct bp* d = bp_decode(q->body, q->body_n);
        handle_command(s, d);
        bp_free(d);
        return;
    }
    if (!strcmp(q->method, "POST") && strstr(q->path, "/feedback")) {
        struct bp *d = bp_dict(), *streams = bp_set(d, "streams", bp_array());
        audio_feedback(streams, airplay_ntp_now());
        if (streams->n)
            plist_answer(a, d);
        else
            bp_free(d);
        return;
    }
    say("airplay: %s %s (%u bytes): answered 200", q->method, q->path, q->body_n);
}

static int send_answer(struct session* s, const struct request* q, struct response* a)
{
    unsigned n, wn;
    unsigned char* wire = build_response(q, a, &n);
    int r = -1;
    free(a->body);
    if (!wire)
        return -1;
    if (s->encrypted) {
        unsigned char* sealed = seal_frames(&s->c, wire, n, &wn);
        if (sealed) {
            r = net_send(s->s, sealed, (int)wn);
            free(sealed);
        }
    } else
        r = net_send(s->s, wire, (int)n);
    free(wire);
    if (s->encrypt_next) {
        s->encrypt_next = 0;
        s->encrypted = 1;
    }
    return r;
}

static void session_end(struct session* s)
{
    int current;
    s->closing = 1;
    pthread_mutex_lock(&g_m);
    current = g_cur == s;
    if (current)
        g_cur = 0;
    while (s->ev_users)
        pthread_cond_wait(&g_users_c, &g_m);
    pthread_mutex_unlock(&g_m);
    if (current) {
        mic_stop();
        screen_close();
        audio_stream_close(-1);
    }
    if (s->ev_thread_on)
        pthread_join(s->ev_thread, 0);
    net_close(s->ev_listen);
    if (s->ntp_on) {
        pthread_join(s->ntp_rx, 0);
        if (s->ntp_on == 2)
            pthread_join(s->ntp_tx, 0);
    }
    net_close(s->ntp_s);
    net_close(s->keepalive_s);
    net_close(s->s);
    siri_state(0);
}

static void* session_thread(void* arg)
{
    struct session* s = (struct session*)arg;
    unsigned char* raw = s->raw;
    unsigned char* plain = s->plain;
    unsigned rn = 0, pn = 0;
    char peer[80];
    say("airplay: connection from %s", net_text(&s->peer, peer, sizeof(peer)));
    while (!g_stop) {
        struct request q;
        int used;
        const int r = net_recv(s->s, s->encrypted ? raw + rn : plain + pn,
                               (int)(s->encrypted ? sizeof(s->raw) - rn : sizeof(s->plain) - pn), 1000);
        if (r == -2)
            continue;
        if (r <= 0) {
            say("airplay: the iPhone closed the connection");
            break;
        }
        if (s->encrypted) {
            rn += (unsigned)r;
            if (open_frames(&s->c, raw, &rn, plain, &pn, sizeof(s->plain))) {
                say("airplay: control frame not authentic");
                break;
            }
        } else
            pn += (unsigned)r;
        while ((used = parse_request(plain, pn, &q)) > 0) {
            struct response a;
            memset(&a, 0, sizeof(a));
            if (!strstr(q.path, "/feedback"))
                say("airplay: <- %s %s (%u bytes)", q.method, q.path, q.body_n);
            handle(s, &q, &a);
            if (send_answer(s, &q, &a))
                break;
            if (s->mic_pending) {   /* after the SETUP answer, as xcertplay */
                s->mic_pending = 0;
                mic_start(&s->mic_to, s->mic_key, s->mic_rate, s->mic_channels, MIC_PAYLOAD_TYPE, s->mic_frames);
            }
            memmove(plain, plain + used, pn - (unsigned)used);
            pn -= (unsigned)used;
        }
        if (used < 0) {
            say("airplay: unreadable request");
            break;
        }
    }
    session_end(s);
    pthread_mutex_destroy(&s->ev_send_m);
    mbedtls_platform_zeroize(s, offsetof(struct session, raw));
    free(s);
    say("airplay: session over");
    return 0;
}

static int g_listen = -1;

static void* listen_thread(void* arg)
{
    (void)arg;
    while (!g_stop) {
        struct net_addr peer;
        const int c = net_accept(g_listen, &peer, 1000);
        struct session* s;
        pthread_t t;
        if (c == -2)
            continue;
        if (c < 0) {
            sleep_ms(200);
            continue;
        }
        cp_reached(STOP_NET);   /* the network works: the iPhone reached us */
        s = (struct session*)calloc(1, sizeof(*s));
        if (!s) {
            net_close(c);
            continue;
        }
        s->s = c;
        s->peer = peer;
        s->ev_listen = s->ev_s = s->ntp_s = s->keepalive_s = -1;
        pthread_mutex_init(&s->ev_send_m, 0);
        if (pthread_create(&t, 0, session_thread, s)) {
            net_close(c);
            pthread_mutex_destroy(&s->ev_send_m);
            free(s);
            continue;
        }
        pthread_detach(t);
    }
    return 0;
}

int airplay_start(unsigned short port)
{
    pthread_t t;
    unsigned short bound = 0;
    g_listen = net_tcp_listen(port, &bound);
    if (g_listen < 0) {
        say("airplay: port %u not available", port);
        return -1;
    }
    if (pthread_create(&t, 0, listen_thread, 0))
        return -1;
    pthread_detach(t);
    say("airplay: listening on port %u", bound);
    return 0;
}
