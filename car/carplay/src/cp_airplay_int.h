/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#ifndef NBT_CARPLAY_AIRPLAY_INT_H
#define NBT_CARPLAY_AIRPLAY_INT_H

#include <pthread.h>
#include "cp.h"
#include "cp_crypto.h"

#define MAIN_UUID "e5f7a68d-7b0f-4305-984b-974f677a150b"
#define PLIST "application/x-apple-binary-plist"

/* ---- one session (the control connection) ---- */

struct cipher {
    unsigned char key_read[32], key_write[32];
    unsigned long long n_read, n_write;
};

struct session {
    int s;
    struct net_addr peer;
    /* pair-setup */
    struct srp srp;
    int srp_ready;
    unsigned char K[64];
    int have_K;
    /* pair-verify */
    unsigned char eph_secret[32], eph_public[32], peer_eph[32], shared[32], verify_key[32];
    int have_shared;
    /* control encryption */
    int encrypted, encrypt_next;
    struct cipher c;
    int ev_listen, ev_s;
    struct cipher ev;
    unsigned ev_cseq;
    pthread_mutex_t ev_send_m;
    int ev_users;
    pthread_t ev_thread;
    int ev_thread_on;
    /* timing */
    int ntp_s;
    unsigned short ntp_peer_port;
    pthread_t ntp_rx, ntp_tx;
    int ntp_on;
    /* streams */
    int screen, audio[3], mic_pending;
    struct net_addr mic_to;
    unsigned char mic_key[32];
    int mic_rate, mic_channels, mic_frames;
    int keepalive_s;
    unsigned char raw[1 << 17], plain[1 << 18];         /* control connection: received, decrypted */
    unsigned char ev_raw[1 << 16], ev_plain[1 << 16];   /* event connection */
    volatile int closing;
};

struct request {
    char method[16], path[128], protocol[16];
    unsigned cseq;
    int has_cseq;
    const unsigned char* body;
    unsigned body_n;
};

struct response {
    int status;
    const char* type;
    unsigned char* body;   /* malloc'ed or 0 */
    unsigned body_n;
};

struct bp;

void airplay_make_current(struct session* s);

void airplay_pair_setup(struct session* s, const struct request* q, struct response* a);
void airplay_pair_verify(struct session* s, const struct request* q, struct response* a);
void airplay_auth_setup(const struct request* q, struct response* a);

struct bp* airplay_info_plist(void);

unsigned long long airplay_ntp_now(void);
void* airplay_timing_rx(void* arg);
void* airplay_timing_tx(void* arg);

#endif
