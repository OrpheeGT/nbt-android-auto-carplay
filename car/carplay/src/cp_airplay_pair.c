/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cp.h"
#include "cp_crypto.h"
#include "cp_airplay_int.h"

/* ---- our identity (persistent: state file airplay-identity) and the iPhones paired with us (airplay-pairings) ---- */

static unsigned char g_seed[32], g_secret[64], g_public[32];
static char g_pairing_id[40], g_public_hex[65];

int airplay_identity(void)
{
    char b[256], hex[65];
    const int n = state_read("airplay-identity", b, sizeof(b) - 1);
    if (n > 0) {
        b[n] = 0;
        if (sscanf(b, "seed=%64s\nid=%39s", hex, g_pairing_id) == 2 && strlen(hex) == 64 &&
            !hex_decode(hex, g_seed, 32))
            goto keys;
    }
    cp_random(g_seed, 32);
    uuid4(g_pairing_id);
    tohex(hex, g_seed, 32);
    snprintf(b, sizeof(b), "seed=%s\nid=%s\n", hex, g_pairing_id);
    if (state_write("airplay-identity", b, (unsigned)strlen(b)))
        ;
    else
        say("airplay: new identity %s", g_pairing_id);
keys:
    ed25519_keys(g_seed, g_secret, g_public);
    tohex(g_public_hex, g_public, 32);
    say("airplay: identity %s, key %.16s...", g_pairing_id, g_public_hex);
    return 0;
}

const char* airplay_public_hex(void)
{
    return g_public_hex;
}

#define MAX_PAIRINGS 16
static struct {
    char id[64];
    unsigned char key[32];
} g_pairings[MAX_PAIRINGS];
static unsigned g_npairings;
static int g_pairings_loaded;
static pthread_mutex_t g_pairings_lock = PTHREAD_MUTEX_INITIALIZER;

static void pairings_load(void)
{
    char b[4096], *line, *save = 0;
    const int n = state_read("airplay-pairings", b, sizeof(b) - 1);
    g_pairings_loaded = 1;
    if (n <= 0)
        return;
    b[n] = 0;
    for (line = strtok_r(b, "\n", &save); line && g_npairings < MAX_PAIRINGS; line = strtok_r(0, "\n", &save)) {
        char id[64], hex[65];
        if (sscanf(line, "%63s %64s", id, hex) != 2 || strlen(hex) != 64 ||
            hex_decode(hex, g_pairings[g_npairings].key, 32))
            continue;
        snprintf(g_pairings[g_npairings].id, sizeof(g_pairings[0].id), "%s", id);
        ++g_npairings;
    }
}

static int pairing_key(const char* id, unsigned char key[32])
{
    unsigned i;
    int r = -1;
    pthread_mutex_lock(&g_pairings_lock);
    if (!g_pairings_loaded)
        pairings_load();
    for (i = 0; i < g_npairings; ++i)
        if (!strcmp(g_pairings[i].id, id)) {
            memcpy(key, g_pairings[i].key, 32);
            r = 0;
            break;
        }
    pthread_mutex_unlock(&g_pairings_lock);
    return r;
}

static void pairing_save(const char* id, const unsigned char key[32])
{
    char b[4096], hex[65];
    unsigned i, at = 0, slot;
    int failed;
    pthread_mutex_lock(&g_pairings_lock);
    if (!g_pairings_loaded)
        pairings_load();
    for (slot = 0; slot < g_npairings && strcmp(g_pairings[slot].id, id); ++slot) {
    }
    if (slot == g_npairings) {
        if (g_npairings == MAX_PAIRINGS) {   /* the oldest goes */
            memmove(g_pairings, g_pairings + 1, sizeof(g_pairings[0]) * (MAX_PAIRINGS - 1));
            slot = MAX_PAIRINGS - 1;
        } else
            ++g_npairings;
    }
    snprintf(g_pairings[slot].id, sizeof(g_pairings[0].id), "%s", id);
    memcpy(g_pairings[slot].key, key, 32);
    for (i = 0; i < g_npairings; ++i) {
        tohex(hex, g_pairings[i].key, 32);
        at += (unsigned)snprintf(b + at, sizeof(b) - at, "%s %s\n", g_pairings[i].id, hex);
    }
    failed = state_write("airplay-pairings", b, at) != 0;
    pthread_mutex_unlock(&g_pairings_lock);
    if (failed)
        ;
}

/* ---- TLV8 ---- */

/* the value of a type (fragments of 255 bytes joined); its length, -1 = not there */
static int tlv_get(const unsigned char* b, unsigned n, unsigned type, unsigned char* out, unsigned size)
{
    unsigned at = 0, len = 0;
    int found = 0, last = -1;
    while (at + 2 <= n) {
        const unsigned t = b[at], l = b[at + 1];
        if (at + 2 + l > n)
            break;
        if (t == type) {
            if (!(found && last == (int)type))
                len = 0;   /* a new item of this type: the last one wins, as xcertplay */
            if (len + l > size)
                return -1;
            memcpy(out + len, b + at + 2, l);
            len += l;
            found = 1;
        }
        last = (int)t;
        at += 2 + l;
    }
    return found ? (int)len : -1;
}

static void tlv_put(unsigned char* b, unsigned* at, unsigned type, const unsigned char* v, unsigned n)
{
    unsigned off = 0;
    do {
        const unsigned k = n - off > 255 ? 255 : n - off;
        b[(*at)++] = (unsigned char)type;
        b[(*at)++] = (unsigned char)k;
        memcpy(b + *at, v + off, k);
        *at += k;
        off += k;
    } while (off < n);
}

static void tlv_byte(unsigned char* b, unsigned* at, unsigned type, unsigned v)
{
    const unsigned char x = (unsigned char)v;
    tlv_put(b, at, type, &x, 1);
}

enum { T_METHOD = 0, T_ID = 1, T_SALT = 2, T_KEY = 3, T_PROOF = 4, T_DATA = 5, T_STATE = 6, T_ERROR = 7, T_SIG = 10 };

/* ---- pairing ---- */

static void tlv_error(struct response* a, unsigned state)
{
    unsigned at = 0;
    a->body = (unsigned char*)malloc(6);
    if (!a->body) {
        a->status = 500;
        return;
    }
    tlv_byte(a->body, &at, T_STATE, state);
    tlv_byte(a->body, &at, T_ERROR, 2);
    a->body_n = at;
    a->type = "application/pairing+tlv8";
}

static void tlv_answer(struct response* a, const unsigned char* out, unsigned at)
{
    a->body = (unsigned char*)malloc(at);
    if (!a->body) {
        a->status = 500;
        return;
    }
    memcpy(a->body, out, at);
    a->body_n = at;
}

/* M1 -> M2: salt and B */
static int setup_m1(struct session* s, struct response* a, unsigned char* out, unsigned* at)
{
    const long long t0 = ms_now();
    static long long last_m1;
    if (last_m1 && t0 - last_m1 < 2000) {
        tlv_error(a, 2);
        return -1;
    }
    last_m1 = t0;
    if (srp_start(&s->srp, "Pair-Setup", "3939")) {
        tlv_error(a, 2);
        return -1;
    }
    s->srp_ready = 1;
    say("airplay: pair-setup M1 -> M2 (SRP in %lld ms)", ms_now() - t0);
    tlv_byte(out, at, T_STATE, 2);
    tlv_put(out, at, T_KEY, s->srp.B, sizeof(s->srp.B));
    tlv_put(out, at, T_SALT, s->srp.salt, sizeof(s->srp.salt));
    return 0;
}

/* M3 -> M4: the proofs */
static int setup_m3(struct session* s, const struct request* q, struct response* a, unsigned char* out, unsigned* at)
{
    unsigned char A[400], proof[64], M2[64];
    const int an = tlv_get(q->body, q->body_n, T_KEY, A, sizeof(A));
    const int pn = tlv_get(q->body, q->body_n, T_PROOF, proof, sizeof(proof));
    if (!s->srp_ready || an <= 0 || pn != 64 || srp_verify(&s->srp, A, (unsigned)an, proof, (unsigned)pn, s->K, M2)) {
        say("airplay: pair-setup M3: wrong proof");
        tlv_error(a, 4);
        return -1;
    }
    s->have_K = 1;
    say("airplay: pair-setup M3 -> M4");
    tlv_byte(out, at, T_STATE, 4);
    tlv_put(out, at, T_PROOF, M2, 64);
    return 0;
}

static int setup_m5(struct session* s, const struct request* q, struct response* a, unsigned char* out, unsigned* at)
{
    unsigned char data[1024], plain[1024], sub[512];
    unsigned char key[32], nonce[12], sign_key[32], ltpk[32], sig[64], msg[200];
    char id[64];
    int idn, k;
    unsigned m, sn = 0;
    k = tlv_get(q->body, q->body_n, T_DATA, data, sizeof(data));
    if (!s->have_K || k < 16) {
        tlv_error(a, 6);
        return -1;
    }
    hkdf512(s->K, 64, "Pair-Setup-Encrypt-Salt", "Pair-Setup-Encrypt-Info", key, 32);
    nonce_label(nonce, "PS-Msg05");
    if (aead_open(key, nonce, 0, 0, data, (unsigned)k, plain)) {
        say("airplay: pair-setup M5 not authentic");
        tlv_error(a, 6);
        return -1;
    }
    m = (unsigned)k - 16;
    idn = tlv_get(plain, m, T_ID, (unsigned char*)id, sizeof(id) - 1);
    if (idn <= 0 || tlv_get(plain, m, T_KEY, ltpk, 32) != 32 || tlv_get(plain, m, T_SIG, sig, 64) != 64) {
        tlv_error(a, 6);
        return -1;
    }
    id[idn] = 0;
    hkdf512(s->K, 64, "Pair-Setup-Controller-Sign-Salt", "Pair-Setup-Controller-Sign-Info", sign_key, 32);
    memcpy(msg, sign_key, 32);
    memcpy(msg + 32, id, (unsigned)idn);
    memcpy(msg + 32 + idn, ltpk, 32);
    if (ed25519_verify(sig, ltpk, msg, 64 + (unsigned)idn)) {
        say("airplay: pair-setup M5: the iPhone's signature is wrong");
        tlv_error(a, 6);
        return -1;
    }
    pairing_save(id, ltpk);
    say("airplay: pair-setup M5: iPhone %s paired", id);
    hkdf512(s->K, 64, "Pair-Setup-Accessory-Sign-Salt", "Pair-Setup-Accessory-Sign-Info", sign_key, 32);
    memcpy(msg, sign_key, 32);
    memcpy(msg + 32, g_pairing_id, strlen(g_pairing_id));
    memcpy(msg + 32 + strlen(g_pairing_id), g_public, 32);
    ed25519_sign(sig, g_secret, msg, 64 + (unsigned)strlen(g_pairing_id));
    tlv_put(sub, &sn, T_ID, (const unsigned char*)g_pairing_id, (unsigned)strlen(g_pairing_id));
    tlv_put(sub, &sn, T_KEY, g_public, 32);
    tlv_put(sub, &sn, T_SIG, sig, 64);
    nonce_label(nonce, "PS-Msg06");
    aead_seal(key, nonce, 0, 0, sub, sn, data);
    tlv_byte(out, at, T_STATE, 6);
    tlv_put(out, at, T_DATA, data, sn + 16);
    return 0;
}

void airplay_pair_setup(struct session* s, const struct request* q, struct response* a)
{
    unsigned char st[1], out[1100];
    unsigned at = 0;
    int r;
    if (tlv_get(q->body, q->body_n, T_STATE, st, 1) != 1) {
        tlv_error(a, 0);
        return;
    }
    a->type = "application/pairing+tlv8";
    if (st[0] == 1)
        r = setup_m1(s, a, out, &at);
    else if (st[0] == 3)
        r = setup_m3(s, q, a, out, &at);
    else if (st[0] == 5)
        r = setup_m5(s, q, a, out, &at);
    else {
        tlv_error(a, st[0] + 1u);
        return;
    }
    if (!r)
        tlv_answer(a, out, at);
}

static int verify_m1(struct session* s, const struct request* q, struct response* a, unsigned char* out, unsigned* at)
{
    unsigned char data[300], sub[sizeof(data)], nonce[12], sig[64], msg[200];
    const unsigned idn = (unsigned)strlen(g_pairing_id);
    unsigned sn = 0;
    if (tlv_get(q->body, q->body_n, T_KEY, s->peer_eph, 32) != 32) {
        tlv_error(a, 2);
        return -1;
    }
    x25519_keys(s->eph_secret, s->eph_public);
    x25519_shared(s->shared, s->eph_secret, s->peer_eph);
    s->have_shared = 0;
    hkdf512(s->shared, 32, "Pair-Verify-Encrypt-Salt", "Pair-Verify-Encrypt-Info", s->verify_key, 32);
    memcpy(msg, s->eph_public, 32);
    memcpy(msg + 32, g_pairing_id, idn);
    memcpy(msg + 32 + idn, s->peer_eph, 32);
    ed25519_sign(sig, g_secret, msg, 64 + idn);
    tlv_put(sub, &sn, T_ID, (const unsigned char*)g_pairing_id, idn);
    tlv_put(sub, &sn, T_SIG, sig, 64);
    nonce_label(nonce, "PV-Msg02");
    aead_seal(s->verify_key, nonce, 0, 0, sub, sn, data);
    tlv_byte(out, at, T_STATE, 2);
    tlv_put(out, at, T_KEY, s->eph_public, 32);
    tlv_put(out, at, T_DATA, data, sn + 16);
    say("airplay: pair-verify M1 -> M2");
    return 0;
}

/* M3 -> M4: the iPhone proves it is the paired one; control keys */
static int verify_m3(struct session* s, const struct request* q, struct response* a, unsigned char* out, unsigned* at)
{
    unsigned char data[300], sub[sizeof(data)], nonce[12], sig[64], msg[200], ltpk[32];
    char id[64];
    int idn;
    const int k = tlv_get(q->body, q->body_n, T_DATA, data, sizeof(data));
    nonce_label(nonce, "PV-Msg03");
    if (k < 16 || aead_open(s->verify_key, nonce, 0, 0, data, (unsigned)k, sub)) {
        say("airplay: pair-verify M3 not authentic");
        tlv_error(a, 4);
        return -1;
    }
    idn = tlv_get(sub, (unsigned)k - 16, T_ID, (unsigned char*)id, sizeof(id) - 1);
    if (idn <= 0 || tlv_get(sub, (unsigned)k - 16, T_SIG, sig, 64) != 64) {
        tlv_error(a, 4);
        return -1;
    }
    id[idn] = 0;
    if (pairing_key(id, ltpk)) {
        say("airplay: pair-verify: iPhone %s is not paired with us (it pairs again)", id);
        tlv_error(a, 4);
        return -1;
    }
    memcpy(msg, s->peer_eph, 32);
    memcpy(msg + 32, id, (unsigned)idn);
    memcpy(msg + 32 + idn, s->eph_public, 32);
    if (ed25519_verify(sig, ltpk, msg, 64 + (unsigned)idn)) {
        say("airplay: pair-verify: the iPhone's signature is wrong");
        tlv_error(a, 4);
        return -1;
    }
    hkdf512(s->shared, 32, "Control-Salt", "Control-Write-Encryption-Key", s->c.key_read, 32);
    hkdf512(s->shared, 32, "Control-Salt", "Control-Read-Encryption-Key", s->c.key_write, 32);
    s->c.n_read = s->c.n_write = 0;
    s->have_shared = 1;
    airplay_make_current(s);
    s->encrypt_next = 1;   /* after this answer */
    tlv_byte(out, at, T_STATE, 4);
    say("airplay: pair-verify done: iPhone %s, control connection encrypted from now on", id);
    return 0;
}

void airplay_pair_verify(struct session* s, const struct request* q, struct response* a)
{
    unsigned char st[1], out[600];
    unsigned at = 0;
    int r;
    if (tlv_get(q->body, q->body_n, T_STATE, st, 1) != 1) {
        tlv_error(a, 0);
        return;
    }
    a->type = "application/pairing+tlv8";
    if (st[0] == 1)
        r = verify_m1(s, q, a, out, &at);
    else if (st[0] == 3)
        r = verify_m3(s, q, a, out, &at);
    else {
        tlv_error(a, st[0] + 1u);
        return;
    }
    if (!r)
        tlv_answer(a, out, at);
}

/* MFi authentication: {1, the iPhone's X25519 key} -> our key, the chip's certificate, its signature of
 * SHA-1(our key | the iPhone's key) encrypted with AES-128-CTR (key and IV from the X25519 secret) */
void airplay_auth_setup(const struct request* q, struct response* a)
{
    unsigned char secret[32], pub[32], shared[32], h[20], key[20], iv[20], digest[32], sig[128], enc[128];
    const unsigned char* cert;
    unsigned certn, sl, dn, i, nz = 0;
    if (q->body_n != 33 || q->body[0] != 1 || acp_cert(&cert, &certn)) {
        say("airplay: auth-setup: %u bytes, or no chip", q->body_n);
        a->status = 400;
        return;
    }
    x25519_keys(secret, pub);
    x25519_shared(shared, secret, q->body + 1);
    for (i = 0; i < 32; ++i)
        nz |= shared[i];
    if (!nz) {
        a->status = 400;
        return;
    }
    sha1_of(key, (const unsigned char*)"AES-KEY", 7, shared, 32);
    sha1_of(iv, (const unsigned char*)"AES-IV", 6, shared, 32);
    if (acp_major() >= 3) {   /* 3.0 chips sign SHA-256 */
        sha256_of(digest, pub, 32, q->body + 1, 32);
        dn = 32;
    } else {
        sha1_of(h, pub, 32, q->body + 1, 32);
        memcpy(digest, h, 20);
        dn = 20;
    }
    if (acp_sign(digest, dn, sig, &sl)) {
        a->status = 500;
        return;
    }
    aes128_ctr(key, iv, sig, sl, enc);
    a->body = (unsigned char*)malloc(32 + 4 + certn + 4 + sl);
    if (!a->body) {
        a->status = 500;
        return;
    }
    memcpy(a->body, pub, 32);
    put32(a->body + 32, certn);
    memcpy(a->body + 36, cert, certn);
    put32(a->body + 36 + certn, sl);
    memcpy(a->body + 40 + certn, enc, sl);
    a->body_n = 40 + certn + sl;
    a->type = "application/octet-stream";
    say("airplay: auth-setup: chip certificate and signature sent");
}
