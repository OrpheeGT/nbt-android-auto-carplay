/* nbt_carplay: log, time, byte order, random numbers, small files.
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/entropy.h"
#include "cp.h"
#include "cp_clock.h"

static pthread_mutex_t g_log = PTHREAD_MUTEX_INITIALIZER;

void say(const char* fmt, ...)
{
    struct timespec ts;
    va_list ap;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    pthread_mutex_lock(&g_log);
    printf("%5ld.%03ld ", (long)ts.tv_sec % 100000, ts.tv_nsec / 1000000);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
    pthread_mutex_unlock(&g_log);
}

void hexdump(const char* what, const void* p, unsigned n)
{
    const unsigned char* b = (const unsigned char*)p;
    unsigned i;
    pthread_mutex_lock(&g_log);
    printf("      %s (%u bytes):", what, n);
    for (i = 0; i < n; ++i)
        printf("%s%02x", i % 32 ? " " : "\n        ", b[i]);
    putchar('\n');
    pthread_mutex_unlock(&g_log);
}

long long ms_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

void sleep_ms(unsigned ms)
{
    struct timespec t;
    t.tv_sec = ms / 1000;
    t.tv_nsec = (long)(ms % 1000) * 1000000L;
    while (nanosleep(&t, &t) && errno == EINTR) {
    }
}

void put16(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)(v >> 8);
    p[1] = (unsigned char)v;
}

void put32(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)(v >> 24);
    p[1] = (unsigned char)(v >> 16);
    p[2] = (unsigned char)(v >> 8);
    p[3] = (unsigned char)v;
}

unsigned get16(const unsigned char* p)
{
    return (unsigned)p[0] << 8 | p[1];
}

unsigned get32(const unsigned char* p)
{
    return (unsigned)p[0] << 24 | (unsigned)p[1] << 16 | (unsigned)p[2] << 8 | p[3];
}

void put16le(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
}

void put32le(unsigned char* p, unsigned v)
{
    put16le(p, v & 0xffff);
    put16le(p + 2, v >> 16);
}

void put64le(unsigned char* p, unsigned long long v)
{
    put32le(p, (unsigned)v);
    put32le(p + 4, (unsigned)(v >> 32));
}

unsigned get16le(const unsigned char* p)
{
    return (unsigned)p[1] << 8 | p[0];
}

unsigned get32le(const unsigned char* p)
{
    return get16le(p + 2) << 16 | get16le(p);
}

void tohex(char* out, const unsigned char* b, unsigned n)
{
    static const char d[] = "0123456789abcdef";
    unsigned i;
    for (i = 0; i < n; ++i) {
        out[2 * i] = d[b[i] >> 4];
        out[2 * i + 1] = d[b[i] & 15];
    }
    out[2 * n] = 0;
}

static int hex_digit(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

int hex_decode(const char* hex, unsigned char* out, unsigned n)
{
    unsigned i;
    for (i = 0; i < n; ++i) {
        const int hi = hex_digit(hex[2 * i]);
        const int lo = hi < 0 ? -1 : hex_digit(hex[2 * i + 1]);
        if (lo < 0)
            return -1;
        out[i] = (unsigned char)(hi << 4 | lo);
    }
    return 0;
}

void swap16_buf(unsigned char* b, unsigned n)
{
    unsigned i;
    for (i = 0; i + 1 < n; i += 2) {
        const unsigned char t = b[i];
        b[i] = b[i + 1];
        b[i + 1] = t;
    }
}

/* ---- random numbers: Mbed TLS CTR-DRBG, shared by every thread ---- */

static mbedtls_entropy_context g_entropy;
static mbedtls_ctr_drbg_context g_drbg;
static pthread_mutex_t g_rng = PTHREAD_MUTEX_INITIALIZER;

static const int k_lp16[LP16_TAPS] = {39,   54,    -44,   -138, 34,   323,   72,    -609,  -397, 957,  1133,
                                       -1296, -2819, 1544, 10175, 14712, 10175, 1544, -2819, -1296, 1133, 957,
                                       -397, -609,  72,   323,   34,    -138,  -44,   54,    39};

void lp16_reset(struct cp_lp16* f)
{
    memset(f, 0, sizeof(*f));
}

short lp16_step(struct cp_lp16* f, short x)
{
    long acc = 0;
    unsigned i, k;
    f->hist[f->pos] = x;
    for (i = 0, k = f->pos; i < LP16_TAPS; ++i, k = k ? k - 1 : LP16_TAPS - 1)
        acc += (long)k_lp16[i] * f->hist[k];
    f->pos = (f->pos + 1) % LP16_TAPS;
    acc = (acc + 16384) >> 15;
    return (short)(acc > 32767 ? 32767 : acc < -32768 ? -32768 : acc);
}

int cp_random_init(void)
{
    mbedtls_entropy_init(&g_entropy);
    mbedtls_ctr_drbg_init(&g_drbg);
    return mbedtls_ctr_drbg_seed(&g_drbg, mbedtls_entropy_func, &g_entropy, (const unsigned char*)"nbt-carplay", 11)
               ? -1
               : 0;
}

int cp_rng(void* ctx, unsigned char* out, size_t n)
{
    int r;
    (void)ctx;
    pthread_mutex_lock(&g_rng);
    r = 0;
    while (n && !r) {   /* the DRBG gives at most MBEDTLS_CTR_DRBG_MAX_REQUEST bytes per call */
        const size_t k = n > 1024 ? 1024 : n;
        r = mbedtls_ctr_drbg_random(&g_drbg, out, k);
        out += k;
        n -= k;
    }
    pthread_mutex_unlock(&g_rng);
    return r;
}

void cp_random(void* out, size_t n)
{
    if (cp_rng(0, (unsigned char*)out, n)) {
        say("random: the generator failed");
        abort();
    }
}

unsigned cp_rand32(void)
{
    unsigned v;
    cp_random(&v, sizeof(v));
    return v;
}

void uuid4(char* out)
{
    unsigned char r[16];
    cp_random(r, sizeof(r));
    r[6] = (unsigned char)((r[6] & 0x0f) | 0x40);
    r[8] = (unsigned char)((r[8] & 0x3f) | 0x80);
    sprintf(out, "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X", r[0], r[1], r[2], r[3], r[4],
            r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15]);
}

/* ---- files ---- */

int file_read(const char* path, void* buf, unsigned size)
{
    FILE* f = fopen(path, "rb");
    size_t n;
    if (!f)
        return -1;
    n = fread(buf, 1, size, f);
    fclose(f);
    return (int)n;
}

int file_write(const char* path, const void* data, unsigned n)
{
    char tmp[300];
    const unsigned char* p = (const unsigned char*)data;
    unsigned left = n;
    int fd, bad = 0;
    if ((unsigned)snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= sizeof(tmp))
        return -1;
    fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0)
        return -1;
    while (left && !bad) {
        ssize_t w = write(fd, p, left);
        if (w > 0) {
            p += w;
            left -= (unsigned)w;
        } else if (!(w < 0 && errno == EINTR)) {
            bad = 1;
        }
    }
    if (!bad && fsync(fd))
        bad = 1;
    if (close(fd))
        bad = 1;
    if (!bad && rename(tmp, path)) {
        unlink(path);
        if (rename(tmp, path))
            bad = 1;
    }
    if (bad)
        unlink(tmp);
    return bad ? -1 : 0;
}

static void state_path(char* out, unsigned size, const char* name)
{
    snprintf(out, size, "%s/%s", g_opt.state_dir, name);
}

int state_read(const char* name, void* buf, unsigned size)
{
    char p[300];
    state_path(p, sizeof(p), name);
    return file_read(p, buf, size);
}

int state_write(const char* name, const void* data, unsigned n)
{
    char p[300];
    mkdir(g_opt.state_dir, 0700);
    state_path(p, sizeof(p), name);
    if (file_write(p, data, n)) {
        say("state: %s could not be written", p);
        return -1;
    }
    chmod(p, 0600);
    return 0;
}

void cond_init_mono(pthread_cond_t* c)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(c, &a);
    pthread_condattr_destroy(&a);
}

void deadline_mono(struct timespec* t, unsigned ms)
{
    clock_gettime(CLOCK_MONOTONIC, t);
    t->tv_sec += ms / 1000;
    t->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        ++t->tv_sec;
    }
}
