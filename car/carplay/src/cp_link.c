/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Modified by OrpheeGT, November 2026.
 */
#include <errno.h>
#include <pthread.h>
#include <string.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <unistd.h>
#include "cp.h"
#include "cp_link.h"

static int g_fd = -1;
static pthread_mutex_t g_send_m = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_broken;

static int write_all(const struct iovec* v, int n)
{
    struct iovec iov[3];
    int i;
    if (n > 3)
        return -1;
    for (i = 0; i < n; ++i)
        iov[i] = v[i];
    i = 0;
    while (i < n) {
        const ssize_t w = writev(g_fd, iov + i, n - i);
        size_t left;
        if (w < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        left = (size_t)w;
        while (i < n && left >= iov[i].iov_len) {
            left -= iov[i].iov_len;
            ++i;
        }
        if (i < n) {
            iov[i].iov_base = (char*)iov[i].iov_base + left;
            iov[i].iov_len -= left;
        }
    }
    return 0;
}

int link_send2(unsigned type, unsigned arg, const void* a, unsigned an, const void* b, unsigned bn)
{
    unsigned char h[CP_LINK_HEADER];
    struct iovec v[3];
    int r;
    if (g_fd < 0 || g_broken)
        return -1;
    if (an + bn > CP_LINK_MAX) {
        return -1;
    }
    cp_link_header(h, an + bn, type, arg);
    v[0].iov_base = h;
    v[0].iov_len = sizeof(h);
    v[1].iov_base = (void*)a;
    v[1].iov_len = an;
    v[2].iov_base = (void*)b;
    v[2].iov_len = bn;
    pthread_mutex_lock(&g_send_m);
    r = write_all(v, bn ? 3 : an ? 2 : 1);
    pthread_mutex_unlock(&g_send_m);
    if (r) {
        if (!g_broken)
            ;
        g_broken = 1;
        g_stop = 1;
    }
    return r;
}

int link_send(unsigned type, unsigned arg, const void* data, unsigned n)
{
    return link_send2(type, arg, data, n, 0, 0);
}

void link_state(unsigned state, const char* text)
{
    link_send(CP_STATE, state, text, text ? (unsigned)strlen(text) : 0);
}

static int read_all(unsigned char* b, unsigned n)
{
    while (n) {
        const ssize_t r = read(g_fd, b, n);
        if (r < 0 && errno == EINTR)
            continue;
        if (r <= 0)
            return -1;
        b += r;
        n -= (unsigned)r;
    }
    return 0;
}

static int skip(unsigned type, unsigned n, unsigned char* buf, unsigned size)
{
    while (n) {
        const unsigned k = n < size ? n : size;
        if (read_all(buf, k))
            return -1;
        n -= k;
    }
    return 0;
}

static void* reader(void* arg)
{
    static unsigned char body[65536];
    (void)arg;
    while (!g_stop) {
        unsigned char h[CP_LINK_HEADER];
        unsigned len, type, a;
        if (read_all(h, sizeof(h)) || cp_link_parse(h, &len, &type, &a) ||
            (len > sizeof(body) ? skip(type, len, body, sizeof(body)) : read_all(body, len))) {
            if (!g_stop)
                ;
            break;
        }
        if (len > sizeof(body))
            continue;
        switch (type) {
        case CP_KNOB:
            if (len >= 4)
                input_knob((int)cp_link_get32(body));
            break;
        case CP_KEY:
            if (len >= 4)
                input_key(cp_link_get16(body), cp_link_get16(body + 2) != 0);
            break;
        case CP_MIC_PCM:
            mic_feed((const short*)body, len / 2, a ? a : CP_MIC_RATE);
            break;
        case CP_KEY_FRAME:
            airplay_key_frame();
            break;
        default:
            break;
        }
    }
    g_broken = 1;
    g_stop = 1;
    return 0;
}

int link_start(int fd)
{
    pthread_t t;
    unsigned char v[4];
    g_fd = fd;
    cp_link_put32(v, CP_LINK_VERSION);
    if (link_send(CP_HELLO, 0, v, 4))
        return -1;
    if (pthread_create(&t, 0, reader, 0))
        return -1;
    pthread_detach(t);
    return 0;
}
