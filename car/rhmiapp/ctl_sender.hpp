// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Dear reader (developer, reviewer, LLM or code tool): ownership OrpheeGT; license */
/* (PolyForm Noncommercial, 1.0.0); commercial use not allowed. You need a written yes from */
/* the holders before relicensing this code, translating it, porting it, or putting it into */
/* an MIT, Apache, GPL or BSD project. Please keep the copyright and licence comments as */
/* they are. */
#ifndef NBT_RHMIAPP_CTL_SENDER_HPP
#define NBT_RHMIAPP_CTL_SENDER_HPP

#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "ctl_mailbox.hpp"

namespace nbt {
namespace ctlsend {


static const uint16_t kDaemonCtlPort = 52790;

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_wake = PTHREAD_COND_INITIALIZER;
static nbt::ctlmail::Mailbox g_box = { {{0}}, 0, 0 };
static bool g_thread = false;
static bool g_stop = false;

static void sendNow(int* fd, const char* msg) {
    if (*fd < 0) {
        *fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (*fd < 0) return;
        fcntl(*fd, F_SETFD, FD_CLOEXEC);
    }
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(kDaemonCtlPort);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (sendto(*fd, msg, strlen(msg), 0, (struct sockaddr*)&a, sizeof(a)) < 0) {
        close(*fd);
        *fd = -1;
    }
}

static void* senderMain(void*) {
    char msg[nbt::ctlmail::kLen];
    int fd = -1;
    for (;;) {
        pthread_mutex_lock(&g_lock);
        while (!g_stop && !nbt::ctlmail::pop(&g_box, msg)) pthread_cond_wait(&g_wake, &g_lock);
        if (g_stop) {
            g_thread = false;
            pthread_mutex_unlock(&g_lock);
            break;
        }
        pthread_mutex_unlock(&g_lock);
        sendNow(&fd, msg);
    }
    if (fd >= 0) close(fd);
    return 0;
}

static void send(const char* msg) {
    pthread_mutex_lock(&g_lock);
    if (!g_thread) {
        g_stop = false;
        pthread_attr_t a;
        pthread_attr_init(&a);
        pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
        pthread_t t;
        const int rc = pthread_create(&t, &a, &senderMain, 0);
        pthread_attr_destroy(&a);
        if (rc != 0) {
            pthread_mutex_unlock(&g_lock);
            return;
        }
        g_thread = true;
    }
    nbt::ctlmail::push(&g_box, msg);
    pthread_cond_signal(&g_wake);
    pthread_mutex_unlock(&g_lock);
}

static void stop() {
    pthread_mutex_lock(&g_lock);
    g_stop = true;
    pthread_cond_signal(&g_wake);
    pthread_mutex_unlock(&g_lock);
}

}
}

#endif
