/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Modified by OrpheeGT, November 2026.
 */
#ifndef NBT_CARPLAY_CP_CLOCK_H
#define NBT_CARPLAY_CP_CLOCK_H

#include <pthread.h>
#include <time.h>

void cond_init_mono(pthread_cond_t* c);
void deadline_mono(struct timespec* t, unsigned ms);

#endif
