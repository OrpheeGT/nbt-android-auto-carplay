/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <unistd.h>
#include "cp.h"

enum {
    KEY_HOME = 3,
    KEY_BACK = 4,
    KEY_UP = 19,
    KEY_DOWN = 20,
    KEY_LEFT = 21,
    KEY_RIGHT = 22,
    KEY_CENTER = 23,
    KEY_HEADSETHOOK = 79,
    KEY_VOICE = 84,
    KEY_PLAY_PAUSE = 85,
    KEY_NEXT = 87,
    KEY_PREVIOUS = 88,
    KEY_PLAY = 126,
    KEY_PAUSE = 127
};

enum { MEDIA_PLAY = 1, MEDIA_PAUSE = 2, MEDIA_PLAY_PAUSE = 3, MEDIA_NEXT = 4, MEDIA_PREVIOUS = 5 };

enum { PHONE_HOOK_SWITCH = 1, PHONE_DROP = 3 };

static int g_select, g_back, g_home;

static void knob(int x, int y, int wheel)
{
    unsigned char r[4];
    r[0] = (unsigned char)((g_select ? 1 : 0) | (g_home ? 2 : 0) | (g_back ? 4 : 0));
    r[1] = (unsigned char)(signed char)x;
    r[2] = (unsigned char)(signed char)y;
    r[3] = (unsigned char)(signed char)wheel;
    airplay_hid(HID_KNOB, r, 4);
}

volatile int g_call_status;

static void phone(unsigned code)
{
    unsigned char r = (unsigned char)code;
    airplay_hid(HID_PHONE, &r, 1);
    r = 0;
    airplay_hid(HID_PHONE, &r, 1);
}

static void media(unsigned code)
{
    unsigned char r = (unsigned char)code;
    airplay_hid(HID_MEDIA, &r, 1);
    usleep(80000);
    r = 0;
    airplay_hid(HID_MEDIA, &r, 1);
}

void input_knob(int delta)
{
    if (!airplay_connected())
        return;
    if (g_opt.knob_invert)
        delta = -delta;
    while (delta) {
        const int step = delta > 127 ? 127 : delta < -127 ? -127 : delta;
        knob(0, 0, step);
        delta -= step;
    }
    knob(0, 0, 0);
}

void input_key(unsigned code, int value)
{
    if (!airplay_connected())
        return;
    switch (code) {
    case KEY_UP:
    case KEY_DOWN:
    case KEY_LEFT:
    case KEY_RIGHT:
        if (value) {
            knob(code == KEY_LEFT ? -1 : code == KEY_RIGHT ? 1 : 0, code == KEY_UP ? -1 : code == KEY_DOWN ? 1 : 0, 0);
            knob(0, 0, 0);
        }
        break;
    case KEY_CENTER:
        g_select = value != 0;
        knob(0, 0, 0);
        break;
    case KEY_BACK:
        g_back = value != 0;
        knob(0, 0, 0);
        break;
    case KEY_HOME:
        g_home = value != 0;
        knob(0, 0, 0);
        break;
    case KEY_PLAY_PAUSE:
        if (value && !iap2_media_key(iap2_play_state() == 1 ? IAP2_MEDIA_PAUSE : IAP2_MEDIA_PLAY))
            media(MEDIA_PLAY_PAUSE);
        break;
    case KEY_PLAY:
        if (value && !iap2_media_key(IAP2_MEDIA_PLAY))
            media(MEDIA_PLAY);
        break;
    case KEY_PAUSE:
        if (value && !iap2_media_key(IAP2_MEDIA_PAUSE))
            media(MEDIA_PAUSE);
        break;
    case KEY_NEXT:
        if (value && !iap2_media_key(IAP2_MEDIA_NEXT))
            media(MEDIA_NEXT);
        break;
    case KEY_PREVIOUS:
        if (value && !iap2_media_key(IAP2_MEDIA_PREVIOUS))
            media(MEDIA_PREVIOUS);
        break;
    case KEY_VOICE:
        if (value)
            airplay_siri();
        break;
    case KEY_HEADSETHOOK:
        if (value) {
            const int st = g_call_status;
            if (st == CALL_RINGING || st == CALL_HELD) {
                say("input: phone button, call %d: hook switch", st);
                phone(PHONE_HOOK_SWITCH);
            } else if (st == CALL_SENDING || st == CALL_CONNECTING || st == CALL_ACTIVE) {
                say("input: phone button, call %d: drop", st);
                phone(PHONE_DROP);
            } else
                say("input: phone button, no call");
        }
        break;
    default:
        break;
    }
}
