/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 the NBT-AAD CarPlay authors
 */
#ifndef CP_LINK_H
#define CP_LINK_H

#define CP_LINK_FD 3
#define CP_LINK_VERSION 1u
#define CP_LINK_HEADER 8u
#define CP_LINK_MAX (2u * 1024u * 1024u)
#define CP_MIC_RATE 16000u

enum cp_link_type {
    CP_HELLO = 1,
    CP_STATE = 2,
    CP_VIDEO_CONFIG = 3,
    CP_VIDEO_AU = 4,
    CP_AUDIO_START = 5,
    CP_AUDIO_PCM = 6,
    CP_AUDIO_STOP = 7,
    CP_MIC_START = 8,
    CP_MIC_STOP = 9,
    CP_MEDIA = 10,
    CP_CALL = 11,
    CP_TITLE = 12,
    CP_KNOB = 32,
    CP_KEY = 33,
    CP_MIC_PCM = 34,
    CP_KEY_FRAME = 35
};

enum cp_link_state {
    CP_ST_USB = 1,
    CP_ST_TRUST = 2,
    CP_ST_PAIRED = 3,
    CP_ST_AUTH = 4,
    CP_ST_AIRPLAY = 5,
    CP_ST_STREAMING = 6,
    CP_ST_SIRI_ON = 7,
    CP_ST_SIRI_OFF = 8,
    CP_ST_HELD = 9,
    CP_ST_REQUEST_UI = 10,
    CP_ST_BT_OFF = 11
};

enum cp_link_call {
    CP_CALL_DISCONNECTED = 0,
    CP_CALL_SENDING = 1,
    CP_CALL_RINGING = 2,
    CP_CALL_CONNECTING = 3,
    CP_CALL_ACTIVE = 4,
    CP_CALL_HELD = 5,
    CP_CALL_DISCONNECTING = 6
};

enum cp_link_audio {
    CP_AUDIO_MEDIA = 0,
    CP_AUDIO_ALT = 1,
    CP_AUDIO_MAIN = 2
};

static inline void cp_link_put16(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
}

static inline void cp_link_put32(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
    p[2] = (unsigned char)(v >> 16);
    p[3] = (unsigned char)(v >> 24);
}

static inline unsigned cp_link_get16(const unsigned char* p)
{
    return (unsigned)p[0] | (unsigned)p[1] << 8;
}

static inline unsigned cp_link_get32(const unsigned char* p)
{
    return (unsigned)p[0] | (unsigned)p[1] << 8 | (unsigned)p[2] << 16 | (unsigned)p[3] << 24;
}

static inline void cp_link_header(unsigned char h[CP_LINK_HEADER], unsigned len, unsigned type, unsigned arg)
{
    cp_link_put32(h, len);
    cp_link_put16(h + 4, type);
    cp_link_put16(h + 6, arg);
}

static inline int cp_link_parse(const unsigned char h[CP_LINK_HEADER], unsigned* len, unsigned* type, unsigned* arg)
{
    *len = cp_link_get32(h);
    *type = cp_link_get16(h + 4);
    *arg = cp_link_get16(h + 6);
    return *len <= CP_LINK_MAX ? 0 : -1;
}

#endif
