/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 * Modified by OrpheeGT, November 2026.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "cp.h"
#include "cp_bplist.h"
#include "cp_airplay_int.h"

#define DEVICE_ID "02:00:00:00:00:02"
#define BT_ID "02:00:00:00:00:01"
#define FEATURES 0x615653aee2ULL

/* ---- /info ---- */

static struct bp* hid_device(unsigned uid, const char* name, const unsigned char* descriptor, unsigned n)
{
    struct bp* d = bp_dict();
    char id[16];
    snprintf(id, sizeof(id), "%x", uid);
    bp_set(d, "hidProductID", bp_int(1));
    bp_set(d, "hidVendorID", bp_int(2));
    bp_set(d, "hidCountryCode", bp_int(0));
    bp_set(d, "uuid", bp_str(id));
    bp_set(d, "name", bp_str(name));
    bp_set(d, "displayUUID", bp_str(MAIN_UUID));
    bp_set(d, "hidDescriptor", bp_data(descriptor, n));
    return d;
}

/* HID report descriptors as xcertplay's (AirPlayHid.kt): knob {buttons select / home / back, x, y, wheel}; media
 * (one byte: 1 play, 2 pause, 3 play/pause, 4 next, 5 previous, 6 ...); telephony (one byte) */
static const unsigned char KNOB_DESCRIPTOR[] = {
    0x05, 0x01, 0x09, 0x08, 0xa1, 0x01, 0x05, 0x09, 0x09, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81,
    0x02, 0x05, 0x0c, 0x0a, 0x23, 0x02, 0x0a, 0x24, 0x02, 0x95, 0x02, 0x81, 0x02, 0x95, 0x05, 0x81, 0x01, 0x05, 0x01,
    0x09, 0x01, 0xa1, 0x00, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02, 0xc0,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06, 0xc0};
static const unsigned char MEDIA_DESCRIPTOR[] = {
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x15, 0x00, 0x25, 0x06, 0x05, 0x0c, 0x0a, 0x00, 0x00, 0x0a, 0xb0, 0x00, 0x0a,
    0xb1, 0x00, 0x0a, 0xcd, 0x00, 0x0a, 0xb5, 0x00, 0x0a, 0xb6, 0x00, 0x0a, 0x9e, 0x02, 0x75, 0x08, 0x95, 0x01, 0x81,
    0x00, 0xc0};
static const unsigned char PHONE_DESCRIPTOR[] = {
    0x05, 0x0b, 0x09, 0x07, 0xa1, 0x01, 0x15, 0x00, 0x25, 0x11, 0x05, 0x0b, 0x09, 0x00, 0x09, 0x20, 0x09, 0x21,
    0x09, 0x26, 0x09, 0x2f, 0x09, 0xb0, 0x09, 0xb1, 0x09, 0xb2, 0x09, 0xb3, 0x09, 0xb4, 0x09, 0xb5, 0x09, 0xb6,
    0x09, 0xb7, 0x09, 0xb8, 0x09, 0xb9, 0x09, 0xba, 0x09, 0xbb, 0x05, 0x07, 0x09, 0x2a, 0x75, 0x08, 0x95, 0x01,
    0x81, 0x00, 0xc0};

static struct bp* resource(int id)
{
    struct bp* r = bp_dict();
    bp_set(r, "resourceID", bp_int(id));
    bp_set(r, "transferType", bp_int(1));
    bp_set(r, "transferPriority", bp_int(100));
    bp_set(r, "takeConstraint", bp_int(100));
    bp_set(r, "borrowConstraint", bp_int(100));
    bp_set(r, "unborrowConstraint", bp_int(100));
    return r;
}

static struct bp* app_state(int id, const char* key, long long v, int boolean)
{
    struct bp* a = bp_dict();
    bp_set(a, "appStateID", bp_int(id));
    bp_set(a, key, boolean ? bp_bool((int)v) : bp_int(v));
    return a;
}

static void latency(struct bp* list, int type, const char* audio_type)
{
    struct bp* e = bp_add(list, bp_dict());
    bp_set(e, "type", bp_int(type));
    if (audio_type)
        bp_set(e, "audioType", bp_str(audio_type));
    bp_set(e, "inputLatencyMicros", bp_int(0));
    bp_set(e, "outputLatencyMicros", bp_int(0));
}

static void format(struct bp* list, int type, const char* audio_type, unsigned long long out, unsigned long long in)
{
    struct bp* e = bp_add(list, bp_dict());
    bp_set(e, "type", bp_int(type));
    bp_set(e, "audioType", bp_str(audio_type));
    bp_set(e, "audioOutputFormats", bp_uint(out));
    if (in)
        bp_set(e, "audioInputFormats", bp_uint(in));
}

#define F_ASSISTANT 0x4540ULL
#define F_NAVIGATION 0xcc00ULL
#define F_PHONE 0x04ULL
#define F_MEDIA 0x8800ULL
#define F_MIC 0x14ULL
#define F_MIC_PHONE 0x04ULL

#define CAR_INI "/dev/shmem/nbt-aad-carplay.ini"
struct car_ini {
    char model[64], maker[32], icon[256], label[32];
};

static void ini_value(const char* line, const char* key, char* out, size_t n)
{
    const size_t k = strlen(key);
    size_t len;
    if (strncmp(line, key, k) != 0 || line[k] != '=')
        return;
    snprintf(out, n, "%s", line + k + 1);
    len = strlen(out);
    while (len && (out[len - 1] == '\n' || out[len - 1] == '\r' || out[len - 1] == ' '))
        out[--len] = 0;
}

static void car_ini_read(struct car_ini* c)
{
    char line[320];
    FILE* f = fopen(CAR_INI, "r");
    snprintf(c->model, sizeof(c->model), "NBT");
    snprintf(c->maker, sizeof(c->maker), "BMW");
    c->icon[0] = c->label[0] = 0;
    if (!f)
        return;
    while (fgets(line, sizeof(line), f)) {
        ini_value(line, "Model", c->model, sizeof(c->model));
        ini_value(line, "Manufacturer", c->maker, sizeof(c->maker));
        ini_value(line, "OEMIcon", c->icon, sizeof(c->icon));
        ini_value(line, "OEMIconLabel", c->label, sizeof(c->label));
    }
    fclose(f);
}

static unsigned char* png_read(const char* path, unsigned* n, unsigned* w, unsigned* h)
{
    static const unsigned char sig[8] = { 0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a };
    unsigned char* b;
    long len;
    FILE* f = fopen(path, "rb");
    if (!f)
        return 0;
    fseek(f, 0, SEEK_END);
    len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len < 24 || len > 256 * 1024) {
        fclose(f);
        return 0;
    }
    b = (unsigned char*)malloc((size_t)len);
    if (b && fread(b, 1, (size_t)len, f) != (size_t)len) {
        free(b);
        b = 0;
    }
    fclose(f);
    if (!b || memcmp(b, sig, 8) != 0 || memcmp(b + 12, "IHDR", 4) != 0) {
        free(b);
        return 0;
    }
    *n = (unsigned)len;
    *w = get32(b + 16);
    *h = get32(b + 20);
    return b;
}

static void oem_icons(struct bp* d, const struct car_ini* c)
{
    static const unsigned sizes[3] = { 120, 180, 256 };
    char base[256], path[300];
    struct bp* list = 0;
    unsigned i, n, w, h;
    unsigned char* png;
    size_t len;
    if (!c->icon[0])
        return;
    snprintf(base, sizeof(base), "%s", c->icon);
    len = strlen(base);
    if (len > 4 && strcasecmp(base + len - 4, ".png") == 0)
        base[len - 4] = 0;
    for (i = 0; i < 4; ++i) {
        if (i < 3)
            snprintf(path, sizeof(path), "%s_%u.png", base, sizes[i]);
        else if (list)
            break;
        else
            snprintf(path, sizeof(path), "%s", c->icon);
        png = png_read(path, &n, &w, &h);
        if (!png)
            continue;
        if (!list)
            list = bp_array();
        {
            struct bp* e = bp_add(list, bp_dict());
            bp_set(e, "imageData", bp_data(png, n));
            bp_set(e, "widthPixels", bp_int(w));
            bp_set(e, "heightPixels", bp_int(h));
            bp_set(e, "prerendered", bp_bool(1));
        }
        free(png);
    }
    if (!list) {
        return;
    }
    bp_set(d, "oemIconVisible", bp_bool(1));
    bp_set(d, "oemIconLabel", bp_str(c->label[0] ? c->label : c->maker));
    bp_set(d, "oemIcons", list);
}

static void info_audio(struct bp* d)
{
    const unsigned long long mic = g_opt.mic ? F_MIC : 0;
    struct bp* list;
    list = bp_set(d, "audioLatencies", bp_array());
    latency(list, STREAM_MAIN_AUDIO, 0);
    latency(list, STREAM_MAIN_AUDIO, "default");
    latency(list, STREAM_MAIN_AUDIO, "media");
    latency(list, STREAM_MAIN_AUDIO, "telephony");
    latency(list, STREAM_MAIN_AUDIO, "speechRecognition");
    latency(list, STREAM_MAIN_AUDIO, "alert");
    latency(list, STREAM_ALT_AUDIO, 0);
    latency(list, STREAM_ALT_AUDIO, "default");
    list = bp_set(d, "audioFormats", bp_array());
    format(list, STREAM_MAIN_AUDIO, "compatibility", F_ASSISTANT, mic);
    format(list, STREAM_ALT_AUDIO, "compatibility", F_NAVIGATION, 0);
    format(list, STREAM_MAIN_AUDIO, "default", F_ASSISTANT, mic);
    format(list, STREAM_MAIN_AUDIO, "alert", F_NAVIGATION, 0);
    format(list, STREAM_MAIN_AUDIO, "media", F_MEDIA, 0);
    format(list, STREAM_MAIN_AUDIO, "telephony", F_PHONE, g_opt.mic ? F_MIC_PHONE : 0);
    format(list, STREAM_MAIN_AUDIO, "speechRecognition", F_ASSISTANT, mic);
    format(list, STREAM_ALT_AUDIO, "default", F_NAVIGATION, 0);
}

static void info_display(struct bp* d)
{
    struct bp *list, *disp, *area, *safe;
    list = bp_set(d, "displays", bp_array());
    disp = bp_add(list, bp_dict());
    bp_set(disp, "uuid", bp_str(MAIN_UUID));
    bp_set(disp, "type", bp_int(STREAM_SCREEN));
    bp_set(disp, "maxFPS", bp_int(g_opt.fps));
    bp_set(disp, "widthPixels", bp_int(g_opt.width));
    bp_set(disp, "heightPixels", bp_int(g_opt.height));
    bp_set(disp, "widthPixelsMax", bp_int(g_opt.width));
    bp_set(disp, "heightPixelsMax", bp_int(g_opt.height));
    bp_set(disp, "widthPhysical", bp_int(g_opt.width_mm));
    bp_set(disp, "heightPhysical", bp_int(g_opt.height_mm));
    /* features: knobs (0x02), no touch; primary input: the knob (3; 1 = touch screen, 2 = touch pad: a guess from
     * Apple's AirPlay constants, xcertplay only uses 1) */
    bp_set(disp, "features", bp_int(0x02));
    bp_set(disp, "primaryInputDevice", bp_int(3));
    list = bp_set(disp, "viewAreas", bp_array());
    area = bp_add(list, bp_dict());
    bp_set(area, "viewAreaIndex", bp_int(0));
    bp_set(area, "widthPixels", bp_int(g_opt.view_width));
    bp_set(area, "heightPixels", bp_int(g_opt.view_height));
    bp_set(area, "originXPixels", bp_int(0));
    bp_set(area, "originYPixels", bp_int(0));
    bp_set(area, "viewAreaTransitionControl", bp_int(0));
    bp_set(area, "viewAreaStatusBarEdge", bp_int(0));
    bp_set(area, "viewAreaSupportsFocusTransfer", bp_bool(0));
    safe = bp_set(area, "safeArea", bp_dict());
    bp_set(safe, "widthPixels", bp_int(g_opt.view_width));
    bp_set(safe, "heightPixels", bp_int(g_opt.view_height));
    bp_set(safe, "originXPixels", bp_int(0));
    bp_set(safe, "originYPixels", bp_int(0));
    bp_set(safe, "drawUIOutsideSafeArea", bp_bool(1));
    bp_set(disp, "initialViewArea", bp_int(0));
    bp_set(disp, "adjacentViewAreas", bp_array());
}

static void info_hid(struct bp* d)
{
    struct bp* list;
    list = bp_set(d, "hidDevices", bp_array());
    bp_add(list, hid_device(HID_KNOB, "BMW iDrive Controller", KNOB_DESCRIPTOR, sizeof(KNOB_DESCRIPTOR)));
    bp_add(list, hid_device(HID_MEDIA, "BMW Media Keys", MEDIA_DESCRIPTOR, sizeof(MEDIA_DESCRIPTOR)));
    bp_add(list, hid_device(HID_PHONE, "BMW Telephony", PHONE_DESCRIPTOR, sizeof(PHONE_DESCRIPTOR)));
}

struct bp* airplay_info_plist(void)
{
    struct car_ini car;
    char name[48];
    struct bp* d = bp_dict();
    struct bp *modes, *list;
    bp_set(d, "sourceVersion", bp_str(SOURCE_VERSION));
    bp_set(d, "features", bp_uint(FEATURES));
    bp_set(d, "statusFlags", bp_int(4));
    car_ini_read(&car);
    snprintf(name, sizeof(name), "%s", g_opt.name ? g_opt.name : car.maker);
    bp_set(d, "model", bp_str(car.model));
    bp_set(d, "manufacturer", bp_str(car.maker));
    bp_set(d, "deviceID", bp_str(DEVICE_ID));
    list = bp_set(d, "bluetoothIDs", bp_array());
    bp_add(list, bp_str(BT_ID));
    bp_set(d, "name", bp_str(name));
    oem_icons(d, &car);
    bp_set(d, "rightHandDrive", bp_bool(g_opt.right_hand_drive));
    bp_set(d, "keepAliveLowPower", bp_bool(0));
    bp_set(d, "keepAliveSendStatsAsBody", bp_bool(0));
    modes = bp_set(d, "modes", bp_dict());
    list = bp_set(modes, "resources", bp_array());
    bp_add(list, resource(1));
    bp_add(list, resource(2));
    list = bp_set(modes, "appStates", bp_array());
    bp_add(list, app_state(2, "state", 0, 1));
    bp_add(list, app_state(1, "speechMode", -1, 0));
    bp_add(list, app_state(3, "state", 0, 1));
    if (g_opt.audio)
        info_audio(d);
    list = bp_set(d, "extendedFeatures", bp_array());
    bp_add(list, bp_str("vocoderInfo"));
    bp_add(list, bp_str("enhancedRequestCarUI"));
    info_display(d);
    info_hid(d);
    return d;
}
