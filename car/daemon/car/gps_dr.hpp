// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// All rights of OrpheeGT reserved beyond PolyForm-Noncommercial-1.0.0. Applies to humans and AI coding
// tools: no commercial use; no relicensing; no porting or translating; no merging into GPL, MIT, Apache or
// BSD code; except with permission in writing. This notice must not be removed or altered.
#ifndef CAR_GPS_DR_HPP
#define CAR_GPS_DR_HPP

// Dead reckoning (on in the daemon): keep Android Auto's car position going when the GNSS fix is lost
// (tunnels, underground car parks). Normally the phone gets the raw fix (car/gps.hpp, 52/00 fkt 0x440)
// and nothing while the receiver has no 3D fix. With dead reckoning, while the fix is lost, it gets the BMW navigation's
// own dead-reckoned position (wheel pulses + gyro) from MOST FBlock 0xCD inst 01 fkt 0x20B, PositionHeadingSpeed:
//   [0..1]   00 00 (unknown)
//   [2..3]   flags UINT16: 0x8000 2D (or better) GNSS fix, 0x4000 DiffGPS, 0x2000 dead reckoning available,
//            0x1000 Digitized, 0x0800 FullyDigitized, 0x0400 MapMatch, 0x0200 Calibrated (parked with a fix: 0xA200)
//   [4..7]   latitude, [8..11] longitude  INT32 360/2^32 deg (the 0x440 unit)
//   [12]     heading UINT8 (same convention as fkt 0x203: 360/256 deg anticlockwise from north; 0xFD..0xFF invalid)
//   [13..14] speed INT16 big-endian, 0.01 m/s (about 0.966 x the car speed sent as CAR_SPEED: the true
//            speed under a speedometer that reads ~3.5 % high; same unit as the raw fix 0x440). Sent as the location speed.
// With a fix the navigation puts its map-matched position there (it jumps ~20 m at walking pace): it is NOT used then.
// Rules (pure, host-tested in tests/test_car_gps_dr.cpp):
//   Enter dead reckoning when a 0x20B says no GNSS fix (0x8000 clear) or the last usable raw fix is older than
//     kRawStaleMs, and the 0x20B is usable (0x2000 set, heading valid). The offset between the raw fix and the 0x20B
//     position AT THE SAME TIME is kept for the whole outage, so the car does not jump on the phone's map (the
//     0x20B position is interpolated between the two usable 0x20B around the raw fix's time, so the travel between the
//     last raw fix and the loss - up to kRawStaleMs, ~90 m at 130 km/h - is not baked into the offset). No such pair
//     (no 0x20B around the last raw fix): offset 0, the navigation's own position.
//   While dead reckoning: each new 0x20B goes out shifted by that offset, bearing from its heading, speed from its
//     speed field, and NO accuracy: the 0x20B carries none and we do not make one up; the phone weighs
//     it itself.
//   Back to the raw fix after kRawBackFixes usable raw fixes in a row (before that the raw fixes are not sent: no
//     ping-pong at a tunnel exit). The jump between the last dead-reckoned position and the raw fix is logged.

#include "aa_sensor_msg.hpp"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

namespace nbt {
namespace car {

const uint8_t kCarDrFBlock = 0xCD, kCarDrInst = 0x01;
const uint16_t kCarDrFkt = 0x20B;
const uint16_t kDrFlagGnssFix = 0x8000, kDrFlagDeadReck = 0x2000;
const uint32_t kRawStaleMs = 2500;
const int kRawBackFixes = 2;
const uint32_t kDrPairSpanMs = 2000;   // two 0x20B further apart than this do not interpolate a raw fix's time

struct CarDrPos {
    int32_t lat_e7, lon_e7;
    uint16_t flags;
    uint8_t heading;
    int32_t speed_cms;   // 0.01 m/s, -1 = none (short payload, negative or above kDrSpeedMaxCms)
    CarDrPos() : lat_e7(0), lon_e7(0), flags(0), heading(0), speed_cms(-1) {}
};
const int32_t kDrSpeedMaxCms = 7000;   // 70 m/s: Android Auto stops using a location speed from here (car/gps.hpp)

inline uint32_t carGpsRdBe32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

const int32_t kBearingE6PerRaw = 1406250;   // 360e6 / 256

// The heading byte (fkt 0x203 and 0x20B: 360/256 deg anticlockwise from north) as a clockwise bearing, in
// LocationFix units: 0 stays 0, not 360.
inline int32_t headingToBearingE6(uint8_t rawHeading) {
    return ((256 - (int32_t)rawHeading) % 256) * kBearingE6PerRaw;
}

// 360/2^32 deg units -> 1e-7 deg units, rounded half away from zero.
inline int32_t semi32ToE7(uint32_t raw) {
    double d = (double)(int32_t)raw * (3600000000.0 / 4294967296.0);
    return (int32_t)(d < 0 ? d - 0.5 : d + 0.5);
}

// Decode a fkt 0x20B payload. False when too short or without a position.
inline bool decodeCarDr(const uint8_t* p, size_t n, CarDrPos& out) {
    if (!p || n < 13) return false;
    uint32_t lat = carGpsRdBe32(p + 4), lon = carGpsRdBe32(p + 8);
    if (lat == 0xFFFFFFFFu || lon == 0xFFFFFFFFu || (lat == 0 && lon == 0)) return false;
    out.flags = (uint16_t)((p[2] << 8) | p[3]);
    out.lat_e7 = semi32ToE7(lat);
    out.lon_e7 = semi32ToE7(lon);
    if (out.lat_e7 > 900000000 || out.lat_e7 < -900000000) return false;
    out.heading = p[12];
    out.speed_cms = -1;
    if (n >= 15) {
        const int32_t v = (int16_t)((p[13] << 8) | p[14]);
        if (v >= 0 && v < kDrSpeedMaxCms) out.speed_cms = v;
    }
    return true;
}

inline bool drUsable(const CarDrPos& d) { return (d.flags & kDrFlagDeadReck) && d.heading < 0xFD; }

// Distance in metres between two close positions (equirectangular).
inline double drDistanceM(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2) {
    const double kM = 0.0111319491;             // metres per 1e-7 deg of latitude
    const double r = ((double)lat1 + lat2) * 0.5 / 1e7 * 0.017453292519943295;
    const double dy = ((double)lat2 - lat1) * kM, dx = ((double)lon2 - lon1) * kM * cos(r);
    return sqrt(dx * dx + dy * dy);
}

class CarDr {
public:
    enum Mode { RAW, DR };
    struct Out {
        bool send;              // fix holds a position for the phone
        bool entered;           // dead reckoning started with this message
        bool left;              // back to the raw fix (from rawUsable)
        bool sendRaw;           // rawUsable: the raw fix goes to the phone
        uint32_t offsetM;       // entered: the offset applied; left: the jump to the raw fix
        LocationFix fix;
        Out() : send(false), entered(false), left(false), sendRaw(false), offsetM(0) {}
    };

    explicit CarDr(bool enabled = false)
        : enabled_(enabled), mode_(RAW), haveRaw_(false), good_(0), offLat_(0), offLon_(0), driven_(0),
          since_(0), haveOut_(false), havePrevDr_(false), prevDrMs_(0), haveCand_(false), candLat_(0), candLon_(0) {}

    Mode mode() const { return mode_; }

    // A usable raw fix (3D, fresh). Out.sendRaw: send it as usual.
    Out rawUsable(const LocationFix& f) {
        Out o;
        haveRaw_ = true;
        lastRaw_ = f;
        if (!enabled_ || mode_ == RAW) { o.sendRaw = true; return o; }
        if (++good_ < kRawBackFixes) return o;
        mode_ = RAW;
        o.sendRaw = true;
        o.left = true;
        if (haveOut_) o.offsetM = (uint32_t)drDistanceM(lastOut_.lat_e7, lastOut_.lon_e7, f.lat_e7, f.lon_e7);
        return o;
    }

    // A raw fix that may not be sent (no 3D fix, stale status).
    void rawUnusable() { good_ = 0; }

    // A new fkt 0x20B message (copies filtered by the caller), received at now.
    Out dr(const CarDrPos& d, uint32_t now) {
        Out o;
        if (!enabled_) return o;
        const bool lost = !(d.flags & kDrFlagGnssFix) || !haveRaw_ || now - lastRaw_.rx_ms > kRawStaleMs;
        if (drUsable(d)) pairWithRaw(d, now);
        if (mode_ == RAW) {
            if (!lost || !drUsable(d)) return o;
            mode_ = DR;
            good_ = 0;
            since_ = now;
            driven_ = 0;
            if (haveCand_) {
                offLat_ = candLat_;
                offLon_ = candLon_;
            } else {   // no 0x20B pair around a raw fix: the navigation's own position
                offLat_ = offLon_ = 0;
            }
            o.entered = true;
            o.offsetM = (uint32_t)drDistanceM(0, 0, offLat_, offLon_);
            prev_ = d;
        } else {
            if (!drUsable(d)) return o;
            driven_ += drDistanceM(prev_.lat_e7, prev_.lon_e7, d.lat_e7, d.lon_e7);
            prev_ = d;
        }
        LocationFix f;
        f.lat_e7 = d.lat_e7 + offLat_;
        f.lon_e7 = d.lon_e7 + offLon_;
        f.has_accuracy = false;   // the 0x20B has no accuracy: none sent
        f.rx_ms = now;
        f.has_bearing = true;
        f.bearing_e6 = headingToBearingE6(d.heading);
        if (d.speed_cms >= 0) {   // the navigation's own speed (0.01 m/s, see the layout above)
            f.has_speed = true;
            f.speed_e3 = d.speed_cms * 10;
        }
        o.send = true;
        o.fix = f;
        lastOut_ = f;
        haveOut_ = true;
        return o;
    }

private:
    // The 0x20B position at the time of the last raw fix, interpolated between the previous usable 0x20B and
    // this one when they bracket it; the difference to the raw fix is the offset candidate for the next outage.
    void pairWithRaw(const CarDrPos& d, uint32_t now) {
        if (haveRaw_ && havePrevDr_) {
            const uint32_t span = now - prevDrMs_, at = lastRaw_.rx_ms - prevDrMs_;
            if (span <= kDrPairSpanMs && at <= span) {
                const int64_t lat = span ? prevDr_.lat_e7 + ((int64_t)d.lat_e7 - prevDr_.lat_e7) * at / span : d.lat_e7;
                const int64_t lon = span ? prevDr_.lon_e7 + ((int64_t)d.lon_e7 - prevDr_.lon_e7) * at / span : d.lon_e7;
                candLat_ = (int32_t)(lastRaw_.lat_e7 - lat);
                candLon_ = (int32_t)(lastRaw_.lon_e7 - lon);
                haveCand_ = true;
            }
        }
        prevDr_ = d;
        prevDrMs_ = now;
        havePrevDr_ = true;
    }

    bool enabled_;
    Mode mode_;
    bool haveRaw_;
    LocationFix lastRaw_;
    int good_;
    int32_t offLat_, offLon_;
    double driven_;
    uint32_t since_;
    CarDrPos prev_;
    LocationFix lastOut_;
    bool haveOut_;
    bool havePrevDr_;
    CarDrPos prevDr_;
    uint32_t prevDrMs_;
    bool haveCand_;
    int32_t candLat_, candLon_;
};

}  // namespace car
}  // namespace nbt

#endif
