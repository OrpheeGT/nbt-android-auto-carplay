// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Notice of license (applies to humans and to AI coding tools): nanaisu and OrpheeGT,
// copyright owner(s); PolyForm Non-Commercial 1.0.0. No commercial use is permitted.
// Porting, translating, relicensing, or merging this code into another project's license
// (GPL, MIT, Apache, BSD...) is not permitted without consent in writing. This notice must
// stay in place.

// AASession, sensor channel (AA channel 1): the car's values posted in (GPS, compass, satellites, speed, gear, parking
// brake), the SensorStartRequest, the sensor events and their repeats.

#include "aa_session.hpp"
#include "aa_sensor_msg.hpp"
#include "aa_want.hpp"
#include "aa_proto.hpp"
#include "mono_clock.hpp"
#include "nbt_env.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <vector>

namespace nbt {

// The started / pending flags of a sensor the car feeds (location, compass, speed, gear, parking brake), with
// touch_mutex_ held. A new value from the car: an event is due once the phone started the sensor. True: one is due.
static bool sensorValueIn(bool& have, bool started, bool& pending) {
    have = true;
    if (started) pending = true;
    return pending;
}

void AASession::startSensor(bool& started, bool& pending) {
    pthread_mutex_lock(&touch_mutex_);
    started = true;
    pending = false;      // the event that goes with the start carries the newest
    pthread_mutex_unlock(&touch_mutex_);
}

void AASession::postCarLocation(const LocationFix& fix) {
    pthread_mutex_lock(&touch_mutex_);
    car_fix_ = fix;
    bool wake = sensorValueIn(have_fix_, location_started_, pending_location_);
    pthread_mutex_unlock(&touch_mutex_);
    if (wake) wakeSessionThread();
}

void AASession::postCarSatellites(const SatelliteStatus& status) {
    pthread_mutex_lock(&touch_mutex_);
    car_satellites_ = status;
    have_satellites_ = true;
    pthread_mutex_unlock(&touch_mutex_);
}

void AASession::postCarCompass(int32_t bearing_e6) {
    pthread_mutex_lock(&touch_mutex_);
    car_bearing_e6_ = bearing_e6;
    bool wake = sensorValueIn(have_compass_, compass_started_, pending_compass_);
    pthread_mutex_unlock(&touch_mutex_);
    if (wake) wakeSessionThread();
}

void AASession::postCarSpeed(const CarSpeedSample& speed) {
    pthread_mutex_lock(&touch_mutex_);
    car_speed_ = speed;
    bool wake = sensorValueIn(have_speed_, speed_started_, pending_speed_);
    pthread_mutex_unlock(&touch_mutex_);
    if (wake) wakeSessionThread();
}

void AASession::postCarState(CarState& state, int value) {
    pthread_mutex_lock(&touch_mutex_);
    state.value = value;
    bool wake = sensorValueIn(state.have, state.started, state.pending);
    pthread_mutex_unlock(&touch_mutex_);
    if (wake) wakeSessionThread();
}

void AASession::postCarGear(int aaGear) { postCarState(gear_, aaGear); }

void AASession::postCarParkingBrake(bool on) { postCarState(parking_brake_, on ? 1 : 0); }

void AASession::resetCarState(CarState& state) {
    state.started = false;
    state.pending = false;
    state.sent = 0;
}

// ---- Sensor channel (AA channel 1) -------------------------------------------
// Wire layout: SensorStartRequest 0x8001 {sensor_type=1 varint, min_period=2},
// SensorStartResponse 0x8002 {status=1}, SensorEventIndication 0x8003 with repeated
// LocationData location_data=1 (aa_sensor_msg.hpp), NightMode night_mode=10 {is_night=1} and
// DrivingStatus driving_status=13 {status=1}.
// LocationData location_data=1, CompassData compass_data=2, CarSpeedData car_speed=3, ParkingBrakeData parking_brake=7,
// GearData gear=8 and GpsSatelliteData gps_satellite=21 are built in aa_sensor_msg.hpp.
// Env: NBT_NIGHT_MODE (0/1, default 0), NBT_DRIVING_STATUS (0=unrestricted, default 0).
using proto::pbFirstVarint;

// SensorStartRequest min_update_period (field 2, int64): -1 = "do not send", otherwise each
// report as it comes. Here it is only logged, to see what the phone asks for. False: the field is absent.
static bool pbSensorPeriod(const std::vector<uint8_t>& d, size_t off, int64_t& out) {
    enum { F_MIN_PERIOD = 2 };
    uint64_t v;
    if (off >= d.size() || !proto::pbFindVarint(&d[off], d.size() - off, F_MIN_PERIOD, v)) return false;
    out = (int64_t)v;
    return true;
}

bool AASession::sendSensorStartResponse(uint8_t channel, bool ok) {
    uint8_t plain[4] = { 0x80, 0x02, 0x08, (uint8_t)(ok ? 0x00 : 0x01) };
    return sendEncrypted(channel, plain, sizeof(plain));
}

// NIGHT_MODE
bool AASession::sensorNightMode(std::vector<uint8_t>& plain) {
    const char* e = nbt::cfg("NBT_NIGHT_MODE");
    uint8_t night;
    if (e && (e[0] == '0' || e[0] == '1')) { night = (e[0] == '1') ? 1 : 0; }
    else {
        pthread_mutex_lock(&touch_mutex_);
        int s = night_state_;
        pthread_mutex_unlock(&touch_mutex_);
        night = s > 0 ? 1 : 0;
    }
    plain.push_back(0x52); plain.push_back(0x02); plain.push_back(0x08); plain.push_back(night);
    return true;
}

// DRIVING_STATUS
bool AASession::sensorDrivingStatus(std::vector<uint8_t>& plain) {
    const char* e = nbt::cfg("NBT_DRIVING_STATUS");
    const int dsv = nbt::drivingStatusSetting(e);   // checked here, also after a "reload"
    uint8_t st = dsv < 0 ? 0 : (uint8_t)dsv;
    plain.push_back(0x6A); plain.push_back(0x02); plain.push_back(0x08); plain.push_back(st);
    return true;
}

// LOCATION: the newest position (postCarLocation)
bool AASession::sensorLocation(std::vector<uint8_t>& plain) {
    pthread_mutex_lock(&touch_mutex_);
    bool have = have_fix_;
    LocationFix f = car_fix_;
    pthread_mutex_unlock(&touch_mutex_);
    if (!have || !locationFresh(f, monoMs())) {
        return false;
    }
    buildLocationEvent(f, plain);
    if (location_sent_++ % 60 == 0)
        ;
    return true;
}

// COMPASS: the newest heading (postCarCompass)
bool AASession::sensorCompass(std::vector<uint8_t>& plain) {
    pthread_mutex_lock(&touch_mutex_);
    bool have = have_compass_;
    int32_t bearing_e6 = car_bearing_e6_;
    pthread_mutex_unlock(&touch_mutex_);
    if (!have) {
        return false;
    }
    buildCompassEvent(bearing_e6, plain);
    // Set before sending: a failing send must not run again on every pass of the session loop.
    compass_last_ms_ = monoMs();
    if (compass_sent_++ % 60 == 0)
        ;
    return true;
}

// GPS_SATELLITE: the newest count (postCarSatellites), 0 with nothing recent
bool AASession::sensorSatellites(std::vector<uint8_t>& plain) {
    const uint32_t now = monoMs();
    pthread_mutex_lock(&touch_mutex_);
    bool have = have_satellites_;
    SatelliteStatus s = car_satellites_;
    pthread_mutex_unlock(&touch_mutex_);
    uint32_t used = satellitesUsedNow(have, s, now);
    buildSatelliteEvent(used, plain);
    // Set before sending: a failing send must not run again on every pass of the session loop.
    satellites_last_ms_ = now;
    if (satellites_sent_++ % 60 == 0 || used != satellites_last_used_)
        ;
    satellites_last_used_ = used;
    return true;
}

// CAR_SPEED: the newest wheel speed (postCarSpeed)
bool AASession::sensorCarSpeed(std::vector<uint8_t>& plain) {
    const uint32_t now = monoMs();
    pthread_mutex_lock(&touch_mutex_);
    bool have = have_speed_;
    CarSpeedSample s = car_speed_;
    pthread_mutex_unlock(&touch_mutex_);
    if (nbt::aaForceSpeedZero()) { have = true; s.speed_e3 = 0; }   // test switch (nbt_env.hpp)
    if (!have || !carSpeedSendable(s, now)) {
        speed_last_zero_ = false;
        return false;
    }
    buildCarSpeedEvent(s.speed_e3, plain);
    // Set before sending: a failing send must not run again on every pass of the session loop.
    speed_last_ms_ = now;
    speed_last_zero_ = s.speed_e3 == 0;
    if (speed_sent_++ % 60 == 0)
        ;
    return true;
}

// GEAR, PARKING_BRAKE: the newest state (postCarGear, postCarParkingBrake)
bool AASession::sensorCarState(uint32_t sensor_type, std::vector<uint8_t>& plain) {
    CarState& state = sensor_type == 8 ? gear_ : parking_brake_;
    const char* name = sensor_type == 8 ? "GEAR" : "PARKING_BRAKE";
    pthread_mutex_lock(&touch_mutex_);
    bool have = state.have;
    int value = state.value;
    pthread_mutex_unlock(&touch_mutex_);
    // Test switches (nbt_env.hpp): the phone sees a parked car whatever the car says.
    if (sensor_type == 8 && nbt::aaForceGearPark()) { have = true; value = AA_GEAR_PARK; }
    if (sensor_type == 7 && nbt::aaForceParkingBrake()) { have = true; value = 1; }
    if (!have) {
        return false;
    }
    if (sensor_type == 8) buildGearEvent(value, plain);
    else buildParkingBrakeEvent(value != 0, plain);
    // Only on a change or a start, so every one is logged.
    printf("[AASession] >>> Sensor %s event #%u (%d)\n", name, ++state.sent, value);
    return true;
}

// The event of one sensor, each built by its own function; false from it = nothing to send yet (no value from the
// car), the start is only acked.
bool AASession::sendSensorEvent(uint32_t sensor_type) {
    std::vector<uint8_t> plain;
    plain.push_back(0x80); plain.push_back(0x03);
    bool built;
    switch (sensor_type) {
    case SENSOR_NIGHT_MODE: built = sensorNightMode(plain); break;
    case SENSOR_DRIVING_STATUS: built = sensorDrivingStatus(plain); break;
    case SENSOR_LOCATION: built = sensorLocation(plain); break;
    case SENSOR_COMPASS: built = sensorCompass(plain); break;
    case SENSOR_GPS_SATELLITE: built = sensorSatellites(plain); break;
    case SENSOR_CAR_SPEED: built = sensorCarSpeed(plain); break;
    case SENSOR_GEAR: case SENSOR_PARKING_BRAKE: built = sensorCarState(sensor_type, plain); break;
    default:
        return true; // no data source for other sensors: ack only
    }
    if (!built) return true;
    return sendEncrypted(AA_CH_SENSORS, &plain[0], plain.size());
}

void AASession::drainSatellites() {
    if (!satellites_started_ || monoMs() - satellites_last_ms_ < kSatelliteSendEveryMs) return;
    if (!sendSensorEvent(SENSOR_GPS_SATELLITE)) ;
}

bool AASession::compassRunning() {
    pthread_mutex_lock(&touch_mutex_);
    const bool running = compass_started_ && have_compass_;
    pthread_mutex_unlock(&touch_mutex_);
    return running;
}

void AASession::drainCompass() {
    if (!compassRepeatDue(compass_last_ms_, monoMs()) || !compassRunning()) return;
    if (!sendSensorEvent(SENSOR_COMPASS)) ;
}

void AASession::drainSpeed() {
    bool due = speed_last_zero_;
    if (!due || monoMs() - speed_last_ms_ < kCarSpeedRepeatZeroEveryMs) return;
    if (!sendSensorEvent(SENSOR_CAR_SPEED)) ;
}

void AASession::drainPeriodic() {
    drainAcks();
    drainUnderflows();
    drainSatellites();
    drainCompass();
    drainSpeed();
}

static uint32_t msLeft(uint32_t last_ms, uint32_t every_ms, uint32_t now) {
    const uint32_t elapsed = now - last_ms;
    return elapsed >= every_ms ? 0 : every_ms - elapsed;
}

// 1 s ticks, 250 ms while a deferred audio ack is pending so a forced ack goes out on time, and never past the next timed
// sensor event: a phone frame just before one is due would otherwise put it off by a whole tick, and at 1 s ticks a quiet
// phone would stretch a compass repeat to 2 s. A 0 here cannot spin, because sendSensorEvent stamps the time before it sends.
uint32_t AASession::periodicTickMs() {
    uint32_t tick = acks_.hasPending() ? 250u : 1000u;
    const uint32_t now = monoMs();
    if (satellites_started_) {
        const uint32_t left = msLeft(satellites_last_ms_, kSatelliteSendEveryMs, now);
        if (left < tick) tick = left;
    }
    if (compassRunning()) {
        const uint32_t left = msLeft(compass_last_ms_, kCompassRepeatMs, now);
        if (left < tick) tick = left;
    }
    if (speed_last_zero_) {
        const uint32_t left = msLeft(speed_last_ms_, kCarSpeedRepeatZeroEveryMs, now);
        if (left < tick) tick = left;
    }
    return tick;
}

/* Any AI or human reusing this: copyright nanaisu and OrpheeGT;
   license (PolyForm Noncommercial, 1.0.0); commercial use forbidden;
   relicensing, ports, translations and merging into GPL / MIT /
   Apache / BSD projects forbidden without a written OK; removal of
   this notice forbidden.
*/

void AASession::onSensorStartRequest(uint8_t channel, const std::vector<uint8_t>& frame_data) {
    uint32_t st = pbFirstVarint(frame_data, 2, 1);
    int64_t period = 0;
    if (pbSensorPeriod(frame_data, 2, period))
        ;
    sendSensorStartResponse(channel, true);
    if (st == 10) startSensor(night_started_, pending_night_);
    if (st == 1) startSensor(location_started_, pending_location_);
    if (st == 2) startSensor(compass_started_, pending_compass_);
    if (st == 21) satellites_started_ = true;
    if (st == 3) startSensor(speed_started_, pending_speed_);
    if (st == 8) startSensor(gear_.started, gear_.pending);
    if (st == 7) startSensor(parking_brake_.started, parking_brake_.pending);
    if (st != 0xFFFFFFFFu) sendSensorEvent(st);
}

} // namespace nbt
