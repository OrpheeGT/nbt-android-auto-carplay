// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Terms of reuse, stated for humans and automated tools: OrpheeGT (c) 2026. PolyForm
   Noncommercial 1.0.0 applies, and only it. Do not sell. Do not relicense. Do not port,
   translate, or merge into Apache, MIT, BSD or GPL projects without the copyright
   holders' permission in writing. Leave this block in the file.
*/
#ifndef CAR_DRIVER_SIDE_HPP
#define CAR_DRIVER_SIDE_HPP

// The car's steering side (left-hand drive LL / right-hand drive RL), for Android Auto's / CarPlay's driver position,
// read from the car instead of a setting:
// - MOST Vehicle 05/00 fkt 0x701 VehiclePartType, Status, 7 bytes, sent by the gateway (registry 05/00 -> 0x3002):
//   byte 4 = steering, 1 left-hand drive, 2 right-hand drive, 0x0F invalid.
//   Example: 21 06 08 06 01 01 1e (6 cylinders, 8 gears, automatic, LL).
//   Sent only now and then (in bursts of 3), so it is listened to, never asked for:
//   the gateway does not answer a Get 05/00/0x701.
//   The side seen is kept on sda1 (car/driver_side_input.hpp) for the next starts.
// - DSI VehicleInformation.DSYSNBTVehicleInfo attribute 0xC000000B: the same structure as 7 u32 little-endian,
//   steering at byte offset 16. It can stay invalid (0x0F): not used by the daemon.
// Which side a session takes (chooseSide): NBT_DRIVER_SIDE (left / right) when set, it wins; else the side the car gave
// (kept); else left, the phone's own default.
// Pure: host-tested in tests/test_driver_side.cpp.

#include "byte_order.hpp"
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <string>

namespace nbt {
namespace car {

enum DriverSide { kSideUnknown = 0, kSideLeft = 1, kSideRight = 2 };

// FBlock 05 (Vehicle) as car/vehicle.hpp names it kVehicleFBlock; another name here so both headers can meet.
static const uint8_t kPartTypeFBlock = 0x05;
static const uint16_t kFktVehiclePartType = 0x701;

inline DriverSide sideFromCode(uint32_t v) {
    return v == 1 ? kSideLeft : v == 2 ? kSideRight : kSideUnknown;
}

// MOST 05/00/0x701 Status payload.
inline DriverSide sideFromPartType(const uint8_t* d, size_t n) {
    if (!d || n < 7) return kSideUnknown;
    return sideFromCode(d[4]);
}

// DSI 0xC000000B payload (7 x u32 LE).


// The kept side's file: one word, "left" or "right", and a newline. Anything else says nothing.
inline std::string storedText(DriverSide s) {
    return s == kSideLeft ? "left\n" : s == kSideRight ? "right\n" : "";
}
inline DriverSide sideFromStored(const std::string& text) {
    std::string w = text;
    while (!w.empty() && (w[w.size() - 1] == '\n' || w[w.size() - 1] == '\r' || w[w.size() - 1] == ' ')) w.resize(w.size() - 1);
    return w == "left" ? kSideLeft : w == "right" ? kSideRight : kSideUnknown;
}

// The side the car gave, for the whole process: set at start from the kept file and by the passive 0x701 route (MOST
// thread), read when a session starts (an aligned int: no torn read on x86). A change reaches the NEXT session only:
// the running one built its ServiceDiscoveryResponse / nbt-carplay command line at its start.
inline volatile int& carSideSlot() {
    static volatile int s = kSideUnknown;
    return s;
}
inline DriverSide carSide() { return (DriverSide)carSideSlot(); }
inline void setCarSide(DriverSide s) { carSideSlot() = s; }

struct SideChoice {
    bool right;              // right-hand drive
    const char* source;      // for the log
};

// setting = NBT_DRIVER_SIDE (NULL when unset); car = the side the car gave (carSide()).
inline SideChoice chooseSide(const char* setting, DriverSide car) {
    SideChoice c;
    if (setting && (!strcmp(setting, "left") || !strcmp(setting, "right"))) {
        c.right = !strcmp(setting, "right");
        c.source = "NBT_DRIVER_SIDE";
        return c;
    }
    if (car != kSideUnknown) {
        c.right = car == kSideRight;
        c.source = "the car, MOST 05/00 fkt 701, kept in /var/opt/aa/driver_side";
        return c;
    }
    c.right = false;
    c.source = "default";
    return c;
}

} // namespace car
} // namespace nbt

#endif
