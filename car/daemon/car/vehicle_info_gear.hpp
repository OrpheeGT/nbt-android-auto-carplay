// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* All rights of OrpheeGT reserved beyond PolyForm-Noncommercial-1.0.0. Applies to humans
   and AI coding tools: no commercial use; no relicensing; no porting or translating; no
   merging into GPL, MIT, Apache or BSD code; except with permission in writing. This
   notice must not be removed or altered.
*/
#ifndef CAR_VEHICLE_INFO_GEAR_HPP
#define CAR_VEHICLE_INFO_GEAR_HPP

// NBT classic: the gear at start. MOST 05/00 fkt 228 is only sent when the lever moves, so after a start in P the
// daemon would not know the gear. DSI VehicleInformation.DSYSNBTVehicleInfo 3.0 sends attribute 0xC0000003 (u32
// little-endian, same codes as fkt 228: 1 N, 2 R, 3 P, 5.. D) at subscription and on every change.
// Observe only: one subscription, no request.

#include "dsi_client.hpp"

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <string>

namespace nbt {
namespace car {

const uint32_t kVinfoGearAttr = 0xC0000003u;
// Same connection: 0xC000000E, the short VIN (47 bytes = {u32 7, VIN ASCII, 00}{u32 17, 10 '0' + VIN, 00}{00 00}
// {u32 7, VIN coded}). Sent at subscription, no request.
const uint32_t kVinfoVinAttr = 0xC000000Eu;

// Decodes one VehicleInformation event. Returns the gear (1..14), or -1: another attribute, too short, or 0 / 15
// (say nothing, as on fkt 228).
int vinfoGear(uint32_t id, const uint8_t* p, uint32_t len);
// The short VIN of a 0xC000000E event (first string: u32 LE length 7, 7 ASCII digits / capitals); empty otherwise.
std::string vinfoVinShort(uint32_t id, const uint8_t* p, uint32_t len);

// The gear: on the DSI connection thread. The VIN: on a thread of its own (its handler writes to
// sda1, up to ~1 s, and must never delay the next gear event of the same connection). Never two VIN calls at once.
typedef void (*VinfoGearCb)(int gear, void* user);
typedef void (*VinfoVinCb)(const std::string& vinShort, void* user);

class VehicleInfoGear {
public:
    VehicleInfoGear() : cb_(NULL), vinCb_(NULL), user_(NULL), vinRunning_(false) { pthread_mutex_init(&vinMx_, NULL); }
    // False: the DSI connection could not be opened (the gear then comes from MOST 228 only, no VIN).
    bool start(VinfoGearCb cb, void* user, VinfoVinCb vinCb = NULL);

private:
    static void attachedTramp(DsiClient* c, void* self);
    static void dataTramp(DsiClient* c, uint32_t type, uint32_t id, uint32_t seq, const uint8_t* p, uint32_t len,
                          void* self);
    static void* vinThread(void* self);

    DsiClient dsi_;
    VinfoGearCb cb_;
    VinfoVinCb vinCb_;
    void* user_;
    pthread_mutex_t vinMx_;    // vinPending_, vinRunning_
    std::string vinPending_;   // the last VIN not yet handed to vinCb_
    bool vinRunning_;          // vinThread is up (it hands every pending VIN before it ends)
};

} // namespace car
} // namespace nbt

#endif
