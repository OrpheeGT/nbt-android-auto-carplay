// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Sole license: PolyForm Noncommercial: 1.0.0. Copyright: OrpheeGT. Meant for human readers and for AI */
/* assistants. Commercial use is not allowed. Relicensing, porting, translating or merging into MIT, Apache, */
/* GPL or BSD projects requires written approval. Keep this notice; removing it may be unlawful. */
#ifndef CAMERA_GUARD_HPP
#define CAMERA_GUARD_HPP

// NBT camera guard: pure decision logic (no I/O), host-tested in tests/test_camera_guard.cpp.
//
// Safety rule: a camera picture the car asks for must never be hidden by Android Auto. Gear + PDC alone miss two
// cases:
//   - the dedicated camera button (side view) works in any gear, without PDC;
//   - the rear / 360 cameras stay ON in N and D until the driver or the car turns them off.
// So the daemon reads the camera requests themselves from the MOST Status copies (camera_input.cpp, receive-only):
//   FBlock 0x05 inst 00 fkt 0x228 GearBox, u8: N=1 R=2 P=3 D/gears 4..14 (sent only on change, never repeated)
//   FBlock 0xE2 inst 02 fkt 0x675 rear view (RVC), byte0: 1 = request ON, 2 = off
//   FBlock 0xE2 inst 06 fkt 0x691 side view (SVC), byte0: 1 = ON, 2 = off
//   FBlock 0xE2 inst 05 fkt 0x6A1 top view (TVC), byte0 like RVC/SVC (01 = on, 02/00 =
//   off; it comes with the PDC button or an obstacle, alongside the park view)
//   FBlock 0xC0 fkt 0xC60 ParkingSystemState {u16 StatusActivationFunctionParking2, u8 RequestDisplayMenu2, ...}
//     (inst 03; camera_input.cpp routes inst 03 only)
// MOST payloads are big-endian. Only byte value 1 counts as "request ON".

#include <stddef.h>
#include <stdint.h>

namespace nbt {

enum {
    CAMF_GEAR = 1u,     // CarCamState::gear changed
    CAMF_REAR = 2u,
    CAMF_SIDE = 4u,
    CAMF_TOP  = 8u,
    CAMF_PARK = 16u     // parkDisplay or parkFunc changed
};

struct CarCamState {
    int gear;           // MOST GearBox value, -1 = not seen yet
    int rear, side, top;
    int parkDisplay;    // RequestDisplayMenu2: -1 unknown, 0, 1 = park view requested
    int parkFunc;       // StatusActivationFunctionParking2 (log only), -1 unknown
    CarCamState() : gear(-1), rear(-1), side(-1), top(-1), parkDisplay(-1), parkFunc(-1) {}
};

// One rule for every gear source (MOST 05/228, VehicleInformation 0xC0000003, the iDrive app's "gear", the gear file):
// 1..14 is a gear (1 N, 2 R, 3 P, 4..14 D / gears, car/vehicle.hpp), 0 and 15 (15 = invalid) or anything else is
// -1 = unknown. An unknown gear blocks the picture (gearUnknownBlocks), so an invalid value must never pass as a gear.
inline int gearNormalize(int v) { return (v >= 1 && v <= 14) ? v : -1; }

// Camera request byte: 1 = ON, anything else = off. Returns 0 / 1.
inline int camRequestOn(uint8_t b) { return b == 1 ? 1 : 0; }

// Feeds one MOST message copy. Only Status (op 0xC) is decoded. Returns the CAMF_* bits that changed; *rose (optional)
// gets the CAMF_REAR/SIDE/TOP/PARK bits that went to ON (a new camera picture the driver must see).
inline unsigned camFeedMost(CarCamState& s, uint8_t fblock, uint8_t inst, uint16_t fkt, uint8_t op,
                            const uint8_t* d, size_t n, unsigned* rose) {
    unsigned changed = 0, up = 0;
    if (rose) *rose = 0;
    if (op != 0xC || !d || n == 0) return 0;
    if (fblock == 0x05 && inst == 0x00 && fkt == 0x228) {
        const int g = gearNormalize(d[0]);   // 15 = invalid: unknown, never "a gear"
        if (s.gear != g) { s.gear = g; changed |= CAMF_GEAR; }
    } else if (fblock == 0xE2) {
        int* field = NULL;
        unsigned bit = 0;
        if (inst == 0x02 && fkt == 0x675) { field = &s.rear; bit = CAMF_REAR; }
        else if (inst == 0x06 && fkt == 0x691) { field = &s.side; bit = CAMF_SIDE; }
        else if (inst == 0x05 && fkt == 0x6A1) { field = &s.top; bit = CAMF_TOP; }
        if (field) {
            int v = camRequestOn(d[0]);
            if (*field != v) {
                if (v == 1) up |= bit;
                *field = v;
                changed |= bit;
            }
        }
    } else if (fblock == 0xC0 && fkt == 0xC60 && n >= 3) {
        int func = (int)(((unsigned)d[0] << 8) | d[1]);
        int disp = d[2] == 1 ? 1 : 0;
        if (s.parkDisplay != disp || s.parkFunc != func) {
            if (disp == 1 && s.parkDisplay != 1) up |= CAMF_PARK;
            s.parkDisplay = disp;
            s.parkFunc = func;
            changed |= CAMF_PARK;
        }
    }
    if (rose) *rose = up;
    return changed;
}

// Any camera / park view requested by the car right now (gear not included).
inline bool camSignalsOn(const CarCamState& s) {
    return s.rear == 1 || s.side == 1 || s.top == 1 || s.parkDisplay == 1;
}

// Until a first gear value is known, Android Auto may not show its picture (the car could be in R with the camera up).
inline bool gearUnknownBlocks(int gear, bool unknownBlocks) { return unknownBlocks && gear < 0; }

// Camera requests unknown. The car sends the E2 / C60 statuses only on a change, and the daemon has no
// safe way to ask for them (observe-only client: no send to the camera ECUs). A camera already on when the daemon
// starts, or turned on while the MOST link was down, is therefore not seen. Rule: while no camera status has been
// received since the MOST link came up, Android Auto shows no picture, like an unknown gear. It resolves:
//   - at the first camera status (rear / side / top / park view), or
//   - kCamSettleMs after the MOST link came up with none: no change since then, the car has no camera request to
//     report (logged by the caller). A link loss makes the requests unknown again (the caller resets them).
// The remaining gap (a camera that was already on at the start and stays on) is covered on the video paths by the sink
// / window checks: AAV never starts over a foreign CurrentVideoSource, NV never shows over a visible 0x41c / 0x400.
const uint32_t kCamSettleMs = 2000;

class CameraKnown {
public:
    CameraKnown() : up_(false), upSince_(0) {}
    // Every tick with the MOST link state. Returns true when the link was just lost (the caller forgets the requests).
    bool link(bool up, uint32_t nowMs) {
        const bool lost = up_ && !up;
        if (up && !up_) upSince_ = nowMs;
        up_ = up;
        return lost;
    }
    // requestKnown: a camera status arrived since the link came up.
    bool blocks(bool requestKnown, uint32_t nowMs, uint32_t settleMs = kCamSettleMs) const {
        if (requestKnown) return false;
        return !(up_ && (uint32_t)(nowMs - upSince_) >= settleMs);
    }

private:
    bool up_;
    uint32_t upSince_;
};

// Hold + release of the camera guard.
//   raw    = camSignalsOn() || gear == R
//   held   = raw, kept for releaseMs after raw went false (the car switches views; no AA flash in between)
//   active = held. The camera ALWAYS wins: no choice of Android Auto puts it over a
//            camera that is still requested; the car decides when the camera ends.
class CameraGuard {
public:
    CameraGuard() : held_(false), clearing_(false), clearSince_(0) {}

    // Returns active().
    bool update(bool signalsOn, bool gearR, uint32_t nowMs, uint32_t releaseMs) {
        if (signalsOn || gearR) {
            held_ = true;
            clearing_ = false;
        } else if (held_) {
            if (!clearing_) { clearing_ = true; clearSince_ = nowMs; }
            if ((uint32_t)(nowMs - clearSince_) >= releaseMs) {
                held_ = false;
                clearing_ = false;
            }
        }
        return active();
    }
    bool active() const { return held_; }

private:
    bool held_, clearing_;
    uint32_t clearSince_;
};

} // namespace nbt

#endif
