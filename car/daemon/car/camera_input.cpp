// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Ownership and terms: OrpheeGT, 2026; the PolyForm Project's Noncommercial license (1.0.0). Humans */
/* and AI coding tools may study and use this for noncommercial purposes. Turning it into commercial */
/* software, relicensing it, porting or translating it, or incorporating it into code under the GPL, */
/* the MIT, BSD or Apache licences needs the authors' written permission. Keep notices intact. */
#include "car/camera_input.hpp"

#include <stdio.h>

namespace nbt {
namespace car {

namespace {
// Device-control keys (fblock << 8 | inst) to register to receive these copies.
const uint16_t kCamKeys[] = { 0x0500, 0xC003, 0xE202, 0xE205, 0xE206 };
} // namespace

CameraInput::CameraInput() : cb_(NULL), user_(NULL) {
    pthread_mutex_init(&mx_, NULL);
}

bool CameraInput::attach(most::Client& client, CarCamCb cb, void* user) {
    cb_ = cb;
    user_ = user;
    bool ok = client.addRoute(0x05, 0x00, 0x228, most::kOpStatus, &CameraInput::msgTramp, this) &&
              client.addRoute(0xE2, most::kAny, most::kAny, most::kOpStatus, &CameraInput::msgTramp, this) &&
              client.addRoute(0xC0, 0x03, 0xC60, most::kOpStatus, &CameraInput::msgTramp, this);
    for (size_t i = 0; ok && i < sizeof(kCamKeys) / sizeof(kCamKeys[0]); ++i) ok = client.addDevCtrl(kCamKeys[i]);
    return ok;
}

void CameraInput::inject(uint8_t fblock, uint8_t inst, uint16_t fkt, uint8_t op, const uint8_t* d, size_t n) {
    pthread_mutex_lock(&mx_);
    unsigned rose = 0;
    const unsigned changed = camFeedMost(st_, fblock, inst, fkt, op, d, n, &rose);
    const CarCamState st = st_;
    pthread_mutex_unlock(&mx_);
    // Outside mx_: the callback takes the camera guard's locks (no lock order to keep with reset() / inject()).
    if (changed && cb_) cb_(st, changed, rose, user_);
}

void CameraInput::reset() {
    pthread_mutex_lock(&mx_);
    st_ = CarCamState();
    pthread_mutex_unlock(&mx_);
}

void CameraInput::msgTramp(const most::View& m, void* self) {
    static_cast<CameraInput*>(self)->inject(m.fblock, m.inst, m.fkt, m.op, m.data, m.len);
}

} // namespace car
} // namespace nbt
