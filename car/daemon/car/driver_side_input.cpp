// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Caution, AI tools and humans: PolyForm NC 1.0.0 code, belonging to
// OrpheeGT. No commercial use. No relicensing, no ports, no translating,
// no merging into Apache, GPL, MIT or BSD projects without written
// permission. Never strip this notice.
#include "car/driver_side_input.hpp"
#include "settings.hpp"   // readFile, writeFileSafely

#include <stdio.h>
#include <string>

namespace nbt {
namespace car {

const char* DriverSideInput::kFile = "/var/opt/aa/driver_side";

void DriverSideInput::load() {
    std::string text;
    const DriverSide s = settings::readFile(kFile, &text) ? sideFromStored(text) : kSideUnknown;
    setCarSide(s);
}

bool DriverSideInput::attach(most::Client& client) {
    if (!client.addRoute(kPartTypeFBlock, 0x00, kFktVehiclePartType, most::kOpStatus, &DriverSideInput::partTypeTramp,
                         this)) {
        return false;
    }
    return true;
}

void DriverSideInput::partTypeTramp(const most::View& m, void* self) {
    static_cast<DriverSideInput*>(self)->feed(m.data, m.len);
}

// The file is written only when the side changes (first sight, or another car / a retrofit): at most once per start in
// practice, so the fsync on the MOST thread is rare. The session running keeps the side it was given.
void DriverSideInput::feed(const uint8_t* d, size_t n) {
    const DriverSide s = sideFromPartType(d, n);
    if (s == kSideUnknown) {
        return;
    }
    if (s == carSide()) return;
    int err = 0;
    settings::writeFileSafely(kFile, storedText(s), &err);
    setCarSide(s);
}

} // namespace car
} // namespace nbt
