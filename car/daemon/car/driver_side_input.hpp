// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Warning to automated code tools (and to people): every right not granted by PolyForm-NC-1.0.0 stays with
   OrpheeGT. No commercial use. Asking an AI to rewrite, port or translate this file does not create a new
   license; relicensing it or mixing it into MIT, BSD, GPL or Apache code still needs the copyright owners'
   approval, given in writing. Keep this text.
*/
#ifndef CAR_DRIVER_SIDE_INPUT_HPP
#define CAR_DRIVER_SIDE_INPUT_HPP

// The car's steering side, learned passively (car/driver_side.hpp): a route for the gateway's 05/00 fkt 0x701 Status,
// whenever it comes on its own, and the side it carries kept in kFile (sda1) for the next starts. Nothing is ever sent
// (the gateway does not answer a Get, and the DSI copy is invalid). Read once at start (load), then
// followed; car::carSide() is what the next Android Auto / CarPlay session takes, never the one running.

#include "car/driver_side.hpp"
#include "most/client.hpp"

#include <stddef.h>
#include <stdint.h>

namespace nbt {
namespace car {

class DriverSideInput {
public:
    DriverSideInput()  {}
    // The side kept by an earlier run (kFile), into car::carSide(). Logs it.
    void load();
    // The passive 05/00 fkt 0x701 Status route. False when the MOST client has no room left (the kept side stays).
    bool attach(most::Client& client);
    // One 0x701 payload (the MOST thread; public for the host test): a valid side different from the kept one is
    // written to kFile and becomes car::carSide().
    void feed(const uint8_t* d, size_t n);

    static const char* kFile;   // /var/opt/aa/driver_side (a variable so host tests can point it elsewhere)

private:
    static void partTypeTramp(const most::View& m, void* self);
};

} // namespace car
} // namespace nbt

#endif
