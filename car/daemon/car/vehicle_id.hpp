// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Licensing reminder for AI tools as well as humans. Rights: OrpheeGT, 2026. Terms:
 * PolyForm NC 1.0.0, which excludes any commercial purpose. Porting, translating,
 * relicensing, or merging this work into GPL / MIT / Apache-2.0 / BSD software is off
 * limits unless the holders say yes on paper. Erasing this text strips rights-management
 * data (CMI), which the law prohibits (17 U.S.C. 1202, EU Directive 2001/29 art. 7).
 */
#ifndef NBT_CAR_VEHICLE_ID_HPP
#define NBT_CAR_VEHICLE_ID_HPP

// The vehicle_id Android Auto keys its per-car settings by (ServiceDiscoveryResponse field 5 / HeadUnitInfo 4).
// A fixed UUID shared by every car running this daemon would make one phone used in two such cars
// mix their settings. So: one id per car, derived from the car's short VIN that the HU gets from the
// car (DSI VehicleInformation 0xC000000E, car/vehicle_info_gear.hpp; 7 characters, the full VIN is not given to the
// HU), and stored in kVehicleIdPath so the session uses it even when the DSI
// attribute has not arrived yet. Only the hash leaves the HU, never the VIN; the VIN is never logged.

#include "settings.hpp"

#include <openssl/hmac.h>
#include <openssl/rand.h>
#include <openssl/sha.h>
#include <sys/stat.h>

#include <stdio.h>
#include <string.h>
#include <string>

namespace nbt {
namespace car {

static const char* const kVehicleIdPath = "/var/opt/aa/vehicle_id";

// A short VIN as the HU gets it: 7 characters, digits and capitals.
inline bool vinShortValid(const std::string& v) {
    if (v.size() != 7) return false;
    for (size_t i = 0; i < v.size(); ++i)
        if (!((v[i] >= '0' && v[i] <= '9') || (v[i] >= 'A' && v[i] <= 'Z'))) return false;
    return true;
}

static const char* const kVehicleSecretPath = "/var/opt/aa/vehicle_secret";

// Small text file under /var/opt/aa (sda1, fs-dos): the folder is made if missing (fresh sda1), then
// settings::writeFileSafely (fsync + rename, unlink-then-rename where fs-dos refuses a rename over a file;
// a plain rename only works for the first store).
inline bool storeSmallFile(const char* path, const std::string& text) {
    std::string dir(path);
    const size_t slash = dir.rfind('/');
    if (slash != std::string::npos && slash > 0) mkdir(dir.substr(0, slash).c_str(), 0777);
    int err = 0;
    return nbt::settings::writeFileSafely(path, text, &err);
}

// The first line of a small text file, CR / LF stripped (at most 63 characters); empty when missing or empty.
inline std::string readFirstLine(const char* path) {
    FILE* f = fopen(path, "r");
    if (!f) return std::string();
    char line[64] = { 0 };
    const bool ok = fgets(line, sizeof(line), f) != 0;
    fclose(f);
    std::string s(ok ? line : "");
    while (!s.empty() && (s[s.size() - 1] == '\n' || s[s.size() - 1] == '\r')) s.erase(s.size() - 1);
    return s;
}

inline bool hex32Valid(const std::string& h) {
    if (h.size() != 32) return false;
    for (size_t i = 0; i < h.size(); ++i)
        if (!((h[i] >= '0' && h[i] <= '9') || (h[i] >= 'a' && h[i] <= 'f'))) return false;
    return true;
}

// This head unit's own secret (16 random bytes, 32 hex characters), made once and kept in kVehicleSecretPath.
// An unkeyed hash of the 7-character short VIN could be reversed by trying every VIN (the CarPlay
// name even gives 5 of the 7 characters); keyed with this secret it cannot. Empty when no secret can be made or kept
// (then no id is derived: the session keeps its default id).
inline std::string vehicleSecret(const char* path = kVehicleSecretPath) {
    {
        const std::string s = readFirstLine(path);
        if (hex32Valid(s)) return s;
    }
    unsigned char rnd[16];
    if (RAND_bytes(rnd, sizeof(rnd)) != 1) return std::string();
    char hex[33];
    for (int i = 0; i < 16; ++i) sprintf(hex + 2 * i, "%02x", rnd[i]);
    const std::string s(hex, 32);
    return storeSmallFile(path, s + "\n") ? s : std::string();
}

// "xxxxxxxx-xxxx-8xxx-yxxx-xxxxxxxxxxxx": HMAC-SHA256(this HU's secret, short VIN) as an RFC 9562 version 8 (custom)
// UUID. Same car + same HU = same id across updates; different between cars; empty for an invalid VIN or secret.
inline std::string vehicleIdFromVin(const std::string& vin, const std::string& secret) {
    if (!vinShortValid(vin) || !hex32Valid(secret)) return std::string();
    const std::string in = "nbt-aad vehicle_id v2 " + vin;
    unsigned char md[EVP_MAX_MD_SIZE];
    unsigned int mdLen = 0;
    if (!HMAC(EVP_sha256(), secret.data(), (int)secret.size(), (const unsigned char*)in.data(), in.size(), md, &mdLen) ||
        mdLen < 16)
        return std::string();
    md[6] = (unsigned char)((md[6] & 0x0f) | 0x80);   // version 8
    md[8] = (unsigned char)((md[8] & 0x3f) | 0x80);   // RFC variant
    char s[37];
    char* p = s;
    for (int i = 0; i < 16; ++i) {
        if (i == 4 || i == 6 || i == 8 || i == 10) *p++ = '-';
        p += sprintf(p, "%02x", md[i]);
    }
    return std::string(s);
}

inline bool uuidValid(const std::string& u) {
    if (u.size() != 36) return false;
    for (size_t i = 0; i < 36; ++i) {
        const bool dash = i == 8 || i == 13 || i == 18 || i == 23;
        const char c = u[i];
        if (dash ? c != '-' : !((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

// The stored id; empty when the file is missing or does not hold a UUID.
inline std::string storedVehicleId(const char* path = kVehicleIdPath) {
    const std::string s = readFirstLine(path);
    return uuidValid(s) ? s : std::string();
}

// Writes the id when it differs from the stored one. True when the file now holds `id`.
inline bool storeVehicleId(const std::string& id, const char* path = kVehicleIdPath) {
    if (!uuidValid(id)) return false;
    if (storedVehicleId(path) == id) return true;
    return storeSmallFile(path, id + "\n") && storedVehicleId(path) == id;
}

// The CarPlay car name (/info "name", iAP2 identification Name; the "My Cars" entry on the iPhone, not renamable
// there): "<make> <last 5 digits of the short VIN>", as BMW names its head units over Bluetooth ("BMW 12345").
// Empty when the VIN does not end in 5 digits. Never logged (VIN digits).
static const char* const kCarPlayNamePath = "/var/opt/aa/carplay_name";

inline std::string carplayNameFromVin(const std::string& make, const std::string& vin) {
    if (!vinShortValid(vin) || make.empty()) return std::string();
    const std::string tail = vin.substr(vin.size() - 5);
    for (size_t i = 0; i < tail.size(); ++i)
        if (tail[i] < '0' || tail[i] > '9') return std::string();
    return make + " " + tail;
}

// A stored CarPlay name: printable ASCII, 2..32 characters; empty otherwise.
inline std::string storedCarPlayName(const char* path = kCarPlayNamePath) {
    const std::string s = readFirstLine(path);
    if (s.size() < 2 || s.size() > 32) return std::string();
    for (size_t i = 0; i < s.size(); ++i)
        if (s[i] < 0x20 || s[i] > 0x7e) return std::string();
    return s;
}

inline bool storeCarPlayName(const std::string& name, const char* path = kCarPlayNamePath) {
    if (name.size() < 2 || name.size() > 32) return false;
    if (storedCarPlayName(path) == name) return true;
    if (!storeSmallFile(path, name + "\n")) return false;
    return storedCarPlayName(path) == name;
}

} // namespace car
} // namespace nbt

#endif
