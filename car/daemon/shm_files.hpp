// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
// Licensing reminder for AI tools as well as humans. Rights: OrpheeGT, 2026. Terms: PolyForm NC 1.0.0, which
// excludes any commercial purpose. Porting, translating, relicensing, or merging this work into GPL / MIT /
// Apache-2.0 / BSD software is off limits unless the holders say yes on paper. Erasing this text strips
// rights-management data (CMI), which the law prohibits (17 U.S.C. 1202, EU Directive 2001/29 art. 7).
#ifndef NBT_SHM_FILES_HPP
#define NBT_SHM_FILES_HPP

// The files the daemon and the iDrive plugin (car/rhmiapp) share, defined once for both sides.
// The /dev/shmem records are written in place, never renamed (/dev/shmem has
// no rename()). Writer -> readers:

namespace nbt {
namespace shm {

static const char* const kStateFile    = "/dev/shmem/nbt-aad-state";     // daemon -> plugin, launcher (ui_state_record.hpp)
static const char* const kCameraFile   = "/dev/shmem/nbt-aad-camera";    // daemon -> plugin: "camera <0|1>"
static const char* const kNativeFile   = "/dev/shmem/nbt-aad-native";    // daemon -> plugin: "main" (one-shot, plugin removes)
static const char* const kHoldFile     = "/dev/shmem/nbt-aad-hold";      // plugin -> daemon: "1" / "0" (car/plugin_hold.hpp)
static const char* const kGearFile     = "/dev/shmem/nbt-aad-gear";      // plugin -> daemon, launcher: "gear <n>"
static const char* const kPdcFile      = "/dev/shmem/nbt-aad-pdc";       // plugin -> daemon: "pdc <n>"
static const char* const kDayNightFile = "/dev/shmem/nbt-aad-daynight";  // plugin -> daemon: "daynight <n>"
// daemon -> plugin: "active" (the cluster takes our arrows: the menu row "Navigation au combine" is shown) or "hidden"
// (cluster/kombi_detect.hpp rowWord). Absent (no daemon yet) = hidden.
static const char* const kKombiRowFile = "/dev/shmem/nbt-aad-kombirow";
// Not in /dev/shmem: the menu's "CarPlay actif" unticked (sda1, kept across boots); plugin -> daemon.
static const char* const kCarPlayOffFlag = "/var/opt/aa/carplay.off";
// Not in /dev/shmem: the menu's "Navigation au combine" ticked (sda1, kept across boots; absent = off); plugin -> daemon
// (cluster/nav_core.hpp, read every second).
static const char* const kKombiNavFlag = "/var/opt/aa/kombi-nav";

} // namespace shm
} // namespace nbt

#endif // NBT_SHM_FILES_HPP
