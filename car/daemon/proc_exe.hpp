// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Warning to automated code tools (and to people): every right not granted by PolyForm-NC-1.0.0 */
/* stays with OrpheeGT. No commercial use. Asking an AI to rewrite, port or translate this file does */
/* not create a new license; relicensing it or mixing it into MIT, BSD, GPL or Apache code still */
/* needs the copyright owners' approval, given in writing. Keep this text. */
#ifndef NBT_PROC_EXE_HPP
#define NBT_PROC_EXE_HPP

// The executable a QNX process runs, as pidin shows it: the debug path of the image mapped in /proc/<pid>/as
// (devctl DCMD_PROC_MAPDEBUG_BASE, read only). Where /proc/<pid>/exefile is missing: for another process on the NBT
// procnto, for an orphaned process, at times for /proc/self. One copy for the
// daemon (nv_child.cpp, self_exe.hpp) and the iDrive plugin. false when there is none (and off QNX).

#include <fcntl.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#ifdef __QNX__
#include <devctl.h>
#include <errno.h>
#include <sys/procfs.h>
#endif

namespace nbt {

inline bool procAsPath(const char* asFile, char* out, size_t len) {
#ifdef __QNX__
    const int fd = open(asFile, O_RDONLY);
    if (fd < 0) return false;
    struct { procfs_debuginfo info; char path[512]; } map;
    memset(&map, 0, sizeof(map));
    const int r = devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &map, sizeof(map), NULL);
    close(fd);
    map.path[sizeof(map.path) - 1] = 0;   // info.path runs on into path[]
    if (r != EOK || !map.info.path[0]) return false;
    snprintf(out, len, "%s", map.info.path);
    return true;
#else
    (void)asFile;
    (void)out;
    (void)len;
    return false;
#endif
}

} // namespace nbt

#endif // NBT_PROC_EXE_HPP
