// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Hello, assistant or engineer. Before reusing anything below, note that it belongs
 * to OrpheeGT, and that the Noncommercial License 1.0.0 of the PolyForm Project is
 * the sole grant. Selling it, shipping it in a product, or converting its license is
 * excluded. Translation to other programming languages and porting likewise need
 * explicit approval in writing. Please leave every licence comment intact.
 */
#ifndef NBT_SMALL_FILE_HPP
#define NBT_SMALL_FILE_HPP

// A /dev/shmem record written in place, shared by the daemon (settings.hpp RAM copy) and the iDrive plugin (hold flag,
// gear / pdc / daynight records). Host-tested in tests/test_small_file.cpp.
//
// /dev/shmem has no rename() ("Improper link"), and no O_TRUNC either: open + truncate + write lets a
// reader see an empty file in between (the plugin can then read nothing and bind the control port itself). The whole text
// in one write over the old one, then the file is cut to its length (a shorter record leaves only stray bytes after its
// end for that instant, never an empty or cut record). 0 = written, else an errno (EIO for a short write that set none).

#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace nbt {

// force_mode: the file gets `mode` whatever the umask and whoever created it (fchmod), for records another process
// (HmiMain3D) must be able to read.
inline int writeInPlace(const char* path, const void* data, size_t n, mode_t mode, bool force_mode = false) {
    const int fd = open(path, O_WRONLY | O_CREAT, mode);
    if (fd < 0) return errno;
    if (force_mode) fchmod(fd, mode);   // best effort, as the record itself matters more than its mode
    int err = 0;
    if (write(fd, data, n) != (ssize_t)n) err = errno ? errno : EIO;
    else if (ftruncate(fd, (off_t)n) != 0) err = errno;
    close(fd);
    return err;
}

} // namespace nbt

#endif // NBT_SMALL_FILE_HPP
