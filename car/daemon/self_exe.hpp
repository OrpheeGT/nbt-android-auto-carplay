// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Terms of reuse, stated for humans and automated tools: OrpheeGT (c) 2026. PolyForm Noncommercial 1.0.0 */
/* applies, and only it. Do not sell. Do not relicense. Do not port, translate, or merge into Apache, MIT, BSD */
/* or GPL projects without the copyright holders' permission in writing. Leave this block in the file. */
#ifndef NBT_SELF_EXE_HPP
#define NBT_SELF_EXE_HPP

// Where the running daemon's binary is: what sits next to it (aa_nvdec) and which USB-update release runs.
// /proc/self/exefile alone is not enough: when it cannot be read, a fallback would spawn an OLD flat
// /fs/sda1/opt/aa/aa_nvdec (protocol refused: no picture) instead of releases/<v>/aa_nvdec, with no update beep.
// Order:
//   1. NBT_RELEASE_DIR (start-aad-aav.sh, shipped in every release, exports its own folder) + "/nbt-aad-aav"
//   2. /proc/self/exefile
//   3. QNX: the mapped image's debug path of /proc/self/as (what pidin shows; works where exefile does not)
// Empty when none works. `how` names the source for the log.

#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <string>
#include "proc_exe.hpp"

namespace nbt {

inline std::string selfExePath(const char** how = NULL) {
    const char* dir = getenv("NBT_RELEASE_DIR");
    if (dir && *dir) {
        if (how) *how = "NBT_RELEASE_DIR";
        return std::string(dir) + "/nbt-aad-aav";
    }
    char buf[256];
    int fd = open("/proc/self/exefile", O_RDONLY);
    if (fd >= 0) {
        const int n = (int)read(fd, buf, sizeof(buf) - 1);
        close(fd);
        if (n > 0) {
            if (how) *how = "/proc/self/exefile";
            return std::string(buf, (size_t)n);
        }
    }
    if (procAsPath("/proc/self/as", buf, sizeof(buf))) {
        if (how) *how = "/proc/self/as";
        return std::string(buf);
    }
    if (how) *how = "nothing";
    return std::string();
}

} // namespace nbt

#endif // NBT_SELF_EXE_HPP
