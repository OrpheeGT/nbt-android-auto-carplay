# carplay/ - provenance and licence

Everything in this folder is licensed under the GNU General Public License version 3
(SPDX-License-Identifier: GPL-3.0-only, see LICENSE). It is a separate program (nbt-carplay); it contains no code
from NBT-AAD and the daemon contains none of it. The two talk only over a socket (src/cp_link.h).

Imported from valinet/nbt-android-auto (https://github.com/valinet/nbt-android-auto) commit
d1842394641ab8a160f8ff324e7a72e2838dfa25 (2026-11-24): src/carplay/, scripts/carplay_deps.py,
scripts/mbedtls_empty_name.py, scripts/carplay_test.py, docs/CARPLAY.md.
Copyright (C) 2026 Valentin Radu. Their CarPlay protocol knowledge follows xcertplay
(https://github.com/shilapi/xcertplay, GPL-3.0).

Third-party libraries built into nbt-carplay (fetched by scripts/carplay_deps.py, not stored here):
- lwIP 2.2.1 (BSD-3-Clause), Copyright (c) 2001-2004 Swedish Institute of Computer Science.
- Monocypher 4.0.2 (CC0-1.0 or BSD-2-Clause), Copyright (c) 2017-2023 Loup Vaillant, Michael Savage, Fabio Scotoni.
- Mbed TLS 3.6.7 (Apache-2.0), Copyright The Mbed TLS Contributors.

Modified by OrpheeGT, November 2026.
