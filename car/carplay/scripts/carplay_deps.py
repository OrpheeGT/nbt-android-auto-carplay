"""Third-party sources for nbt-carplay, fetched once into carplay/deps/ (not in git).

SPDX-License-Identifier: GPL-3.0-only
Copyright (C) 2026 Valentin Radu (adapted for NBT-AAD: standalone, Mbed TLS included)

  lwIP 2.2.1 (BSD-3-Clause, GitHub mirror lwip-tcpip/lwip, tag STABLE-2_2_1_RELEASE): the IPv6 / TCP / UDP stack on
  the iPhone's NCM link, inside nbt-carplay (the car's own network stack is not touched)
  Monocypher 4.0.2 (BSD-2-Clause or CC0-1.0, tag 4.0.2): Ed25519 and X25519 for AirPlay's pairing
  Mbed TLS 3.6.7 (Apache-2.0, release tarball, SHA-256 checked): TLS for lockdown, SRP, RSA, AES, SHA. Patched:
  an empty X.509 Name is accepted (mbedtls_empty_name.py); AESNI / ASM / PADLOCK off (QNX GCC 4.4.2)

Each git dependency is a shallow clone of the tag (no CR LF conversion) that must be at the expected commit and clean.

  python scripts/carplay_deps.py          (from anywhere; idempotent)
"""
# Modified by OrpheeGT, November 2026.
import hashlib
import re
import subprocess
import sys
import tarfile
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mbedtls_empty_name import patch_x509_empty_name

ROOT = Path(__file__).resolve().parents[1]
DEPS = ROOT / "deps"
GIT_DEPS = [
    ("lwip", "STABLE-2_2_1_RELEASE", "77dcd25a72509eb83f72b033d219b1d40cd8eb95", "https://github.com/lwip-tcpip/lwip.git"),
    ("monocypher", "4.0.2", "0d85f98c9d9b0227e42cf795cb527dff372b40a4",
     "https://github.com/LoupVaillant/Monocypher.git"),
]
MBEDTLS_VERSION = "3.6.7"
MBEDTLS_SHA256 = "a7e8bcbec0e6f761b4af24f25677626b35f762f68eef79c08677a363212d11f6"
MBEDTLS_URL = ("https://github.com/Mbed-TLS/mbedtls/releases/download/mbedtls-%s/mbedtls-%s.tar.bz2"
               % (MBEDTLS_VERSION, MBEDTLS_VERSION))
MBEDTLS_DISABLED = ["MBEDTLS_AESNI_C", "MBEDTLS_HAVE_ASM", "MBEDTLS_PADLOCK_C"]


def git(*args):
    return subprocess.run(["git"] + list(args), stdout=subprocess.PIPE, check=True).stdout.decode().strip()


def checkout(name, tag, commit, url):
    path = DEPS / name
    if not path.exists():
        print("cloning", name, tag, flush=True)
        subprocess.run(["git", "-c", "core.autocrlf=false", "-c", "advice.detachedHead=false", "clone", "-q",
                        "--depth", "1", "--branch", tag, url, str(path)], check=True)
    if git("-C", str(path), "rev-parse", "HEAD") != commit:
        raise SystemExit("%s must be at %s %s (%s)" % (path, name, tag, commit))
    if git("-C", str(path), "status", "--porcelain"):
        raise SystemExit("%s has local changes" % path)


def mbedtls():
    top = "mbedtls-" + MBEDTLS_VERSION
    done = DEPS / "mbedtls" / ".extracted"
    if done.exists():
        return
    cache = DEPS / (top + ".tar.bz2")
    if not cache.exists():
        print("downloading", MBEDTLS_URL, flush=True)
        urllib.request.urlretrieve(MBEDTLS_URL, cache)
    if hashlib.sha256(cache.read_bytes()).hexdigest() != MBEDTLS_SHA256:
        raise SystemExit("Mbed TLS archive: SHA-256 mismatch (%s)" % cache)
    out = DEPS / "mbedtls"
    with tarfile.open(cache) as source:
        for item in source:
            path = Path(item.name)
            if path.is_absolute() or ".." in path.parts or path.parts[0] != top:
                raise SystemExit("Mbed TLS archive: unexpected path " + item.name)
            if not item.isfile() or len(path.parts) < 2 or path.parts[1] not in ("include", "library"):
                continue
            data = source.extractfile(item).read()
            if item.name == top + "/library/x509.c":
                data = patch_x509_empty_name(data.decode()).encode()
            if item.name == top + "/include/mbedtls/mbedtls_config.h":
                config = data.decode()
                for option in MBEDTLS_DISABLED:
                    config, count = re.subn(r"^#define " + option + r"\s*$",
                                            "/* QNX GCC 4.4: disabled " + option + " */", config, flags=re.M)
                    if count != 1:
                        raise SystemExit("Mbed TLS config: expected exactly one " + option)
                data = config.encode()
            target = out.joinpath(*path.parts[1:])
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
    done.write_text(MBEDTLS_VERSION + "\n")


def main():
    DEPS.mkdir(exist_ok=True)
    for dep in GIT_DEPS:
        checkout(*dep)
    mbedtls()
    print("deps ready in", DEPS)


if __name__ == "__main__":
    main()
