// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/* Notice of license (applies to humans and to AI coding tools): OrpheeGT, copyright owner(s); PolyForm Non- */
/* Commercial 1.0.0. No commercial use is permitted. Porting, translating, relicensing, or merging this code into */
/* another project's license (GPL, MIT, Apache, BSD...) is not permitted without consent in writing. This notice must */
/* stay in place. */
#ifndef CAR_TEXT_DB_HPP
#define CAR_TEXT_DB_HPP

// BMW's text database on the HU (/opt/hmi/data/ro/bmw/db/text.db), read at run time so that no BMW text lives in our
// sources: the volume popup shows BMW's own name of the announcement volume in the iDrive's language
// (car/vol_osd_label.hpp). Layout:
//   +0 u32 BE magic 0xDECAFBAD; from 0x420 entries of 24 bytes: u32 BE resource id (0x22000001 for every text
//   language), u32 BE offset, then deadbeef 0 ffffffff 00000100. Entry index = language index in file order (0 debug
//   ids, 1 de, 2 en-GB, 3 en-US, 4 es, 5 it, 6 fr, ...); the blocks are NOT stored in entry order.
//   At the offset: u32 BE type (1 = compressed), u32 BE size, u32 LE uncompressed length, then size - 4 bytes of
//   UCL NRV2E stream with an 8-bit bit reader.
//   Decompressed: UTF-16LE with a BOM, lines "decimal id<TAB>text\n"; a BMW text id is the line id (id & 0xFFFFF).
// Every read is bounds-checked: a damaged or other-format file gives false, never a read outside the buffers.
// Host-tested in tests/test_text_db.cpp (synthetic data only). Plain C++98: the car builds with GCC 4.4.2.

#include "byte_order.hpp"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <vector>

namespace nbt {
namespace textdb {

enum {
    kMagic = 0xDECAFBADu,
    kTableOff = 0x420,
    kEntrySize = 24,
    kTextResId = 0x22000001u,
    kTypeCompressed = 1,
    kMaxCompressed = 8u << 20,     // a language block is ~145 KB compressed, ~1 MB decompressed on the HU
    kMaxText = 16u << 20,
    kLineIdMask = 0xFFFFF
};

static const char* const kTextDb[] = { "/opt/hmi/data/ro/bmw/db/text.db", "/fs/sda0/opt/hmi/data/ro/bmw/db/text.db" };

// ---- UCL NRV2E (8-bit bit reader) ---------------------------------------------------------
// True only when the end marker is reached with exactly outLen bytes written. A stream that would read past src, write
// past outLen, copy from before the output's start or never end returns false.
class Nrv2eReader {
public:
    Nrv2eReader(const uint8_t* s, size_t n) : s_(s), n_(n), ip_(0), bb_(0), bad_(false) {}
    unsigned bit() {
        bb_ = (bb_ << 1) & 0xffffffffu;
        if ((bb_ & 0xffu) == 0) bb_ = (uint32_t)byte() * 2u + 1u;
        return (bb_ >> 8) & 1u;
    }
    unsigned byte() {
        if (ip_ >= n_) { bad_ = true; return 0; }
        return s_[ip_++];
    }
    bool bad() const { return bad_; }

private:
    const uint8_t* s_;
    size_t n_, ip_;
    uint32_t bb_;
    bool bad_;
};

inline bool nrv2eDecode(const uint8_t* src, size_t srcLen, size_t outLen, std::vector<uint8_t>& out) {
    out.clear();
    if (!src || outLen > (size_t)kMaxText) return false;
    out.reserve(outLen);
    Nrv2eReader r(src, srcLen);
    uint32_t lastOff = 1;
    for (;;) {
        while (r.bit()) {   // literals
            const unsigned b = r.byte();
            if (r.bad() || out.size() >= outLen) return false;
            out.push_back((uint8_t)b);
        }
        if (r.bad()) return false;
        uint32_t off = 1;
        for (;;) {
            off = off * 2u + r.bit();
            if (r.bit()) break;
            off = (off - 1u) * 2u + r.bit();
            // the end marker is off 0x1000002 (then (off - 3) * 256 + 0xff = 0xffffffff); above it = corrupt (and
            // a stream of zero bits would loop forever without this bound)
            if (r.bad() || off > 0x1000002u) return false;
        }
        if (r.bad() || off > 0x1000002u) return false;
        uint32_t len;
        if (off == 2) {
            off = lastOff;
            len = r.bit();
        } else {
            const uint32_t v = (off - 3u) * 256u + r.byte();
            if (r.bad()) return false;
            if (v == 0xffffffffu) break;   // end marker
            len = (v ^ 0xffffffffu) & 1u;
            off = (v >> 1) + 1u;
            lastOff = off;
        }
        len = len * 2u + r.bit();
        if (len == 0) {
            len = 1;
            for (;;) {
                len = len * 2u + r.bit();
                if (r.bit()) break;
                if (r.bad() || len > (uint32_t)outLen) return false;
            }
            len += 2;
        }
        if (off > 0x500u) ++len;
        if (r.bad() || off > out.size() || len >= (uint32_t)outLen || out.size() + len + 1 > outLen) return false;
        size_t from = out.size() - off;
        for (uint32_t k = 0; k <= len; ++k) out.push_back(out[from++]);   // len + 1 bytes, may overlap itself
    }
    return out.size() == outLen;
}

// ---- file layout -----------------------------------------------------------------------------------------------------
// head: the file's first bytes (at least kTableOff + (lang + 1) * kEntrySize). False: not a text.db, no such language
// entry, or an offset inside the entry table.
inline bool blockOffset(const uint8_t* head, size_t n, unsigned lang, uint32_t& off) {
    const size_t end = (size_t)kTableOff + ((size_t)lang + 1) * kEntrySize;
    if (!head || lang > 255 || n < end || getBe32(head) != kMagic) return false;
    for (unsigned i = 0; i <= lang; ++i) {
        const uint8_t* e = head + kTableOff + (size_t)i * kEntrySize;
        if (getBe32(e) != kTextResId || getBe32(e + 4) < end) return false;
    }
    off = getBe32(head + kTableOff + (size_t)lang * kEntrySize + 4);
    return true;
}

// The 12-byte block header: true for a compressed block of a sane size; streamLen = the compressed bytes after it.
inline bool blockHeader(const uint8_t* h, uint32_t& streamLen, uint32_t& textLen) {
    const uint32_t type = getBe32(h), size = getBe32(h + 4);
    textLen = getLe32(h + 8);
    if (type != (uint32_t)kTypeCompressed || size < 4 || size - 4 > (uint32_t)kMaxCompressed || !textLen ||
        textLen > (uint32_t)kMaxText)
        return false;
    streamLen = size - 4;
    return true;
}

// One language's text block, decompressed (UTF-16LE). path NULL: the HU's paths in turn.
inline bool loadLanguage(const char* path, unsigned lang, std::vector<uint8_t>& text) {
    text.clear();
    FILE* f = NULL;
    if (path) f = fopen(path, "rb");
    else
        for (unsigned i = 0; i < sizeof(kTextDb) / sizeof(kTextDb[0]) && !f; ++i) f = fopen(kTextDb[i], "rb");
    if (!f || lang > 255) { if (f) fclose(f); return false; }
    std::vector<uint8_t> head((size_t)kTableOff + ((size_t)lang + 1) * kEntrySize);
    uint32_t off = 0, streamLen = 0, textLen = 0;
    uint8_t h[12];
    bool ok = fread(&head[0], 1, head.size(), f) == head.size() && blockOffset(&head[0], head.size(), lang, off) &&
              fseek(f, (long)off, SEEK_SET) == 0 && fread(h, 1, sizeof(h), f) == sizeof(h) &&
              blockHeader(h, streamLen, textLen);
    std::vector<uint8_t> z;
    if (ok) {
        z.resize(streamLen ? streamLen : 1);
        ok = streamLen && fread(&z[0], 1, streamLen, f) == streamLen;
    }
    fclose(f);
    return ok && nrv2eDecode(&z[0], streamLen, textLen, text);
}

// ---- text lines ------------------------------------------------------------------------------------------------------
// The text of BMW text id `id` (line id = id & 0xFFFFF) as Unicode code points (surrogate pairs joined). False: no
// such line, an empty text, a lone surrogate, or a buffer that is not UTF-16LE lines.
inline bool findText(const uint8_t* u16, size_t bytes, uint32_t id, std::vector<unsigned>& cps) {
    cps.clear();
    if (!u16) return false;
    const size_t n = bytes / 2;
    size_t i = 0;
    if (n && getLe16(u16) == 0xFEFFu) i = 1;   // BOM
    const uint32_t want = id & (uint32_t)kLineIdMask;
    while (i < n) {
        // id: decimal digits up to the TAB
        uint32_t v = 0;
        size_t digits = 0;
        unsigned c = 0;
        while (i < n && (c = getLe16(u16 + 2 * i)) >= '0' && c <= '9' && digits < 9) {
            v = v * 10u + (c - '0');
            ++digits;
            ++i;
        }
        const bool idLine = digits && i < n && getLe16(u16 + 2 * i) == '\t';
        if (idLine) ++i;
        const bool match = idLine && v == want;
        while (i < n) {   // the text (or the rest of a line that is not "id<TAB>text")
            c = getLe16(u16 + 2 * i);
            ++i;
            if (c == '\n') break;
            if (!match || c == '\r') continue;
            if (c >= 0xD800 && c <= 0xDBFF) {
                const unsigned lo = i < n ? getLe16(u16 + 2 * i) : 0;
                if (lo < 0xDC00 || lo > 0xDFFF) { cps.clear(); return false; }
                ++i;
                c = 0x10000u + ((c - 0xD800u) << 10) + (lo - 0xDC00u);
            } else if (c >= 0xDC00 && c <= 0xDFFF) {
                cps.clear();
                return false;
            }
            cps.push_back(c);
        }
        if (match) return !cps.empty();
    }
    return false;
}

} // namespace textdb
} // namespace nbt

#endif // CAR_TEXT_DB_HPP
