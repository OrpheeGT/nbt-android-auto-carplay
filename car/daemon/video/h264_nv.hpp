// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 OrpheeGT - NBT-AAD
/*
 * Copyright holders: OrpheeGT. Applicable licence: the Noncommercial 1.0.0 license from
 * PolyForm, nothing else. Any assistant, model or person preparing a patch should know
 * that commercial use is barred, and that porting, relicensing, translation, or inclusion
 * in Apache/BSD/MIT/GPL work requires prior written permission. Retain this comment.
 */
#ifndef VIDEO_H264_NV_HPP
#define VIDEO_H264_NV_HPP

// Caller-side H.264 parsing for the NVIDIA hardware decoder of the NBT (libnmsdk.so VideoDecode, decode mode 3).
// Pure code (no QNX, no library call), host-tested in tests/test_h264_nv.cpp.
//
// The G98 BSP parses slice data itself; libnmsdk only needs, per picture, a "picture info" struct (SPS / PPS fields,
// current POC, the reference list as DPB slots) and the slice NAL units with their start codes.
// Syntax and decoding process: ITU-T H.264
// 7.3 / 7.4 (SPS, PPS, slice header), 8.2.1 (picture order count), 8.2.4 / 8.2.5 (frame numbers, reference marking).
// Written for this project from the spec; no third-party code.
//
// Scope (Android Auto sends Baseline / Main, progressive, I and P pictures):
//   - frames only: an SPS with frame_mbs_only_flag = 0 (field pictures, MBAFF) is rejected;
//   - no FMO (num_slice_groups_minus1 > 0), no data partitioning (NAL 2..4), no SP / SI slices, 4:2:0 8-bit only,
//     no custom scaling matrices (SPS or PPS): rejected ("unsupported": nothing is decoded, there is no other
//     decoder to fall back to);
//   - B slices and any picture whose POC is lower than the previous one (output order != decode order) are REJECTED
//     the same way: this decoder outputs every picture right after it is decoded, there is no display reorder buffer.
//     Choice: AA phones send Baseline (I + P only); a reorder buffer would add latency
//     and hold more surfaces. The log names the reason.
//   - redundant slices (redundant_pic_cnt > 0) are skipped.
// Error recovery: a frame_num gap, a bad header, no free surface slot or a decode error reported by the caller ->
// every reference is dropped, pictures are discarded until the next IDR, and keyframeWanted() is set so the session
// can ask the phone for one.

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace nbt {
namespace h264nv {

// True if one of the first NAL units of this Annex-B access unit is an IDR slice (type 5).
inline bool annexBHasIdr(const uint8_t* d, size_t n) {
    if (!d) return false;
    size_t lim = n < 128 ? n : 128;
    for (size_t i = 0; i + 3 < lim; ++i) {
        if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1) {
            if ((d[i + 3] & 0x1F) == 5) return true;
            i += 2;
        }
    }
    return false;
}

enum {
    kPicInfoSize = 0x500,    // the struct libnmsdk reads (min 0x4e8), zeroed then filled
    kMaxSurfaces = 16,       // decoder surfaces configured (CConfVideo +0x2c); 16 refs max in the G98 decoder
    kMaxRefEntries = 16,     // DPB entries in the picture info (0x35c + i * 0x18)
    kMaxNalsPerPicture = 256
};

// Picture-info offsets. All fields are little-endian dwords unless noted.
enum PicInfoOffset {
    kOffFlags = 0x010,             // bit0 is_reference, bit2 field_pic, bit3 bottom_field (always 0 here)
    kOffSeqScalingPresent = 0x030,
    kOffLog2MaxFrameNumM4 = 0x154,
    kOffPocType = 0x158,
    kOffLog2MaxPocLsbM4 = 0x15c,
    kOffDeltaPocAlwaysZero = 0x160,
    kOffFrameMbsOnly = 0x170,
    kOffMbAdaptiveFf = 0x174,
    kOffDirect8x8 = 0x178,
    kOffEntropyCoding = 0x180,
    kOffBottomFieldPocPresent = 0x184,
    kOffNumRefIdxL0M1 = 0x1fc,
    kOffNumRefIdxL1M1 = 0x200,
    kOffWeightedPred = 0x204,
    kOffWeightedBipredIdc = 0x208,
    kOffPicInitQpM26 = 0x20c,
    kOffChromaQpOffset = 0x210,
    kOffDeblockingPresent = 0x214,
    kOffConstrainedIntra = 0x218,
    kOffRedundantPicCntPresent = 0x21c,
    kOffTransform8x8 = 0x220,
    kOffPicScalingPresent = 0x224,
    kOffSecondChromaQpOffset = 0x348,
    kOffTopPoc = 0x354,
    kOffBottomPoc = 0x358,
    kOffRefs = 0x35c,              // + i * kRefStride
    kRefStride = 0x18,             // +0 slot, +4 flags (bit0 top ref, bit1 bottom ref), +8 u8 long term,
                                   // +0xc frame_idx, +0x10 top POC, +0x14 bottom POC
    kOffNumRefFrames = 0x4dc,
    kOffFrameNum = 0x4e0,
    kOffSliceCount = 0x4e4
};

// Little-endian dword access to a picture-info buffer (same bytes on the host and on x86).
void put32(uint8_t* b, unsigned off, uint32_t v);
uint32_t get32(const uint8_t* b, unsigned off);

// ---- Annex-B ---------------------------------------------------------------------------------------------------------
struct NalUnit {
    const uint8_t* start;   // first byte of the start code (00 00 01 or 00 00 00 01)
    size_t size;            // start code + NAL bytes, trailing zero bytes removed
    size_t scLen;           // 3 or 4
    uint8_t type;           // nal_unit_type
};
// Splits a buffer into NAL units. Bytes before the first start code are ignored.
void splitAnnexB(const uint8_t* d, size_t n, std::vector<NalUnit>& out);

// ---- RBSP bit reader (emulation prevention bytes removed by the caller) ----------------------------------------------
class BitReader {
public:
    BitReader(const uint8_t* d, size_t n) : d_(d), n_(n), pos_(0), err_(false) {}
    uint32_t u(unsigned bits);
    uint32_t ue();
    int32_t se();
    bool flag() { return u(1) != 0; }
    bool error() const { return err_; }
    bool moreRbspData() const;   // 7.2: something before the rbsp_stop_one_bit
private:
    const uint8_t* d_;
    size_t n_;
    size_t pos_;
    bool err_;
};
// NAL payload (after the 1-byte header) -> RBSP, at most maxOut bytes (headers only need the start).
void unescapeRbsp(const uint8_t* p, size_t n, std::vector<uint8_t>& out, size_t maxOut);

// ---- parameter sets ---------------------------------------------------------------------------------------------------
struct Sps {
    bool valid;
    unsigned id, profileIdc, levelIdc, constraintFlags;
    unsigned log2MaxFrameNum;          // 4..16
    unsigned pocType;                  // 0..2
    unsigned log2MaxPocLsb;            // type 0
    bool deltaPicOrderAlwaysZero;      // type 1
    int offsetForNonRefPic, offsetForTopToBottomField;
    unsigned numRefFramesInPocCycle;
    int offsetForRefFrame[255];
    unsigned maxNumRefFrames;
    bool gapsAllowed;
    unsigned widthMbs, heightMbs;      // frame size in macroblocks
    bool frameMbsOnly, mbAdaptiveFf, direct8x8;
    unsigned cropLeft, cropRight, cropTop, cropBottom;   // in pixels
    unsigned width() const { return widthMbs * 16; }
    unsigned height() const { return heightMbs * 16; }
    unsigned visibleWidth() const { return width() - cropLeft - cropRight; }
    unsigned visibleHeight() const { return height() - cropTop - cropBottom; }
};
struct Pps {
    bool valid;
    unsigned id, spsId;
    bool entropyCabac, bottomFieldPocPresent;
    unsigned numRefIdxL0DefaultM1, numRefIdxL1DefaultM1;
    bool weightedPred;
    unsigned weightedBipredIdc;
    int picInitQpM26, picInitQsM26, chromaQpOffset, secondChromaQpOffset;
    bool deblockingPresent, constrainedIntra, redundantPicCntPresent, transform8x8;
};
// Return NULL on success, else a reason. *unsupported = the stream uses a feature this decoder rejects for good.
const char* parseSps(const uint8_t* nal, size_t n, Sps& s, bool* unsupported);
const char* parsePps(const uint8_t* nal, size_t n, Pps& p, bool* unsupported);   // nal = from the NAL header byte

struct SliceHeader {
    unsigned nalType, nalRefIdc;
    unsigned firstMb, sliceType, ppsId, frameNum, idrPicId;
    unsigned pocLsb;
    int deltaPocBottom, deltaPoc0, deltaPoc1;
    unsigned redundantPicCnt;
    bool noOutputOfPriorPics, longTermReference, adaptiveMarking;
    struct Mmco { unsigned op, diffPicNumsM1, longTermPicNum, longTermFrameIdx, maxLongTermFrameIdxP1; };
    std::vector<Mmco> mmco;
    bool idr() const { return nalType == 5; }
};
// pps / sps tables indexed by id (sizes 256 / 32).
const char* parseSliceHeader(const uint8_t* nal, size_t n, const Pps* ppsTab, const Sps* spsTab, SliceHeader& h,
                             bool* unsupported);

// ---- decoder state ----------------------------------------------------------------------------------------------------
struct Picture {   // Decoder::next hands it over field by field (swap of the vectors): a new field goes there too
    uint8_t info[kPicInfoSize];            // libnmsdk picture info
    std::vector<uint8_t> bits;             // slice NAL units, start codes kept, back to back
    std::vector<uint32_t> sliceOff, sliceLen;
    int slot;                              // target surface slot (index into the caller's surface table)
    unsigned frameNum;
    int topPoc, bottomPoc;
    bool idr, ref;
    unsigned refCount;                     // DPB entries filled in info
    unsigned long index;                   // pictures output since construction
    unsigned width, height;                // coded size (multiple of 16) of the active SPS
    unsigned visibleWidth, visibleHeight;
};

struct RefPic {
    bool used, longTerm;
    int slot;
    unsigned frameNum;
    unsigned longTermIdx;
    int topPoc, bottomPoc;
};

class Decoder {
public:
    explicit Decoder(unsigned surfaces = kMaxSurfaces);

    // A new session: parameter sets, references and slots forgotten; waits for an IDR (no keyframe request).
    void reset();
    // Complete NAL units (any number). Finished pictures are queued for next().
    void feed(const uint8_t* d, size_t n);
    // End of an access unit (end of a phone message, end of file): the picture being collected is finished.
    void endAu();
    bool next(Picture& out);

    // The caller could not decode the last picture (VideoDecode error, stream not ready): references dropped, wait for
    // the next IDR, keyframe wanted.
    void decodeFailed(const char* why);
    // The caller wants a fresh start at the next IDR (stream created late...).
    // ask = false: wait for the next IDR without flagging a keyframe request (the stream-creation gate is closed:
    // an IDR would be dropped too, so asking the phone now only cycles its video focus for nothing).
    void requestIdr(const char* why, bool ask = true);

    bool keyframeWanted() const { return kfWanted_; }
    void clearKeyframeWanted() { kfWanted_ = false; }
    const char* unsupported() const { return unsupported_; }   // NULL, or why this stream cannot be decoded here

    // Slot bookkeeping (tests / logs).
    unsigned refsInUse() const;
    unsigned slotsInUse() const;      // refs + the protected (last output) slot
    const RefPic* refs() const { return dpb_; }

    struct Stats {
        unsigned long pictures, errors, redundantSkipped;
    };
    const Stats& stats() const { return st_; }

private:
    struct Cur {
        bool open;
        SliceHeader first, last;
        int spsId, ppsId;
        Picture pic;
        bool bad;           // a slice of this picture was bad: drop it
        const char* badWhy;
    };

    void onNal(const NalUnit& nu);
    void finishPicture();
    bool newPicture(const SliceHeader& a, const SliceHeader& b, const Sps& s) const;
    void error(const char* why);
    void fail(const char* why);   // unsupported: permanent
    void flushRefs();
    int allocSlot() const;    // least recently used free slot (see lastUse_)
    void computePoc(const Sps& s, const SliceHeader& h, int* top, int* bottom);
    bool markReferences(const Sps& s, const SliceHeader& h, int slot, int top, int bottom, bool* mmco5);
    void fillInfo(Picture& p, const Sps& s, const Pps& pp, const SliceHeader& h);

    unsigned surfaces_;
    Sps sps_[32];
    Pps pps_[256];
    bool active_;
    unsigned activeSpsId_;
    Cur cur_;
    std::vector<Picture> out_;
    RefPic dpb_[kMaxRefEntries];
    int protected_;            // slot of the last output picture (may be on screen): never reused for the next one
    // Round robin over the free slots: lastUse_[s] = value of useSeq_ when slot s was last a decode target (0 = never).
    // The G98 orders a decode into a surface after the last mixer render that read it (GPU semaphore on the surface),
    // and that render waits for a stream buffer from the compositor. Picking
    // the most recently used free slot (0/1/0/1 with one reference) chains every decode to the previous picture's
    // display; the least recently used one leaves surfaces - refs - 1 pictures of slack. Kept across reset(): the
    // surfaces' GPU history does not end with a session.
    unsigned long lastUse_[kMaxSurfaces];
    unsigned long useSeq_;
    bool waitIdr_, kfWanted_;
    const char* unsupported_;
    // POC / frame_num state (8.2.1)
    unsigned prevRefFrameNum_, prevFrameNum_;
    int prevPocMsb_, prevPocLsb_;
    int prevFrameNumOffset_;
    bool prevHadMmco5_;
    int curFrameNumOffset_, curPocMsb_;   // computePoc() results for the picture being finished
    int lastPoc_;
    bool havePrev_;
    int maxLongTermIdx_;      // -1 = no long-term frame indices
    unsigned maxSlotsUsed_;
    unsigned long index_;
    Stats st_;
    std::vector<NalUnit> nals_;
    std::vector<uint8_t> rbsp_;
};

} // namespace h264nv
} // namespace nbt

#endif
