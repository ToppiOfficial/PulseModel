// writeanim.cpp - the .mdl's animations and sequences, and the .ani blocks. Block order and alignment are load-bearing.

#include "write/mdlbuffer.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "common/diagnostic.h"
#include "math/compressed.h"
#include "strcompat.h"

namespace pulse::writer::detail {

static bool CheckedInt16Offset(ptrdiff_t diff, const char* kind, const std::string& animName,
                        std::string* err, int16_t& out) {
    if (diff < 0 || diff > std::numeric_limits<int16_t>::max()) {
        if (err)
            *err = "animation \"" + animName + "\": " + kind + " offset (" +
                   std::to_string(diff) + ") exceeds 32767 bytes - use $sectionframes";
        return false;
    }
    out = static_cast<int16_t>(diff);
    return true;
}

// Writes the three RLE streams from `first` and points `ptrs` at them; an empty stream gets offset 0.
static bool WriteValueStreams(const cm::AnimChannels& channels, int first,
                              fmt::mstudioanim_valueptr_t* ptrs, uint16_t*& cursor,
                              const char* kind, const std::string& animName, std::string* err) {
    for (int k = 0; k < 3; k++) {
        const int channel = first + k;
        if (channels.num[channel] == 0) {
            ptrs->offset[k] = 0;
            continue;
        }

        if (!CheckedInt16Offset(
                reinterpret_cast<uint8_t*>(cursor) - reinterpret_cast<uint8_t*>(ptrs), kind,
                animName, err, ptrs->offset[k]))
            return false;
        for (int n = 0; n < channels.num[channel]; n++)
            *cursor++ = channels.data[channel][n];
    }
    return true;
}

// ---------------------------------------------------------------------------
// WriteRLEAnimationData
// ---------------------------------------------------------------------------
static bool WriteRLEAnimationData(cm::CompiledModel& m, cm::Anim& srcanim, Buf& buf, int w,
                           std::string* err) {
    int numbones = static_cast<int>(m.bones.size());

    fmt::mstudio_rle_anim_t* destanim = buf.Reserve<fmt::mstudio_rle_anim_t>();
    destanim->bone = 255;

    fmt::mstudio_rle_anim_t* prevanim = nullptr;

    for (int j = 0; j < numbones; j++) {
        destanim->flags = 0;
        cm::AnimChannels& psrcdata = srcanim.anim[w][j];

        const bool hasScale =
            psrcdata.num[6] != 0 || psrcdata.num[7] != 0 || psrcdata.num[8] != 0;

        if (psrcdata.num[0] + psrcdata.num[1] + psrcdata.num[2] + psrcdata.num[3] +
                psrcdata.num[4] + psrcdata.num[5] == 0 && !hasScale) {
            continue; // no animation, skip
        }

        destanim->bone = static_cast<uint8_t>(j);

        if (srcanim.flags & fmt::STUDIO_DELTA)
            destanim->flags |= fmt::STUDIO_ANIM_DELTA;

        if ((srcanim.numframes == 1) ||
            (psrcdata.num[0] <= 2 && psrcdata.num[1] <= 2 && psrcdata.num[2] <= 2 &&
             psrcdata.num[3] <= 2 && psrcdata.num[4] <= 2 && psrcdata.num[5] <= 2 &&
             psrcdata.num[6] <= 2 && psrcdata.num[7] <= 2 && psrcdata.num[8] <= 2)) {
            // constant over the section: raw values
            int iFrame = w * srcanim.sectionframes;
            if (iFrame > srcanim.numframes - 1)
                iFrame = srcanim.numframes - 1;
            if (psrcdata.num[3] != 0 || psrcdata.num[4] != 0 || psrcdata.num[5] != 0) {
                pm::Quaternion q;
                pm::AngleQuaternion(srcanim.sanim[iFrame][j].rot, q);
                pm::Quaternion64 q64;
                q64.Set(q);
                memcpy(buf.p(), &q64, sizeof(q64));
                buf.pos += sizeof(q64);
                destanim->flags |= fmt::STUDIO_ANIM_RAWROT2;
            }
            if (psrcdata.num[0] != 0 || psrcdata.num[1] != 0 || psrcdata.num[2] != 0) {
                pm::Vector48 v48;
                v48.Set(srcanim.sanim[iFrame][j].pos);
                memcpy(buf.p(), &v48, sizeof(v48));
                buf.pos += sizeof(v48);
                destanim->flags |= fmt::STUDIO_ANIM_RAWPOS;
            }
            if (hasScale) {
                pm::Vector48 v48;
                v48.Set(srcanim.sanim[iFrame][j].scale);
                memcpy(buf.p(), &v48, sizeof(v48));
                buf.pos += sizeof(v48);
                destanim->flags |= fmt::STUDIO_ANIM_RAWSCALE;
            }
        } else {
            // valueptr blocks: rot valueptr always first
            fmt::mstudioanim_valueptr_t* rotvptr = buf.Reserve<fmt::mstudioanim_valueptr_t>();
            fmt::mstudioanim_valueptr_t* posvptr = nullptr;
            if (psrcdata.num[0] != 0 || psrcdata.num[1] != 0 || psrcdata.num[2] != 0)
                posvptr = buf.Reserve<fmt::mstudioanim_valueptr_t>();
            fmt::mstudioanim_valueptr_t* scalevptr = nullptr;
            if (hasScale)
                scalevptr = buf.Reserve<fmt::mstudioanim_valueptr_t>();

            uint16_t* destanimvalue = reinterpret_cast<uint16_t*>(buf.p());
            uint16_t* cursor = destanimvalue;

            if (!WriteValueStreams(psrcdata, 3, rotvptr, cursor, "rotation valueptr", srcanim.name,
                                   err))
                return false;
            destanim->flags |= fmt::STUDIO_ANIM_ANIMROT;

            if (posvptr) {
                if (!WriteValueStreams(psrcdata, 0, posvptr, cursor, "position valueptr",
                                       srcanim.name, err))
                    return false;
                destanim->flags |= fmt::STUDIO_ANIM_ANIMPOS;
            }

            if (scalevptr) {
                if (!WriteValueStreams(psrcdata, 6, scalevptr, cursor, "scale valueptr",
                                       srcanim.name, err))
                    return false;
                destanim->flags |= fmt::STUDIO_ANIM_ANIMSCALE;
            }
            buf.pos += (cursor - destanimvalue) * sizeof(uint16_t);
        }

        prevanim = destanim;
        if (!CheckedInt16Offset(buf.p() - reinterpret_cast<uint8_t*>(destanim),
                                "RLE bone nextoffset", srcanim.name, err, destanim->nextoffset))
            return false;
        destanim = buf.Reserve<fmt::mstudio_rle_anim_t>();
    }

    if (prevanim)
        prevanim->nextoffset = 0;

    buf.Align4();
    return true;
}

// ---------------------------------------------------------------------------
// WriteFrameAnimationData - the frame-major encoding used by
// demand-loaded animation. Instead of one RLE stream per bone, a section is a
// per-bone flag byte array + a block of values that never change + a fixed
// framelength stride repeated per frame, so the engine can seek to a frame
// without decoding the ones before it.
// ---------------------------------------------------------------------------
static void WriteFrameAnimationData(cm::CompiledModel& m, cm::Anim& srcanim, Buf& buf, int w) {
    const int numbones = static_cast<int>(m.bones.size());

    fmt::mstudio_frame_anim_t* destframeanim = buf.Reserve<fmt::mstudio_frame_anim_t>();

    uint8_t* flag = buf.p();
    buf.pos += numbones * sizeof(uint8_t);
    buf.Align4();

    destframeanim->constantsoffset =
        static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(destframeanim));
    int framelength = 0;
    int iFrame = w * srcanim.sectionframes;
    if (iFrame > srcanim.numframes - 1)
        iFrame = srcanim.numframes - 1;

    for (int j = 0; j < numbones; j++) {
        const cm::AnimChannels& psrcdata = srcanim.anim[w][j];

        if (psrcdata.num[3] == 0 && psrcdata.num[4] == 0 && psrcdata.num[5] == 0) {
            // no rotation on this bone in this section
        } else if (psrcdata.num[3] <= 2 && psrcdata.num[4] <= 2 && psrcdata.num[5] <= 2) {
            flag[j] |= fmt::STUDIO_FRAME_CONST_ROT2;
            pm::Quaternion q;
            pm::AngleQuaternion(srcanim.sanim[iFrame][j].rot, q);
            pm::Quaternion48S q48s;
            q48s.Set(q);
            memcpy(buf.p(), &q48s, sizeof(q48s));
            buf.pos += sizeof(q48s);
        } else {
            flag[j] |= fmt::STUDIO_FRAME_ANIM_ROT2;
            framelength += static_cast<int>(sizeof(pm::Quaternion48S));
        }

        if (psrcdata.num[0] == 0 && psrcdata.num[1] == 0 && psrcdata.num[2] == 0) {
            // no translation on this bone in this section
        } else if (psrcdata.num[0] <= 2 && psrcdata.num[1] <= 2 && psrcdata.num[2] <= 2) {
            if (m.animblockHighRes) {
                flag[j] |= fmt::STUDIO_FRAME_CONST_POS2;
                CopyV3(*reinterpret_cast<fmt::Vector3*>(buf.p()), srcanim.sanim[iFrame][j].pos);
                buf.pos += sizeof(fmt::Vector3);
            } else {
                flag[j] |= fmt::STUDIO_FRAME_CONST_POS;
                pm::Vector48 v48;
                v48.Set(srcanim.sanim[iFrame][j].pos);
                memcpy(buf.p(), &v48, sizeof(v48));
                buf.pos += sizeof(v48);
            }
        } else {
            if (m.animblockHighRes) {
                flag[j] |= fmt::STUDIO_FRAME_ANIM_POS2;
                framelength += static_cast<int>(sizeof(fmt::Vector3));
            } else {
                flag[j] |= fmt::STUDIO_FRAME_ANIM_POS;
                framelength += static_cast<int>(sizeof(pm::Vector48));
            }
        }
    }

    buf.Align4();

    destframeanim->frameoffset =
        static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(destframeanim));
    destframeanim->framelength = framelength;

    // sections overlap by one frame: the last frame of section w is also the
    // first of section w+1, so a blend across the seam has both ends
    int iStartFrame = 0;
    int iEndFrame = srcanim.numframes - 1;
    if (srcanim.sectionframes > 0) {
        iStartFrame = std::min(w * srcanim.sectionframes, srcanim.numframes - 1);
        iEndFrame = std::min((w + 1) * srcanim.sectionframes, srcanim.numframes - 1);
    }

    for (iFrame = iStartFrame; iFrame <= iEndFrame; iFrame++) {
        for (int j = 0; j < numbones; j++) {
            if (flag[j] & fmt::STUDIO_FRAME_ANIM_ROT2) {
                pm::Quaternion q;
                pm::AngleQuaternion(srcanim.sanim[iFrame][j].rot, q);
                pm::Quaternion48S q48s;
                q48s.Set(q);
                memcpy(buf.p(), &q48s, sizeof(q48s));
                buf.pos += sizeof(q48s);
            }

            if (flag[j] & fmt::STUDIO_FRAME_ANIM_POS) {
                pm::Vector48 v48;
                v48.Set(srcanim.sanim[iFrame][j].pos);
                memcpy(buf.p(), &v48, sizeof(v48));
                buf.pos += sizeof(v48);
            } else if (flag[j] & fmt::STUDIO_FRAME_ANIM_POS2) {
                CopyV3(*reinterpret_cast<fmt::Vector3*>(buf.p()), srcanim.sanim[iFrame][j].pos);
                buf.pos += sizeof(fmt::Vector3);
            }
        }
    }

    buf.Align4();
}

// ---------------------------------------------------------------------------
// WriteIkErrors: rule array + ALIGN4, then per rule the
// compressed error header + streams + raw attachment string. Every offset is
// rule-relative, so this works in either the .mdl or the .ani buffer.
// ---------------------------------------------------------------------------
// A frame index as a fraction of the clip; a one-frame clip has no span, so the
// caller supplies the stored value.
static float FrameFraction(int frame, int numframes, float oneFrameValue) {
    return numframes > 1 ? frame / (numframes - 1.0f) : oneFrameValue;
}

static bool WriteIkErrors(cm::Anim& srcanim, Buf& buf, std::string* err) {
    if (srcanim.ikrules.empty())
        return true;

    fmt::mstudioikrule_t* pikruledata = reinterpret_cast<fmt::mstudioikrule_t*>(buf.p());
    buf.pos += srcanim.ikrules.size() * sizeof(fmt::mstudioikrule_t);
    buf.Align4();

    for (size_t j = 0; j < srcanim.ikrules.size(); j++) {
        const cm::IkRule& rule = srcanim.ikrules[j];
        fmt::mstudioikrule_t* pikrule = &pikruledata[j];

        pikrule->index = rule.index;
        pikrule->chain = rule.chain;
        pikrule->bone = rule.bone;
        pikrule->type = rule.type;
        pikrule->slot = rule.slot;
        CopyV3(pikrule->pos, rule.pos);
        CopyQ(pikrule->q, rule.q);
        pikrule->height = rule.height;
        pikrule->floor = rule.floor;
        pikrule->radius = rule.radius;

        pikrule->start = FrameFraction(rule.start, srcanim.numframes, 0.0f);
        pikrule->peak = FrameFraction(rule.peak, srcanim.numframes, 0.0f);
        pikrule->tail = FrameFraction(rule.tail, srcanim.numframes, 1.0f);
        pikrule->end = FrameFraction(rule.end, srcanim.numframes, 1.0f);
        pikrule->contact = FrameFraction(rule.contact, srcanim.numframes, 0.0f);
        pikrule->iStart = rule.start;

        // skip the compressed header if there's no IK data
        int k = 0;
        for (; k < 6; k++)
            if (rule.errorData.numanim[k])
                break;
        if (k == 6)
            continue;

        pikrule->compressedikerrorindex =
            static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(pikrule));
        fmt::mstudiocompressedikerror_t* pCompressed =
            reinterpret_cast<fmt::mstudiocompressedikerror_t*>(buf.p());
        buf.pos += sizeof(fmt::mstudiocompressedikerror_t);

        for (k = 0; k < 6; k++) {
            pCompressed->scale[k] = rule.errorData.scale[k];
            if (!CheckedInt16Offset(buf.p() - reinterpret_cast<uint8_t*>(pCompressed),
                                    "IK error", srcanim.name, err, pCompressed->offset[k]))
                return false;
            size_t size = rule.errorData.numanim[k] * sizeof(uint16_t);
            if (size)
                memcpy(buf.p(), rule.errorData.data[k].data(), size);
            buf.pos += size;
        }

        if (!rule.attachment.empty()) {
            // raw string, NOT the string table
            size_t size = rule.attachment.size() + 1;
            memcpy(buf.p(), rule.attachment.c_str(), size);
            pikrule->szattachmentindex =
                static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(pikrule));
            buf.pos += size;
        }

        buf.Align4();
    }
    return true;
}

// ---------------------------------------------------------------------------
// WriteLocalHierarchy: rule array + ALIGN4, then per rule the compressed pose
// header + streams. Offsets are rule-relative, so either buffer works.
// ---------------------------------------------------------------------------
static bool WriteLocalHierarchy(cm::Anim& srcanim, Buf& buf, std::string* err) {
    if (srcanim.localhierarchy.empty())
        return true;

    fmt::mstudiolocalhierarchy_t* pData =
        reinterpret_cast<fmt::mstudiolocalhierarchy_t*>(buf.p());
    buf.pos += srcanim.localhierarchy.size() * sizeof(*pData);
    buf.Align4();

    for (size_t j = 0; j < srcanim.localhierarchy.size(); j++) {
        const cm::LocalHierarchy& rule = srcanim.localhierarchy[j];
        fmt::mstudiolocalhierarchy_t* pHierarchy = &pData[j];

        pHierarchy->iBone = rule.bone;
        pHierarchy->iNewParent = rule.newparent;
        pHierarchy->start = FrameFraction(rule.start, srcanim.numframes, 0.0f);
        pHierarchy->peak = FrameFraction(rule.peak, srcanim.numframes, 0.0f);
        pHierarchy->tail = FrameFraction(rule.tail, srcanim.numframes, 1.0f);
        pHierarchy->end = FrameFraction(rule.end, srcanim.numframes, 1.0f);
        pHierarchy->iStart = rule.start;

        int k = 0;
        for (; k < 6; k++)
            if (rule.localData.numanim[k])
                break;
        if (k == 6)
            continue;

        pHierarchy->localanimindex =
            static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(pHierarchy));
        fmt::mstudiocompressedikerror_t* pCompressed =
            reinterpret_cast<fmt::mstudiocompressedikerror_t*>(buf.p());
        buf.pos += sizeof(*pCompressed);

        for (k = 0; k < 6; k++) {
            pCompressed->scale[k] = rule.localData.scale[k];
            if (!CheckedInt16Offset(buf.p() - reinterpret_cast<uint8_t*>(pCompressed),
                                    "local hierarchy", srcanim.name, err, pCompressed->offset[k]))
                return false;
            size_t size = rule.localData.numanim[k] * sizeof(uint16_t);
            if (size)
                memcpy(buf.p(), rule.localData.data[k].data(), size);
            buf.pos += size;
        }

        buf.Align4();
    }
    return true;
}

// ---------------------------------------------------------------------------
// WriteAnimationData: route each section of one animation to
// either the .mdl (local) or the .ani (demand loaded), and record where it
// landed in the section table. `ext` is null when there is no .ani at all.
// ---------------------------------------------------------------------------
static bool WriteAnimationData(cm::CompiledModel& m, cm::Anim& srcanim,
                        fmt::mstudioanimdesc_t* destanimdesc, size_t destanimOff, Buf& local,
                        Buf* ext, fmt::mstudioanimsections_t* pSections, std::string* err) {
    const int animblocksize = m.animblocksize;

    for (int w = 0; w < srcanim.numsections; w++) {
        bool bUseExtData = false;
        Buf* pBuf = &local;

        if (ext && !srcanim.disableAnimblocks &&
            !((w * srcanim.sectionframes < srcanim.numNostallFrames) &&
              srcanim.isFirstSectionLocal)) {
            pBuf = ext;
            bUseExtData = true;
        }

        const size_t startSection = pBuf->pos;

        // with `highres` a demand-loaded model uses the frame-major encoding
        // throughout - including the clips that stayed local. It has no room for bone scale.
        if (ext && m.animblockHighRes && !(srcanim.flags & fmt::STUDIO_BONESCALE)) {
            srcanim.flags |= fmt::STUDIO_FRAMEANIM;
            destanimdesc->flags |= fmt::STUDIO_FRAMEANIM;
        }

        if (srcanim.flags & fmt::STUDIO_FRAMEANIM) {
            WriteFrameAnimationData(m, srcanim, *pBuf, w);
        } else {
            if (!WriteRLEAnimationData(m, srcanim, *pBuf, w, err))
                return false;
        }

        const size_t sectionBytes = pBuf->pos - startSection;
        if (animblocksize > 0 && sectionBytes > static_cast<size_t>(animblocksize))
            pulse::diag::Warnf("animation \"%s\" section %d is %zu bytes, over the %d-byte "
                        "block size - use shorter animations or a larger $animblocksize\n",
                        srcanim.name.c_str(), w, sectionBytes, animblocksize);

        if (pSections) {
            if (bUseExtData) {
                if (g_animblocks.count &&
                    pBuf->pos - g_animblocks.blocks[g_animblocks.count - 1].start >
                        static_cast<size_t>(animblocksize))
                    g_animblocks.Advance(startSection);

                pSections[w].animblock = static_cast<int32_t>(g_animblocks.count - 1);
                pSections[w].animindex = static_cast<int32_t>(
                    startSection - g_animblocks.blocks[g_animblocks.count - 1].start);
            } else {
                pSections[w].animblock = 0;
                pSections[w].animindex = static_cast<int32_t>(startSection - destanimOff);
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// WriteAnimations
// ---------------------------------------------------------------------------
bool WriteAnimations(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m, Buf* blockBuf,
                     std::string* err) {
    fmt::mstudioanimdesc_t* panimdesc = reinterpret_cast<fmt::mstudioanimdesc_t*>(buf.p());
    phdr->numlocalanim = static_cast<int32_t>(m.anims.size());
    phdr->localanimindex = static_cast<int32_t>(buf.pos);
    buf.pos += m.anims.size() * sizeof(fmt::mstudioanimdesc_t);
    buf.Align4();

    // the .ani write head. blockBuf->pos is rewound to it per animation and runs ahead as that
    // animation's data is written; it only catches up once the animation is fully placed.
    size_t blockData = blockBuf ? blockBuf->pos : 0;

    for (size_t i = 0; i < m.anims.size(); i++) {
        cm::Anim& srcanim = m.anims[i];
        fmt::mstudioanimdesc_t* destanim = &panimdesc[i];

        g_strings.Add(buf, destanim, &destanim->sznameindex, srcanim.name.c_str());

        destanim->baseptr =
            static_cast<int32_t>(buf.start() - reinterpret_cast<uint8_t*>(destanim));
        destanim->fps = srcanim.fps;
        destanim->flags = srcanim.flags;
        destanim->sectionframes = srcanim.sectionframes;
        destanim->numframes = srcanim.numframes;

        fmt::mstudioanimsections_t* pSections = nullptr;
        if (srcanim.numsections > 1) {
            destanim->sectionindex =
                static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(destanim));
            pSections = reinterpret_cast<fmt::mstudioanimsections_t*>(buf.p());
            buf.pos += srcanim.numsections * sizeof(fmt::mstudioanimsections_t);
        }

        // align all animation data to cache line boundaries
        buf.Align16();
        if (blockBuf)
            blockData = (blockData + 15) & ~size_t(15);

        // allocate the first real block on the first animation
        if (blockBuf && g_animblocks.count == 0)
            g_animblocks.Open(blockData);

        // block zero is relative to this animdesc
        const size_t destanimOff = reinterpret_cast<uint8_t*>(destanim) - buf.start();
        g_animblocks.blocks[0].start = destanimOff;

        // pBlockEnd: the .ani cursor for THIS animation, rewound to the block
        // write head each time round
        if (blockBuf)
            blockBuf->pos = blockData;

        size_t pAnimData = 0, pIkData = 0, pHierData = 0;

        // !blockBuf is redundant with disableAnimblocks (ResolveAnimBlockPolicy
        // sets it for every clip when there is no .ani) - stated so the else
        // branch's blockBuf dereferences are locally provable
        if (!blockBuf || srcanim.disableAnimblocks || srcanim.isFirstSectionLocal) {
            destanim->animblock = 0;
            pAnimData = buf.pos;
            if (!WriteAnimationData(m, srcanim, destanim, destanimOff, buf, blockBuf, pSections,
                                    err))
                return false;
            pIkData = buf.pos;
            if (!WriteIkErrors(srcanim, buf, err))
                return false;
            pHierData = buf.pos;
            if (!WriteLocalHierarchy(srcanim, buf, err))
                return false;
        } else {
            pAnimData = blockBuf->pos;
            if (!WriteAnimationData(m, srcanim, destanim, destanimOff, buf, blockBuf, pSections,
                                    err))
                return false;
            // sections already advanced the block table past what they wrote,
            // so don't let the tail check move it again
            if (destanim->sectionindex)
                blockData = blockBuf->pos;
            destanim->animblock = static_cast<int32_t>(g_animblocks.count - 1);
            pIkData = blockBuf->pos;
            if (!WriteIkErrors(srcanim, *blockBuf, err))
                return false;
            pHierData = blockBuf->pos;
            if (!WriteLocalHierarchy(srcanim, *blockBuf, err))
                return false;
        }

        if (blockBuf && blockData != blockBuf->pos &&
            blockBuf->pos - g_animblocks.blocks[g_animblocks.count - 1].start >
                static_cast<size_t>(m.animblocksize)) {
            g_animblocks.Advance(blockData);
            destanim->animblock = static_cast<int32_t>(g_animblocks.count - 1);
        }

        destanim->animindex = static_cast<int32_t>(
            pAnimData - g_animblocks.blocks[destanim->animblock].start);

        if (!srcanim.ikrules.empty()) {
            destanim->numikrules = static_cast<int32_t>(srcanim.ikrules.size());
            // block 0 is animdesc-relative, a real block is file-relative, and
            // they live in different header fields
            const int32_t off = static_cast<int32_t>(
                pIkData - g_animblocks.blocks[destanim->animblock].start);
            if (destanim->animblock == 0)
                destanim->ikruleindex = off;
            else
                destanim->animblockikruleindex = off;
        }

        if (!srcanim.localhierarchy.empty()) {
            destanim->numlocalhierarchy = static_cast<int32_t>(srcanim.localhierarchy.size());
            destanim->localhierarchyindex = static_cast<int32_t>(
                pHierData - g_animblocks.blocks[destanim->animblock].start);
        }

        if (g_animblocks.count) {
            g_animblocks.blocks[g_animblocks.count - 1].end = blockBuf->pos;
            blockData = blockBuf->pos;
        }
    }

    // movement keys: one mstudiomovement_t per extracted
    // motion segment. angle is the Z rotation in DEGREES.
    for (size_t i = 0; i < m.anims.size(); i++) {
        const cm::Anim& anim = m.anims[i];
        fmt::mstudioanimdesc_t* pdesc = &panimdesc[i];
        pdesc->nummovements = static_cast<int32_t>(anim.piecewisemove.size());
        if (!pdesc->nummovements)
            continue;
        pdesc->movementindex =
            static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(pdesc));
        fmt::mstudiomovement_t* pmove =
            reinterpret_cast<fmt::mstudiomovement_t*>(buf.p());
        buf.pos += anim.piecewisemove.size() * sizeof(*pmove);
        buf.Align4();
        for (size_t j = 0; j < anim.piecewisemove.size(); j++) {
            const cm::LinearMove& mv = anim.piecewisemove[j];
            pmove[j].endframe = mv.endframe;
            pmove[j].motionflags = mv.flags;
            pmove[j].v0 = mv.v0;
            pmove[j].v1 = mv.v1;
            pmove[j].angle = mv.rot.z * (180.0f / pm::kPiF);
            CopyV3(pmove[j].vector, mv.vector);
            CopyV3(pmove[j].position, mv.pos);
        }
    }

    // zero frames only exist for demand-loaded animation:
    // they stand in for a block that has not arrived yet, so with everything
    // local there is nothing to stand in for.
    if (!blockBuf)
        return true;

    // which bones get cached. With no $bonesaveframe the writer picks: roots
    // (whose position IS the model's placement) plus any bone that travels far
    // enough for a frozen position to read as a bug. Rotation is always kept.
    const int numbones = static_cast<int>(m.bones.size());
    if (m.boneSaveFrames.empty()) {
        for (int j = 0; j < numbones; j++) {
            const pm::Vector3& r = m.bones[j].posrange;
            if (m.bones[j].parent == -1 ||
                std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z) >= m.minZeroFramePosDelta)
                m.bones[j].flags |= fmt::BONE_HAS_SAVEFRAME_POS;
            m.bones[j].flags |= m.zeroFramesHighres ? fmt::BONE_HAS_SAVEFRAME_ROT64
                                                    : fmt::BONE_HAS_SAVEFRAME_ROT32;
        }
    } else {
        for (const cm::BoneSaveFrame& bsf : m.boneSaveFrames) {
            int j = -1;
            for (int b = 0; b < numbones; b++)
                if (_stricmp(m.bones[b].name.c_str(), bsf.name.c_str()) == 0) {
                    j = b;
                    break;
                }
            if (j == -1) {
                // the bone was collapsed or never existed - stock studiomdl errors out here; a
                // warning keeps the model compiling
                pulse::diag::Warnf("unknown $bonesaveframe \"%s\"\n", bsf.name.c_str());
                continue;
            }
            if (bsf.savePos)
                m.bones[j].flags |= fmt::BONE_HAS_SAVEFRAME_POS;
            if (bsf.saveRot)
                m.bones[j].flags |= m.zeroFramesHighres ? fmt::BONE_HAS_SAVEFRAME_ROT64
                                                        : fmt::BONE_HAS_SAVEFRAME_ROT32;
            else if (bsf.saveRot64)
                m.bones[j].flags |= fmt::BONE_HAS_SAVEFRAME_ROT64;
        }
    }

    // patch the already-written bone table
    fmt::mstudiobone_t* pbones =
        reinterpret_cast<fmt::mstudiobone_t*>(buf.start() + phdr->boneindex);
    for (int j = 0; j < numbones; j++)
        pbones[j].flags |= m.bones[j].flags;

    buf.Align4();

    for (size_t i = 0; i < m.anims.size(); i++) {
        cm::Anim& anim = m.anims[i];
        fmt::mstudioanimdesc_t* destanim = &panimdesc[i];
        if (destanim->animblock == 0)
            continue;

        destanim->zeroframeindex =
            static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(destanim));

        // sample up to maxZeroFrames poses, spread `zeroframespan` frames
        // apart, over at most the first 27 frames of the clip
        int k = std::min(destanim->numframes - 1, 9);
        if (destanim->flags & fmt::STUDIO_LOOPING)
            k = std::min((destanim->numframes - 1) / 2, k);
        destanim->zeroframespan = static_cast<int16_t>(k);
        if (k > 2)
            destanim->zeroframecount =
                static_cast<int16_t>(std::min((destanim->numframes - 1) / k, 3));
        if (destanim->zeroframecount < 1)
            destanim->zeroframecount = 1;
        destanim->zeroframecount =
            std::min<int16_t>(destanim->zeroframecount, static_cast<int16_t>(m.maxZeroFrames));

        for (int j = 0; j < numbones; j++) {
            const int32_t bflags = m.bones[j].flags;
            if (bflags & fmt::BONE_HAS_SAVEFRAME_POS) {
                for (int n = 0; n < destanim->zeroframecount; n++) {
                    pm::Vector48 v48;
                    v48.Set(anim.sanim[destanim->zeroframespan * n][j].pos);
                    memcpy(buf.p(), &v48, sizeof(v48));
                    buf.pos += sizeof(v48);
                }
            }
            if (bflags & fmt::BONE_HAS_SAVEFRAME_ROT64) {
                for (int n = 0; n < destanim->zeroframecount; n++) {
                    pm::Quaternion q;
                    pm::AngleQuaternion(anim.sanim[destanim->zeroframespan * n][j].rot, q);
                    pm::Quaternion64 q64;
                    q64.Set(q);
                    memcpy(buf.p(), &q64, sizeof(q64));
                    buf.pos += sizeof(q64);
                }
            } else if (bflags & fmt::BONE_HAS_SAVEFRAME_ROT32) {
                for (int n = 0; n < destanim->zeroframecount; n++) {
                    pm::Quaternion q;
                    pm::AngleQuaternion(anim.sanim[destanim->zeroframespan * n][j].rot, q);
                    pm::Quaternion32 q32;
                    q32.Set(q);
                    memcpy(buf.p(), &q32, sizeof(q32));
                    buf.pos += sizeof(q32);
                }
            }
        }
        buf.Align4();

        // the ik rule timings, re-read from wherever the full rules landed -
        // the .mdl for a local animation, the .ani buffer otherwise
        if (destanim->numikrules) {
            fmt::mstudioikrulezeroframe_t* pdestikrule =
                reinterpret_cast<fmt::mstudioikrulezeroframe_t*>(buf.p());
            destanim->ikrulezeroframeindex =
                static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(destanim));
            buf.pos += sizeof(*pdestikrule) * destanim->numikrules;

            const fmt::mstudioikrule_t* psrcikrule =
                destanim->ikruleindex
                    ? reinterpret_cast<const fmt::mstudioikrule_t*>(
                          reinterpret_cast<uint8_t*>(destanim) + destanim->ikruleindex)
                    : reinterpret_cast<const fmt::mstudioikrule_t*>(
                          blockBuf->start() + g_animblocks.blocks[destanim->animblock].start +
                          destanim->animblockikruleindex);

            // the block copy keeps the rule's slot/chain and stores the four frames as half floats
            for (int j = 0; j < destanim->numikrules; j++) {
                const auto& from = psrcikrule[j];
                auto& to = pdestikrule[j];

                to.slot = static_cast<int16_t>(from.slot);
                to.chain = static_cast<int16_t>(from.chain);
                to.start.SetFloat(from.start);
                to.peak.SetFloat(from.peak);
                to.tail.SetFloat(from.tail);
                to.end.SetFloat(from.end);
            }
        }
        buf.Align4();
    }

    buf.Align4();
    return true;
}

// A sequence's text goes inside one "mdlkeyvalue { }" block. Text that already
// opens with that key, as decompiled scripts carry, is written as it is.
static std::string WrapSequenceKeyValues(const std::string& text) {
    static const std::string kKey = "mdlkeyvalue";

    size_t start = text.find_first_not_of(" \t\r\n");
    if (start != std::string::npos && text[start] == '"') start++;
    if (start != std::string::npos && text.size() > start + kKey.size() &&
        _strnicmp(text.c_str() + start, kKey.c_str(), kKey.size()) == 0) {
        const char next = text[start + kKey.size()];
        if (next == '"' || next == '{' || std::isspace(static_cast<unsigned char>(next)))
            return text;
    }

    std::string wrapped = kKey + "\n{\n" + text;
    if (wrapped.back() != '\n') wrapped += '\n';
    return wrapped + "}\n";
}

// ---------------------------------------------------------------------------
// WriteSequenceInfo
// ---------------------------------------------------------------------------
void WriteSequenceInfo(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m) {
    int numbones = static_cast<int>(m.bones.size());

    phdr->activitylistversion = 0;
    phdr->eventsindexed = 0;

    fmt::mstudioseqdesc_t* pseqdesc = reinterpret_cast<fmt::mstudioseqdesc_t*>(buf.p());
    phdr->numlocalseq = static_cast<int32_t>(m.sequences.size());
    phdr->localseqindex = static_cast<int32_t>(buf.pos);
    buf.pos += m.sequences.size() * sizeof(fmt::mstudioseqdesc_t);

    size_t prevWeightOffset = 0; // offset of the newest written weight block
    bool havePrevWeights = false;
    std::vector<std::vector<float>> writtenWeights; // per written block
    std::vector<size_t> writtenWeightOffsets;

    for (size_t i = 0; i < m.sequences.size(); i++, pseqdesc++) {
        cm::Sequence& seq = m.sequences[i];
        uint8_t* pSequenceStart = reinterpret_cast<uint8_t*>(pseqdesc);

        g_strings.Add(buf, pseqdesc, &pseqdesc->szlabelindex, seq.name.c_str());
        g_strings.Add(buf, pseqdesc, &pseqdesc->szactivitynameindex, seq.activityname.c_str());

        pseqdesc->baseptr = static_cast<int32_t>(buf.start() - pSequenceStart);
        pseqdesc->flags = seq.flags;
        pseqdesc->numblends = seq.numblends;
        pseqdesc->groupsize[0] = seq.groupsize[0];
        pseqdesc->groupsize[1] = seq.groupsize[1];
        pseqdesc->paramindex[0] = seq.paramindex[0];
        pseqdesc->paramstart[0] = seq.paramstart[0];
        pseqdesc->paramend[0] = seq.paramend[0];
        pseqdesc->paramindex[1] = seq.paramindex[1];
        pseqdesc->paramstart[1] = seq.paramstart[1];
        pseqdesc->paramend[1] = seq.paramend[1];

        // posekeys: only when the grid has a blend axis;
        // groupsize[0] floats from param0 then groupsize[1] from param1
        if (seq.groupsize[0] > 1 || seq.groupsize[1] > 1) {
            pseqdesc->posekeyindex = static_cast<int32_t>(buf.p() - pSequenceStart);
            float* pk = reinterpret_cast<float*>(buf.p());
            buf.pos += (seq.groupsize[0] + seq.groupsize[1]) * sizeof(float);
            int nk = 0;
            for (int j = 0; j < seq.groupsize[0]; j++, nk++)
                pk[nk] = (j < static_cast<int>(seq.param0.size())) ? seq.param0[j] : 0.0f;
            for (int j = 0; j < seq.groupsize[1]; j++, nk++)
                pk[nk] = (j < static_cast<int>(seq.param1.size())) ? seq.param1[j] : 0.0f;
        }

        pseqdesc->activity = seq.activity;
        pseqdesc->actweight = seq.actweight;
        CopyV3(pseqdesc->bbmin, seq.bmin);
        CopyV3(pseqdesc->bbmax, seq.bmax);
        pseqdesc->fadeintime = seq.fadeintime;
        pseqdesc->fadeouttime = seq.fadeouttime;
        // entryphase/exitphase are deliberately NOT written: stock studiomdl's assignments are
        // commented out, so stock always leaves both at 0 even when the script sets `exitphase`.
        // the engine never sees a value here.
        pseqdesc->localentrynode = seq.entrynode;
        pseqdesc->localexitnode = seq.exitnode;
        pseqdesc->nodeflags = seq.nodeflags;

        // events. The frame is stored as a cycle fraction of
        // blend anim 0's last frame; the compile stage already rejected a frame
        // past it. A numeric name is an old-style id, anything else is written
        // by name with NEW_EVENT_STYLE.
        pseqdesc->numevents = static_cast<int32_t>(seq.events.size());
        pseqdesc->eventindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        {
            fmt::mstudioevent_t* pevent =
                reinterpret_cast<fmt::mstudioevent_t*>(buf.p());
            buf.pos += seq.events.size() * sizeof(fmt::mstudioevent_t);
            int lastframe = 0;
            if (!seq.animIndices.empty() && seq.animIndices[0] >= 0)
                lastframe = m.anims[seq.animIndices[0]].numframes - 1;
            for (size_t j = 0; j < seq.events.size(); j++) {
                const cm::SeqEvent& ev = seq.events[j];
                pevent[j].cycle =
                    lastframe > 0 ? ev.frame / static_cast<float>(lastframe) : 0.0f;
                if (isdigit(static_cast<unsigned char>(ev.name[0]))) {
                    pevent[j].event = atoi(ev.name.c_str());
                    pevent[j].type = 0;
                    pevent[j].szeventindex = 0;
                } else {
                    g_strings.Add(buf, &pevent[j], &pevent[j].szeventindex,
                                  ev.name.c_str());
                    pevent[j].type = fmt::NEW_EVENT_STYLE;
                }
                // options is a fixed char[64]; strncpy zero-fills when shorter,
                // a 64-char string fills it with no trailing null
                strncpy(pevent[j].options, ev.options.c_str(),
                        sizeof(pevent[j].options));
            }
        }
        buf.Align4();

        pseqdesc->numikrules = seq.numikrules;

        // autolayers: frame values convert to cycle fractions of THIS sequence's first anim, unless
        // STUDIO_AL_POSE (raw pose units). A one-frame anim divides by 1; stock studiomdl writes
        // NaN/inf, and a NaN layer cycle makes the engine sample a multi-frame layer out of bounds.
        pseqdesc->numautolayers = static_cast<int32_t>(seq.autolayers.size());
        pseqdesc->autolayerindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        {
            fmt::mstudioautolayer_t* pautolayer =
                reinterpret_cast<fmt::mstudioautolayer_t*>(buf.p());
            buf.pos += seq.autolayers.size() * sizeof(fmt::mstudioautolayer_t);
            int panim00frames = 1;
            if (!seq.animIndices.empty() && seq.animIndices[0] >= 0)
                panim00frames = m.anims[seq.animIndices[0]].numframes;
            for (size_t j = 0; j < seq.autolayers.size(); j++) {
                const cm::AutoLayer& al = seq.autolayers[j];
                pautolayer[j].iSequence = static_cast<int16_t>(al.sequence);
                pautolayer[j].iPose = static_cast<int16_t>(al.pose);
                pautolayer[j].flags = al.flags;
                if (!(al.flags & fmt::STUDIO_AL_POSE)) {
                    float denom = static_cast<float>(std::max(panim00frames - 1, 1));
                    pautolayer[j].start = al.start / denom;
                    pautolayer[j].peak = al.peak / denom;
                    pautolayer[j].tail = al.tail / denom;
                    pautolayer[j].end = al.end / denom;
                } else {
                    pautolayer[j].start = al.start;
                    pautolayer[j].peak = al.peak;
                    pautolayer[j].tail = al.tail;
                    pautolayer[j].end = al.end;
                }
            }
        }

        // boneweights, deduped against previously written blocks
        {
            size_t matchOffset = 0;
            bool matched = false;
            size_t pweight = 0;
            for (size_t k = 0; k < writtenWeights.size(); k++) {
                if (writtenWeightOffsets[k] > pweight) {
                    pweight = writtenWeightOffsets[k];
                    size_t j = 0;
                    for (; j < static_cast<size_t>(numbones); j++)
                        if (seq.weight[j] != writtenWeights[k][j])
                            break;
                    if (j == static_cast<size_t>(numbones)) {
                        matched = true;
                        matchOffset = writtenWeightOffsets[k];
                        break;
                    }
                }
            }
            if (!matched) {
                float* pw = reinterpret_cast<float*>(buf.p());
                pseqdesc->weightlistindex = static_cast<int32_t>(buf.p() - pSequenceStart);
                size_t off = buf.pos;
                buf.pos += numbones * sizeof(float);
                for (int j = 0; j < numbones; j++)
                    pw[j] = seq.weight[j];
                writtenWeights.push_back(seq.weight);
                writtenWeightOffsets.push_back(off);
            } else {
                pseqdesc->weightlistindex =
                    static_cast<int32_t>(matchOffset - (pSequenceStart - buf.start()));
            }
        }

        // iklocks
        pseqdesc->numiklocks = static_cast<int32_t>(seq.iklocks.size());
        pseqdesc->iklockindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        {
            fmt::mstudioiklock_t* piklock = reinterpret_cast<fmt::mstudioiklock_t*>(buf.p());
            buf.pos += seq.iklocks.size() * sizeof(fmt::mstudioiklock_t);
            buf.Align4();
            for (size_t j = 0; j < seq.iklocks.size(); j++) {
                piklock[j].chain = seq.iklocks[j].chain;
                piklock[j].flPosWeight = seq.iklocks[j].flPosWeight;
                piklock[j].flLocalQWeight = seq.iklocks[j].flLocalQWeight;
            }
        }

        // blend anim index shorts
        int16_t* blends = reinterpret_cast<int16_t*>(buf.p());
        pseqdesc->animindexindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        buf.pos += seq.groupsize[0] * seq.groupsize[1] * sizeof(int16_t);
        buf.Align4();
        for (int j = 0; j < seq.groupsize[0]; j++) {
            for (int k = 0; k < seq.groupsize[1]; k++) {
                int offset = k * seq.groupsize[0] + j;
                int idx = offset < static_cast<int>(seq.animIndices.size())
                              ? seq.animIndices[offset] : -1;
                blends[offset] = static_cast<int16_t>(idx >= 0 ? idx : 0);
            }
        }

        pseqdesc->cycleposeindex = seq.cycleposeindex;

        // seq keyvalues (WriteSeqKeyValues): the wrapped text plus a
        // null terminator counted in the size
        pseqdesc->keyvalueindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        pseqdesc->keyvaluesize = 0;
        if (!seq.keyvalues.empty()) {
            const std::string text = WrapSequenceKeyValues(seq.keyvalues);
            memcpy(buf.p(text.size() + 1), text.data(), text.size());
            buf.p()[text.size()] = 0;
            pseqdesc->keyvaluesize = static_cast<int32_t>(text.size()) + 1;
            buf.pos += pseqdesc->keyvaluesize;
        }
        buf.Align4();

        // activity modifiers
        pseqdesc->numactivitymodifiers =
            static_cast<int32_t>(seq.activitymodifiers.size());
        pseqdesc->activitymodifierindex =
            static_cast<int32_t>(buf.p() - pSequenceStart);
        {
            fmt::mstudioactivitymodifier_t* pmod =
                reinterpret_cast<fmt::mstudioactivitymodifier_t*>(buf.p());
            buf.pos += seq.activitymodifiers.size() * sizeof(*pmod);
            for (size_t j = 0; j < seq.activitymodifiers.size(); j++)
                g_strings.Add(buf, &pmod[j], &pmod[j].sznameindex,
                              seq.activitymodifiers[j].c_str());
        }
        buf.Align4();

        // animtags. `tag` stays 0 - it is resolved at runtime.
        pseqdesc->numanimtags = static_cast<int32_t>(seq.animtags.size());
        pseqdesc->animtagindex = static_cast<int32_t>(buf.p() - pSequenceStart);
        {
            fmt::mstudioanimtag_t* ptag =
                reinterpret_cast<fmt::mstudioanimtag_t*>(buf.p());
            buf.pos += seq.animtags.size() * sizeof(*ptag);
            for (size_t j = 0; j < seq.animtags.size(); j++) {
                ptag[j].cycle = seq.animtags[j].cycle;
                g_strings.Add(buf, &ptag[j], &ptag[j].sztagindex,
                              seq.animtags[j].name.c_str());
            }
        }

        pseqdesc->rootDriverIndex = seq.rootDriverBone;
        buf.Align4();
    }

    // transition graph: an int per node name, then the
    // numnodes^2 byte matrix
    const int numxnodes = static_cast<int>(m.xnodenames.size());
    int32_t* pxnodename = reinterpret_cast<int32_t*>(buf.p());
    phdr->localnodenameindex = static_cast<int32_t>(buf.pos);
    buf.pos += numxnodes * sizeof(int32_t);
    buf.Align4();
    for (int i = 0; i < numxnodes; i++)
        g_strings.Add(buf, phdr, &pxnodename[i], m.xnodenames[i].c_str());

    phdr->numlocalnodes = numxnodes;
    phdr->localnodeindex = static_cast<int32_t>(buf.pos);
    if (numxnodes) {
        memcpy(buf.p(m.xnode.size()), m.xnode.data(), m.xnode.size());
        buf.pos += m.xnode.size();
    }
    buf.Align4();
}

} // namespace pulse::writer::detail
