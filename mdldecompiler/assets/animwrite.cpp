// animwrite.cpp - rebuilds one animation clip per local animation, as a DMX or
// - on -smdanimation - as an SMD.
//
// The clip is compressed in the .mdl (or demand-loaded from the .ani) in one of
// two encodings, both undone here:
//
//   RLE     - a per-bone chain of mstudio_rle_anim_t. A channel is either a raw
//             constant or an mstudioanimvalue_t run-length stream of int16s,
//             which are offsets from the bone's bind pose scaled by its
//             posscale/rotscale.
//   FRAMEANIM - a per-bone flag byte array, a block of values that never change,
//             then a fixed stride per frame. Values are absolute, no scaling.
//
// Either container holds the same thing: a frame is the parent-relative
// position + rotation that comes out of either encoding, so nothing is lost on
// the way through. DMX is the default; SMD stays for a tool that only reads it.

#include "assets/animwrite.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <system_error>
#include <vector>

#include "apioutput.h"
#include "assets/dmxwrite.h"
#include "math/compressed.h"

namespace mdldecompiler {
namespace {

using Pose = AnimPose;

bool g_smd = false;

// A block of animation data plus the bounds it has to stay inside. Sections may
// live in the .mdl or in the .ani, so both files come through here.
struct Block {
    const char* base = nullptr;
    const char* end = nullptr;

    template <typename T>
    const T* At(const void* from, int32_t off, int count = 1) const {
        const char* p = static_cast<const char*>(from) + off;
        if (p < base || p > end || sizeof(T) * static_cast<size_t>(count) >
                                       static_cast<size_t>(end - p))
            return nullptr;
        return reinterpret_cast<const T*>(p);
    }
};

// studio.h ExtractAnimValue: the stream is (valid, total) headers each followed
// by `valid` int16s. A frame past `valid` but inside `total` holds the last
// value; a frame past `total` moves on to the next header.
float ExtractAnimValue(const Block& blk, const fm::mstudioanimvalue_t* p, int frame) {
    for (int guard = 0; guard < 1024; ++guard) {
        if (!blk.At<fm::mstudioanimvalue_t>(p, 0))
            return 0.0f;
        const int total = p->num.total, valid = p->num.valid;
        if (total == 0)
            return 0.0f;
        if (frame < total) {
            const int k = (valid > frame) ? frame + 1 : valid;
            const fm::mstudioanimvalue_t* v = blk.At<fm::mstudioanimvalue_t>(p, k * 2);
            return v ? static_cast<float>(v->value) : 0.0f;
        }
        frame -= total;
        p += valid + 1;
    }
    return 0.0f;
}

// One RLE section -> `out` for the frames it covers. `local` is the frame
// relative to the section's own start.
void DecodeRle(const Block& blk, const char* sect, const fm::mstudiobone_t* bones, int numbones,
               bool delta, int local, std::vector<Pose>& out) {
    const char* p = sect;
    for (int guard = 0; guard <= numbones; ++guard) {
        const auto* e = blk.At<fm::mstudio_rle_anim_t>(p, 0);
        if (!e)
            return;
        if (e->bone >= numbones) {
            if (e->nextoffset == 0)
                return;
            p += e->nextoffset;
            continue;
        }
        const fm::mstudiobone_t& b = bones[e->bone];
        Pose& o = out[e->bone];
        const char* d = p + sizeof(fm::mstudio_rle_anim_t);

        // rotation always comes first, raw or as a value-pointer block
        const fm::mstudioanim_valueptr_t* rotv = nullptr;
        if (e->flags & fm::STUDIO_ANIM_RAWROT2) {
            if (const auto* raw = blk.At<char>(d, 0, sizeof(pm::Quaternion64))) {
                pm::Quaternion64 q;
                std::memcpy(&q, raw, sizeof(q));
                pm::QuaternionAngles(q.Get(), o.rot);
            }
            d += sizeof(pm::Quaternion64);
        } else if (e->flags & fm::STUDIO_ANIM_RAWROT) {
            if (const auto* q = blk.At<pm::Quaternion48>(d, 0))
                pm::QuaternionAngles(q->Get(), o.rot);
            d += sizeof(pm::Quaternion48);
        } else if (e->flags & fm::STUDIO_ANIM_ANIMROT) {
            rotv = blk.At<fm::mstudioanim_valueptr_t>(d, 0);
            d += sizeof(fm::mstudioanim_valueptr_t);
        }

        const fm::mstudioanim_valueptr_t* posv = nullptr;
        if (e->flags & fm::STUDIO_ANIM_RAWPOS) {
            if (const auto* v = blk.At<pm::Vector48>(d, 0))
                o.pos = v->Get();
            d += sizeof(pm::Vector48);
        } else if (e->flags & fm::STUDIO_ANIM_ANIMPOS) {
            posv = blk.At<fm::mstudioanim_valueptr_t>(d, 0);
            d += sizeof(fm::mstudioanim_valueptr_t);
        }

        const fm::mstudioanim_valueptr_t* scalev = nullptr;
        if (e->flags & fm::STUDIO_ANIM_RAWSCALE) {
            if (const auto* v = blk.At<pm::Vector48>(d, 0))
                o.scale = v->Get();
        } else if (e->flags & fm::STUDIO_ANIM_ANIMSCALE) {
            scalev = blk.At<fm::mstudioanim_valueptr_t>(d, 0);
        }

        // A stream value is an offset from the bone's STORED pos/rot in scale
        // units; a delta clip has no bind pose to offset from, so it seeds at
        // zero. The stored pair, not the poseToBone-derived one LocalPoses
        // hands the script and the DMX rig - an obfuscated file can hold a
        // decoy there, and the engine still decodes against it, so substituting
        // the real pose here contorts every clip.
        for (int k = 0; k < 3 && rotv; ++k) {
            if (!rotv->offset[k])
                continue;
            const auto* s = blk.At<fm::mstudioanimvalue_t>(rotv, rotv->offset[k]);
            if (!s)
                continue;
            (&o.rot.x)[k] = (delta ? 0.0f : (&b.rot.x)[k]) +
                            ExtractAnimValue(blk, s, local) * (&b.rotscale.x)[k];
        }
        for (int k = 0; k < 3 && posv; ++k) {
            if (!posv->offset[k])
                continue;
            const auto* s = blk.At<fm::mstudioanimvalue_t>(posv, posv->offset[k]);
            if (!s)
                continue;
            (&o.pos.x)[k] = (delta ? 0.0f : (&b.pos.x)[k]) +
                            ExtractAnimValue(blk, s, local) * (&b.posscale.x)[k];
        }
        for (int k = 0; k < 3 && scalev; ++k) {
            if (!scalev->offset[k])
                continue;
            if (const auto* s = blk.At<fm::mstudioanimvalue_t>(scalev, scalev->offset[k]))
                (&o.scale.x)[k] =
                    1.0f + ExtractAnimValue(blk, s, local) * fm::STUDIO_ANIM_SCALE_STEP;
        }

        if (e->nextoffset == 0)
            return;
        p += e->nextoffset;
    }
}

// One STUDIO_FRAMEANIM section. Values are absolute, so the bind pose is only
// the fallback for a bone the section says nothing about.
void DecodeFrameAnim(const Block& blk, const char* sect, int numbones, int local,
                     std::vector<Pose>& out) {
    const auto* fa = blk.At<fm::mstudio_frame_anim_t>(sect, 0);
    if (!fa)
        return;
    const uint8_t* flags = blk.At<uint8_t>(fa, sizeof(fm::mstudio_frame_anim_t), numbones);
    if (!flags)
        return;

    auto rot = [&](const char* d, Pose& o, uint8_t f) -> int {
        if (f & fm::STUDIO_FRAME_CONST_ROT2 || f & fm::STUDIO_FRAME_ANIM_ROT2) {
            if (const auto* q = blk.At<pm::Quaternion48S>(d, 0))
                pm::QuaternionAngles(q->Get(), o.rot);
            return sizeof(pm::Quaternion48S);
        }
        if (f & fm::STUDIO_FRAME_CONST_ROT || f & fm::STUDIO_FRAME_ANIM_ROT) {
            if (const auto* q = blk.At<pm::Quaternion48>(d, 0))
                pm::QuaternionAngles(q->Get(), o.rot);
            return sizeof(pm::Quaternion48);
        }
        return 0;
    };
    auto pos = [&](const char* d, Pose& o, uint8_t f) -> int {
        if (f & fm::STUDIO_FRAME_CONST_POS2 || f & fm::STUDIO_FRAME_ANIM_POS2) {
            if (const auto* v = blk.At<pm::Vector3>(d, 0))
                o.pos = *v;
            return sizeof(pm::Vector3);
        }
        if (f & fm::STUDIO_FRAME_CONST_POS || f & fm::STUDIO_FRAME_ANIM_POS) {
            if (const auto* v = blk.At<pm::Vector48>(d, 0))
                o.pos = v->Get();
            return sizeof(pm::Vector48);
        }
        return 0;
    };

    const char* c = reinterpret_cast<const char*>(fa) + fa->constantsoffset;
    for (int j = 0; j < numbones; ++j) {
        const uint8_t f = flags[j] & (fm::STUDIO_FRAME_CONST_ROT | fm::STUDIO_FRAME_CONST_ROT2 |
                                      fm::STUDIO_FRAME_CONST_POS | fm::STUDIO_FRAME_CONST_POS2);
        c += rot(c, out[j], f);
        c += pos(c, out[j], f);
    }

    const char* fr = reinterpret_cast<const char*>(fa) + fa->frameoffset +
                     static_cast<size_t>(fa->framelength) * local;
    for (int j = 0; j < numbones; ++j) {
        const uint8_t f = flags[j] & (fm::STUDIO_FRAME_ANIM_ROT | fm::STUDIO_FRAME_ANIM_ROT2 |
                                      fm::STUDIO_FRAME_ANIM_POS | fm::STUDIO_FRAME_ANIM_POS2);
        fr += rot(fr, out[j], f);
        fr += pos(fr, out[j], f);
    }
}

// All frames of one clip, in the space the .mdl stores them. Returns false when
// a section lives in a .ani that is missing or short.
bool DecodeAnim(const Mdl& m, const fm::mstudioanimdesc_t& a, const fm::mstudiobone_t* bones,
                int numbones, const Block& local, const Block& ext,
                const fm::mstudioanimblock_t* blocks, int numblocks,
                std::vector<std::vector<Pose>>& frames) {
    const int numframes = a.numframes > 0 ? a.numframes : 1;
    const bool delta = (a.flags & fm::STUDIO_DELTA) != 0;
    const bool frameanim = (a.flags & fm::STUDIO_FRAMEANIM) != 0;

    const fm::mstudioanimsections_t* sections =
        a.sectionframes > 0 ? m.At<fm::mstudioanimsections_t>(&a, a.sectionindex,
                                                              numframes / a.sectionframes + 2)
                            : nullptr;

    frames.assign(static_cast<size_t>(numframes),
                  std::vector<Pose>(static_cast<size_t>(numbones)));
    for (int f = 0; f < numframes; ++f) {
        std::vector<Pose>& out = frames[f];
        for (int j = 0; j < numbones; ++j)
            out[j] = delta ? Pose{} : Pose{bones[j].pos, bones[j].rot};
        // STUDIO_ALLZEROS is a clip the compiler found to be nothing but the
        // bind pose; it carries no data at all and rebuilds from the skeleton.
        if (a.flags & fm::STUDIO_ALLZEROS)
            continue;

        int block = a.animblock, index = a.animindex, sect = 0;
        if (sections) {
            sect = f / a.sectionframes;
            block = sections[sect].animblock;
            index = sections[sect].animindex;
        }

        const Block* blk = &local;
        const char* base = nullptr;
        if (block == 0) {
            base = reinterpret_cast<const char*>(&a) + index;
        } else if (ext.base && blocks && block < numblocks) {
            blk = &ext;
            base = ext.base + blocks[block].datastart + index;
        } else {
            return false;
        }
        if (!blk->At<char>(base, 0))
            return false;

        const int localFrame = sections ? f - sect * a.sectionframes : f;
        if (frameanim)
            DecodeFrameAnim(*blk, base, numbones, localFrame, out);
        else
            DecodeRle(*blk, base, bones, numbones, delta, localFrame, out);
    }
    return true;
}

// Undo motion extraction. `walkframe` strips the root's travel out of the frames
// and banks it as a piecewise path, so the SMD has to walk again or a recompile
// re-extracts nothing. Movement key k stores the CUMULATIVE pose at its end
// frame, so the segment's own step is prev^-1 * cur, replayed across the segment
// on the stored velocity ramp. Estimated, not exact: the `LQ` quadratic path
// replays as that same ramp, which matches at the ends and drifts in the middle.
void RestoreMotion(const Mdl& m, const fm::mstudioanimdesc_t& a, const fm::mstudiobone_t* bones,
                   int numbones, std::vector<std::vector<Pose>>& frames) {
    const fm::mstudiomovement_t* mv =
        m.At<fm::mstudiomovement_t>(&a, a.movementindex, a.nummovements);
    if (!mv || a.nummovements <= 0 || frames.empty())
        return;
    const int last = static_cast<int>(frames.size()) - 1;

    pm::matrix3x4 prev, ident;
    pm::AngleMatrix(pm::RadianEuler{0.0f, 0.0f, 0.0f}, pm::Vector3{0.0f, 0.0f, 0.0f}, ident);
    prev = ident;
    std::vector<pm::matrix3x4> adj(frames.size(), ident);

    int start = 0;
    for (int k = 0; k < a.nummovements; ++k) {
        pm::matrix3x4 cur;
        pm::AngleMatrix(pm::RadianEuler{0.0f, 0.0f, mv[k].angle * pm::kPiF / 180.0f},
                        mv[k].position, cur);
        pm::RadianEuler srot;
        pm::Vector3 spos;
        pm::MatrixAngles(pm::ConcatTransforms(pm::MatrixInvert(prev), cur), srot, spos);
        const float slen = std::sqrt(spos.x * spos.x + spos.y * spos.y + spos.z * spos.z);
        const pm::Vector3 dir =
            slen > 0.0f ? pm::Vector3{spos.x / slen, spos.y / slen, spos.z / slen}
                        : pm::Vector3{0.0f, 0.0f, 0.0f};

        const int end = std::min(mv[k].endframe, last);
        const float n = static_cast<float>(end - start);
        for (int f = start; n > 0.0f && f <= end; ++f) {
            const float t = (f - start) / n;
            const float d = mv[k].v0 * t + 0.5f * (mv[k].v1 - mv[k].v0) * t * t;
            pm::matrix3x4 step;
            pm::AngleMatrix(pm::RadianEuler{srot.x * t, srot.y * t, srot.z * t},
                            pm::Vector3{dir.x * d, dir.y * d, dir.z * d}, step);
            adj[static_cast<size_t>(f)] = pm::ConcatTransforms(prev, step);
        }
        prev = cur;
        start = std::min(mv[k].endframe, last);
    }
    // the tail past the last key keeps the final adjustment, as the extractor did
    for (int f = start + 1; f <= last; ++f)
        adj[static_cast<size_t>(f)] = prev;

    for (int f = 0; f <= last; ++f) {
        for (int j = 0; j < numbones; ++j) {
            if (bones[j].parent >= 0)
                continue;
            pm::matrix3x4 bm;
            pm::AngleMatrix(frames[f][j].rot, frames[f][j].pos, bm);
            pm::MatrixAngles(pm::ConcatTransforms(adj[static_cast<size_t>(f)], bm),
                             frames[f][j].rot, frames[f][j].pos);
        }
    }
}

// studiomdl re-bakes a delta clip's IK touch error against anims[0], not the
// clip's own subtract base. This finds the non-delta clip whose frame-0 pose,
// used as that base, reproduces the stored error, so shipping it as anims[0]
// makes the re-bake match. Returns false when no delta clip carries a touch rule
// or no candidate reproduces the error - then the ordinary base is kept.
bool RecoverIkBase(const Mdl& m, const std::string& mdlPath, std::vector<pm::Vector3>& outPos,
                   std::vector<pm::RadianEuler>& outRot) {
    const fm::studiohdr_t& h = *m.hdr;
    const auto* descs = m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    const auto* bones = m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    const auto* chains = m.At<fm::mstudioikchain_t>(m.buf.data(), h.ikchainindex, h.numikchains);
    if (!descs || !bones || h.numlocalanim <= 0 || h.numbones <= 0)
        return false;

    std::vector<char> ani;
    const auto* blocks =
        m.At<fm::mstudioanimblock_t>(m.buf.data(), h.animblockindex, h.numanimblocks);
    if (blocks && h.numanimblocks > 1)
        ReadWhole(StripExt(mdlPath) + ".ani", ani);
    const Block local{m.buf.data(), m.buf.data() + m.buf.size()};
    const Block ext{ani.empty() ? nullptr : ani.data(),
                    ani.empty() ? nullptr : ani.data() + ani.size()};

    auto chainEnd = [&](int c) -> int {
        if (!chains || c < 0 || c >= h.numikchains)
            return -1;
        const auto* links =
            m.At<fm::mstudioiklink_t>(&chains[c], chains[c].linkindex, chains[c].numlinks);
        return (links && chains[c].numlinks >= 3) ? links[2].bone : -1;
    };

    struct Target {
        int clip, touch, hand, start, end;
        const fm::mstudioikrule_t* rule;
        Block blk;
    };
    std::vector<Target> targets;
    for (int i = 0; i < h.numlocalanim; ++i) {
        const auto& a = descs[i];
        if ((a.flags & fm::STUDIO_OVERRIDE) || !(a.flags & fm::STUDIO_DELTA))
            continue;
        const fm::mstudioikrule_t* rules =
            m.At<fm::mstudioikrule_t>(&a, a.ikruleindex, a.numikrules);
        Block rblk = local;
        if (!rules) {
            rules = m.BlockIkRules(a);
            rblk = ext;
        }
        if (!rules)
            continue;
        for (int r = 0; r < a.numikrules; ++r) {
            const int hand = chainEnd(rules[r].chain);
            // bone -1 is a bone-less `touch ""`: its error is the hand in model space
            if (rules[r].type != fm::IK_SELF || rules[r].compressedikerrorindex == 0 || hand < 0 ||
                rules[r].bone < -1 || rules[r].bone >= h.numbones)
                continue;
            targets.push_back({i, rules[r].bone, hand,
                               static_cast<int>(CycleFrame(rules[r].start, a.numframes)),
                               static_cast<int>(CycleFrame(rules[r].end, a.numframes)), &rules[r],
                               rblk});
        }
    }
    if (targets.empty())
        return false;

    std::map<int, std::vector<std::vector<Pose>>> clipFrames;
    for (const auto& t : targets)
        if (!clipFrames.count(t.clip))
            DecodeAnim(m, descs[t.clip], bones, h.numbones, local, ext, blocks, h.numanimblocks,
                       clipFrames[t.clip]);

    auto storedError = [&](const Target& t, int frame, pm::Vector3& ep, pm::RadianEuler& er) -> bool {
        const auto* cie =
            t.blk.At<fm::mstudiocompressedikerror_t>(t.rule, t.rule->compressedikerrorindex);
        if (!cie)
            return false;
        float v[6] = {0, 0, 0, 0, 0, 0};
        for (int c = 0; c < 6; ++c) {
            if (!cie->offset[c])
                continue;
            const auto* s = t.blk.At<fm::mstudioanimvalue_t>(cie, cie->offset[c]);
            if (s)
                v[c] = ExtractAnimValue(t.blk, s, frame - t.start) * cie->scale[c];
        }
        ep = {v[0], v[1], v[2]};
        er = {v[3], v[4], v[5]};
        return true;
    };

    double best = 1e30;
    int bestCmp = 0;
    for (int cand = 0; cand < h.numlocalanim; ++cand) {
        if (descs[cand].flags & (fm::STUDIO_OVERRIDE | fm::STUDIO_DELTA))
            continue;
        std::vector<std::vector<Pose>> cf;
        if (!DecodeAnim(m, descs[cand], bones, h.numbones, local, ext, blocks, h.numanimblocks,
                        cf) ||
            cf.empty())
            continue;
        const std::vector<Pose>& base = cf[0];
        double score = 0;
        int cmp = 0;
        for (const auto& t : targets) {
            auto it = clipFrames.find(t.clip);
            if (it == clipFrames.end() || it->second.empty())
                continue;
            const auto& df = it->second;
            for (int fr : {t.start, (t.start + t.end) / 2, t.end}) {
                if (fr < 0 || fr >= static_cast<int>(df.size()))
                    continue;
                std::vector<pm::matrix3x4> world(static_cast<size_t>(h.numbones));
                for (int b = 0; b < h.numbones; ++b) {
                    pm::Quaternion qb, qd, q3;
                    pm::AngleQuaternion(base[b].rot, qb);
                    pm::AngleQuaternion(df[fr][b].rot, qd);
                    pm::QuaternionMA(qb, 1.0f, qd, q3);
                    pm::RadianEuler e3;
                    pm::QuaternionAngles(q3, e3);
                    const pm::Vector3 p3{base[b].pos.x + df[fr][b].pos.x,
                                         base[b].pos.y + df[fr][b].pos.y,
                                         base[b].pos.z + df[fr][b].pos.z};
                    pm::matrix3x4 mm;
                    pm::AngleMatrix(e3, p3, mm);
                    world[b] = bones[b].parent < 0
                                   ? mm
                                   : pm::ConcatTransforms(world[bones[b].parent], mm);
                }
                const pm::matrix3x4 loc =
                    t.touch < 0 ? world[t.hand]
                                : pm::ConcatTransforms(pm::MatrixInvert(world[t.touch]), world[t.hand]);
                pm::RadianEuler cr;
                pm::Vector3 cp;
                pm::MatrixAngles(loc, cr, cp);
                pm::Vector3 ep;
                pm::RadianEuler er;
                if (!storedError(t, fr, ep, er))
                    continue;
                pm::Quaternion qc, qe;
                pm::AngleQuaternion(cr, qc);
                pm::AngleQuaternion(er, qe);
                const double dq =
                    1.0 - std::fabs(qc.x * qe.x + qc.y * qe.y + qc.z * qe.z + qc.w * qe.w);
                const double dp = (cp.x - ep.x) * (cp.x - ep.x) + (cp.y - ep.y) * (cp.y - ep.y) +
                                  (cp.z - ep.z) * (cp.z - ep.z);
                score += dp + dq * 100.0;
                ++cmp;
            }
        }
        if (cmp && score < best) {
            best = score;
            bestCmp = cmp;
            outPos.assign(static_cast<size_t>(h.numbones), pm::Vector3{});
            outRot.assign(static_cast<size_t>(h.numbones), pm::RadianEuler{});
            for (int b = 0; b < h.numbones; ++b) {
                outPos[b] = base[b].pos;
                outRot[b] = base[b].rot;
            }
        }
    }
    // only take the recovered base when it actually reproduces the error; a poor
    // best means the true base was never in the file, so leave the default.
    return bestCmp > 0 && best / bestCmp < 2.0;
}

} // namespace

void ComputeIkBaseRecovery(Mdl& m, const std::string& mdlPath) {
    std::vector<pm::Vector3> pos;
    std::vector<pm::RadianEuler> rot;
    if (RecoverIkBase(m, mdlPath, pos, rot)) {
        m.ikRecovered = true;
        m.ikBasePos = std::move(pos);
        m.ikBaseRot = std::move(rot);
    }
}

void SetAnimFormat(bool smd) { g_smd = smd; }

const char* AnimExt() { return g_smd ? ".smd" : ".dmx"; }

namespace {

// Decodes a model's local clips into the space the decompile writes them: delta
// and motion extraction undone, root bones un-yawed.
struct ClipSource {
    const Mdl& m;
    const fm::mstudioanimdesc_t* descs = nullptr;
    const fm::mstudiobone_t* bones = nullptr;
    const fm::mstudioanimblock_t* blocks = nullptr;
    Block local, ext;
    int baseIndex = -1;
    std::vector<Pose> realBase, bindPose;
    pm::matrix3x4 unrotate;

    ClipSource(const Mdl& mdl, const std::vector<char>& ani) : m(mdl) {
        const fm::studiohdr_t& h = *m.hdr;
        descs = m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
        bones = m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
        blocks = m.At<fm::mstudioanimblock_t>(m.buf.data(), h.animblockindex, h.numanimblocks);
        local = {m.buf.data(), m.buf.data() + m.buf.size()};
        ext = {ani.empty() ? nullptr : ani.data(), ani.empty() ? nullptr : ani.data() + ani.size()};

        // BuildRawTransforms yaws a source clip's ROOT bones by g_defaultrotation
        // (+90 about Z) on the way in, so the clip goes back out with that removed.
        // Child bones are parent-relative and never see it.
        // Y-up bakes {pi/2,0,pi/2}, whose inverse is not a single negated euler.
        if (ModelUsesUpAxisY(m)) {
            pm::matrix3x4 fwd;
            pm::AngleMatrix(pm::RadianEuler{pm::kPiF / 2.0f, 0.0f, pm::kPiF / 2.0f}, fwd);
            unrotate = pm::MatrixInvert(fwd);
        } else {
            pm::AngleMatrix(pm::RadianEuler{0.0f, 0.0f, -pm::kPiF / 2.0f}, unrotate);
        }
        if (!Valid())
            return;

        // A delta clip is stored already subtracted, but the .qc rebuilds it
        // with `subtract "<base>" 0` - so the SMD has to carry the pose BEFORE the
        // subtraction or the compiler takes it out twice. Decode the base once up
        // front to put it back; where the file has no clip that can serve, the bind
        // pose does, and gets written out as a clip of its own.
        baseIndex = SubtractBase(m, AnimRefs(m));
        bindPose.resize(static_cast<size_t>(h.numbones));
        for (int j = 0; j < h.numbones; ++j)
            bindPose[j] = Pose{bones[j].pos, bones[j].rot};
        // the recovered IK base ships as a_bindpose, so its pose replaces the skeleton
        // bind pose the synthesized clip would otherwise carry
        if (m.ikRecovered && static_cast<int>(m.ikBasePos.size()) == h.numbones)
            for (int j = 0; j < h.numbones; ++j)
                bindPose[j] = Pose{m.ikBasePos[j], m.ikBaseRot[j]};
        if (baseIndex >= 0) {
            std::vector<std::vector<Pose>> f;
            if (DecodeAnim(m, descs[baseIndex], bones, h.numbones, local, ext, blocks,
                           h.numanimblocks, f) &&
                !f.empty()) {
                YawUndrivenRoots(baseIndex, f);
                realBase = f[0];
            }
        }
    }

    bool Valid() const {
        return descs && bones && m.hdr->numlocalanim > 0 && m.hdr->numbones > 0;
    }

    // A root bone at weight 0 in every sequence that plays the clip has no data in the file, so it
    // decodes to the bind pose without the compile yaw. Its source stood in the yawed rest pose.
    void YawUndrivenRoots(int clip, std::vector<std::vector<Pose>>& frames) const {
        const fm::studiohdr_t& h = *m.hdr;
        if ((descs[clip].flags & fm::STUDIO_DELTA) || (h.flags & fm::STUDIOHDR_FLAGS_STATIC_PROP))
            return;

        std::vector<char> driven(static_cast<size_t>(h.numbones), 0);
        bool played = false;
        const auto* seqs = m.At<fm::mstudioseqdesc_t>(m.buf.data(), h.localseqindex, h.numlocalseq);
        for (int i = 0; seqs && i < h.numlocalseq; ++i) {
            const int count = std::max(seqs[i].groupsize[0], 1) * std::max(seqs[i].groupsize[1], 1);
            const int16_t* grid = m.At<int16_t>(&seqs[i], seqs[i].animindexindex, count);
            const float* weight = m.At<float>(&seqs[i], seqs[i].weightlistindex, h.numbones);
            if ((seqs[i].flags & fm::STUDIO_OVERRIDE) || !grid || !weight ||
                std::find(grid, grid + count, clip) == grid + count)
                continue;

            played = true;
            for (int j = 0; j < h.numbones; ++j)
                if (weight[j] > 0.0f)
                    driven[j] = 1;
        }
        if (!played)
            return;

        const pm::matrix3x4 yaw = pm::MatrixInvert(unrotate);
        for (int j = 0; j < h.numbones; ++j) {
            const pm::Vector3& pos = bones[j].pos;
            const pm::RadianEuler& rot = bones[j].rot;
            const bool atBind = std::all_of(frames.begin(), frames.end(), [&](const auto& fr) {
                const Pose& p = fr[j];
                return p.pos.x == pos.x && p.pos.y == pos.y && p.pos.z == pos.z &&
                       p.rot.x == rot.x && p.rot.y == rot.y && p.rot.z == rot.z;
            });
            if (bones[j].parent >= 0 || driven[j] || !atBind)
                continue;

            pm::matrix3x4 rest;
            pm::AngleMatrix(rot, pos, rest);
            Pose yawed;
            pm::MatrixAngles(pm::ConcatTransforms(yaw, rest), yawed.rot, yawed.pos);
            for (std::vector<Pose>& fr : frames)
                fr[j] = yawed;
        }
    }

    void UnyawRoots(std::vector<Pose>& fr) const {
        for (int j = 0; j < m.hdr->numbones; ++j) {
            if (bones[j].parent >= 0)
                continue;
            pm::matrix3x4 mm;
            pm::AngleMatrix(fr[j].rot, fr[j].pos, mm);
            pm::MatrixAngles(pm::ConcatTransforms(unrotate, mm), fr[j].rot, fr[j].pos);
        }
    }

    // False when the clip's data is in a .ani that is missing or short.
    bool Decode(int i, std::vector<std::vector<Pose>>& frames) const {
        const fm::studiohdr_t& h = *m.hdr;
        const fm::mstudioanimdesc_t& a = descs[i];
        if (!DecodeAnim(m, a, bones, h.numbones, local, ext, blocks, h.numanimblocks, frames))
            return false;
        YawUndrivenRoots(i, frames);

        // Undo SubtractBaseAnimations. The script writes `subtract`, which the
        // compiler runs with STUDIO_POST - so the delta is base^-1 * pose and
        // pose - base, whatever the clip's own POST flag says. (`presubtract`
        // is the other direction; nothing here emits it.) A bone the clip's
        // weightlist zeroed was left absolute and is quietly wrong here - rare
        // enough to live with.
        if (a.flags & fm::STUDIO_DELTA) {
            const std::vector<Pose>& subBase =
                (baseIndex >= 0 && baseIndex < i && !realBase.empty()) ? realBase : bindPose;
            for (std::vector<Pose>& fr : frames) {
                for (int j = 0; j < h.numbones; ++j) {
                    pm::Quaternion qbase, qd;
                    pm::AngleQuaternion(subBase[j].rot, qbase);
                    pm::AngleQuaternion(fr[j].rot, qd);
                    pm::QuaternionSMAngles(1.0f, qbase, qd, fr[j].rot);
                    fr[j].pos = {fr[j].pos.x + subBase[j].pos.x, fr[j].pos.y + subBase[j].pos.y,
                                 fr[j].pos.z + subBase[j].pos.z};
                    fr[j].scale = {fr[j].scale.x * subBase[j].scale.x,
                                   fr[j].scale.y * subBase[j].scale.y,
                                   fr[j].scale.z * subBase[j].scale.z};
                }
            }
        }

        // motion was extracted in the yawed compile space, so it goes back on
        // before the yaw comes off
        RestoreMotion(m, a, bones, h.numbones, frames);

        for (std::vector<Pose>& fr : frames)
            UnyawRoots(fr);
        return true;
    }
};

} // namespace

bool DecodeClip(const Mdl& m, int anim, std::vector<std::vector<AnimPose>>& frames) {
    const ClipSource src(m, m.ani);
    return src.Valid() && anim >= 0 && anim < m.hdr->numlocalanim && src.Decode(anim, frames);
}

bool FirstClipPose(const Mdl& m, const std::string& mdlPath, std::vector<AnimPose>& pose) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<char> ani = m.ani;
    if (ani.empty() && h.numanimblocks > 1)
        ReadWhole(StripExt(mdlPath) + ".ani", ani);

    const ClipSource src(m, ani);
    if (!src.Valid())
        return false;
    if (NeedsBindPoseAnim(m, src.baseIndex)) {
        pose = src.bindPose;
        return true;
    }

    // script order: the named animations a sequence or a delta uses, then the ones written inline
    std::vector<int> used;
    const auto* seqs = m.At<fm::mstudioseqdesc_t>(m.buf.data(), h.localseqindex, h.numlocalseq);
    for (int i = 0; seqs && i < h.numlocalseq; ++i) {
        const int count = std::max(seqs[i].groupsize[0], 1) * std::max(seqs[i].groupsize[1], 1);
        const int16_t* grid = m.At<int16_t>(&seqs[i], seqs[i].animindexindex, count);
        if (grid && !(seqs[i].flags & fm::STUDIO_OVERRIDE))
            used.insert(used.end(), grid, grid + count);
    }
    for (int i = src.baseIndex + 1; src.baseIndex >= 0 && i < h.numlocalanim; ++i)
        if (src.descs[i].flags & fm::STUDIO_DELTA)
            used.push_back(src.baseIndex);

    const std::vector<AnimRef> refs = AnimRefs(m);
    std::vector<int> order;
    for (int i = 0; i < h.numlocalanim; ++i)
        if (!refs[i].implied && std::find(used.begin(), used.end(), i) != used.end())
            order.push_back(i);
    for (int i : used)
        if (i >= 0 && i < h.numlocalanim && refs[i].implied)
            order.push_back(i);

    for (int i : order) {
        if (src.descs[i].flags & (fm::STUDIO_OVERRIDE | fm::STUDIO_DELTA))
            continue;
        std::vector<std::vector<Pose>> frames;
        if (!DecodeAnim(m, src.descs[i], src.bones, h.numbones, src.local, src.ext, src.blocks,
                        h.numanimblocks, frames) ||
            frames.empty())
            return false;
        src.YawUndrivenRoots(i, frames);
        pose = frames[0];
        return true;
    }
    return false;
}

std::vector<AnimPose> BindPose(const Mdl& m) {
    const ClipSource src(m, m.ani);
    std::vector<Pose> pose;
    for (int j = 0; src.bones && j < m.hdr->numbones; ++j)
        pose.push_back(Pose{src.bones[j].pos, src.bones[j].rot});
    if (src.bones)
        src.UnyawRoots(pose);
    return pose;
}

void WriteAnimationFiles(const Mdl& m, const std::string& mdlPath, const std::string& dir) {
    const fm::studiohdr_t& h = *m.hdr;
    // demand-loaded sections live in the sibling .ani, addressed through the
    // block table; without it those clips are skipped rather than half written
    std::vector<char> ani;
    if (m.At<fm::mstudioanimblock_t>(m.buf.data(), h.animblockindex, h.numanimblocks) &&
        h.numanimblocks > 1)
        ReadWhole(StripExt(mdlPath) + ".ani", ani);
    const ClipSource src(m, ani);
    if (!src.Valid())
        return;
    const fm::mstudioanimdesc_t* descs = src.descs;
    const fm::mstudiobone_t* bones = src.bones;

    const std::vector<std::string> boneNames = BoneNames(m);
    const std::vector<AnimRef> refs = AnimRefs(m);
    const std::string animDir = dir + "/anims";
    std::error_code ec;
    std::filesystem::create_directories(animDir, ec);

    auto emit = [&](const std::string& name, const std::vector<std::vector<Pose>>& frames,
                    int fps) {
        const std::string path = animDir + "/" + name + AnimExt();
        if (!g_smd) {
            if (!WriteAnimationDmx(m, path, name, fps, frames)) {
                std::printf("  cannot write \"%s\"\n", path.c_str());
                return false;
            }
            std::printf("  wrote %s (%d frame%s, %d bones)\n", path.c_str(),
                        static_cast<int>(frames.size()), frames.size() == 1 ? "" : "s", h.numbones);
            return true;
        }
        std::FILE* f = std::fopen(path.c_str(), "wb");
        if (!f) {
            std::printf("  cannot write \"%s\"\n", path.c_str());
            return false;
        }
        std::fprintf(f, "version 1\nnodes\n");
        for (int j = 0; j < h.numbones; ++j)
            std::fprintf(f, "%d \"%s\" %d\n", j, boneNames[j].c_str(), bones[j].parent);
        std::fprintf(f, "end\nskeleton\n");
        for (size_t fr = 0; fr < frames.size(); ++fr) {
            std::fprintf(f, "time %d\n", static_cast<int>(fr));
            for (int j = 0; j < h.numbones; ++j) {
                const Pose& p = frames[fr][j];
                std::fprintf(f, "%d %s %s %s %s %s %s", j, F(p.pos.x).c_str(), F(p.pos.y).c_str(),
                             F(p.pos.z).c_str(), F(p.rot.x).c_str(), F(p.rot.y).c_str(),
                             F(p.rot.z).c_str());
                if (p.IsScaled())
                    std::fprintf(f, " %s %s %s", F(p.scale.x).c_str(), F(p.scale.y).c_str(),
                                 F(p.scale.z).c_str());
                std::fprintf(f, "\n");
            }
        }
        std::fprintf(f, "end\n");
        std::fclose(f);
        std::printf("  wrote %s (%d frame%s, %d bones)\n", path.c_str(),
                    static_cast<int>(frames.size()), frames.size() == 1 ? "" : "s", h.numbones);
        RecordOutput(path);
        return true;
    };

    int written = 0, skipped = 0;
    if (NeedsBindPoseAnim(m, src.baseIndex)) {
        std::vector<std::vector<Pose>> one{src.bindPose};
        src.UnyawRoots(one[0]);
        if (emit(BindPoseName(refs), one, 30)) // the fps the .qc writes for it
            ++written;
    }
    for (int i = 0; i < h.numlocalanim; ++i) {
        const fm::mstudioanimdesc_t& a = descs[i];
        if (a.flags & fm::STUDIO_OVERRIDE)
            continue; // $declareanimation - the data lives in the $includemodel

        std::vector<std::vector<Pose>> frames;
        if (!src.Decode(i, frames)) {
            std::printf("  \"%s\": animation data is in a .ani that is missing or short "
                        "- skipped\n",
                        refs[i].name.c_str());
            ++skipped;
            continue;
        }

        // the clip's own fps, so the DMX key times land on the frames the
        // `fps` the script writes will sample
        const int fps = a.fps > 0.0f ? static_cast<int>(a.fps + 0.5f) : 30;
        if (emit(refs[i].name, frames, fps))
            ++written;
        else
            ++skipped;
    }

    if (written)
        std::printf("%d animation clip%s in %s\n", written, written == 1 ? "" : "s",
                    animDir.c_str());
    if (skipped)
        std::printf("  %d animation%s could not be extracted\n", skipped, skipped == 1 ? "" : "s");
}

} // namespace mdldecompiler
