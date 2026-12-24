// sequences.cpp - pose parameters, layers, sequence poses and bounds, animation culling.

#include "compile/stages.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace pulse::compile::detail {

// (center/extents with DotProductAbs)
static void TransformAABB(const matrix3x4& t, const Vector3& minsIn, const Vector3& maxsIn,
                   Vector3& minsOut, Vector3& maxsOut) {
    Vector3 localCenter{(minsIn.x + maxsIn.x) * 0.5f, (minsIn.y + maxsIn.y) * 0.5f,
                        (minsIn.z + maxsIn.z) * 0.5f};
    Vector3 localExtents{maxsIn.x - localCenter.x, maxsIn.y - localCenter.y,
                         maxsIn.z - localCenter.z};
    Vector3 worldCenter = pm::VectorTransform(localCenter, t);
    Vector3 worldExtents{
        fabsf(localExtents.x * t.m[0][0]) + fabsf(localExtents.y * t.m[0][1]) +
            fabsf(localExtents.z * t.m[0][2]),
        fabsf(localExtents.x * t.m[1][0]) + fabsf(localExtents.y * t.m[1][1]) +
            fabsf(localExtents.z * t.m[1][2]),
        fabsf(localExtents.x * t.m[2][0]) + fabsf(localExtents.y * t.m[2][1]) +
            fabsf(localExtents.z * t.m[2][2]),
    };
    minsOut = {worldCenter.x - worldExtents.x, worldCenter.y - worldExtents.y,
               worldCenter.z - worldExtents.z};
    maxsOut = {worldCenter.x + worldExtents.x, worldCenter.y + worldExtents.y,
               worldCenter.z + worldExtents.z};
}

// FindAutolayers: resolve layer target sequences by name.
bool FindAutolayers(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (Sequence& seq : m.sequences) {
        for (AutoLayer& al : seq.autolayers) {
            al.sequence = -1;
            for (size_t j = 0; j < m.sequences.size(); j++) {
                if (_stricmp(m.sequences[j].name.c_str(), al.name.c_str()) == 0) {
                    al.sequence = static_cast<int>(j);
                    break;
                }
            }
            if (al.sequence == -1) {
                if (err)
                    *err = "sequence \"" + seq.name + "\" cannot find autolayer sequence \"" +
                           al.name + "\"";
                return false;
            }
        }
    }
    return true;
}

// CalcPoseParameters, plain-blend path only:
// evenly spaced pose keys between paramstart and paramend.
// CalcPoseParameterValue: the component of the attachment's
// movement this axis reads.
static float CalcPoseParameterValue(int control, const RadianEuler& angle, const Vector3& pos) {
    switch (control) {
    case 0x0001: return pos.x;
    case 0x0002: return pos.y;
    case 0x0004: return pos.z;
    case 0x0008: return angle.x * (180.0f / math::kPiF);
    case 0x0010: return angle.y * (180.0f / math::kPiF);
    case 0x0020: return angle.z * (180.0f / math::kPiF);
    }
    return 0.0f;
}

bool CalcPoseParameters(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (Sequence& seq : m.sequences) {
        for (int iPose = 0; iPose < 2; iPose++) {
            if (seq.groupsize[iPose] <= 1)
                continue;
            std::vector<float>& keys = (iPose == 0) ? seq.param0 : seq.param1;
            keys.assign(seq.groupsize[iPose], 0.0f);

            if (seq.paramattachment[iPose] == -1) {
                // authored `blend` range, interpolated across the axis
                for (int i = 0; i < seq.groupsize[iPose]; i++) {
                    float f = i / static_cast<float>(seq.groupsize[iPose] - 1);
                    keys[i] = seq.paramstart[iPose] * (1.0f - f) + seq.paramend[iPose] * f;
                }
                continue;
            }

            // calcblend: measure how far the attachment
            // moves in each grid cell relative to the reference animation's
            // frame 0, and use that as the pose parameter value.
            const int n0 = seq.paramattachment[iPose];
            const int k0 = m.attachments[n0].bone;
            if (k0 < 0 || m.anims.empty()) {
                if (err) *err = "calcblend attachment \"" + m.attachments[n0].name +
                                "\" in " + seq.name + " has no bone";
                return false;
            }
            Anim& refanim = m.anims[seq.paramanim >= 0 ? seq.paramanim : 0];
            Anim* companim = seq.paramcompanim >= 0 ? &m.anims[seq.paramcompanim]
                                                    : &refanim;

            std::vector<matrix3x4> boneToWorld;
            RadianEuler angles;
            Vector3 pos;

            // what "zero" looks like to the attachment
            CalcBoneTransforms(ctx, refanim, 0, boneToWorld);
            const matrix3x4 boneToWorldMid =
                pm::ConcatTransforms(boneToWorld[k0], m.attachments[n0].local);
            const matrix3x4 worldToBoneMid = pm::MatrixInvert(boneToWorldMid);

            // for a 2D grid, which row/column of the other axis to walk along
            int cell[2] = {0, 0};
            bool found = false;
            if (seq.paramcenter >= 0) {
                for (int i0 = 0; !found && i0 < seq.groupsize[0]; i0++)
                    for (int i1 = 0; !found && i1 < seq.groupsize[1]; i1++) {
                        const int at = i1 * seq.groupsize[0] + i0;
                        if (at < static_cast<int>(seq.animIndices.size()) &&
                            seq.animIndices[at] == seq.paramcenter) {
                            cell[0] = i0;
                            cell[1] = i1;
                            found = true;
                        }
                    }
            }
            if (!found)
                cell[1 - iPose] = seq.groupsize[1 - iPose] / 2;

            for (cell[iPose] = 0; cell[iPose] < seq.groupsize[iPose]; cell[iPose]++) {
                const int at = cell[1] * seq.groupsize[0] + cell[0];
                if (at >= static_cast<int>(seq.animIndices.size()) ||
                    seq.animIndices[at] < 0)
                    continue;
                Anim& cellanim = m.anims[seq.animIndices[at]];
                CalcBoneTransforms(ctx, cellanim, companim, 0, boneToWorld);
                const matrix3x4 boneToWorldRel =
                    pm::ConcatTransforms(boneToWorld[k0], m.attachments[n0].local);
                const matrix3x4 boneRel =
                    pm::ConcatTransforms(worldToBoneMid, boneToWorldRel);
                pm::MatrixAngles(boneRel, angles, pos);

                const float v = CalcPoseParameterValue(seq.paramcontrol[iPose], angles, pos);
                keys[cell[iPose]] = v;
                if (cell[iPose] == 0)
                    seq.paramstart[iPose] = v;
                if (cell[iPose] == seq.groupsize[iPose] - 1)
                    seq.paramend[iPose] = v;
            }

            if (std::fabs(seq.paramstart[iPose] - seq.paramend[iPose]) < 0.01f) {
                if (err) *err = "calcblend failed in " + seq.name +
                                " - the attachment does not move along this axis";
                return false;
            }

            // widen the pose parameter to cover the measured range
            const int j0 = seq.paramindex[iPose];
            if (j0 >= 0 && j0 < static_cast<int>(m.poseparams.size())) {
                PoseParam& pose = m.poseparams[j0];
                for (float v : {seq.paramstart[iPose], seq.paramend[iPose]}) {
                    if (v < pose.min) pose.min = v;
                    if (v > pose.max) pose.max = v;
                }
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// CalcBoneTransforms - delta anims blend onto the base animation (anim 0) frame 0 via QuaternionMA,
// like stock studiomdl.
// ---------------------------------------------------------------------------
void CalcBoneTransforms(Ctx& ctx, Anim& panim, Anim* pbaseanim, int frame,
                        std::vector<matrix3x4>& boneToWorld) {
    CompiledModel& m = *ctx.out;
    if ((panim.flags & STUDIO_LOOPING) && panim.numframes > 1) {
        while (frame >= (panim.numframes - 1))
            frame = frame - (panim.numframes - 1);
    }

    boneToWorld.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        matrix3x4 bonematrix;
        if (!(panim.flags & STUDIO_DELTA)) {
            pm::AngleMatrix(panim.sanim[frame][k].rot, panim.sanim[frame][k].pos, bonematrix);
        } else if (pbaseanim) {
            Quaternion q1, q2, q3;
            pm::AngleQuaternion(pbaseanim->sanim[0][k].rot, q1);
            pm::AngleQuaternion(panim.sanim[frame][k].rot, q2);

            float s = panim.weight[k];
            pm::QuaternionMA(q1, s, q2, q3);
            Vector3 p3{pbaseanim->sanim[0][k].pos.x + s * panim.sanim[frame][k].pos.x,
                       pbaseanim->sanim[0][k].pos.y + s * panim.sanim[frame][k].pos.y,
                       pbaseanim->sanim[0][k].pos.z + s * panim.sanim[frame][k].pos.z};

            RadianEuler e3;
            pm::QuaternionAngles(q3, e3);
            pm::AngleMatrix(e3, p3, bonematrix);
        } else {
            Quaternion q1, q2, q3;
            pm::AngleQuaternion(m.bones[k].rot, q1);
            pm::AngleQuaternion(panim.sanim[frame][k].rot, q2);

            float s = panim.weight[k];
            pm::QuaternionMA(q1, s, q2, q3);
            // pbaseanimation deref even on this path is impossible here (pbaseanim null), stock
            // studiomdl adds bind pos instead
            Vector3 p3{m.bones[k].pos.x, m.bones[k].pos.y, m.bones[k].pos.z};

            RadianEuler e3;
            pm::QuaternionAngles(q3, e3);
            pm::AngleMatrix(e3, p3, bonematrix);
        }

        if (m.bones[k].parent == -1)
            boneToWorld[k] = bonematrix;
        else
            boneToWorld[k] = pm::ConcatTransforms(boneToWorld[m.bones[k].parent], bonematrix);
    }
}

void CalcBoneTransforms(Ctx& ctx, Anim& panim, int frame, std::vector<matrix3x4>& boneToWorld) {
    // stock studiomdl 3-arg overload bases delta anims on g_panimation[0]
    Anim* base = ctx.out->anims.empty() ? nullptr : &ctx.out->anims[0];
    CalcBoneTransforms(ctx, panim, base, frame, boneToWorld);
}

void ApplyBoneScale(const CompiledModel& m, const Anim& panim, int frame,
                    std::vector<matrix3x4>& boneToWorld) {
    if ((panim.flags & STUDIO_LOOPING) && panim.numframes > 1)
        frame %= panim.numframes - 1;

    const std::vector<matrix3x4> unscaled = boneToWorld;
    for (size_t k = 0; k < m.bones.size(); k++) {
        const int parent = m.bones[k].parent;
        matrix3x4 local = parent == -1 ? unscaled[k]
                                       : pm::ConcatTransforms(pm::MatrixInvert(unscaled[parent]),
                                                              unscaled[k]);
        const Vector3& scale = panim.sanim[frame][k].scale;
        for (int row = 0; row < 3; row++)
            for (int axis = 0; axis < 3; axis++)
                local.m[row][axis] *= (&scale.x)[axis];

        boneToWorld[k] = parent == -1 ? local : pm::ConcatTransforms(boneToWorld[parent], local);
    }
}

static void FindAnimQuaternionAlignment(const Anim& anim, int bone, Quaternion& qBase,
                                 Quaternion& qMin, Quaternion& qMax) {
    pm::AngleQuaternion(anim.sanim[0][bone].rot, qBase);
    qMin = qMax = qBase;
    float dMin = 1.0f;
    float dMax = 1.0f;

    auto dot = [](const Quaternion& a, const Quaternion& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    };

    for (int frame = 1; frame < anim.numframes; frame++) {
        Quaternion q;
        pm::AngleQuaternion(anim.sanim[frame][bone].rot, q);
        pm::QuaternionAlign(qBase, q, q);

        const float d0 = dot(q, qBase);
        const float d1 = dot(q, qMin);
        const float d2 = dot(q, qMax);
        if (d1 >= d0) {
            if (d0 < dMin) {
                qMin = q;
                dMin = d0;
                if (dMax == 1.0f) {
                    pm::QuaternionMA(qBase, -0.01f, qMin, qMax);
                    pm::QuaternionAlign(qBase, qMax, qMax);
                }
            }
        } else if (d2 >= d0 && d0 < dMax) {
            qMax = q;
            dMax = d0;
        }

        pm::QuaternionSlerpNoAlign(qMin, qMax, 0.5f, qBase);
        dMin = dot(qBase, qMin);
        dMax = dot(qBase, qMax);
    }
}

bool LimitBoneRotations(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (const std::string& name : ctx.in->limitRotationBones) {
        const int bone = m.FindBone(name.c_str());
        if (bone == -1) {
            if (err) *err = "unknown bone \"" + name + "\" in $limitrotation";
            return false;
        }

        Quaternion qBase;
        pm::AngleQuaternion(m.bones[bone].rot, qBase);
        for (const Anim& anim : m.anims) {
            if ((anim.flags & STUDIO_DELTA) || anim.numframes <= 3)
                continue;
            Quaternion animBase, qMin, qMax;
            FindAnimQuaternionAlignment(anim, bone, animBase, qMin, qMax);
            Quaternion aligned;
            pm::QuaternionAlign(qBase, animBase, aligned);
            qBase.x += aligned.x;
            qBase.y += aligned.y;
            qBase.z += aligned.z;
            qBase.w += aligned.w;
        }
        pm::QuaternionNormalize(qBase);
        m.bones[bone].qAlignment = qBase;
        m.bones[bone].flags |= BONE_FIXED_ALIGNMENT;
    }
    return true;
}

// ---------------------------------------------------------------------------
// CalcSeqTransforms + AccumulatePose/AccumulateSeqLayers/SlerpBones/
// CalcPoseSingle - compile-side sequence pose evaluation used by
// `usesequence` ik rules.
// ---------------------------------------------------------------------------
static void AccumulatePose(Ctx& ctx, std::vector<Vector3>& pos, std::vector<Quaternion>& q,
                    int sequence, float frame, float flWeight);

static void SlerpBones(Ctx& ctx, std::vector<Quaternion>& q1, std::vector<Vector3>& pos1, int sequence,
                const std::vector<Quaternion>& q2, const std::vector<Vector3>& pos2, float s) {
    CompiledModel& m = *ctx.out;
    Sequence& pseqdesc = m.sequences[sequence];

    if (s <= 0.0f)
        return;
    if (s > 1.0f)
        s = 1.0f;

    if (pseqdesc.flags & STUDIO_DELTA) {
        for (size_t i = 0; i < m.bones.size(); i++) {
            float s2 = s * pseqdesc.weight[i];
            if (s2 > 0.0f) {
                if (pseqdesc.flags & STUDIO_POST) {
                    pm::QuaternionMA(q1[i], s2, q2[i], q1[i]);
                } else {
                    pm::QuaternionSM(s2, q2[i], q1[i], q1[i]);
                }
                pos1[i].x = pos1[i].x + pos2[i].x * s2;
                pos1[i].y = pos1[i].y + pos2[i].y * s2;
                pos1[i].z = pos1[i].z + pos2[i].z * s2;
            }
        }
    } else {
        for (size_t i = 0; i < m.bones.size(); i++) {
            float s2 = s * pseqdesc.weight[i];
            if (s2 > 0.0f) {
                float s1 = 1.0f - s2;
                Quaternion q3;
                if (m.bones[i].flags & BONE_FIXED_ALIGNMENT)
                    pm::QuaternionSlerpNoAlign(q2[i], q1[i], s1, q3);
                else
                    pm::QuaternionSlerp(q2[i], q1[i], s1, q3);
                q1[i] = q3;
                pos1[i].x = pos1[i].x * s1 + pos2[i].x * s2;
                pos1[i].y = pos1[i].y * s1 + pos2[i].y * s2;
                pos1[i].z = pos1[i].z * s1 + pos2[i].z * s2;
            }
        }
    }
}

static void CalcPoseSingle(Ctx& ctx, std::vector<Vector3>& pos, std::vector<Quaternion>& q,
                    int sequence, float frame) {
    CompiledModel& m = *ctx.out;
    Sequence& pseqdesc = m.sequences[sequence];
    Anim& panim = m.anims[pseqdesc.animIndices[0]];

    int iframe = (static_cast<int>(frame)) % panim.numframes;

    pos.resize(m.bones.size());
    q.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        pm::AngleQuaternion(panim.sanim[iframe][k].rot, q[k]);
        pos[k] = panim.sanim[iframe][k].pos;
    }
}

static void AccumulateSeqLayers(Ctx& ctx, std::vector<Vector3>& pos, std::vector<Quaternion>& q,
                         int sequence, float frame, float flWeight) {
    CompiledModel& m = *ctx.out;
    Sequence& pseqdesc = m.sequences[sequence];

    for (const AutoLayer& layer : pseqdesc.autolayers) {
        float layerFrame = frame;
        float layerWeight = flWeight;

        if (layer.start != layer.end) {
            float s = 1.0f;
            float index;

            if (!(layer.flags & 0x4000 /*STUDIO_AL_POSE*/)) {
                index = frame;
            } else {
                index = 0; // pose parameter value undefined at compile time
            }

            if (index < layer.start)
                continue;
            if (index >= layer.end)
                continue;

            if (index < layer.peak && layer.start != layer.peak) {
                s = (index - layer.start) / (layer.peak - layer.start);
            } else if (index > layer.tail && layer.end != layer.tail) {
                s = (layer.end - index) / (layer.end - layer.tail);
            }

            if (layer.flags & 0x0040 /*STUDIO_AL_SPLINE*/)
                s = 3 * s * s - 2 * s * s * s;

            if ((layer.flags & 0x0080 /*STUDIO_AL_XFADE*/) && (frame > layer.tail)) {
                layerWeight = (s * flWeight) / (1 - flWeight + s * flWeight);
            } else if (layer.flags & 0x0200 /*STUDIO_AL_NOBLEND*/) {
                layerWeight = s;
            } else {
                layerWeight = flWeight * s;
            }

            Anim& layerAnim = m.anims[m.sequences[layer.sequence].animIndices[0]];
            if (!(layer.flags & 0x4000)) {
                layerFrame = ((frame - layer.start) / (layer.end - layer.start)) *
                             (layerAnim.numframes - 1);
            } else {
                Anim& thisAnim = m.anims[pseqdesc.animIndices[0]];
                layerFrame = (frame / thisAnim.numframes - 1) * (layerAnim.numframes - 1);
            }
        }

        AccumulatePose(ctx, pos, q, layer.sequence, layerFrame, layerWeight);
    }
}

static void AccumulatePose(Ctx& ctx, std::vector<Vector3>& pos, std::vector<Quaternion>& q,
                    int sequence, float frame, float flWeight) {
    std::vector<Vector3> pos2;
    std::vector<Quaternion> q2;
    CalcPoseSingle(ctx, pos2, q2, sequence, frame);
    SlerpBones(ctx, q, pos, sequence, q2, pos2, flWeight);
    AccumulateSeqLayers(ctx, pos, q, sequence, frame, flWeight);
}

void CalcSeqTransforms(Ctx& ctx, int sequence, int frame, std::vector<matrix3x4>& boneToWorld) {
    CompiledModel& m = *ctx.out;
    std::vector<Vector3> pos(m.bones.size());
    std::vector<Quaternion> q(m.bones.size());

    for (size_t k = 0; k < m.bones.size(); k++) {
        pm::AngleQuaternion(m.bones[k].rot, q[k]);
        pos[k] = m.bones[k].pos;
    }

    AccumulatePose(ctx, pos, q, sequence, static_cast<float>(frame), 1.0f);

    boneToWorld.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        matrix3x4 bonematrix = pm::QuaternionMatrix(q[k], pos[k]);
        if (m.bones[k].parent == -1)
            boneToWorld[k] = bonematrix;
        else
            boneToWorld[k] = pm::ConcatTransforms(boneToWorld[m.bones[k].parent], bonematrix);
    }
}

// ---------------------------------------------------------------------------
// LockBoneLengths ($lockbonelengths): a source animation that translates bones
// stretches the skeleton. Force every bone back to its bind-pose local
// translation, then re-solve each ik chain so its end bone lands back where the
// animation had it - the leg changes shape, the foot does not move.
//
// The swing only rotates about joint origins, so the solved locals keep the
// restored translations; the chain does not stretch itself back out.
// ---------------------------------------------------------------------------
void LockBoneLengths(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    if (!ctx.in->lockBoneLengths)
        return;

    std::vector<matrix3x4> boneToWorldOriginal, boneToWorld;
    for (Anim& panim : m.anims) {
        if (panim.flags & STUDIO_DELTA)
            continue;
        if (panim.weight.empty())
            continue;

        for (int j = 0; j < panim.numframes; j++) {
            CalcBoneTransforms(ctx, panim, j, boneToWorldOriginal);

            for (size_t k = 0; k < m.bones.size(); k++)
                if (m.bones[k].parent != -1)
                    panim.sanim[j][k].pos = m.bones[k].pos;

            CalcBoneTransforms(ctx, panim, j, boneToWorld);

            for (const IkChain& chain : m.ikchains) {
                if (panim.weight[chain.link[2].bone] <= 0.0f)
                    continue;
                const Vector3 worldPos =
                    MatrixGetColumn(boneToWorldOriginal[chain.link[2].bone], 3);
                if (!SolveTwoBoneIK(chain.link[0].bone, chain.link[1].bone, chain.link[2].bone,
                                    worldPos, boneToWorld))
                    continue;
                SolveBone(m, panim, j, chain.link[0].bone, boneToWorld);
                SolveBone(m, panim, j, chain.link[1].bone, boneToWorld);
                SolveBone(m, panim, j, chain.link[2].bone, boneToWorld);
            }
        }
    }
}

// CalcSequenceBoundingBoxes
void CalcSequenceBoundingBoxes(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const bool legacy = ctx.in->legacySequenceBounds;

    // SetupFullBoneRenderBounds: bone vertex bounds + hitboxes
    std::vector<Vector3> boundsMin(m.bones.size()), boundsMax(m.bones.size());
    for (size_t i = 0; i < m.bones.size(); i++) {
        boundsMin[i] = m.bones[i].bmin;
        boundsMax[i] = m.bones[i].bmax;
    }
    for (const HitboxSet& s : m.hitboxsets) {
        for (const HitBox& hb : s.hitboxes) {
            if (hb.bone >= 0) {
                boundsMin[hb.bone] = VecMin(hb.bmin, boundsMin[hb.bone]);
                boundsMax[hb.bone] = VecMax(hb.bmax, boundsMax[hb.bone]);
            }
        }
    }

    std::vector<matrix3x4> poseToBone(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++)
        poseToBone[k] = pm::MatrixInvert(m.bones[k].boneToPose);

    // Each influencing bone contains the vertex in its local space. Their
    // transformed boxes enclose normalized, nonnegative weighted skinning.
    if (!legacy) {
        for (const Model& model : m.models) {
            for (const LodVertex& v : model.vertices) {
                for (int n = 0; n < v.boneweight.numbones; ++n) {
                    const int bone = v.boneweight.bone[n];
                    const Vector3 p = pm::VectorTransform(v.position, poseToBone[bone]);
                    boundsMin[bone] = VecMin(p, boundsMin[bone]);
                    boundsMax[bone] = VecMax(p, boundsMax[bone]);
                }
            }
        }
    }

    // Seam/LOD copies skin to the same bits, and VecMin/VecMax keep the
    // accumulator on a tie, so dropping later duplicates leaves the boxes exact.
    struct SkinVert {
        Vector3 position;
        int numbones;
        int bone[lim::kMaxBoneWeights];
        float weight[lim::kMaxBoneWeights];
    };
    struct SkinVertHash {
        size_t operator()(const SkinVert& v) const {
            const auto* p = reinterpret_cast<const unsigned char*>(&v);
            size_t h = 14695981039346656037ull;
            for (size_t i = 0; i < sizeof(SkinVert); i++)
                h = (h ^ p[i]) * 1099511628211ull;
            return h;
        }
    };
    struct SkinVertEq {
        bool operator()(const SkinVert& a, const SkinVert& b) const {
            return std::memcmp(&a, &b, sizeof(SkinVert)) == 0;
        }
    };
    std::vector<SkinVert> skinVerts;
    if (legacy) {
        std::unordered_set<SkinVert, SkinVertHash, SkinVertEq> seen;
        for (const Model& model : m.models) {
            for (const LodVertex& v : model.vertices) {
                SkinVert s;
                std::memset(&s, 0, sizeof(s));
                s.position = v.position;
                s.numbones = v.boneweight.numbones;
                for (int mm = 0; mm < s.numbones; mm++) {
                    s.bone[mm] = v.boneweight.bone[mm];
                    s.weight[mm] = v.boneweight.weight[mm];
                }
                if (seen.insert(s).second)
                    skinVerts.push_back(s);
            }
        }
    }

    // Animations run in parallel with shared, read-only geometry bounds.
    auto calcAnim = [&](Anim& panim) {
        if (panim.numframes <= 0) {
            panim.bmin = Vector3{0.0f, 0.0f, 0.0f};
            panim.bmax = Vector3{0.0f, 0.0f, 0.0f};
            return;
        }

        Vector3 bmin{9999.0f, 9999.0f, 9999.0f};
        Vector3 bmax{-9999.0f, -9999.0f, -9999.0f};

        std::vector<matrix3x4> bonetransform;
        std::vector<matrix3x4> posetransform(legacy ? m.bones.size() : 0);
        for (int j = 0; j < panim.numframes; j++) {
            CalcBoneTransforms(ctx, panim, j, bonetransform);
            if (panim.flags & STUDIO_BONESCALE)
                ApplyBoneScale(m, panim, j, bonetransform);
            if (legacy) {
                for (size_t k = 0; k < m.bones.size(); k++)
                    posetransform[k] = pm::ConcatTransforms(bonetransform[k], poseToBone[k]);
            }

            // include hitboxes / bone render bounds
            for (size_t k = 0; k < m.bones.size(); k++) {
                Vector3 tmpMin, tmpMax;
                TransformAABB(bonetransform[k], boundsMin[k], boundsMax[k], tmpMin, tmpMax);
                bmin = VecMin(tmpMin, bmin);
                bmax = VecMax(tmpMax, bmax);
            }

            // include vertices
            for (const SkinVert& v : skinVerts) {
                Vector3 pos{0, 0, 0};
                for (int mm = 0; mm < v.numbones; mm++) {
                    Vector3 tmp = pm::VectorTransform(v.position, posetransform[v.bone[mm]]);
                    pos.x += v.weight[mm] * tmp.x;
                    pos.y += v.weight[mm] * tmp.y;
                    pos.z += v.weight[mm] * tmp.z;
                }
                bmin = VecMin(pos, bmin);
                bmax = VecMax(pos, bmax);
            }
        }

        panim.bmin = bmin;
        panim.bmax = bmax;
    };

    const size_t numWorkers =
        std::min<size_t>(m.anims.size(), std::max(1u, std::thread::hardware_concurrency()));
    if (numWorkers <= 1) {
        for (Anim& panim : m.anims)
            calcAnim(panim);
    } else {
        std::atomic<size_t> next{0};
        auto worker = [&] {
            for (size_t i = next++; i < m.anims.size(); i = next++)
                calcAnim(m.anims[i]);
        };
        std::vector<std::thread> pool;
        for (size_t w = 1; w < numWorkers; ++w)
            pool.emplace_back(worker);
        worker();
        for (std::thread& th : pool)
            th.join();
    }

    // Clamp serially so the warnings print in animation order.
    for (Anim& panim : m.anims) {
        Vector3& bmin = panim.bmin;
        Vector3& bmax = panim.bmax;
        if (bmin.x < -lim::kMaxCoord || bmin.y < -lim::kMaxCoord || bmin.z < -lim::kMaxCoord ||
            bmax.x > lim::kMaxCoord || bmax.y > lim::kMaxCoord || bmax.z > lim::kMaxCoord) {
            std::fprintf(stderr,
                         "WARNING: animation \"%s\" bounding box min (%g, %g, %g), "
                         "max (%g, %g, %g) exceeds coordinate range [%g, %g]; clamping\n",
                         panim.name.c_str(), bmin.x, bmin.y, bmin.z,
                         bmax.x, bmax.y, bmax.z, -lim::kMaxCoord, lim::kMaxCoord);
            bmin = VecMax(bmin, Vector3{-lim::kMaxCoord, -lim::kMaxCoord, -lim::kMaxCoord});
            bmax = VecMin(bmax, Vector3{lim::kMaxCoord, lim::kMaxCoord, lim::kMaxCoord});
        }
    }

    for (Sequence& seq : m.sequences) {
        if (seq.flags & STUDIO_OVERRIDE) {
            seq.bmin = Vector3{0.0f, 0.0f, 0.0f};
            seq.bmax = Vector3{0.0f, 0.0f, 0.0f};
            continue;
        }

        Vector3 bmin{9999.0f, 9999.0f, 9999.0f};
        Vector3 bmax{-9999.0f, -9999.0f, -9999.0f};
        bool any = false;
        for (int a : seq.animIndices) {
            if (a < 0) continue;
            bmin = VecMin(m.anims[a].bmin, bmin);
            bmax = VecMax(m.anims[a].bmax, bmax);
            any = true;
        }
        if (any) {
            seq.bmin = bmin;
            seq.bmax = bmax;
        } else {
            seq.bmin = Vector3{0.0f, 0.0f, 0.0f};
            seq.bmax = Vector3{0.0f, 0.0f, 0.0f};
        }
    }
}

// ---------------------------------------------------------------------------
// $animationcullmethod: culls unreferenced animations.
//
// Removes animations and nothing else. Everything holding an animation index at
// this point gets renumbered: a sequence's blend grid, its blendref/blendcomp/
// blendcenter, and the subtract/align/match/append/copypose references inside
// another animation's cmds.
// ---------------------------------------------------------------------------

// One field of an animation signature. Trivially-copyable fields go in raw so
// the comparison never depends on float formatting.
template <class T>
static void SigVal(std::string& s, const T& v) {
    static_assert(std::is_trivially_copyable<T>::value, "signature field must be POD");
    s.append(reinterpret_cast<const char*>(&v), sizeof(v));
}

static void SigStr(std::string& s, const std::string& v) {
    SigVal(s, static_cast<uint32_t>(v.size()));
    s += v;
}

// Everything that decides what an animation compiles to, minus its name: two
// anims with the same signature build the same animdesc, so `duplicates` keeps
// the first and points every reference at it. Names are excluded on purpose -
// they are always distinct, so including one would make the pass dead code.
// Only fields that exist before the pipeline runs are read; weight/sanim/anim
// are pipeline output and are still empty here.
static std::string AnimSignature(const Anim& a) {
    std::string s;
    SigVal(s, a.src);
    SigStr(s, a.animationname);
    SigVal(s, a.startframe);
    SigVal(s, a.endframe);
    SigVal(s, a.numframes);
    SigVal(s, a.fps);
    SigVal(s, a.flags);
    SigVal(s, a.motiontype);
    SigVal(s, a.scale);
    SigVal(s, a.ignorescale);
    SigVal(s, a.fudgeloop);
    SigVal(s, a.looprestart);
    SigVal(s, a.looprestartpercent);
    SigVal(s, a.isBindPose);
    SigVal(s, a.noAutoIK);
    SigVal(s, a.motionrollback);
    SigVal(s, a.adjust);
    SigVal(s, a.rotation);
    SigVal(s, a.disableAnimblocks);
    SigVal(s, a.isFirstSectionLocal);
    SigVal(s, a.numNostallFrames);
    SigVal(s, static_cast<uint32_t>(a.cmds.size()));
    for (const AnimCmd& c : a.cmds) {
        SigVal(s, c.kind);
        SigVal(s, c.weightlistIndex);
        SigVal(s, c.numframes);
        SigVal(s, c.subtractAnim);
        SigVal(s, c.subtractFrame);
        SigVal(s, c.subtractFlags);
        SigVal(s, c.fixupStart);
        SigVal(s, c.fixupEnd);
        SigVal(s, c.angle);
        SigVal(s, c.refAnim);
        SigStr(s, c.alignBone);
        SigVal(s, c.motiontype);
        SigVal(s, c.srcframe);
        SigVal(s, c.destframe);
        SigVal(s, c.driverAxis);
        SigVal(s, c.driverValue);
        SigVal(s, c.driverAll);
        SigVal(s, c.driverStart);
        SigVal(s, c.driverPeak);
        SigVal(s, c.driverTail);
        SigVal(s, c.driverEnd);
        SigVal(s, c.matchPre);
        SigVal(s, c.matchPost);
        SigVal(s, c.motionEndFrame);
        SigVal(s, c.motionToEnd);
        SigVal(s, c.motionRollback);
        SigVal(s, c.worldLoops);
        SigVal(s, c.copyBindPose);
        SigVal(s, c.copyEndFrame);
        SigVal(s, c.fadeIn);
        SigVal(s, c.fadeOut);
        SigVal(s, c.copyPos);
        SigVal(s, c.copyRot);
        SigStr(s, c.xform.bone);
        SigVal(s, c.xform.origin);
        SigVal(s, c.xform.angles);
        SigVal(s, c.xform.originSet);
        SigVal(s, c.xform.anglesSet);
        // IkFixup: only what the bake actually reads
        SigVal(s, c.ikfixup.chain);
        SigVal(s, c.ikfixup.type);
        SigVal(s, c.ikfixup.start);
        SigVal(s, c.ikfixup.peak);
        SigVal(s, c.ikfixup.tail);
        SigVal(s, c.ikfixup.end);
        SigVal(s, c.ikfixup.contact);
        SigStr(s, c.parentBone); // LocalHierarchy; the rest reuses driver*/alignBone
        SigVal(s, c.derivativeScale);
        SigVal(s, c.keepDuration);
        SigVal(s, c.splineDelta);
        SigVal(s, c.compressFrames);
        SigVal(s, c.counterHasTarget);
        SigVal(s, c.counterAngles);
        SigVal(s, c.forceDoPos);
        SigVal(s, c.forceDoRot);
        SigVal(s, c.forceRotLocal);
        SigVal(s, c.forcePos);
        SigVal(s, c.forceRot);
        SigVal(s, static_cast<uint32_t>(c.discards.size()));
        for (const ChannelDiscard& d : c.discards) {
            SigStr(s, d.bone);
            SigVal(s, d.posAxes);
            SigVal(s, d.rotAxes);
            SigVal(s, d.wholeBone);
        }
    }
    SigVal(s, static_cast<uint32_t>(a.ikrules.size()));
    for (const IkRule& r : a.ikrules) {
        SigVal(s, r.chain);
        SigVal(s, r.type);
        SigVal(s, r.slot);
        SigStr(s, r.bonename);
        SigStr(s, r.attachment);
        SigVal(s, r.bone);
        SigVal(s, r.pos);
        SigVal(s, r.q);
        SigVal(s, r.height);
        SigVal(s, r.floor);
        SigVal(s, r.radius);
        SigVal(s, r.start);
        SigVal(s, r.peak);
        SigVal(s, r.tail);
        SigVal(s, r.end);
        SigVal(s, r.contact);
        SigVal(s, r.usesequence);
        SigVal(s, r.usesource);
        SigVal(s, r.autosteps);
        SigVal(s, r.autostepsCount);
        SigVal(s, r.flags);
    }
    return s;
}

void CullAnimations(Ctx& ctx) {
    const AnimCullMethod method = ctx.in->animCullMethod;
    CompiledModel& m = *ctx.out;
    if (method == AnimCullMethod::None || m.anims.empty())
        return;

    const int count = static_cast<int>(m.anims.size());
    // map[i]: the animation index i resolves to - itself, the earlier duplicate
    // it folds onto, or -1 once it is dropped outright
    std::vector<int> map(count);
    for (int i = 0; i < count; ++i)
        map[i] = i;

    // ---- duplicates: fold each animation onto the first identical one ----
    // $declareanimation slots and `nocull` animations are matched by name by
    // whatever overrides or plays them, so they are never merged away.
    int numDuplicates = 0;
    {
        std::unordered_map<std::string, int> firstBySig;
        for (int i = 0; i < count; ++i) {
            const Anim& a = m.anims[i];
            if (a.isOverride || a.nocull)
                continue;
            auto ins = firstBySig.emplace(AnimSignature(a), i);
            if (!ins.second) {
                map[i] = ins.first->second;
                numDuplicates++;
            }
        }
    }

    // ---- aggressive: drop whatever no sequence reaches ----
    if (method == AnimCullMethod::Aggressive) {
        std::vector<uint8_t> referenced(count, 0);
        std::vector<int> pending;
        auto mark = [&](int i) {
            if (i < 0 || i >= count)
                return;
            i = map[i]; // a reference to a duplicate keeps its survivor alive
            if (i < 0 || referenced[i])
                return;
            referenced[i] = 1;
            pending.push_back(i);
        };
        for (const Sequence& seq : m.sequences) {
            for (int ai : seq.animIndices)
                mark(ai);
            mark(seq.paramanim);
            mark(seq.paramcompanim);
            mark(seq.paramcenter);
        }
        // transitive: a reached animation keeps whatever its own cmds sample
        while (!pending.empty()) {
            const int i = pending.back();
            pending.pop_back();
            for (const AnimCmd& c : m.anims[i].cmds) {
                mark(c.subtractAnim);
                mark(c.refAnim);
            }
        }
        for (int i = 0; i < count; ++i)
            if (map[i] == i && !referenced[i] && !m.anims[i].nocull)
                map[i] = -1;
    }

    // ---- compact, then renumber every surviving index ----
    std::vector<int> newIndex(count, -1);
    std::vector<Anim> kept;
    kept.reserve(m.anims.size());
    for (int i = 0; i < count; ++i) {
        if (map[i] != i)
            continue;
        newIndex[i] = static_cast<int>(kept.size());
        kept.push_back(std::move(m.anims[i]));
    }

    // a dropped animation is unreachable by construction, so this only ever
    // returns -1 for an index that was already -1 (an unfilled grid cell)
    auto remap = [&](int i) {
        return (i >= 0 && i < count && map[i] >= 0) ? newIndex[map[i]] : -1;
    };
    const int dropped = count - static_cast<int>(kept.size());
    m.anims.swap(kept);
    for (Sequence& seq : m.sequences) {
        for (int& ai : seq.animIndices)
            ai = remap(ai);
        seq.paramanim = remap(seq.paramanim);
        seq.paramcompanim = remap(seq.paramcompanim);
        seq.paramcenter = remap(seq.paramcenter);
    }
    for (Anim& a : m.anims) {
        for (AnimCmd& c : a.cmds) {
            c.subtractAnim = remap(c.subtractAnim);
            c.refAnim = remap(c.refAnim);
        }
    }

    if (dropped > 0)
        std::printf("Culled %d animation(s), %d of them duplicates.\n", dropped, numDuplicates);
}

} // namespace pulse::compile::detail
