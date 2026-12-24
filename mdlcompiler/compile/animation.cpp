// animation.cpp - converting source animations and running their command lists.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// RemapAnimations + ConvertAnimation
// ---------------------------------------------------------------------------
static void ConvertAnimation(Ctx& ctx, const src::Source* psource, src::SourceAnim* pSourceAnim,
                      int frame, float scale, const Vector3& shift, const RadianEuler& rotate,
                      std::vector<src::SrcBonePose>& dest) {
    CompiledModel& m = *ctx.out;

    std::vector<matrix3x4> srcBoneToWorld;
    BuildRawTransforms(psource, pSourceAnim, frame, scale, shift, rotate, srcBoneToWorld);

    std::vector<matrix3x4> destBoneToWorld;
    TranslateAnimations(ctx, psource, srcBoneToWorld, destBoneToWorld);

    std::vector<matrix3x4> destWorldToBone(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++)
        destWorldToBone[k] = pm::MatrixInvert(destBoneToWorld[k]);

    dest.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        matrix3x4 bonematrix;
        if (m.bones[k].parent == -1)
            bonematrix = destBoneToWorld[k];
        else
            bonematrix =
                pm::ConcatTransforms(destWorldToBone[m.bones[k].parent], destBoneToWorld[k]);

        pm::MatrixAngles(bonematrix, dest[k].rot, dest[k].pos);
        ClipRotations(dest[k].rot);
    }

    const std::vector<src::SrcBonePose>& raw =
        pSourceAnim->frames[std::clamp(frame, 0, pSourceAnim->numframes - 1)];
    for (size_t k = 0; k < m.bones.size(); k++) {
        const int local = psource->boneGlobalToLocal[k];
        if (local != -1)
            dest[k].scale = raw[local].scale;
    }
}

// Scale lives on the bone itself, so a bone that is not in the model takes its scale with it.
static void WarnDroppedBoneScale(const Anim& panim, const src::Source& source,
                                 const src::SourceAnim& clip, int firstFrame) {
    for (int b = 0; b < source.numbones; b++) {
        const int global = source.boneLocalToGlobal[b];
        if (global >= 0 && source.boneGlobalToLocal[global] == b)
            continue;

        for (int j = 0; j < panim.numframes; j++) {
            const int frame = std::clamp(firstFrame + j, 0, clip.numframes - 1);
            if (!IsBoneScaled(clip.frames[frame][b].scale))
                continue;
            pulse::diag::Warnf("animation \"%s\": bone \"%s\" is scaled but was collapsed, "
                               "so its scale is ignored\n",
                               panim.name.c_str(), source.localBone[b].name.c_str());
            break;
        }
    }
}

// The compile's own bind pose, in `panim`'s space - what $bindposeanimation
// holds and what `copypose bindpose` copies.
//
// The bone table holds the RAW source bind pose: BuildRawTransforms' root
// transform is never folded into it, because every clip picks that up in
// ConvertAnimation instead. Anything reading the table directly skips
// ConvertAnimation, so it has to do the same root transform itself or it lands
// g_defaultrotation (90 deg Z) off from every animation in the same model.
// Mirrors BuildRawTransforms.
static void BuildBindPose(const Ctx& ctx, const Anim& panim, std::vector<src::SrcBonePose>& pose) {
    const CompiledModel& m = *ctx.out;
    const float bpScale = panim.ignorescale ? panim.scale / ctx.in->scale : panim.scale;
    matrix3x4 rootxform;
    pm::AngleMatrix(panim.rotation, rootxform);

    pose.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        Vector3 pos{m.bones[k].pos.x * bpScale, m.bones[k].pos.y * bpScale,
                    m.bones[k].pos.z * bpScale};
        RadianEuler rot = m.bones[k].rot;
        if (m.bones[k].parent == -1) {
            const Vector3 tmp{pos.x - panim.adjust.x, pos.y - panim.adjust.y,
                              pos.z - panim.adjust.z};
            pos = pm::VectorRotate(tmp, rootxform);
            matrix3x4 rotm;
            pm::AngleMatrix(rot, rotm);
            const matrix3x4 bonematrix = pm::ConcatTransforms(rootxform, rotm);
            Vector3 dummy;
            pm::MatrixAngles(bonematrix, rot, dummy);
        }
        ClipRotations(rot);
        pose[k].pos = pos;
        pose[k].rot = rot;
    }
}

bool RemapAnimations(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (Anim& panim : m.anims) {
        // $bindposeanimation / $bindposesequence: the clip is the final bone
        // table's own local bind transforms, held for every frame - there is no
        // source to sample.
        if (panim.isBindPose) {
            if (m.bones.empty()) {
                if (err)
                    *err = "no bind pose for \"" + panim.name +
                           "\" - the model has no skeleton";
                return false;
            }
            std::vector<src::SrcBonePose> pose;
            BuildBindPose(ctx, panim, pose);
            panim.sanim.assign(panim.numframes, pose);
            continue;
        }

        src::Source* psource = panim.src;
        src::SourceAnim* pSourceAnim =
            psource ? src::FindSourceAnim(*psource, panim.animationname.c_str()) : nullptr;

        panim.sanim.resize(panim.numframes);
        if (!pSourceAnim) {
            for (int j = 0; j < panim.numframes; j++)
                panim.sanim[j].assign(m.bones.size(), src::SrcBonePose{});
            continue;
        }

        // Exclude realignments marked ignoreanimation during source conversion.
        std::vector<SrcRealignSave> savedRealign;
        const bool overrode = PushAnimSrcRealignOverride(ctx, savedRealign);

        int n = panim.startframe - pSourceAnim->startframe;
        for (int j = 0; j < panim.numframes; j++) {
            ConvertAnimation(ctx, psource, pSourceAnim, n + j,
                             panim.ignorescale ? panim.scale / ctx.in->scale : panim.scale,
                             panim.adjust, panim.rotation, panim.sanim[j]);
        }
        WarnDroppedBoneScale(panim, *psource, *pSourceAnim, n);

        if (overrode)
            PopAnimSrcRealignOverride(ctx, savedRealign);
    }
    return true;
}

// ---------------------------------------------------------------------------
// buildAnimationWeights: resolve each weightlist to
// per-global-bone weight/posweight arrays. List 0 is the implicit default
// (all roots 1, everything inherits); named lists zero the roots and only
// listed subtrees get weight. QUIRK kept: lists >= 1 seed children from list
// 0's PRE-inheritance values (usually -1), so inheritance still applies.
// ---------------------------------------------------------------------------
void BuildAnimationWeights(Ctx& ctx, std::vector<WeightList>& lists) {
    CompiledModel& m = *ctx.out;
    size_t numbones = m.bones.size();

    // list 0 = default; script lists follow (index i in CompileInput -> i+1). $defaultweightlist
    // entries land in slot 0 and resolve through the normal list-0 path (roots 1, inheritance).
    lists.clear();
    lists.emplace_back(); // default
    lists[0].name = "default";
    lists[0].entries = ctx.in->defaultWeights;
    for (const WeightList& wl : ctx.in->weightlists)
        lists.push_back(wl);

    for (size_t i = 0; i < lists.size(); i++) {
        lists[i].weight.assign(numbones, 0.0f);
        lists[i].posweight.assign(numbones, 0.0f);

        if (i == 0) {
            for (size_t j = 0; j < numbones; j++) {
                if (m.bones[j].parent != -1) {
                    lists[i].weight[j] = -1; // uninitialized
                } else {
                    lists[i].weight[j] = 1;
                    lists[i].posweight[j] = 1;
                }
            }
        } else {
            for (size_t j = 0; j < numbones; j++) {
                if (m.bones[j].parent != -1) {
                    lists[i].weight[j] = lists[0].weight[j];
                    lists[i].posweight[j] = lists[0].posweight[j];
                } else {
                    lists[i].weight[j] = 0;
                    lists[i].posweight[j] = 0;
                }
            }
        }

        // match up authored weights
        for (const WeightList::Entry& e : lists[i].entries) {
            int k = FindGlobalBone(m, e.bone);
            if (k == -1) {
                pulse::diag::Warnf("unknown bone reference '%s' in weightlist '%s'\n",
                        e.bone.c_str(), lists[i].name.c_str());
            } else {
                lists[i].weight[k] = e.weight;
                lists[i].posweight[k] = e.posweight;
            }
        }
    }

    // copy weights forward (children inherit from parents)
    for (size_t i = 0; i < lists.size(); i++) {
        for (size_t j = 0; j < numbones; j++) {
            if (lists[i].weight[j] < 0.0f && m.bones[j].parent != -1) {
                lists[i].weight[j] = lists[i].weight[m.bones[j].parent];
                lists[i].posweight[j] = lists[i].posweight[m.bones[j].parent];
            }
        }
    }
}

static void SetAnimationWeight(Ctx& ctx, const std::vector<WeightList>& lists, Anim& panim, int index) {
    size_t numbones = ctx.out->bones.size();
    panim.weight.resize(numbones);
    panim.posweight.resize(numbones);
    for (size_t k = 0; k < numbones; k++) {
        panim.weight[k] = lists[index].weight[k];
        panim.posweight[k] = lists[index].posweight[k];
    }
}

// The scale that turns `base` into `scale` when multiplied on top of it.
static Vector3 ScaleRatio(const Vector3& scale, const Vector3& base) {
    return {base.x != 0.0f ? scale.x / base.x : 1.0f, base.y != 0.0f ? scale.y / base.y : 1.0f,
            base.z != 0.0f ? scale.z / base.z : 1.0f};
}

static Vector3 LerpScale(const Vector3& a, const Vector3& b, float s) {
    return {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s};
}

// subtractBaseAnimations: create delta animations.
static bool SubtractBaseAnimations(Ctx& ctx, const Anim& psrc, Anim& pdest, int srcframe,
                            int flags, std::string* err) {
    CompiledModel& m = *ctx.out;

    if (srcframe < 0 || srcframe >= psrc.numframes) {
        if (err)
            *err = "subtract frame " + std::to_string(srcframe) + " out of range for " + psrc.name;
        return false;
    }

    std::vector<src::SrcBonePose> src(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++)
        src[k] = psrc.sanim[srcframe][k];

    for (size_t k = 0; k < m.bones.size(); k++) {
        for (int j = 0; j < pdest.numframes; j++) {
            if (pdest.weight[k] > 0) {
                Quaternion qsrc, qdest;
                pm::AngleQuaternion(src[k].rot, qsrc);
                pm::AngleQuaternion(pdest.sanim[j][k].rot, qdest);
                if (flags & STUDIO_POST) {
                    // find pdest in src's reference frame
                    pm::QuaternionSMAngles(-1, qsrc, qdest, pdest.sanim[j][k].rot);
                    pdest.sanim[j][k].pos = {pdest.sanim[j][k].pos.x - src[k].pos.x,
                                             pdest.sanim[j][k].pos.y - src[k].pos.y,
                                             pdest.sanim[j][k].pos.z - src[k].pos.z};
                } else {
                    // find src in pdest's reference frame
                    pm::QuaternionMAAngles(qdest, -1, qsrc, pdest.sanim[j][k].rot);
                    pdest.sanim[j][k].pos = {src[k].pos.x - pdest.sanim[j][k].pos.x,
                                             src[k].pos.y - pdest.sanim[j][k].pos.y,
                                             src[k].pos.z - pdest.sanim[j][k].pos.z};
                }
                pdest.sanim[j][k].scale = ScaleRatio(pdest.sanim[j][k].scale, src[k].scale);
            }
        }
    }
    return true;
}

// processAnimations: default weights, then per-anim commands IN ORDER,
// then loop forcing. Sequence weight merge at the end.
// Fit y = Ax^2 + Bx + C through three points (Newton divided differences).
// Returns false when two x values coincide, leaving A/B/C untouched.
static bool SolveInverseQuadratic(float x1, float y1, float x2, float y2, float x3, float y3,
                           float& a, float& b, float& c) {
    if (x1 == x2 || x1 == x3 || x2 == x3)
        return false;

    const double slope12 = (double(y2) - y1) / (double(x2) - x1);
    const double slope23 = (double(y3) - y2) / (double(x3) - x2);
    const double qa = (slope23 - slope12) / (double(x3) - x1);
    const double qb = slope12 - qa * (double(x1) + x2);
    const double qc = y1 - (qa * x1 + qb) * x1;

    a = static_cast<float>(qa);
    b = static_cast<float>(qb);
    c = static_cast<float>(qc);
    return true;
}

// Rotation bits of a motion extraction type: which root axes turn with the extracted travel.
constexpr int kMotionRotX = 0x0200, kMotionRotY = 0x0400, kMotionRotZ = 0x0800;
constexpr int kMotionHoldX = 0x0001, kMotionHoldXR = 0x0008; // Y and Z are the next two bits
constexpr int kMotionMoveX = 0x0040, kMotionMoveY = 0x0080, kMotionMoveZ = 0x0100;
constexpr int kMotionLinear = 0x1000, kMotionQuadratic = 0x2000;

struct MotionSpeeds {
    float start, end;
};

// Speeds at both ends of a span, from the distance covered by the midpoint (d1) and by the
// end (d2). A quadratic path through (0,0), (1/2,d1), (1,d2) gives v0 = 4*d1 - d2 and
// v1 = 3*d2 - 4*d1; a negative speed means the path reverses, so that end is pinned to zero.
static MotionSpeeds EstimateMotionSpeeds(float d1, float d2, bool linear) {
    const float v0 = 4 * d1 - d2;
    const float v1 = 3 * d2 - 4 * d1;

    if (linear)
        return {d2, d2};
    if (v0 < 0.0f)
        return {0.0f, d2 * 2.0f};
    if (v1 < 0.0f)
        return {d2 * 2.0f, 0.0f};

    // Both speeds within about 20% of their sum: treat the span as constant speed.
    if (v0 + v1 > 0.01f && std::fabs(v0 - v1) / (v0 + v1) < 0.2f)
        return {d2, d2};
    return {v0, v1};
}

// Yaw of the extracted turn. `full` is the angle to the end frame and `half` the angle to
// the midpoint; a turn past half a revolution reads as the short way round, so the midpoint
// decides which direction to unwrap.
static float UnwrappedYaw(float full, float half) {
    const float pi = static_cast<float>(kPiD);

    if (full > pi) half -= 2 * pi;
    if (full < -pi) half += 2 * pi;
    if (half > pi) half -= 2 * pi;
    if (half < -pi) half += 2 * pi;

    if (half > pi / 4 && full < 0) full += 2 * pi;
    if (half < -pi / 4 && full > 0) full -= 2 * pi;
    return full;
}

// Root rotation to extract: the turn from the reference pose to the end frame, limited to
// the axes the motion type enables.
static RadianEuler ExtractedRootRotation(const Anim& panim, const Anim& refAnim, int root,
                                         int refFrame, int midFrame, int endFrame,
                                         int motiontype) {
    RadianEuler rot{0, 0, 0};
    if (!(motiontype & (kMotionRotX | kMotionRotY | kMotionRotZ)))
        return rot;

    Quaternion refQ, midQ, endQ;
    pm::AngleQuaternion(refAnim.sanim[refFrame][root].rot, refQ);
    pm::AngleQuaternion(panim.sanim[midFrame][root].rot, midQ);
    pm::AngleQuaternion(panim.sanim[endFrame][root].rot, endQ);

    Quaternion midDelta, endDelta;
    pm::QuaternionMA(midQ, -1.0f, refQ, midDelta);
    pm::QuaternionMA(endQ, -1.0f, refQ, endDelta);

    // Euler angles of a delta reduced to one axis (w is kept so it stays a rotation).
    auto singleAxis = [](const Quaternion& delta, float x, float y, float z) {
        Quaternion q{x, y, z, delta.w};
        pm::QuaternionNormalize(q);

        RadianEuler angles;
        pm::QuaternionAngles(q, angles);
        return angles;
    };

    if (motiontype & kMotionRotX)
        rot.x = singleAxis(endDelta, endDelta.x, 0, 0).x;
    if (motiontype & kMotionRotY)
        rot.y = singleAxis(endDelta, 0, endDelta.y, 0).y;
    if (motiontype & kMotionRotZ) {
        const float full = singleAxis(endDelta, 0, 0, endDelta.z).z;
        const float half = singleAxis(midDelta, 0, 0, midDelta.z).z;
        rot.z = UnwrappedYaw(full, half);
    }
    return rot;
}

// Re-expresses every root bone of one frame relative to `adjustment`.
static void RemoveRootMotion(CompiledModel& m, Anim& panim, int frame, const matrix3x4& adjustment) {
    for (size_t k = 0; k < m.bones.size(); k++) {
        if (m.bones[k].parent != -1)
            continue;

        src::SrcBonePose& pose = panim.sanim[frame][k];
        matrix3x4 local;
        pm::AngleMatrix(pose.rot, pose.pos, local);
        local = pm::ConcatTransforms(adjustment, local);
        pm::MatrixAngles(local, pose.rot, pose.pos);
    }
}

// extractLinearMotion: pull the root bone's travel out of
// the animation into a movement key, leaving the clip animating in place. The
// motiontype bits pick which components are extracted.
static bool ExtractLinearMotion(Ctx& ctx, Anim& panim, int motiontype, int iStartFrame,
                         int iEndFrame, int iSrcFrame, Anim& refAnim, int iRefFrame,
                         std::string* err) {
    CompiledModel& m = *ctx.out;
    if (panim.numframes <= 1) {
        if (err) *err = "can't extract motion from " + panim.name +
                        " - it has only one frame";
        return false;
    }
    if (panim.piecewisemove.size() >= static_cast<size_t>(lim::kMaxMoveKeys)) {
        if (err) *err = "too many piecewise movement keys in " + panim.name;
        return false;
    }
    if (iEndFrame > panim.numframes - 1) iEndFrame = panim.numframes - 1;
    if (iSrcFrame > panim.numframes - 1) iSrcFrame = panim.numframes - 1;
    if (iStartFrame >= iEndFrame) {
        pulse::diag::Warnf("motion extraction ignored, no frames "
                             "remaining in %s\n", panim.name.c_str());
        return true;
    }

    const float midpoint = (iStartFrame + iSrcFrame) / 2.0f;
    const int iMidFrame = static_cast<int>(midpoint);
    const float midBlend = midpoint - iMidFrame;

    const int root = ctx.rootIndex; // $root
    const RadianEuler rot =
        ExtractedRootRotation(panim, refAnim, root, iRefFrame, iMidFrame, iSrcFrame, motiontype);

    matrix3x4 adjmatrix;
    pm::AngleMatrix(rot, adjmatrix);
    const Vector3 refPos = pm::VectorRotate(refAnim.sanim[iRefFrame][root].pos, adjmatrix);

    // Travel from the reference to the midpoint (p1) and to the end frame (p2), per enabled axis.
    const Vector3& mid0 = panim.sanim[iMidFrame][root].pos;
    const Vector3& mid1 = panim.sanim[iMidFrame + 1][root].pos;
    const Vector3 endPos = panim.sanim[iSrcFrame][root].pos;
    Vector3 p1{mid0.x * (1 - midBlend) + mid1.x * midBlend - refPos.x,
               mid0.y * (1 - midBlend) + mid1.y * midBlend - refPos.y,
               mid0.z * (1 - midBlend) + mid1.z * midBlend - refPos.z};
    Vector3 p2{endPos.x - refPos.x, endPos.y - refPos.y, endPos.z - refPos.z};
    if (!(motiontype & kMotionMoveX)) p1.x = p2.x = 0;
    if (!(motiontype & kMotionMoveY)) p1.y = p2.y = 0;
    if (!(motiontype & kMotionMoveZ)) p1.z = p2.z = 0;

    const int numframes = iEndFrame - iStartFrame + 1;
    if (numframes < 1)
        return true;
    const float lastFrame = static_cast<float>(numframes - 1);

    const float endDistance = VectorLength(p2);
    const MotionSpeeds speeds =
        EstimateMotionSpeeds(VectorLength(p1), endDistance, (motiontype & kMotionLinear) != 0);

    Vector3 direction{0, 0, 0};
    if (endDistance > 0.0f)
        direction = {p2.x / endDistance, p2.y / endDistance, p2.z / endDistance};

    // Quadratic motion fits a path per axis through the start, midpoint and end.
    Vector3 A{}, B{}, C{};
    if (motiontype & kMotionQuadratic) {
        SolveInverseQuadratic(0, 0, 0.5f, p1.x, 1.0f, p2.x, A.x, B.x, C.x);
        SolveInverseQuadratic(0, 0, 0.5f, p1.y, 1.0f, p2.y, A.y, B.y, C.y);
        SolveInverseQuadratic(0, 0, 0.5f, p1.z, 1.0f, p2.z, A.z, B.z, C.z);
    }

    Vector3 adjpos{};
    RadianEuler adjangle{};
    int frame = 0;
    for (; frame < numframes; frame++) {
        const float t = frame / lastFrame;

        if (motiontype & kMotionQuadratic) {
            adjpos = {t * t * A.x + t * B.x + C.x, t * t * A.y + t * B.y + C.y,
                      t * t * A.z + t * B.z + C.z};
        } else {
            const float distance = speeds.start * t + 0.5f * (speeds.end - speeds.start) * t * t;
            adjpos = {direction.x * distance, direction.y * distance, direction.z * distance};
        }
        adjangle = {rot.x * t, rot.y * t, rot.z * t};

        pm::AngleMatrix(adjangle, adjpos, adjmatrix);
        adjmatrix = pm::MatrixInvert(adjmatrix);
        RemoveRootMotion(m, panim, frame + iStartFrame, adjmatrix);
    }
    // frames past the extracted span keep the final adjustment
    for (; frame + iStartFrame < panim.numframes; frame++)
        RemoveRootMotion(m, panim, frame + iStartFrame, adjmatrix);

    // Each key continues from the pose the previous key ended on.
    panim.piecewisemove.emplace_back();
    LinearMove& key = panim.piecewisemove.back();
    const size_t keyCount = panim.piecewisemove.size();
    key.endframe = iEndFrame;
    key.flags = motiontype;
    if (keyCount > 1) {
        const LinearMove& prev = panim.piecewisemove[keyCount - 2];
        matrix3x4 spanPose, prevPose;
        pm::AngleMatrix(adjangle, adjpos, spanPose);
        pm::AngleMatrix(prev.rot, prev.pos, prevPose);

        const matrix3x4 total = pm::ConcatTransforms(prevPose, spanPose);
        pm::MatrixAngles(total, key.rot, key.pos);
        key.vector = {key.pos.x - prev.pos.x, key.pos.y - prev.pos.y, key.pos.z - prev.pos.z};
    } else {
        key.pos = adjpos;
        key.rot = adjangle;
        key.vector = key.pos;
    }

    const float travel = VectorLength(key.vector);
    if (travel > 0.0f)
        key.vector = {key.vector.x / travel, key.vector.y / travel, key.vector.z / travel};

    key.v0 = speeds.start;
    key.v1 = speeds.end;
    return true;
}

// addDeltas: blend a per-bone delta into one frame at
// weight s. Bones the weightlist zeroes out are left alone.
static void AddDeltas(CompiledModel& m, Anim& panim, int frame, float s,
               const std::vector<Vector3>& deltaPos,
               const std::vector<Quaternion>& deltaQ) {
    if (frame < 0 || frame >= panim.numframes)
        return;
    for (size_t k = 0; k < m.bones.size(); k++) {
        if (panim.weight[k] <= 0.0f)
            continue;
        Quaternion q;
        pm::AngleQuaternion(panim.sanim[frame][k].rot, q);
        pm::QuaternionSMAngles(s, deltaQ[k], q, panim.sanim[frame][k].rot);
        panim.sanim[frame][k].pos.x += s * deltaPos[k].x;
        panim.sanim[frame][k].pos.y += s * deltaPos[k].y;
        panim.sanim[frame][k].pos.z += s * deltaPos[k].z;
    }
}

// calcPosition: where the clip has travelled to by iFrame, from the piecewise
// motion an earlier walkframe extracted. Zero when nothing was extracted.
static Vector3 CalcPosition(const Anim& panim, int iFrame) {
    Vector3 vecPos{};
    if (panim.piecewisemove.empty() || panim.numframes <= 1)
        return vecPos;

    int loops = 0;
    while (iFrame >= (panim.numframes - 1)) {
        loops++;
        iFrame -= panim.numframes - 1;
    }

    float prevframe = 0.0f;
    for (const LinearMove& pmove : panim.piecewisemove) {
        if (pmove.endframe >= iFrame) {
            const float span = pmove.endframe - prevframe;
            const float f = span > 0.0f ? (iFrame - prevframe) / span : 0.0f;
            const float d = pmove.v0 * f + 0.5f * (pmove.v1 - pmove.v0) * f * f;
            vecPos = {vecPos.x + d * pmove.vector.x, vecPos.y + d * pmove.vector.y,
                      vecPos.z + d * pmove.vector.z};
            if (loops != 0) {
                const LinearMove& last = panim.piecewisemove.back();
                vecPos = {vecPos.x + loops * last.pos.x, vecPos.y + loops * last.pos.y,
                          vecPos.z + loops * last.pos.z};
            }
            return vecPos;
        }
        prevframe = static_cast<float>(pmove.endframe);
        vecPos = pmove.pos;
    }
    return vecPos;
}

Vector3 CalcMovement(const Anim& panim, int iFrom, int iTo) {
    return VecSub(CalcPosition(panim, iTo), CalcPosition(panim, iFrom));
}

// A per-anim command that indexes a script-supplied frame must reject an
// out-of-range one, or the sanim read runs off the end and crashes.
static bool CheckAnimFrame(const Anim& a, int frame, const char* what,
                           const char* cmdName, std::string* err) {
    if (frame < 0 || frame >= a.numframes) {
        if (err)
            *err = std::string(cmdName) + ": " + what + " " + std::to_string(frame) +
                   " out of range [0, " + std::to_string(a.numframes - 1) + "] for " + a.name;
        return false;
    }
    return true;
}

// discardchannels: a dropped channel is reset to the bone's rest value (zero for a delta clip), which
// the compressor writes as no data. A bone dropped whole also loses its weight, so it stays out of
// the sequence's blend as well.
static void ApplyDiscardChannels(CompiledModel& m, Anim& panim) {
    const bool isDelta = (panim.flags & STUDIO_DELTA) != 0;
    const size_t frames = std::min(static_cast<size_t>(panim.numframes), panim.sanim.size());

    for (const AnimCmd& cmd : panim.cmds) {
        if (cmd.kind != AnimCmd::DiscardChannels)
            continue;

        for (const ChannelDiscard& d : cmd.discards) {
            int first = 0;
            int last = static_cast<int>(m.bones.size()) - 1;
            if (!d.bone.empty()) {
                first = last = FindGlobalBone(m, d.bone);
                if (first == -1) {
                    pulse::diag::Warnf("discardchannels: unknown bone \"%s\" in %s - ignored\n",
                                       d.bone.c_str(), panim.name.c_str());
                    continue;
                }
            }

            for (int j = first; j <= last; j++) {
                const int posAxes = d.wholeBone ? 7 : d.posAxes;
                const int rotAxes = d.wholeBone ? 7 : d.rotAxes;
                if (d.wholeBone) {
                    panim.weight[j] = 0.0f;
                    panim.posweight[j] = 0.0f;
                }

                for (size_t n = 0; n < frames; n++) {
                    src::SrcBonePose& pose = panim.sanim[n][j];
                    for (int axis = 0; axis < 3; axis++) {
                        const int bit = 1 << axis;
                        if (posAxes & bit)
                            (&pose.pos.x)[axis] = isDelta ? 0.0f : (&m.bones[j].pos.x)[axis];
                        if (rotAxes & bit)
                            (&pose.rot.x)[axis] = isDelta ? 0.0f : (&m.bones[j].rot.x)[axis];
                    }
                }
            }
        }
    }
}

// The last frame whole-clip motion extraction reads. A clip that does not loop stops `rollback` seconds early, so its
// last frames do not pop; a looping one uses the whole range.
static int WholeMotionEnd(const Anim& panim, int startFrame, float rollback) {
    if (panim.flags & STUDIO_LOOPING)
        return panim.numframes - 1;

    const int frames = static_cast<int>(panim.fps * rollback);
    return std::max(std::min(startFrame + 1, panim.numframes - 1), panim.numframes - frames - 1);
}

// X / Y / Z / XR / YR / ZR on a whole clip: every root bone stays at its first frame on that axis.
static void HoldRootAxes(const CompiledModel& m, Anim& panim) {
    for (size_t k = 0; k < m.bones.size(); k++) {
        if (m.bones[k].parent != -1)
            continue;

        const src::SrcBonePose first = panim.sanim[0][k];
        for (int j = 1; j < panim.numframes; j++) {
            src::SrcBonePose& pose = panim.sanim[j][k];
            for (int axis = 0; axis < 3; axis++) {
                if (panim.motiontype & (kMotionHoldX << axis))
                    (&pose.pos.x)[axis] = (&first.pos.x)[axis];
                if (panim.motiontype & (kMotionHoldXR << axis))
                    (&pose.rot.x)[axis] = (&first.rot.x)[axis];
            }
        }
    }
}

bool ProcessAnimations(Ctx& ctx, const std::vector<WeightList>& weightlists, std::string* err) {
    CompiledModel& m = *ctx.out;

    // $root: the bone motion extraction and alignment work from. An unknown name falls back to bone
    // 0, like stock studiomdl.
    if (!ctx.in->primaryRootBone.empty()) {
        ctx.rootIndex = FindGlobalBone(m, ctx.in->primaryRootBone);
        if (ctx.rootIndex == -1) {
            pulse::diag::Warnf("$root bone \"%s\" not found, using bone 0\n",
                         ctx.in->primaryRootBone.c_str());
            ctx.rootIndex = 0;
        }
    }

    for (size_t i = 0; i < m.anims.size(); ++i) {
        Anim& panim = m.anims[i];

        // default weightlist
        SetAnimationWeight(ctx, weightlists, panim, 0);

        // fixupMissingFrame: the source has no duplicate end frame, so extrapolate one from the
        // last delta and take frame 0's rotation. Runs before the cmds, like stock studiomdl.
        if (panim.fudgeloop && panim.numframes > 1 &&
            panim.sanim.size() >= static_cast<size_t>(panim.numframes)) {
            const int j = panim.numframes;
            const float scale = 1.0f / (j - 1.0f);
            panim.sanim.resize(j + 1);
            panim.sanim[j].assign(m.bones.size(), src::SrcBonePose{});
            for (size_t k = 0; k < m.bones.size(); k++) {
                const Vector3& last = panim.sanim[j - 1][k].pos;
                const Vector3& first = panim.sanim[0][k].pos;
                const Vector3 delta{last.x - first.x, last.y - first.y, last.z - first.z};
                panim.sanim[j][k].pos = {last.x + scale * delta.x, last.y + scale * delta.y,
                                         last.z + scale * delta.z};
                panim.sanim[j][k].rot = panim.sanim[0][k].rot;
                panim.sanim[j][k].scale = panim.sanim[0][k].scale;
            }
            panim.numframes = j + 1;
        }

        // startframe walks forward as motion commands consume ranges
        int motionStartFrame = 0;
        for (const AnimCmd& cmd : panim.cmds) {
            switch (cmd.kind) {
            case AnimCmd::Weights:
                SetAnimationWeight(ctx, weightlists, panim, cmd.weightlistIndex);
                break;
            case AnimCmd::Subtract:
                panim.flags |= STUDIO_DELTA;
                if (!SubtractBaseAnimations(ctx, m.anims[cmd.subtractAnim], panim,
                                            cmd.subtractFrame, cmd.subtractFlags, err))
                    return false;
                break;
            case AnimCmd::NumFrames: {
                // CMD_NUMFRAMES -> forceNumframes: clip or pad the clip to a fixed length, padding
                // with copies of its last frame. Clipping just shortens it; the frames past the new
                // end are left alone, like stock studiomdl.
                if (cmd.numframes > panim.numframes) {
                    if (panim.sanim.size() < static_cast<size_t>(cmd.numframes))
                        panim.sanim.resize(cmd.numframes);
                    for (int j = panim.numframes; j < cmd.numframes; j++)
                        panim.sanim[j] = panim.sanim[panim.numframes - 1];
                }
                panim.numframes = cmd.numframes;
                break;
            }
            case AnimCmd::AppendAnim: {
                // CMD_APPENDANIM: grow the clip and copy the
                // reference animation's frames onto the end.
                Anim& ref = m.anims[cmd.refAnim];
                const int prev = panim.numframes;
                panim.numframes = prev + ref.numframes;
                panim.sanim.resize(panim.numframes);
                for (int j = prev; j < panim.numframes; j++) {
                    panim.sanim[j].assign(m.bones.size(), src::SrcBonePose{});
                    for (size_t k = 0; k < m.bones.size(); k++)
                        panim.sanim[j][k] = ref.sanim[j - prev][k];
                }
                panim.endframe = panim.startframe + panim.numframes - 1;
                break;
            }
            case AnimCmd::BoneDriver: {
                // CMD_BONEDRIVER: overwrite one position axis
                // of a bone, either flat or smoothstep-ramped over the range.
                const int bone = FindGlobalBone(m, cmd.alignBone);
                if (bone == -1) {
                    if (err) *err = "unable to find bone " + cmd.alignBone +
                                    " for bonedriver in " + panim.name;
                    return false;
                }
                // DriverHelperRanges: 0 outside start..end, 1 between peak and
                // tail, smoothstep across each shoulder
                auto ramp = [&](int f) -> float {
                    if (f <= cmd.driverStart || f >= cmd.driverEnd) return 0.0f;
                    if (f >= cmd.driverPeak && f <= cmd.driverTail) return 1.0f;
                    const float a = static_cast<float>(
                        (f > cmd.driverStart && f < cmd.driverPeak) ? cmd.driverStart
                                                                    : cmd.driverEnd);
                    const float b = static_cast<float>(
                        (f > cmd.driverStart && f < cmd.driverPeak) ? cmd.driverPeak
                                                                    : cmd.driverTail);
                    float x = (static_cast<float>(f) - a) / (b - a);
                    x = x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
                    x = x * x * (3.0f - 2.0f * x);
                    return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
                };
                for (int j = 0; j < panim.numframes; j++) {
                    float* axis = &(&panim.sanim[j][bone].pos.x)[cmd.driverAxis];
                    if (cmd.driverAll) {
                        *axis = cmd.driverValue;
                    } else {
                        const float s = ramp(j);
                        *axis = *axis + (cmd.driverValue - *axis) * s; // Lerp
                    }
                }
                break;
            }
            case AnimCmd::Derivative: {
                // createDerivative: each frame becomes its scaled delta from the
                // previous; frame 0 wraps to the last frame (second-to-last when
                // looping). Only bones with weight are touched.
                int last = panim.numframes - 1;
                if (panim.flags & STUDIO_LOOPING) last--;
                if (last < 0) break;
                std::vector<src::SrcBonePose> orig(panim.sanim[last]);
                for (int j = panim.numframes - 1; j >= 0; j--) {
                    const std::vector<src::SrcBonePose>& psrc =
                        (j - 1 >= 0) ? panim.sanim[j - 1] : orig;
                    for (size_t k = 0; k < m.bones.size(); k++) {
                        if (panim.weight[k] <= 0.0f)
                            continue;
                        Quaternion qs, qd;
                        pm::AngleQuaternion(psrc[k].rot, qs);
                        pm::AngleQuaternion(panim.sanim[j][k].rot, qd);
                        pm::QuaternionSMAngles(-1.0f, qs, qd, panim.sanim[j][k].rot);
                        panim.sanim[j][k].pos = VecSub(panim.sanim[j][k].pos, psrc[k].pos);
                        Quaternion q;
                        pm::AngleQuaternion(panim.sanim[j][k].rot, q);
                        pm::QuaternionScale(q, cmd.derivativeScale, q);
                        pm::QuaternionAngles(q, panim.sanim[j][k].rot);
                        panim.sanim[j][k].pos = {
                            panim.sanim[j][k].pos.x * cmd.derivativeScale,
                            panim.sanim[j][k].pos.y * cmd.derivativeScale,
                            panim.sanim[j][k].pos.z * cmd.derivativeScale};
                    }
                }
                break;
            }
            case AnimCmd::NoAnim: {
                // clearAnimations: an all-zero delta. Without keepduration,
                // collapse to one zeroed frame and clear the weights.
                panim.flags |= STUDIO_DELTA | STUDIO_ALLZEROS;
                if (!cmd.keepDuration) {
                    panim.numframes = 1;
                    panim.startframe = 0;
                    panim.endframe = 1;
                    if (panim.sanim.empty())
                        panim.sanim.resize(1);
                    panim.sanim[0].assign(m.bones.size(), src::SrcBonePose{});
                    for (size_t k = 0; k < m.bones.size(); k++) {
                        panim.weight[k] = 0.0f;
                        panim.posweight[k] = 0.0f;
                    }
                }
                break;
            }
            case AnimCmd::LinearDelta: {
                // linearDelta: subtract a frame0->last baseline (POST ordering);
                // splinedelta eases the interpolation with 3s^2-2s^3.
                panim.flags |= STUDIO_DELTA;
                const int srcframe = panim.numframes - 1;
                std::vector<src::SrcBonePose> s0(panim.sanim[0]);
                std::vector<src::SrcBonePose> s1(panim.sanim[srcframe]);
                for (size_t k = 0; k < m.bones.size(); k++) {
                    if (panim.weight[k] <= 0.0f)
                        continue;
                    Quaternion q0, q1;
                    pm::AngleQuaternion(s0[k].rot, q0);
                    pm::AngleQuaternion(s1[k].rot, q1);
                    for (int j = 0; j < panim.numframes; j++) {
                        float s = (panim.numframes > 1)
                                      ? static_cast<float>(j) / (panim.numframes - 1)
                                      : 1.0f;
                        if (cmd.splineDelta)
                            s = 3 * s * s - 2 * s * s * s;
                        const Vector3 basePos = {
                            s0[k].pos.x * (1 - s) + s1[k].pos.x * s,
                            s0[k].pos.y * (1 - s) + s1[k].pos.y * s,
                            s0[k].pos.z * (1 - s) + s1[k].pos.z * s};
                        Quaternion qs, qcur;
                        pm::QuaternionSlerp(q0, q1, s, qs);
                        pm::AngleQuaternion(panim.sanim[j][k].rot, qcur);
                        pm::QuaternionSMAngles(-1.0f, qs, qcur, panim.sanim[j][k].rot);
                        panim.sanim[j][k].pos = VecSub(panim.sanim[j][k].pos, basePos);
                        panim.sanim[j][k].scale = ScaleRatio(
                            panim.sanim[j][k].scale, LerpScale(s0[k].scale, s1[k].scale, s));
                    }
                }
                break;
            }
            case AnimCmd::Compress: {
                // reencodeAnimation: keep frame 0, then every Nth frame.
                const int fs = cmd.compressFrames;
                int n = 1;
                for (int j = fs; j < panim.numframes; j += fs) {
                    for (size_t k = 0; k < m.bones.size(); k++)
                        panim.sanim[n][k] = panim.sanim[j][k];
                    n++;
                }
                panim.numframes = n;
                panim.fps = panim.fps / fs;
                break;
            }
            case AnimCmd::CounterRotate: {
                // counterRotateBone: keep each frame's world position but pin the
                // bone's world orientation, then solve back to local. Target is an
                // explicit angle or the bone's default pose.
                const int bone = FindGlobalBone(m, cmd.alignBone);
                if (bone == -1) {
                    if (err) *err = "unable to find bone " + cmd.alignBone +
                                    " to counterrotate in " + panim.name;
                    return false;
                }
                matrix3x4 target;
                if (cmd.counterHasTarget) {
                    pm::AngleMatrixDeg(cmd.counterAngles, target);
                } else {
                    matrix3x4 rootxform;
                    pm::AngleMatrix(panim.rotation, rootxform);
                    target = pm::ConcatTransforms(rootxform, m.bones[bone].boneToPose);
                }
                std::vector<matrix3x4> boneToWorld;
                for (int j = 0; j < panim.numframes; j++) {
                    CalcBoneTransforms(ctx, panim, j, boneToWorld);
                    matrix3x4 t = target;
                    t.m[0][3] = boneToWorld[bone].m[0][3];
                    t.m[1][3] = boneToWorld[bone].m[1][3];
                    t.m[2][3] = boneToWorld[bone].m[2][3];
                    boneToWorld[bone] = t;
                    SolveBone(m, panim, j, bone, boneToWorld);
                }
                break;
            }
            case AnimCmd::ForceBonePosRot: {
                // forceboneposrot: overwrite a bone's local pos and/or rotation
                // per frame. rot is world-space unless `local` or the bone is
                // rootless; a world rot converts through the parent each frame.
                const int bone = FindGlobalBone(m, cmd.alignBone);
                if (bone == -1) {
                    if (err) *err = "unable to find bone " + cmd.alignBone +
                                    " to forceboneposrot in " + panim.name;
                    return false;
                }
                const float sc = ctx.in->scale * panim.scale;
                const Vector3 vecPos = {cmd.forcePos.x * sc, cmd.forcePos.y * sc,
                                        cmd.forcePos.z * sc};
                matrix3x4 matRot;
                pm::AngleMatrixDeg(cmd.forceRot, matRot);
                const int parent = m.bones[bone].parent;
                // rootless/`local` path: QAngle(p,y,r) deg -> RadianEuler
                // (roll, pitch, yaw) rad
                const RadianEuler localRot = {cmd.forceRot.z * pm::kDeg2Rad,
                                              cmd.forceRot.x * pm::kDeg2Rad,
                                              cmd.forceRot.y * pm::kDeg2Rad};
                std::vector<matrix3x4> boneToWorld;
                for (int j = 0; j < panim.numframes; j++) {
                    if (cmd.forceDoPos)
                        panim.sanim[j][bone].pos = vecPos;
                    if (!cmd.forceDoRot)
                        continue;
                    if (parent == -1 || cmd.forceRotLocal) {
                        panim.sanim[j][bone].rot = localRot;
                    } else {
                        CalcBoneTransforms(ctx, panim, j, boneToWorld);
                        const matrix3x4 local = pm::ConcatTransforms(
                            pm::MatrixInvert(boneToWorld[parent]), matRot);
                        Vector3 tmp;
                        pm::MatrixAngles(local, panim.sanim[j][bone].rot, tmp);
                    }
                }
                break;
            }
            case AnimCmd::Match: {
                // processMatch: rotate every frame by the
                // difference between the two clips' first frames. `match` never
                // sets the position flag, so only rotation is matched.
                Anim& ref = m.anims[cmd.refAnim];
                std::vector<Quaternion> deltaQ(m.bones.size());
                for (size_t k = 0; k < m.bones.size(); k++) {
                    Quaternion qd, qs;
                    pm::AngleQuaternion(panim.sanim[0][k].rot, qd);
                    pm::AngleQuaternion(ref.sanim[0][k].rot, qs);
                    pm::QuaternionSM(-1.0f, qd, qs, deltaQ[k]);
                }
                for (int j = 0; j < panim.numframes; j++) {
                    for (size_t k = 0; k < m.bones.size(); k++) {
                        if (panim.weight[k] <= 0.0f)
                            continue;
                        Quaternion q;
                        pm::AngleQuaternion(panim.sanim[j][k].rot, q);
                        pm::QuaternionMAAngles(q, 1.0f, deltaQ[k], panim.sanim[j][k].rot);
                    }
                }
                break;
            }
            case AnimCmd::Motion:
            case AnimCmd::RefMotion: {
                // walkframe / walkalignto: extract up to the
                // command's end frame, then continue from there
                Anim& ref = (cmd.kind == AnimCmd::RefMotion && cmd.refAnim >= 0)
                                ? m.anims[cmd.refAnim] : panim;
                const int refFrame =
                    (cmd.kind == AnimCmd::RefMotion) ? cmd.destframe : motionStartFrame;
                if (cmd.kind == AnimCmd::RefMotion &&
                    (!CheckAnimFrame(ref, refFrame, "reference frame", "walkalign", err) ||
                     !CheckAnimFrame(panim, cmd.srcframe, "source frame", "walkalign", err)))
                    return false;

                const int endFrame =
                    cmd.motionToEnd ? WholeMotionEnd(panim, motionStartFrame, cmd.motionRollback)
                                    : cmd.motionEndFrame;
                const int srcFrame = cmd.motionToEnd ? panim.numframes - 1 : cmd.srcframe;
                if (!ExtractLinearMotion(ctx, panim, cmd.motiontype, motionStartFrame, endFrame,
                                         srcFrame, ref, refFrame, err))
                    return false;
                motionStartFrame = cmd.motionToEnd ? panim.numframes - 1 : cmd.motionEndFrame;
                break;
            }
            case AnimCmd::WorldspaceBlend: {
                // worldspaceBlend: slerp each bone's WORLD orientation toward the reference
                // animation by its animation weight, then back-solve to local space. Bone
                // lengths blend separately by posweight.
                Anim& ref = m.anims[cmd.refAnim];
                if (cmd.worldLoops && ref.numframes < 2) {
                    if (err) *err = "worldspaceblendloop: reference " + ref.name +
                                    " needs at least 2 frames";
                    return false;
                }
                if (!cmd.worldLoops &&
                    !CheckAnimFrame(ref, cmd.srcframe, "source frame", "worldspaceblend", err))
                    return false;
                const size_t nb = m.bones.size();
                std::vector<Quaternion> srcQ(nb);
                std::vector<Vector3> srcPos(nb);
                std::vector<matrix3x4> srcBoneToWorld, destBoneToWorld;
                Vector3 tmp;

                if (!cmd.worldLoops) {
                    CalcBoneTransforms(ctx, ref, cmd.srcframe, srcBoneToWorld);
                    for (size_t k = 0; k < nb; k++) {
                        pm::MatrixAngles(srcBoneToWorld[k], srcQ[k], tmp);
                        srcPos[k] = ref.sanim[cmd.srcframe][k].pos;
                    }
                }

                for (int j = 0; j < panim.numframes; j++) {
                    if (cmd.worldLoops) {
                        // CalcBoneTransformsCycle: sample the reference animation at this frame's
                        // cycle, offset by the start frame
                        float cycle = static_cast<float>(j) / (panim.numframes - 1);
                        cycle += static_cast<float>(cmd.srcframe) / (ref.numframes - 1);
                        const float fFrame = cycle * (ref.numframes - 1);
                        const int iFrame = static_cast<int>(fFrame);
                        const float s = fFrame - iFrame;
                        const int f1 = iFrame % (ref.numframes - 1);
                        const int f2 = (iFrame + 1) % (ref.numframes - 1);
                        srcBoneToWorld.resize(nb);
                        for (size_t k = 0; k < nb; k++) {
                            Quaternion q1, q2, q3;
                            pm::AngleQuaternion(ref.sanim[f1][k].rot, q1);
                            pm::AngleQuaternion(ref.sanim[f2][k].rot, q2);
                            pm::QuaternionSlerp(q1, q2, s, q3);
                            const Vector3& p1 = ref.sanim[f1][k].pos;
                            const Vector3& p2 = ref.sanim[f2][k].pos;
                            const Vector3 p3{p1.x + (p2.x - p1.x) * s,
                                             p1.y + (p2.y - p1.y) * s,
                                             p1.z + (p2.z - p1.z) * s};
                            RadianEuler e3;
                            pm::QuaternionAngles(q3, e3);
                            matrix3x4 bonematrix;
                            pm::AngleMatrix(e3, p3, bonematrix);
                            srcBoneToWorld[k] =
                                m.bones[k].parent == -1
                                    ? bonematrix
                                    : pm::ConcatTransforms(
                                          srcBoneToWorld[m.bones[k].parent], bonematrix);
                        }
                        for (size_t k = 0; k < nb; k++) {
                            pm::MatrixAngles(srcBoneToWorld[k], srcQ[k], tmp);
                            const int n = m.bones[k].parent;
                            if (n == -1) {
                                srcPos[k] = {srcBoneToWorld[k].m[0][3],
                                             srcBoneToWorld[k].m[1][3],
                                             srcBoneToWorld[k].m[2][3]};
                            } else {
                                const matrix3x4 local = pm::ConcatTransforms(
                                    pm::MatrixInvert(srcBoneToWorld[n]), srcBoneToWorld[k]);
                                srcPos[k] = {local.m[0][3], local.m[1][3], local.m[2][3]};
                            }
                        }
                    }

                    CalcBoneTransforms(ctx, panim, j, destBoneToWorld);

                    for (size_t k = 0; k < nb; k++) {
                        if (panim.weight[k] > 0.0f) {
                            Quaternion destQ, targetQ;
                            pm::MatrixAngles(destBoneToWorld[k], destQ, tmp);
                            pm::QuaternionSlerp(destQ, srcQ[k], panim.weight[k], targetQ);
                            // NOTE: tmp still holds the position MatrixAngles just wrote - stock
                            // studiomdl reuses it here, so the rebuilt matrix keeps the dest
                            // translation
                            RadianEuler e;
                            pm::QuaternionAngles(targetQ, e);
                            pm::AngleMatrix(e, tmp, destBoneToWorld[k]);
                        }

                        // back solve to local space
                        const int n = m.bones[k].parent;
                        if (n == -1) {
                            pm::MatrixAngles(destBoneToWorld[k], panim.sanim[j][k].rot, tmp);
                        } else {
                            const matrix3x4 local = pm::ConcatTransforms(
                                pm::MatrixInvert(destBoneToWorld[n]), destBoneToWorld[k]);
                            pm::MatrixAngles(local, panim.sanim[j][k].rot, tmp);
                            const float w = panim.posweight[k];
                            Vector3& dp = panim.sanim[j][k].pos;
                            dp = {dp.x + (srcPos[k].x - dp.x) * w,
                                  dp.y + (srcPos[k].y - dp.y) * w,
                                  dp.z + (srcPos[k].z - dp.z) * w};
                        }
                    }
                }
                break;
            }
            case AnimCmd::MatchBlend: {
                // matchBlend: correct this clip toward the reference animation at one frame, ramped in over
                // pre/post frames. The ramp wraps around the clip, so a looping animation also gets
                // its duplicate last frame updated.
                Anim& ref = m.anims[cmd.refAnim];
                if (!CheckAnimFrame(ref, cmd.srcframe, "source frame", "matchblend", err) ||
                    !CheckAnimFrame(panim, cmd.destframe, "destination frame", "matchblend", err))
                    return false;
                int pre = cmd.matchPre, post = cmd.matchPost;
                if (panim.flags & STUDIO_LOOPING) {
                    pre = std::max(pre, -panim.numframes);
                    post = std::min(post, panim.numframes);
                } else {
                    pre = std::max(pre, -cmd.destframe);
                    post = std::min(post, panim.numframes - cmd.destframe);
                }
                std::vector<Vector3> deltaPos(m.bones.size());
                std::vector<Quaternion> deltaQ(m.bones.size());
                for (size_t k = 0; k < m.bones.size(); k++) {
                    const src::SrcBonePose& sp = ref.sanim[cmd.srcframe][k];
                    const src::SrcBonePose& dp = panim.sanim[cmd.destframe][k];
                    deltaPos[k] = {sp.pos.x - dp.pos.x, sp.pos.y - dp.pos.y,
                                   sp.pos.z - dp.pos.z};
                    Quaternion qs, qd;
                    pm::AngleQuaternion(sp.rot, qs);
                    pm::AngleQuaternion(dp.rot, qd);
                    pm::QuaternionMA(qs, -1.0f, qd, deltaQ[k]);
                }
                for (int j = pre; j <= post; j++) {
                    float s = (j < 0) ? j / static_cast<float>(pre - 1)
                                      : j / static_cast<float>(post + 1);
                    // SimpleSpline(1 - s): 3v^2 - 2*(v^2)*v. The squaring is hoisted in stock
                    // studiomdl, and re-associating it changes the low bits - keep this shape
                    // exactly.
                    const float v = 1.0f - s;
                    const float v2 = v * v;
                    s = 3 * v2 - 2 * v2 * v;
                    int f = cmd.destframe + j;
                    if (f < 0)
                        f += panim.numframes - 1;
                    else
                        f = f % (panim.numframes - 1);
                    AddDeltas(m, panim, f, s, deltaPos, deltaQ);
                    if ((panim.flags & STUDIO_LOOPING) && f == 0)
                        AddDeltas(m, panim, panim.numframes - 1, s, deltaPos, deltaQ);
                }
                break;
            }
            case AnimCmd::CopyPose: {
                // copypose: hold one frame of another clip across a frame range
                // of this one. The source pose is taken as it stands - whatever
                // scale/transform that clip was built with is copied through.
                std::vector<src::SrcBonePose> pose;
                if (cmd.copyBindPose) {
                    // `bindpose` is data, not a clip: nothing can have edited it
                    // first, so this copy does not depend on declaration order
                    BuildBindPose(ctx, panim, pose);
                } else {
                    Anim& ref = m.anims[cmd.refAnim];
                    if (cmd.srcframe >= ref.numframes) {
                        if (err) *err = "copypose frame " + std::to_string(cmd.srcframe) +
                                        " out of range for " + ref.name;
                        return false;
                    }
                    // by value: the source may be this animation itself
                    pose = ref.sanim[cmd.srcframe];
                }
                const size_t nb = m.bones.size();

                // The source pose in world space. $deltaproportions copies world transforms and
                // back-solves to local, and this has to match: a bone's LOCAL pose only reproduces
                // the source if every ancestor was copied too, so a weightlist masking the parent
                // out would otherwise leave the child hanging off the dest clip's parent. Bones the
                // copy does not touch keep their local pose and ride the new parent - stock
                // studiomdl's fallback for an `ignore`d bone.
                std::vector<matrix3x4> srcWorld(nb), dstWorld(nb);
                std::vector<char> exactRot(nb, 0), exactPos(nb, 0);
                for (size_t k = 0; k < nb; k++) {
                    matrix3x4 bonematrix;
                    pm::AngleMatrix(pose[k].rot, pose[k].pos, bonematrix);
                    const int n = m.bones[k].parent;
                    srcWorld[k] =
                        n == -1 ? bonematrix : pm::ConcatTransforms(srcWorld[n], bonematrix);
                }

                // 1 across the range, smoothstep-ramped over the fade frames
                // either side of it. A fade of 0 snaps.
                auto ramp = [&](int f) -> float {
                    if (f >= cmd.destframe && f <= cmd.copyEndFrame)
                        return 1.0f;
                    float x;
                    if (f < cmd.destframe) {
                        if (cmd.fadeIn <= 0.0f)
                            return 0.0f;
                        x = (f - (cmd.destframe - cmd.fadeIn)) / cmd.fadeIn;
                    } else {
                        if (cmd.fadeOut <= 0.0f)
                            return 0.0f;
                        x = ((cmd.copyEndFrame + cmd.fadeOut) - f) / cmd.fadeOut;
                    }
                    if (x <= 0.0f) return 0.0f;
                    if (x >= 1.0f) return 1.0f;
                    return x * x * (3.0f - 2.0f * x);
                };

                // the authored range is clamped to the clip, not an error - a
                // one-frame clip takes `0 0 1` as just frame 0
                const int first = std::max(
                    cmd.destframe - static_cast<int>(std::ceil(cmd.fadeIn)), 0);
                const int last = std::min(
                    cmd.copyEndFrame + static_cast<int>(std::ceil(cmd.fadeOut)),
                    panim.numframes - 1);
                for (int j = first; j <= last; j++) {
                    const float s = ramp(j);
                    if (s <= 0.0f)
                        continue;
                    // parents before children (bones are ordered that way), so
                    // dstWorld[parent] is already that bone's final transform
                    for (size_t k = 0; k < nb; k++) {
                        const int n = m.bones[k].parent;
                        // weightlist scales the copy, so a masked bone keeps its
                        // own pose
                        const float wrot = cmd.copyRot ? s * panim.weight[k] : 0.0f;
                        const float wpos = cmd.copyPos ? s * panim.posweight[k] : 0.0f;
                        // A bone whose whole ancestor chain also lands on the
                        // source pose needs no correction - its stored local
                        // pose already IS the source's, so take it verbatim and
                        // keep the ordinary full-weight copy bit-exact. The two
                        // chains are tracked apart: the local rotation only
                        // needs the parent's orientation, the local position
                        // needs its whole transform.
                        exactRot[k] = (wrot >= 1.0f && (n == -1 || exactRot[n])) ? 1 : 0;
                        exactPos[k] =
                            (wpos >= 1.0f && (n == -1 || (exactRot[n] && exactPos[n]))) ? 1 : 0;

                        src::SrcBonePose& dst = panim.sanim[j][k];
                        if (exactRot[k] && exactPos[k]) {
                            dst = pose[k];
                            dstWorld[k] = srcWorld[k];
                            continue;
                        }

                        // the source pose expressed under the parent this bone
                        // actually has here - the local that lands it on the
                        // source's world pose
                        RadianEuler targetRot;
                        Vector3 targetPos;
                        if ((wrot > 0.0f && !exactRot[k]) || (wpos > 0.0f && !exactPos[k])) {
                            const matrix3x4 want =
                                n == -1 ? srcWorld[k]
                                        : pm::ConcatTransforms(pm::MatrixInvert(dstWorld[n]),
                                                               srcWorld[k]);
                            pm::MatrixAngles(want, targetRot, targetPos);
                        }

                        if (wrot > 0.0f) {
                            if (exactRot[k]) {
                                dst.rot = pose[k].rot;
                            } else if (wrot >= 1.0f) {
                                dst.rot = targetRot;
                            } else {
                                Quaternion qd, qs, q;
                                pm::AngleQuaternion(dst.rot, qd);
                                pm::AngleQuaternion(targetRot, qs);
                                pm::QuaternionSlerp(qd, qs, wrot, q);
                                pm::QuaternionAngles(q, dst.rot);
                            }
                        }
                        if (wpos > 0.0f) {
                            if (exactPos[k]) {
                                dst.pos = pose[k].pos;
                            } else if (wpos >= 1.0f) {
                                dst.pos = targetPos;
                            } else {
                                dst.pos = {dst.pos.x + (targetPos.x - dst.pos.x) * wpos,
                                           dst.pos.y + (targetPos.y - dst.pos.y) * wpos,
                                           dst.pos.z + (targetPos.z - dst.pos.z) * wpos};
                            }
                        }

                        // scale belongs to the whole pose, so a rotation- or position-only copy leaves it
                        dst.scale = LerpScale(dst.scale, pose[k].scale, std::min(wrot, wpos));

                        matrix3x4 bonematrix;
                        pm::AngleMatrix(dst.rot, dst.pos, bonematrix);
                        dstWorld[k] =
                            n == -1 ? bonematrix : pm::ConcatTransforms(dstWorld[n], bonematrix);
                    }
                }
                break;
            }
            case AnimCmd::DiscardChannels:
                break; // applied once the clip is otherwise finished, see below
            case AnimCmd::MatchPosition: {
                if (!(panim.flags & STUDIO_DELTA)) {
                    if (err) *err = "matchposition in " + panim.name + " needs a subtract before it";
                    return false;
                }
                const int bone = FindGlobalBone(m, cmd.alignBone);
                if (bone == -1) {
                    if (err) *err = "unable to find bone " + cmd.alignBone +
                                    " for matchposition in " + panim.name;
                    return false;
                }
                for (int j = 0; j < panim.numframes; j++) {
                    Vector3& p = panim.sanim[j][bone].pos;
                    if (cmd.motiontype & 0x0001) p.x = 0.0f;
                    if (cmd.motiontype & 0x0002) p.y = 0.0f;
                    if (cmd.motiontype & 0x0004) p.z = 0.0f;
                }
                break;
            }
            case AnimCmd::TransformBone: {
                // transformbone: offset one bone across every frame. Unweighted
                // by design - it moves the whole clip rather than blending into
                // part of it. Hoisted to just after the last copypose at resolve
                // time, so a pose copy cannot wipe it.
                const AnimBoneTransform& bt = cmd.xform;
                const int bone = FindGlobalBone(m, bt.bone);
                if (bone == -1) {
                    if (err) *err = "unable to find bone " + bt.bone +
                                    " for transformbone in " + panim.name;
                    return false;
                }
                // an all-zero `angles` is skipped, not composed: the euler round
                // trip is not bit-exact, so it would perturb the clip while
                // asking for nothing. `origin 0 0 0` is naturally exact, and the
                // two clauses should behave the same way.
                const bool doRot = bt.anglesSet && (bt.angles.x != 0.0f ||
                                                    bt.angles.y != 0.0f ||
                                                    bt.angles.z != 0.0f);
                Quaternion qoff;
                if (doRot)
                    pm::AngleQuaternion(bt.angles, qoff);
                for (int j = 0; j < panim.numframes; j++) {
                    src::SrcBonePose& p = panim.sanim[j][bone];
                    // the stored pose is already parent-relative (world for a
                    // root), so the offset is a straight add on that channel
                    if (bt.originSet) {
                        p.pos.x += bt.origin.x;
                        p.pos.y += bt.origin.y;
                        p.pos.z += bt.origin.z;
                    }
                    // local * offset - the bone turns about its own origin
                    // instead of orbiting its parent's
                    if (doRot) {
                        Quaternion q, out;
                        pm::AngleQuaternion(p.rot, q);
                        pm::QuaternionMult(q, qoff, out);
                        pm::QuaternionAngles(out, p.rot);
                    }
                }
                break;
            }
            case AnimCmd::Align: {
                // processAutoorigin: find the transform that puts this clip's bone where stock
                // studiomdl clip has it, then apply it to every root bone across every frame.
                Anim& ref = m.anims[cmd.refAnim];
                int bone = ctx.rootIndex; // $root unless the command names one
                if (!cmd.alignBone.empty()) {
                    bone = FindGlobalBone(m, cmd.alignBone);
                    if (bone == -1) {
                        if (err) *err = "unable to find bone " + cmd.alignBone +
                                        " to alignbone in " + panim.name;
                        return false;
                    }
                }
                std::vector<matrix3x4> srcBoneToWorld, destBoneToWorld;
                CalcBoneTransforms(ctx, ref, cmd.srcframe, srcBoneToWorld);
                CalcBoneTransforms(ctx, panim, cmd.destframe, destBoneToWorld);

                RadianEuler rot{0, 0, 0};
                Quaternion q0, q2;
                Vector3 srcPos, destPos;
                pm::MatrixAngles(srcBoneToWorld[bone], q0, srcPos);
                pm::MatrixAngles(destBoneToWorld[bone], q2, destPos);

                constexpr int kRotBits = 0x0008 | 0x0010 | 0x0020; // XR|YR|ZR
                if (cmd.motiontype & kRotBits) {
                    Quaternion deltaQ2;
                    pm::QuaternionMA(q2, -1.0f, q0, deltaQ2);
                    RadianEuler a3;
                    // one axis at a time, so a single control only takes its own
                    // component of the rotation
                    auto axis = [&](int bit, float x, float y, float z, float& dst) {
                        if (!(cmd.motiontype & bit))
                            return;
                        Quaternion q4{x, y, z, deltaQ2.w};
                        pm::QuaternionNormalize(q4);
                        pm::QuaternionAngles(q4, a3);
                        dst = (bit == 0x0008) ? a3.x : (bit == 0x0010) ? a3.y : a3.z;
                    };
                    axis(0x0008, deltaQ2.x, 0, 0, rot.x);
                    axis(0x0010, 0, deltaQ2.y, 0, rot.y);
                    axis(0x0020, 0, 0, deltaQ2.z, rot.z);
                    if ((cmd.motiontype & kRotBits) == kRotBits)
                        pm::QuaternionAngles(deltaQ2, rot);
                }

                matrix3x4 adjmatrix;
                pm::AngleMatrix(rot, adjmatrix);
                adjmatrix = pm::MatrixInvert(adjmatrix);
                const Vector3 p2 = pm::VectorRotate(destPos, adjmatrix);
                Vector3 adj{srcPos.x - p2.x, srcPos.y - p2.y, srcPos.z - p2.z};
                if (!(cmd.motiontype & 0x0001)) adj.x = 0.0f;
                if (!(cmd.motiontype & 0x0002)) adj.y = 0.0f;
                if (!(cmd.motiontype & 0x0004)) adj.z = 0.0f;
                // PositionMatrix: the rotation stays, only the translation is set
                adjmatrix.m[0][3] = adj.x;
                adjmatrix.m[1][3] = adj.y;
                adjmatrix.m[2][3] = adj.z;

                for (size_t k = 0; k < m.bones.size(); k++) {
                    if (m.bones[k].parent != -1)
                        continue;
                    for (int j = 0; j < panim.numframes; j++) {
                        matrix3x4 bonematrix;
                        pm::AngleMatrix(panim.sanim[j][k].rot, panim.sanim[j][k].pos,
                                        bonematrix);
                        bonematrix = pm::ConcatTransforms(adjmatrix, bonematrix);
                        pm::MatrixAngles(bonematrix, panim.sanim[j][k].rot,
                                         panim.sanim[j][k].pos);
                    }
                }
                break;
            }
            case AnimCmd::FixupLoop: {
                // fixupLoopingDiscontinuities: spread the
                // first/last frame difference over the ends of the clip.
                const int mm = panim.numframes - 1;
                if (mm == 0)
                    break;
                std::vector<Vector3> deltaPos(m.bones.size());
                std::vector<Quaternion> deltaQ(m.bones.size());
                for (size_t k = 0; k < m.bones.size(); k++) {
                    const src::SrcBonePose& last = panim.sanim[mm][k];
                    const src::SrcBonePose& first = panim.sanim[0][k];
                    deltaPos[k] = {last.pos.x - first.pos.x, last.pos.y - first.pos.y,
                                   last.pos.z - first.pos.z};
                    Quaternion qLast, qFirst;
                    AngleQuaternion(last.rot, qLast);
                    AngleQuaternion(first.rot, qFirst);
                    QuaternionMA(qLast, -1.0f, qFirst, deltaQ[k]);
                }
                int start = cmd.fixupStart;
                int end = cmd.fixupEnd;
                // keep the blend inside the clip
                if (end - start > panim.numframes) {
                    end = panim.numframes + start;
                    if (end < 0) {
                        end = 0;
                        start = -(panim.numframes - 1);
                    }
                }
                const float nf = static_cast<float>(end - start);
                for (int j = start + 1; j <= 0; j++) {
                    float s = (j - start) / nf;
                    s = 3 * s * s - 2 * s * s * s;
                    AddDeltas(m, panim, mm + j, -s, deltaPos, deltaQ);
                }
                for (int j = 0; j < end; j++) {
                    float s = (end - j) / nf;
                    s = 3 * s * s - 2 * s * s * s;
                    AddDeltas(m, panim, j, s, deltaPos, deltaQ);
                }
                break;
            }
            case AnimCmd::Angle: {
                // makeAngle: yaw the whole clip so the root bone's travel direction ends up at the
                // given angle. We have no motion extraction, so this is stock studiomdl's root-bone
                // branch.
                const int root = ctx.rootIndex;
                float da = 0.0f;
                const Vector3 travel{
                    panim.sanim[panim.numframes - 1][root].pos.x - panim.sanim[0][root].pos.x,
                    panim.sanim[panim.numframes - 1][root].pos.y - panim.sanim[0][root].pos.y,
                    0.0f};
                if (travel.x != 0.0f || travel.y != 0.0f) {
                    const float a = std::atan2(travel.y, travel.x) * (180.0f / math::kPiF);
                    da = cmd.angle - a;
                }
                matrix3x4 rootxform;
                AngleMatrixDeg(Vector3{0.0f, da, 0.0f}, rootxform);
                for (int j = 0; j < panim.numframes; j++) {
                    for (size_t k = 0; k < m.bones.size(); k++) {
                        if (m.bones[k].parent != -1)
                            continue;
                        matrix3x4 srcm;
                        AngleMatrix(panim.sanim[j][k].rot, panim.sanim[j][k].pos, srcm);
                        const matrix3x4 dest = ConcatTransforms(rootxform, srcm);
                        MatrixAngles(dest, panim.sanim[j][k].rot, panim.sanim[j][k].pos);
                    }
                }
                break;
            }
            case AnimCmd::IkFixup:
                break; // baked in ProcessIKRules, after all motion extraction
            case AnimCmd::LocalHierarchy: {
                // localHierarchy: sample the bone in the new
                // parent's space straight off the raw source, per frame.
                src::SourceAnim* pSourceAnim =
                    panim.src ? src::FindSourceAnim(*panim.src, panim.animationname.c_str())
                              : nullptr;
                if (!pSourceAnim) {
                    if (err) *err = "localhierarchy needs a source animation in " + panim.name;
                    return false;
                }
                LocalHierarchy rule;
                rule.start = cmd.driverStart;
                rule.peak = cmd.driverPeak;
                rule.tail = cmd.driverTail;
                rule.end = cmd.driverEnd;
                if (rule.start == 0 && rule.peak == 0 && rule.tail == 0 && rule.end == 0) {
                    rule.tail = panim.numframes - 1;
                    rule.end = panim.numframes - 1;
                }
                if (rule.start != -1 && rule.peak == -1 && rule.tail == -1 && rule.end != -1) {
                    rule.peak = (rule.start + rule.end) / 2;
                    rule.tail = (rule.start + rule.end) / 2;
                }
                if (rule.start != -1 && rule.peak == -1 && rule.tail != -1)
                    rule.peak = (rule.start + rule.tail) / 2;
                if (rule.peak != -1 && rule.tail == -1 && rule.end != -1)
                    rule.tail = (rule.peak + rule.end) / 2;
                if (rule.peak == -1) {
                    rule.start = 0;
                    rule.peak = 0;
                }
                if (rule.tail == -1) {
                    rule.tail = panim.numframes - 1;
                    rule.end = panim.numframes - 1;
                }
                if (rule.peak < rule.start) rule.peak += panim.numframes - 1;
                if (rule.tail < rule.peak) rule.tail += panim.numframes - 1;
                if (rule.end < rule.tail) rule.end += panim.numframes - 1;

                rule.bone = FindGlobalBone(m, cmd.alignBone);
                if (rule.bone == -1) {
                    if (err) *err = "anim '" + panim.name + "' references unknown bone '" +
                                    cmd.alignBone + "' in localhierarchy";
                    return false;
                }
                if (!cmd.parentBone.empty()) {
                    rule.newparent = FindGlobalBone(m, cmd.parentBone);
                    if (rule.newparent == -1) {
                        if (err) *err = "anim '" + panim.name + "' references unknown bone '" +
                                        cmd.parentBone + "' in localhierarchy";
                        return false;
                    }
                }

                int numerror = rule.end - rule.start + 1;
                if (rule.end >= panim.numframes)
                    numerror += 2;
                rule.localData.error.resize(numerror);
                for (int k = 0; k < numerror; k++) {
                    std::vector<matrix3x4> srcBoneToWorld, boneToWorld;
                    BuildRawTransforms(panim.src, pSourceAnim,
                                       k + rule.start + panim.startframe -
                                           pSourceAnim->startframe,
                                       panim.ignorescale ? panim.scale / ctx.in->scale
                                                         : panim.scale,
                                       panim.adjust, panim.rotation, srcBoneToWorld);
                    TranslateAnimationSource(ctx, panim.src, srcBoneToWorld, boneToWorld);

                    matrix3x4 local;
                    if (rule.newparent != -1) {
                        const matrix3x4 worldToBone =
                            pm::MatrixInvert(boneToWorld[rule.newparent]);
                        local = pm::ConcatTransforms(worldToBone, boneToWorld[rule.bone]);
                    } else {
                        local = boneToWorld[rule.bone];
                    }
                    pm::MatrixAngles(local, rule.localData.error[k].q,
                                     rule.localData.error[k].pos);
                }
                panim.localhierarchy.push_back(std::move(rule));
                break;
            }
            case AnimCmd::Reverse: {
                int iCountFrames = panim.numframes - 1;
                for (int f = 0; f < iCountFrames / 2; f++) {
                    for (int n = static_cast<int>(m.bones.size()) - 1; n >= 0; n--) {
                        std::swap(panim.sanim[f][n], panim.sanim[iCountFrames - f][n]);
                    }
                }
                break;
            }
            }
        }

        // whole-animation motion extraction
        if (panim.motiontype) {
            const int lastframe = WholeMotionEnd(panim, motionStartFrame, panim.motionrollback);
            if (!ExtractLinearMotion(ctx, panim, panim.motiontype, motionStartFrame,
                                     lastframe, panim.numframes - 1, panim,
                                     motionStartFrame, err))
                return false;
            motionStartFrame = panim.numframes - 1;
            HoldRootAxes(m, panim);
        }

        // realignLooping: rotate the clip so it restarts at looprestart. The last frame is a copy
        // of the restart frame, matching stock studiomdl's separate handling of numframes-1.
        if (panim.numframes > 1 &&
            (panim.looprestart != 0 || panim.looprestartpercent != 0.0f)) {
            int restart = panim.looprestart;
            if (panim.looprestartpercent != 0.0f)
                restart = static_cast<int>((panim.looprestartpercent / 100.0f) *
                                           static_cast<float>(panim.numframes));
            if (restart < 0)
                restart += panim.numframes;
            if (restart >= panim.numframes)
                restart -= panim.numframes;
            if (restart < 0 || restart >= panim.numframes) {
                if (err)
                    *err = "loopstart (" + std::to_string(restart) +
                           ") out of range for animation " + panim.name + " (" +
                           std::to_string(panim.numframes) + ")";
                return false;
            }
            const int last = panim.numframes - 1;
            for (size_t k = 0; k < m.bones.size(); k++) {
                std::vector<src::SrcBonePose> shift(panim.numframes);
                for (int j = 0; j < last; j++)
                    shift[j] = panim.sanim[(j + restart) % last][k];
                shift[last] = panim.sanim[restart][k];
                for (int j = 0; j < panim.numframes; j++)
                    panim.sanim[j][k] = shift[j];
            }
        }

        // forceAnimationLoop, skipped by `noforceloop`
        if ((panim.flags & STUDIO_LOOPING) && !panim.isOverride &&
            !(panim.flags & STUDIO_NOFORCELOOP)) {
            int nn = 0;
            int mm = panim.numframes - 1;
            for (size_t k = 0; k < m.bones.size(); k++) {
                panim.sanim[mm][k].pos = panim.sanim[nn][k].pos;
                panim.sanim[mm][k].rot = panim.sanim[nn][k].rot;
                panim.sanim[mm][k].scale = panim.sanim[nn][k].scale;
            }
        }

        ApplyDiscardChannels(m, panim);
    }

    // merge weightlists into sequences (max over the blend grid's anims)
    for (Sequence& seq : m.sequences) {
        seq.weight.assign(m.bones.size(), 0.0f);
        for (size_t n = 0; n < m.bones.size(); n++) {
            for (int a : seq.animIndices)
                if (a >= 0 && m.anims[a].weight[n] > seq.weight[n])
                    seq.weight[n] = m.anims[a].weight[n];
        }
    }
    return true;
}

} // namespace pulse::compile::detail
