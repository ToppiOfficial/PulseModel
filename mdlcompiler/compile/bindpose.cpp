// bindpose.cpp - $setbindpose and $setflex bakes, static and simple props.

#include "compile/stages.h"

#include <algorithm>
#include <cfloat>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

void BuildRawTransformsBind(const Ctx& ctx, const src::Source* psource,
                            std::vector<matrix3x4>& boneToWorld) {
    if (ctx.in->bindPoseSource && !ctx.in->bindPoseMeshOnly) {
        boneToWorld = psource->boneToPose;
        return;
    }
    src::SourceAnim* bind = src::FindSourceAnim(*const_cast<src::Source*>(psource), "BindPose");
    if (!bind && !psource->anims.empty())
        bind = const_cast<src::SourceAnim*>(&psource->anims[0]);
    BuildRawTransforms(psource, bind, 0, 1.0f, Vector3{0, 0, 0}, RadianEuler{0, 0, 0}, boneToWorld);
}

// TranslateAnimations: source-local to global bone-to-world
void TranslateAnimations(const Ctx& ctx, const src::Source* pSource,
                         const std::vector<matrix3x4>& srcBoneToWorld,
                         std::vector<matrix3x4>& destBoneToWorld) {
    const CompiledModel& m = *ctx.out;
    destBoneToWorld.resize(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        int q = pSource->boneGlobalToLocal[k];
        matrix3x4 bonematrix;
        if (q == -1) {
            // unknown bone, copy over defaults
            if (m.bones[k].parent >= 0) {
                pm::AngleMatrix(m.bones[k].rot, m.bones[k].pos, bonematrix);
                destBoneToWorld[k] =
                    pm::ConcatTransforms(destBoneToWorld[m.bones[k].parent], bonematrix);
            } else {
                pm::AngleMatrix(m.bones[k].rot, m.bones[k].pos, destBoneToWorld[k]);
            }
        } else {
            // srcRealign: the noisy near-identity RealignBones always builds
            destBoneToWorld[k] =
                pm::ConcatTransforms(srcBoneToWorld[q], m.bones[k].srcRealign);
        }
    }
}

// ---------------------------------------------------------------------------
// $setbindpose / $setflex bake the rest mesh, with an optional skeleton update.
// Animation frames stay in their source poses.
// ---------------------------------------------------------------------------

bool ApplyBindPoseBake(Ctx& ctx, std::string* err) {
    const CompileInput& in = *ctx.in;
    if (!in.bindPoseSource && in.fixedFlexes.empty())
        return true;

    // the pose clip: `blockname` if given, else the file's first real animation, the bind pose if
    // that is all it has
    src::Source* poseSrc = in.bindPoseSource;
    src::SourceAnim* poseClip = nullptr;
    int poseFrame = 0;
    if (poseSrc && !in.bindPoseClip.empty()) {
        poseClip = src::FindSourceAnim(*poseSrc, in.bindPoseClip.c_str());
        if (!poseClip) {
            if (err)
                *err = "$setbindpose: unknown blockname \"" + in.bindPoseClip + "\" in \"" +
                       poseSrc->filename + "\"";
            return false;
        }
    }
    if (poseSrc) {
        if (!poseClip)
            for (src::SourceAnim& sa : poseSrc->anims)
                if (_stricmp(sa.name.c_str(), "BindPose") != 0) { poseClip = &sa; break; }
        if (!poseClip && !poseSrc->anims.empty())
            poseClip = &poseSrc->anims[0];
        if (!poseClip || poseClip->frames.empty()) {
            if (err)
                *err = "$setbindpose: \"" + poseSrc->filename + "\" has no animation to pose from";
            return false;
        }
        poseFrame = in.bindPoseFrame;
        if (poseFrame < 0 || poseFrame > poseClip->numframes - 1) {
            pulse::diag::Warnf("$setbindpose: frame %d out of range [0, %d], clamped\n",
                        poseFrame, poseClip->numframes - 1);
            poseFrame = poseFrame < 0 ? 0 : poseClip->numframes - 1;
        }
    }

    // the pose, sampled once in the pose source's own space (no scale/shift/
    // rotate - the sources were already scaled at load)
    std::vector<matrix3x4> targetBoneToWorld;
    if (poseClip)
        BuildRawTransforms(poseSrc, poseClip, poseFrame, 1.0f, Vector3{0, 0, 0},
                           RadianEuler{0, 0, 0}, targetBoneToWorld);

    std::vector<char> flexFound(in.fixedFlexes.size(), 0);

    for (auto& sp : ctx.in->sources) {
        src::Source* psource = sp.get();
        if (psource->numbones == 0)
            continue;

        // Unmatched bones inherit the posed parent while retaining their local pose.
        // meshonly leaves unmatched bones in their source pose.
        std::vector<matrix3x4> posedBones = psource->boneToPose;
        std::vector<matrix3x4> skinMat(psource->numbones);
        if (poseClip) {
            for (int k = 0; k < psource->numbones; k++) {
                const int poseIdx =
                    FindLocalBoneNamed(poseSrc, psource->localBone[k].name.c_str());
                const int parent = psource->localBone[k].parent;
                if (poseIdx != -1) {
                    posedBones[k] = targetBoneToWorld[poseIdx];
                } else if (!in.bindPoseMeshOnly && parent != -1) {
                    const matrix3x4 local = pm::ConcatTransforms(
                        pm::MatrixInvert(psource->boneToPose[parent]), psource->boneToPose[k]);
                    posedBones[k] = pm::ConcatTransforms(posedBones[parent], local);
                } else {
                    continue;
                }
                skinMat[k] = pm::ConcatTransforms(posedBones[k],
                                                  pm::MatrixInvert(psource->boneToPose[k]));
            }

            for (src::SrcVertex& v : psource->vertex) {
                Vector3 newPos{0, 0, 0}, newNormal{0, 0, 0}, newTangentS{0, 0, 0};
                const Vector3 ts{v.tangentS.x, v.tangentS.y, v.tangentS.z};

                for (int k = 0; k < v.boneweight.numbones; k++) {
                    const float w = v.boneweight.weight[k];
                    const matrix3x4& mat = skinMat[v.boneweight.bone[k]];

                    Vector3 tmp = pm::VectorTransform(v.position, mat);
                    newPos = {newPos.x + w * tmp.x, newPos.y + w * tmp.y, newPos.z + w * tmp.z};

                    tmp = pm::VectorRotate(v.normal, mat);
                    newNormal = {newNormal.x + w * tmp.x, newNormal.y + w * tmp.y,
                                 newNormal.z + w * tmp.z};

                    tmp = pm::VectorRotate(ts, mat);
                    newTangentS = {newTangentS.x + w * tmp.x, newTangentS.y + w * tmp.y,
                                   newTangentS.z + w * tmp.z};
                }

                v.position = newPos;
                pm::VectorNormalize(newNormal);
                v.normal = newNormal;
                pm::VectorNormalize(newTangentS);
                v.tangentS.x = newTangentS.x; // w (handedness) is left alone
                v.tangentS.y = newTangentS.y;
                v.tangentS.z = newTangentS.z;
            }
        }

        // fixed flex, applied on the posed geometry so the deltas follow the bones
        for (size_t f = 0; f < in.fixedFlexes.size(); f++) {
            const CompileInput::FixedFlex& fx = in.fixedFlexes[f];
            const float value = fx.value < 0.0f ? 0.0f : (fx.value > 1.0f ? 1.0f : fx.value);

            src::SrcMorphAnim* pMorph = FindSourceMorph(psource, fx.name.c_str());
            if (!pMorph || pMorph->vanims.empty())
                continue;
            flexFound[f] = 1;

            // the morph keeps (1 - value) of its delta, so full strength still lands on the target
            const float remain = 1.0f - value;
            for (src::SrcVertAnim& va : pMorph->vanims) {
                if (va.vertex < 0 || va.vertex >= static_cast<int>(psource->vertex.size()))
                    continue;
                src::SrcVertex& v = psource->vertex[va.vertex];

                Vector3 worldDelta{0, 0, 0};
                for (int b = 0; b < v.boneweight.numbones; b++) {
                    const float w = v.boneweight.weight[b];
                    const Vector3 tmp = pm::VectorRotate(va.pos, skinMat[v.boneweight.bone[b]]);
                    worldDelta = {worldDelta.x + w * tmp.x, worldDelta.y + w * tmp.y,
                                  worldDelta.z + w * tmp.z};
                }
                v.position = {v.position.x + value * worldDelta.x,
                              v.position.y + value * worldDelta.y,
                              v.position.z + value * worldDelta.z};

                // the normal delta is added unrotated, as stock studiomdl does
                Vector3 newNormal{v.normal.x + value * va.normal.x,
                                  v.normal.y + value * va.normal.y,
                                  v.normal.z + value * va.normal.z};
                if (DotProduct(newNormal, newNormal) > 0.0f) {
                    pm::VectorNormalize(newNormal);
                    v.normal = newNormal;
                }
                va.pos = {va.pos.x * remain, va.pos.y * remain, va.pos.z * remain};
                va.normal = {va.normal.x * remain, va.normal.y * remain, va.normal.z * remain};
            }
        }
        if (poseClip && !in.bindPoseMeshOnly)
            psource->boneToPose = std::move(posedBones);
    }

    for (size_t f = 0; f < in.fixedFlexes.size(); f++)
        if (!flexFound[f])
            pulse::diag::Warnf("$setflex: no source has a morph named \"%s\" (line %d)\n",
                        in.fixedFlexes[f].name.c_str(), in.fixedFlexes[f].line);
    return true;
}

// ---------------------------------------------------------------------------
// MakeStaticProp: archetype "static". Bakes the $origin/$upaxis transform
// into the vertices, collapses the skeleton to one "static_prop" bone, and
// throws away all animations.
// ---------------------------------------------------------------------------
void MakeStaticProp(Ctx& ctx) {
    CompiledModel& m = *ctx.out;

    matrix3x4 rotated;
    pm::AngleMatrix(ctx.defaultRotation, rotated);
    Vector3 negAdjust{-ctx.in->adjust.x, -ctx.in->adjust.y, -ctx.in->adjust.z};
    Vector3 tmp = pm::VectorTransform(negAdjust, rotated);
    MatrixSetColumn(tmp, 3, rotated);

    size_t placementOrigin = m.attachments.size();
    for (size_t i = 0; i < m.attachments.size(); i++)
        if (_stricmp(m.attachments[i].name.c_str(), "placementOrigin") == 0) {
            placementOrigin = i;
            break;
        }
    Vector3 centerOffset;

    // replace bone 0 with "static_prop" bone and attach everything to it
    for (auto& sp : ctx.in->sources) {
        src::Source* psource = sp.get();
        if (psource->numbones == 0)
            continue;

        psource->localBone[0].name = "static_prop";
        psource->localBone[0].parent = -1;
        for (int k = 1; k < psource->numbones; k++)
            psource->localBone[k].parent = -1;

        Vector3 mins{FLT_MAX, FLT_MAX, FLT_MAX};
        Vector3 maxs{-FLT_MAX, -FLT_MAX, -FLT_MAX};
        for (src::SrcVertex& v : psource->vertex) {
            for (int k = 0; k < v.boneweight.numbones; k++)
                v.boneweight.bone[k] = 0;

            // shift everything into identity space
            v.position = pm::VectorTransform(v.position, rotated);
            v.normal = pm::VectorRotate(v.normal, rotated);
            Vector3 ts{v.tangentS.x, v.tangentS.y, v.tangentS.z};
            ts = pm::VectorRotate(ts, rotated);
            v.tangentS.x = ts.x;
            v.tangentS.y = ts.y;
            v.tangentS.z = ts.z;

            mins = {std::min(mins.x, v.position.x), std::min(mins.y, v.position.y),
                    std::min(mins.z, v.position.z)};
            maxs = {std::max(maxs.x, v.position.x), std::max(maxs.y, v.position.y),
                    std::max(maxs.z, v.position.z)};
        }

        if (ctx.in->autoCenter) {
            if (placementOrigin == m.attachments.size()) {
                centerOffset = {-0.5f * (mins.x + maxs.x), -0.5f * (mins.y + maxs.y),
                                -0.5f * (mins.z + maxs.z)};

                Attachment att;
                att.name = "placementOrigin";
                att.bonename = "static_prop";
                att.bone = 0;
                MatrixSetColumn(centerOffset, 3, att.local);
                m.attachments.push_back(std::move(att));
            }

            for (src::SrcVertex& v : psource->vertex) {
                v.position.x += centerOffset.x;
                v.position.y += centerOffset.y;
                v.position.z += centerOffset.z;
            }
        }

        // force the animation to be identity
        src::SourceAnim* pSourceAnim = src::FindSourceAnim(*psource, "BindPose");
        if (pSourceAnim) {
            pSourceAnim->frames[0][0].pos = Vector3{0, 0, 0};
            pSourceAnim->frames[0][0].rot = RadianEuler{0, 0, 0};
            pSourceAnim->numframes = 1;
            pSourceAnim->startframe = 0;
            pSourceAnim->endframe = 1;
        }

        // make an identity boneToPose transform
        if (!psource->boneToPose.empty())
            psource->boneToPose[0] = matrix3x4{};
    }

    // throw away all animations
    if (m.anims.empty())
        m.anims.emplace_back();
    m.anims.resize(1);
    Anim& a0 = m.anims[0];
    a0.numframes = 1;
    a0.startframe = 0;
    a0.endframe = 1;
    a0.animationname = "BindPose";
    a0.rotation = RadianEuler{0, 0, 0};
    a0.adjust = Vector3{0, 0, 0};
    a0.cmds.clear();
    a0.flags = 0;

    // if the animation source has no "BindPose" entry, rename its first anim
    // so RemapAnimations can find it by the name set above
    if (a0.src) {
        src::Source* pAnimSrc = a0.src;
        if (!src::FindSourceAnim(*pAnimSrc, "BindPose") && !pAnimSrc->anims.empty()) {
            src::SourceAnim& first = pAnimSrc->anims[0];
            first.name = "BindPose";
            first.numframes = 1;
            first.startframe = 0;
            first.endframe = 1;
        }
    }

    // (flexkeys: nothing to do here)

    // Recalc attachment points. stock studiomdl drops IS_FROM_SOURCE attachments only on the
    // $staticproppose path (not supported); plain $staticprop keeps all.
    for (size_t i = 0; i < m.attachments.size(); i++) {
        Attachment& att = m.attachments[i];
        if (ctx.in->autoCenter && i == placementOrigin)
            continue;
        att.local = pm::ConcatTransforms(rotated, att.local);
        att.bonename = "static_prop";
        att.bone = 0;
        att.type = 0;
    }
}

// ---------------------------------------------------------------------------
// MakeSimpleProp: archetype "simple".
// Collapse the skeleton to one "prop_root" bone as a *dynamic* model - verts
// stay in source space (any bind-pose bone reproduces them), the root keeps
// its bind pose.
// ---------------------------------------------------------------------------
void MakeSimpleProp(Ctx& ctx) {
    CompiledModel& m = *ctx.out;

    for (auto& sp : ctx.in->sources) {
        src::Source* psource = sp.get();
        if (psource->numbones <= 0)
            continue;

        // reuse an existing "prop_root" name; otherwise rename the root bone
        if (_stricmp(psource->localBone[0].name.c_str(), "prop_root") != 0)
            psource->localBone[0].name = "prop_root";

        // orphan every bone so only the root survives the collapse
        for (int k = 0; k < psource->numbones; k++)
            psource->localBone[k].parent = -1;

        // re-skin every vertex fully onto the root bone
        for (src::SrcVertex& v : psource->vertex) {
            v.boneweight.numbones = 1;
            v.boneweight.bone[0] = 0;
            v.boneweight.weight[0] = 1.0f;
        }
    }

    // (flexkeys / jigglebones / eyeballs / mouths: none yet)

    // remap hitboxes onto the single bone so a physics prop keeps its hit
    // groups. Names, not indices - SetupHitBoxes resolves them later.
    for (HitboxSet& s : ctx.in->hitboxsets)
        for (HitBox& hb : s.hitboxes)
            hb.bonename = "prop_root";

    // remap attachments onto the single bone; local transforms left as-is
    for (Attachment& att : m.attachments) {
        att.bonename = "prop_root";
        att.bone = 0;
    }
}

} // namespace pulse::compile::detail
