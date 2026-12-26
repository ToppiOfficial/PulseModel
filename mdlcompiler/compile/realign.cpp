// realign.cpp - $realignbone(s): moving bones of the bind pose and carrying it into animations.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

// DotProduct of two matrix ROWS (first three components) - stock studiomdl's
// DotProduct(boneToPose[k][0], boneToPose[k][1]) in the orthonormality check.
static float RowDot(const matrix3x4& m, int r1, int r2) {
    return m.m[r1][0] * m.m[r2][0] + m.m[r1][1] * m.m[r2][1] + m.m[r1][2] * m.m[r2][2];
}

static void FoldBoneEditDelta(Ctx& ctx, int t, const matrix3x4& Bold,
                       const matrix3x4& Bnew, bool ignoreAnimation) {
    CompiledModel& m = *ctx.out;
    BoneEditState& st = ctx.boneEdits;

    // local-frame delta D = Bold^-1 * Bnew
    matrix3x4 D = pm::ConcatTransforms(pm::MatrixInvert(Bold), Bnew);

    // Save the starting frame so ignoreanimation can omit selected realignments.
    if (!st.hasOrigSrcRealign[t]) {
        st.origSrcRealign[t] = m.bones[t].srcRealign;
        st.origBoneToPose[t] = Bold;
        st.hasOrigSrcRealign[t] = 1;
    }

    m.bones[t].srcRealign = pm::ConcatTransforms(m.bones[t].srcRealign, D);
    m.bones[t].boneToPose = Bnew;

    BoneEditState::Applied ae;
    ae.bone = t;
    ae.ignoreAnim = ignoreAnimation;
    ae.D = D;
    st.applied.push_back(ae);
}

// Every descendant of bone t, parents before children (the bone table is already
// in that order).
static std::vector<int> CollectBoneDescendants(const CompiledModel& m, int t) {
    std::vector<char> inSubtree(m.bones.size(), 0);
    inSubtree[t] = 1;
    std::vector<int> out;
    for (size_t k = t + 1; k < m.bones.size(); k++) {
        const int p = m.bones[k].parent;
        if (p >= 0 && inSubtree[p]) {
            inSubtree[k] = 1;
            out.push_back(static_cast<int>(k));
        }
    }
    return out;
}

// Carry descendant frames through the target's world-space motion.
static void CarryBoneEditToDescendants(Ctx& ctx, const std::vector<int>& kids,
                                const matrix3x4& Bold, const matrix3x4& Bnew,
                                bool ignoreAnimation) {
    CompiledModel& m = *ctx.out;
    const matrix3x4 W = pm::ConcatTransforms(Bnew, pm::MatrixInvert(Bold));
    for (int c : kids) {
        const matrix3x4 BoldC = m.bones[c].boneToPose;
        FoldBoneEditDelta(ctx, c, BoldC, pm::ConcatTransforms(W, BoldC), ignoreAnimation);
    }
}

static Vector3 AimLocalOrigin(const CompiledModel& m, const AimAtBone& ab) {
    const Vector3 origin = MatrixGetColumn(m.bones[ab.bone].boneToPose, 3);
    return ab.parent >= 0 ? pm::VectorITransform(origin, m.bones[ab.parent].boneToPose) : origin;
}

// Accumulate the bind-frame deltas recorded for this bone.
bool GetAccumulatedBoneEditDelta(const Ctx& ctx, int globalBone, matrix3x4& outD) {
    const BoneEditState& st = ctx.boneEdits;
    if (globalBone < 0 || globalBone >= static_cast<int>(st.hasOrigSrcRealign.size()) ||
        !st.hasOrigSrcRealign[globalBone])
        return false;

    outD = matrix3x4{};
    outD.m[0][0] = outD.m[1][1] = outD.m[2][2] = 1.0f;
    for (const BoneEditState::Applied& ae : st.applied)
        if (ae.bone == globalBone)
            outD = pm::ConcatTransforms(outD, ae.D);
    return true;
}

static bool HasGlobalIgnoreAnimEdit(const Ctx& ctx) {
    for (const BoneEditState::Applied& ae : ctx.boneEdits.applied)
        if (ae.ignoreAnim)
            return true;
    return false;
}

// Exclude ignored edits from source conversion and file-less bone fallbacks.
bool PushAnimSrcRealignOverride(Ctx& ctx, std::vector<SrcRealignSave>& saved) {
    CompiledModel& m = *ctx.out;
    BoneEditState& st = ctx.boneEdits;
    saved.clear();

    if (!HasGlobalIgnoreAnimEdit(ctx))
        return false;

    std::vector<matrix3x4> fallback;
    for (size_t b = 0; b < m.bones.size(); b++) {
        matrix3x4 pose = m.bones[b].boneToPose;
        if (st.hasOrigSrcRealign[b]) {
            pose = st.origBoneToPose[b];
            for (const BoneEditState::Applied& ae : st.applied)
                if (ae.bone == static_cast<int>(b) && !ae.ignoreAnim)
                    pose = pm::ConcatTransforms(pose, ae.D);
            pose = pm::ConcatTransforms(pose, st.postEditRealign[b]);
        }
        fallback.push_back(pose);
    }

    for (size_t b = 0; b < m.bones.size(); b++) {
        saved.push_back({static_cast<int>(b), m.bones[b].srcRealign,
                         m.bones[b].pos, m.bones[b].rot});
        const int parent = m.bones[b].parent;
        const matrix3x4 local = parent < 0 ? fallback[b] :
            pm::ConcatTransforms(pm::MatrixInvert(fallback[parent]), fallback[b]);
        pm::MatrixAngles(local, m.bones[b].rot, m.bones[b].pos);
        if (!st.hasOrigSrcRealign[b]) continue;

        matrix3x4 M = st.origSrcRealign[b];
        for (const BoneEditState::Applied& ae : st.applied) {
            if (ae.bone != static_cast<int>(b))
                continue;
            if (ae.ignoreAnim)
                continue;
            M = pm::ConcatTransforms(M, ae.D);
        }
        M = pm::ConcatTransforms(M, st.postEditRealign[b]);

        m.bones[b].srcRealign = M;
    }

    return !saved.empty();
}

void PopAnimSrcRealignOverride(Ctx& ctx, const std::vector<SrcRealignSave>& saved) {
    for (const SrcRealignSave& s : saved) {
        ctx.out->bones[s.bone].srcRealign = s.saved;
        ctx.out->bones[s.bone].pos = s.pos;
        ctx.out->bones[s.bone].rot = s.rot;
    }
}

void TranslateAnimationSource(Ctx& ctx, const src::Source* source,
                              const std::vector<matrix3x4>& sourcePose,
                              std::vector<matrix3x4>& pose) {
    std::vector<SrcRealignSave> saved;
    PushAnimSrcRealignOverride(ctx, saved);
    TranslateAnimations(ctx, source, sourcePose, pose);
    PopAnimSrcRealignOverride(ctx, saved);
}

// A jigglebone helper and its chain links turn with their parent's realign about their own origin, so the
// jigglebone below never hangs from rotated axes. Folded as a bind edit, which RemapProceduralBones carries
// into their poses.
static void AlignHelpersToParents(Ctx& ctx, std::vector<matrix3x4>& boneToPose, std::vector<bool>& rebuildLocal) {
    CompiledModel& m = *ctx.out;
    BoneEditState& st = ctx.boneEdits;
    const size_t numbones = m.bones.size();

    for (size_t k = 0; k < numbones; k++) {
        const int parent = m.bones[k].parent;
        if (!m.bones[k].alignToParent || parent < 0) continue;

        matrix3x4 aligned = boneToPose[k];
        float change = 0.0f;
        for (int axis = 0; axis < 3; ++axis) {
            const Vector3 target = MatrixGetColumn(boneToPose[parent], axis);
            const Vector3 current = MatrixGetColumn(aligned, axis);
            change = std::max({change, fabsf(target.x - current.x), fabsf(target.y - current.y),
                               fabsf(target.z - current.z)});
            MatrixSetColumn(target, axis, aligned);
        }
        if (change < 1e-5f) continue;

        if (st.hasOrigSrcRealign.size() != numbones) {
            st.origSrcRealign.assign(numbones, matrix3x4{});
            st.origBoneToPose.assign(numbones, matrix3x4{});
            st.postEditRealign.assign(numbones, matrix3x4{});
            st.hasOrigSrcRealign.assign(numbones, 0);
        }
        FoldBoneEditDelta(ctx, static_cast<int>(k), m.bones[k].boneToPose, aligned, false);
        boneToPose[k] = aligned;

        rebuildLocal[k] = true;
        for (size_t child = k + 1; child < numbones; child++)
            if (m.bones[child].parent == static_cast<int>(k)) rebuildLocal[child] = true;
    }
}

static bool AlignsSoftChain(const Ctx& ctx) {
    return std::any_of(ctx.softChains.begin(), ctx.softChains.end(),
                       [&](const src::SoftChainLayout& layout) { return ctx.in->softChains[layout.chain].align; });
}

// The bones of a Jigglebone Chain with Align Chain on take their aligned frame (softchain.h) about their own origin, from
// the frames every other edit leaves. `placed` marks the bones a Realign Bone turned, which stay as they are.
static void AlignSoftChains(Ctx& ctx, const std::vector<char>& placed, std::vector<matrix3x4>& boneToPose,
                            std::vector<bool>& rebuildLocal) {
    const auto frameOf = [&](const std::string& name) -> std::optional<matrix3x4> {
        const int bone = FindGlobalBone(*ctx.out, name);
        if (bone < 0) return std::nullopt;
        return boneToPose[bone];
    };

    for (const src::SoftChainLayout& layout : ctx.softChains) {
        if (!ctx.in->softChains[layout.chain].align) continue;

        const auto aligned = src::AlignedSoftChain(layout, frameOf);
        for (size_t i = 0; i < layout.bones.size(); i++) {
            if (!layout.bones[i].jiggles || !aligned[i]) continue;

            const int k = FindGlobalBone(*ctx.out, layout.bones[i].name);
            if (placed[k] || !src::TurnsBone(boneToPose[k], *aligned[i])) continue;

            FoldBoneEditDelta(ctx, k, boneToPose[k], *aligned[i], false);
            boneToPose[k] = *aligned[i];
            rebuildLocal[k] = true;
        }
    }
}

// Align selected axes, preserve bind-pose compensation, then rebuild locals.
// Unselected pre-aligned bones retain their supplied realignment transforms.
bool RealignBones(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    size_t numbones = m.bones.size();

    std::vector<int> childbone(numbones, -1);
    std::vector<bool> noRealign(numbones, false);
    std::vector<const std::vector<BoneRealignEdit>*> edits(numbones, nullptr);
    std::vector<bool> manual(numbones, false);
    std::vector<bool> rebuildLocal(numbones, false);
    const bool alignsChain = AlignsSoftChain(ctx);
    bool hasRealign = alignsChain;

    for (const BoneMarkup& bm : ctx.in->bonemarkups) {
        if (!bm.noRealign && bm.realigns.empty()) continue;

        const int k = FindGlobalBone(m, bm.name);
        if (k == -1) {
            if (!bm.realigns.empty())
                pulse::diag::Warnf("$realignbone: unknown or collapsed bone \"%s\" "
                                   "(line %d) - skipped\n", bm.name.c_str(),
                                   bm.realigns.front().line);
            continue;
        }

        noRealign[k] = bm.noRealign;
        if (bm.realigns.empty()) continue;

        edits[k] = &bm.realigns;
        manual[k] = bm.realigns.front().hasOrigin || bm.realigns.front().hasAngles;
        hasRealign = true;
    }

    // force bones with IK rules to realign themselves
    for (const IkChain& chain : m.ikchains) {
        if (!ctx.in->realignIkChains) break;

        for (int link = 0; link < 2; link++) {
            const int k = chain.link[link].bone;
            if (noRealign[k] || manual[k]) continue;

            const int child = chain.link[link + 1].bone;
            if (childbone[k] == -1 || childbone[k] == child) {
                childbone[k] = child;
            } else {
                if (err) *err = "Trying to realign bone \"" + m.bones[k].name +
                                "\" with two children";
                return false;
            }
        }
    }

    if (ctx.in->realignBones || hasRealign) {
        // count children
        std::vector<int> children(numbones, 0);
        for (size_t k = 0; k < numbones; k++)
            if (m.bones[k].parent != -1)
                children[m.bones[k].parent]++;

        // if my parent bone only has one child, then tell it to align to me
        for (size_t k = 0; k < numbones; k++)
            if (m.bones[k].parent != -1 && children[m.bones[k].parent] == 1 &&
                (ctx.in->realignBones || edits[m.bones[k].parent]))
                childbone[m.bones[k].parent] = static_cast<int>(k);
    }

    // local copy (modified by the aim-at-child realign below)
    std::vector<matrix3x4> boneToPose(numbones);
    for (size_t k = 0; k < numbones; k++)
        boneToPose[k] = m.bones[k].boneToPose;

    if (hasRealign) {
        BoneEditState& st = ctx.boneEdits;
        st.origSrcRealign.assign(numbones, matrix3x4{});
        st.origBoneToPose.assign(numbones, matrix3x4{});
        st.postEditRealign.assign(numbones, matrix3x4{});
        st.hasOrigSrcRealign.assign(numbones, 0);
    }

    std::vector<Vector3> aimBefore;
    if (hasRealign)
        for (const AimAtBone& ab : m.aimatbones)
            aimBefore.push_back(AimLocalOrigin(m, ab));

    for (size_t k = 0; k < numbones; k++) {
        if (!edits[k]) continue;

        if (!manual[k]) {
            if (childbone[k] == -1) {
                pulse::diag::Warnf("$realignbone: bone \"%s\" (line %d) has no unique "
                                   "child for automatic alignment - skipped\n",
                                   m.bones[k].name.c_str(), edits[k]->front().line);
                edits[k] = nullptr;
            }
            continue;
        }

        // FoldBoneEditDelta updates boneToPose, so each edit starts from the last.
        for (const BoneRealignEdit& edit : *edits[k]) {
            const matrix3x4 base = m.bones[k].boneToPose;
            const Vector3 origin = MatrixGetColumn(base, 3);
            if (edit.hasAngles) {
                matrix3x4 rotation;
                pm::AngleMatrixDeg(edit.angles, rotation);
                boneToPose[k] = edit.absolute ? rotation :
                    (edit.worldAxes ? pm::ConcatTransforms(rotation, base) :
                                      pm::ConcatTransforms(base, rotation));
                MatrixSetColumn(origin, 3, boneToPose[k]);
            }
            if (edit.hasOrigin) {
                const Vector3 offset = edit.worldAxes || edit.absolute ? edit.origin :
                                       pm::VectorRotate(edit.origin, base);
                MatrixSetColumn(edit.absolute ? offset :
                                Vector3{origin.x + offset.x, origin.y + offset.y, origin.z + offset.z},
                                3, boneToPose[k]);
            }

            FoldBoneEditDelta(ctx, static_cast<int>(k), base, boneToPose[k], edit.ignoreAnimation);
            rebuildLocal[k] = true;

            if (edit.affectChildren) {
                const std::vector<int> children = CollectBoneDescendants(m, static_cast<int>(k));
                CarryBoneEditToDescendants(ctx, children, base, boneToPose[k], edit.ignoreAnimation);
                for (int child : children) {
                    boneToPose[child] = m.bones[child].boneToPose;
                    rebuildLocal[child] = true;
                }
            }
        }
    }

    // look for bones that aren't on a primary X axis
    for (size_t k = 0; k < numbones; k++) {
        if ((!m.bones[k].bPreAligned || edits[k]) && !noRealign[k] &&
            !manual[k] && childbone[k] != -1) {
            int cb = childbone[k];
            const Vector3 childPosition = hasRealign ?
                pm::VectorITransform(MatrixGetColumn(boneToPose[cb], 3), boneToPose[k]) :
                m.bones[cb].pos;
            float d = VectorLength(childPosition);

            // check to see that it's on positive X
            if (d - childPosition.x > 0.01) {
                // calc X axis
                Vector3 v2 = MatrixGetColumn(boneToPose[cb], 3);
                Vector3 v3 = MatrixGetColumn(boneToPose[k], 3);
                Vector3 forward{v2.x - v3.x, v2.y - v3.y, v2.z - v3.z};
                pm::VectorNormalize(forward);

                // align the new Z axis to the most perpendicular existing axis
                Vector3 forward2 = MatrixGetColumn(boneToPose[k], 0);
                Vector3 left2 = MatrixGetColumn(boneToPose[k], 1);
                Vector3 up2 = MatrixGetColumn(boneToPose[k], 2);
                float d1 = fabsf(DotProduct(forward, forward2));
                float d2 = fabsf(DotProduct(forward, left2));
                float d3 = fabsf(DotProduct(forward, up2));
                Vector3 up;
                if (d1 <= d2 && d1 <= d3) {
                    up = CrossProduct(forward, forward2);
                    pm::VectorNormalize(up);
                } else if (d2 <= d1 && d2 <= d3) {
                    up = CrossProduct(forward, left2);
                    pm::VectorNormalize(up);
                } else {
                    up = CrossProduct(forward, up2);
                    pm::VectorNormalize(up);
                }
                Vector3 left = CrossProduct(up, forward);

                // setup matrix
                MatrixSetColumn(forward, 0, boneToPose[k]);
                MatrixSetColumn(left, 1, boneToPose[k]);
                MatrixSetColumn(up, 2, boneToPose[k]);

                // the new axes, and the matrix rows built from them, must each be mutually perpendicular
                const Vector3 axes[3] = {forward, left, up};
                d = 0.0f;
                for (int a = 0; a < 3; ++a) {
                    const int next = (a + 1) % 3;
                    d += fabsf(DotProduct(axes[a], axes[next]));
                    d += fabsf(RowDot(boneToPose[k], a, next));
                }
                if (d > 0.0001f) {
                    if (err) *err = "error with realigning bone " + m.bones[k].name;
                    return false;
                }

                MatrixSetColumn(v3, 3, boneToPose[k]);
            }
        }
    }

    if (hasRealign) {
        for (size_t k = 0; k < numbones; k++) {
            if (!edits[k] || manual[k]) continue;

            const matrix3x4 before = m.bones[k].boneToPose;
            FoldBoneEditDelta(ctx, static_cast<int>(k), before, boneToPose[k],
                              edits[k]->back().ignoreAnimation);
            rebuildLocal[k] = true;
        }
        if (alignsChain) {
            std::vector<char> placed(numbones, 0);
            for (size_t k = 0; k < numbones; k++)
                placed[k] = edits[k] != nullptr;
            AlignSoftChains(ctx, placed, boneToPose, rebuildLocal);
        }
        for (size_t k = 0; k < numbones; k++)
            if (m.bones[k].parent >= 0 && rebuildLocal[m.bones[k].parent])
                rebuildLocal[k] = true;

        for (size_t i = 0; i < m.aimatbones.size(); i++) {
            AimAtBone& ab = m.aimatbones[i];
            const Vector3 after = AimLocalOrigin(m, ab);
            ab.basepos = {ab.basepos.x + after.x - aimBefore[i].x,
                          ab.basepos.y + after.y - aimBefore[i].y,
                          ab.basepos.z + after.z - aimBefore[i].z};
        }
    }

    AlignHelpersToParents(ctx, boneToPose, rebuildLocal);

    // build realignment transforms
    for (size_t k = 0; k < numbones; k++) {
        if (!m.bones[k].bPreAligned) {
            matrix3x4 poseToBone = pm::MatrixInvert(m.bones[k].boneToPose);
            const matrix3x4 realign = pm::ConcatTransforms(poseToBone, boneToPose[k]);
            if (k < ctx.boneEdits.hasOrigSrcRealign.size() &&
                ctx.boneEdits.hasOrigSrcRealign[k]) {
                ctx.boneEdits.postEditRealign[k] = realign;
                m.bones[k].srcRealign = pm::ConcatTransforms(m.bones[k].srcRealign, realign);
            } else {
                m.bones[k].srcRealign = realign;
            }
            m.bones[k].boneToPose = boneToPose[k];
        }
    }

    // rebuild default angles, position
    for (size_t k = 0; k < numbones; k++) {
        if (!m.bones[k].bPreAligned || rebuildLocal[k]) {
            matrix3x4 bonematrix;
            if (m.bones[k].parent == -1) {
                bonematrix = m.bones[k].boneToPose;
            } else {
                matrix3x4 poseToBone = pm::MatrixInvert(m.bones[m.bones[k].parent].boneToPose);
                bonematrix = pm::ConcatTransforms(poseToBone, m.bones[k].boneToPose);
            }
            pm::MatrixAngles(bonematrix, m.bones[k].rot, m.bones[k].pos);
        }
    }

    // build reference pose (the extra euler->matrix round trip) - ALL bones
    for (size_t k = 0; k < numbones; k++) {
        matrix3x4 bonematrix;
        pm::AngleMatrix(m.bones[k].rot, m.bones[k].pos, bonematrix);
        if (m.bones[k].parent == -1)
            m.bones[k].boneToPose = bonematrix;
        else
            m.bones[k].boneToPose =
                pm::ConcatTransforms(m.bones[m.bones[k].parent].boneToPose, bonematrix);
    }
    return true;
}

} // namespace pulse::compile::detail
