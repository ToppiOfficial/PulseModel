// realign.cpp - $realignbone(s): moving bones of the bind pose and carrying it into animations.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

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

static bool TurnsJiggleTip(const Ctx& ctx) {
    return std::any_of(ctx.out->jigglebones.begin(), ctx.out->jigglebones.end(),
                       [](const JiggleBone& jiggle) { return jiggle.tipAxis != TipAxis::PosZ; });
}

// A jigglebone with another Tip Axis than Z turns that axis onto Z about its own origin. It runs on the frames the
// realign steps leave, so the axis is one of the realigned bone.
static void TurnJiggleTips(Ctx& ctx, std::vector<matrix3x4>& boneToPose, std::vector<bool>& rebuildLocal) {
    for (const JiggleBone& jiggle : ctx.out->jigglebones) {
        if (jiggle.tipAxis == TipAxis::PosZ) continue;

        const int k = jiggle.bone;
        const matrix3x4 turned = src::TipAlongZ(boneToPose[k], jiggle.tipAxis);
        FoldBoneEditDelta(ctx, k, ctx.out->bones[k].boneToPose, turned, false);
        boneToPose[k] = turned;
        rebuildLocal[k] = true;
    }
}

static bool AlignsSoftChain(const Ctx& ctx) {
    return std::any_of(ctx.softChains.begin(), ctx.softChains.end(),
                       [&](const src::SoftChainLayout& layout) { return ctx.in->softChains[layout.chain].align; });
}

// The bones of a Jigglebone Chain with Align Chain on take their aligned frame (softchain.h) about their own origin, from
// the frames every other edit leaves. `placed` marks the bones a realign turned, which stay as they are.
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

static void RealignManually(Ctx& ctx, int k, const BoneRealignEdit& edit, std::vector<matrix3x4>& boneToPose,
                            std::vector<bool>& rebuildLocal) {
    CompiledModel& m = *ctx.out;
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

    FoldBoneEditDelta(ctx, k, base, boneToPose[k], edit.ignoreAnimation);
    rebuildLocal[k] = true;
    if (!edit.affectChildren) return;

    const std::vector<int> children = CollectBoneDescendants(m, k);
    CarryBoneEditToDescendants(ctx, children, base, boneToPose[k], edit.ignoreAnimation);
    for (int child : children) {
        boneToPose[child] = m.bones[child].boneToPose;
        rebuildLocal[child] = true;
    }
}

static std::string QuotedList(const std::vector<std::string>& names) {
    constexpr size_t kShown = 5;
    std::string text;
    for (size_t i = 0; i < names.size() && i < kShown; ++i)
        text += (i ? ", \"" : "\"") + names[i] + "\"";
    if (names.size() > kShown)
        text += " and " + std::to_string(names.size() - kShown) + " more";
    return text;
}

// The realign steps the source edits left for the finished skeleton, in step order and parents first within a step.
// `placed` marks every bone they turn.
static bool RunFinishedRealigns(Ctx& ctx, std::vector<matrix3x4>& boneToPose, std::vector<bool>& rebuildLocal,
                                std::vector<char>& placed, std::string* err) {
    CompiledModel& m = *ctx.out;
    std::vector<int> onlyChild(m.bones.size(), -1), children(m.bones.size(), 0);
    for (size_t k = 0; k < m.bones.size(); k++)
        if (m.bones[k].parent >= 0 && ++children[m.bones[k].parent] == 1)
            onlyChild[m.bones[k].parent] = static_cast<int>(k);

    for (const FinishedRealign& step : ctx.finishedRealigns) {
        std::set<int> bones;
        for (const std::string& name : step.bones)
            if (const int k = FindGlobalBone(m, name); k >= 0) bones.insert(k);
        if (bones.empty()) {
            pulse::diag::WarnAt({}, step.label + ": realign bone: " + QuotedList(step.bones) +
                                    (step.bones.size() == 1 ? " is" : " are") + " not in the model, skipped");
            continue;
        }

        std::vector<std::string> unaligned;
        for (const int k : bones) {
            if (!step.automatic) {
                RealignManually(ctx, k, step.edit, boneToPose, rebuildLocal);
                placed[k] = 1;
                continue;
            }
            if (children[k] != 1) {
                unaligned.push_back(m.bones[k].name);
                continue;
            }

            const Vector3 child = MatrixGetColumn(boneToPose[onlyChild[k]], 3);
            if (!src::AimsAtChild(boneToPose[k], child) && !src::TurnToChild(boneToPose[k], child)) {
                if (err) *err = step.label + ": error with realigning bone " + m.bones[k].name;
                return false;
            }
            FoldBoneEditDelta(ctx, k, m.bones[k].boneToPose, boneToPose[k], step.edit.ignoreAnimation);
            rebuildLocal[k] = true;
            placed[k] = 1;
        }
        if (!unaligned.empty())
            pulse::diag::WarnAt({}, step.label + ": auto realign: " + QuotedList(unaligned) +
                                    (unaligned.size() == 1 ? " does" : " do") +
                                    " not have exactly one child, skipped");
    }
    return true;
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
    bool hasRealign = alignsChain || TurnsJiggleTip(ctx) || !ctx.finishedRealigns.empty();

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

        // Each edit starts from the pose the last one left.
        for (const BoneRealignEdit& edit : *edits[k])
            RealignManually(ctx, static_cast<int>(k), edit, boneToPose, rebuildLocal);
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
                if (!src::TurnToChild(boneToPose[k], MatrixGetColumn(boneToPose[cb], 3))) {
                    if (err) *err = "error with realigning bone " + m.bones[k].name;
                    return false;
                }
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
        std::vector<char> placed(numbones, 0);
        for (size_t k = 0; k < numbones; k++)
            placed[k] = edits[k] != nullptr;
        for (const std::string& name : ctx.realignedInSources)
            if (const int k = FindGlobalBone(m, name); k >= 0) placed[k] = 1;
        if (!RunFinishedRealigns(ctx, boneToPose, rebuildLocal, placed, err))
            return false;
        TurnJiggleTips(ctx, boneToPose, rebuildLocal);
        if (alignsChain)
            AlignSoftChains(ctx, placed, boneToPose, rebuildLocal);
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
