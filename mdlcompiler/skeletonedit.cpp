// skeletonedit.cpp - $skeletonedit operations. See skeletonedit.h.

#include "strcompat.h"
#include "diagnostic.h"

#include "skeletonedit.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>

#include "math/math.h"
#include "pulselimits.h"

namespace pulse::source {

namespace pm = pulse::math;

namespace {

int FindBone(const Source& src, const std::string& name) {
    for (int i = 0; i < src.numbones; ++i)
        if (_stricmp(src.localBone[i].name.c_str(), name.c_str()) == 0) return i;
    return -1;
}

bool ContainsText(std::string hay, std::string needle) {
    std::transform(hay.begin(), hay.end(), hay.begin(), ::tolower);
    std::transform(needle.begin(), needle.end(), needle.begin(), ::tolower);
    return hay.find(needle) != std::string::npos;
}

// localBone is a DFS, so one forward sweep marks the whole subtree.
std::vector<char> SubtreeOf(const Source& src, int bone) {
    std::vector<char> sub(src.numbones, 0);
    sub[bone] = 1;
    for (int i = bone + 1; i < src.numbones; ++i)
        sub[i] = src.localBone[i].parent >= 0 && sub[src.localBone[i].parent];
    return sub;
}

bool HasPose(const Source& src) {
    return src.boneToPose.size() == static_cast<size_t>(src.numbones);
}

pm::matrix3x4 LocalMatrix(const SrcBonePose& pose) {
    pm::matrix3x4 m;
    pm::AngleMatrix(pose.rot, pose.pos, m);
    return m;
}

void SetTranslation(pm::matrix3x4& m, const Vector3& t) {
    m.m[0][3] = t.x;
    m.m[1][3] = t.y;
    m.m[2][3] = t.z;
}

Vector3 Translation(const pm::matrix3x4& m) { return {m.m[0][3], m.m[1][3], m.m[2][3]}; }

Vector3 Lerp(const Vector3& a, const Vector3& b, float t) {
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

Vector3 Unit(Vector3 v) {
    const float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    return l > 0.0f ? Vector3{v.x / l, v.y / l, v.z / l} : v;
}

// How a vertex (and its morph deltas) is carried by a bone edit.
struct VertexMap {
    std::function<Vector3(const Vector3&)> point, normal, tangent, deltaPos, deltaNormal;
};

// Each vertex moves by the share of its weight that sits on `inSet`.
void DeformBySet(Source& src, const std::vector<char>& inSet, const VertexMap& f) {
    std::vector<float> share(src.vertex.size(), 0.0f);

    for (size_t i = 0; i < src.vertex.size(); ++i) {
        SrcVertex& v = src.vertex[i];
        const SrcBoneWeight& bw = v.boneweight;
        for (int k = 0; k < bw.numbones; ++k)
            if (bw.bone[k] >= 0 && bw.bone[k] < src.numbones && inSet[bw.bone[k]])
                share[i] += bw.weight[k];
        if (share[i] <= 0.0f)
            continue;

        const Vector3 tan{v.tangentS.x, v.tangentS.y, v.tangentS.z};
        const Vector3 t = Unit(Lerp(tan, Unit(f.tangent(tan)), share[i]));
        v.position = Lerp(v.position, f.point(v.position), share[i]);
        v.normal = Unit(Lerp(v.normal, Unit(f.normal(v.normal)), share[i]));
        v.tangentS = {t.x, t.y, t.z, v.tangentS.w};
    }

    for (SrcMorphAnim& morph : src.morphs)
        for (SrcVertAnim& va : morph.vanims) {
            if (va.vertex < 0 || static_cast<size_t>(va.vertex) >= share.size() ||
                share[va.vertex] <= 0.0f)
                continue;
            va.pos = Lerp(va.pos, f.deltaPos(va.pos), share[va.vertex]);
            va.normal = Lerp(va.normal, f.deltaNormal(va.normal), share[va.vertex]);
        }
}

// Replaces the bind pose with `bnew`. A moved bone keeps its skinning transform, so every
// animation frame is re-expressed against the new rest frames; unmoved bones keep their floats.
void RebindBones(Source& src, const std::vector<pm::matrix3x4>& bnew, const std::vector<char>& moved) {
    const int n = src.numbones;

    std::vector<pm::matrix3x4> delta(n);
    for (int i = 0; i < n; ++i)
        if (moved[i])
            delta[i] = pm::ConcatTransforms(pm::MatrixInvert(src.boneToPose[i]), bnew[i]);

    std::vector<pm::matrix3x4> oldGlobal(n), newGlobal(n);
    for (SourceAnim& anim : src.anims)
        for (std::vector<SrcBonePose>& frame : anim.frames) {
            frame.resize(n);

            for (int i = 0; i < n; ++i) {
                const pm::matrix3x4 m = LocalMatrix(frame[i]);
                const int p = src.localBone[i].parent;
                oldGlobal[i] = p < 0 ? m : pm::ConcatTransforms(oldGlobal[p], m);
                newGlobal[i] = moved[i] ? pm::ConcatTransforms(oldGlobal[i], delta[i]) : oldGlobal[i];
            }

            for (int i = 0; i < n; ++i) {
                const int p = src.localBone[i].parent;
                if (!moved[i] && (p < 0 || !moved[p]))
                    continue;
                const pm::matrix3x4 local =
                    p < 0 ? newGlobal[i]
                          : pm::ConcatTransforms(pm::MatrixInvert(newGlobal[p]), newGlobal[i]);
                pm::MatrixAngles(local, frame[i].rot, frame[i].pos);
            }
        }

    src.boneToPose = bnew;
}

// The first skinned bone whose weights have no destination, or -1.
int StrandedBone(const Source& src, const std::vector<int>& weightTo) {
    const int n = static_cast<int>(weightTo.size());
    for (const SrcVertex& v : src.vertex)
        for (int k = 0; k < v.boneweight.numbones; ++k) {
            const int b = v.boneweight.bone[k];
            if (b >= 0 && b < n && weightTo[b] < 0 && v.boneweight.weight[k] > 0.0f)
                return b;
        }
    return -1;
}

// Re-points every influence from bone b to newIndex[b], merging duplicates and dropping -1.
void MoveWeights(Source& src, const std::vector<int>& newIndex) {
    const int n = static_cast<int>(newIndex.size());
    for (SrcVertex& v : src.vertex) {
        SrcBoneWeight merged;
        for (int k = 0; k < v.boneweight.numbones; ++k) {
            const int b = v.boneweight.bone[k];
            const int dst = b >= 0 && b < n ? newIndex[b] : -1;
            if (dst < 0)
                continue;

            int slot = 0;
            while (slot < merged.numbones && merged.bone[slot] != dst)
                ++slot;
            if (slot == merged.numbones) {
                merged.bone[slot] = dst;
                merged.weight[slot] = 0.0f;
                ++merged.numbones;
            }
            merged.weight[slot] += v.boneweight.weight[k];
        }
        v.boneweight = merged;
    }
}

// Drops every bone with keep == 0. Its influences move to weightTarget[bone] when that is set,
// else to the nearest kept ancestor (merging duplicates); children re-parent to that ancestor
// with their world pose kept per frame. Fails, naming the bone, if weights have nowhere to go.
bool RemoveBones(Source& src, const std::vector<char>& keep, std::string* failedBone,
                 const std::vector<int>* weightTarget = nullptr) {
    const int n = src.numbones;

    std::vector<int> remap(n, -1), target(n, -1);
    int nKept = 0;
    for (int i = 0; i < n; ++i)
        if (keep[i])
            remap[i] = nKept++;

    // nearest kept ancestor-or-self, in OLD indices
    for (int i = 0; i < n; ++i) {
        int b = i;
        while (b >= 0 && !keep[b])
            b = src.localBone[b].parent;
        target[i] = b;
    }

    std::vector<int> weightTo = target;
    if (weightTarget)
        for (int i = 0; i < n; ++i)
            if ((*weightTarget)[i] >= 0)
                weightTo[i] = (*weightTarget)[i];

    if (const int stranded = StrandedBone(src, weightTo); stranded >= 0) {
        *failedBone = src.localBone[stranded].name;
        return false;
    }

    std::vector<pm::matrix3x4> global(n);
    std::vector<SrcBonePose> rebuilt(nKept);
    for (SourceAnim& anim : src.anims)
        for (std::vector<SrcBonePose>& frame : anim.frames) {
            frame.resize(n);

            for (int i = 0; i < n; ++i) {
                const pm::matrix3x4 m = LocalMatrix(frame[i]);
                const int p = src.localBone[i].parent;
                global[i] = p < 0 ? m : pm::ConcatTransforms(global[p], m);
            }

            for (int i = 0; i < n; ++i) {
                if (!keep[i])
                    continue;
                SrcBonePose& out = rebuilt[remap[i]];
                const int oldParent = src.localBone[i].parent;
                if (oldParent < 0 || keep[oldParent]) {
                    out = frame[i];
                    continue;
                }

                const int anc = target[oldParent];
                const pm::matrix3x4 local =
                    anc >= 0 ? pm::ConcatTransforms(pm::MatrixInvert(global[anc]), global[i]) : global[i];
                pm::MatrixAngles(local, out.rot, out.pos);
            }
            frame = rebuilt;
        }

    const bool havePose = HasPose(src);
    std::vector<LocalBone> bones(nKept);
    std::vector<pm::matrix3x4> pose(havePose ? nKept : 0);
    for (int i = 0; i < n; ++i) {
        if (!keep[i])
            continue;
        LocalBone& b = bones[remap[i]];
        b = src.localBone[i];
        const int oldParent = src.localBone[i].parent;
        b.parent = oldParent >= 0 && target[oldParent] >= 0 ? remap[target[oldParent]] : -1;
        if (havePose)
            pose[remap[i]] = src.boneToPose[i];
    }
    src.localBone.swap(bones);
    src.boneToPose.swap(pose);
    src.numbones = nKept;

    std::vector<int> newIndex(n, -1);
    for (int i = 0; i < n; ++i)
        if (weightTo[i] >= 0)
            newIndex[i] = remap[weightTo[i]];
    MoveWeights(src, newIndex);
    return true;
}

std::vector<char> SkinnedBones(const Source& src) {
    std::vector<char> skinned(src.numbones, 0);
    for (const SrcVertex& v : src.vertex)
        for (int k = 0; k < v.boneweight.numbones; ++k) {
            const int b = v.boneweight.bone[k];
            if (b >= 0 && b < src.numbones)
                skinned[b] = 1;
        }
    return skinned;
}

std::vector<char> KeptBones(const std::vector<char>& selection) {
    std::vector<char> keep(selection.size());
    for (size_t i = 0; i < selection.size(); ++i)
        keep[i] = !selection[i];
    return keep;
}

float DistanceSquared(const Vector3& a, const Vector3& b) {
    const Vector3 d{a.x - b.x, a.y - b.y, a.z - b.z};
    return d.x * d.x + d.y * d.y + d.z * d.z;
}

// Moves the weight of every selected bone onto `targets` by distance to their bind origins, the
// pairwise split of KitsuneTools' Split Linear. Returns how many vertices would pass the
// influence limit; those are left unchanged.
size_t SplitWeights(Source& src, const std::vector<char>& selected, const std::vector<int>& targets,
                    float smoothness) {
    std::vector<Vector3> centers;
    for (const int bone : targets)
        centers.push_back(Translation(src.boneToPose[bone]));

    // Each pair limits influence across its midpoint; the squared-distance difference
    // varies linearly along the line between the two centers.
    struct Pair {
        size_t i, j;
        float scale;
    };
    std::vector<Pair> pairs;
    if (smoothness > 0.0f)
        for (size_t i = 0; i < centers.size(); ++i)
            for (size_t j = i + 1; j < centers.size(); ++j)
                if (const float d2 = DistanceSquared(centers[i], centers[j]); d2 > 0.0f)
                    pairs.push_back({i, j, 0.5f / (smoothness * d2)});

    size_t overflow = 0;
    std::vector<float> distances(centers.size()), shares(centers.size());
    for (SrcVertex& v : src.vertex) {
        SrcBoneWeight kept;
        float moved = 0.0f;
        for (int k = 0; k < v.boneweight.numbones; ++k) {
            const int b = v.boneweight.bone[k];
            if (b >= 0 && b < src.numbones && selected[b]) {
                moved += v.boneweight.weight[k];
                continue;
            }
            kept.bone[kept.numbones] = b;
            kept.weight[kept.numbones++] = v.boneweight.weight[k];
        }
        if (moved <= 0.0f)
            continue;

        for (size_t t = 0; t < centers.size(); ++t)
            distances[t] = DistanceSquared(v.position, centers[t]);
        if (smoothness > 0.0f) {
            std::fill(shares.begin(), shares.end(), 1.0f);
            for (const Pair& pair : pairs) {
                const float blend = std::clamp(0.5f + (distances[pair.i] - distances[pair.j]) * pair.scale, 0.0f, 1.0f);
                shares[pair.i] = std::min(shares[pair.i], 1.0f - blend);
                shares[pair.j] = std::min(shares[pair.j], blend);
            }
        } else {
            size_t nearest = centers.size() - 1;
            for (size_t t = nearest; t-- > 0;)
                if (distances[t] < distances[nearest])
                    nearest = t;
            std::fill(shares.begin(), shares.end(), 0.0f);
            shares[nearest] = 1.0f;
        }

        float total = 0.0f;
        for (const float share : shares)
            total += share;

        bool full = false;
        for (size_t t = 0; t < centers.size() && !full; ++t) {
            if (shares[t] <= 0.0f)
                continue;
            int slot = 0;
            while (slot < kept.numbones && kept.bone[slot] != targets[t])
                ++slot;
            if (slot == kept.numbones) {
                if (kept.numbones == pulse::limits::kMaxSrcBoneWeights) {
                    full = true;
                    continue;
                }
                kept.bone[slot] = targets[t];
                kept.weight[slot] = 0.0f;
                ++kept.numbones;
            }
            kept.weight[slot] += moved * shares[t] / total;
        }
        if (full) {
            ++overflow;
            continue;
        }
        v.boneweight = kept;
    }
    return overflow;
}

// The bones a (Simple) step lists. With skipMissing, names this source lacks are left out.
bool ListedBones(const Source& src, const std::vector<std::string>& names, bool skipMissing,
                 std::vector<int>& bones, std::string* problem) {
    if (names.empty()) {
        *problem = "lists no bones";
        return false;
    }

    for (const std::string& name : names) {
        const int bone = FindBone(src, name);
        if (bone < 0) {
            if (skipMissing)
                continue;
            *problem = "no bone \"" + name + "\"";
            return false;
        }
        if (std::find(bones.begin(), bones.end(), bone) != bones.end()) {
            *problem = "bone \"" + name + "\" is listed twice";
            return false;
        }
        bones.push_back(bone);
    }
    return true;
}

// RemoveBones for a step that leaves the selection alone: the bones that stay keep their state.
bool RemoveKeepingSelection(Source& src, const std::vector<char>& removed, std::vector<char>& selection,
                            std::string* failedBone, const std::vector<int>* weightTarget = nullptr) {
    if (!RemoveBones(src, KeptBones(removed), failedBone, weightTarget))
        return false;

    std::vector<char> kept;
    for (size_t i = 0; i < removed.size(); ++i)
        if (!removed[i])
            kept.push_back(selection[i]);
    selection.swap(kept);
    return true;
}

// Moves the origin of `bone` to its midpoint with each of `others` in turn. Meshes stay put.
void CenterizeBone(Source& src, int bone, const std::vector<int>& others) {
    Vector3 origin = Translation(src.boneToPose[bone]);
    for (const int other : others)
        origin = Lerp(origin, Translation(src.boneToPose[other]), 0.5f);

    std::vector<pm::matrix3x4> pose = src.boneToPose;
    SetTranslation(pose[bone], origin);

    std::vector<char> moved(src.numbones, 0);
    moved[bone] = 1;
    RebindBones(src, pose, moved);
}

// Merge to bone and merge to parent.
bool MergeSimple(Source& src, const EditSkeletonOperation& op, bool skipMissing, std::vector<char>& selection,
                 std::string* problem) {
    const bool toBone = op.kind == SkeletonOperation::MergeToBone;
    const int active = toBone ? FindBone(src, op.name) : -1;
    if (toBone && active < 0) {
        *problem = op.name.empty() ? std::string("no active bone set") : "no bone \"" + op.name + "\"";
        return false;
    }

    std::vector<int> listed;
    if (!ListedBones(src, op.targets, skipMissing, listed, problem))
        return false;
    if (std::find(listed.begin(), listed.end(), active) != listed.end()) {
        *problem = "the active bone \"" + op.name + "\" is also listed";
        return false;
    }

    if (toBone && op.centerize) {
        if (!HasPose(src)) {
            *problem = "the source has no bind pose";
            return false;
        }
        CenterizeBone(src, active, listed);
    }

    std::vector<char> merged(src.numbones, 0);
    for (const int bone : listed)
        merged[bone] = 1;

    // To parent: the nearest ancestor that is not listed itself.
    std::vector<int> weightTo(src.numbones);
    for (int i = 0; i < src.numbones; ++i) {
        int to = i;
        if (merged[i] && toBone)
            to = active;
        else
            while (to >= 0 && merged[to])
                to = src.localBone[to].parent;
        weightTo[i] = to;
    }

    const int stranded = StrandedBone(src, weightTo);
    if (stranded >= 0) {
        *problem = "bone \"" + src.localBone[stranded].name + "\" is skinned and has no parent to take its weights";
        return false;
    }

    if (op.keepBones) {
        MoveWeights(src, weightTo);
        return true;
    }
    if (std::find(merged.begin(), merged.end(), 0) == merged.end()) {
        *problem = "cannot remove every bone";
        return false;
    }

    // Cannot fail: no skinned bone is stranded.
    std::string failedBone;
    RemoveKeepingSelection(src, merged, selection, &failedBone, &weightTo);
    return true;
}

bool SplitSimple(Source& src, const EditSkeletonOperation& op, std::vector<char>& selection,
                 std::string* problem) {
    if (!HasPose(src)) {
        *problem = "the source has no bind pose";
        return false;
    }
    if (!std::isfinite(op.smoothness) || op.smoothness < 0.0f || op.smoothness > 1.0f) {
        *problem = "split ratio must be between 0 and 1";
        return false;
    }

    const int source = FindBone(src, op.name);
    if (source < 0) {
        *problem = op.name.empty() ? std::string("no source bone set") : "no bone \"" + op.name + "\"";
        return false;
    }

    std::vector<int> targets;
    if (!ListedBones(src, op.targets, false, targets, problem))
        return false;
    if (std::find(targets.begin(), targets.end(), source) != targets.end()) {
        *problem = "the source bone \"" + op.name + "\" is also listed";
        return false;
    }
    if (targets.size() < 2) {
        *problem = "needs at least two target bones";
        return false;
    }

    std::vector<char> split(src.numbones, 0);
    split[source] = 1;
    if (const size_t overflow = SplitWeights(src, split, targets, op.smoothness)) {
        *problem = std::to_string(overflow) + " vertices would pass " +
                   std::to_string(pulse::limits::kMaxSrcBoneWeights) + " bone influences";
        return false;
    }

    // Cannot fail: the removed bone holds no weights after the split.
    std::string failedBone;
    RemoveKeepingSelection(src, split, selection, &failedBone);
    return true;
}

const char* SimpleName(SkeletonOperation kind) {
    switch (kind) {
    case SkeletonOperation::MergeToBone: return "merge to bone (simple)";
    case SkeletonOperation::MergeToParent: return "merge to parent (simple)";
    case SkeletonOperation::SplitLinear: return "split linear (simple)";
    default: return nullptr;
    }
}

// Rigid move of `bone` (and its subtree with affectChildren) to a new global pose.
void RealignOne(Source& src, int bone, const EditSkeletonOperation& op) {
    const pm::matrix3x4 base = src.boneToPose[bone];
    const Vector3 origin = Translation(base);
    pm::matrix3x4 next = base;

    if (op.hasAngles) {
        pm::matrix3x4 rotation;
        pm::AngleMatrixDeg(op.angles, rotation);
        next = op.absolute ? rotation
                           : (op.worldAxes ? pm::ConcatTransforms(rotation, base)
                                           : pm::ConcatTransforms(base, rotation));
        SetTranslation(next, origin);
    }
    if (op.hasOrigin) {
        const Vector3 offset = op.worldAxes || op.absolute ? op.origin : pm::VectorRotate(op.origin, base);
        SetTranslation(next, op.absolute ? offset
                                         : Vector3{origin.x + offset.x, origin.y + offset.y, origin.z + offset.z});
    }

    const pm::matrix3x4 carry = pm::ConcatTransforms(next, pm::MatrixInvert(base));
    std::vector<char> inSet = op.affectChildren ? SubtreeOf(src, bone) : std::vector<char>(src.numbones, 0);
    inSet[bone] = 1;

    std::vector<pm::matrix3x4> pose = src.boneToPose;
    pose[bone] = next;
    for (int i = bone + 1; i < src.numbones; ++i)
        if (inSet[i])
            pose[i] = pm::ConcatTransforms(carry, src.boneToPose[i]);

    RebindBones(src, pose, inSet);

    if (op.affectMeshes) {
        VertexMap f;
        f.point = [&](const Vector3& v) { return pm::VectorTransform(v, carry); };
        f.normal = f.tangent = f.deltaPos = f.deltaNormal =
            [&](const Vector3& v) { return pm::VectorRotate(v, carry); };
        DeformBySet(src, inSet, f);
    }
}

// Scale about the bone's origin along its own axes; normals take the inverse scale.
void ScaleOne(Source& src, int bone, const Vector3& scale, bool affectChildren) {
    const pm::matrix3x4 B = src.boneToPose[bone];
    const Vector3 inv{1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z};

    auto mul = [](const Vector3& v, const Vector3& s) { return Vector3{v.x * s.x, v.y * s.y, v.z * s.z}; };
    auto point = [&](const Vector3& v) { return pm::VectorTransform(mul(pm::VectorITransform(v, B), scale), B); };
    auto dir = [&](const Vector3& v, const Vector3& s) { return pm::VectorRotate(mul(pm::VectorIRotate(v, B), s), B); };

    std::vector<char> inSet = affectChildren ? SubtreeOf(src, bone) : std::vector<char>(src.numbones, 0);
    inSet[bone] = 1;

    VertexMap f;
    f.point = point;
    f.normal = [&](const Vector3& v) { return dir(v, inv); };
    f.tangent = [&](const Vector3& v) { return dir(v, scale); };
    f.deltaPos = f.tangent;
    f.deltaNormal = f.normal;
    DeformBySet(src, inSet, f);

    if (!affectChildren)
        return;

    for (int i = bone + 1; i < src.numbones; ++i) {
        if (!inSet[i])
            continue;
        pm::matrix3x4& m = src.boneToPose[i];
        SetTranslation(m, point(Translation(m)));
    }
    for (SourceAnim& anim : src.anims)
        for (std::vector<SrcBonePose>& frame : anim.frames)
            for (int i = bone + 1; i < src.numbones && i < static_cast<int>(frame.size()); ++i) {
                const int p = src.localBone[i].parent;
                if (!inSet[i] || p < 0)
                    continue;
                const pm::matrix3x4& P = src.boneToPose[p];
                const Vector3 d = pm::VectorRotate(frame[i].pos, P);
                frame[i].pos = pm::VectorIRotate(dir(d, scale), P);
            }
}

const char* SelectorName(const EditSkeletonOperation& op) {
    switch (op.kind) {
    case SkeletonOperation::SelectBone: return "$selectbone";
    case SkeletonOperation::SelectBoneTree: return "$selectbonetree";
    case SkeletonOperation::SelectBoneSubstring: return "$selectbonesubstring";
    case SkeletonOperation::SelectUnskinned: return "$selectunskinnedbones";
    case SkeletonOperation::SelectBox: return "select box";
    case SkeletonOperation::SelectSphere: return "select sphere";
    default: return nullptr;
    }
}

// A Meshes band edit step whose bones this mesh lacks, or a bone it would create that the mesh already has.
bool TargetMissing(const Source& src, const EditSkeletonOperation& op) {
    const auto missing = [&](const std::string& name) { return FindBone(src, name) < 0; };
    // A merge runs on whichever listed bones the mesh has; an empty list is left to fail.
    const bool noneListed = !op.targets.empty() && std::ranges::all_of(op.targets, missing);

    switch (op.kind) {
    case SkeletonOperation::MergeToBone:
        return missing(op.name) || noneListed;
    case SkeletonOperation::MergeToParent:
        return noneListed;
    case SkeletonOperation::SplitLinear:
        return missing(op.name) || std::ranges::any_of(op.targets, missing);
    case SkeletonOperation::MergeTo:
    case SkeletonOperation::ScaleBone:
        return FindBone(src, op.name) < 0;
    case SkeletonOperation::SplitLinearTo:
        return std::ranges::any_of(op.targets, missing);
    case SkeletonOperation::CreateBone:
        return FindBone(src, op.name) >= 0 || (!op.parent.empty() && FindBone(src, op.parent) < 0);
    default:
        return false;
    }
}

} // namespace

std::string EditSkeletonMissWarning(const EditSkeletonOperation& op) {
    if (const char* selector = SelectorName(op)) return std::string("$skeletonedit: ") + selector + ": no bones matched";

    switch (op.kind) {
    case SkeletonOperation::MergeTo:
        return "$skeletonedit: merge to: no edited mesh has bone \"" + op.name + "\"";
    case SkeletonOperation::ScaleBone:
        return "$skeletonedit: $scalebone: no edited mesh has bone \"" + op.name + "\"";
    case SkeletonOperation::SplitLinearTo:
        return "$skeletonedit: split linear to: no edited mesh has all of its target bones";
    case SkeletonOperation::MergeToBone:
        return "$skeletonedit: merge to bone (simple): no edited mesh has bone \"" + op.name + "\" and a listed bone";
    case SkeletonOperation::MergeToParent:
        return "$skeletonedit: merge to parent (simple): no edited mesh has a listed bone";
    case SkeletonOperation::SplitLinear:
        return "$skeletonedit: split linear (simple): no edited mesh has its source and target bones";
    case SkeletonOperation::CreateBone:
        return op.parent.empty() ? std::string()
                                 : "$skeletonedit: $createbone: no edited mesh has parent bone \"" + op.parent + "\"";
    default:
        return {};
    }
}

bool ApplyEditSkeleton(Source& src, const std::vector<EditSkeletonOperation>& operations,
                       std::string* err, int* errorLine, std::vector<char>* reached) {
    std::vector<char> selection(src.numbones, 0);
    if (reached) reached->resize(operations.size());

    for (std::size_t step = 0; step < operations.size(); ++step) {
        const EditSkeletonOperation& op = operations[step];
        auto fail = [&](const std::string& message) {
            *err = message;
            *errorLine = op.line;
            return false;
        };
        auto combine = [&](const std::vector<char>& matches) {
            for (int i = 0; i < src.numbones; ++i) {
                if (op.combine == SelectionCombine::Add) selection[i] = selection[i] || matches[i];
                else if (op.combine == SelectionCombine::Subtract) selection[i] = selection[i] && !matches[i];
                else selection[i] = selection[i] && matches[i];
            }
        };
        auto warnEmpty = [&](const std::vector<char>& matches, const char* selector) {
            const bool matchedAny = std::find(matches.begin(), matches.end(), 1) != matches.end();
            if (reached) {
                if (matchedAny) (*reached)[step] = 1;
                return;
            }
            if (op.ignoreSelectWarn || matchedAny)
                return;
            pulse::diag::Location at = pulse::diag::Current();
            at.line = op.line;
            pulse::diag::WarnAtf(at, "$skeletonedit: %s: no bones matched", selector);
        };

        if (reached) {
            // A bone this mesh already has counts as reached: the edit finds it in place.
            if (TargetMissing(src, op)) {
                if (op.kind == SkeletonOperation::CreateBone && FindBone(src, op.name) >= 0) (*reached)[step] = 1;
                continue;
            }
            if (!SelectorName(op)) (*reached)[step] = 1;
        }

        using Kind = SkeletonOperation;
        if (op.kind == Kind::InvertSelection) {
            for (char& s : selection) s = !s;
        } else if (op.kind == Kind::SelectBone || op.kind == Kind::SelectBoneTree) {
            std::vector<char> matches(src.numbones, 0);
            const int bone = FindBone(src, op.name);
            if (bone >= 0) {
                if (op.kind == Kind::SelectBoneTree) matches = SubtreeOf(src, bone);
                else matches[bone] = 1;
            }
            warnEmpty(matches, op.kind == Kind::SelectBoneTree ? "$selectbonetree" : "$selectbone");
            combine(matches);
        } else if (op.kind == Kind::SelectBoneSubstring) {
            std::vector<char> matches(src.numbones, 0);
            for (int i = 0; i < src.numbones; ++i)
                matches[i] = ContainsText(src.localBone[i].name, op.name);
            warnEmpty(matches, "$selectbonesubstring");
            combine(matches);
        } else if (op.kind == Kind::SelectUnskinned) {
            std::vector<char> needed = SkinnedBones(src);
            if (op.keepParents)
                for (int i = src.numbones - 1; i >= 0; --i)
                    if (needed[i] && src.localBone[i].parent >= 0)
                        needed[src.localBone[i].parent] = 1;

            std::vector<char> matches(src.numbones, 0);
            for (int i = 0; i < src.numbones; ++i)
                matches[i] = !needed[i];
            warnEmpty(matches, "$selectunskinnedbones");
            combine(matches);
        } else if (op.kind == Kind::SelectBox || op.kind == Kind::SelectSphere) {
            const bool sphere = op.kind == Kind::SelectSphere;
            const char* selector = sphere ? "select sphere" : "select box";
            if (!HasPose(src))
                return fail(std::string(selector) + ": the source has no bind pose");
            if (const char* problem = CheckSelectionVolume(op.volume, sphere))
                return fail(std::string(selector) + ": " + problem);

            std::vector<char> matches(src.numbones, 0);
            for (int i = 0; i < src.numbones; ++i)
                matches[i] = InsideSelectionVolume(op.volume, sphere, Translation(src.boneToPose[i]));
            warnEmpty(matches, selector);
            combine(matches);
        } else if (op.kind == Kind::RealignBone) {
            if (!HasPose(src))
                return fail("$realignbone: the source has no bind pose");
            for (int i = 0; i < src.numbones; ++i)
                if (selection[i])
                    RealignOne(src, i, op);
        } else if (op.kind == Kind::CollapseBone) {
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;
            if (std::find(selection.begin(), selection.end(), 0) == selection.end())
                return fail("$collapsebone: cannot collapse every bone");

            std::string failedBone;
            if (!RemoveBones(src, KeptBones(selection), &failedBone))
                return fail("$collapsebone: bone \"" + failedBone +
                            "\" is skinned and has no parent to take its weights");
            selection.assign(src.numbones, 0);
        } else if (op.kind == Kind::MergeTo) {
            const int target = FindBone(src, op.name);
            if (target < 0)
                return fail("merge to: no bone \"" + op.name + "\"");
            if (selection[target])
                return fail("merge to: bone \"" + op.name + "\" is selected, so it would be removed");
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;

            std::vector<int> weightTarget(src.numbones, -1);
            for (int i = 0; i < src.numbones; ++i)
                if (selection[i])
                    weightTarget[i] = target;
            // Cannot fail: every removed bone has a weight target.
            std::string failedBone;
            RemoveBones(src, KeptBones(selection), &failedBone, &weightTarget);
            selection.assign(src.numbones, 0);
        } else if (op.kind == Kind::SplitLinearTo) {
            if (!HasPose(src))
                return fail("split linear to: the source has no bind pose");
            if (!std::isfinite(op.smoothness) || op.smoothness < 0.0f || op.smoothness > 1.0f)
                return fail("split linear to: smoothness must be between 0 and 1");

            std::vector<int> targets;
            for (const std::string& name : op.targets) {
                const int bone = FindBone(src, name);
                if (bone < 0)
                    return fail("split linear to: no bone \"" + name + "\"");
                if (selection[bone])
                    return fail("split linear to: bone \"" + name + "\" is selected, so it would be removed");
                if (std::find(targets.begin(), targets.end(), bone) != targets.end())
                    return fail("split linear to: bone \"" + name + "\" is listed twice");
                targets.push_back(bone);
            }
            if (targets.size() < 2)
                return fail("split linear to: needs at least two target bones");
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;

            if (const size_t overflow = SplitWeights(src, selection, targets, op.smoothness))
                return fail("split linear to: " + std::to_string(overflow) + " vertices would pass " +
                            std::to_string(pulse::limits::kMaxSrcBoneWeights) + " bone influences");
            // Cannot fail: the removed bones hold no weights after the split.
            std::string failedBone;
            RemoveBones(src, KeptBones(selection), &failedBone);
            selection.assign(src.numbones, 0);
        } else if (const char* simple = SimpleName(op.kind)) {
            std::string problem;
            const bool applied =
                op.kind == Kind::SplitLinear
                    ? SplitSimple(src, op, selection, &problem)
                    : MergeSimple(src, op, reached != nullptr, selection, &problem);
            if (!applied)
                return fail(std::string(simple) + ": " + problem);
        } else if (op.kind == Kind::CreateBone) {
            if (!HasPose(src))
                return fail("$createbone: the source has no bind pose");
            if (FindBone(src, op.name) >= 0)
                return fail("$createbone: bone \"" + op.name + "\" already exists");

            int parent = -1;
            if (!op.parent.empty()) {
                parent = FindBone(src, op.parent);
                if (parent < 0)
                    return fail("$createbone: no parent bone \"" + op.parent + "\"");
            }

            pm::matrix3x4 local;
            pm::AngleMatrixDeg(op.angles, local);
            SetTranslation(local, op.origin);

            SrcBonePose pose;
            pm::MatrixAngles(local, pose.rot, pose.pos);

            LocalBone bone;
            bone.name = op.name;
            bone.parent = parent;
            src.localBone.push_back(bone);
            src.boneToPose.push_back(parent < 0 ? local : pm::ConcatTransforms(src.boneToPose[parent], local));
            ++src.numbones;
            for (SourceAnim& anim : src.anims)
                for (std::vector<SrcBonePose>& frame : anim.frames) {
                    frame.resize(src.numbones - 1);
                    frame.push_back(pose);
                }
            selection.push_back(op.selectNew ? 1 : 0);
        } else if (op.kind == Kind::ScaleBone) {
            if (!HasPose(src))
                return fail("$scalebone: the source has no bind pose");
            const int bone = FindBone(src, op.name);
            if (bone < 0)
                return fail("$scalebone: no bone \"" + op.name + "\"");
            ScaleOne(src, bone, op.scale, op.affectChildren);
        }
    }

    return true;
}

} // namespace pulse::source
