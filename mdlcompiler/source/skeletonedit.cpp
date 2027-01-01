// skeletonedit.cpp - $skeletonedit operations. See skeletonedit.h.

#include "strcompat.h"
#include "common/diagnostic.h"

#include "source/skeletonedit.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>

#include "math/math.h"
#include "pulselimits.h"
#include "source/rigbake.h"

namespace pulse::source {

namespace pm = pulse::math;

namespace {

int FindBone(const Source& src, const std::string& name) {
    for (int i = 0; i < src.numbones; ++i)
        if (_stricmp(src.localBone[i].name.c_str(), name.c_str()) == 0) return i;
    return -1;
}

std::string Lowered(std::string name) {
    std::transform(name.begin(), name.end(), name.begin(), ::tolower);
    return name;
}

bool ContainsText(std::string hay, std::string needle) {
    std::transform(hay.begin(), hay.end(), hay.begin(), ::tolower);
    std::transform(needle.begin(), needle.end(), needle.begin(), ::tolower);
    return hay.find(needle) != std::string::npos;
}

// Parents come before children, so one forward sweep marks the whole subtree.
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
    if (std::none_of(weightTo.begin(), weightTo.end(), [](int target) { return target < 0; }))
        return -1;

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

    // Renumbers in place when no influence is dropped or merged.
    auto renumber = [&](SrcBoneWeight& bw) {
        int moved[pulse::limits::kMaxSrcBoneWeights];
        for (int k = 0; k < bw.numbones; ++k) {
            const int b = bw.bone[k];
            moved[k] = b >= 0 && b < n ? newIndex[b] : -1;
            if (moved[k] < 0 || std::find(moved, moved + k, moved[k]) != moved + k)
                return false;
        }
        std::copy(moved, moved + bw.numbones, bw.bone);
        return true;
    };

    for (SrcVertex& v : src.vertex) {
        if (renumber(v.boneweight))
            continue;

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
                out.scale = frame[i].scale;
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

// Gives every bone the parent listed for it, keeping its world pose in each frame.
void ReparentBones(Source& src, const std::vector<int>& parents) {
    const int n = src.numbones;

    std::vector<pm::matrix3x4> global(n);
    for (SourceAnim& anim : src.anims)
        for (std::vector<SrcBonePose>& frame : anim.frames) {
            frame.resize(n);

            for (int i = 0; i < n; ++i) {
                const pm::matrix3x4 m = LocalMatrix(frame[i]);
                const int p = src.localBone[i].parent;
                global[i] = p < 0 ? m : pm::ConcatTransforms(global[p], m);
            }

            for (int i = 0; i < n; ++i) {
                if (src.localBone[i].parent == parents[i])
                    continue;
                const pm::matrix3x4 local = pm::ConcatTransforms(pm::MatrixInvert(global[parents[i]]), global[i]);
                pm::MatrixAngles(local, frame[i].rot, frame[i].pos);
            }
        }

    for (int i = 0; i < n; ++i)
        src.localBone[i].parent = parents[i];
}

std::vector<int> ParentsOf(const Source& src) {
    std::vector<int> parents(src.numbones);
    for (int i = 0; i < src.numbones; ++i)
        parents[i] = src.localBone[i].parent;
    return parents;
}

// The present bone order, except that a parent listed after its child moves up in front of it.
std::vector<int> ParentsFirstOrder(const Source& src) {
    std::vector<int> order;
    std::vector<char> placed(src.numbones, 0);

    std::function<void(int)> place = [&](int bone) {
        if (bone < 0 || placed[bone])
            return;
        placed[bone] = 1;
        place(src.localBone[bone].parent);
        order.push_back(bone);
    };
    for (int i = 0; i < src.numbones; ++i)
        place(i);
    return order;
}

// Moves bone order[i] to index i. Returns the old -> new index map.
std::vector<int> ReorderBones(Source& src, const std::vector<int>& order) {
    const int n = src.numbones;

    std::vector<int> remap(n, -1);
    for (int i = 0; i < n; ++i)
        remap[order[i]] = i;

    std::vector<LocalBone> bones(n);
    for (int i = 0; i < n; ++i) {
        bones[i] = src.localBone[order[i]];
        if (bones[i].parent >= 0)
            bones[i].parent = remap[bones[i].parent];
    }
    src.localBone.swap(bones);

    if (HasPose(src)) {
        std::vector<pm::matrix3x4> pose(n);
        for (int i = 0; i < n; ++i)
            pose[i] = src.boneToPose[order[i]];
        src.boneToPose.swap(pose);
    }

    std::vector<SrcBonePose> rebuilt(n);
    for (SourceAnim& anim : src.anims)
        for (std::vector<SrcBonePose>& frame : anim.frames) {
            frame.resize(n);
            for (int i = 0; i < n; ++i)
                rebuilt[i] = frame[order[i]];
            frame = rebuilt;
        }

    MoveWeights(src, remap);
    return remap;
}

// Puts every parent in front of its children again; `selection` follows its bones.
void ParentsFirst(Source& src, std::vector<char>& selection) {
    const std::vector<int> remap = ReorderBones(src, ParentsFirstOrder(src));
    std::vector<char> reordered(src.numbones, 0);
    for (int i = 0; i < src.numbones; ++i)
        reordered[remap[i]] = selection[i];
    selection.swap(reordered);
}

// Rigs the vertices of the selected bones to `settings.targets`, hangs the bones left below them from there, then
// removes the selected ones.
void BakeToRig(Source& src, std::vector<char> selection, const RigBakeSettings& settings) {
    std::vector<pm::matrix3x4> pose = src.boneToPose;
    std::vector<char> moved(src.numbones, 0);
    std::vector<int> parents = ParentsOf(src);
    for (const RemainingBone& bone : BakeRigWeights(src, selection, settings)) {
        SetTranslation(pose[bone.bone], bone.origin);
        moved[bone.bone] = settings.moveRemaining;
        parents[bone.bone] = bone.parent;
    }

    RebindBones(src, pose, moved);
    ReparentBones(src, parents);
    ParentsFirst(src, selection);

    // Cannot fail: the removed bones hold no weights after the bake.
    std::string failedBone;
    RemoveBones(src, KeptBones(selection), &failedBone);
}

// The bones `op` names as targets. Empty with *error set when one cannot be used.
std::vector<int> TargetBones(const Source& src, const EditSkeletonOperation& op, const std::vector<char>& selection,
                             const std::string& step, std::string* error) {
    std::vector<int> targets;
    for (const std::string& name : op.targets) {
        const int bone = FindBone(src, name);
        if (bone < 0)
            *error = step + ": no bone \"" + name + "\"";
        else if (selection[bone])
            *error = step + ": bone \"" + name + "\" is selected, so it would be removed";
        else if (std::find(targets.begin(), targets.end(), bone) != targets.end())
            *error = step + ": bone \"" + name + "\" is listed twice";
        if (!error->empty())
            return {};
        targets.push_back(bone);
    }
    return targets;
}

// The global pose a manual realign gives a bone.
pm::matrix3x4 RealignedPose(const pm::matrix3x4& base, const EditSkeletonOperation& op) {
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
    return next;
}

// The rigid move of a bone, and of its subtree with affectChildren.
struct RealignMove {
    std::vector<char> inSet;
    std::vector<pm::matrix3x4> pose;
    pm::matrix3x4 carry;
};

RealignMove PlanRealign(const Source& src, int bone, const EditSkeletonOperation& op) {
    const pm::matrix3x4 base = src.boneToPose[bone];
    RealignMove move;
    move.pose = src.boneToPose;
    move.pose[bone] = RealignedPose(base, op);
    move.carry = pm::ConcatTransforms(move.pose[bone], pm::MatrixInvert(base));

    move.inSet = op.affectChildren ? SubtreeOf(src, bone) : std::vector<char>(src.numbones, 0);
    move.inSet[bone] = 1;
    for (int i = bone + 1; i < src.numbones; ++i)
        if (move.inSet[i])
            move.pose[i] = pm::ConcatTransforms(move.carry, src.boneToPose[i]);
    return move;
}

void CarryVertices(Source& src, const RealignMove& move) {
    VertexMap f;
    f.point = [&](const Vector3& v) { return pm::VectorTransform(v, move.carry); };
    f.normal = f.tangent = f.deltaPos = f.deltaNormal =
        [&](const Vector3& v) { return pm::VectorRotate(v, move.carry); };
    DeformBySet(src, move.inSet, f);
}

void RealignOne(Source& src, int bone, const EditSkeletonOperation& op) {
    const RealignMove move = PlanRealign(src, bone, op);
    RebindBones(src, move.pose, move.inSet);
    if (op.affectMeshes)
        CarryVertices(src, move);
}

// The vertices of realigns that wait for the finished skeleton move now, as the bones will later.
void CarryWaitingVertices(Source& src, const std::vector<char>& waiting, const EditSkeletonOperation& op) {
    if (src.vertex.empty())
        return;

    const std::vector<pm::matrix3x4> rest = src.boneToPose;
    for (int i = 0; i < src.numbones; ++i) {
        if (!waiting[i])
            continue;
        const RealignMove move = PlanRealign(src, i, op);
        CarryVertices(src, move);
        src.boneToPose = move.pose;
    }
    src.boneToPose = rest;
}

int OnlyChild(const Source& src, int bone) {
    int child = -1;
    for (int i = 0; i < src.numbones; ++i) {
        if (src.localBone[i].parent != bone)
            continue;
        if (child >= 0)
            return -1;
        child = i;
    }
    return child;
}

// Aims the selected bones at their only child and returns the names of those without exactly one.
std::vector<std::string> AutoRealign(Source& src, const std::vector<char>& selection) {
    std::vector<pm::matrix3x4> pose = src.boneToPose;
    std::vector<char> turned(src.numbones, 0);
    std::vector<std::string> skipped;
    for (int i = 0; i < src.numbones; ++i) {
        if (!selection[i])
            continue;

        const int child = OnlyChild(src, i);
        const bool aims = child >= 0 && AimsAtChild(pose[i], Translation(pose[child]));
        if (child < 0 || (!aims && !TurnToChild(pose[i], Translation(pose[child])))) {
            pose[i] = src.boneToPose[i];
            skipped.push_back(src.localBone[i].name);
            continue;
        }
        turned[i] = 1;
    }
    RebindBones(src, pose, turned);
    return skipped;
}

// Reports what a realign step picked, and splits off the bones that wait for the finished skeleton.
std::vector<char> WaitingBones(const Source& src, const std::vector<char>& selection, const EditSkeletonOperation& op,
                               std::size_t step, EverySourceEdit& everySource) {
    const bool waits = op.autoRealign || op.ignoreAnimation;
    std::vector<char> waiting(src.numbones, 0);
    RealignStep& report = everySource.realigns.emplace_back();
    report.operation = step;

    for (int i = 0; i < src.numbones; ++i) {
        std::string key = Lowered(src.localBone[i].name);
        waiting[i] = selection[i] && (waits || everySource.waiting.count(key) != 0);
        if (waiting[i])
            everySource.waiting.insert(std::move(key));
        report.bones.push_back({src.localBone[i].name, selection[i] != 0, waiting[i] != 0});
    }
    return waiting;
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
    switch (op.kind) {
    case SkeletonOperation::MergeTo:
    case SkeletonOperation::ScaleBone:
    case SkeletonOperation::SetParent:
        return FindBone(src, op.name) < 0;
    case SkeletonOperation::SplitLinearTo:
    case SkeletonOperation::BakeToRig:
        return std::ranges::any_of(op.targets, missing);
    case SkeletonOperation::CreateBone:
        return FindBone(src, op.name) >= 0 || (!op.parent.empty() && FindBone(src, op.parent) < 0);
    default:
        return false;
    }
}

float Dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vector3 Cross(const Vector3& a, const Vector3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vector3 Axis(const pm::matrix3x4& m, int column) { return {m.m[0][column], m.m[1][column], m.m[2][column]}; }

void SetAxis(pm::matrix3x4& m, int column, const Vector3& v) {
    m.m[0][column] = v.x;
    m.m[1][column] = v.y;
    m.m[2][column] = v.z;
}

} // namespace

void DefinedBones::AddSource(const Source& source, bool mesh) {
    if (definitions_.empty() || !HasPose(source))
        return;

    for (int i = 0; i < source.numbones; ++i) {
        const std::string name = Lowered(source.localBone[i].name);
        if (mesh)
            meshBones_.insert(name);

        const auto [bone, isNew] = sourceBones_.try_emplace(name);
        if (!isNew)
            continue;

        const int parent = source.localBone[i].parent;
        bone->second.local = source.boneToPose[i];
        if (parent < 0)
            continue;
        bone->second.parent = source.localBone[parent].name;
        bone->second.local = pm::ConcatTransforms(pm::MatrixInvert(source.boneToPose[parent]), source.boneToPose[i]);
    }
}

std::set<std::string> DefinedBones::OwnPoses() const {
    std::set<std::string> names;
    for (const DefinedBone& bone : definitions_) {
        std::string name = Lowered(bone.name);
        if (!bone.unlocked || !meshBones_.count(name))
            names.insert(std::move(name));
    }
    return names;
}

Source DefinedBones::Skeleton() const {
    Source skeleton;
    std::set<std::string> visited; // definitions can name each other as parents

    const std::function<int(const std::string&)> add = [&](const std::string& name) {
        const int known = FindBone(skeleton, name);
        const std::string key = Lowered(name);
        if (known >= 0 || name.empty() || !visited.insert(key).second)
            return known;

        SourceBone found;
        const auto defined = std::find_if(definitions_.begin(), definitions_.end(), [&](const DefinedBone& bone) {
            return Lowered(bone.name) == key;
        });
        if (defined != definitions_.end())
            found = {defined->parent, defined->local};
        else if (const auto bone = sourceBones_.find(key); bone != sourceBones_.end())
            found = bone->second;

        const int parent = add(found.parent);
        LocalBone bone;
        bone.name = name;
        bone.parent = parent;
        skeleton.localBone.push_back(std::move(bone));
        skeleton.boneToPose.push_back(
            parent < 0 ? found.local : pm::ConcatTransforms(skeleton.boneToPose[parent], found.local));
        return skeleton.numbones++;
    };
    for (const DefinedBone& bone : definitions_)
        add(bone.name);
    return skeleton;
}

void RealignPicks::Add(const RealignStep& step, Tier tier) {
    for (const RealignedBone& bone : step.bones) {
        const auto [found, isNew] = bones_.try_emplace(Lowered(bone.name), Pick{bone, tier});
        if (isNew)
            continue;

        Pick& pick = found->second;
        if (tier < pick.tier)
            pick = {bone, tier};
        else if (tier == pick.tier)
            pick.bone.selected = pick.bone.selected && bone.selected;
    }
}

std::vector<std::string> RealignPicks::Waiting() const {
    std::vector<std::string> names;
    for (const auto& [key, pick] : bones_)
        if (pick.bone.selected && pick.bone.waits)
            names.push_back(pick.bone.name);
    return names;
}

void RealignPicks::AddTurned(std::set<std::string>& names) const {
    for (const auto& [key, pick] : bones_)
        if (pick.bone.selected && !pick.bone.waits)
            names.insert(key);
}

bool AimsAtChild(const pm::matrix3x4& pose, const Vector3& child) {
    const Vector3 local = pm::VectorITransform(child, pose);
    const float length = sqrtf(local.x * local.x + local.y * local.y + local.z * local.z);
    return length - local.x <= 0.01;
}

bool TurnToChild(pm::matrix3x4& pose, const Vector3& child) {
    const Vector3 origin = Translation(pose);
    Vector3 forward{child.x - origin.x, child.y - origin.y, child.z - origin.z};
    pm::VectorNormalize(forward);

    // the new Z comes from the most perpendicular existing axis
    int nearest = 0;
    for (int axis = 1; axis < 3; ++axis)
        if (fabsf(Dot(forward, Axis(pose, axis))) < fabsf(Dot(forward, Axis(pose, nearest))))
            nearest = axis;
    Vector3 up = Cross(forward, Axis(pose, nearest));
    pm::VectorNormalize(up);
    const Vector3 left = Cross(up, forward);

    SetAxis(pose, 0, forward);
    SetAxis(pose, 1, left);
    SetAxis(pose, 2, up);

    // the new axes, and the matrix rows built from them, must each be mutually perpendicular
    const Vector3 axes[3] = {forward, left, up};
    float error = 0.0f;
    for (int a = 0; a < 3; ++a) {
        const int next = (a + 1) % 3;
        const auto& m = pose.m;
        error += fabsf(Dot(axes[a], axes[next]));
        error += fabsf(m[a][0] * m[next][0] + m[a][1] * m[next][1] + m[a][2] * m[next][2]);
    }
    return error <= 0.0001f;
}

std::string EditSkeletonMissWarning(const EditSkeletonOperation& op) {
    if (const char* selector = SelectorName(op)) return std::string("$skeletonedit: ") + selector + ": no bones matched";

    switch (op.kind) {
    case SkeletonOperation::MergeTo:
        return "$skeletonedit: merge to: no edited mesh has bone \"" + op.name + "\"";
    case SkeletonOperation::SetParent:
        return "$skeletonedit: set parent: no edited mesh has bone \"" + op.name + "\"";
    case SkeletonOperation::ScaleBone:
        return "$skeletonedit: $scalebone: no edited mesh has bone \"" + op.name + "\"";
    case SkeletonOperation::SplitLinearTo:
        return "$skeletonedit: split linear to: no edited mesh has all of its target bones";
    case SkeletonOperation::BakeToRig:
        return "$skeletonedit: bake to rig: no edited mesh has all of its target bones";
    case SkeletonOperation::CreateBone:
        return op.parent.empty() ? std::string()
                                 : "$skeletonedit: $createbone: no edited mesh has parent bone \"" + op.parent + "\"";
    case SkeletonOperation::RealignBone:
        return op.autoRealign ? "$skeletonedit: auto realign: no selected bone has exactly one child" : std::string();
    default:
        return {};
    }
}

void ScaleEdit(EditSkeletonOperation& op, float scale) {
    switch (op.kind) {
    case SkeletonOperation::SelectBox:
    case SkeletonOperation::SelectSphere:
        ScaleVolume(op.volume, scale);
        break;
    case SkeletonOperation::RealignBone:
    case SkeletonOperation::CreateBone:
        op.origin = {op.origin.x * scale, op.origin.y * scale, op.origin.z * scale};
        break;
    default:
        break;
    }
}

bool ApplyEditSkeleton(Source& src, const std::vector<EditSkeletonOperation>& operations,
                       std::string* err, int* errorLine, std::vector<char>* reached, EverySourceEdit* everySource) {
    std::vector<char> selection(src.numbones, 0);
    if (reached) reached->resize(operations.size());
    if (everySource) everySource->realigns.clear();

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
                // A skipped merge still ends its selection, so a later merge cannot take those bones.
                if (op.kind == SkeletonOperation::MergeTo) selection.assign(src.numbones, 0);
                continue;
            }
            // An auto realign on one of many meshes is reached once it turns a bone.
            const bool aims = op.kind == SkeletonOperation::RealignBone && op.autoRealign && !everySource;
            if (!SelectorName(op) && !aims) (*reached)[step] = 1;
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

            if (op.autoRealign && !everySource) {
                const std::vector<std::string> skipped = AutoRealign(src, selection);
                if (reached) {
                    const auto picked = std::count(selection.begin(), selection.end(), 1);
                    if (picked > static_cast<std::ptrdiff_t>(skipped.size())) (*reached)[step] = 1;
                } else if (!op.ignoreSelectWarn) {
                    pulse::diag::Location at = pulse::diag::Current();
                    at.line = op.line;
                    for (const std::string& name : skipped)
                        pulse::diag::WarnAtf(at, "$skeletonedit: auto realign: bone \"%s\" does not have exactly one child",
                                             name.c_str());
                }
                continue;
            }

            std::vector<char> now = selection;
            if (everySource) {
                const std::vector<char> waiting = WaitingBones(src, selection, op, step, *everySource);
                for (int i = 0; i < src.numbones; ++i)
                    if (waiting[i]) now[i] = 0;
                if (op.affectMeshes && !op.autoRealign)
                    CarryWaitingVertices(src, waiting, op);
            }
            for (int i = 0; i < src.numbones; ++i)
                if (now[i])
                    RealignOne(src, i, op);
        } else if (op.kind == Kind::CollapseBone || op.kind == Kind::MergeToParent) {
            const bool merge = op.kind == Kind::MergeToParent;
            const std::string name = merge ? "merge to parent" : "$collapsebone";
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;
            if (std::find(selection.begin(), selection.end(), 0) == selection.end())
                return fail(name + (merge ? ": cannot merge every bone" : ": cannot collapse every bone"));

            std::string failedBone;
            if (!RemoveBones(src, KeptBones(selection), &failedBone))
                return fail(name + ": bone \"" + failedBone +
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

            if (op.centerize && !HasPose(src))
                return fail("merge to: the source has no bind pose");

            std::vector<int> merged;
            std::vector<int> weightTarget(src.numbones, -1);
            for (int i = 0; i < src.numbones; ++i) {
                if (!selection[i])
                    continue;
                merged.push_back(i);
                weightTarget[i] = target;
            }
            if (op.centerize)
                CenterizeBone(src, target, merged);

            // Cannot fail: every removed bone has a weight target.
            std::string failedBone;
            RemoveBones(src, KeptBones(selection), &failedBone, &weightTarget);
            selection.assign(src.numbones, 0);
        } else if (op.kind == Kind::SetParent) {
            const int parent = FindBone(src, op.name);
            if (parent < 0)
                return fail("set parent: no bone \"" + op.name + "\"");
            if (selection[parent])
                return fail("set parent: bone \"" + op.name + "\" is selected, so it cannot be the parent");
            for (int b = src.localBone[parent].parent; b >= 0; b = src.localBone[b].parent)
                if (selection[b])
                    return fail("set parent: bone \"" + op.name + "\" is under selected bone \"" +
                                src.localBone[b].name + "\"");
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;

            std::vector<int> parents = ParentsOf(src);
            for (int i = 0; i < src.numbones; ++i)
                if (selection[i]) parents[i] = parent;
            ReparentBones(src, parents);
            ParentsFirst(src, selection);
        } else if (op.kind == Kind::SplitLinearTo) {
            if (!HasPose(src))
                return fail("split linear to: the source has no bind pose");
            if (!std::isfinite(op.smoothness) || op.smoothness < 0.0f || op.smoothness > 1.0f)
                return fail("split linear to: smoothness must be between 0 and 1");

            std::string problem;
            const std::vector<int> targets = TargetBones(src, op, selection, "split linear to", &problem);
            if (!problem.empty())
                return fail(problem);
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
        } else if (op.kind == Kind::BakeToRig) {
            if (!HasPose(src))
                return fail("bake to rig: the source has no bind pose");
            if (!std::isfinite(op.smoothness) || op.smoothness < 0.0f || op.smoothness > 1.0f)
                return fail("bake to rig: smoothness must be between 0 and 1");
            if (!std::isfinite(op.reach) || op.reach < 0.0f)
                return fail("bake to rig: reach must be 0 or more");

            std::string problem;
            const std::vector<int> targets = TargetBones(src, op, selection, "bake to rig", &problem);
            if (!problem.empty())
                return fail(problem);
            if (targets.empty())
                return fail("bake to rig: needs at least one target bone");
            if (std::find(selection.begin(), selection.end(), 1) == selection.end())
                continue;

            BakeToRig(src, selection, {targets, op.smoothness, op.reach, op.moveRemaining});
            selection.assign(src.numbones, 0);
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
