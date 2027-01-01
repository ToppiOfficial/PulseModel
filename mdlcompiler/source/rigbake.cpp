// rigbake.cpp - the bake to rig step of a Skeleton Edit. See rigbake.h.

#include "source/rigbake.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "pulselimits.h"

namespace pulse::source {

namespace {

// A bone length below this share of its neighbor's says nothing about the direction of their joint.
constexpr float kShortBone = 0.2f;
// A remaining bone moves up by this share of its reach, which is where its blend is about one half.
constexpr float kPivotShare = 0.4f;

Vector3 Sub(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vector3 Add(const Vector3& a, const Vector3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vector3 Mul(const Vector3& v, float s) { return {v.x * s, v.y * s, v.z * s}; }
float Dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float Length(const Vector3& v) { return std::sqrt(Dot(v, v)); }

Vector3 Unit(const Vector3& v) {
    const float length = Length(v);
    return length > 0.0f ? Mul(v, 1.0f / length) : Vector3{};
}

float SmoothStep(float x) {
    x = std::clamp(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

Vector3 Origin(const Source& src, int bone) {
    const auto& m = src.boneToPose[bone].m;
    return {m[0][3], m[1][3], m[2][3]};
}

float SegmentDistanceSquared(const Vector3& point, const Vector3& a, const Vector3& b) {
    const Vector3 along = Sub(b, a);
    const float length2 = Dot(along, along);
    const float t = length2 > 0.0f ? std::clamp(Dot(Sub(point, a), along) / length2, 0.0f, 1.0f) : 0.0f;
    const Vector3 off = Sub(point, Add(a, Mul(along, t)));
    return Dot(off, off);
}

// Shares a point between the target bones. The targets form a tree, and a share walks that tree from the target its
// chain hangs from: at each joint it splits by which side of the joint the point is on, blended over the joint.
class RigField {
public:
    RigField(const Source& src, const std::vector<char>& selected, const RigBakeSettings& settings);

    int Size() const { return static_cast<int>(nodes_.size()); }
    int Bone(int node) const { return nodes_[node].bone; }

    // The nearest target at or above `bone`, or -1.
    int Home(const Source& src, int bone) const;
    // Adds `amount` to `shares`, one value per target, split for `point`.
    void Spread(int home, const Vector3& point, float amount, std::vector<float>& shares) const;
    // The target that carries most of `point`: the lowest one with more than half of it at or below itself.
    int Carrier(int home, const Vector3& point) const;

private:
    struct Node {
        int bone = -1;
        int parent = -1;
        int entry = -1; // the first bone on the way from the parent target to this one
        std::vector<int> children;
        std::vector<int> branch; // this target and every one below it
        Vector3 origin{}, tail{};

        // The joint to the parent target. Targets left out in between widen it by `span`.
        Vector3 joint{}, along{};
        float span = 0.0f, blend = 0.0f;
    };

    void PlaceTail(const Source& src, const std::vector<char>& selected, const std::vector<int>& sizes, float nearby,
                   Node& node);
    void PlaceJoint(const Source& src, Node& node);
    float Passes(const Node& node, const Vector3& point) const;
    std::vector<float> Split(const std::vector<int>& branches, const Vector3& point) const;
    void Walk(int node, int from, const Vector3& point, float amount, std::vector<float>& shares) const;

    std::vector<Node> nodes_;
    std::vector<int> nodeOf_; // per bone, its target or -1
    std::vector<int> roots_;
    float smoothness_;
};

RigField::RigField(const Source& src, const std::vector<char>& selected, const RigBakeSettings& settings)
    : nodeOf_(src.numbones, -1), smoothness_(settings.smoothness) {
    for (const int bone : settings.targets) {
        nodeOf_[bone] = static_cast<int>(nodes_.size());
        Node& node = nodes_.emplace_back();
        node.bone = bone;
        node.origin = Origin(src, bone);
    }

    for (Node& node : nodes_) {
        node.entry = node.bone;
        int above = src.localBone[node.bone].parent;
        while (above >= 0 && nodeOf_[above] < 0) {
            node.entry = above;
            above = src.localBone[above].parent;
        }
        if (above >= 0) node.parent = nodeOf_[above];
    }

    for (int i = 0; i < Size(); ++i) {
        if (nodes_[i].parent < 0) roots_.push_back(i);
        else nodes_[nodes_[i].parent].children.push_back(i);
        for (int at = i; at >= 0; at = nodes_[at].parent) nodes_[at].branch.push_back(i);
    }

    // Bones at and below each one that stay, which tells a spine from a helper bone.
    std::vector<int> sizes(src.numbones, 0);
    for (int i = src.numbones - 1; i >= 0; --i) {
        if (selected[i]) continue;
        ++sizes[i];
        if (const int parent = src.localBone[i].parent; parent >= 0) sizes[parent] += sizes[i];
    }

    float extent = 0.0f;
    for (int i = 1; i < src.numbones; ++i)
        extent = std::max(extent, Length(Sub(Origin(src, i), Origin(src, 0))));

    for (Node& node : nodes_) PlaceTail(src, selected, sizes, extent * 0.0001f, node);
    for (Node& node : nodes_)
        if (node.parent >= 0) PlaceJoint(src, node);
}

// A target points at the biggest branch below it: toward another target if there is one, else any bone that stays.
// Branches of a similar size count together, so a pelvis points between its legs.
void RigField::PlaceTail(const Source& src, const std::vector<char>& selected, const std::vector<int>& sizes,
                         float nearby, Node& node) {
    std::vector<int> below;
    for (const int child : node.children) below.push_back(nodes_[child].entry);
    if (below.empty())
        for (int i = 0; i < src.numbones; ++i)
            if (src.localBone[i].parent == node.bone && !selected[i]) below.push_back(i);

    int biggest = 0;
    for (const int bone : below) biggest = std::max(biggest, sizes[bone]);

    Vector3 sum{};
    int count = 0;
    for (const int bone : below) {
        if (2 * sizes[bone] < biggest || Length(Sub(Origin(src, bone), node.origin)) <= nearby) continue;
        sum = Add(sum, Origin(src, bone));
        ++count;
    }
    node.tail = count > 0 ? Mul(sum, 1.0f / static_cast<float>(count)) : node.origin;
}

void RigField::PlaceJoint(const Source& src, Node& node) {
    const Node& parent = nodes_[node.parent];
    node.joint = Origin(src, node.entry);

    const Vector3 above = Sub(node.joint, parent.origin);
    const Vector3 below = Sub(node.tail, node.origin);
    const float aboveLength = Length(above), belowLength = Length(below);
    float shorter = std::numeric_limits<float>::max();
    Vector3 along{};
    if (aboveLength > kShortBone * belowLength) {
        along = Add(along, Unit(above));
        shorter = std::min(shorter, aboveLength);
    }
    if (belowLength > kShortBone * aboveLength) {
        along = Add(along, Unit(below));
        shorter = std::min(shorter, belowLength);
    }
    if (shorter == std::numeric_limits<float>::max()) return;

    node.along = Unit(along);
    node.span = std::max(Dot(Sub(node.origin, node.joint), node.along), 0.0f);
    node.blend = 2.0f * smoothness_ * shorter;
}

int RigField::Home(const Source& src, int bone) const {
    while (bone >= 0 && nodeOf_[bone] < 0) bone = src.localBone[bone].parent;
    return bone >= 0 ? nodeOf_[bone] : -1;
}

// How much of a point lies past the joint of `node`, on its side.
float RigField::Passes(const Node& node, const Vector3& point) const {
    const float width = node.span + 2.0f * node.blend;
    const float past = Dot(Sub(point, node.joint), node.along);
    if (width <= 0.0f) return past > 0.0f ? 1.0f : 0.0f;
    return SmoothStep((past + node.blend) / width);
}

// Shares a point between branches by distance, such as the two thighs. Each pair blends across the middle between them.
std::vector<float> RigField::Split(const std::vector<int>& branches, const Vector3& point) const {
    std::vector<float> shares(branches.size(), 1.0f);
    if (branches.size() < 2) return shares;

    std::vector<float> distances;
    std::vector<Vector3> centers;
    for (const int branch : branches) {
        float nearest = std::numeric_limits<float>::max();
        for (const int node : nodes_[branch].branch)
            nearest = std::min(nearest, SegmentDistanceSquared(point, nodes_[node].origin, nodes_[node].tail));
        distances.push_back(nearest);
        centers.push_back(Mul(Add(nodes_[branch].origin, nodes_[branch].tail), 0.5f));
    }

    for (size_t i = 0; i < branches.size(); ++i)
        for (size_t j = i + 1; j < branches.size(); ++j) {
            const Vector3 apart = Sub(centers[i], centers[j]);
            const float scale = smoothness_ * Dot(apart, apart);
            const float difference = distances[i] - distances[j];
            float toJ = difference > 0.0f ? 1.0f : difference < 0.0f ? 0.0f : 0.5f;
            if (scale > 0.0f) toJ = std::clamp(0.5f + 0.5f * difference / scale, 0.0f, 1.0f);
            shares[i] = std::min(shares[i], 1.0f - toJ);
            shares[j] = std::min(shares[j], toJ);
        }

    float total = 0.0f;
    for (const float share : shares) total += share;
    for (float& share : shares) share = total > 0.0f ? share / total : 1.0f / static_cast<float>(shares.size());
    return shares;
}

// Leaves `amount` at `node`, less what goes on to its parent and its children. `from` is where it came from.
void RigField::Walk(int node, int from, const Vector3& point, float amount, std::vector<float>& shares) const {
    if (amount <= 0.0f) return;
    const Node& at = nodes_[node];

    if (at.parent >= 0 && at.parent != from) {
        const float stays = Passes(at, point);
        Walk(at.parent, node, point, amount * (1.0f - stays), shares);
        amount *= stays;
    }

    std::vector<int> onward;
    for (const int child : at.children)
        if (child != from) onward.push_back(child);

    const std::vector<float> split = Split(onward, point);
    float left = amount;
    for (size_t i = 0; i < onward.size(); ++i) {
        const float part = amount * split[i] * Passes(nodes_[onward[i]], point);
        Walk(onward[i], node, point, part, shares);
        left -= part;
    }
    shares[node] += std::max(left, 0.0f);
}

void RigField::Spread(int home, const Vector3& point, float amount, std::vector<float>& shares) const {
    const std::vector<float> split = Split(roots_, point);
    for (size_t i = 0; i < roots_.size(); ++i) {
        const std::vector<int>& branch = nodes_[roots_[i]].branch;
        const bool holdsHome = std::find(branch.begin(), branch.end(), home) != branch.end();
        Walk(holdsHome ? home : roots_[i], -1, point, amount * split[i], shares);
    }
}

int RigField::Carrier(int home, const Vector3& point) const {
    std::vector<float> shares(nodes_.size(), 0.0f);
    Spread(home, point, 1.0f, shares);

    const auto below = [&](int node) {
        float total = 0.0f;
        for (const int member : nodes_[node].branch) total += shares[member];
        return total;
    };
    const auto heaviest = [&](const std::vector<int>& branches) {
        return *std::max_element(branches.begin(), branches.end(), [&](int a, int b) { return below(a) < below(b); });
    };

    int carrier = heaviest(roots_);
    const float half = 0.5f * below(carrier);
    while (!nodes_[carrier].children.empty()) {
        const int next = heaviest(nodes_[carrier].children);
        if (below(next) <= half) break;
        carrier = next;
    }
    return carrier;
}

// The part of a removed bone's weight that a remaining bone below it takes over.
struct Pickup {
    int bone = -1;
    Vector3 start{}, up{};  // the lower end of the removed bone and the way along it from there
    float below = 0.0f;     // the distance from the remaining bone to `start`
    float reach = 0.0f;

    float At(const Vector3& point) const {
        return SmoothStep(1.0f - (below + Dot(Sub(point, start), up)) / reach);
    }
};

std::vector<RemainingBone> FindRemaining(const Source& src, const std::vector<char>& selected, const RigField& field,
                                         const RigBakeSettings& settings) {
    // A target is part of the body, and so is every bone above one.
    std::vector<char> body(src.numbones, 0);
    for (const int target : settings.targets)
        for (int bone = target; bone >= 0 && !body[bone]; bone = src.localBone[bone].parent) body[bone] = 1;

    std::vector<RemainingBone> remaining;
    for (int i = 0; i < src.numbones; ++i) {
        const int removed = src.localBone[i].parent;
        if (selected[i] || body[i] || removed < 0 || !selected[removed]) continue;

        RemainingBone& bone = remaining.emplace_back();
        bone.bone = i;
        bone.origin = Origin(src, i);
        if (settings.moveRemaining) {
            const float part = std::min(kPivotShare * settings.reach, 1.0f);
            bone.origin = Add(bone.origin, Mul(Sub(Origin(src, removed), bone.origin), part));
        }
        bone.parent = field.Bone(field.Carrier(field.Home(src, i), bone.origin));
    }
    return remaining;
}

// Whether any vertex of this source is weighted to each bone or to one below it.
std::vector<char> SkinnedBranches(const Source& src) {
    std::vector<char> skinned(src.numbones, 0);
    for (const SrcVertex& vertex : src.vertex)
        for (int k = 0; k < vertex.boneweight.numbones; ++k) {
            const int bone = vertex.boneweight.bone[k];
            if (bone >= 0 && bone < src.numbones && vertex.boneweight.weight[k] > 0.0f) skinned[bone] = 1;
        }

    for (int i = src.numbones - 1; i >= 0; --i)
        if (const int parent = src.localBone[i].parent; skinned[i] && parent >= 0) skinned[parent] = 1;
    return skinned;
}

// Per removed bone, the remaining bones that reach up to it. One without weights on this mesh takes none.
std::vector<std::vector<Pickup>> FindPickups(const Source& src, const std::vector<char>& selected,
                                             const std::vector<RemainingBone>& remaining, float reach) {
    std::vector<std::vector<Pickup>> pickups(src.numbones);
    const std::vector<char> skinned = SkinnedBranches(src);
    for (const RemainingBone& bone : remaining) {
        if (!skinned[bone.bone]) continue;

        int removed = src.localBone[bone.bone].parent;
        Vector3 start = Origin(src, bone.bone);
        const float length = reach * Length(Sub(Origin(src, removed), start));
        for (float below = 0.0f; removed >= 0 && selected[removed] && below < length;) {
            const Vector3 along = Sub(Origin(src, removed), start);
            pickups[removed].push_back({bone.bone, start, Unit(along), below, length});

            below += Length(along);
            start = Origin(src, removed);
            removed = src.localBone[removed].parent;
        }
    }
    return pickups;
}

// Writes `influences` back, the strongest ones when there are more than a vertex holds.
void StoreWeights(SrcBoneWeight& weight, std::vector<std::pair<int, float>>& influences) {
    const size_t limit = pulse::limits::kMaxSrcBoneWeights;
    float scale = 1.0f;
    if (influences.size() > limit) {
        std::stable_sort(influences.begin(), influences.end(),
                         [](const auto& a, const auto& b) { return a.second > b.second; });
        float total = 0.0f, kept = 0.0f;
        for (size_t i = 0; i < influences.size(); ++i) {
            total += influences[i].second;
            if (i < limit) kept += influences[i].second;
        }
        influences.resize(limit);
        scale = total / kept;
    }

    weight = {};
    for (const auto& [bone, share] : influences) {
        weight.bone[weight.numbones] = bone;
        weight.weight[weight.numbones++] = share * scale;
    }
}

} // namespace

std::vector<RemainingBone> BakeRigWeights(Source& src, const std::vector<char>& selected,
                                          const RigBakeSettings& settings) {
    const RigField field(src, selected, settings);
    const std::vector<RemainingBone> remaining = FindRemaining(src, selected, field, settings);
    if (src.vertex.empty()) return remaining;

    const std::vector<std::vector<Pickup>> pickups = FindPickups(src, selected, remaining, settings.reach);
    std::vector<int> homes(src.numbones, -1);
    for (int i = 0; i < src.numbones; ++i)
        if (selected[i]) homes[i] = field.Home(src, i);

    std::vector<std::pair<int, float>> influences;
    std::vector<float> shares(field.Size());
    const auto give = [&](int bone, float amount) {
        if (amount <= 0.0f) return;
        const auto found = std::find_if(influences.begin(), influences.end(),
                                        [&](const auto& influence) { return influence.first == bone; });
        if (found != influences.end()) found->second += amount;
        else influences.emplace_back(bone, amount);
    };

    for (SrcVertex& vertex : src.vertex) {
        const SrcBoneWeight& painted = vertex.boneweight;
        influences.clear();
        std::fill(shares.begin(), shares.end(), 0.0f);
        bool baked = false;

        for (int k = 0; k < painted.numbones; ++k) {
            const int bone = painted.bone[k];
            if (bone < 0 || bone >= src.numbones || !selected[bone]) {
                give(bone, painted.weight[k]);
                continue;
            }
            baked = true;

            float taken = 0.0f;
            for (const Pickup& pickup : pickups[bone]) taken += pickup.At(vertex.position);
            const float fit = taken > 1.0f ? 1.0f / taken : 1.0f;
            for (const Pickup& pickup : pickups[bone])
                give(pickup.bone, painted.weight[k] * pickup.At(vertex.position) * fit);

            const float rest = painted.weight[k] * std::max(1.0f - taken, 0.0f);
            if (rest > 0.0f) field.Spread(homes[bone], vertex.position, rest, shares);
        }
        if (!baked) continue;

        for (int i = 0; i < field.Size(); ++i) give(field.Bone(i), shares[i]);
        StoreWeights(vertex.boneweight, influences);
    }
    return remaining;
}

} // namespace pulse::source
