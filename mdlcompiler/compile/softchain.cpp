// softchain.cpp - Jigglebone Chain. See softchain.h.

#include "compile/softchain.h"

#include "compile/jigglechains.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <set>

#include "math/math.h"

namespace pulse::source {

namespace cm = pulse::compile;

namespace {

// Stiffness stays in the range every jigglebone has.
constexpr float kMaxStiffness = 1000.0f;
// More drag than this shakes a tip instead of slowing it when the game runs at 30 frames a second.
constexpr float kMaxDamping = 40.0f;
constexpr float kPi = 3.14159265f;
// What the settings stand for at 1: the swings a second of Pull, and the turn of Gravity in radians, added up over the
// bones as if nothing turned them back.
constexpr float kPullSwings = 3.0f, kGravityTurn = 5.0f;
// The length of a jigglebone without Stiffness, which divides it, and the least it divides by.
constexpr float kLooseLength = 12.0f, kLeastLoose = 1e-3f;
// The damping ratio of a chain without Spring, which floats back slowly, and with all of it, which hardly settles.
constexpr float kFloating = 2.0f, kEndless = 0.03f;
// How much firmer the bones of a longer chain are, so it swings back in about the same time, and how much of the
// wobble each one keeps. Both by the part of the chain the bone covers.
constexpr float kFirming = 0.25f, kWobbleKept = 0.7f;
// Slices a bone is weighed in, so a heavy region counts wherever it lies on the bone.
constexpr int kSlices = 8;
// The least a bone counts as covering, as a part of the average gap, so bones in one point still get a share.
constexpr float kLeastReach = 0.1f;
// The cosine of 45 degrees. An axis further than that from where it belongs points more to the side than along.
constexpr float kAxisCosine = 0.7071f;
// Axes that moved less than this count as the same.
constexpr float kSameAxis = 1e-4f;

std::string Lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return text;
}

std::string Label(const cm::SoftChain& chain) { return "Jigglebone Chain \"" + chain.root + "\""; }

Vector3 Add(const Vector3& a, const Vector3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vector3 Sub(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vector3 Scale(const Vector3& v, float by) { return {v.x * by, v.y * by, v.z * by}; }
float Dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vector3 Cross(const Vector3& a, const Vector3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float Length(const Vector3& v) { return std::sqrt(Dot(v, v)); }
float Distance(const Vector3& a, const Vector3& b) { return Length(Sub(a, b)); }
Vector3 Column(const matrix3x4& m, int column) { return {m.m[0][column], m.m[1][column], m.m[2][column]}; }

struct SkeletonBone {
    std::string name;
    std::string parent; // lowercase, empty for a root
    Vector3 origin;
    std::vector<std::string> children; // lowercase, in skeleton order
    bool used = false;                 // has weight on it or below it
};

using Skeleton = std::map<std::string, SkeletonBone>;

// The lowercase names of the bones a drawn mesh is weighted to.
std::set<std::string> WeightedBones(const std::vector<const Source*>& sources) {
    std::set<std::string> names;
    for (const Source* src : sources) {
        if (!src || !src->isActiveModel)
            continue;

        std::vector<char> weighted(src->localBone.size(), 0);
        for (const SrcVertex& vertex : src->vertex)
            for (int k = 0; k < vertex.boneweight.numbones; ++k) {
                const int bone = vertex.boneweight.bone[k];
                if (bone >= 0 && std::size_t(bone) < weighted.size() && vertex.boneweight.weight[k] > 0.0f)
                    weighted[std::size_t(bone)] = 1;
            }

        for (std::size_t i = 0; i < weighted.size(); ++i)
            if (weighted[i])
                names.insert(Lower(src->localBone[i].name));
    }
    return names;
}

Skeleton ReadSkeleton(const std::vector<const Source*>& sources,
                      const std::vector<std::pair<std::string, std::string>>& parents) {
    Skeleton bones;
    std::vector<std::string> order;
    for (const Source* src : sources) {
        if (!src || src->numbones == 0 || src->boneToPose.size() < std::size_t(src->numbones))
            continue;

        for (int i = 0; i < src->numbones; ++i) {
            const LocalBone& local = src->localBone[i];
            SkeletonBone bone;
            bone.name = local.name;
            bone.parent = local.parent >= 0 ? Lower(src->localBone[local.parent].name) : std::string();
            bone.origin = Column(src->boneToPose[i], 3);
            const std::string key = Lower(local.name);
            if (bones.emplace(key, std::move(bone)).second)
                order.push_back(key);
        }
    }

    // The first definition of a bone settles its parent. One that names a missing parent changes nothing.
    std::set<std::string> settled;
    for (const auto& [name, parent] : parents) {
        const auto bone = bones.find(Lower(name));
        if (!settled.insert(Lower(name)).second || bone == bones.end())
            continue;

        const std::string key = Lower(parent);
        if (key.empty() || bones.count(key))
            bone->second.parent = key;
    }
    for (const std::string& key : order) {
        const auto parent = bones.find(bones.at(key).parent);
        if (parent != bones.end())
            parent->second.children.push_back(key);
    }

    // A weighted bone needs every bone above it. The walk ends at one already marked, so a loop ends too.
    for (std::string key : WeightedBones(sources))
        for (auto bone = bones.find(key); bone != bones.end() && !bone->second.used; bone = bones.find(key)) {
            bone->second.used = true;
            key = bone->second.parent;
        }
    return bones;
}

float AverageGap(const std::vector<SoftChainBone>& bones, const std::vector<float>& gaps) {
    float total = 0.0f;
    int count = 0;
    for (std::size_t i = 0; i < bones.size(); ++i)
        if (bones[i].parent >= 0) {
            total += gaps[i];
            ++count;
        }
    return count > 0 ? total / float(count) : 1.0f;
}

// Sets how far down the chain every bone sits and how much of it the bone covers. `gaps` are the distances from the bone
// before, `ends` how far a last bone reaches where the skeleton says so.
void MeasureChain(std::vector<SoftChainBone>& bones, std::vector<float> gaps, const std::vector<float>& ends) {
    // Bones that all sit in one point count as evenly spaced.
    const bool flat = std::all_of(gaps.begin(), gaps.end(), [](float gap) { return gap <= 0.0f; });
    for (std::size_t i = 0; flat && i < gaps.size(); ++i)
        gaps[i] = bones[i].parent >= 0 ? 1.0f : 0.0f;

    const std::size_t n = bones.size();
    std::vector<float> covered(n, 0.0f);
    std::vector<int> children(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        const int parent = bones[i].parent;
        bones[i].along = parent >= 0 ? bones[std::size_t(parent)].along + gaps[i] : 0.0f;
        if (parent < 0)
            continue;
        covered[std::size_t(parent)] += gaps[i];
        ++children[std::size_t(parent)];
    }

    const float average = AverageGap(bones, gaps);
    for (std::size_t i = 0; i < n; ++i) {
        const float own = children[i] > 0 ? covered[i] / float(children[i]) : ends[i] > 0.0f ? ends[i] : average;
        bones[i].reach = std::max(own, average * kLeastReach);
    }

    // The longest way from every bone to where the chain ends below it.
    std::vector<float> below(n, 0.0f);
    for (std::size_t i = n; i-- > 0;) {
        if (children[i] == 0)
            below[i] = bones[i].reach;
        if (const int parent = bones[i].parent; parent >= 0)
            below[std::size_t(parent)] = std::max(below[std::size_t(parent)], gaps[i] + below[i]);
    }
    for (std::size_t i = 0; i < n; ++i) {
        const float whole = bones[i].along + below[i];
        bones[i].place = bones[i].along / whole;
        bones[i].part = bones[i].reach / whole;
    }
}

// Collects the bones of one chain, parents first, with the distance of each from its parent in `gaps`.
class ChainWalk {
public:
    ChainWalk(const Skeleton& skeleton, const std::set<std::string>& starts, const std::set<std::string>& taken)
        : skeleton_(skeleton), starts_(starts), taken_(taken) {}

    void AddBone(const std::string& key, int parent) {
        const SkeletonBone& bone = skeleton_.at(key);
        if (!bone.used || !seen_.insert(key).second)
            return;

        const int index = int(bones_.size());
        SoftChainBone entry;
        entry.name = bone.name;
        entry.parent = parent;
        entry.jiggles = !taken_.count(key);
        bones_.push_back(std::move(entry));
        gaps_.push_back(parent >= 0 ? Distance(bone.origin, skeleton_.at(bone.parent).origin) : 0.0f);
        ends_.push_back(0.0f);

        // A child outside the chain marks where the bone ends when no other child does.
        float outside = 0.0f;
        Vector3 end;
        int count = 0;
        bool last = true;
        for (const std::string& next : bone.children) {
            const SkeletonBone& child = skeleton_.at(next);
            if (child.used && !starts_.count(next)) {
                AddBone(next, index);
                last = false;
                continue;
            }
            outside += Distance(child.origin, bone.origin);
            end = Add(end, Sub(child.origin, bone.origin));
            ++count;
        }
        if (count > 0)
            ends_[std::size_t(index)] = outside / float(count);
        if (last)
            bones_[std::size_t(index)].end = end;
    }

    std::vector<SoftChainBone> Finish() {
        MeasureChain(bones_, std::move(gaps_), ends_);
        return std::move(bones_);
    }

private:
    const Skeleton& skeleton_;
    const std::set<std::string>& starts_;
    const std::set<std::string>& taken_;
    std::set<std::string> seen_;
    std::vector<SoftChainBone> bones_;
    std::vector<float> gaps_, ends_;
};

// Shares 1 out along every branch by `weight`: a bone takes its part of what is left for the heaviest branch below
// it, so each branch adds up to 1 on its own whatever the others weigh.
std::vector<float> ShareAlongBranches(const std::vector<SoftChainBone>& bones, const std::vector<float>& weight) {
    std::vector<float> branch = weight;
    for (std::size_t i = bones.size(); i-- > 0;)
        if (const int parent = bones[i].parent; parent >= 0) {
            const std::size_t p = std::size_t(parent);
            branch[p] = std::max(branch[p], weight[p] + branch[i]);
        }

    std::vector<float> share(bones.size(), 0.0f), left(bones.size(), 1.0f);
    for (std::size_t i = 0; i < bones.size(); ++i) {
        if (const int parent = bones[i].parent; parent >= 0)
            left[i] = left[std::size_t(parent)] - share[std::size_t(parent)];
        share[i] = left[i] * weight[i] / branch[i];
    }
    return share;
}

// How much harder each bone is to swing than on a chain of even mass: the moment of inertia of the bone and of
// everything after it, every branch included, against the same with a mass of 1 throughout.
std::vector<float> Loads(const cm::SoftChain& chain, const std::vector<SoftChainBone>& bones) {
    std::vector<float> heavy(bones.size(), 0.0f), even(bones.size(), 0.0f);
    for (std::size_t i = 0; i < bones.size(); ++i) {
        const SoftChainBone& bone = bones[i];
        for (int slice = 0; slice < kSlices; ++slice) {
            const float at = (float(slice) + 0.5f) / float(kSlices);
            const float mass = SoftChainMass(chain, bone.place + bone.part * at);
            for (int above = int(i); above >= 0; above = bones[std::size_t(above)].parent) {
                const float arm = bone.along + bone.reach * at - bones[std::size_t(above)].along;
                const float inertia = bone.reach * arm * arm;
                heavy[std::size_t(above)] += inertia * mass;
                even[std::size_t(above)] += inertia;
            }
        }
    }

    for (std::size_t i = 0; i < bones.size(); ++i)
        heavy[i] /= even[i];
    return heavy;
}

// How steeply a curve goes from one point to the next, 0 where the two share a place.
float Steepness(const cm::FalloffPoint& from, const cm::FalloffPoint& to) {
    const float length = to.place - from.place;
    return length > 0.0f ? (to.value - from.value) / length : 0.0f;
}

// The slope of a curve at one of its sorted points, on the side `after` or before it. A smooth point takes the weighted
// harmonic mean of both sides and lies flat at a peak, so the curve never goes past its points (Fritsch and Butland).
float SlopeAt(const std::vector<cm::FalloffPoint>& points, std::size_t i, bool after) {
    const std::size_t last = points.size() - 1;
    if (points[i].corner || last == 1)
        return after ? Steepness(points[i], points[i + 1]) : Steepness(points[i - 1], points[i]);

    // An end leans the way its neighbour does, no steeper than what keeps the curve between the points.
    if (i == 0 || i == last) {
        const std::size_t a = i == 0 ? 0 : last, b = i == 0 ? 1 : last - 1, c = i == 0 ? 2 : last - 2;
        const float near = Steepness(points[std::min(a, b)], points[std::max(a, b)]);
        const float far = Steepness(points[std::min(b, c)], points[std::max(b, c)]);
        const float h = std::fabs(points[b].place - points[a].place), g = std::fabs(points[c].place - points[b].place);
        if (points[b].corner || h + g <= 0.0f)
            return near;
        const float slope = ((2.0f * h + g) * near - h * far) / (h + g);
        return slope * near <= 0.0f ? 0.0f : std::fabs(slope) > 3.0f * std::fabs(near) ? 3.0f * near : slope;
    }

    const float before = Steepness(points[i - 1], points[i]), next = Steepness(points[i], points[i + 1]);
    if (before * next <= 0.0f)
        return 0.0f;
    const float h = points[i].place - points[i - 1].place, g = points[i + 1].place - points[i].place;
    const float weightBefore = 2.0f * g + h, weightNext = g + 2.0f * h;
    return (weightBefore + weightNext) / (weightBefore / before + weightNext / next);
}

// Squared, so the wobble a chain starts to show below a ratio of 1 fills most of the range of Spring.
float DampingRatio(float spring) {
    const float calm = 1.0f - spring;
    return kFloating * calm * calm + kEndless * spring;
}

// The way every bone of the layout points down the chain, of length 1; nothing for a bone without one.
std::vector<std::optional<Vector3>> ChainDirections(const std::vector<SoftChainBone>& bones,
                                                    const std::vector<std::optional<matrix3x4>>& frames) {
    // Every bone after this one, so a fork points between its branches.
    std::vector<Vector3> after(bones.size());
    std::vector<char> last(bones.size(), 1);
    for (std::size_t i = 0; i < bones.size(); ++i) {
        const int parent = bones[i].parent;
        if (parent < 0 || !frames[i] || !frames[std::size_t(parent)])
            continue;

        const std::size_t p = std::size_t(parent);
        after[p] = Add(after[p], Sub(Column(*frames[i], 3), Column(*frames[p], 3)));
        last[p] = 0;
    }

    std::vector<std::optional<Vector3>> directions(bones.size());
    for (std::size_t i = 0; i < bones.size(); ++i) {
        if (!frames[i])
            continue;

        Vector3 way = last[i] ? bones[i].end : after[i];
        const int parent = bones[i].parent;
        if (last[i] && Length(way) <= 0.0f && parent >= 0 && frames[std::size_t(parent)])
            way = Sub(Column(*frames[i], 3), Column(*frames[std::size_t(parent)], 3));
        if (const float length = Length(way); length > 0.0f)
            directions[i] = Scale(way, 1.0f / length);
    }
    return directions;
}

// The rest frame of every bone, by lowercase name, as the first source that has it defines it.
std::map<std::string, matrix3x4> RestFrames(const std::vector<const Source*>& sources) {
    std::map<std::string, matrix3x4> frames;
    for (const Source* src : sources)
        for (int i = 0; src && i < src->numbones && std::size_t(i) < src->boneToPose.size(); ++i)
            frames.emplace(Lower(src->localBone[i].name), src->boneToPose[i]);
    return frames;
}

} // namespace

SoftChainPlan PlanSoftChains(const std::vector<const Source*>& sources,
                             const std::vector<std::pair<std::string, std::string>>& parents,
                             const std::vector<cm::SoftChain>& chains, const std::vector<std::string>& taken) {
    SoftChainPlan plan;
    if (chains.empty())
        return plan;

    const Skeleton skeleton = ReadSkeleton(sources, parents);
    std::set<std::string> starts, own;
    for (const std::string& bone : taken)
        own.insert(Lower(bone));

    std::vector<char> repeated;
    for (const cm::SoftChain& chain : chains)
        repeated.push_back(!starts.insert(Lower(chain.root)).second);

    for (std::size_t i = 0; i < chains.size(); ++i) {
        const auto skip = [&](const std::string& why) { plan.warnings.push_back({i, Label(chains[i]) + ": " + why}); };
        const std::string key = Lower(chains[i].root);
        const auto root = skeleton.find(key);
        if (repeated[i]) {
            skip("another Jigglebone Chain starts at this bone, so this one is skipped");
            continue;
        }
        if (root == skeleton.end()) {
            skip("the bone is not in the model, so the chain is skipped");
            continue;
        }
        if (!root->second.used) {
            skip("no mesh is weighted to the bone or the bones below it, so the chain is skipped");
            continue;
        }

        ChainWalk walk(skeleton, starts, own);
        if (chains[i].rootMoves) {
            walk.AddBone(key, -1);
        } else {
            for (const std::string& child : root->second.children)
                if (!starts.count(child))
                    walk.AddBone(child, -1);
        }

        SoftChainLayout layout;
        layout.chain = i;
        layout.bones = walk.Finish();
        if (layout.bones.empty()) {
            skip("no mesh is weighted to the bones below the root, so nothing swings while the root is held still");
            continue;
        }
        plan.layouts.push_back(std::move(layout));
    }
    return plan;
}

float Falloff(cm::FalloffShape shape, float t) {
    if (t <= 0.0f)
        return 1.0f;
    if (t >= 1.0f)
        return 0.0f;

    const float left = 1.0f - t;
    switch (shape) {
    case cm::FalloffShape::Smooth: return 0.5f * (1.0f + std::cos(t * kPi));
    case cm::FalloffShape::Sphere: return std::sqrt(1.0f - t * t);
    case cm::FalloffShape::Root: return std::sqrt(left);
    case cm::FalloffShape::Sharp: return left * left;
    case cm::FalloffShape::Linear: return left;
    case cm::FalloffShape::Constant: break;
    }
    return 1.0f;
}

float CurveValue(std::vector<cm::FalloffPoint> points, float place) {
    std::stable_sort(points.begin(), points.end(),
                     [](const cm::FalloffPoint& a, const cm::FalloffPoint& b) { return a.place < b.place; });
    if (points.empty())
        return 1.0f;
    if (place <= points.front().place)
        return points.front().value;
    if (place >= points.back().place)
        return points.back().value;

    std::size_t next = 1;
    while (points[next].place <= place)
        ++next;
    const std::size_t from = next - 1;
    const float length = points[next].place - points[from].place;
    const float t = (place - points[from].place) / length;

    const float t2 = t * t, t3 = t2 * t;
    return (2.0f * t3 - 3.0f * t2 + 1.0f) * points[from].value + (t3 - 2.0f * t2 + t) * length * SlopeAt(points, from, true)
           + (3.0f * t2 - 2.0f * t3) * points[next].value + (t3 - t2) * length * SlopeAt(points, next, false);
}

float SoftChainHold(const cm::SoftChain& chain, float place) {
    return std::clamp(CurveValue(chain.limitCurve, place), 0.0f, 1.0f);
}

float SoftChainMass(const cm::SoftChain& chain, float place) {
    const float width = place < chain.massCenter ? chain.massRootWidth : chain.massTipWidth;
    const float away = width > 0.0f ? std::fabs(place - chain.massCenter) / width : 1.0f;
    return 1.0f + (chain.massAmount - 1.0f) * Falloff(chain.massShape, away);
}

std::vector<cm::JiggleBone> SoftChainJiggles(const cm::SoftChain& chain, const SoftChainLayout& layout) {
    const std::vector<SoftChainBone>& bones = layout.bones;
    const std::vector<float> load = Loads(chain, bones);
    std::vector<float> reach;
    for (const SoftChainBone& bone : bones)
        reach.push_back(bone.reach);
    const std::vector<float> share = ShareAlongBranches(bones, reach);
    const std::vector<float> even = ShareAlongBranches(bones, std::vector<float>(bones.size(), 1.0f));

    const float wanted = DampingRatio(chain.spring);
    const float length = kLooseLength / std::max(1.0f - chain.stiffness, kLeastLoose);
    const float droop = kGravityTurn * chain.gravity * std::fabs(chain.gravity);
    std::vector<cm::JiggleBone> out;
    for (std::size_t i = 0; i < bones.size(); ++i) {
        // Every bone passes its wobble on enlarged by 1 / (2 * ratio), so each keeps only its part of the wobble.
        const float part = share[i];
        const float ratio = wanted < 0.5f ? 0.5f * std::pow(2.0f * wanted, std::pow(part, kWobbleKept)) : wanted;

        // A heavy bone takes sqrt(load) times as long for the same swing.
        const float swing = 2.0f * kPi * kPullSwings * chain.pull / std::sqrt(load[i]);
        const float rate = std::min(swing * std::pow(part, -kFirming), std::sqrt(kMaxStiffness));

        cm::JiggleBone jiggle;
        jiggle.bonename = bones[i].name;
        jiggle.flags = cm::kJiggleIsFlexible | cm::kJiggleHasLengthConstraint;
        jiggle.yawStiffness = jiggle.pitchStiffness = rate * rate;
        jiggle.yawDamping = jiggle.pitchDamping = std::min(2.0f * ratio * rate, kMaxDamping);

        // A bone that covers more than the others of its branch turns more, so the chain bends in an even curve. The
        // weight grows with the spring that holds it, so Gravity droops as far at every Pull and Stiffness.
        jiggle.length = length * even[i] / part;
        jiggle.tipMass = rate * rate * jiggle.length * droop * part;
        out.push_back(std::move(jiggle));
    }

    for (std::size_t i = 0; chain.limitsAngle && i < bones.size(); ++i) {
        out[i].flags |= cm::kJiggleHasAngleConstraint;
        out[i].angleLimit = chain.angleLimit * share[i];
    }

    // Where a side limit lets go, the bones may turn toward a half turn for the whole chain, which holds nothing back.
    const auto side = [&](std::size_t i, float limit, float open) {
        const float hold = SoftChainHold(chain, bones[i].place);
        return (open + (limit - open) * hold) * share[i];
    };
    for (std::size_t i = 0; chain.limitsYaw && i < bones.size(); ++i) {
        out[i].flags |= cm::kJiggleHasYawConstraint;
        out[i].minYaw = side(i, chain.minYaw, -kPi);
        out[i].maxYaw = side(i, chain.maxYaw, kPi);
    }
    for (std::size_t i = 0; chain.limitsPitch && i < bones.size(); ++i) {
        out[i].flags |= cm::kJiggleHasPitchConstraint;
        out[i].minPitch = side(i, chain.minPitch, -kPi);
        out[i].maxPitch = side(i, chain.maxPitch, kPi);
    }
    return out;
}

std::vector<std::optional<matrix3x4>> AlignedSoftChain(const SoftChainLayout& layout, const BoneFrames& frameOf) {
    std::vector<std::optional<matrix3x4>> frames;
    for (const SoftChainBone& bone : layout.bones)
        frames.push_back(frameOf(bone.name));
    const auto directions = ChainDirections(layout.bones, frames);

    std::vector<std::optional<matrix3x4>> aligned(frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i) {
        if (!frames[i])
            continue;

        matrix3x4 frame = *frames[i];
        const int parent = layout.bones[i].parent;
        if (parent >= 0 && aligned[std::size_t(parent)])
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                    frame.m[row][column] = aligned[std::size_t(parent)]->m[row][column];
        aligned[i] = directions[i] ? AimAlong(frame, *directions[i]) : frame;
    }
    return aligned;
}

matrix3x4 AimAlong(const matrix3x4& frame, const Vector3& direction) {
    const Vector3 from = Column(frame, 2);
    const float cosine = Dot(from, direction);

    // A Z axis pointing straight back turns around X, as every way is as short.
    Vector3 axis = Cross(from, direction);
    const float sine = Length(axis);
    axis = sine > 1e-6f ? Scale(axis, 1.0f / sine) : Column(frame, 0);

    matrix3x4 turned = frame;
    for (int column = 0; column < 3; ++column) {
        const Vector3 v = Column(frame, column);
        const Vector3 along = Scale(axis, Dot(axis, v) * (1.0f - cosine));
        const Vector3 out = Add(Add(Scale(v, cosine), Scale(Cross(axis, v), sine)), along);
        turned.m[0][column] = out.x;
        turned.m[1][column] = out.y;
        turned.m[2][column] = out.z;
    }
    return turned;
}

std::map<std::string, matrix3x4> AlignedFrames(const std::vector<const Source*>& sources,
                                               const std::vector<cm::SoftChain>& chains,
                                               const std::vector<SoftChainLayout>& layouts) {
    std::map<std::string, matrix3x4> turned;
    const std::map<std::string, matrix3x4> frames = RestFrames(sources);
    const auto frameOf = [&](const std::string& bone) -> std::optional<matrix3x4> {
        const auto frame = frames.find(Lower(bone));
        if (frame == frames.end())
            return std::nullopt;
        return frame->second;
    };
    for (const SoftChainLayout& layout : layouts) {
        if (!chains[layout.chain].align)
            continue;

        const auto aligned = AlignedSoftChain(layout, frameOf);
        for (std::size_t i = 0; i < layout.bones.size(); ++i)
            if (layout.bones[i].jiggles && aligned[i])
                turned.emplace(Lower(layout.bones[i].name), *aligned[i]);
    }
    return turned;
}

std::vector<cm::JiggleChainScope> ScopesWithSoftChains(std::vector<cm::JiggleChainScope> scopes,
                                                       const std::vector<cm::SoftChain>& chains,
                                                       const std::vector<SoftChainLayout>& layouts) {
    for (const SoftChainLayout& layout : layouts) {
        const int optimizer = chains[layout.chain].optimizer;
        if (optimizer < 0)
            continue;

        for (const SoftChainBone& bone : layout.bones)
            if (bone.jiggles)
                scopes[std::size_t(optimizer)].bones.push_back(bone.name);
    }
    return scopes;
}

SoftChainLayout ReducedSoftChain(const SoftChainLayout& layout, const JiggleChainPlan& plan,
                                 const std::vector<const Source*>& sources) {
    const std::vector<SoftChainBone>& bones = layout.bones;
    if (std::none_of(bones.begin(), bones.end(), [&](const SoftChainBone& bone) { return plan.Removes(bone.name); }))
        return layout;

    const std::map<std::string, matrix3x4> frames = RestFrames(sources);
    const auto originOf = [&](const std::string& bone) {
        const auto frame = frames.find(Lower(bone));
        return frame == frames.end() ? Vector3{} : Column(frame->second, 3);
    };

    // Of every bone, the kept bone that stands for it: itself, or the last one before it.
    std::vector<int> keptOf;
    std::vector<Vector3> places;
    SoftChainLayout out;
    out.chain = layout.chain;
    for (const SoftChainBone& bone : bones) {
        const int before = bone.parent >= 0 ? keptOf[std::size_t(bone.parent)] : -1;
        if (plan.Removes(bone.name)) {
            keptOf.push_back(before);
            continue;
        }

        keptOf.push_back(int(out.bones.size()));
        SoftChainBone entry = bone;
        entry.parent = before;
        entry.end = {};
        out.bones.push_back(std::move(entry));
        const auto placed = plan.placed.find(Lower(bone.name));
        places.push_back(placed == plan.placed.end() ? originOf(bone.name) : placed->second);
    }

    std::vector<char> last(bones.size(), 1), lastKept(out.bones.size(), 1);
    for (const SoftChainBone& bone : bones)
        if (bone.parent >= 0)
            last[std::size_t(bone.parent)] = 0;
    std::vector<float> gaps, ends(out.bones.size(), 0.0f);
    for (std::size_t i = 0; i < out.bones.size(); ++i) {
        const int parent = out.bones[i].parent;
        gaps.push_back(parent >= 0 ? Distance(places[i], places[std::size_t(parent)]) : 0.0f);
        if (parent >= 0)
            lastKept[std::size_t(parent)] = 0;
    }

    // A last bone still ends where the chain did.
    for (std::size_t i = 0; i < bones.size(); ++i) {
        if (!last[i] || keptOf[i] < 0 || !lastKept[std::size_t(keptOf[i])])
            continue;

        const std::size_t kept = std::size_t(keptOf[i]);
        const Vector3 end = Sub(Add(originOf(bones[i].name), bones[i].end), places[kept]);
        out.bones[kept].end = Add(out.bones[kept].end, end);
        ends[kept] = Length(out.bones[kept].end);
    }
    MeasureChain(out.bones, std::move(gaps), ends);
    return out;
}

bool TurnsBone(const matrix3x4& frame, const matrix3x4& aligned) {
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            if (std::fabs(frame.m[row][column] - aligned.m[row][column]) > kSameAxis)
                return true;
    return false;
}

std::vector<std::string> SoftChainAxisWarnings(const cm::SoftChain& chain, const SoftChainLayout& layout,
                                               const BoneFrames& frameOf) {
    const auto aligned = AlignedSoftChain(layout, frameOf);
    std::vector<std::string> away, rolled;
    for (std::size_t i = 0; i < layout.bones.size(); ++i) {
        if (!layout.bones[i].jiggles || !aligned[i])
            continue;

        const matrix3x4 frame = *frameOf(layout.bones[i].name);
        if (Dot(Column(frame, 2), Column(*aligned[i], 2)) < kAxisCosine)
            away.push_back(layout.bones[i].name);
        else if (Dot(Column(frame, 0), Column(*aligned[i], 0)) < kAxisCosine)
            rolled.push_back(layout.bones[i].name);
    }

    const auto named = [](const std::vector<std::string>& bones) {
        const std::string first = "\"" + bones.front() + "\"";
        if (bones.size() == 1)
            return first + " does not ";
        const std::string others = std::to_string(bones.size() - 1);
        return first + " and " + others + (bones.size() == 2 ? " more bone do not " : " more bones do not ");
    };
    std::vector<std::string> warnings;
    if (!away.empty())
        warnings.push_back(Label(chain) + ": " + named(away) +
                           "point the Z axis down the chain, which a jigglebone swings around, so the chain moves "
                           "sideways; Align Chain turns them");
    if (!rolled.empty() && (chain.limitsYaw || chain.limitsPitch))
        warnings.push_back(Label(chain) + ": " + named(rolled) +
                           "have the roll of the bones before, so the yaw and pitch limits stop another side there; "
                           "Align Chain turns them");
    return warnings;
}

} // namespace pulse::source
