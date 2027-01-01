// jigglechains.cpp - Jigglebone Chain Optimize. See jigglechains.h.

#include "compile/jigglechains.h"

#include "compile/softchain.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <functional>
#include <numeric>
#include <set>
#include <thread>
#include <utility>

#include "math/math.h"

namespace pulse::source {

namespace pm = pulse::math;
namespace cm = pulse::compile;

namespace {

std::string Lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return text;
}

Vector3 Sub(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vector3 Add(const Vector3& a, const Vector3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vector3 Scale(const Vector3& v, float by) { return {v.x * by, v.y * by, v.z * by}; }
float Dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float Length(const Vector3& v) { return std::sqrt(Dot(v, v)); }
Vector3 Unit(const Vector3& v) { return Scale(v, 1.0f / (Length(v) + FLT_EPSILON)); }
Vector3 Cross(const Vector3& a, const Vector3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vector3 Column(const matrix3x4& m, int column) { return {m.m[0][column], m.m[1][column], m.m[2][column]}; }
Vector3 Origin(const matrix3x4& m) { return Column(m, 3); }

// The point `along` units down the line through `origins`, two or more, whose running distances are `arc`.
Vector3 PointAlong(const std::vector<Vector3>& origins, const std::vector<float>& arc, float along) {
    std::size_t i = 0;
    while (i + 2 < origins.size() && arc[i + 1] < along)
        ++i;

    const float span = arc[i + 1] - arc[i];
    const float t = span > 0.0f ? std::clamp((along - arc[i]) / span, 0.0f, 1.0f) : 0.0f;
    const Vector3& a = origins[i];
    const Vector3& b = origins[i + 1];
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

struct ReferenceBone {
    std::string name, parent; // parent lowercased
    matrix3x4 bind;
    std::size_t order = 0;
};

// Each bone as the first source that has it defines it, as BuildGlobalBonetable creates bones.
std::map<std::string, ReferenceBone> ReferenceSkeleton(const std::vector<const Source*>& sources) {
    std::map<std::string, ReferenceBone> bones;
    for (const Source* src : sources) {
        if (!src || src->numbones == 0 || src->boneToPose.size() < std::size_t(src->numbones))
            continue;

        for (int i = 0; i < src->numbones; ++i) {
            const LocalBone& bone = src->localBone[i];
            const std::string key = Lower(bone.name);
            if (bones.count(key))
                continue;

            ReferenceBone entry;
            entry.name = bone.name;
            entry.parent = bone.parent >= 0 ? Lower(src->localBone[bone.parent].name) : std::string();
            entry.bind = src->boneToPose[i];
            entry.order = bones.size();
            bones.emplace(key, std::move(entry));
        }
    }
    return bones;
}

// The chain bone whose name each kept bone takes: the root, then the bone nearest each place, leaving room for the
// ones after it. Of two as near, the one closer to the root, so mirrored chains pick the same.
std::vector<std::size_t> PickKept(const std::vector<float>& arc, const std::vector<float>& places) {
    const std::size_t n = arc.size(), count = places.size();
    const float tie = arc.back() * 1e-3f;
    std::vector<std::size_t> kept{0};
    for (std::size_t j = 1; j < count; ++j) {
        const std::size_t first = kept.back() + 1, last = n - (count - j);

        std::size_t best = first;
        for (std::size_t i = first; i <= last; ++i)
            if (std::fabs(arc[i] - places[j]) < std::fabs(arc[best] - places[j]) - tie)
                best = i;
        kept.push_back(best);
    }
    return kept;
}

// One jigglebone of a chain with its rest frame in model space.
struct ChainLink {
    matrix3x4 bind;
    cm::JiggleBone jiggle;
    int parent = -1; // index of an earlier link; -1 hangs from the bone above the chain
};

struct ChainRig {
    matrix3x4 parent; // rest frame of the bone the chain hangs from, in model space
    std::vector<ChainLink> links;
};

bool IsSpringy(const cm::JiggleBone& bone) {
    return (bone.flags & cm::kJiggleIsFlexible) && bone.length > 0.0f && bone.yawStiffness > 0.0f
        && bone.pitchStiffness > 0.0f;
}

// A chain bone and how much of its bend a kept bone takes over.
struct BendShare {
    const cm::JiggleBone* bone;
    float share;
};

float Total(const std::vector<BendShare>& group, const std::function<float(const cm::JiggleBone&)>& value) {
    float total = 0.0f;
    for (const BendShare& entry : group)
        total += entry.share * value(*entry.bone);
    return total;
}

bool AllHave(const std::vector<BendShare>& group, int flag) {
    return std::all_of(group.begin(), group.end(),
                       [flag](const BendShare& entry) { return (entry.bone->flags & flag) != 0; });
}

// A push bends a jigglebone by push / (stiffness * length), so those bends add up along a chain while stiffness
// alone does not. Damping, tip mass and length are averages, counted by how far each bone bends.
void CombineTipSprings(const std::vector<BendShare>& group, cm::JiggleBone& out) {
    if (!std::all_of(group.begin(), group.end(), [](const BendShare& entry) { return IsSpringy(*entry.bone); }))
        return;

    const auto yawBend = [](const cm::JiggleBone& bone) { return 1.0f / (bone.yawStiffness * bone.length); };
    const auto pitchBend = [](const cm::JiggleBone& bone) { return 1.0f / (bone.pitchStiffness * bone.length); };
    const float yaw = Total(group, yawBend);
    const float pitch = Total(group, pitchBend);
    const float length = Total(group, [&](const cm::JiggleBone& bone) { return bone.length * yawBend(bone); }) / yaw;

    // A bone that takes over little bend turns less through its length, not through a spring stiffer than any here.
    float stiffest = 0.0f;
    for (const BendShare& entry : group)
        stiffest = std::max(stiffest, entry.bone->yawStiffness);

    out.flags = (out.flags | cm::kJiggleIsFlexible) & ~cm::kJiggleIsRigid;
    out.yawStiffness = std::min(1.0f / (yaw * length), stiffest);
    out.length = 1.0f / (yaw * out.yawStiffness);
    out.pitchStiffness = 1.0f / (pitch * out.length);
    out.yawDamping = Total(group, [&](const cm::JiggleBone& bone) { return bone.yawDamping * yawBend(bone); }) / yaw;
    out.pitchDamping =
        Total(group, [&](const cm::JiggleBone& bone) { return bone.pitchDamping * pitchBend(bone); }) / pitch;
    out.tipMass = Total(group, [&](const cm::JiggleBone& bone) { return bone.tipMass * yawBend(bone); }) / yaw;
}

// The stretch of every bone that can change length adds up; with none, the kept bone keeps its length.
void CombineStretch(const std::vector<BendShare>& group, cm::JiggleBone& out) {
    if (AllHave(group, cm::kJiggleHasLengthConstraint)) {
        out.flags |= cm::kJiggleHasLengthConstraint;
        return;
    }

    std::vector<BendShare> stretchy;
    for (const BendShare& entry : group)
        if (!(entry.bone->flags & cm::kJiggleHasLengthConstraint))
            stretchy.push_back(entry);
    out.flags &= ~cm::kJiggleHasLengthConstraint;
    if (std::any_of(stretchy.begin(), stretchy.end(),
                    [](const BendShare& entry) { return entry.bone->alongStiffness <= 0.0f; }))
        return;

    const auto stretch = [](const cm::JiggleBone& bone) { return 1.0f / bone.alongStiffness; };
    const float total = Total(stretchy, stretch);
    out.alongStiffness = 1.0f / total;
    out.alongDamping =
        Total(stretchy, [&](const cm::JiggleBone& bone) { return bone.alongDamping * stretch(bone); }) / total;
}

// Limits add up like the bends they stop. One holds only when every bone it sums has it.
void CombineLimits(const std::vector<BendShare>& group, cm::JiggleBone& out) {
    const float shares = Total(group, [](const cm::JiggleBone&) { return 1.0f; });
    const auto sum = [&](float cm::JiggleBone::*member) {
        return std::clamp(Total(group, [&](const cm::JiggleBone& bone) { return bone.*member; }), -pm::kPiF, pm::kPiF);
    };
    const auto average = [&](float cm::JiggleBone::*member) {
        return Total(group, [&](const cm::JiggleBone& bone) { return bone.*member; }) / shares;
    };

    out.flags &= ~(cm::kJiggleHasAngleConstraint | cm::kJiggleHasYawConstraint | cm::kJiggleHasPitchConstraint);
    if (AllHave(group, cm::kJiggleHasAngleConstraint)) {
        out.flags |= cm::kJiggleHasAngleConstraint;
        out.angleLimit = sum(&cm::JiggleBone::angleLimit);
    }
    if (AllHave(group, cm::kJiggleHasYawConstraint)) {
        out.flags |= cm::kJiggleHasYawConstraint;
        out.minYaw = sum(&cm::JiggleBone::minYaw);
        out.maxYaw = sum(&cm::JiggleBone::maxYaw);
    }
    if (AllHave(group, cm::kJiggleHasPitchConstraint)) {
        out.flags |= cm::kJiggleHasPitchConstraint;
        out.minPitch = sum(&cm::JiggleBone::minPitch);
        out.maxPitch = sum(&cm::JiggleBone::maxPitch);
    }
    out.yawFriction = average(&cm::JiggleBone::yawFriction);
    out.yawBounce = average(&cm::JiggleBone::yawBounce);
    out.pitchFriction = average(&cm::JiggleBone::pitchFriction);
    out.pitchBounce = average(&cm::JiggleBone::pitchBounce);
}

// The values a kept bone starts the fit with. `own` is the authored jigglebone of the same name; what the group
// does not decide, such as its base spring and boing, stays as authored there.
cm::JiggleBone CombineGroup(const std::vector<BendShare>& group, const cm::JiggleBone& own) {
    cm::JiggleBone out = own;
    std::vector<BendShare> bending;
    for (const BendShare& entry : group)
        if (entry.bone->flags & (cm::kJiggleIsFlexible | cm::kJiggleIsRigid))
            bending.push_back(entry);
    if (bending.empty())
        return out;

    CombineTipSprings(bending, out);
    CombineStretch(bending, out);
    CombineLimits(bending, out);
    return out;
}

// How much of each chain bone's motion each kept bone carries: the three quadratic B-spline weights at the middle of
// the stretch the chain bone covers, from its `arc` to its `after`, with a kept bone centered on its own stretch. An
// even curve puts every point back where the full chain has it, and what one bone held rigidly stays rigid.
std::vector<std::vector<float>> ShareMotion(const std::vector<float>& arc, const std::vector<float>& after, float end,
                                            std::size_t kept) {
    std::vector<std::vector<float>> shares;
    for (std::size_t i = 0; i < arc.size(); ++i) {
        const float middle = (arc[i] + after[i]) * 0.5f / (end / float(kept));
        const std::size_t own = std::min(kept - 1, std::size_t(middle));
        const float t = std::min(middle - float(own), 1.0f);

        // The first and last kept bone also take the share of the neighbor they lack.
        const float previous = own > 0 ? (1.0f - t) * (1.0f - t) * 0.5f : 0.0f;
        const float next = own + 1 < kept ? t * t * 0.5f : 0.0f;
        std::vector<float> row(kept, 0.0f);
        if (own > 0) row[own - 1] = previous;
        if (own + 1 < kept) row[own + 1] = next;
        row[own] = 1.0f - previous - next;
        shares.push_back(std::move(row));
    }
    return shares;
}

constexpr float kFrame = 1.0f / 60.0f;

// The model's motions the fit compares both chains on, as world frames at 60 a second, each starting at rest.
// Every direction has its mirror, so mirrored chains get the same values.
using Motion = std::vector<matrix3x4>;

float Ease(float time, float from, float to) {
    const float t = std::clamp((time - from) / (to - from), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// The way gone at `time` by a speed that eases from 0 to 1 between `from` and `to`.
float EasedDistance(float time, float from, float to) {
    const float t = std::clamp((time - from) / (to - from), 0.0f, 1.0f);
    return (to - from) * (t * t * t - 0.5f * t * t * t * t) + std::max(time - to, 0.0f);
}

template <typename Place>
Motion RecordMotion(float seconds, Place place) {
    Motion frames;
    const int count = int(seconds / kFrame);
    for (int frame = 0; frame < count; ++frame)
        frames.push_back(place(float(frame) * kFrame));
    return frames;
}

// Runs and stops in four directions, turns, leans of the bone the chain hangs from, at `pivot`, and a jump with a
// crouch. Speeds are those of a Source player.
std::vector<Motion> FitMotions(const Vector3& pivot) {
    constexpr float kRunSpeed = 200.0f, kStepHeight = 1.5f, kStepTempo = 17.0f;
    constexpr float kTurn = 2.2f, kLean = 0.45f;
    constexpr float kJumpSpeed = 280.0f, kGravity = 800.0f, kCrouch = 16.0f;

    std::vector<Motion> motions;
    for (const auto& [x, y] : {std::pair{1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f}})
        motions.push_back(RecordMotion(2.4f, [x = x, y = y](float time) {
            const float way = kRunSpeed * (EasedDistance(time, 0.1f, 0.35f) - EasedDistance(time, 1.4f, 1.6f));
            const float running = Ease(time, 0.1f, 0.35f) - Ease(time, 1.4f, 1.6f);
            matrix3x4 out;
            pm::AngleMatrix({}, {x * way, y * way, running * kStepHeight * std::sin(kStepTempo * time)}, out);
            return out;
        }));

    for (const float side : {1.0f, -1.0f})
        motions.push_back(RecordMotion(2.4f, [side](float time) {
            matrix3x4 out;
            pm::AngleMatrix({0.0f, 0.0f, side * kTurn * (Ease(time, 0.1f, 0.5f) - Ease(time, 1.3f, 1.5f))}, out);
            return out;
        }));

    for (const auto& [roll, pitch] : {std::pair{1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f}})
        motions.push_back(RecordMotion(2.0f, [roll = roll, pitch = pitch, pivot](float time) {
            const float lean = kLean * (Ease(time, 0.1f, 0.4f) - Ease(time, 1.0f, 1.2f));
            matrix3x4 out;
            pm::AngleMatrix({roll * lean, pitch * lean, 0.0f}, out);
            const Vector3 shift = Sub(pivot, pm::VectorRotate(pivot, out));
            pm::AngleMatrix({roll * lean, pitch * lean, 0.0f}, shift, out);
            return out;
        }));

    motions.push_back(RecordMotion(2.4f, [](float time) {
        const float air = std::clamp(time - 0.1f, 0.0f, 2.0f * kJumpSpeed / kGravity);
        const float height = kJumpSpeed * air - 0.5f * kGravity * air * air;
        const float crouch = kCrouch * (Ease(time, 1.2f, 1.4f) - Ease(time, 1.8f, 2.0f));
        matrix3x4 out;
        pm::AngleMatrix({}, {0.0f, 0.0f, height - crouch}, out);
        return out;
    }));
    return motions;
}

struct TipState {
    Vector3 position, velocity;
};

// Puts the tip back on the edge of the range when its angle toward `side` leaves it, which also stops the tip.
void LimitSide(TipState& tip, const Vector3& origin, const Vector3& side, const Vector3& other, const Vector3& forward,
               float low, float high) {
    const Vector3 along = Sub(tip.position, origin);
    const float angle = std::atan2(Dot(side, along), Dot(forward, along));
    if (angle >= low && angle <= high)
        return;

    const float limit = angle < low ? low : high;
    const Vector3 edge = Add(Scale(side, std::sin(limit)), Scale(forward, std::cos(limit)));
    tip.position = Add(origin, Add(Scale(other, Dot(other, along)), Scale(edge, Dot(edge, along))));
    tip.velocity = {};
}

// One frame of the engine's jigglebone: its tip chases the goal frame's tip and the bone points at it. The base
// spring and boing are left out, since the fit does not change them.
matrix3x4 SwingBone(const cm::JiggleBone& bone, const matrix3x4& goal, TipState& tip) {
    if (!(bone.flags & (cm::kJiggleIsFlexible | cm::kJiggleIsRigid)))
        return goal;

    const Vector3 left = Column(goal, 0), up = Column(goal, 1), forward = Column(goal, 2), origin = Origin(goal);
    const Vector3 goalTip = Add(origin, Scale(forward, bone.length));

    Vector3 push{0.0f, 0.0f, -bone.tipMass};
    if (bone.flags & cm::kJiggleIsFlexible) {
        const Vector3 error = Sub(goalTip, tip.position);
        const auto spring = [&](const Vector3& axis, float stiffness, float damping) {
            push = Add(push, Scale(axis, stiffness * Dot(axis, error) - damping * Dot(axis, tip.velocity)));
        };
        spring(left, bone.yawStiffness, bone.yawDamping);
        spring(up, bone.pitchStiffness, bone.pitchDamping);
        if (!(bone.flags & cm::kJiggleHasLengthConstraint))
            spring(forward, bone.alongStiffness, bone.alongDamping);
    }
    tip.velocity = Add(tip.velocity, Scale(push, kFrame));
    tip.position = Add(tip.position, Scale(tip.velocity, kFrame));

    if (bone.flags & cm::kJiggleHasYawConstraint)
        LimitSide(tip, origin, left, up, forward, bone.minYaw, bone.maxYaw);
    if (bone.flags & cm::kJiggleHasPitchConstraint)
        LimitSide(tip, origin, up, left, forward, bone.minPitch, bone.maxPitch);

    Vector3 pointing = Unit(Sub(tip.position, origin));
    if (bone.flags & cm::kJiggleHasAngleConstraint) {
        const float cosine = Dot(pointing, forward);
        float angle = std::acos(std::clamp(cosine, -1.0f, 1.0f));
        if (cosine < 0.0f)
            angle = 2.0f * pm::kPiF - angle;
        if (angle > bone.angleLimit) {
            const Vector3 back = Unit(Sub(goalTip, tip.position));
            tip.position = Sub(goalTip, Scale(back, bone.length * std::sin(bone.angleLimit)));
            pointing = Unit(Sub(tip.position, origin));
        }
    }
    if (bone.flags & cm::kJiggleHasLengthConstraint) {
        tip.position = Add(origin, Scale(pointing, bone.length));
        tip.velocity = Sub(tip.velocity, Scale(pointing, Dot(tip.velocity, pointing)));
    }

    const Vector3 side = Unit(Cross(up, pointing));
    const Vector3 top = Cross(pointing, side);
    matrix3x4 out;
    const Vector3 columns[4] = {side, top, pointing, origin};
    for (int column = 0; column < 4; ++column) {
        out.m[0][column] = columns[column].x;
        out.m[1][column] = columns[column].y;
        out.m[2][column] = columns[column].z;
    }
    return out;
}

// Swings a chain through every motion and hands each compared frame's bones to `see`, in world space.
template <typename See>
void SwingChain(const ChainRig& rig, const std::vector<Motion>& motions, See see) {
    constexpr int kSettleFrames = 90, kCompareEvery = 3;
    const std::size_t n = rig.links.size();

    std::vector<matrix3x4> local, pose(n);
    std::vector<TipState> atRest;
    for (std::size_t i = 0; i < n; ++i) {
        const ChainLink& link = rig.links[i];
        const matrix3x4& parent = link.parent < 0 ? rig.parent : rig.links[std::size_t(link.parent)].bind;
        local.push_back(pm::ConcatTransforms(pm::MatrixInvert(parent), link.bind));
        atRest.push_back({Add(Origin(link.bind), Scale(Column(link.bind, 2), link.jiggle.length)), {}});
    }

    const auto step = [&](const matrix3x4& hanger, std::vector<TipState>& tips) {
        for (std::size_t i = 0; i < n; ++i) {
            const int parent = rig.links[i].parent;
            const matrix3x4& above = parent < 0 ? hanger : pose[std::size_t(parent)];
            pose[i] = SwingBone(rig.links[i].jiggle, pm::ConcatTransforms(above, local[i]), tips[i]);
        }
    };

    // Gravity bends the chain before anything moves, the same way for every motion.
    for (int frame = 0; frame < kSettleFrames; ++frame)
        step(rig.parent, atRest);

    for (const Motion& motion : motions) {
        std::vector<TipState> tips = atRest;
        for (std::size_t frame = 0; frame < motion.size(); ++frame) {
            step(pm::ConcatTransforms(motion[frame], rig.parent), tips);
            if (frame % kCompareEvery == 0)
                see(motion[frame], pose);
        }
    }
}

// Fits the kept bones' stiffness, damping, length and tip mass so the mesh moves as on the full chain. One scale per
// value covers every kept bone, so a part authored stiffer stays stiffer.
class SwingFit {
public:
    // `ends` says where each bone without another after it ends.
    SwingFit(const ChainRig& full, const ChainRig& kept, const std::vector<std::vector<float>>& shares,
             const std::vector<Vector3>& ends)
        : start_(kept), motions_(FitMotions(Origin(full.parent))) {
        // Both ends of every chain bone are compared, a fork with an end for each bone after it.
        std::vector<std::vector<Vector3>> compared;
        for (const ChainLink& link : full.links) {
            compared.push_back({Origin(link.bind)});
            if (link.parent >= 0)
                compared[std::size_t(link.parent)].push_back(Origin(link.bind));
        }

        std::vector<Vector3> rest;
        std::vector<Vector3> held; // the same points in their chain bone's frame
        std::vector<std::size_t> holder;
        for (std::size_t i = 0; i < full.links.size(); ++i) {
            const matrix3x4& bind = full.links[i].bind;
            if (compared[i].size() == 1)
                compared[i].push_back(ends[i]);
            for (const Vector3& point : compared[i]) {
                Point entry;
                for (std::size_t j = 0; j < kept.links.size(); ++j)
                    if (shares[i][j] > 0.0f)
                        entry.parts.push_back({j, shares[i][j], pm::VectorITransform(point, kept.links[j].bind)});
                points_.push_back(std::move(entry));
                rest.push_back(point);
                held.push_back(pm::VectorITransform(point, bind));
                holder.push_back(i);
            }
        }

        double sway = 0.0;
        SwingChain(full, motions_, [&](const matrix3x4& model, const std::vector<matrix3x4>& pose) {
            for (std::size_t p = 0; p < held.size(); ++p) {
                const Vector3 place = pm::VectorTransform(held[p], pose[holder[p]]);
                const Vector3 off = Sub(place, pm::VectorTransform(rest[p], model));
                sway += Dot(off, off);
                wanted_.push_back(place);
            }
        });
        weight_ = std::isfinite(sway) && sway > 0.0 ? 1.0 / std::sqrt(sway) : 0.0;
    }

    // Gauss-Newton with Levenberg-Marquardt damping, from the values the kept bones have.
    void Run(ChainRig& kept) const {
        constexpr int kRounds = 8, kTries = 5;
        constexpr double kProbe = 0.02, kStride = 0.5, kFurthest = 1.4;
        if (weight_ <= 0.0)
            return;

        Scales best{};
        std::vector<double> misses = Misses(best);
        double cost = SumOfSquares(misses);
        double damping = 1e-2;
        for (int round = 0; round < kRounds && std::isfinite(cost); ++round) {
            std::array<std::vector<double>, kValues> slopes;
            for (std::size_t v = 0; v < kValues; ++v) {
                Scales probe = best;
                probe[v] += kProbe;
                slopes[v] = Misses(probe);
                for (std::size_t i = 0; i < misses.size(); ++i)
                    slopes[v][i] = (slopes[v][i] - misses[i]) / kProbe;
            }

            const double before = cost;
            bool improved = false;
            for (int attempt = 0; attempt < kTries && !improved; ++attempt) {
                const Scales step = Solve(slopes, misses, damping);
                Scales trial = best;
                for (std::size_t v = 0; v < kValues; ++v)
                    trial[v] = std::clamp(best[v] + std::clamp(step[v], -kStride, kStride), -kFurthest, kFurthest);

                std::vector<double> trialMisses = Misses(trial);
                const double trialCost = SumOfSquares(trialMisses);
                improved = trialCost < cost;
                if (improved) {
                    best = trial;
                    misses = std::move(trialMisses);
                    cost = trialCost;
                }
                damping = improved ? std::max(damping / 5.0, 1e-5) : damping * 6.0;
            }
            if (!improved || before - cost < 1e-3 * before)
                break;
        }
        kept = Scaled(best);
    }

private:
    static constexpr std::size_t kValues = 4;
    using Scales = std::array<double, kValues>; // stiffness, damping, length and tip mass, in natural log

    // A compared point as the kept bones carry it.
    struct Part {
        std::size_t bone;
        float share;
        Vector3 held;
    };
    struct Point {
        std::vector<Part> parts;
    };

    static double SumOfSquares(const std::vector<double>& values) {
        double total = 0.0;
        for (const double value : values)
            total += value * value;
        return total;
    }

    ChainRig Scaled(const Scales& scales) const {
        std::array<float, kValues> by;
        for (std::size_t v = 0; v < kValues; ++v)
            by[v] = float(std::exp(scales[v]));

        ChainRig rig = start_;
        for (ChainLink& link : rig.links) {
            link.jiggle.yawStiffness *= by[0];
            link.jiggle.pitchStiffness *= by[0];
            link.jiggle.yawDamping *= by[1];
            link.jiggle.pitchDamping *= by[1];
            link.jiggle.length *= by[2];
            link.jiggle.tipMass *= by[3];
        }
        return rig;
    }

    // How far every compared point is from the full chain's, as a part of the full chain's sway. The last entries
    // hold the scales near 1, so a value the motions say little about stays as it is.
    std::vector<double> Misses(const Scales& scales) const {
        constexpr double kHold = 0.06;
        std::vector<double> misses;
        misses.reserve(wanted_.size() * 3 + kValues);

        std::size_t next = 0;
        SwingChain(Scaled(scales), motions_, [&](const matrix3x4&, const std::vector<matrix3x4>& pose) {
            for (const Point& point : points_) {
                Vector3 place;
                for (const Part& part : point.parts)
                    place = Add(place, Scale(pm::VectorTransform(part.held, pose[part.bone]), part.share));

                const Vector3 off = Sub(place, wanted_[next++]);
                misses.push_back(weight_ * off.x);
                misses.push_back(weight_ * off.y);
                misses.push_back(weight_ * off.z);
            }
        });
        for (const double scale : scales)
            misses.push_back(kHold * scale);
        return misses;
    }

    // The damped normal equations by elimination. The held scales keep them solvable.
    static Scales Solve(const std::array<std::vector<double>, kValues>& slopes, const std::vector<double>& misses,
                        double damping) {
        const auto product = [](const std::vector<double>& a, const std::vector<double>& b) {
            return std::inner_product(a.begin(), a.end(), b.begin(), 0.0);
        };
        double rows[kValues][kValues + 1];
        for (std::size_t r = 0; r < kValues; ++r) {
            for (std::size_t c = 0; c < kValues; ++c)
                rows[r][c] = product(slopes[r], slopes[c]);
            rows[r][r] *= 1.0 + damping;
            rows[r][kValues] = -product(slopes[r], misses);
        }

        for (std::size_t pivot = 0; pivot < kValues; ++pivot)
            for (std::size_t r = pivot + 1; r < kValues; ++r) {
                const double factor = rows[r][pivot] / rows[pivot][pivot];
                for (std::size_t c = pivot; c <= kValues; ++c)
                    rows[r][c] -= factor * rows[pivot][c];
            }

        Scales out{};
        for (std::size_t r = kValues; r-- > 0;) {
            double value = rows[r][kValues];
            for (std::size_t c = r + 1; c < kValues; ++c)
                value -= rows[r][c] * out[c];
            out[r] = value / rows[r][r];
        }
        return out;
    }

    ChainRig start_;
    std::vector<Motion> motions_;
    std::vector<Point> points_;
    std::vector<Vector3> wanted_; // every compared point on the full chain, frame after frame
    double weight_ = 0.0;
};

// A way down the chain from its root to a last bone. A chain without branches has one.
struct ChainPath {
    std::vector<std::size_t> bones;
    std::vector<Vector3> points; // the origins of the bones, then where the path ends
    std::vector<float> arc;      // distance down the chain to each point
};

// Where the kept bones of a chain go and what each takes over.
struct ChainLayout {
    std::vector<float> arc; // distance down the chain to each chain bone
    std::vector<ChainPath> paths;
    std::size_t main = 0;   // the path whose bones are kept
    float end = 0.0f;       // the distance the whole chain covers
    float step = 0.0f;      // the distance one kept bone covers
    std::vector<std::size_t> kept;
    std::vector<float> places;    // distance down the chain to each kept bone
    std::vector<matrix3x4> binds; // of the kept bones, moved there
    std::vector<std::vector<float>> shares;
};

// Distances come from bone positions alone. Bones that all sit in one point count as evenly spaced.
std::vector<float> ChainArc(const std::vector<ChainLink>& links) {
    std::vector<float> arc, depth;
    for (const ChainLink& link : links) {
        if (link.parent < 0) {
            arc.push_back(0.0f);
            depth.push_back(0.0f);
            continue;
        }

        const std::size_t parent = std::size_t(link.parent);
        arc.push_back(arc[parent] + Length(Sub(Origin(link.bind), Origin(links[parent].bind))));
        depth.push_back(depth[parent] + 1.0f);
    }
    const bool flat = std::all_of(arc.begin(), arc.end(), [](float along) { return along <= 0.0f; });
    return flat ? depth : arc;
}

// Every path, in the order of their last bones. `above` is where the bone the chain hangs from sits.
std::vector<ChainPath> ChainPaths(const std::vector<ChainLink>& links, const std::vector<float>& arc,
                                  const Vector3& above) {
    std::vector<char> last(links.size(), 1);
    float gaps = 0.0f;
    int counted = 0;
    for (std::size_t i = 0; i < links.size(); ++i)
        if (const int parent = links[i].parent; parent >= 0) {
            last[std::size_t(parent)] = 0;
            gaps += arc[i] - arc[std::size_t(parent)];
            ++counted;
        }

    std::vector<ChainPath> paths;
    for (std::size_t tip = 0; tip < links.size(); ++tip) {
        if (!last[tip])
            continue;

        ChainPath path;
        for (int bone = int(tip); bone >= 0; bone = links[std::size_t(bone)].parent)
            path.bones.push_back(std::size_t(bone));
        std::reverse(path.bones.begin(), path.bones.end());
        for (const std::size_t bone : path.bones) {
            path.points.push_back(Origin(links[bone].bind));
            path.arc.push_back(arc[bone]);
        }

        // The last bone covers one average gap, on the line the last two bones make. A bone alone on its path takes
        // the gap of the whole chain, or that to the bone above.
        const std::size_t n = path.bones.size();
        const Vector3 way = Sub(path.points[n - 1], n > 1 ? path.points[n - 2] : above);
        const float lone = gaps > 0.0f ? gaps / float(counted) : Length(way) > 0.0f ? Length(way) : 1.0f;
        const float end = n > 1 ? path.arc.back() * float(n) / float(n - 1) : lone;
        path.points.push_back(Add(path.points[n - 1], Scale(Unit(way), end - path.arc[n - 1])));
        path.arc.push_back(end);
        paths.push_back(std::move(path));
    }
    return paths;
}

// The path whose bones stay: one with bones enough for the output, then the longest. Of two as long, the first, so
// mirrored chains pick the same.
std::size_t MainPath(const std::vector<ChainPath>& paths, std::size_t outputBones) {
    std::size_t main = 0;
    for (std::size_t i = 1; i < paths.size(); ++i) {
        const std::size_t enough = std::min(paths[i].bones.size(), outputBones);
        const std::size_t mainEnough = std::min(paths[main].bones.size(), outputBones);
        const float length = paths[i].arc.back(), mainLength = paths[main].arc.back();
        if (enough > mainEnough || (enough == mainEnough && length > mainLength * (1.0f + 1e-3f)))
            main = i;
    }
    return main;
}

// The middle of the points `pointOf` gives for each path. A path counts by how much of the stretch a kept bone at
// `along` covers it reaches, so one that ends early lets go of the chain step by step.
template <typename PointOf>
Vector3 MiddleOfPaths(const ChainLayout& layout, float along, PointOf pointOf) {
    if (layout.paths.size() == 1)
        return pointOf(layout.paths.front());

    Vector3 sum{};
    float total = 0.0f;
    for (const ChainPath& path : layout.paths) {
        const float reach = std::clamp((path.arc.back() - along) / layout.step, 0.0f, 1.0f);
        if (reach <= 0.0f)
            continue;
        sum = Add(sum, Scale(pointOf(path), reach));
        total += reach;
    }
    return Scale(sum, 1.0f / total);
}

// Where the chain ends, past its last bones.
Vector3 ChainEnd(const ChainLayout& layout) {
    return MiddleOfPaths(layout, layout.places.back(), [](const ChainPath& path) { return path.points.back(); });
}

// The distance down the chain each bone reaches to: the middle of the bones after it, or where its path ends.
std::vector<float> ChainReach(const std::vector<ChainLink>& links, const ChainLayout& layout) {
    std::vector<float> reach(links.size(), 0.0f);
    std::vector<int> children(links.size(), 0);
    for (std::size_t i = 0; i < links.size(); ++i)
        if (const int parent = links[i].parent; parent >= 0) {
            reach[std::size_t(parent)] += layout.arc[i];
            ++children[std::size_t(parent)];
        }

    for (std::size_t i = 0; i < links.size(); ++i)
        if (children[i] > 1)
            reach[i] /= float(children[i]);
    for (const ChainPath& path : layout.paths)
        reach[path.bones.back()] = path.arc.back();
    return reach;
}

// Lays out a chain of two or more bones as one line of kept bones, through the middle of its branches where it has any.
ChainLayout LayOutChain(const std::vector<ChainLink>& links, std::size_t outputBones, const Vector3& above) {
    ChainLayout out;
    out.arc = ChainArc(links);
    out.paths = ChainPaths(links, out.arc, above);
    out.main = MainPath(out.paths, outputBones);
    for (const ChainPath& path : out.paths)
        out.end = std::max(out.end, path.arc.back());

    // Even steps over the whole keep the last kept bone short of the last bone, as every other kept bone covers the
    // gap after it.
    const ChainPath& main = out.paths[out.main];
    const std::size_t kept = std::min(outputBones, main.bones.size());
    out.step = out.end / float(kept);
    for (std::size_t j = 0; j < kept; ++j)
        out.places.push_back(out.end * float(j) / float(kept));

    const std::vector<float> mainArc(main.arc.begin(), main.arc.end() - 1);
    for (const std::size_t index : PickKept(mainArc, out.places))
        out.kept.push_back(main.bones[index]);
    out.shares = ShareMotion(out.arc, ChainReach(links, out), out.end, kept);

    // Each kept bone moves to its place with its rotation as authored.
    for (std::size_t j = 0; j < kept; ++j) {
        const float along = out.places[j];
        const Vector3 place = MiddleOfPaths(
            out, along, [along](const ChainPath& path) { return PointAlong(path.points, path.arc, along); });
        matrix3x4 bind = links[out.kept[j]].bind;
        bind.m[0][3] = place.x;
        bind.m[1][3] = place.y;
        bind.m[2][3] = place.z;
        out.binds.push_back(bind);
    }
    return out;
}

// The kept bone that carries what hangs from each chain bone: on the main path the last one before it, on another
// branch the one that covers its distance down the chain.
std::vector<std::size_t> ChainCarriers(const ChainLayout& layout) {
    std::vector<std::size_t> carriers;
    for (const float along : layout.arc) {
        std::size_t j = layout.places.size() - 1;
        while (j > 0 && layout.places[j] > along)
            --j;
        carriers.push_back(j);
    }

    std::size_t j = 0;
    for (const std::size_t bone : layout.paths[layout.main].bones) {
        if (j + 1 < layout.kept.size() && layout.kept[j + 1] == bone)
            ++j;
        carriers[bone] = j;
    }
    return carriers;
}

// Records where the bones of a chain end up.
void PlaceKeptBones(const JiggleChain& chain, const ChainLayout& layout, const std::vector<ChainLink>& links,
                    JiggleChainPlan& plan) {
    const std::vector<std::size_t> carriers = ChainCarriers(layout);
    const std::vector<std::size_t>& main = layout.paths[layout.main].bones;
    for (std::size_t i = 0; i < links.size(); ++i) {
        const std::size_t j = carriers[i], carrier = layout.kept[j];
        const std::string key = Lower(chain.bones[i]);
        if (i == carrier) {
            const Vector3 place = Origin(layout.binds[j]);
            if (Length(Sub(place, Origin(links[i].bind))) < 1e-4f)
                continue;
            plan.placed.emplace(key, place);
        }

        const matrix3x4 offset = pm::ConcatTransforms(pm::MatrixInvert(layout.binds[j]), links[i].bind);
        const bool merged = !std::binary_search(main.begin(), main.end(), i);
        plan.moved.emplace(key, JiggleChainPlan::Moved{chain.bones[carrier], offset, i != carrier, merged});
    }
}

// A chain and its kept bones as the model stands, which gravity and the motions of the fit need.
struct ChainFit {
    ChainRig full, kept;
    std::vector<std::vector<float>> shares;
    std::vector<Vector3> ends; // where each chain bone without another after it ends
};

// How much of the bend at its distance down the chain each bone stands for. Bends add up along a path, while bones side
// by side on several paths share one.
std::vector<float> BendParts(const ChainLayout& layout) {
    std::vector<int> through(layout.arc.size(), 0);
    for (const ChainPath& path : layout.paths)
        for (const std::size_t bone : path.bones)
            ++through[bone];

    std::vector<float> parts;
    for (std::size_t i = 0; i < layout.arc.size(); ++i) {
        const auto beside = std::count_if(layout.paths.begin(), layout.paths.end(), [&](const ChainPath& path) {
            return path.arc.back() > layout.arc[i];
        });
        parts.push_back(float(through[i]) / float(std::max(int(beside), through[i])));
    }
    return parts;
}

ChainFit PrepareFit(const std::vector<ChainLink>& links, const ChainLayout& layout, const matrix3x4& hanger,
                    const matrix3x4& sourceToModel) {
    ChainFit fit;
    fit.shares = layout.shares;
    fit.full.parent = fit.kept.parent = pm::ConcatTransforms(sourceToModel, hanger);
    for (const ChainLink& link : links)
        fit.full.links.push_back({pm::ConcatTransforms(sourceToModel, link.bind), link.jiggle, link.parent});

    // A bend goes to the two kept bones around it, more to the nearer one.
    const std::vector<float> parts = BendParts(layout);
    for (std::size_t j = 0; j < layout.kept.size(); ++j) {
        std::vector<BendShare> group;
        for (std::size_t i = 0; i < links.size(); ++i)
            if (const float share = 1.0f - std::fabs(layout.arc[i] - layout.places[j]) / layout.step; share > 0.0f)
                group.push_back({&links[i].jiggle, share * parts[i]});
        fit.kept.links.push_back({pm::ConcatTransforms(sourceToModel, layout.binds[j]),
                                  CombineGroup(group, links[layout.kept[j]].jiggle), int(j) - 1});
    }

    fit.ends.resize(links.size());
    for (const ChainPath& path : layout.paths)
        fit.ends[path.bones.back()] = pm::VectorTransform(path.points.back(), sourceToModel);
    return fit;
}

// Chains fit on their own, so each thread takes the next one left.
void RunFits(std::vector<ChainFit>& fits) {
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t i = next++; i < fits.size(); i = next++) {
            ChainFit& fit = fits[i];
            SwingFit(fit.full, fit.kept, fit.shares, fit.ends).Run(fit.kept);
        }
    };

    const std::size_t threads = std::min<std::size_t>(fits.size(), std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (std::size_t t = 1; t < threads; ++t)
        pool.emplace_back(work);
    work();
    for (std::thread& thread : pool)
        thread.join();
}

EditSkeletonOperation Select(const std::string& bone, SelectionCombine combine = SelectionCombine::Add) {
    EditSkeletonOperation op;
    op.kind = SkeletonOperation::SelectBone;
    op.combine = combine;
    op.name = bone;
    op.ignoreSelectWarn = true;
    return op;
}

} // namespace

const JiggleChainPlan::Moved* JiggleChainPlan::Find(const std::string& bone) const {
    const auto found = moved.find(Lower(bone));
    return found == moved.end() ? nullptr : &found->second;
}

bool JiggleChainPlan::Removes(const std::string& bone) const {
    const Moved* entry = Find(bone);
    return entry && entry->removed;
}

bool PlanJiggleChains(const std::vector<const Source*>& sources, const std::vector<cm::JiggleChainScope>& scopes,
                      const std::vector<cm::JiggleBone>& jiggles, const std::map<std::string, matrix3x4>& turned,
                      const matrix3x4& sourceToModel, JiggleChainPlan& plan, std::string* err) {
    plan = {};
    if (scopes.empty())
        return true;

    const auto skeleton = ReferenceSkeleton(sources);
    std::map<std::string, const cm::JiggleBone*> jiggleOf;
    for (const cm::JiggleBone& jiggle : jiggles)
        jiggleOf.emplace(Lower(jiggle.bonename), &jiggle);

    // The scope of each jigglebone a node holds and the skeleton has.
    std::map<std::string, std::size_t> scopeOf;
    for (std::size_t s = 0; s < scopes.size(); ++s) {
        if (scopes[s].outputBones < 1) {
            if (err) *err = scopes[s].label + ": Output Bones must be 1 or more";
            return false;
        }
        for (const std::string& bone : scopes[s].bones) {
            const std::string key = Lower(bone);
            if (skeleton.count(key) && jiggleOf.count(key))
                scopeOf.emplace(key, s);
        }
    }

    std::vector<std::string> ordered;
    for (const auto& [key, scope] : scopeOf)
        ordered.push_back(key);
    std::sort(ordered.begin(), ordered.end(), [&](const std::string& a, const std::string& b) {
        return skeleton.at(a).order < skeleton.at(b).order;
    });

    std::map<std::string, std::vector<std::string>> children;
    const auto sameScopeParent = [&](const std::string& key) {
        const std::string& parent = skeleton.at(key).parent;
        const auto found = scopeOf.find(parent);
        return found != scopeOf.end() && found->second == scopeOf.at(key) ? parent : std::string();
    };
    for (const std::string& key : ordered)
        if (const std::string parent = sameScopeParent(key); !parent.empty())
            children[parent].push_back(key);

    // The branches of a Jigglebone Chain that start beside each other make one chain, under the first of them.
    std::map<std::string, std::vector<std::string>> startsBeside;
    std::set<std::string> joined;
    for (std::size_t s = 0; s < scopes.size(); ++s) {
        if (!scopes[s].mergeBranches)
            continue;
        for (const std::vector<std::string>& starts : scopes[s].heldBranches) {
            // Branches only merge with those that hang from the same bone, so each parent has its own first branch.
            std::map<std::string, std::string> firstBelow;
            for (const std::string& bone : starts) {
                const std::string key = Lower(bone);
                const auto found = scopeOf.find(key);
                if (found == scopeOf.end() || found->second != s)
                    continue;
                const auto [first, isFirst] = firstBelow.emplace(skeleton.at(key).parent, key);
                if (!isFirst && joined.insert(key).second)
                    startsBeside[first->second].push_back(key);
            }
        }
    }

    std::vector<ChainFit> fits;
    for (const std::string& head : ordered) {
        if (joined.count(head))
            continue;
        const std::string parent = sameScopeParent(head);
        const auto& scope = scopes[scopeOf.at(head)];
        if (!parent.empty() && (scope.mergeBranches || children[parent].size() == 1))
            continue;

        // Lowercase keys while planning; the stored chain names its bones as the skeleton does.
        JiggleChain chain;
        chain.scope = scopeOf.at(head);
        std::vector<int> parents;
        bool branched = false;
        const std::function<void(const std::string&, int)> addBone = [&](const std::string& bone, int above) {
            const int index = int(chain.bones.size());
            chain.bones.push_back(bone);
            parents.push_back(above);

            const auto next = children.find(bone);
            if (next == children.end() || (next->second.size() > 1 && !scope.mergeBranches))
                return;
            branched = branched || next->second.size() > 1;
            for (const std::string& child : next->second)
                addBone(child, index);
        };
        addBone(head, -1);
        if (const auto beside = startsBeside.find(head); beside != startsBeside.end()) {
            branched = true;
            for (const std::string& start : beside->second)
                addBone(start, -1);
        }

        const std::size_t n = chain.bones.size();
        const std::string& headName = skeleton.at(head).name;
        if (!branched && n <= std::size_t(scope.outputBones)) {
            plan.warnings.push_back({chain.scope, scope.label + ": the chain from \"" + headName + "\" has " +
                                                      std::to_string(n) + " bones, not more than Output Bones (" +
                                                      std::to_string(scope.outputBones) + "), so it is left as it is"});
            continue;
        }

        std::vector<ChainLink> links;
        for (std::size_t i = 0; i < n; ++i)
            links.push_back({skeleton.at(chain.bones[i]).bind, *jiggleOf.at(chain.bones[i]), parents[i]});
        const std::string& hanger = skeleton.at(head).parent;
        const Vector3 above = Origin(skeleton.count(hanger) ? skeleton.at(hanger).bind : links.front().bind);
        const ChainLayout layout = LayOutChain(links, std::size_t(scope.outputBones), above);
        chain.kept = layout.kept;
        chain.shares = layout.shares;
        if (branched)
            chain.mergedEnd = ChainEnd(layout);
        if (branched && chain.kept.size() < std::size_t(scope.outputBones))
            plan.warnings.push_back({chain.scope, scope.label + ": the merged chain from \"" + headName + "\" has " +
                                                      std::to_string(chain.kept.size()) +
                                                      " bones, fewer than Output Bones (" +
                                                      std::to_string(scope.outputBones) +
                                                      "), as no branch has more"});

        // The fit swings the bones in the frames they end up with.
        const auto standing = [&](const std::string& bone) {
            if (const auto frame = turned.find(bone); frame != turned.end())
                return frame->second;

            const auto jiggle = jiggleOf.find(bone);
            const matrix3x4& bind = skeleton.at(bone).bind;
            return jiggle == jiggleOf.end() ? bind : TipAlongZ(bind, jiggle->second->tipAxis);
        };
        std::vector<ChainLink> swinging = links;
        for (std::size_t i = 0; i < n; ++i)
            swinging[i].bind = standing(chain.bones[i]);
        ChainLayout stance = LayOutChain(swinging, std::size_t(scope.outputBones), above);
        for (std::size_t j = 0; j < stance.kept.size(); ++j)
            if (turned.count(chain.bones[stance.kept[j]])) {
                const Vector3 next = j + 1 < stance.kept.size() ? Origin(stance.binds[j + 1]) : ChainEnd(stance);
                const Vector3 way = Sub(next, Origin(stance.binds[j]));
                if (Length(way) > 0.0f)
                    stance.binds[j] = AimAlong(stance.binds[j], Unit(way));
            }

        fits.push_back(PrepareFit(swinging, stance, skeleton.count(hanger) ? standing(hanger) : swinging.front().bind,
                                  sourceToModel));

        for (std::string& bone : chain.bones)
            bone = skeleton.at(bone).name;
        PlaceKeptBones(chain, layout, links, plan);
        plan.chains.push_back(std::move(chain));
    }

    RunFits(fits);
    for (const ChainFit& fit : fits)
        for (const ChainLink& link : fit.kept.links)
            plan.retuned.push_back(link.jiggle);

    for (const auto& [key, bone] : skeleton)
        if (plan.moved.count(bone.parent))
            plan.children[bone.parent].push_back(bone.name);
    return true;
}

void MoveJiggleChainWeights(Source& src, const JiggleChainPlan& plan) {
    std::map<std::string, int> indexOf;
    for (int i = 0; i < src.numbones; ++i)
        indexOf.emplace(Lower(src.localBone[i].name), i);
    const auto find = [&](const std::string& bone) {
        const auto found = indexOf.find(Lower(bone));
        return found == indexOf.end() ? -1 : found->second;
    };

    // The kept bones each chain bone of this source hands its weight to.
    using Targets = std::vector<std::pair<int, float>>;
    std::vector<Targets> targetsOf(std::size_t(src.numbones));
    for (const JiggleChain& chain : plan.chains) {
        std::vector<int> kept;
        for (const std::size_t index : chain.kept)
            kept.push_back(find(chain.bones[index]));

        // A kept bone this source lacks leaves its share to the nearest one it has.
        const auto stand = [&](std::size_t j) {
            for (std::size_t away = 0; away < kept.size(); ++away) {
                if (j >= away && kept[j - away] >= 0) return kept[j - away];
                if (j + away < kept.size() && kept[j + away] >= 0) return kept[j + away];
            }
            return -1;
        };
        for (std::size_t i = 0; i < chain.bones.size(); ++i) {
            const int bone = find(chain.bones[i]);
            for (std::size_t j = 0; bone >= 0 && j < kept.size(); ++j)
                if (const int target = stand(j); target >= 0 && chain.shares[i][j] > 0.0f)
                    targetsOf[std::size_t(bone)].push_back({target, chain.shares[i][j]});
        }
    }

    Targets moved;
    const auto add = [&](int bone, float weight) {
        const auto same =
            std::find_if(moved.begin(), moved.end(), [&](const auto& entry) { return entry.first == bone; });
        if (same == moved.end())
            moved.push_back({bone, weight});
        else
            same->second += weight;
    };
    for (SrcVertex& vertex : src.vertex) {
        SrcBoneWeight& weights = vertex.boneweight;
        const auto targets = [&](int slot) -> const Targets* {
            const int bone = weights.bone[slot];
            return bone >= 0 && bone < src.numbones ? &targetsOf[std::size_t(bone)] : nullptr;
        };

        bool onChain = false;
        for (int k = 0; k < weights.numbones && !onChain; ++k)
            onChain = targets(k) && !targets(k)->empty();
        if (!onChain)
            continue;

        moved.clear();
        for (int k = 0; k < weights.numbones; ++k) {
            const Targets* onto = targets(k);
            if (!onto || onto->empty()) {
                add(weights.bone[k], weights.weight[k]);
                continue;
            }
            for (const auto& [bone, share] : *onto)
                add(bone, weights.weight[k] * share);
        }

        // Past the influence limit the lightest go, and the rest keep the vertex's total.
        float dropped = 0.0f, total = 0.0f;
        if (moved.size() > std::size_t(pulse::limits::kMaxSrcBoneWeights)) {
            std::stable_sort(moved.begin(), moved.end(),
                             [](const auto& a, const auto& b) { return a.second > b.second; });
            for (std::size_t k = pulse::limits::kMaxSrcBoneWeights; k < moved.size(); ++k)
                dropped += moved[k].second;
            moved.resize(pulse::limits::kMaxSrcBoneWeights);
        }
        for (const auto& [bone, weight] : moved)
            total += weight;

        weights = {};
        for (const auto& [bone, weight] : moved) {
            weights.bone[weights.numbones] = bone;
            weights.weight[weights.numbones++] = total > 0.0f ? weight * (1.0f + dropped / total) : weight;
        }
    }
}

std::vector<EditSkeletonOperation> JiggleChainOperations(const Source& src, const JiggleChainPlan& plan) {
    std::vector<EditSkeletonOperation> ops;
    const auto has = [&](const std::string& name) {
        const std::string key = Lower(name);
        return std::any_of(src.localBone.begin(), src.localBone.end(),
                           [&](const LocalBone& bone) { return Lower(bone.name) == key; });
    };

    for (const auto& [bone, place] : plan.placed) {
        if (!has(bone))
            continue;

        ops.push_back(Select(bone));
        EditSkeletonOperation op;
        op.kind = SkeletonOperation::RealignBone;
        op.origin = place;
        op.hasOrigin = true;
        op.absolute = true;
        ops.push_back(op);
        ops.push_back(Select(bone, SelectionCombine::Subtract));
    }

    // What hangs from a merged branch would land above the fork, so it goes to the kept bone at its height first.
    for (const LocalBone& bone : src.localBone) {
        const auto* moved = bone.parent < 0 ? nullptr : plan.Find(src.localBone[std::size_t(bone.parent)].name);
        if (!moved || !moved->merged || plan.Removes(bone.name) || !has(moved->bone))
            continue;

        ops.push_back(Select(bone.name));
        EditSkeletonOperation op;
        op.kind = SkeletonOperation::SetParent;
        op.name = moved->bone;
        ops.push_back(op);
        ops.push_back(Select(bone.name, SelectionCombine::Subtract));
    }

    // Every removed bone goes in one step, so what hangs from it lands on the kept bone above.
    bool removes = false;
    for (const JiggleChain& chain : plan.chains)
        for (const std::string& bone : chain.bones)
            if (plan.Removes(bone) && has(bone)) {
                ops.push_back(Select(bone));
                removes = true;
            }
    if (removes) {
        EditSkeletonOperation op;
        op.kind = SkeletonOperation::CollapseBone;
        ops.push_back(op);
    }
    return ops;
}

void RetuneJiggleChains(const JiggleChainPlan& plan, std::vector<cm::JiggleBone>& jiggles) {
    if (plan.chains.empty())
        return;

    jiggles.erase(std::remove_if(jiggles.begin(), jiggles.end(),
                                 [&](const cm::JiggleBone& jiggle) { return plan.Removes(jiggle.bonename); }),
                  jiggles.end());
    for (cm::JiggleBone& jiggle : jiggles) {
        const std::string key = Lower(jiggle.bonename);
        const auto retuned = std::find_if(plan.retuned.begin(), plan.retuned.end(), [&](const cm::JiggleBone& entry) {
            return Lower(entry.bonename) == key;
        });
        if (retuned == plan.retuned.end())
            continue;

        const int bone = jiggle.bone;
        jiggle = *retuned;
        jiggle.bone = bone;
    }
}

} // namespace pulse::source
