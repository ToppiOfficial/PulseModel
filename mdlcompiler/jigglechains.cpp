// jigglechains.cpp - Jigglebone Chain Optimize. See jigglechains.h.

#include "jigglechains.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>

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
float Length(const Vector3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
Vector3 Origin(const matrix3x4& m) { return {m.m[0][3], m.m[1][3], m.m[2][3]}; }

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

// One axis of a group of springs as a single spring: the weighted stiffness, the damping that keeps the group's
// weighted damping ratio d / (2 sqrt(k)), and the summed sway the group gives the chain's end.
struct GroupSpring {
    float stiffness = 0.0f, damping = 0.0f, sway = 0.0f;

    void SetStiffness(float value) {
        damping *= std::sqrt(value / stiffness);
        stiffness = value;
    }
};

// A bone without a spring (stiffness 0) makes the axis springless.
GroupSpring CombineSprings(const std::vector<const cm::JiggleBone*>& group, const std::vector<float>& weights,
                           float cm::JiggleBone::*stiffness, float cm::JiggleBone::*damping) {
    GroupSpring out;
    float total = 0.0f, ratio = 0.0f;
    for (std::size_t i = 0; i < group.size(); ++i) {
        const float k = group[i]->*stiffness;
        if (k <= 0.0f)
            return {0.0f, group.front()->*damping, 0.0f};

        total += weights[i];
        out.stiffness += weights[i] * k;
        ratio += weights[i] * (group[i]->*damping) / (2.0f * std::sqrt(k));
        out.sway += weights[i] / k;
    }
    out.stiffness /= total;
    out.damping = 2.0f * (ratio / total) * std::sqrt(out.stiffness);
    return out;
}

// `length` is no distance: a bone turns by its tip's lag over `length`, and swings at a speed set by stiffness alone.
// So the group's springs stay and `length` makes up for the bones gone, which is where FitChain starts from.
// `reach` is each bone's distance to the chain's end, `newReach` the kept bone's.
cm::JiggleBone RetuneGroup(const std::vector<const cm::JiggleBone*>& group, const std::vector<float>& reach,
                           float newReach) {
    cm::JiggleBone out = *group.front();
    if (!(out.flags & cm::kJiggleIsFlexible))
        return out;

    // Rigid bones in the group carry no spring of their own. A bone counts by what its lag moves the chain's end.
    std::vector<const cm::JiggleBone*> flexible;
    std::vector<float> weights;
    for (std::size_t i = 0; i < group.size(); ++i) {
        if (!(group[i]->flags & cm::kJiggleIsFlexible))
            continue;
        if (group[i]->length <= 0.0f || reach[i] <= 0.0f)
            return out;
        flexible.push_back(group[i]);
        weights.push_back(reach[i] / group[i]->length);
    }

    GroupSpring yaw = CombineSprings(flexible, weights, &cm::JiggleBone::yawStiffness, &cm::JiggleBone::yawDamping);
    GroupSpring pitch = CombineSprings(flexible, weights, &cm::JiggleBone::pitchStiffness, &cm::JiggleBone::pitchDamping);
    const GroupSpring along =
        CombineSprings(flexible, weights, &cm::JiggleBone::alongStiffness, &cm::JiggleBone::alongDamping);

    // Both axes share one length; where they ask for different ones, each stiffness takes up its difference.
    float lengths = 0.0f;
    int axes = 0;
    for (const GroupSpring* axis : {&yaw, &pitch})
        if (axis->sway > 0.0f) {
            lengths += newReach / (axis->stiffness * axis->sway);
            ++axes;
        }
    if (axes > 0) {
        out.length = lengths / float(axes);
        for (GroupSpring* axis : {&yaw, &pitch})
            if (axis->sway > 0.0f)
                axis->SetStiffness(newReach / (out.length * axis->sway));
    }

    out.yawStiffness = yaw.stiffness;
    out.yawDamping = yaw.damping;
    out.pitchStiffness = pitch.stiffness;
    out.pitchDamping = pitch.damping;
    out.alongStiffness = along.stiffness;
    out.alongDamping = along.damping;

    // A limit holds only when every bone it sums had it.
    const auto all = [&](int flag) {
        return std::all_of(flexible.begin(), flexible.end(), [flag](const cm::JiggleBone* bone) {
            return (bone->flags & flag) != 0;
        });
    };
    const auto sum = [&](float cm::JiggleBone::*member) {
        float total = 0.0f;
        for (const cm::JiggleBone* bone : flexible)
            total += bone->*member;
        return total;
    };
    const auto average = [&](float cm::JiggleBone::*member) {
        float total = 0.0f, weight = 0.0f;
        for (std::size_t i = 0; i < flexible.size(); ++i) {
            total += weights[i] * (flexible[i]->*member);
            weight += weights[i];
        }
        return weight > 0.0f ? total / weight : out.*member;
    };

    out.flags &= ~(cm::kJiggleHasAngleConstraint | cm::kJiggleHasYawConstraint | cm::kJiggleHasPitchConstraint);
    if (all(cm::kJiggleHasAngleConstraint)) {
        out.flags |= cm::kJiggleHasAngleConstraint;
        out.angleLimit = std::min(sum(&cm::JiggleBone::angleLimit), pm::kPiF);
    }
    if (all(cm::kJiggleHasYawConstraint)) {
        out.flags |= cm::kJiggleHasYawConstraint;
        out.minYaw = std::max(sum(&cm::JiggleBone::minYaw), -pm::kPiF);
        out.maxYaw = std::min(sum(&cm::JiggleBone::maxYaw), pm::kPiF);
    }
    if (all(cm::kJiggleHasPitchConstraint)) {
        out.flags |= cm::kJiggleHasPitchConstraint;
        out.minPitch = std::max(sum(&cm::JiggleBone::minPitch), -pm::kPiF);
        out.maxPitch = std::min(sum(&cm::JiggleBone::maxPitch), pm::kPiF);
    }
    out.yawFriction = average(&cm::JiggleBone::yawFriction);
    out.yawBounce = average(&cm::JiggleBone::yawBounce);
    out.pitchFriction = average(&cm::JiggleBone::pitchFriction);
    out.pitchBounce = average(&cm::JiggleBone::pitchBounce);
    return out;
}

// One swing axis of a jigglebone: where it sits down the chain and its spring.
struct ChainLink {
    float at = 0.0f, stiffness = 0.0f, damping = 0.0f, length = 0.0f;
};

// How far the chain's end sways off a stiff chain's, in natural log, at a range of tempos around its own: first with
// the root moving sideways, then with it turning. Each bone's tip is a damped spring riding the bone above it.
std::vector<float> SwayByTempo(const std::vector<ChainLink>& links, float end, float tempo) {
    constexpr int kTempos = 32;
    constexpr float kSlowest = 0.2f, kFastest = 3.0f;

    std::vector<float> sway;
    for (const bool turn : {false, true})
        for (int step = 0; step < kTempos; ++step) {
            const float w = tempo * kSlowest * std::pow(kFastest / kSlowest, float(step) / float(kTempos - 1));
            std::complex<float> base = turn ? 0.0f : 1.0f, angle = turn ? 1.0f : 0.0f;
            float at = 0.0f;
            for (const ChainLink& link : links) {
                base += angle * (link.at - at);
                at = link.at;

                const std::complex<float> spring(link.stiffness - w * w, link.damping * w);
                const std::complex<float> tip = (base + link.length * angle) * link.stiffness / spring;
                angle = (tip - base) / link.length;
            }
            sway.push_back(std::log(std::abs(base + angle * (end - at) - (turn ? end : 1.0f))));
        }
    return sway;
}

// Solves for the springs of `kept` that sway its end as far as `full` at every tempo, starting from the values it
// has. Every bone shares one scale per value, so a stiffer part stays stiffer. `fixedLength` leaves lengths alone.
void FitSwing(const std::vector<ChainLink>& full, std::vector<ChainLink>& kept, float end, bool fixedLength) {
    float stiffness = 0.0f;
    for (const ChainLink& link : full)
        stiffness += link.stiffness / float(full.size());
    const float tempo = std::sqrt(stiffness);
    const std::vector<float> wanted = SwayByTempo(full, end, tempo);

    // Stiffness, damping and length, in natural log.
    using Scale = std::array<float, 3>;
    const auto scaled = [&](const Scale& scale) {
        std::vector<ChainLink> links = kept;
        for (ChainLink& link : links) {
            link.stiffness *= std::exp(scale[0]);
            link.damping *= std::exp(scale[1]);
            link.length *= std::exp(scale[2]);
        }
        return links;
    };
    const auto error = [&](const Scale& scale) {
        const std::vector<float> sway = SwayByTempo(scaled(scale), end, tempo);
        float total = 0.0f;
        for (std::size_t i = 0; i < sway.size(); ++i)
            total += (sway[i] - wanted[i]) * (sway[i] - wanted[i]);
        return total;
    };

    // A softer answer and a stiffer one can fit almost equally well, and the least change of one bone would flip
    // between them. Fewer bones have to lag more each, so the search starts soft and never ends stiffer than `kept`.
    Scale best{-0.6f, -0.4f, fixedLength ? 0.0f : 0.2f};
    float bestError = error(best);
    if (!std::isfinite(bestError))
        return;

    // Tries each value up and down, with ever finer steps once none helps. No value goes past four times either way.
    const std::size_t values = fixedLength ? 2 : 3;
    for (float stride = 0.4f; stride > 0.01f;) {
        bool improved = false;
        for (std::size_t value = 0; value < values; ++value)
            for (const float move : {stride, -stride}) {
                Scale trial = best;
                trial[value] += move;
                if (std::fabs(trial[value]) > std::log(4.0f) || trial[0] > 0.0f)
                    continue;
                const float trialError = error(trial);
                if (!(trialError < bestError))
                    continue;

                best = trial;
                bestError = trialError;
                improved = true;
                break;
            }
        if (!improved)
            stride *= 0.5f;
    }
    kept = scaled(best);
}

// Solves the kept jigglebones of one chain against the bones they replace. Chains with a rigid or springless bone
// keep the values RetuneGroup gave them.
void FitChain(const std::vector<const cm::JiggleBone*>& bones, const std::vector<float>& arc,
              std::vector<cm::JiggleBone>& kept, const std::vector<float>& places, float end) {
    const auto springy = [](const cm::JiggleBone& bone) {
        return (bone.flags & cm::kJiggleIsFlexible) && bone.length > 0.0f && bone.yawStiffness > 0.0f
            && bone.pitchStiffness > 0.0f;
    };
    if (end <= 0.0f || !std::all_of(bones.begin(), bones.end(), [&](const auto* bone) { return springy(*bone); })
        || !std::all_of(kept.begin(), kept.end(), springy))
        return;

    std::vector<ChainLink> fullYaw, fullPitch, yaw, pitch;
    for (std::size_t i = 0; i < bones.size(); ++i) {
        fullYaw.push_back({arc[i], bones[i]->yawStiffness, bones[i]->yawDamping, bones[i]->length});
        fullPitch.push_back({arc[i], bones[i]->pitchStiffness, bones[i]->pitchDamping, bones[i]->length});
    }
    for (std::size_t j = 0; j < kept.size(); ++j) {
        yaw.push_back({places[j], kept[j].yawStiffness, kept[j].yawDamping, kept[j].length});
        pitch.push_back({places[j], kept[j].pitchStiffness, kept[j].pitchDamping, kept[j].length});
    }
    const bool sameAxes = std::all_of(bones.begin(), bones.end(), [](const cm::JiggleBone* bone) {
        return bone->yawStiffness == bone->pitchStiffness && bone->yawDamping == bone->pitchDamping;
    });

    FitSwing(fullYaw, yaw, end, false);
    if (sameAxes) {
        pitch = yaw;
    } else {
        for (std::size_t j = 0; j < kept.size(); ++j)
            pitch[j].length = yaw[j].length;
        FitSwing(fullPitch, pitch, end, true);
    }

    for (std::size_t j = 0; j < kept.size(); ++j) {
        cm::JiggleBone& bone = kept[j];
        // Gravity turns a bone by tipMass / (stiffness * length), so this keeps how far the chain hangs.
        bone.tipMass *= (yaw[j].stiffness * yaw[j].length) / (bone.yawStiffness * bone.length);
        bone.yawStiffness = yaw[j].stiffness;
        bone.yawDamping = yaw[j].damping;
        bone.pitchStiffness = pitch[j].stiffness;
        bone.pitchDamping = pitch[j].damping;
        bone.length = yaw[j].length;
    }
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
                      const std::vector<cm::JiggleBone>& jiggles, JiggleChainPlan& plan, std::string* err) {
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

    for (const std::string& head : ordered) {
        const std::string parent = sameScopeParent(head);
        if (!parent.empty() && children[parent].size() == 1)
            continue;

        // Lowercase keys while planning; the stored chain names its bones as the skeleton does.
        JiggleChain chain;
        chain.scope = scopeOf.at(head);
        for (std::string bone = head;;) {
            chain.bones.push_back(bone);
            const auto& next = children[bone];
            if (next.size() != 1)
                break;
            bone = next.front();
        }

        const std::size_t n = chain.bones.size();
        const auto& scope = scopes[chain.scope];
        const std::string& headName = skeleton.at(head).name;
        if (n <= std::size_t(scope.outputBones)) {
            plan.warnings.push_back({chain.scope, scope.label + ": the chain from \"" + headName + "\" has " +
                                                      std::to_string(n) + " bones, not more than Output Bones (" +
                                                      std::to_string(scope.outputBones) + "), so it is left as it is"});
            continue;
        }

        // Distance down the chain to each bone, from their positions alone.
        std::vector<Vector3> origins;
        std::vector<float> arc;
        for (std::size_t i = 0; i < n; ++i) {
            origins.push_back(Origin(skeleton.at(chain.bones[i]).bind));
            arc.push_back(i == 0 ? 0.0f : arc.back() + Length(Sub(origins[i], origins[i - 1])));
        }
        // The last bone covers one average gap. Even steps over the whole then keep the last kept bone short of the
        // last bone, as every other kept bone covers the gap after it.
        const float end = arc.back() * float(n) / float(n - 1);
        const std::size_t m = std::size_t(scope.outputBones);
        std::vector<float> places(m, 0.0f);
        for (std::size_t j = 1; j < m; ++j)
            places[j] = end * float(j) / float(m);
        chain.kept = PickKept(arc, places);

        // Each kept bone moves to its place with its rotation as authored.
        std::vector<matrix3x4> keptBind(m);
        for (std::size_t j = 0; j < m; ++j) {
            const std::string& key = chain.bones[chain.kept[j]];
            keptBind[j] = skeleton.at(key).bind;

            const Vector3 place = PointAlong(origins, arc, places[j]);
            if (Length(Sub(place, origins[chain.kept[j]])) < 1e-4f)
                continue;
            keptBind[j].m[0][3] = place.x;
            keptBind[j].m[1][3] = place.y;
            keptBind[j].m[2][3] = place.z;
            plan.placed.emplace(key, place);
        }

        std::vector<cm::JiggleBone> retuned;
        for (std::size_t j = 0; j < m; ++j) {
            const std::size_t first = chain.kept[j], last = j + 1 < m ? chain.kept[j + 1] : n;
            const std::string& keptName = skeleton.at(chain.bones[first]).name;
            const matrix3x4 toKept = pm::MatrixInvert(keptBind[j]);
            if (plan.placed.count(chain.bones[first])) {
                const matrix3x4 offset = pm::ConcatTransforms(toKept, skeleton.at(chain.bones[first]).bind);
                plan.moved.emplace(chain.bones[first], JiggleChainPlan::Moved{keptName, offset, false});
            }
            for (std::size_t i = first + 1; i < last; ++i) {
                const matrix3x4 offset = pm::ConcatTransforms(toKept, skeleton.at(chain.bones[i]).bind);
                plan.moved.emplace(chain.bones[i], JiggleChainPlan::Moved{keptName, offset, true});
            }

            std::vector<const cm::JiggleBone*> group;
            std::vector<float> reach;
            for (std::size_t i = first; i < last; ++i) {
                group.push_back(jiggleOf.at(chain.bones[i]));
                reach.push_back(end - arc[i]);
            }
            retuned.push_back(RetuneGroup(group, reach, end - places[j]));
        }

        std::vector<const cm::JiggleBone*> authored;
        for (const std::string& bone : chain.bones)
            authored.push_back(jiggleOf.at(bone));
        FitChain(authored, arc, retuned, places, end);
        plan.retuned.insert(plan.retuned.end(), retuned.begin(), retuned.end());

        for (std::string& bone : chain.bones)
            bone = skeleton.at(bone).name;
        plan.chains.push_back(std::move(chain));
    }

    for (const auto& [key, bone] : skeleton)
        if (plan.moved.count(bone.parent))
            plan.children[bone.parent].push_back(bone.name);
    return true;
}

std::vector<EditSkeletonOperation> JiggleChainOperations(const Source& src, const JiggleChainPlan& plan) {
    std::vector<EditSkeletonOperation> ops;
    if (src.numbones == 0)
        return ops;

    const auto has = [&](const std::string& name) {
        const std::string key = Lower(name);
        return std::any_of(src.localBone.begin(), src.localBone.end(),
                           [&](const LocalBone& bone) { return Lower(bone.name) == key; });
    };

    // Kept bones move first, so the weights split onto their new places.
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

    for (const JiggleChain& chain : plan.chains) {
        const std::size_t m = chain.kept.size();
        for (std::size_t j = 0; j < m; ++j) {
            const std::size_t first = chain.kept[j], last = j + 1 < m ? chain.kept[j + 1] : chain.bones.size();
            std::vector<std::string> removed;
            for (std::size_t i = first + 1; i < last; ++i)
                if (has(chain.bones[i]))
                    removed.push_back(chain.bones[i]);
            if (removed.empty())
                continue;

            for (const std::string& bone : removed)
                ops.push_back(Select(bone));

            const bool own = has(chain.bones[first]);
            const bool next = j + 1 < m && has(chain.bones[last]);
            EditSkeletonOperation op;
            if (own && next) {
                op.kind = SkeletonOperation::SplitLinearTo;
                op.targets = {chain.bones[first], chain.bones[last]};
                op.smoothness = 1.0f;
            } else if (own || next) {
                op.kind = SkeletonOperation::MergeTo;
                op.name = chain.bones[own ? first : last];
            } else {
                op.kind = SkeletonOperation::CollapseBone;
            }
            ops.push_back(op);
        }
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
