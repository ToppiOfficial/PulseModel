// ikrules.cpp - IK chains, locks and rules, footsteps and the two-bone solver.

#include "compile/stages.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

// Rodrigues rotation taking unit `from` onto unit `to`. Antiparallel picks an
// arbitrary perpendicular axis - the 180 flip is well defined, the plane is not.
static matrix3x4 RotationBetween(const Vector3& from, const Vector3& to) {
    Vector3 axis = CrossProduct(from, to);
    float s = pm::VectorNormalize(axis);
    float c = DotProduct(from, to);
    if (s < 1e-6f) {
        if (c > 0.0f)
            return matrix3x4{}; // identity
        axis = fabsf(from.x) < 0.9f ? CrossProduct(from, Vector3{1, 0, 0})
                                    : CrossProduct(from, Vector3{0, 1, 0});
        pm::VectorNormalize(axis);
        s = 0.0f;
        c = -1.0f;
    }
    const float t = 1.0f - c;
    matrix3x4 r;
    r.m[0][0] = t * axis.x * axis.x + c;
    r.m[0][1] = t * axis.x * axis.y - s * axis.z;
    r.m[0][2] = t * axis.x * axis.z + s * axis.y;
    r.m[1][0] = t * axis.x * axis.y + s * axis.z;
    r.m[1][1] = t * axis.y * axis.y + c;
    r.m[1][2] = t * axis.y * axis.z - s * axis.x;
    r.m[2][0] = t * axis.x * axis.z - s * axis.y;
    r.m[2][1] = t * axis.y * axis.z + s * axis.x;
    r.m[2][2] = t * axis.z * axis.z + c;
    r.m[0][3] = r.m[1][3] = r.m[2][3] = 0.0f;
    return r;
}

// A frame with X along `aim` and Z as close to `up` as that allows.
static matrix3x4 AimFrame(const Vector3& aim, const Vector3& up) {
    Vector3 side = CrossProduct(up, aim);
    pm::VectorNormalize(side);

    matrix3x4 frame;
    MatrixSetColumn(aim, 0, frame);
    MatrixSetColumn(side, 1, frame);
    MatrixSetColumn(CrossProduct(aim, side), 2, frame);
    MatrixSetColumn({0, 0, 0}, 3, frame);
    return frame;
}

// Turn a bone in place so that `from` points along `to`. The roll keeps its Z axis as close to
// where it was as it can, like stock studiomdl.
static void AimBone(matrix3x4& boneToWorld, Vector3 from, Vector3 to) {
    if (pm::VectorNormalize(from) < 1e-6f || pm::VectorNormalize(to) < 1e-6f)
        return;

    const Vector3 up = MatrixGetColumn(boneToWorld, 2);
    const bool alongUp = std::max(fabsf(DotProduct(from, up)), fabsf(DotProduct(to, up))) > 0.9999f;
    const matrix3x4 turn =
        alongUp ? RotationBetween(from, to)
                : pm::ConcatTransforms(AimFrame(to, up), pm::MatrixInvert(AimFrame(from, up)));

    const Vector3 origin = MatrixGetColumn(boneToWorld, 3);
    boneToWorld = pm::ConcatTransforms(turn, boneToWorld);
    MatrixSetColumn(origin, 3, boneToWorld);
}

// Two-bone analytic IK: rotate thigh + knee so the end bone lands on `target`, keeping both
// segment lengths and the direction the knee bends. The end bone keeps its own rotation.
bool SolveTwoBoneIK(int iThigh, int iKnee, int iFoot, const Vector3& target,
                    std::vector<matrix3x4>& boneToWorld) {
    const Vector3 thigh = MatrixGetColumn(boneToWorld[iThigh], 3);
    const Vector3 knee = MatrixGetColumn(boneToWorld[iKnee], 3);
    const Vector3 foot = MatrixGetColumn(boneToWorld[iFoot], 3);

    const float l1 = VectorLength(VecSub(knee, thigh));
    const float l2 = VectorLength(VecSub(foot, knee));
    if (l1 < 1e-4f || l2 < 1e-4f)
        return false;

    Vector3 dir = VecSub(target, thigh);
    float dist = pm::VectorNormalize(dir);
    if (dist < 1e-4f)
        return false;
    // hold the target inside the reachable annulus, backed off so the knee
    // never locks dead straight (a straight leg has no bend plane left)
    dist = std::max(dist, std::max(fabsf(l1 - l2) * 1.01f, 0.01f));
    dist = std::min(dist, (l1 + l2) * 0.9998f);

    // bend direction: from where a straight leg would hold the knee to where it is. A straight
    // leg has none and bends towards where the knee sits off the new leg.
    Vector3 leg = VecSub(foot, thigh);
    pm::VectorNormalize(leg);
    Vector3 bend = VecSub(knee, {thigh.x + leg.x * l1, thigh.y + leg.y * l1, thigh.z + leg.z * l1});
    if (VectorLength(bend) < l1 * 1e-3f)
        bend = VecSub(knee, thigh);

    const float along = DotProduct(bend, dir);
    bend = {bend.x - dir.x * along, bend.y - dir.y * along, bend.z - dir.z * along};
    if (pm::VectorNormalize(bend) < 1e-4f) {
        bend = fabsf(dir.x) < 0.9f ? CrossProduct(dir, Vector3{1, 0, 0})
                                   : CrossProduct(dir, Vector3{0, 1, 0});
        pm::VectorNormalize(bend);
    }

    // law of cosines: the knee sits `a` along the axis and `h` off it
    const float a = (dist * dist + l1 * l1 - l2 * l2) / (2.0f * dist);
    const float h = sqrtf(std::max(0.0f, l1 * l1 - a * a));
    const Vector3 newKnee{thigh.x + dir.x * a + bend.x * h, thigh.y + dir.y * a + bend.y * h,
                          thigh.z + dir.z * a + bend.z * h};
    const Vector3 newFoot{thigh.x + dir.x * dist, thigh.y + dir.y * dist,
                          thigh.z + dir.z * dist};

    AimBone(boneToWorld[iThigh], VecSub(knee, thigh), VecSub(newKnee, thigh));
    AimBone(boneToWorld[iKnee], VecSub(foot, knee), VecSub(newFoot, newKnee));
    MatrixSetColumn(newKnee, 3, boneToWorld[iKnee]);
    MatrixSetColumn(newFoot, 3, boneToWorld[iFoot]);
    return true;
}

// solveBone: write one solved world transform back as a parent-relative keyframe.
void SolveBone(CompiledModel& m, Anim& panim, int iFrame, int iBone,
               const std::vector<matrix3x4>& boneToWorld) {
    const int iParent = m.bones[iBone].parent;
    iFrame = iFrame % panim.numframes;
    if (iParent == -1) {
        pm::MatrixAngles(boneToWorld[iBone], panim.sanim[iFrame][iBone].rot,
                         panim.sanim[iFrame][iBone].pos);
        return;
    }
    const matrix3x4 local =
        pm::ConcatTransforms(pm::MatrixInvert(boneToWorld[iParent]), boneToWorld[iBone]);
    pm::MatrixAngles(local, panim.sanim[iFrame][iBone].rot, panim.sanim[iFrame][iBone].pos);
}

// fixupIKErrors (`ikfixup`): bake the correction into the keyframes - pin the
// chain's end bone where it sat at the contact frame, offset by whatever motion
// an earlier walkframe extracted, and re-solve the chain to reach it.
static void FixupIkErrors(Ctx& ctx, Anim& panim, IkRule rule) {
    CompiledModel& m = *ctx.out;
    if (panim.numframes <= 1)
        return;
    // only ground-style rules plant the foot; other types bake nothing.
    if (rule.type != 3 && rule.type != 2) // IK_GROUND / IK_WORLD
        return;

    if (rule.start == 0 && rule.peak == 0 && rule.tail == 0 && rule.end == 0) {
        rule.tail = panim.numframes - 1;
        rule.end = panim.numframes - 1;
    }
    // unwrap a range authored across the loop point
    if (rule.start < 0) rule.start = 0;
    if (rule.peak < rule.start) rule.peak += panim.numframes - 1;
    if (rule.tail < rule.peak) rule.tail += panim.numframes - 1;
    if (rule.end < rule.tail) rule.end += panim.numframes - 1;
    if (rule.contact < 0) rule.contact = rule.peak;

    const IkChain& chain = m.ikchains[rule.chain];
    std::vector<matrix3x4> boneToWorld;
    CalcBoneTransforms(ctx, panim, rule.contact, boneToWorld);
    const Vector3 footfall = MatrixGetColumn(boneToWorld[chain.link[2].bone], 3);

    const bool looping = (panim.flags & STUDIO_LOOPING) != 0;
    float worstMiss = 0.0f;
    int worstFrame = 0;
    for (int t = rule.start; t <= rule.end; t++) {
        if (t >= panim.numframes && !looping)
            break;

        // stock studiomdl throws this ramp away (it scores frame numbers against a cycle-space
        // weight, so every frame reads 0) and hard-locks at 1.0. Score it in frame space instead,
        // like every other range in this file.
        float s = 1.0f;
        if (t < rule.peak && rule.peak > rule.start)
            s = static_cast<float>(t - rule.start) / (rule.peak - rule.start);
        else if (t > rule.tail && rule.end > rule.tail)
            s = static_cast<float>(rule.end - t) / (rule.end - rule.tail);
        s = 3 * s * s - 2 * s * s * s;
        if (s <= 0.0f)
            continue;

        CalcBoneTransforms(ctx, panim, t, boneToWorld);
        const Vector3 orig = MatrixGetColumn(boneToWorld[chain.link[2].bone], 3);
        const Vector3 move = CalcMovement(panim, t, rule.contact);
        const Vector3 pos{(footfall.x + move.x) * s + orig.x * (1.0f - s),
                          (footfall.y + move.y) * s + orig.y * (1.0f - s),
                          (footfall.z + move.z) * s + orig.z * (1.0f - s)};

        if (!SolveTwoBoneIK(chain.link[0].bone, chain.link[1].bone, chain.link[2].bone, pos,
                            boneToWorld))
            continue;
        // the solve clamps a target the leg cannot reach, so the foot lands
        // short - that is an authoring error (range longer than the stride)
        const Vector3 got = MatrixGetColumn(boneToWorld[chain.link[2].bone], 3);
        const float miss = VectorLength(VecSub(got, pos));
        if (miss > worstMiss) {
            worstMiss = miss;
            worstFrame = t;
        }
        SolveBone(m, panim, t, chain.link[0].bone, boneToWorld);
        SolveBone(m, panim, t, chain.link[1].bone, boneToWorld);
        SolveBone(m, panim, t, chain.link[2].bone, boneToWorld);
    }

    // a miss under a few units is the normal edge-of-stride reach limit
    if (worstMiss > 4.0f)
        pulse::diag::Warnf("ikfixup \"%s\" chain \"%s\": target out of reach by %.1f units "
                    "at frame %d - the range is longer than the chain can hold\n",
                    panim.name.c_str(), chain.name.c_str(), worstMiss, worstFrame);
}

// ---------------------------------------------------------------------------
// LinkIKChains: resolve chain links against the final bone table.
// link[2] = named end bone, link[1]/link[0] = its parents.
// ---------------------------------------------------------------------------
bool LinkIKChains(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    m.ikchains = ctx.in->ikchains;

    for (IkChain& chain : m.ikchains) {
        int k = FindGlobalBone(m, chain.bonename);
        if (k == -1) {
            if (err) *err = "unknown bone '" + chain.bonename + "' in ikchain '" + chain.name + "'";
            return false;
        }
        chain.link[2].bone = k;
        m.bones[k].flags |= BONE_USED_BY_ATTACHMENT;

        k = m.bones[k].parent;
        if (k == -1) {
            if (err) *err = "ikchain '" + chain.name + "' too close to root, no parent knee/elbow";
            return false;
        }
        chain.link[1].bone = k;
        m.bones[k].flags |= BONE_USED_BY_ATTACHMENT;

        k = m.bones[k].parent;
        if (k == -1) {
            if (err) *err = "ikchain '" + chain.name + "' too close to root, no parent hip/shoulder";
            return false;
        }
        chain.link[0].bone = k;
        m.bones[k].flags |= BONE_USED_BY_ATTACHMENT;
    }
    return true;
}

// LinkIKLocks: resolve autoplay locks + per-sequence iklocks by chain name.
bool LinkIKLocks(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    m.ikautoplaylocks = ctx.in->ikautoplaylocks;

    auto resolve = [&](IkLock& lock, const char* what) -> bool {
        for (size_t j = 0; j < m.ikchains.size(); j++) {
            if (_stricmp(m.ikchains[j].name.c_str(), lock.name.c_str()) == 0) {
                lock.chain = static_cast<int>(j);
                return true;
            }
        }
        if (err) *err = std::string("unknown chain '") + lock.name + "' in " + what;
        return false;
    };

    for (IkLock& lock : m.ikautoplaylocks)
        if (!resolve(lock, "ikautoplaylock"))
            return false;
    for (Sequence& seq : m.sequences)
        for (IkLock& lock : seq.iklocks)
            if (!resolve(lock, "sequence iklock"))
                return false;
    return true;
}

// ---------------------------------------------------------------------------
// limitIKChainLength: accumulate an automatic knee direction when the
// chain has no authored knee AND some frame has a nearly straight leg.
// ---------------------------------------------------------------------------
void LimitIKChainLength(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    std::vector<matrix3x4> boneToWorld;

    for (IkChain& chain : m.ikchains) {
        bool needsFixup = false;
        bool hasKnees = false;

        Vector3 kneeDir = chain.link[0].kneeDir;
        if (VectorLength(kneeDir) > 0.0f) {
            hasKnees = true;
        } else {
            for (Anim& panim : m.anims) {
                if (panim.flags & STUDIO_DELTA)
                    continue;
                if (panim.flags & STUDIO_HIDDEN)
                    continue;

                for (int j = 0; j < panim.numframes; j++) {
                    CalcBoneTransforms(ctx, panim, j, boneToWorld);

                    Vector3 worldThigh = MatrixGetColumn(boneToWorld[chain.link[0].bone], 3);
                    Vector3 worldKnee = MatrixGetColumn(boneToWorld[chain.link[1].bone], 3);
                    Vector3 worldFoot = MatrixGetColumn(boneToWorld[chain.link[2].bone], 3);

                    Vector3 kneeThigh{worldKnee.x - worldThigh.x, worldKnee.y - worldThigh.y,
                                      worldKnee.z - worldThigh.z};
                    Vector3 footKnee{worldFoot.x - worldKnee.x, worldFoot.y - worldKnee.y,
                                     worldFoot.z - worldKnee.z};
                    Vector3 footThigh{worldFoot.x - worldThigh.x, worldFoot.y - worldThigh.y,
                                      worldFoot.z - worldThigh.z};
                    float l1 = VectorLength(kneeThigh);
                    float l2 = VectorLength(footKnee);
                    float l3 = VectorLength(footThigh);

                    Vector3 ikHalf{(worldFoot.x + worldThigh.x) * 0.5f,
                                   (worldFoot.y + worldThigh.y) * 0.5f,
                                   (worldFoot.z + worldThigh.z) * 0.5f};
                    Vector3 ikKneeDir{worldKnee.x - ikHalf.x, worldKnee.y - ikHalf.y,
                                      worldKnee.z - ikHalf.z};
                    pm::VectorNormalize(ikKneeDir);

                    // leg too straight to figure out knee?
                    if (l3 > (l1 + l2) * 0.999f) {
                        needsFixup = true;
                    } else {
                        // rotate knee into local space
                        Vector3 tmp =
                            pm::VectorIRotate(ikKneeDir, boneToWorld[chain.link[0].bone]);
                        Vector3 thighKnee{worldThigh.x - worldKnee.x, worldThigh.y - worldKnee.y,
                                          worldThigh.z - worldKnee.z};
                        Vector3 footKnee2{worldFoot.x - worldKnee.x, worldFoot.y - worldKnee.y,
                                          worldFoot.z - worldKnee.z};
                        float bend =
                            ((DotProduct(thighKnee, footKnee2) / (l1 * l3)) + 1) / 2.0f;
                        kneeDir.x += tmp.x * bend;
                        kneeDir.y += tmp.y * bend;
                        kneeDir.z += tmp.z * bend;
                        hasKnees = true;
                    }
                }
            }
        }

        if (!needsFixup)
            continue;
        if (!hasKnees) {
            pulse::diag::Warnf("ik rules for %s but no clear knee direction\n",
                    chain.name.c_str());
            continue;
        }

        pm::VectorNormalize(kneeDir);
        chain.link[0].kneeDir = kneeDir;
    }
}

// Wrap a frame index into the cyclic range [0, numframes-1).
static int WrapFrame(int f, int numframes) {
    int n = numframes - 1;
    if (n <= 0)
        return 0;
    f %= n;
    if (f < 0)
        f += n;
    return f;
}

// Detect numSteps foot-contact intervals from a per-frame foot height curve. Returns {firstFrame,
// belowFrameCount} per contact, or empty + *err on failure. Clean-room reimplementation of stock
// studiomdl autosteps detector.
static std::vector<std::pair<int, int>> DetectFootsteps(const std::vector<float>& footZ, int numSteps,
                                                 std::string* err) {
    const float kGrid = 0.3f;     // quantization step, kills jitter
    const float kFailsafe = 1.0f; // stop crawling once >1u above the lowest
    std::vector<std::pair<int, int>> out;
    const int n = static_cast<int>(footZ.size());
    if (numSteps <= 0 || n < 2) {
        if (err) *err = "need at least one step and two frames";
        return out;
    }

    // quantize to a grid; track the apex frame as the scan/wrap origin so no
    // contact straddles the array seam (the apex is always above any threshold).
    std::vector<float> q(n);
    int apex = 0;
    for (int i = 0; i < n; i++) {
        q[i] = footZ[i] - std::fmod(footZ[i], kGrid);
        if (footZ[i] > footZ[apex])
            apex = i;
    }
    std::vector<float> sorted = q;
    std::sort(sorted.begin(), sorted.end());
    const float lowest = sorted.front();

    // crawl a threshold upward; keep the highest level still crossed exactly
    // 2*numSteps times (down + up per contact).
    const int want = numSteps * 2;
    int chosen = -1;
    for (int c = 0; c < n; c++) {
        const float h = sorted[c];
        if (h > lowest + kFailsafe)
            break;
        int crossings = 0;
        for (int k = 0; k < n; k++) {
            const bool a = q[(apex + k) % n] > h;
            const bool b = q[(apex + k + 1) % n] > h;
            if (a != b)
                crossings++;
        }
        if (crossings == want)
            chosen = c;
    }
    if (chosen == -1) {
        if (err) *err = "Failed to detect exactly " + std::to_string(numSteps) + " footsteps";
        return out;
    }

    // extract intervals at the chosen threshold: a downward crossing opens on
    // the last above-line frame, an upward crossing closes.
    const float h = sorted[chosen];
    int start = -1, len = 0;
    for (int k = 0; k < n; k++) {
        const int ia = (apex + k) % n;
        const int ib = (apex + k + 1) % n;
        if (q[ia] > h && q[ib] <= h) {
            start = ia;
            len = 0;
        }
        if (start != -1 && q[ib] <= h)
            len++;
        if (start != -1 && q[ia] <= h && q[ib] > h) {
            out.push_back({start, len});
            start = -1;
        }
    }
    if (static_cast<int>(out.size()) != numSteps) {
        if (err) *err = "Failed to detect exactly " + std::to_string(numSteps) + " footsteps";
        out.clear();
    }
    return out;
}

// Expand each `autosteps` rule on an anim into one footstep rule per detected
// contact, in place, before the frame-range cascade runs.
static bool ExpandAutosteps(Ctx& ctx, Anim& panim, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (size_t j = 0; j < panim.ikrules.size();) {
        if (!panim.ikrules[j].autosteps) {
            j++;
            continue;
        }
        const IkRule base = panim.ikrules[j];
        if (panim.numframes < 2) {
            if (err) *err = "ikrule autosteps in \"" + panim.name + "\": needs multiple frames";
            return false;
        }
        const int bone = FindGlobalBone(m, base.bonename);
        if (bone == -1) {
            if (err) *err = "unknown foot bone '" + base.bonename + "' in ikrule autosteps";
            return false;
        }

        std::vector<float> footZ(panim.numframes);
        std::vector<matrix3x4> boneToWorld;
        for (int f = 0; f < panim.numframes; f++) {
            CalcBoneTransforms(ctx, panim, f, boneToWorld);
            footZ[f] = MatrixGetColumn(boneToWorld[bone], 3).z;
        }

        std::string derr;
        std::vector<std::pair<int, int>> downs = DetectFootsteps(footZ, base.autostepsCount, &derr);
        if (downs.empty()) {
            if (err) *err = "ikrule autosteps in \"" + panim.name + "\": " + derr;
            return false;
        }

        std::vector<IkRule> steps;
        for (const std::pair<int, int>& d : downs) {
            IkRule r = base;
            r.autosteps = false;
            r.autostepsCount = 0;
            r.bonename.clear(); // IK_GROUND drives the chain, not this bone
            const int fd = d.first, len = d.second;
            r.start = WrapFrame(fd, panim.numframes);
            r.peak = WrapFrame(fd + static_cast<int>(len * 0.2f), panim.numframes);
            r.tail = WrapFrame(fd + static_cast<int>(len * 0.8f), panim.numframes);
            r.end = WrapFrame(fd + len, panim.numframes);
            steps.push_back(std::move(r));
        }
        panim.ikrules.erase(panim.ikrules.begin() + j);
        panim.ikrules.insert(panim.ikrules.begin() + j, steps.begin(), steps.end());
        j += steps.size();
    }
    return true;
}

#ifndef NDEBUG
// Self-check: two clean contacts must resolve to two intervals at the frames
// just before each dip. Runs once at startup in debug builds.
namespace {
struct AutostepsSelfCheck {
    AutostepsSelfCheck() {
        std::vector<float> z(20, 10.0f);
        for (int i = 3; i <= 6; i++) z[i] = 0.0f;
        for (int i = 13; i <= 16; i++) z[i] = 0.0f;
        std::string e;
        std::vector<std::pair<int, int>> d = DetectFootsteps(z, 2, &e);
        assert(d.size() == 2 && e.empty());
        assert(d[0].first == 2 && d[0].second == 4);
        assert(d[1].first == 12 && d[1].second == 4);
    }
} g_autostepsSelfCheck;
} // namespace
#endif

// Fills in the unset (-1) frames of an IK rule from the ones that are given.
static void DefaultIkRuleRange(IkRule& r, int numframes) {
    const int last = numframes - 1;

    if (r.start == 0 && r.peak == 0 && r.tail == 0 && r.end == 0)
        r.tail = r.end = last;

    if (r.start != -1 && r.peak == -1 && r.tail == -1 && r.end != -1)
        r.peak = r.tail = (r.start + r.end) / 2;
    if (r.start != -1 && r.peak == -1 && r.tail != -1)
        r.peak = (r.start + r.tail) / 2;
    if (r.peak != -1 && r.tail == -1 && r.end != -1)
        r.tail = (r.peak + r.end) / 2;

    if (r.peak == -1)
        r.start = r.peak = 0;
    if (r.tail == -1)
        r.tail = r.end = last;
    if (r.contact == -1)
        r.contact = r.peak;
}

// The rule before (step -1) or after (+1) `index` on the same chain, wrapping around the
// list; the rule itself when it is alone on its chain.
static IkRule* NeighborOnChain(std::vector<IkRule>& rules, int index, int step) {
    const int count = static_cast<int>(rules.size());

    for (int i = 1; i < count; ++i) {
        IkRule& candidate = rules[(index + step * i + count) % count];
        if (candidate.chain == rules[index].chain)
            return &candidate;
    }
    return &rules[index];
}

// Places the boundary between two consecutive rules on one chain: writes right.start and
// left.end. Rules on the same slot split the gap evenly across the clip's loop point.
static void BridgeIkRuleGap(IkRule& left, IkRule& right, int numframes) {
    const int cycle = numframes - 1;

    if (left.slot != right.slot) {
        right.start = left.tail;
        left.end = right.peak;
        return;
    }

    const int gap = (right.peak < left.tail) ? left.tail - right.peak : left.tail - right.peak + cycle;
    right.start = (right.peak + gap / 2 + numframes / 2) % cycle;
    left.end = (right.start + cycle) % cycle;
}

// Frames must rise start <= peak <= tail <= end; a rule that wraps past the loop point
// is lifted by one cycle.
static void UnwrapIkRuleRange(IkRule& r, int numframes) {
    const int cycle = numframes - 1;
    int* ordered[] = {&r.start, &r.peak, &r.tail, &r.end};

    for (int i = 1; i < 4; ++i)
        if (*ordered[i] < *ordered[i - 1])
            *ordered[i] += cycle;

    if (r.contact < r.start)
        r.contact += cycle;
}

static float SmoothStep(float s) {
    return 3 * s * s - 2 * s * s * s;
}

static Vector3 MixVectors(const Vector3& a, const Vector3& b, float t) {
    return {a.x * (1 - t) + b.x * t, a.y * (1 - t) + b.y * t, a.z * (1 - t) + b.z * t};
}

// A rule that reads the clip past its last frame is only valid on one that loops.
static bool CheckIkRuleFrame(const Anim& panim, int frame, std::string* err) {
    const bool wraps = (panim.flags & STUDIO_LOOPING) && panim.numframes > 1;
    if (frame < panim.numframes || wraps)
        return true;

    if (err)
        *err = "ikrule in \"" + panim.name + "\" needs frame " + std::to_string(frame) + ", but " +
               std::to_string(panim.numframes - 1) + " is the last one and the animation does not loop";
    return false;
}

// ---------------------------------------------------------------------------
// ProcessIKRules minus localhierarchy. Rules were attached to anims at input-build time; autosteps
// rules fan out first via ExpandAutosteps.
// ---------------------------------------------------------------------------
bool ProcessIKRules(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    // `ikfixup` bakes here, not at its position in the command list: stock studiomdl no-ops the
    // command during processAnimations so the bake sees the finished clip, motion extraction
    // included.
    for (Anim& panim : m.anims)
        for (const AnimCmd& cmd : panim.cmds)
            if (cmd.kind == AnimCmd::IkFixup) {
                if (!CheckIkRuleFrame(panim, std::max(cmd.ikfixup.contact, cmd.ikfixup.peak), err))
                    return false;
                FixupIkErrors(ctx, panim, cmd.ikfixup);
            }

    for (Anim& panim : m.anims)
        if (!ExpandAutosteps(ctx, panim, err))
            return false;

    for (size_t iAnim = 0; iAnim < m.anims.size(); iAnim++) {
        Anim& panim = m.anims[iAnim];

        if (panim.ikrules.size() > static_cast<size_t>(lim::kMaxIkRules)) {
            if (err) *err = "Too many IK rules in " + panim.name;
            return false;
        }

        src::SourceAnim* pSourceAnim =
            panim.src ? src::FindSourceAnim(*panim.src, panim.animationname.c_str()) : nullptr;

        for (size_t j = 0; j < panim.ikrules.size(); j++) {
            IkRule* pRule = &panim.ikrules[j];

            DefaultIkRuleRange(*pRule, panim.numframes);

            // A rule with no explicit start/end borrows it from its neighbours on the chain.
            const int ruleIndex = static_cast<int>(j);
            if (pRule->start == -1) {
                IkRule* prev = NeighborOnChain(panim.ikrules, ruleIndex, -1);
                BridgeIkRuleGap(*prev, *pRule, panim.numframes);
            }
            if (pRule->end == -1) {
                IkRule* next = NeighborOnChain(panim.ikrules, ruleIndex, +1);
                BridgeIkRuleGap(*pRule, *next, panim.numframes);
            }

            UnwrapIkRuleRange(*pRule, panim.numframes);

            // release and unlatch rules store no pose, and usesource clamps to the source clip
            const bool readsClip = pRule->type != 4 && pRule->type != 6 && !pRule->usesource;
            if (readsClip && !CheckIkRuleFrame(panim, std::max(pRule->end, pRule->contact), err))
                return false;

            // The error track spans start..end, plus two spare frames when it runs past the clip.
            const int errorFrames =
                pRule->end - pRule->start + 1 + (pRule->end >= panim.numframes ? 2 : 0);
            pRule->errorData.error.clear();
            pRule->errorData.error.resize(errorFrames);

            // A sequence-driven rule samples the sequence that owns this animation.
            int nSeq = 0;
            if (pRule->usesequence) {
                const int seqCount = static_cast<int>(m.sequences.size());
                while (nSeq < seqCount &&
                       !(!m.sequences[nSeq].animIndices.empty() &&
                         m.sequences[nSeq].animIndices[0] == static_cast<int>(iAnim)))
                    ++nSeq;
            }

            // `usesource` samples the raw source clip, which a bind-pose (or
            // otherwise file-less) animation does not have
            if (pRule->usesource && !pSourceAnim) {
                if (err)
                    *err = "ikrule usesource in \"" + panim.name +
                           "\": the animation has no source file";
                return false;
            }

            std::vector<matrix3x4> boneToWorld;

            // Pose at frame t. Source-driven rules read sourceFrame of the clip instead;
            // rawSource skips the clip's scale, adjust and rotation.
            auto samplePose = [&](int t, int sourceFrame, bool rawSource) {
                if (pRule->usesequence) {
                    CalcSeqTransforms(ctx, nSeq, t, boneToWorld);
                    return;
                }
                if (!pRule->usesource) {
                    CalcBoneTransforms(ctx, panim, t, boneToWorld);
                    return;
                }

                float scale = panim.ignorescale ? panim.scale / ctx.in->scale : panim.scale;
                Vector3 adjust = panim.adjust;
                RadianEuler rotation = panim.rotation;
                if (rawSource) {
                    scale = 1.0f;
                    adjust = Vector3{0, 0, 0};
                    rotation = RadianEuler{0, 0, 0};
                }

                std::vector<matrix3x4> rawPose;
                BuildRawTransforms(panim.src, pSourceAnim,
                                   sourceFrame + panim.startframe - pSourceAnim->startframe, scale,
                                   adjust, rotation, rawPose);
                TranslateAnimationSource(ctx, panim.src, rawPose, boneToWorld);
            };

            auto lookupRuleBone = [&]() {
                pRule->bone = FindGlobalBone(m, pRule->bonename);
                if (pRule->bone != -1)
                    return true;

                if (err) *err = "unknown bone '" + pRule->bonename + "' in ikrule";
                return false;
            };

            // Error of the bone's current pose against the rule's target (pos + q),
            // stored as frame k of the track.
            auto storeError = [&](int k, const Vector3& pos, int bone) {
                RadianEuler targetAngles;
                pm::QuaternionAngles(pRule->q, targetAngles);

                matrix3x4 target;
                pm::AngleMatrix(targetAngles, pos, target);

                const matrix3x4 error = pm::ConcatTransforms(pm::MatrixInvert(target), boneToWorld[bone]);
                pm::MatrixAngles(error, pRule->errorData.error[k].q, pRule->errorData.error[k].pos);
            };

            // Target position carried along with the motion extracted from the clip.
            auto targetAt = [&](int t) {
                const Vector3 move = CalcMovement(panim, t, pRule->contact);
                return Vector3{pRule->pos.x + move.x, pRule->pos.y + move.y, pRule->pos.z + move.z};
            };

            int chainBone = -1;

            switch (pRule->type) {
            case 1: { // IK_SELF
                chainBone = m.ikchains[pRule->chain].link[2].bone;
                if (pRule->bonename.empty()) {
                    pRule->bone = -1;
                } else if (!lookupRuleBone()) {
                    return false;
                }

                for (int k = 0; k < errorFrames; k++) {
                    const int t = pRule->start + k;
                    samplePose(t, t, false);

                    matrix3x4 local = boneToWorld[chainBone];
                    if (pRule->bone != -1)
                        local = pm::ConcatTransforms(pm::MatrixInvert(boneToWorld[pRule->bone]), local);

                    pm::MatrixAngles(local, pRule->errorData.error[k].q,
                                     pRule->errorData.error[k].pos);
                }
                break;
            }
            case 5: { // IK_ATTACHMENT
                chainBone = m.ikchains[pRule->chain].link[2].bone;
                if (pRule->bonename.empty()) {
                    if (pRule->bone != -1)
                        pRule->bone = chainBone;
                } else if (!lookupRuleBone()) {
                    return false;
                }

                // The target is the named bone's pose at the contact frame.
                if (pRule->bone != -1) {
                    CalcBoneTransforms(ctx, panim, pRule->contact, boneToWorld);
                    pm::MatrixAngles(boneToWorld[pRule->bone], pRule->q, pRule->pos);
                }

                for (int k = 0; k < errorFrames; k++) {
                    const int t = pRule->start + k;
                    samplePose(t, t, true);
                    storeError(k, targetAt(t), chainBone);
                }
                break;
            }
            case 3: { // IK_GROUND
                chainBone = m.ikchains[pRule->chain].link[2].bone;
                samplePose(pRule->contact, pRule->contact, false);

                // Plant the target under the chain's centre at the contact frame.
                Vector3 footfall =
                    pm::VectorTransform(m.ikchains[pRule->chain].center, boneToWorld[chainBone]);
                footfall.z = pRule->floor;
                pRule->pos = footfall;
                pRule->q = Quaternion{0, 0, 0, 1};

                for (int k = 0; k < errorFrames; k++) {
                    const int t = pRule->start + k;
                    samplePose(t, pRule->contact, false);

                    Vector3 target = targetAt(t);
                    Vector3 current =
                        pm::VectorTransform(m.ikchains[pRule->chain].center, boneToWorld[chainBone]);
                    current.z = target.z;

                    // Ease from the planted target to the live pose outside the held range.
                    if (t < pRule->start || t >= pRule->end) {
                        target = current;
                    } else if (t < pRule->peak) {
                        const float s = static_cast<float>(pRule->peak - t) / (pRule->peak - pRule->start);
                        target = MixVectors(target, current, SmoothStep(s));
                    } else if (t > pRule->tail) {
                        const float s = static_cast<float>(t - pRule->tail) / (pRule->end - pRule->tail);
                        target = MixVectors(target, current, SmoothStep(s));
                    }

                    storeError(k, target, chainBone);
                }
                break;
            }
            case 4: // IK_RELEASE
            case 6: // IK_UNLATCH
                pRule->errorData.error.clear();
                break;
            }
        }
    }

    // auto IK_RELEASE
    for (Anim& panim : m.anims) {
        if ((panim.flags & STUDIO_DELTA) || panim.noAutoIK)
            continue;
        if (panim.weight.empty())
            continue;

        std::vector<int> count(m.ikchains.size(), 0);
        for (const IkRule& r : panim.ikrules)
            count[r.chain]++;

        for (size_t j = 0; j < m.ikchains.size(); j++) {
            if (count[j] == 0 && panim.weight[m.ikchains[j].link[2].bone] > 0.0f) {
                IkRule rule;
                rule.chain = static_cast<int>(j);
                rule.slot = static_cast<int>(j);
                rule.type = 4; // IK_RELEASE
                rule.start = 0;
                rule.peak = 0;
                rule.tail = panim.numframes - 1;
                rule.end = panim.numframes - 1;
                panim.ikrules.push_back(std::move(rule));
            }
        }
    }

    // realign IK across the blend grid
    for (Sequence& seq : m.sequences) {
        for (int a : seq.animIndices)
            if (a >= 0)
                seq.numikrules =
                    seq.numikrules > static_cast<int>(m.anims[a].ikrules.size())
                        ? seq.numikrules
                        : static_cast<int>(m.anims[a].ikrules.size());

        if (seq.animIndices.empty() || seq.animIndices[0] < 0)
            continue;
        Anim& panim1 = m.anims[seq.animIndices[0]];
        for (int a : seq.animIndices) {
            if (a < 0) continue;
            Anim& panim2 = m.anims[a];
            if (panim1.ikrules.size() != panim2.ikrules.size()) {
                pulse::diag::Warnf("%s - mismatched number of IK rules: \"%s\" \"%s\"\n",
                        seq.name.c_str(), panim1.name.c_str(), panim2.name.c_str());
                Anim& from = (panim1.ikrules.size() > panim2.ikrules.size()) ? panim1 : panim2;
                Anim& to = (panim1.ikrules.size() > panim2.ikrules.size()) ? panim2 : panim1;
                size_t oldCount = to.ikrules.size();
                to.ikrules.resize(from.ikrules.size());
                for (size_t n = oldCount; n < from.ikrules.size(); n++) {
                    to.ikrules[n].type = from.ikrules[n].type;
                    to.ikrules[n].chain = from.ikrules[n].chain;
                    to.ikrules[n].slot = from.ikrules[n].slot;
                }
            }
            for (size_t n = 0; n < panim1.ikrules.size(); n++) {
                if (panim1.ikrules[n].type != panim2.ikrules[n].type ||
                    panim1.ikrules[n].chain != panim2.ikrules[n].chain ||
                    panim1.ikrules[n].slot != panim2.ikrules[n].slot) {
                    if (err) *err = seq.name + " - mismatched IK rule " + std::to_string(n);
                    return false;
                }
            }
        }
        for (int a : seq.animIndices) {
            if (a < 0) continue;
            for (size_t n = 0; n < m.anims[a].ikrules.size(); n++)
                m.anims[a].ikrules[n].index = static_cast<int>(n);
        }
    }
    return true;
}

} // namespace pulse::compile::detail
