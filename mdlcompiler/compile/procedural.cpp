// procedural.cpp - jiggle, driver and aim-at bones, and jiggle chain optimizing.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "compile/jigglechains.h"
#include "compile/triggerfit.h"

namespace pulse::compile::detail {

// A .vrd may drop the skeleton's dotted namespace, so "Bip01_R_Thigh" resolves
// "ValveBiped.Bip01_R_Thigh". $driverbone/$driveraimat stay strict.
bool ProcBoneNameMatches(const std::string& name, const std::string& bonename, bool strict) {
    if (_stricmp(bonename.c_str(), name.c_str()) == 0)
        return true;
    if (strict || name.empty() || bonename.size() <= name.size())
        return false;
    const size_t off = bonename.size() - name.size();
    return bonename[off - 1] == '.' &&
           _stricmp(bonename.c_str() + off, name.c_str()) == 0;
}

int FindProcBone(const CompiledModel& m, const std::string& name, bool strict) {
    for (size_t i = 0; i < m.bones.size(); ++i)
        if (ProcBoneNameMatches(name, m.bones[i].name, strict))
            return static_cast<int>(i);
    return -1;
}

// ---------------------------------------------------------------------------
// MapJiggleBones (inside RemapBones)
//
// Resolves each jigglebone against the final bone table and tags the bone BONE_ALWAYS_PROCEDURAL -
// the engine simulates it, so nothing may animate it. A jigglebone whose bone did not survive is
// dropped silently (it was optimized out), matching stock studiomdl.
// ---------------------------------------------------------------------------
void MapJiggleBones(Ctx& ctx) {
    std::vector<JiggleBone>& jbs = ctx.out->jigglebones;

    for (int i = static_cast<int>(jbs.size()) - 1; i >= 0; --i) {
        jbs[i].bone = ctx.out->FindBone(jbs[i].bonename.c_str());
        if (jbs[i].bone < 0) {
            std::fprintf(stderr, "jigglebone \"%s\" unused\n", jbs[i].bonename.c_str());
            jbs.erase(jbs.begin() + i);
            continue;
        }
        ctx.out->bones[jbs[i].bone].flags |= BONE_ALWAYS_PROCEDURAL;

        std::printf("Marking bone \"%s\" procedural: jiggle\n", jbs[i].bonename.c_str());
    }
}

// ---------------------------------------------------------------------------
// MapAimAtBones (TagProceduralBones' aim-at half)
//
// Resolves the driven bone, its parent and the aim target against the final
// bone table, then tags the bone BONE_ALWAYS_PROCEDURAL. The aim target is
// looked up as an ATTACHMENT first and only then as a bone, which is what
// decides between STUDIO_PROC_AIMATATTACH and STUDIO_PROC_AIMATBONE.
//
// A bone that did not survive is dropped with a notice (it was optimized out);
// a missing parent or aim target is an error - the constraint would have
// nothing to point at.
//
// stock studiomdl does NOT push aimvector/upvector/basepos through srcRealign (its post-realign
// pass only re-validates), so neither do we.
// ---------------------------------------------------------------------------
bool MapAimAtBones(Ctx& ctx, std::string* err) {
    std::vector<AimAtBone>& abs = ctx.out->aimatbones;

    for (int i = static_cast<int>(abs.size()) - 1; i >= 0; --i) {
        AimAtBone& ab = abs[i];
        ab.bone = FindProcBone(*ctx.out, ab.bonename, ab.strictName);
        if (ab.bone < 0) {
            std::fprintf(stderr, "aimconstraint \"%s\" unused\n", ab.bonename.c_str());
            abs.erase(abs.begin() + i);
            continue;
        }

        if (!ab.parentname.empty()) {
            ab.parent = FindProcBone(*ctx.out, ab.parentname, ab.strictName);
            if (ab.parent < 0) {
                if (err) *err = "aimconstraint \"" + ab.bonename +
                                "\": missing parent bone \"" + ab.parentname + "\"";
                return false;
            }
        } else {
            // no parent named - the skeleton's own parent, root included (-1)
            ab.parent = ctx.out->bones[ab.bone].parent;
        }

        // $driveraimat leaves the base position to us: it is the bone's rest
        // pose. Additive, so an authored offset would stack.
        if (ab.autobasepos) {
            const Vector3& rest = ctx.out->bones[ab.bone].pos;
            ab.basepos = {ab.basepos.x + rest.x, ab.basepos.y + rest.y,
                          ab.basepos.z + rest.z};
        }

        // an attachment target wins over a bone of the same name
        ab.aimAttach = -1;
        for (size_t a = 0; a < ctx.out->attachments.size(); a++) {
            if (ctx.out->attachments[a].name == ab.aimname) {
                ab.aimAttach = static_cast<int>(a);
                break;
            }
        }
        if (ab.aimAttach < 0) {
            ab.aimBone = FindProcBone(*ctx.out, ab.aimname, ab.strictName);
            if (ab.aimBone < 0) {
                if (err) *err = "aimconstraint \"" + ab.bonename +
                                "\": missing aim attachment or bone \"" + ab.aimname + "\"";
                return false;
            }
        }

        ctx.out->bones[ab.bone].flags |= BONE_ALWAYS_PROCEDURAL;

        std::printf("Marking bone \"%s\" procedural: aims at %s \"%s\"\n",
                    ab.bonename.c_str(), ab.aimAttach >= 0 ? "attachment" : "bone",
                    ab.aimname.c_str());
    }
    return true;
}

// The engine solves bones in index order, so an aim target whose bone sorts
// after the aim-at bone is read from the previous frame (one-frame lag).
void WarnAimAtTargetOrder(const Ctx& ctx) {
    const CompiledModel& m = *ctx.out;
    for (const AimAtBone& ab : m.aimatbones) {
        int target = ab.aimBone;
        if (ab.aimAttach >= 0) {
            target = -1;
            for (const Attachment& att : m.attachments)
                if (att.name == ab.aimname)
                    target = att.bone;
        }
        if (target <= ab.bone)
            continue;
        std::fprintf(stderr,
                     "WARNING: aimconstraint \"%s\" (bone %d) aims at \"%s\" whose bone \"%s\" "
                     "(bone %d) is solved after it - the aim lags one frame\n",
                     ab.bonename.c_str(), ab.bone, ab.aimname.c_str(),
                     m.bones[target].name.c_str(), target);
    }
}

// The engine compares aimvector's raw numbers with the world aim direction and goes
// unstable near their opposite, or when its roll fix nears 180 degrees (narrowest in
// GMod, wider in L4D2). Rest pose only - animation can avoid or cause either case.
void WarnAimAtFlickRisk(const Ctx& ctx) {
    constexpr float kElevationMatchDeg = 0.1f;
    constexpr float kVerticalAim = 0.9f;
    constexpr float kMostlyLevelDir = 0.6f;
    const float radToDeg = 180.0f / pm::kPiF;
    const auto elevation = [&](float z) {
        return std::asin(std::fmax(-1.0f, std::fmin(1.0f, z))) * radToDeg;
    };

    const CompiledModel& m = *ctx.out;
    for (const AimAtBone& ab : m.aimatbones) {
        const Vector3& aim = ab.aimvector;
        if (aim.x == 0.0f && aim.y == 0.0f && aim.z == 0.0f)
            continue;

        // same rest positions the engine solves from: basepos in parent space
        const Vector3 origin =
            ab.parent >= 0 ? pm::VectorTransform(ab.basepos, m.bones[ab.parent].boneToPose)
                           : ab.basepos;
        Vector3 target;
        if (ab.aimAttach >= 0) {
            const Attachment& att = m.attachments[ab.aimAttach];
            target = MatrixGetColumn(
                pm::ConcatTransforms(m.bones[att.bone].boneToPose, att.local), 3);
        } else {
            target = MatrixGetColumn(m.bones[ab.aimBone].boneToPose, 3);
        }

        Vector3 dir{target.x - origin.x, target.y - origin.y, target.z - origin.z};
        if (pm::VectorNormalize(dir) < 1e-4f)
            continue;

        // turning the model only changes yaw, so a matching elevation meets the bad zone
        const bool crossesOpposite =
            std::fabs(elevation(dir.z) - elevation(-aim.z)) <= kElevationMatchDeg;
        if (crossesOpposite && std::fabs(aim.z) > 0.9999f) {
            pulse::diag::Warnf("aimconstraint \"%s\": rest pose points opposite its aimvector, "
                               "so it may solve wrong for as long as it holds this pose - "
                               "flip the bone's aim axis\n",
                               ab.bonename.c_str());
        } else if (crossesOpposite) {
            pulse::diag::Warnf("aimconstraint \"%s\": rest pose elevation matches the opposite "
                               "of its aimvector, so turning the model may flick it for a frame "
                               "- move the target a few degrees off that plane\n",
                               ab.bonename.c_str());
        } else if (std::fabs(aim.z) >= kVerticalAim && std::fabs(dir.z) <= kMostlyLevelDir) {
            pulse::diag::Warnf("aimconstraint \"%s\": vertical aimvector on a mostly level bone "
                               "is more prone to one-frame flicks - prefer a horizontal aim "
                               "axis\n",
                               ab.bonename.c_str());
        }
    }
}

// ---------------------------------------------------------------------------
// MapProceduralBones (TagProceduralBones' quatinterp half)
//
// Resolves each animconstraint against the final bone table, tags the helper
// BONE_ALWAYS_PROCEDURAL, records the parents the triggers were authored
// against, and folds the helper's bind pose into the authored deltas.
//
// A helper whose bone did not survive is dropped with a notice (it was
// optimized out). A missing DRIVER is an error: the constraint has nothing to
// read, and silently dropping it would hide a real skeleton problem.
// ---------------------------------------------------------------------------
// bind * (conj(bind) * q) scaled by `factor`. False when the scaled rotation passes 180 degrees,
// which the engine cannot tell apart from the opposite turn.
static bool ScaleRotationFromBind(const Quaternion& bind, const Quaternion& q, float factor,
                                  Quaternion& out) {
    const Quaternion bindInv{-bind.x, -bind.y, -bind.z, bind.w};
    Quaternion delta, scaled;
    pm::QuaternionMult(bindInv, q, delta);

    const float mag = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    const float angle = 2.0f * std::atan2(mag, std::fabs(delta.w));
    if (angle * factor > 3.14159265f + 1e-3f)
        return false;

    pm::QuaternionScale(delta, factor, scaled);
    pm::QuaternionMult(bind, scaled, out);
    return true;
}

// Every trigger is absolute parent-relative here, so both sides are rescaled around their bind
// poses. A driver turning input-times less is a trigger and tolerance 1/input times larger.
static bool ApplyProceduralInfluence(ProceduralBone& pb, const Quaternion& driverBind,
                                     const Quaternion& helperBind, const Vector3& helperBindPos,
                                     std::string* err) {
    for (ProceduralBoneTrigger& tr : pb.triggers) {
        if (pb.influenceInput != 1.0f) {
            Quaternion scaled;
            if (!ScaleRotationFromBind(driverBind, tr.trigger, 1.0f / pb.influenceInput, scaled)) {
                if (err) *err = "animconstraint \"" + pb.helpername +
                                "\": influence_input pushes a trigger past 180 degrees";
                return false;
            }
            tr.trigger = scaled;
            tr.tolerance /= pb.influenceInput;
        }

        if (pb.influenceOutput != 1.0f) {
            Quaternion scaled;
            if (!ScaleRotationFromBind(helperBind, tr.quat, pb.influenceOutput, scaled)) {
                if (err) *err = "animconstraint \"" + pb.helpername +
                                "\": influence_output pushes a trigger past 180 degrees";
                return false;
            }
            tr.quat = scaled;
            tr.pos = {helperBindPos.x + (tr.pos.x - helperBindPos.x) * pb.influenceOutput,
                      helperBindPos.y + (tr.pos.y - helperBindPos.y) * pb.influenceOutput,
                      helperBindPos.z + (tr.pos.z - helperBindPos.z) * pb.influenceOutput};
        }
    }
    return true;
}

bool MapProceduralBones(Ctx& ctx, std::string* err) {
    std::vector<ProceduralBone>& pbs = ctx.out->proceduralbones;

    for (int i = static_cast<int>(pbs.size()) - 1; i >= 0; --i) {
        ProceduralBone& pb = pbs[i];
        pb.helper = FindProcBone(*ctx.out, pb.helpername, pb.strictName);
        pb.driver = FindProcBone(*ctx.out, pb.drivername, pb.strictName);

        if (pb.helper < 0) {
            std::fprintf(stderr, "animconstraint \"%s\" unused\n", pb.helpername.c_str());
            pbs.erase(pbs.begin() + i);
            continue;
        }
        if (pb.driver < 0) {
            if (err) *err = "animconstraint \"" + pb.helpername +
                            "\": missing driver bone \"" + pb.drivername + "\"";
            return false;
        }

        ctx.out->bones[pb.helper].flags |= BONE_ALWAYS_PROCEDURAL;

        std::printf("Marking bone \"%s\" procedural: driven by \"%s\" with %zu trigger(s)\n",
                    pb.helpername.c_str(), pb.drivername.c_str(), pb.triggers.size());

        // Record the parents the authored data is relative to. Left empty by the
        // script, they are the current parents by definition; RemapProceduralBones
        // re-checks them after the realign, which is what catches a parent that
        // moved underneath the constraint.
        int hp = ctx.out->bones[pb.helper].parent;
        int dp = ctx.out->bones[pb.driver].parent;
        if (pb.helperparentname.empty() && hp >= 0)
            pb.helperparentname = ctx.out->bones[hp].name;
        if (pb.driverparentname.empty() && dp >= 0)
            pb.driverparentname = ctx.out->bones[dp].name;

        // Fold the helper's bind pose into the authored deltas, so from here on
        // pos/quat are absolute parent-relative - the form the writer needs.
        // A trigger already flagged absolute carries its own base pose (the VRD
        // forms, and any `posetrigger`) and is left alone.
        Quaternion bindQuat;
        pm::AngleQuaternion(ctx.out->bones[pb.helper].rot, bindQuat);
        const Vector3& bindPos = ctx.out->bones[pb.helper].pos;
        Quaternion driverBindQuat;
        pm::AngleQuaternion(ctx.out->bones[pb.driver].rot, driverBindQuat);
        for (ProceduralBoneTrigger& tr : pb.triggers) {
            if (tr.driverDelta) {
                Quaternion driverAbs;
                pm::QuaternionMult(driverBindQuat, tr.trigger, driverAbs);
                tr.trigger = driverAbs;
                tr.driverDelta = false;
            }
            if (tr.absolutePose)
                continue;
            Quaternion remapped;
            pm::QuaternionMult(bindQuat, tr.quat, remapped);
            tr.quat = remapped;
            tr.pos = {bindPos.x + tr.pos.x, bindPos.y + tr.pos.y, bindPos.z + tr.pos.z};
        }

        if ((pb.influenceInput != 1.0f || pb.influenceOutput != 1.0f) &&
            !ApplyProceduralInfluence(pb, driverBindQuat, bindQuat, bindPos, err))
            return false;
    }
    return true;
}

// A chained entry is authored against the helper's bind under its original parent. Past the first it compiles on a
// bone with an identity bind, so its poses are re-expressed as deltas from that bind.
static void RebaseChainTriggers(ProceduralBone& pb, const matrix3x4& bind) {
    Quaternion bindQuat;
    Vector3 bindPos;
    pm::MatrixAngles(bind, bindQuat, bindPos);
    const Quaternion bindInverse{-bindQuat.x, -bindQuat.y, -bindQuat.z, bindQuat.w};

    for (ProceduralBoneTrigger& tr : pb.triggers) {
        if (tr.absolutePose) {
            Quaternion relative;
            pm::QuaternionMult(bindInverse, tr.quat, relative);
            tr.quat = relative;
            tr.pos = pm::VectorITransform(tr.pos, bind);
            tr.absolutePose = false;
        } else {
            tr.pos = pm::VectorIRotate(tr.pos, bind);
        }
    }
}

// A driver that the engine animates itself (jigglebone, procedural or aim-at helper) cannot drive a jigglebone helper.
static bool IsEngineDrivenBone(const CompiledModel& m, const std::string& name) {
    const auto same = [&](const std::string& other) { return _stricmp(other.c_str(), name.c_str()) == 0; };
    for (const JiggleBone& jb : m.jigglebones)
        if (same(jb.bonename)) return true;
    for (const ProceduralBone& pb : m.proceduralbones)
        if (same(pb.helpername)) return true;
    for (const AimAtBone& ab : m.aimatbones)
        if (same(ab.bonename)) return true;
    return false;
}

// A jigglebone under a procedural bone wobbles unless that bone keeps its parent's axes. Driver entries on a
// jigglebone drive `<bone>_helper` instead: inserted above it on the parent's axes at the bone's bind position,
// with poses re-expressed so the jigglebone lands where authored. Runs before ChainProceduralBones.
bool GhostJiggleHelpers(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    std::vector<ProceduralBone>& pbs = m.proceduralbones;

    for (const ProceduralBone& pb : pbs) {
        if (!pb.jiggleHelper || !IsEngineDrivenBone(m, pb.drivername)) continue;

        if (err)
            *err = "animconstraint \"" + pb.helpername + "\": the driver \"" + pb.drivername +
                   "\" of a jigglebone helper must be an animated bone, not a jigglebone or procedural bone";
        return false;
    }

    std::vector<char> grouped(pbs.size(), 0);
    for (size_t first = 0; first < pbs.size(); ++first) {
        if (!pbs[first].jiggleHelper || grouped[first]) continue;

        const std::string name = pbs[first].helpername;
        std::vector<size_t> members;
        for (size_t i = first; i < pbs.size(); ++i) {
            if (!pbs[i].jiggleHelper || _stricmp(pbs[i].helpername.c_str(), name.c_str()) != 0) continue;
            members.push_back(i);
            grouped[i] = 1;
        }

        const int bone = FindGlobalBone(m, name);
        if (bone < 0) continue;
        const std::string ghostName = m.bones[bone].name + "_helper";
        if (FindGlobalBone(m, ghostName) >= 0) {
            if (err) *err = "animconstraint \"" + name + "\": bone \"" + ghostName + "\" already exists";
            return false;
        }

        Quaternion bindQuat;
        Vector3 bindPos;
        pm::MatrixAngles(m.bones[bone].rawLocal, bindQuat, bindPos);
        const Quaternion bindInverse{-bindQuat.x, -bindQuat.y, -bindQuat.z, bindQuat.w};
        const int parent = m.bones[bone].parent;

        Bone ghost = m.bones[bone];
        ghost.name = ghostName;
        ghost.skinned = false;
        ghost.bDontCollapse = true;
        ghost.bPreDefined = false;
        ghost.bPreAligned = false;
        ghost.alignToParent = true;
        ghost.surfaceprop.clear();
        pm::AngleMatrix(RadianEuler{}, bindPos, ghost.rawLocal);
        ghost.rot = {};
        ghost.pos = bindPos;
        ghost.boneToPose = parent < 0 ? ghost.rawLocal
                                      : pm::ConcatTransforms(m.bones[parent].boneToPose, ghost.rawLocal);
        ghost.poseToBone = pm::MatrixInvert(ghost.boneToPose);

        // The ghost goes right before the bone, so every parent still precedes its children.
        for (Bone& other : m.bones)
            if (other.parent >= bone) ++other.parent;
        m.bones.insert(m.bones.begin() + bone, ghost);

        Bone& jiggle = m.bones[bone + 1];
        jiggle.parent = bone;
        MatrixSetColumn(Vector3{}, 3, jiggle.rawLocal);
        jiggle.pos = {};

        // Each pose becomes absolute, the same fold MapProceduralBones does, then moves off the bone's bind rotation.
        for (size_t index : members) {
            ProceduralBone& pb = pbs[index];
            for (ProceduralBoneTrigger& tr : pb.triggers) {
                if (!tr.absolutePose) {
                    Quaternion absolute;
                    pm::QuaternionMult(bindQuat, tr.quat, absolute);
                    tr.quat = absolute;
                    tr.pos = {bindPos.x + tr.pos.x, bindPos.y + tr.pos.y, bindPos.z + tr.pos.z};
                    tr.absolutePose = true;
                }
                Quaternion moved;
                pm::QuaternionMult(tr.quat, bindInverse, moved);
                tr.quat = moved;
            }
            pb.helpername = ghostName;
            pb.helperparentname.clear();
        }

        std::printf("Adding helper bone \"%s\" above jigglebone \"%s\"\n", ghostName.c_str(), name.c_str());
    }
    return true;
}

// The engine reads one rule per bone. N entries on a helper compile onto `<helper>_proc1` .. `_proc<N-1>` chained
// above it and the helper itself, in list order, so each adds its own pose. Runs on the rebuilt local poses.
bool ChainProceduralBones(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    std::vector<ProceduralBone>& pbs = m.proceduralbones;

    std::vector<char> grouped(pbs.size(), 0);
    for (size_t first = 0; first < pbs.size(); ++first) {
        if (!pbs[first].chain || grouped[first])
            continue;

        const std::string name = pbs[first].helpername;
        std::vector<size_t> members;
        for (size_t i = first; i < pbs.size(); ++i) {
            if (!pbs[i].chain || _stricmp(pbs[i].helpername.c_str(), name.c_str()) != 0)
                continue;
            members.push_back(i);
            grouped[i] = 1;
        }
        if (members.size() < 2)
            continue;

        const int helper = FindGlobalBone(m, name);
        if (helper < 0)
            continue;
        const int parent = m.bones[helper].parent;
        if (parent < 0) {
            if (err) *err = "animconstraint \"" + name + "\": several entries need a helper with a parent bone";
            return false;
        }

        const int links = static_cast<int>(members.size()) - 1;
        std::vector<std::string> names;
        for (int k = 0; k < links; ++k) {
            names.push_back(name + "_proc" + std::to_string(k + 1));
            if (FindGlobalBone(m, names.back()) >= 0) {
                if (err) *err = "animconstraint \"" + name + "\": bone \"" + names.back() + "\" already exists";
                return false;
            }
        }
        names.push_back(m.bones[helper].name);

        const matrix3x4 bind = m.bones[helper].rawLocal;
        Bone link = m.bones[helper];
        link.skinned = false;
        link.bDontCollapse = true;
        link.bPreDefined = false;
        link.bPreAligned = false;
        link.surfaceprop.clear();

        // The links go right before the helper, so every parent still precedes its children.
        for (Bone& bone : m.bones)
            if (bone.parent >= helper)
                bone.parent += links;
        m.bones.insert(m.bones.begin() + helper, links, link);

        for (int k = 0; k <= links; ++k) {
            Bone& bone = m.bones[helper + k];
            bone.name = names[k];
            bone.parent = k == 0 ? parent : helper + k - 1;
            if (k == 0)
                continue;
            pm::AngleMatrix(RadianEuler{}, Vector3{}, bone.rawLocal);
            bone.rot = {};
            bone.pos = {};
        }

        for (int k = 0; k <= links; ++k) {
            ProceduralBone& pb = pbs[members[k]];
            pb.helpername = names[k];
            pb.helperparentname.clear();
            if (k > 0)
                RebaseChainTriggers(pb, bind);
        }

        // A driver that is this helper now hangs from a link, whatever parent a collapse recorded.
        for (ProceduralBone& pb : pbs)
            if (_stricmp(pb.drivername.c_str(), name.c_str()) == 0)
                pb.driverparentname.clear();

        std::printf("Chaining %zu procedural entries on bone \"%s\"\n", members.size(), name.c_str());
    }
    return true;
}

// ---------------------------------------------------------------------------
// RemapProceduralBones
//
// Runs AFTER RealignBones. The authored triggers and poses were expressed in
// the source skeleton's bone axes; a realign rotates those axes, so both have
// to be pushed through srcRealign to mean the same thing on the final skeleton.
//
// Triggers are the DRIVER relative to the driver's parent; the helper pose is
// relative to the HELPER's parent. The two use different bones, hence the two
// separate blocks below.
// ---------------------------------------------------------------------------
bool RemapProceduralBones(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    for (ProceduralBone& pb : m.proceduralbones) {
        int origHelperParent = pb.helperparentname.empty()
                                   ? -1
                                   : FindProcBone(m, pb.helperparentname, pb.strictName);
        int origDriverParent = pb.driverparentname.empty()
                                   ? -1
                                   : FindProcBone(m, pb.driverparentname, pb.strictName);

        if (origHelperParent < 0 && !pb.helperparentname.empty()) {
            if (err) *err = "animconstraint \"" + pb.helpername +
                            "\": can't find helper parent \"" + pb.helperparentname + "\"";
            return false;
        }
        if (origDriverParent < 0 && !pb.driverparentname.empty()) {
            if (err) *err = "animconstraint \"" + pb.helpername +
                            "\": can't find driver parent \"" + pb.driverparentname + "\"";
            return false;
        }
        if (m.bones[pb.helper].parent != origHelperParent) {
            if (err) *err = "animconstraint \"" + pb.helpername +
                            "\": helper parent remapping error";
            return false;
        }
        if (m.bones[pb.driver].parent != origDriverParent) {
            if (err) *err = "animconstraint \"" + pb.helpername +
                            "\": driver parent remapping error";
            return false;
        }

        // Carry helper poses through its bind-frame realignment.
        matrix3x4 helperEdit;
        const bool hasHelperEdit = GetAccumulatedBoneEditDelta(ctx, pb.helper, helperEdit);

        for (ProceduralBoneTrigger& tr : pb.triggers) {
            // ---- trigger: the driver, relative to the driver's parent ----
            int parent = m.bones[pb.driver].parent;
            if (parent != -1) {
                matrix3x4 srcControlParentBoneToPose = pm::ConcatTransforms(
                    m.bones[parent].boneToPose, pm::MatrixInvert(m.bones[parent].srcRealign));

                matrix3x4 srcControlRelative = pm::QuaternionMatrix(tr.trigger, Vector3{});
                matrix3x4 srcControlBoneToPose =
                    pm::ConcatTransforms(srcControlParentBoneToPose, srcControlRelative);

                matrix3x4 destControlParentBoneToPose = pm::ConcatTransforms(
                    srcControlParentBoneToPose, m.bones[parent].srcRealign);
                matrix3x4 destControlBoneToPose = pm::ConcatTransforms(
                    srcControlBoneToPose, m.bones[pb.driver].srcRealign);

                matrix3x4 destControlRelative = pm::ConcatTransforms(
                    pm::MatrixInvert(destControlParentBoneToPose), destControlBoneToPose);

                Vector3 tmp;
                pm::MatrixAngles(destControlRelative, tr.trigger, tmp);
            }

            // pose: the helper, relative to the helper's parent ---- Note the helper's OWN
            // srcRealign is deliberately not applied here - only its parent's. That asymmetry with
            // the trigger block above is stock studiomdl's, not an oversight.
            parent = m.bones[pb.helper].parent;
            if (hasHelperEdit) {
                Vector3 pos;
                pm::MatrixAngles(pm::ConcatTransforms(pm::QuaternionMatrix(tr.quat, tr.pos),
                                                      helperEdit),
                                 tr.quat, pos);
                tr.pos = pos;
            }
            if (parent != -1) {
                matrix3x4 srcParentRelative = pm::QuaternionMatrix(tr.quat, tr.pos);

                matrix3x4 origParentBoneToPose = pm::ConcatTransforms(
                    m.bones[parent].boneToPose, pm::MatrixInvert(m.bones[parent].srcRealign));

                matrix3x4 srcBoneToWorld =
                    pm::ConcatTransforms(origParentBoneToPose, srcParentRelative);

                matrix3x4 destBoneToWorld = pm::ConcatTransforms(
                    pm::MatrixInvert(m.bones[parent].boneToPose), srcBoneToWorld);

                pm::MatrixAngles(destBoneToWorld, tr.quat, tr.pos);
            }
        }
    }
    return true;
}

// The axis a bone twists about, in its own frame: toward its farthest child the engine does not drive itself, or X,
// the axis Source bones run along, without one.
static Vector3 BoneTwistAxis(const CompiledModel& m, int bone) {
    const matrix3x4 toBone = pm::MatrixInvert(m.bones[bone].boneToPose);
    Vector3 axis{1.0f, 0.0f, 0.0f};
    float farthest = 1e-3f;
    for (const Bone& child : m.bones) {
        if (child.parent != bone || (child.flags & BONE_ALWAYS_PROCEDURAL)) continue;

        const matrix3x4 local = pm::ConcatTransforms(toBone, child.boneToPose);
        Vector3 offset{local.m[0][3], local.m[1][3], local.m[2][3]};
        const float length = pm::VectorNormalize(offset);
        if (length <= farthest) continue;
        farthest = length;
        axis = offset;
    }
    return axis;
}

// Replaces the target poses of Smart Blend entries with fitted triggers. Runs on their final frames, after
// RemapProceduralBones, because the fit measures the angles the engine will.
void FitSmartBlends(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    TriggerFitter fitter;
    for (ProceduralBone& pb : m.proceduralbones) {
        if (!pb.smartBlend) continue;

        const Bone& driver = m.bones[pb.driver];
        const matrix3x4 bind = driver.parent < 0
                                   ? driver.boneToPose
                                   : pm::ConcatTransforms(pm::MatrixInvert(m.bones[driver.parent].boneToPose),
                                                          driver.boneToPose);
        Quaternion bindQuat;
        Vector3 bindPos;
        pm::MatrixAngles(bind, bindQuat, bindPos);

        const size_t targets = pb.triggers.size();
        for (const auto& [first, second] : fitter.Fit(pb, bindQuat, BoneTwistAxis(m, pb.driver)))
            pulse::diag::WarnAt({}, "Procedural bone \"" + pb.helpername + "\": triggers " + std::to_string(first) + " and " +
                                        std::to_string(second) + " point the driver the same way with different poses; "
                                        "Smart Blend ignores the driver's twist and averages them.");
        std::printf("Fitting bone \"%s\" to %zu pose(s) with %zu trigger(s)\n", m.bones[pb.helper].name.c_str(), targets,
                    pb.triggers.size());
    }
}

// ---------------------------------------------------------------------------
// GrowSoftChains: .mdlasm Jigglebone Chain (softchain.h). It runs after the bind pose bake, on the final rest skeleton
// of the sources, and before anything reads the jigglebones, so the bones it adds are kept like authored ones.
// ---------------------------------------------------------------------------
bool GrowSoftChains(Ctx& ctx, std::string* err) {
    const CompileInput& in = *ctx.in;
    CompiledModel& m = *ctx.out;
    if (in.softChains.empty() || in.archetype == Archetype::Static)
        return true;

    std::vector<const src::Source*> sources;
    for (const auto& sp : in.sources)
        sources.push_back(sp.get());
    std::vector<std::pair<std::string, std::string>> parents;
    for (const ImportBone& bone : in.importbones)
        parents.push_back({bone.name, bone.parent});

    std::vector<std::string> taken;
    for (const JiggleBone& jb : m.jigglebones)
        taken.push_back(jb.bonename);
    for (const ProceduralBone& pb : m.proceduralbones)
        taken.push_back(pb.helpername);
    for (const AimAtBone& ab : m.aimatbones)
        taken.push_back(ab.bonename);
    for (const IkChain& chain : in.ikchains)
        taken.push_back(chain.bonename);

    src::SoftChainPlan plan = src::PlanSoftChains(sources, parents, in.softChains, taken);
    for (const auto& note : plan.warnings)
        pulse::diag::WarnAt({}, note.text);

    for (const src::SoftChainLayout& layout : plan.layouts) {
        const std::vector<JiggleBone> jiggles = src::SoftChainJiggles(in.softChains[layout.chain], layout);
        for (std::size_t i = 0; i < jiggles.size(); ++i)
            if (layout.bones[i].jiggles)
                m.jigglebones.push_back(jiggles[i]);
    }
    if (m.jigglebones.size() > static_cast<size_t>(lim::kMaxJiggleBones)) {
        if (err) *err = "too many jigglebones";
        return false;
    }
    ctx.softChains = std::move(plan.layouts);
    return true;
}

// Realign Bone may turn a chain's bones after the chain was laid out, so the axes are checked on the final frames.
void WarnSoftChainAxes(const Ctx& ctx) {
    const auto frameOf = [&](const std::string& name) -> std::optional<matrix3x4> {
        const int bone = FindGlobalBone(*ctx.out, name);
        if (bone < 0) return std::nullopt;
        return ctx.out->bones[bone].boneToPose;
    };
    for (const src::SoftChainLayout& layout : ctx.softChains)
        for (const std::string& warning : src::SoftChainAxisWarnings(ctx.in->softChains[layout.chain], layout, frameOf))
            pulse::diag::WarnAt({}, warning);
}

// ---------------------------------------------------------------------------
// OptimizeJiggleChains: .mdlasm Jigglebone Chain Optimize (jigglechains.h). It runs after the bind pose bake, so the
// chains are found on the final rest skeleton, and before the bone table, so a removed bone is gone from every
// source. What hangs from a moved bone keeps its place; a reference that cannot follow it stops the compile.
// ---------------------------------------------------------------------------
static std::string JiggleChainReferenceProblem(const Ctx& ctx, const src::JiggleChainPlan& plan) {
    const CompileInput& in = *ctx.in;
    const CompiledModel& m = *ctx.out;
    const auto removed = [&](const std::string& bone) { return !bone.empty() && plan.Removes(bone); };
    const auto problem = [](const std::string& what, const std::string& bone) {
        return what + " names bone \"" + bone + "\", which Jigglebone Chain Optimize removes";
    };

    for (const HitboxSet& set : in.hitboxsets)
        for (const HitBox& box : set.hitboxes)
            if (removed(box.bonename)) return problem("a hitbox", box.bonename);
    for (const IkChain& chain : in.ikchains)
        if (removed(chain.bonename)) return problem("IK chain \"" + chain.name + "\"", chain.bonename);
    for (const Eyeball& eyeball : in.eyeballs)
        if (removed(eyeball.bonename)) return problem("eyeball \"" + eyeball.name + "\"", eyeball.bonename);
    for (const Mouth& mouth : in.mouths)
        if (removed(mouth.bonename)) return problem("a mouth", mouth.bonename);
    for (const ImportBone& bone : in.importbones) {
        if (removed(bone.name)) return problem("a bone definition", bone.name);
        if (removed(bone.parent)) return problem("bone definition \"" + bone.name + "\"", bone.parent);
    }
    for (const BoneMarkup& markup : in.bonemarkups)
        if (removed(markup.name)) return problem("a bone flag or realign", markup.name);
    for (const std::string& bone : in.alwaysCollapse)
        if (removed(bone)) return problem("an always collapse flag", bone);
    for (const auto& [bone, contents] : in.jointContents)
        if (removed(bone)) return problem("bone contents", bone);
    for (const auto& [bone, surfaceProp] : in.jointSurfaceProps)
        if (removed(bone)) return problem("a bone surface property", bone);
    for (const PhysicsJoint& joint : in.physJoints)
        if (removed(joint.bonename)) return problem("a physics joint", joint.bonename);
    for (const PhysicsMarkup& body : in.physMarkups)
        if (removed(body.bonename)) return problem("a physics body", body.bonename);
    for (const PhysicsCollidePair& pair : in.physCollidePairs) {
        if (removed(pair.a)) return problem("a physics collision pair", pair.a);
        if (removed(pair.b)) return problem("a physics collision pair", pair.b);
    }
    for (const BoneFlexDriver& driver : m.boneflexdrivers)
        if (removed(driver.bonename)) return problem("a bone flex driver", driver.bonename);
    for (const ProceduralBone& pb : m.proceduralbones) {
        if (removed(pb.helpername)) return problem("a procedural bone", pb.helpername);
        if (removed(pb.drivername)) return problem("procedural bone \"" + pb.helpername + "\"'s driver", pb.drivername);
    }
    for (const AimAtBone& ab : m.aimatbones) {
        if (removed(ab.bonename)) return problem("an aim-at bone", ab.bonename);
        if (removed(ab.aimname)) return problem("aim-at bone \"" + ab.bonename + "\"'s target", ab.aimname);
    }
    return {};
}

// Attachments, hitboxes, physics primitives and procedural data on a moved bone move onto the bone that carries it
// now, in the same place: the offset takes them from the old frame to the new one.
static void MoveJiggleChainReferences(Ctx& ctx, const src::JiggleChainPlan& plan) {
    CompiledModel& m = *ctx.out;

    for (Attachment& att : m.attachments) {
        const auto* moved = att.bonename.empty() ? nullptr : plan.Find(att.bonename);
        if (!moved) continue;

        // Absolute attachments sit in model space; vertex-averaged ones keep their model-space offset.
        if (!(att.type & kAttachIsAbsolute)) {
            const matrix3x4 local = pm::ConcatTransforms(moved->offset, att.local);
            if (att.HasVertexSelectors()) {
                for (int row = 0; row < 3; ++row)
                    for (int column = 0; column < 3; ++column)
                        att.local.m[row][column] = local.m[row][column];
            } else {
                att.local = local;
            }
        }
        att.bonename = moved->bone;
    }

    // Only kept bones have hitboxes here, and those keep their axes.
    for (HitboxSet& set : ctx.in->hitboxsets)
        for (HitBox& box : set.hitboxes)
            if (const auto* moved = plan.Find(box.bonename)) {
                box.bmin = pm::VectorTransform(box.bmin, moved->offset);
                box.bmax = pm::VectorTransform(box.bmax, moved->offset);
            }

    for (PhysicsShape& shape : ctx.in->physShapes) {
        if (const auto* moved = shape.parentBone.empty() ? nullptr : plan.Find(shape.parentBone)) {
            for (Vector3& point : shape.primitivePoints)
                point = pm::VectorTransform(point, moved->offset);
            shape.parentBone = moved->bone;
        }

        std::vector<std::string> extra;
        for (const std::string& bone : shape.extraSkinnedBones) {
            const auto* moved = plan.Find(bone);
            const std::string& now = moved ? moved->bone : bone;
            const auto same = [&](const std::string& other) { return _stricmp(other.c_str(), now.c_str()) == 0; };
            if (!same(shape.parentBone) && std::none_of(extra.begin(), extra.end(), same))
                extra.push_back(now);
        }
        shape.extraSkinnedBones = std::move(extra);
    }

    // Procedural bones hanging from a moved bone are authored against its old frame.
    for (const auto& [key, children] : plan.children) {
        const auto& moved = plan.moved.at(key);
        const auto isAuthoredParent = [&](const std::string& named, const std::string& child, bool) {
            if (!named.empty())
                return _stricmp(named.c_str(), key.c_str()) == 0;
            return std::any_of(children.begin(), children.end(), [&](const std::string& bone) {
                return _stricmp(bone.c_str(), child.c_str()) == 0;
            });
        };
        ReframeProceduralData(m, moved.offset, moved.bone, isAuthoredParent, false);
    }
}

bool OptimizeJiggleChains(Ctx& ctx, std::string* err) {
    if (ctx.in->jiggleChainScopes.empty())
        return true;
    CompiledModel& m = *ctx.out;

    std::vector<const src::Source*> sources;
    for (const auto& sp : ctx.in->sources)
        sources.push_back(sp.get());
    const Vector3& adjust = ctx.in->adjust;
    matrix3x4 sourceToModel;
    pm::AngleMatrix(ctx.defaultRotation, sourceToModel);
    MatrixSetColumn(pm::VectorRotate({-adjust.x, -adjust.y, -adjust.z}, sourceToModel), 3, sourceToModel);

    src::JiggleChainPlan plan;
    const auto scopes = src::ScopesWithSoftChains(ctx.in->jiggleChainScopes, ctx.in->softChains, ctx.softChains);
    const auto turned = src::AlignedFrames(sources, ctx.in->softChains, ctx.softChains);
    if (!src::PlanJiggleChains(sources, scopes, m.jigglebones, turned, sourceToModel, plan, err))
        return false;
    for (const auto& note : plan.warnings)
        pulse::diag::WarnAt({}, note.text);
    if (plan.chains.empty())
        return true;

    if (const std::string problem = JiggleChainReferenceProblem(ctx, plan); !problem.empty()) {
        if (err) *err = problem;
        return false;
    }

    for (src::SoftChainLayout& layout : ctx.softChains)
        layout = src::ReducedSoftChain(layout, plan, sources);

    for (auto& sp : ctx.in->sources) {
        src::MoveJiggleChainWeights(*sp, plan);
        const auto operations = src::JiggleChainOperations(*sp, plan);
        if (operations.empty())
            continue;

        std::string editError;
        int errorLine = 0;
        if (!src::ApplyEditSkeleton(*sp, operations, &editError, &errorLine)) {
            if (err) *err = "Jigglebone Chain Optimize: " + editError;
            return false;
        }
    }

    src::RetuneJiggleChains(plan, m.jigglebones);
    MoveJiggleChainReferences(ctx, plan);
    return true;
}

// A procedural bone's parent can collapse. Bone k's own local bind is the
// change of basis, so re-express the authored triggers/poses in the surviving
// grandparent's space before k goes away.
void ResolveProceduralParentCollapse(Ctx& ctx, int k) {
    CompiledModel& m = *ctx.out;
    const std::string gone = m.bones[k].name;
    const int kparent = m.bones[k].parent;
    const std::string newparent = kparent >= 0 ? m.bones[kparent].name : std::string();

    // pos/rot are not filled until RebuildLocalPose and rawLocal goes stale
    // once an ancestor collapses, so derive the local off boneToPose.
    const matrix3x4 L =
        kparent >= 0 ? pm::ConcatTransforms(pm::MatrixInvert(m.bones[kparent].boneToPose),
                                            m.bones[k].boneToPose)
                     : m.bones[k].boneToPose;

    // true when the collapsing bone is what the authored data is relative to:
    // the named parent, or the current skeleton parent when none was named.
    auto isAuthoredParent = [&](const std::string& named, const std::string& child,
                                bool strict) {
        if (!named.empty())
            return _stricmp(named.c_str(), gone.c_str()) == 0;
        const int c = FindProcBone(m, child, strict);
        return c >= 0 && m.bones[c].parent == k;
    };
    ReframeProceduralData(m, L, newparent, isAuthoredParent);
}

} // namespace pulse::compile::detail
