// bonetable.cpp - the global bone table: which bones stay, their order, hierarchy and collapse.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "parallel.h"

namespace pulse::compile::detail {

static bool VectorCompareEpsilon(const Vector3& a, const Vector3& b, float eps) {
    return fabs(a.x - b.x) <= eps && fabs(a.y - b.y) <= eps && fabs(a.z - b.z) <= eps;
}

int FindGlobalBone(const CompiledModel& m, const std::string& name) {
    for (size_t i = 0; i < m.bones.size(); ++i)
        if (_stricmp(m.bones[i].name.c_str(), name.c_str()) == 0)
            return static_cast<int>(i);
    return -1;
}

int FindLocalBoneNamed(const src::Source* s, const char* name) {
    for (int i = 0; i < s->numbones; ++i)
        if (_stricmp(s->localBone[i].name.c_str(), name) == 0)
            return i;
    return -1;
}

// ---------------------------------------------------------------------------
// BuildRawTransforms: source-local bone-to-world for one
// frame, with scale/shift/rotate applied to root bones.
// ---------------------------------------------------------------------------
void BuildRawTransforms(const src::Source* psource, src::SourceAnim* pSourceAnim, int frame,
                        float scale, const Vector3& shift, const RadianEuler& rotate,
                        std::vector<matrix3x4>& boneToWorld) {
    matrix3x4 rootxform;
    pm::AngleMatrix(rotate, rootxform);

    frame = frame < 0 ? 0 : (frame > pSourceAnim->numframes - 1 ? pSourceAnim->numframes - 1 : frame);

    boneToWorld.resize(psource->numbones);
    for (int k = 0; k < psource->numbones; k++) {
        const src::SrcBonePose& raw = pSourceAnim->frames[frame][k];
        Vector3 pos{raw.pos.x * scale, raw.pos.y * scale, raw.pos.z * scale};
        RadianEuler rot = raw.rot;
        matrix3x4 bonematrix;

        if (psource->localBone[k].parent == -1) {
            Vector3 tmp{pos.x - shift.x, pos.y - shift.y, pos.z - shift.z}; // translate
            pos = pm::VectorRotate(tmp, rootxform);

            matrix3x4 m;
            pm::AngleMatrix(rot, m);
            bonematrix = pm::ConcatTransforms(rootxform, m);
            Vector3 dummyPos;
            pm::MatrixAngles(bonematrix, rot, dummyPos);
            ClipRotations(rot);
        }

        pm::AngleMatrix(rot, pos, bonematrix);

        if (psource->localBone[k].parent == -1) {
            boneToWorld[k] = bonematrix;
        } else {
            boneToWorld[k] =
                pm::ConcatTransforms(boneToWorld[psource->localBone[k].parent], bonematrix);
        }
    }
}

static bool BoneIsBonemerge(const Ctx& ctx, const char* pname) {
    for (const BoneMarkup& bm : ctx.in->bonemarkups)
        if (bm.isBonemerge && _stricmp(bm.name.c_str(), pname) == 0)
            return true;
    return false;
}

// A procedural bone is driven at runtime, so it has to exist in the .mdl even when nothing else
// references it.
//
// Note this guards CollapseBones only - stock studiomdl does NOT protect procedural bones from the
// earlier unreferenced-bone cull in BuildGlobalBonetable, so neither do we.
//
// Only the animconstraint HELPER is protected, never its driver: stock studiomdl tests bonename
// alone. A driver that nothing else keeps alive collapses out and MapProceduralBones then errors on
// the dangling control bone.
static bool BoneIsProcedural(const Ctx& ctx, const char* pname) {
    for (const JiggleBone& jb : ctx.out->jigglebones)
        if (_stricmp(jb.bonename.c_str(), pname) == 0)
            return true;
    for (const ProceduralBone& pb : ctx.out->proceduralbones)
        if (ProcBoneNameMatches(pb.helpername, pname, pb.strictName))
            return true;
    for (const AimAtBone& ab : ctx.out->aimatbones)
        if (ProcBoneNameMatches(ab.bonename, pname, ab.strictName))
            return true;
    return false;
}

// The DRIVER of an animconstraint: the engine reads its rotation every frame, so it cannot be
// folded into its parent. ($driverbone's driver used to need an explicit $donotcollapse.)
static bool BoneIsProceduralControl(const Ctx& ctx, const char* pname) {
    for (const ProceduralBone& pb : ctx.out->proceduralbones)
        if (ProcBoneNameMatches(pb.drivername, pname, pb.strictName))
            return true;
    return false;
}

// A procedural bone's aim target must outlive the collapse or the constraint points at nothing. a
// collapsing parent is re-solved by ResolveProceduralParentCollapse instead. (A bone-flavoured aim
// target only; an attachment target is kept by BoneHasAttachments.)
static bool BoneIsProceduralDependency(const Ctx& ctx, const char* pname) {
    const CompiledModel& m = *ctx.out;
    for (const AimAtBone& ab : ctx.out->aimatbones) {
        if (FindProcBone(m, ab.bonename, ab.strictName) == -1)
            continue;
        if (ProcBoneNameMatches(ab.aimname, pname, ab.strictName))
            return true;
    }
    return false;
}

// The bone a $boneflexdriver reads. The engine samples its translation at runtime, so folding it
// into its parent would break the driver. The list has already been through PruneFlexDriverBones,
// so a driver dropped for naming an unknown morph controller correctly keeps nothing alive.
static bool BoneIsFlexDriver(const Ctx& ctx, const char* pname) {
    for (const BoneFlexDriver& d : ctx.out->boneflexdrivers)
        if (_stricmp(d.bonename.c_str(), pname) == 0)
            return true;
    return false;
}

static bool BoneIsDoNotCollapse(const Ctx& ctx, const char* pname) {
    for (const BoneMarkup& bm : ctx.in->bonemarkups)
        if (bm.doNotCollapse && _stricmp(bm.name.c_str(), pname) == 0)
            return true;
    return false;
}

// $alwayscollapse names this bone and $donotcollapse does not, which wins. Overrules bone_cull_type
// 2 (none).
static bool BoneIsAlwaysCollapse(const Ctx& ctx, const char* pname) {
    if (BoneIsDoNotCollapse(ctx, pname))
        return false;
    for (const std::string& n : ctx.in->alwaysCollapse)
        if (_stricmp(n.c_str(), pname) == 0)
            return true;
    return false;
}

// $definebone keeps its bone unless the input lets $alwayscollapse take it.
static bool DefinedBoneStays(const Ctx& ctx, const char* pname) {
    return !(ctx.in->alwaysCollapseDefined && BoneIsAlwaysCollapse(ctx, pname));
}

// A bone a physics body will be built on must survive the collapse pass, or the
// body would end up bound to some surviving ancestor instead. Only the bones
// named explicitly by the script count here - the collision geometry's own
// bones are not known until BuildCollisionModel runs, which is deliberately
// after collapse (it needs final global-pose vertices).
static bool BoneIsPhysics(const Ctx& ctx, const char* pname) {
    if (_stricmp(ctx.in->physRootBone.c_str(), pname) == 0 && !ctx.in->physRootBone.empty())
        return true;
    for (const PhysicsJoint& j : ctx.in->physJoints)
        if (_stricmp(j.bonename.c_str(), pname) == 0)
            return true;
    // a markup child names a body too, whether or not it also has a constraint
    for (const PhysicsMarkup& mk : ctx.in->physMarkups) {
        if (mk.skip)
            continue;
        if (_stricmp(mk.bonename.c_str(), pname) == 0)
            return true;
    }
    // either side of a collision pair names a body too
    for (const PhysicsCollidePair& p : ctx.in->physCollidePairs)
        if (_stricmp(p.a.c_str(), pname) == 0 || _stricmp(p.b.c_str(), pname) == 0)
            return true;
    return false;
}

static bool BoneHasHitbox(const Ctx& ctx, const char* pname) {
    for (const HitboxSet& hs : ctx.in->hitboxsets)
        for (const HitBox& hb : hs.hitboxes)
            if (_stricmp(hb.bonename.c_str(), pname) == 0)
                return true;
    return false;
}

static bool BoneHasAttachments(const Ctx& ctx, const char* pname) {
    for (const Attachment& att : ctx.out->attachments)
        if (_stricmp(att.bonename.c_str(), pname) == 0)
            return true;
    return false;
}

// BoneIsIK: chain end bones plus their (grand)parents
// never collapse - link[].bone isn't resolved yet, so walk by name.
static bool BoneIsIK(const Ctx& ctx, const char* pname) {
    const CompiledModel& m = *ctx.out;
    for (const IkChain& chain : ctx.in->ikchains) {
        if (_stricmp(chain.bonename.c_str(), pname) == 0)
            return true;
        int boneIdx = FindGlobalBone(m, chain.bonename);
        if (boneIdx == -1)
            continue;
        int parent = m.bones[boneIdx].parent;
        if (parent != -1) {
            if (_stricmp(m.bones[parent].name.c_str(), pname) == 0)
                return true;
            int grandparent = m.bones[parent].parent;
            if (grandparent != -1 &&
                _stricmp(m.bones[grandparent].name.c_str(), pname) == 0)
                return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// TagFlexDriverBones - prune half
//
// stock studiomdl does the pruning inside the per-source call, so it effectively runs once (later
// sources find nothing left to drop). Splitting it out is equivalent: nothing in the pruning
// depends on the source being walked.
// ---------------------------------------------------------------------------
void PruneFlexDriverBones(Ctx& ctx) {
    std::vector<BoneFlexDriver>& drivers = ctx.out->boneflexdrivers;

    for (int i = static_cast<int>(drivers.size()) - 1; i >= 0; --i) {
        BoneFlexDriver& d = drivers[i];

        for (int j = static_cast<int>(d.controls.size()) - 1; j >= 0; --j) {
            BoneFlexDriverControl& c = d.controls[j];

            if (c.component < STUDIO_BONE_FLEX_TX || c.component > STUDIO_BONE_FLEX_TZ) {
                std::fprintf(stderr, 
                             "warning: bone morph driver bone '%s' controller '%s': bone "
                             "component %d out of range [0-2], ignoring\n",
                             d.bonename.c_str(), c.controllername.c_str(), c.component);
                d.controls.erase(d.controls.begin() + j);
                continue;
            }

            c.flexControllerIndex = -1;
            for (size_t k = 0; k < ctx.out->flexcontrollers.size(); ++k) {
                if (_stricmp(ctx.out->flexcontrollers[k].name.c_str(),
                             c.controllername.c_str()) == 0) {
                    c.flexControllerIndex = static_cast<int>(k);
                    break;
                }
            }

            if (c.flexControllerIndex < 0) {
                std::fprintf(stderr, 
                             "warning: bone morph driver bone '%s': no morph controller "
                             "named '%s', ignoring\n",
                             d.bonename.c_str(), c.controllername.c_str());
                d.controls.erase(d.controls.begin() + j);
            }
        }

        if (d.controls.empty()) {
            std::fprintf(stderr, 
                         "warning: bone morph driver bone '%s': no morph controllers "
                         "defined, ignoring\n", d.bonename.c_str());
            drivers.erase(drivers.begin() + i);
        }
    }
}

// TagFlexDriverBones - tag half. Driver bones are marked
// used by every LOD so the collapse pass cannot fold them away; the engine has
// to be able to read the bone's translation at runtime.
static void TagFlexDriverBones(Ctx& ctx, src::Source* psource) {
    for (const BoneFlexDriver& d : ctx.out->boneflexdrivers)
        for (int j = 0; j < psource->numbones; ++j)
            if (_stricmp(psource->localBone[j].name.c_str(), d.bonename.c_str()) == 0)
                psource->boneflags[j] |= BONE_USED_BY_VERTEX_MASK;
}

// ---------------------------------------------------------------------------
// GetRemappedBoneAxis
//
// A driver on a PARENTED bone uses its axis as authored. On a root bone the model-level up-axis
// rotation has already been baked into the bone, so the authored axis has to follow it. Only Y-up
// is remapped.
// ---------------------------------------------------------------------------
static int GetRemappedBoneAxis(Ctx& ctx, int nBoneIndex, int nAxis) {
    if (nBoneIndex < 0 || nBoneIndex >= static_cast<int>(ctx.out->bones.size()))
        return nAxis;
    if (ctx.out->bones[nBoneIndex].parent >= 0)
        return nAxis;

    const RadianEuler& rot = ctx.defaultRotation;
    if (rot.x == static_cast<float>(kPiD / 2.0) && rot.y == 0.0f &&
        rot.z == static_cast<float>(kPiD / 2.0)) {
        static const int kAxisMap[3] = {1, 2, 0};
        return kAxisMap[nAxis];
    }
    return nAxis; // default Z up
}

// ---------------------------------------------------------------------------
// MapFlexDriveBonesToGlobalBoneTable
// ---------------------------------------------------------------------------
void MapFlexDriverBonesToGlobalBoneTable(Ctx& ctx) {
    std::vector<BoneFlexDriver>& drivers = ctx.out->boneflexdrivers;

    for (int i = static_cast<int>(drivers.size()) - 1; i >= 0; --i) {
        BoneFlexDriver& d = drivers[i];
        d.bone = ctx.out->FindBone(d.bonename.c_str());

        if (d.bone < 0) {
            std::fprintf(stderr, 
                         "warning: bone morph driver bone '%s': no bone found with that "
                         "name, ignoring\n", d.bonename.c_str());
            drivers.erase(drivers.begin() + i);
            continue;
        }

        for (BoneFlexDriverControl& c : d.controls)
            c.component = GetRemappedBoneAxis(ctx, d.bone, c.component);
    }
}

// ---------------------------------------------------------------------------
// TagUsedBones - minimal subset
// ---------------------------------------------------------------------------
void TagUsedBones(Ctx& ctx) {
    for (auto& sp : ctx.in->sources) {
        src::Source* psource = sp.get();
        psource->boneflags.assign(psource->numbones, 0);
        psource->boneref.assign(psource->numbones, 0);

        if (!psource->isActiveModel)
            continue;

        for (const src::SrcVertex& v : psource->vertex)
            for (int k = 0; k < v.boneweight.numbones; ++k)
                psource->boneflags[v.boneweight.bone[k]] |= BONE_USED_BY_VERTEX_LOD0;
    }

    for (auto& sp : ctx.in->sources) {
        src::Source* psource = sp.get();

        // attachment bones are keepers with or without vertices.
        // rigid: walk ancestors for a vertex-bearing (or $definebone) bone and
        // tag that; if none, tag the named bone itself. non-rigid: tag the
        // named bone directly.
        for (const Attachment& att : ctx.out->attachments) {
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(att.bonename.c_str(), psource->localBone[j].name.c_str()) != 0)
                    continue;
                if (att.type & kAttachIsRigid) {
                    auto isDefinedBone = [&](const std::string& name) {
                        for (const ImportBone& ib : ctx.in->importbones)
                            if (_stricmp(name.c_str(), ib.name.c_str()) == 0)
                                return true;
                        return false;
                    };

                    // Climb from the bone until one carries vertices; defined bones met on
                    // the way are kept too and the climb continues past them.
                    bool tagged = false;
                    for (int n = j; n != -1; n = psource->localBone[n].parent) {
                        if (psource->boneflags[n] & BONE_USED_BY_VERTEX_LOD0) {
                            psource->boneflags[n] |= BONE_USED_BY_ATTACHMENT;
                            tagged = true;
                            break;
                        }
                        if (isDefinedBone(psource->localBone[n].name)) {
                            psource->boneflags[n] |= BONE_USED_BY_ATTACHMENT;
                            tagged = true;
                        }
                    }
                    if (!tagged)
                        psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
                } else {
                    psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
                }
            }
        }

        // ikchain end bones are keepers with or without vertices
        for (const IkChain& chain : ctx.in->ikchains) {
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(chain.bonename.c_str(), psource->localBone[j].name.c_str()) == 0)
                    psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
            }
        }

        // mouth bones are keepers with or without vertices - a mouth shader
        // depends on them
        for (const Mouth& mouth : ctx.in->mouths) {
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(mouth.bonename.c_str(), psource->localBone[j].name.c_str()) == 0)
                    psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
            }
        }

        // eyeball bones likewise
        for (const Eyeball& eye : ctx.in->eyeballs) {
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(eye.bonename.c_str(), psource->localBone[j].name.c_str()) == 0)
                    psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
            }
        }

        // bonemarkuplist: is_bonemerge tags bones used by bonemerge
        // do_not_collapse force-keeps a bone so it survives the
        // unused-bone cull in BuildGlobalBonetable, which CollapseBones never
        // sees.
        for (const BoneMarkup& bm : ctx.in->bonemarkups) {
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(bm.name.c_str(), psource->localBone[j].name.c_str()) != 0)
                    continue;
                if (bm.isBonemerge)
                    psource->boneflags[j] |= BONE_USED_BY_BONE_MERGE;
                if (bm.doNotCollapse)
                    psource->boneflags[j] |= BONE_USED_BY_ATTACHMENT;
            }
        }

        // tag bones used as bone morph drivers
        TagFlexDriverBones(ctx, psource);

        // tag bonerefs as the union of the boneflags of all their children
        for (int k = 0; k < psource->numbones; k++) {
            int nFlags = psource->boneflags[k];
            if (nFlags == 0)
                continue;
            psource->boneref[k] |= nFlags;
            const int merged = psource->boneref[k];
            for (int n = psource->localBone[k].parent; n != -1; n = psource->localBone[n].parent)
                psource->boneref[n] |= merged;
        }

        // $jigglebone / $driverbone / $driveraimat / .vrd bones survive the
        // unreferenced-bone cull under EVERY bone_cull_type (author,
        // 2026-07-26). A constraint whose bone is culled is silently dropped,
        // and a skin-free helper is exactly the shape that gets culled - so
        // protecting it only in CollapseBones was not enough.
        //
        // Only bones that ACTUALLY EXIST in the skeleton are kept: naming a bone
        // that is not there matches nothing here, so it still reaches
        // MapJiggleBones / MapProceduralBones and is reported unused. The
        // "unused" diagnostic keeps meaning "no such bone", not "it got culled".
        //
        // Deliberately marks `boneref`, not `boneflags`: boneref is read in one
        // place, the cull at BuildGlobalBonetable, and never reaches the .mdl -
        // so no bone-flag bit changes. Ancestors are walked because the cull
        // creates bones parent-first; a culled parent would leave the survivor
        // reparented to -1.
        //
        // This is a deliberate DEVIATION from stock studiomdl, which only checks these bones in
        // BoneShouldCollapse. $alwayscollapse still wins: it short-circuits CollapseBones, so the
        // bone is created here and folded there.
        auto keepProceduralBone = [&](const std::string& name) {
            if (name.empty())
                return;
            for (int j = 0; j < psource->numbones; j++) {
                if (_stricmp(psource->localBone[j].name.c_str(), name.c_str()) != 0)
                    continue;
                for (int n = j; n != -1; n = psource->localBone[n].parent)
                    psource->boneref[n] |= kBoneRefProceduralKeep;
                break;
            }
        };
        // (these live on `out` by now - Compile moves them off the input before
        // the bone passes, same as BoneIsProcedural reads them)
        for (const JiggleBone& jb : ctx.out->jigglebones)
            keepProceduralBone(jb.bonename);
        for (const ProceduralBone& pb : ctx.out->proceduralbones) {
            keepProceduralBone(pb.helpername);
            keepProceduralBone(pb.drivername);
            keepProceduralBone(pb.helperparentname);
            keepProceduralBone(pb.driverparentname);
        }
        for (const AimAtBone& ab : ctx.out->aimatbones) {
            keepProceduralBone(ab.bonename);
            keepProceduralBone(ab.parentname);
            // an attachment target wins, like MapProceduralBones - its DMX
            // locator dag must not be kept as a bone
            bool isAttachment = false;
            for (const Attachment& att : ctx.out->attachments)
                isAttachment |= att.name == ab.aimname;
            if (!isAttachment)
                keepProceduralBone(ab.aimname);
        }
    }
}

struct WaitingParent {
    std::string bone, parent;
};

using SourcePoses = std::map<std::string, matrix3x4>; // bind pose in model space, by bone name

static void WarnParentNotFound(const std::string& bone, const std::string& parent) {
    pulse::diag::Warnf("Imported bone %s tried to access parent bone %s and failed!\n",
                       bone.c_str(), parent.c_str());
}

// ---------------------------------------------------------------------------
// InsertPredefinedBones: $definebone entries. Locked bones (pass
// bUnlocked=false) run BEFORE the source union - they force bone order and
// exist even when unused. Unlocked ones run after and only append if missing.
//
// With definedParentsInAnyOrder, a bone whose parent is not in the table yet goes to `waiting`.
// ---------------------------------------------------------------------------
static void InsertPredefinedBones(Ctx& ctx, bool bUnlocked, std::vector<WaitingParent>& waiting) {
    CompiledModel& m = *ctx.out;

    for (const ImportBone& ib : ctx.in->importbones) {
        if (ib.bUnlocked != bUnlocked)
            continue;

        int k = FindGlobalBone(m, ib.name);
        if (k == -1) {
            Bone b;
            b.name = ib.name;
            if (ib.parent.empty()) {
                b.parent = -1;
            } else {
                // a parent that is itself a later import bone is not found yet
                b.parent = FindGlobalBone(m, ib.parent);
                if (b.parent == -1 && ctx.in->definedParentsInAnyOrder)
                    waiting.push_back({ib.name, ib.parent});
                else if (b.parent == -1)
                    WarnParentNotFound(ib.name, ib.parent);
            }
            b.bPreDefined = true;
            b.rawLocal = ib.rawLocal;
            k = static_cast<int>(m.bones.size());
            m.bones.push_back(b);
        }
        m.bones[k].bDontCollapse = DefinedBoneStays(ctx, ib.name.c_str());
        m.bones[k].srcRealign = ib.srcRealign;
        m.bones[k].bPreAligned = ib.bPreAligned;
    }

    // ensure bonemerged bones are tagged
    for (Bone& b : m.bones) {
        if (!(b.flags & BONE_USED_BY_BONE_MERGE) && BoneIsBonemerge(ctx, b.name.c_str()))
            b.flags |= BONE_USED_BY_BONE_MERGE;
    }
}

// Reorders the table so every parent precedes its child. A parent that comes too late moves to just before its first
// child, and the other bones keep their order.
static bool SortParentsFirst(CompiledModel& m, std::string* err) {
    const int n = static_cast<int>(m.bones.size());
    std::vector<int> order;
    std::vector<int> newIndex(n, -1);

    for (int i = 0; i < n; ++i) {
        std::vector<int> chain;
        for (int b = i; b != -1 && newIndex[b] == -1; b = m.bones[b].parent) {
            if (static_cast<int>(chain.size()) == n) {
                if (err) *err = "circular bone hierarchy at bone \"" + m.bones[i].name + "\"";
                return false;
            }
            chain.push_back(b);
        }

        for (auto b = chain.rbegin(); b != chain.rend(); ++b) {
            newIndex[*b] = static_cast<int>(order.size());
            order.push_back(*b);
        }
    }

    std::vector<Bone> sorted;
    sorted.reserve(n);
    for (const int b : order) {
        sorted.push_back(std::move(m.bones[b]));
        int& parent = sorted.back().parent;
        if (parent != -1)
            parent = newIndex[parent];
    }
    m.bones = std::move(sorted);
    return true;
}

// Opens the loop `bone` closed when the sources order the bones the other way around. The source bones in it that
// have a forced parent stay at their bind pose without one until EnforceHierarchy.
static void OpenSourceLoop(Ctx& ctx, int bone, const SourcePoses& sourcePoses) {
    CompiledModel& m = *ctx.out;

    std::vector<int> loop;
    int above = m.bones[bone].parent;
    while (above != -1 && above != bone && loop.size() < m.bones.size()) {
        loop.push_back(above);
        above = m.bones[above].parent;
    }
    if (above != bone)
        return;

    for (const int i : loop) {
        Bone& b = m.bones[i];
        const auto pose = sourcePoses.find(b.name);
        const bool forced = std::any_of(ctx.in->forcedHierarchy.begin(), ctx.in->forcedHierarchy.end(),
                                        [&](const CompileInput::ForcedHierarchy& fh) {
                                            return _stricmp(fh.child.c_str(), b.name.c_str()) == 0;
                                        });
        if (!forced || pose == sourcePoses.end())
            continue;

        b.parent = -1;
        b.rawLocal = pose->second;
    }
}

// Links the definitions InsertPredefinedBones left waiting, now that every bone is in the table.
static bool LinkWaitingParents(Ctx& ctx, const std::vector<WaitingParent>& waiting, const SourcePoses& sourcePoses,
                               std::string* err) {
    CompiledModel& m = *ctx.out;
    if (waiting.empty())
        return true;

    for (const WaitingParent& link : waiting) {
        const int bone = FindGlobalBone(m, link.bone);
        const int parent = FindGlobalBone(m, link.parent);
        if (parent == -1)
            WarnParentNotFound(link.bone, link.parent);

        m.bones[bone].parent = parent;
        OpenSourceLoop(ctx, bone, sourcePoses);
    }
    return SortParentsFirst(m, err);
}

// ---------------------------------------------------------------------------
// EnforceHierarchy: $hierarchy relinks a bone's parent. It runs after boneToPose is built and
// RebuildLocalPose re-derives the locals afterwards, so the bone keeps its world placement and only
// the parent changes. The table is then resorted until every parent precedes its child - the
// insert-a-bone half of stock studiomdl (its $insertbone) is commented out there, so it is absent
// here too.
// ---------------------------------------------------------------------------
static bool EnforceHierarchy(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    for (const CompileInput::ForcedHierarchy& fh : ctx.in->forcedHierarchy) {
        const int j = FindGlobalBone(m, fh.parent);
        const int k = FindGlobalBone(m, fh.child);
        if (j == -1 && !fh.parent.empty()) {
            if (fh.keepIfMissing) {
                pulse::diag::Warnf("Bone \"%s\" keeps its parent: \"%s\" is not in the model.\n",
                                   fh.child.c_str(), fh.parent.c_str());
                continue;
            }
            if (err) *err = "unknown bone: \"" + fh.parent + "\" in forced hierarchy";
            return false;
        }
        if (k == -1) {
            if (err) *err = "unknown bone: \"" + fh.child + "\" in forced hierarchy";
            return false;
        }
        // the resort below cannot catch a bone that is its own parent
        if (j == k) {
            if (err) *err = "bone \"" + fh.child + "\" cannot be its own parent in forced hierarchy";
            return false;
        }

        // Procedural data authored against the old parent moves to the new parent's frame.
        const int o = m.bones[k].parent;
        if (o != j) {
            matrix3x4 identity{};
            identity.m[0][0] = identity.m[1][1] = identity.m[2][2] = 1.0f;
            const matrix3x4 L = pm::ConcatTransforms(
                j >= 0 ? pm::MatrixInvert(m.bones[j].boneToPose) : identity,
                o >= 0 ? m.bones[o].boneToPose : identity);
            const std::string oldName = o >= 0 ? m.bones[o].name : std::string();
            auto isAuthoredParent = [&](const std::string& named, const std::string& child,
                                        bool strict) {
                return FindProcBone(m, child, strict) == k &&
                       (named.empty() || _stricmp(named.c_str(), oldName.c_str()) == 0);
            };
            ReframeProceduralData(m, L, j >= 0 ? m.bones[j].name : std::string(),
                                  isAuthoredParent);
        }
        m.bones[k].parent = j;
    }

    // resort hierarchy - swap any bone that precedes its own parent, relinking from the swap point
    // on. An earlier bone can hang from a swapped one too, which only .mdlasm relinks.
    const bool relinkAll = ctx.in->definedParentsInAnyOrder;
    const int n = static_cast<int>(m.bones.size());
    for (int count = 0, sorted = 0; !sorted;) {
        if (++count > 1000) {
            if (err) *err = "circular bone hierarchy";
            return false;
        }
        sorted = 1;
        for (int i = 0; i < n; i++) {
            const int j = m.bones[i].parent;
            if (j <= i)
                continue;
            std::swap(m.bones[i], m.bones[j]);
            for (int k = relinkAll ? 0 : i; k < n; k++) {
                if (m.bones[k].parent == i)
                    m.bones[k].parent = j;
                else if (m.bones[k].parent == j)
                    m.bones[k].parent = i;
            }
            sorted = 0;
        }
    }
    return true;
}

static BoneRealignEdit FinishedEdit(const src::EditSkeletonOperation& op) {
    BoneRealignEdit edit;
    edit.ignoreAnimation = op.ignoreAnimation;
    edit.line = op.line;
    edit.origin = op.origin;
    edit.angles = op.angles;
    edit.hasOrigin = op.hasOrigin;
    edit.hasAngles = op.hasAngles;
    edit.worldAxes = op.worldAxes;
    edit.absolute = op.absolute;
    edit.affectChildren = op.affectChildren;
    return edit;
}

// ---------------------------------------------------------------------------
// ApplySourceSkeletonEdits: the same skeleton edits on every loaded source, so a bone they remove is gone from the
// meshes, animations and collision alike and nothing a source still holds brings it back. A step no source
// reached warns once, like a .mdlasm Meshes band edit.
//
// Realign steps that need the finished skeleton are collected in ctx.finishedRealigns for RealignBones.
// ---------------------------------------------------------------------------
bool ApplySourceSkeletonEdits(Ctx& ctx, std::string* err) {
    const auto& edits = ctx.in->sourceSkeletonEdits;
    const auto& sources = ctx.in->sources;
    if (edits.empty())
        return true;

    struct Outcome {
        bool failed = false;
        std::string error;
        std::vector<char> reached; // per operation
        std::vector<src::RealignStep> realigns;
    };

    std::vector<src::DefinedBone> definitions;
    for (const ImportBone& bone : ctx.in->importbones)
        definitions.push_back({bone.name, bone.parent, bone.rawLocal, bone.bUnlocked});
    src::DefinedBones defined(std::move(definitions));
    for (const auto& source : sources)
        defined.AddSource(*source, source->kind == src::LoadKind::Model);

    const std::set<std::string> definedPoses = defined.OwnPoses();
    const auto run = [&](src::Source& source, std::vector<Outcome>& results) {
        src::EverySourceEdit everySource{definedPoses, {}};
        for (size_t e = 0; e < edits.size() && source.numbones != 0; ++e) {
            Outcome& outcome = results[e];
            int errorLine = 0;
            outcome.failed = !src::ApplyEditSkeleton(source, edits[e].operations, &outcome.error, &errorLine,
                                                     &outcome.reached, &everySource);
            outcome.realigns = std::move(everySource.realigns);
            if (outcome.failed)
                return;
        }
    };

    // Sources share no data, so each one takes all its edits on one thread.
    std::vector<std::vector<Outcome>> outcomes(sources.size(), std::vector<Outcome>(edits.size()));
    ParallelFor(sources.size(), [&](size_t s) { run(*sources[s], outcomes[s]); });

    // A step that fails on the definitions alone, such as a collapse of every bone, is no fault of the model.
    std::vector<Outcome> definitionOutcomes(edits.size());
    src::Source definitionSkeleton = defined.Skeleton();
    run(definitionSkeleton, definitionOutcomes);

    // Errors and warnings come in edit order, then source order.
    for (size_t e = 0; e < edits.size(); ++e) {
        const auto& edit = edits[e];
        std::vector<char> reached(edit.operations.size(), 0);
        for (const std::vector<Outcome>& perEdit : outcomes) {
            const Outcome& outcome = perEdit[e];
            if (outcome.failed) {
                if (err) *err = edit.label + ": " + outcome.error;
                return false;
            }
            for (size_t i = 0; i < outcome.reached.size(); ++i)
                reached[i] |= outcome.reached[i];
        }

        std::map<size_t, src::RealignPicks> picks;
        for (size_t s = 0; s < sources.size(); ++s)
            for (const src::RealignStep& step : outcomes[s][e].realigns)
                picks[step.operation].Add(step, sources[s]->kind == src::LoadKind::Model ? src::RealignPicks::Mesh
                                                                                         : src::RealignPicks::File);
        const Outcome& definitionOutcome = definitionOutcomes[e];
        for (const src::RealignStep& step : definitionOutcome.realigns)
            picks[step.operation].Add(step, src::RealignPicks::Definition);

        for (const auto& [operation, pick] : picks) {
            pick.AddTurned(ctx.realignedInSources);
            std::vector<std::string> waiting = pick.Waiting();
            if (waiting.empty())
                continue;

            // Selecting a bone only a definition has counts when a realign uses it.
            for (size_t i = 0; i < operation && i < definitionOutcome.reached.size(); ++i)
                reached[i] |= definitionOutcome.reached[i];
            const src::EditSkeletonOperation& op = edit.operations[operation];
            ctx.finishedRealigns.push_back({std::move(waiting), FinishedEdit(op), op.autoRealign, edit.label});
        }

        for (size_t i = 0; i < reached.size(); ++i) {
            const auto& op = edit.operations[i];
            if (reached[i] || op.ignoreSelectWarn)
                continue;

            const std::string text = src::EditSkeletonMissWarning(op);
            if (!text.empty())
                pulse::diag::WarnAt({}, edit.label + ": " + text);
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// BuildGlobalBonetable + BuildGlobalBoneToPose
// ---------------------------------------------------------------------------
bool BuildGlobalBonetable(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    std::vector<WaitingParent> waiting;
    SourcePoses sourcePoses;
    InsertPredefinedBones(ctx, false, waiting);

    // The first source to name a bone sets its bind pose, so the ones the model is built from go
    // before those only used for animation.
    std::vector<src::Source*> ordered;
    for (auto& sp : ctx.in->sources)
        ordered.push_back(sp.get());
    std::stable_partition(ordered.begin(), ordered.end(), [](const src::Source* s) {
        return std::any_of(s->boneref.begin(), s->boneref.end(), [](int ref) { return ref != 0; });
    });

    for (src::Source* psource : ordered) {
        if (psource->numbones == 0)
            continue;

        std::vector<matrix3x4> srcBoneToWorld;
        BuildRawTransformsBind(ctx, psource, srcBoneToWorld);

        src::SourceAnim* bind = src::FindSourceAnim(*psource, "BindPose");
        if (!bind && !psource->anims.empty())
            bind = &psource->anims[0];

        for (int j = 0; j < psource->numbones; j++) {
            // bones nothing references at all die here, before CollapseBones
            // ever sees them. bone_cull_type 2 (none) keeps
            // them: the script asked for the skeleton verbatim. Non-skeletal
            // bones (a DmeJoint holding a DmeMesh, and the synthetic
            // defaultRoot) are exempt - exporter noise, same exemption
            // CollapseBones makes for "none".
            if (psource->boneref[j] == 0 &&
                (ctx.in->boneCullType != BoneCullType::None ||
                 (ctx.out->gflags & STUDIOHDR_FLAGS_STATIC_PROP) != 0 ||
                 psource->localBone[j].isNonSkeletal ||
                 BoneIsAlwaysCollapse(ctx, psource->localBone[j].name.c_str())))
                continue;

            int k = FindGlobalBone(m, psource->localBone[j].name);
            if (k == -1) {
                // create new bone
                Bone b;
                b.name = psource->localBone[j].name;
                int n = psource->localBone[j].parent;
                if (n != -1)
                    b.parent = FindGlobalBone(m, psource->localBone[n].name);
                else
                    b.parent = -1;
                b.flags = psource->boneflags[j];
                b.skinned = (psource->boneflags[j] & BONE_USED_BY_VERTEX_LOD0) != 0;
                b.isNonSkeletal = psource->localBone[j].isNonSkeletal;
                if (b.parent == -1 || !m.bones[b.parent].bPreAligned) {
                    if (ctx.in->bindPoseSource && !ctx.in->bindPoseMeshOnly) {
                        b.rawLocal = n == -1 ? srcBoneToWorld[j] :
                            pm::ConcatTransforms(pm::MatrixInvert(srcBoneToWorld[n]),
                                                 srcBoneToWorld[j]);
                    } else {
                        pm::AngleMatrix(bind->frames[0][j].rot, bind->frames[0][j].pos, b.rawLocal);
                    }
                } else {
                    // convert the local relative position into a realigned
                    // relative position
                    matrix3x4 srcParentBoneToWorld =
                        pm::ConcatTransforms(srcBoneToWorld[n], m.bones[b.parent].srcRealign);
                    matrix3x4 invSrcParentBoneToWorld = pm::MatrixInvert(srcParentBoneToWorld);
                    b.rawLocal = pm::ConcatTransforms(invSrcParentBoneToWorld, srcBoneToWorld[j]);
                }

                // bones named by a $definebone never collapse
                for (const ImportBone& ib : ctx.in->importbones) {
                    if (_stricmp(b.name.c_str(), ib.name.c_str()) == 0)
                        b.bDontCollapse = DefinedBoneStays(ctx, ib.name.c_str());
                }
                if (!waiting.empty())
                    sourcePoses.emplace(b.name, srcBoneToWorld[j]);
                m.bones.push_back(b);
                continue;
            }

            // accumulate flags
            m.bones[k].flags |= psource->boneflags[j];
            if (psource->boneflags[j] & BONE_USED_BY_VERTEX_LOD0)
                m.bones[k].skinned = true;
            if (!psource->localBone[j].isNonSkeletal)
                m.bones[k].isNonSkeletal = false;
        }
    }

    InsertPredefinedBones(ctx, true, waiting);
    if (!LinkWaitingParents(ctx, waiting, sourcePoses, err))
        return false;

    // BuildGlobalBoneToPose
    for (size_t k = 0; k < m.bones.size(); k++) {
        if (m.bones[k].parent == -1)
            m.bones[k].boneToPose = m.bones[k].rawLocal;
        else
            m.bones[k].boneToPose =
                pm::ConcatTransforms(m.bones[m.bones[k].parent].boneToPose, m.bones[k].rawLocal);
    }

    if (!EnforceHierarchy(ctx, err))
        return false;

    // tag parent bones with the flags of their children (RemapBones inline block)
    for (size_t k = 0; k < m.bones.size(); k++) {
        int n = m.bones[k].parent;
        while (n != -1) {
            m.bones[n].flags |= m.bones[k].flags;
            n = m.bones[n].parent;
        }
    }
    return true;
}

// CollapseBones: by default, folds away bones with no animation and no special use.
// Roots always count as animated; others when a clip moves, turns or scales them.
static bool BoneHasAnimation(Ctx& ctx, const char* pName) {
    CompiledModel& m = *ctx.out;
    if (m.anims.empty())
        return false;

    int globalIndex = FindGlobalBone(m, pName);
    // don't check root bones for animation
    if (globalIndex >= 0 && m.bones[globalIndex].parent == -1)
        return true;

    for (Anim& a : m.anims) {
        src::Source* psource = a.src;
        if (!psource)
            continue;
        src::SourceAnim* pSourceAnim = src::FindSourceAnim(*psource, a.animationname.c_str());
        if (!pSourceAnim)
            continue;
        int boneIndex = FindLocalBoneNamed(psource, pName);
        if (boneIndex < 0)
            continue;

        bool first = true;
        Vector3 pos;
        RadianEuler rot;
        int n = a.startframe - pSourceAnim->startframe;
        for (int j = 0; j < a.numframes; j++) {
            const src::SrcBonePose& f = pSourceAnim->frames[j + n][boneIndex];
            if (IsBoneScaled(f.scale))
                return true;
            if (first) {
                pos = f.pos;
                rot = f.rot;
                first = false;
            } else {
                if (!VectorCompareEpsilon(pos, f.pos, 0.01f) ||
                    !VectorCompareEpsilon(rot, f.rot, 0.01f))
                    return true;
            }
        }
    }
    return false;
}

static bool BoneHasChildren(const CompiledModel& m, int k) {
    for (const Bone& b : m.bones) {
        if (b.parent == k)
            return true;
    }
    return false;
}

void CollapseBones(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const BoneCullType cull = ctx.in->boneCullType;

    // leaf-only prunes one layer per pass: a bone becomes a leaf only after its
    // last child goes, and the forward walk has already moved past the parent.
    bool collapsedAny;
    int collapsedCount = 0;
    do {
        collapsedAny = false;
        for (int k = 0; k < static_cast<int>(m.bones.size()); k++) {
            if (m.bones[k].bDontCollapse)
                continue;

            // $alwayscollapse overrules every keep below
            const bool always = BoneIsAlwaysCollapse(ctx, m.bones[k].name.c_str());

            // "none" keeps every bone the script authored. Non-skeletal bones (mesh dags,
            // defaultRoot) are exempt - exporter noise, not part of the skeleton.
            if (cull == BoneCullType::None && !m.bones[k].isNonSkeletal && !always)
                continue;

            // "leaf only" never reparents: an unreferenced bone that still has
            // children stays where it is.
            if (cull == BoneCullType::LeafOnly && BoneHasChildren(m, k))
                continue;

            if (cull == BoneCullType::Skinned && m.bones[k].skinned && !always)
                continue;

            // BoneShouldCollapse. $donotcollapse is checked first so it wins
            // over $alwayscollapse.
            if (!always &&
               (BoneIsDoNotCollapse(ctx, m.bones[k].name.c_str()) ||
                BoneHasAnimation(ctx, m.bones[k].name.c_str()) ||
                BoneIsIK(ctx, m.bones[k].name.c_str()) ||
                BoneHasAttachments(ctx, m.bones[k].name.c_str()) ||
                BoneHasHitbox(ctx, m.bones[k].name.c_str()) ||
                BoneIsBonemerge(ctx, m.bones[k].name.c_str()) ||
                BoneIsProcedural(ctx, m.bones[k].name.c_str()) ||
                BoneIsProceduralControl(ctx, m.bones[k].name.c_str()) ||
                BoneIsProceduralDependency(ctx, m.bones[k].name.c_str()) ||
                BoneIsFlexDriver(ctx, m.bones[k].name.c_str()) ||
                BoneIsPhysics(ctx, m.bones[k].name.c_str())))
                continue;

            // collapse: remove bone k, reparent children
            ResolveProceduralParentCollapse(ctx, k);
            int mParent = m.bones[k].parent;
            std::printf("Collapsing bone \"%s\" into \"%s\"\n", m.bones[k].name.c_str(),
                        mParent >= 0 ? m.bones[mParent].name.c_str() : "<root>");
            collapsedCount++;
            m.bones.erase(m.bones.begin() + k);
            for (size_t j = k; j < m.bones.size(); j++) {
                if (m.bones[j].parent == k)
                    m.bones[j].parent = mParent;
                else if (m.bones[j].parent >= k)
                    m.bones[j].parent = m.bones[j].parent - 1;
            }
            collapsedAny = true;
            k--;
        }
    } while (collapsedAny && cull == BoneCullType::LeafOnly);

    if (collapsedCount)
        std::printf("Collapsed %d bone(s), %zu remaining\n", collapsedCount, m.bones.size());
}

// RebuildLocalPose
void RebuildLocalPose(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    std::vector<matrix3x4> boneToPose(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++)
        boneToPose[k] = m.bones[k].boneToPose;

    std::vector<matrix3x4> poseToBone(m.bones.size());
    for (size_t k = 0; k < m.bones.size(); k++) {
        if (m.bones[k].parent == -1)
            m.bones[k].rawLocal = boneToPose[k];
        else
            m.bones[k].rawLocal =
                pm::ConcatTransforms(poseToBone[m.bones[k].parent], boneToPose[k]);
        pm::MatrixAngles(m.bones[k].rawLocal, m.bones[k].rot, m.bones[k].pos);
        m.bones[k].boneToPose = boneToPose[k];
        poseToBone[k] = pm::MatrixInvert(boneToPose[k]);
        m.bones[k].poseToBone = poseToBone[k];
    }
}

} // namespace pulse::compile::detail
