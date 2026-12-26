// physics.cpp - collision models and ragdolls.

#include "compile/stages.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "minicollision.h"
#include "vhacd_hull.h"

namespace pulse::compile::detail {

namespace phys = pulse::phys;

// ---------------------------------------------------------------------------
//
// This is the SINGLE-BODY path. There is no $collisionmodel / $collisionjoints
// split: the bone set the collision geometry resolves to decides which it is,
// and more than one bone means a ragdoll (below).
// ---------------------------------------------------------------------------

// Collision geometry lives in the source's global-pose vertices, which
// RemapVertices has already produced, plus the shape's authored offset.
// The framing every shape gets, whichever kind it is: scale, then rotate, then
// translate. Scale-first is what makes import_scale mean "resize the mesh"
// rather than "resize the mesh and its offset" - the offset stays in model
// units so it does not silently move when the scale changes.
struct ShapeFraming {
    matrix3x4 rot{};
    bool rotate = false;
    float scale = 1.0f;
    Vector3 offset{};
};

static ShapeFraming MakeShapeFraming(const PhysicsShape& shape) {
    ShapeFraming f;
    f.rotate = shape.offsetAnglesSet;
    if (f.rotate)
        pm::AngleMatrixDeg(shape.offsetAngles, f.rot);
    f.scale = shape.importScale;
    f.offset = shape.offsetOrigin;
    return f;
}

static Vector3 ApplyShapeFraming(const ShapeFraming& f, Vector3 p) {
    if (f.scale != 1.0f) {
        p.x *= f.scale;
        p.y *= f.scale;
        p.z *= f.scale;
    }
    if (f.rotate)
        p = pm::VectorRotate(p, f.rot);
    return {p.x + f.offset.x, p.y + f.offset.y, p.z + f.offset.z};
}

// Bind pose -> model space for a single body, per bone: the first animation's frame 0, which is
// how the prop stands in game. Without a usable animation it is the model's own transform.
static std::vector<matrix3x4> SingleBodyPose(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const Vector3& adjust = ctx.in->adjust;

    matrix3x4 modelXform;
    pm::AngleMatrix(ctx.defaultRotation, modelXform);
    MatrixSetColumn(pm::VectorRotate({-adjust.x, -adjust.y, -adjust.z}, modelXform), 3, modelXform);
    std::vector<matrix3x4> pose(m.bones.size(), modelXform);

    for (Anim& anim : m.anims) {
        if ((anim.flags & (STUDIO_DELTA | STUDIO_OVERRIDE)) || anim.numframes < 1 ||
            anim.sanim.empty())
            continue;

        CalcBoneTransforms(ctx, anim, 0, pose);
        for (size_t k = 0; k < m.bones.size(); k++)
            pose[k] = pm::ConcatTransforms(pose[k], pm::MatrixInvert(m.bones[k].boneToPose));
        break;
    }
    return pose;
}

static Vector3 SkinPoint(const Vector3& p, const src::SrcBoneWeight& weights,
                         const std::vector<matrix3x4>& pose) {
    Vector3 posed{0.0f, 0.0f, 0.0f};
    float total = 0.0f;
    for (int i = 0; i < weights.numbones; i++) {
        const int bone = weights.bone[i];
        if (bone < 0 || bone >= static_cast<int>(pose.size()))
            continue;
        const Vector3 moved = pm::VectorTransform(p, pose[bone]);
        posed.x += moved.x * weights.weight[i];
        posed.y += moved.y * weights.weight[i];
        posed.z += moved.z * weights.weight[i];
        total += weights.weight[i];
    }
    if (total <= 0.0f)
        return pose.empty() ? p : pm::VectorTransform(p, pose[0]);
    return {posed.x / total, posed.y / total, posed.z / total};
}

static void GatherShapeVerts(const PhysicsShape& shape, bool assumeWorldspace,
                      const std::vector<matrix3x4>& pose, std::vector<phys::Vec3>& out) {
    const src::Source* ps = shape.source;
    const bool haveGlobal = !assumeWorldspace && ps->globalVertices.size() >= ps->vertex.size();
    const ShapeFraming framing = MakeShapeFraming(shape);

    out.clear();
    out.reserve(ps->vertex.size());
    for (size_t i = 0; i < ps->vertex.size(); i++) {
        Vector3 p = haveGlobal ? ps->globalVertices[i].position : ps->vertex[i].position;
        p = ApplyShapeFraming(framing, p);
        if (haveGlobal)
            p = SkinPoint(p, ps->globalVertices[i].boneweight, pose);
        out.push_back({p.x, p.y, p.z});
    }
}

// IsApproximatelyPlanar. A hull thinner than the epsilon is not a solid -
// IVP would build a degenerate ledge from it.
static bool IsApproximatelyPlanar(const std::vector<phys::Vec3>& verts, float epsilon) {
    const int vertCount = static_cast<int>(verts.size());
    if (vertCount < 4)
        return true;

    auto toV3 = [](const phys::Vec3& v) { return Vector3{v.x, v.y, v.z}; };
    auto sub = [](const phys::Vec3& a, const phys::Vec3& b) {
        return Vector3{a.x - b.x, a.y - b.y, a.z - b.z};
    };

    int v0 = 1, v1 = 2;
    Vector3 normal{0, 0, 0};
    while (v0 < vertCount && v1 < vertCount) {
        Vector3 edge0 = sub(verts[v0], verts[0]);
        Vector3 edge1 = sub(verts[v1], verts[0]);
        normal = CrossProduct(edge0, edge1);
        float len = pm::VectorNormalize(normal);
        if (len > 0.001f)
            break;
        if (VectorLength(edge0) < 0.001f) { v0++; v1++; }
        else                              { v1++; }
    }

    float minDist = DotProduct(normal, toV3(verts[0]));
    float maxDist = minDist;
    for (int i = 0; i < vertCount; i++) {
        float d = DotProduct(toV3(verts[i]), normal);
        if (d < minDist) minDist = d;
        else if (d > maxDist) maxDist = d;
        if (fabsf(maxDist - minDist) > epsilon)
            return false;
    }
    return true;
}

// BuildVertWeldTable: fold vertices that share a position and a roughly
// matching normal onto their first occurrence, so island flood-fill sees the
// mesh as connected across duplicated seam verts.
static void BuildVertWeldTable(const src::Source* ps, float posEpsilon, float normalEpsilon,
                        std::vector<int>& weldTable) {
    const int n = static_cast<int>(ps->vertex.size());
    weldTable.assign(n, 0);
    for (int i = 0; i < n; i++) {
        weldTable[i] = i;
        for (int j = 0; j < i; j++) {
            Vector3 d{ps->vertex[j].position.x - ps->vertex[i].position.x,
                      ps->vertex[j].position.y - ps->vertex[i].position.y,
                      ps->vertex[j].position.z - ps->vertex[i].position.z};
            float dist = VectorLength(d);
            float normalDist = DotProduct(ps->vertex[j].normal, ps->vertex[i].normal);
            if (dist <= posEpsilon && normalDist > normalEpsilon) {
                weldTable[i] = j;
                break;
            }
        }
    }
}

// One triangle with SOURCE-global vertex indices.
struct SrcTri { int a, b, c; };

// Every face of the source, with mesh-relative indices lifted to source-global.
static void CollectSourceFaces(const src::Source* ps, std::vector<SrcTri>& out) {
    out.clear();
    for (int i = 0; i < ps->nummeshes; i++) {
        const src::SrcMesh& mesh = ps->mesh[ps->meshindex[i]];
        for (int j = 0; j < mesh.numfaces; j++) {
            const src::SrcFace& f = ps->face[mesh.faceoffset + j];
            out.push_back({static_cast<int>(f.a) + mesh.vertexoffset,
                           static_cast<int>(f.b) + mesh.vertexoffset,
                           static_cast<int>(f.c) + mesh.vertexoffset});
        }
    }
}

// BuildConvexListByVertID: bucket vertices by their label, in first-seen
// order. A label outside [0, totalSourceFaces] is a vertex no face reached.
static void BucketByVertID(std::vector<int>& vertID, int totalSourceFaces,
                    std::vector<std::vector<int>>& groupsOut) {
    const int numVerts = static_cast<int>(vertID.size());
    for (int i = 0; i < numVerts; i++) {
        if (vertID[i] < 0 || vertID[i] > totalSourceFaces)
            continue;
        const int id = vertID[i];
        std::vector<int> group;
        for (int j = i; j < numVerts; j++) {
            if (vertID[j] == id) {
                group.push_back(j);
                vertID[j] = -1;
            }
        }
        groupsOut.push_back(std::move(group));
    }
}

// BuildConvexListForFaceList: label every vertex with the lowest face id
// reachable through shared (welded) vertices, iterating to a fixpoint, then
// bucket. Each bucket is a disjoint mesh island and becomes its own convex
// piece.
//
// This is NOT convex decomposition - it splits geometry that is already
// physically separate. Genuine concave-solid decomposition is not implemented.
//
// `faces` may be a subset of the source (the ragdoll path passes one bone's faces), but the
// sentinel is keyed to the source's TOTAL face count, exactly as stock studiomdl keys it to
// pmodel->numfaces.
static void BuildIslandsForFaces(const src::Source* ps, const std::vector<SrcTri>& faces,
                          int totalSourceFaces, float posEpsilon, float normalEpsilon,
                          std::vector<std::vector<int>>& islandsOut) {
    islandsOut.clear();
    const int numVerts = static_cast<int>(ps->vertex.size());
    if (numVerts == 0 || faces.empty())
        return;

    std::vector<int> weldTable;
    BuildVertWeldTable(ps, posEpsilon, normalEpsilon, weldTable);

    // a welded-away vertex gets -1 and is skipped; everything else starts above
    // every face id so the first pass can only lower it
    std::vector<int> vertID(numVerts);
    for (int i = 0; i < numVerts; i++)
        vertID[i] = (weldTable[i] != i) ? -1 : totalSourceFaces + 1;

    const int numFaces = static_cast<int>(faces.size());
    int marked = 0;
    do {
        marked = 0;
        for (int i = 0; i < numFaces; i++) {
            int a = weldTable[faces[i].a];
            int b = weldTable[faces[i].b];
            int c = weldTable[faces[i].c];
            int newid = i;
            if (vertID[a] < newid) newid = vertID[a];
            if (vertID[b] < newid) newid = vertID[b];
            if (vertID[c] < newid) newid = vertID[c];
            if (vertID[a] != newid) { vertID[a] = newid; marked++; }
            if (vertID[b] != newid) { vertID[b] = newid; marked++; }
            if (vertID[c] != newid) { vertID[c] = newid; marked++; }
        }
    } while (marked != 0);

    BucketByVertID(vertID, totalSourceFaces, islandsOut);
}

// BuildSingleConvexForFaceList: every vertex the face list touches goes
// into one group - one hull for the whole set, no island split.
static void BuildSingleGroupForFaces(const src::Source* ps, const std::vector<SrcTri>& faces,
                              int totalSourceFaces,
                              std::vector<std::vector<int>>& groupsOut) {
    groupsOut.clear();
    std::vector<int> vertID(ps->vertex.size(), -1);
    for (const SrcTri& f : faces) {
        vertID[f.a] = 1;
        vertID[f.b] = 1;
        vertID[f.c] = 1;
    }
    BucketByVertID(vertID, totalSourceFaces, groupsOut);
}

// Turn vertex groups into convex hulls. Shared by the single-body and ragdoll paths.
//
// Deviation from stock studiomdl: it sets bValid=false on a planar piece or an over-budget count,
// and the jointed path then throws away every hull for that bone. We warn and keep the good pieces
// instead - losing a whole limb's collision because one face of it came out flat is worse than a
// slightly wrong hull. A hull that builds but is not a closed 2-manifold is still fatal.
static bool BuildConvexesForGroups(const std::vector<std::vector<int>>& groups,
                            const std::vector<phys::Vec3>& verts, const char* shapeName,
                            bool remove2d, unsigned int gameData,
                            std::vector<phys::Convex*>& out, std::string* err) {
    for (const std::vector<int>& group : groups) {
        if (group.size() < 3)
            continue;
        std::vector<phys::Vec3> pieceVerts;
        pieceVerts.reserve(group.size());
        for (int idx : group) {
            if (idx < static_cast<int>(verts.size()))
                pieceVerts.push_back(verts[idx]);
        }

        const float kPlanarEpsilon = 0.5f;
        if (IsApproximatelyPlanar(pieceVerts, kPlanarEpsilon)) {
            if (remove2d)
                continue;
            pulse::diag::Warnf("physics shape \"%s\" has 2-dimensional geometry "
                        "(less than %.3f inches thick)\n",
                        shapeName, kPlanarEpsilon);
        }

        std::string hullErr;
        phys::Convex* convex = phys::ConvexFromVerts(
            pieceVerts.data(), static_cast<int>(pieceVerts.size()), &hullErr);
        if (!convex) {
            if (!hullErr.empty()) {
                // a built-but-unusable hull is fatal: IVP would walk off it at
                // runtime and corrupt memory in-game
                if (err) *err = std::string("physics shape \"") + shapeName + "\": " + hullErr;
                return false;
            }
            continue; // degenerate piece - skip it, the fallback covers us
        }
        phys::SetConvexGameData(convex, gameData);
        out.push_back(convex);
    }
    return true;
}

// A solid's hulls all land in one IVP compact surface, so their vertex counts
// add up. Past the ceiling vphysics crashes on load, so this is fatal rather
// than a warning - see kMaxSolidVerts.
static bool CheckSolidVertBudget(const std::vector<phys::Convex*>& convexes, const char* solidName,
                          std::string* err) {
    int total = 0;
    for (const phys::Convex* c : convexes)
        total += phys::ConvexVertexCount(c);
    if (total <= lim::kMaxSolidVerts)
        return true;
    if (err) *err = "collision body \"" + std::string(solidName) + "\" totals " +
                    std::to_string(total) + " hull vertices across " +
                    std::to_string(convexes.size()) + " pieces, over the " +
                    std::to_string(lim::kMaxSolidVerts) + " ceiling - lower "
                    "decimation_factor, bound max_hulls, or simplify the collision mesh";
    return false;
}

// FixBoneList: a bone the collapse pass removed has no global slot, so
// the body it would have carried slides up to the nearest surviving ancestor.
// Returns the global bone index and, in nodeOut, the LOCAL bone that owns it -
// which is the bone space the hull must be built in.
static int ResolveLocalBoneToGlobal(const src::Source* ps, int node, int* nodeOut) {
    int guard = 0;
    // MapSources points a collapsed bone at its ancestor's slot, so walk until
    // the local bone actually owns the slot it maps to.
    while (node >= 0 && (ps->boneLocalToGlobal[node] < 0 ||
                         ps->boneGlobalToLocal[ps->boneLocalToGlobal[node]] != node)) {
        if (guard++ > lim::kMaxSrcBones)
            return -1;
        node = ps->localBone[node].parent;
    }
    if (node < 0)
        return -1;
    if (nodeOut) *nodeOut = node;
    return ps->boneLocalToGlobal[node];
}

// CreateCollide: a very elongated body tumbles unrealistically, so stock studiomdl damps its
// rotation. The AABB is handed back because the single-body path also needs it to widen the render
// hull.
static void ApplyLongBodyRotdamping(const phys::Collide* collide, PhysicsSolid& solid,
                             phys::Vec3* minsOut = nullptr, phys::Vec3* maxsOut = nullptr) {
    phys::Vec3 mins, maxs;
    phys::CollideGetAABB(collide, &mins, &maxs);
    if (minsOut) *minsOut = mins;
    if (maxsOut) *maxsOut = maxs;

    float size[3] = {maxs.x - mins.x, maxs.y - mins.y, maxs.z - mins.z};
    int largest = 0;
    for (int i = 0; i < 3; i++)
        if (size[i] > size[largest]) largest = i;
    float tmp[3] = {size[0], size[1], size[2]};
    tmp[largest] = 0;
    float len = sqrtf(tmp[0] * tmp[0] + tmp[1] * tmp[1] + tmp[2] * tmp[2]);
    if (len > 0 && (size[largest] / len) > 9)
        solid.rotdamping = 1.0f;
}

// Per-body markup overrides on top of the container defaults. Presence is what
// counts, so an authored 0 beats a nonzero default.
static void ApplyMarkupsToSolid(const CompiledModel& m, const CompileInput& in, PhysicsSolid& solid) {
    for (const PhysicsMarkup& mk : in.physMarkups) {
        int bone = FindGlobalBone(m, mk.bonename);
        if (bone < 0 || bone != solid.bone)
            continue;
        if (mk.massBiasSet)    solid.massBias = mk.massBias;
        if (mk.massSet)        solid.fixedMass = mk.mass;
        if (mk.inertiaSet)     solid.inertia = mk.inertia;
        if (mk.dampingSet)     solid.damping = mk.damping;
        if (mk.rotdampingSet)  solid.rotdamping = mk.rotdamping;
    }
}

// One pass, so a ragdoll does not repeat the same warning per body.
static void WarnUnknownMarkupBones(const CompiledModel& m, const CompileInput& in) {
    for (const PhysicsMarkup& mk : in.physMarkups) {
        if (FindGlobalBone(m, mk.bonename) < 0) {
            pulse::diag::Warnf("physics markup \"%s\" names unknown bone \"%s\" - ignored\n",
                        mk.name.c_str(), mk.bonename.c_str());
        }
    }
}

// ---------------------------------------------------------------------------
//
// Two things differ from the single-body path and drive everything else:
//   1. Geometry is partitioned per bone (a face joins the bone its verts are
//      weighted to) instead of unioned into one hull.
//   2. Each body's hull is emitted in ITS OWN BONE'S local space, not global
//      pose space, so the hull tracks the bone as the ragdoll moves.
// ---------------------------------------------------------------------------

struct RagdollBody {
    int globalBone = -1;
    std::string name;       // global bone name
    std::string parentName; // nearest parent candidate, "" = none
    std::vector<phys::Convex*> convexes;
};

static int FindBodyByName(const std::vector<RagdollBody>& bodies, const std::string& name) {
    for (size_t i = 0; i < bodies.size(); i++)
        if (_stricmp(bodies[i].name.c_str(), name.c_str()) == 0)
            return static_cast<int>(i);
    return -1;
}

static int FindSolidByName(const std::vector<PhysicsSolid>& solids, const std::string& name) {
    for (size_t i = 0; i < solids.size(); i++)
        if (_stricmp(solids[i].name.c_str(), name.c_str()) == 0)
            return static_cast<int>(i);
    return -1;
}

// FixParent: walk up the skeleton until a bone that actually has a body
// turns up. A constraint or a parent link that lands on a collapsed or skipped
// bone has to attach to whatever survived above it.
static std::string FixParentBone(const CompiledModel& m, const std::vector<RagdollBody>& bodies,
                          std::string name) {
    int guard = 0;
    while (!name.empty()) {
        if (FindBodyByName(bodies, name) >= 0)
            return name;
        if (guard++ > lim::kMaxBones)
            break;
        int bi = m.FindBone(name.c_str());
        if (bi < 0)
            return "";
        int parent = m.bones[bi].parent;
        if (parent < 0)
            return "";
        name = m.bones[parent].name;
    }
    return "";
}

// Same walk, once the bodies have become solids.
static std::string FixParentSolid(const CompiledModel& m, std::string name) {
    int guard = 0;
    while (!name.empty()) {
        if (FindSolidByName(m.physSolids, name) >= 0)
            return name;
        if (guard++ > lim::kMaxBones)
            break;
        int bi = m.FindBone(name.c_str());
        if (bi < 0)
            return "";
        int parent = m.bones[bi].parent;
        if (parent < 0)
            return "";
        name = m.bones[parent].name;
    }
    return "";
}

// SortCollisionList: a body must be written after its parent, because a ragdollconstraint names
// both by solid index. stock studiomdl builds the list by prepending (so it comes out in reverse
// bone order) and then bubbles parents ahead of children; both halves are reproduced so the solid
// numbering matches what studiomdl would have produced.
static void SortRagdollBodies(std::vector<RagdollBody>& bodies) {
    std::reverse(bodies.begin(), bodies.end());

    const int count = static_cast<int>(bodies.size());
    bool swapped = true;
    int passes = 0;
    while (swapped) {
        if (++passes > count * count + 10) {
            pulse::diag::Warnf("physics body hierarchy has a cycle - stopping sort "
                        "after %d passes\n", passes);
            break;
        }
        swapped = false;
        for (int i = 0; i < count; i++) {
            const std::string& parent = bodies[i].parentName;
            if (parent.empty())
                continue;
            if (_stricmp(bodies[i].name.c_str(), parent.c_str()) == 0)
                continue;
            int j = 0;
            for (; j < count; j++) {
                if (j == i) continue;
                if (_stricmp(parent.c_str(), bodies[j].name.c_str()) == 0)
                    break;
            }
            if (j > i && j < count) {
                std::swap(bodies[i], bodies[j]);
                swapped = true;
            }
        }
    }
}

// FixCollisionHierarchy tail: every bone points at the solid that drives
// it - its own if it has one, otherwise the nearest ancestor's, falling back to
// solid 0 for anything above the root body.
static void AssignPhysicsBones(CompiledModel& m) {
    for (Bone& b : m.bones)
        b.physicsbone = -1;
    for (size_t i = 0; i < m.physSolids.size(); i++) {
        int bi = m.FindBone(m.physSolids[i].name.c_str());
        if (bi >= 0)
            m.bones[bi].physicsbone = static_cast<int>(i);
    }
    for (size_t i = 0; i < m.bones.size(); i++) {
        if (m.bones[i].physicsbone >= 0)
            continue;
        int idx = m.bones[i].parent;
        int found = -1;
        while (idx >= 0) {
            found = m.bones[idx].physicsbone;
            if (found >= 0)
                break;
            idx = m.bones[idx].parent;
        }
        m.bones[i].physicsbone = (found >= 0) ? found : 0;
    }
}

// import_type 2: drop every face that is not on parent_bone. A face is judged
// by its verts' DOMINANT bone, the same rule the physics-bone scan uses, and
// all three have to agree - a face straddling the boundary belongs to whatever
// body owns the other side of it.
static bool FilterFacesToBone(const CompiledModel& m, const PhysicsShape& shape,
                       std::vector<SrcTri>& faces, std::string* err) {
    const src::Source* ps = shape.source;
    const bool haveGlobal = ps->globalVertices.size() >= ps->vertex.size();

    int target = -1;
    if (haveGlobal) {
        target = FindGlobalBone(m, shape.parentBone);
    } else {
        target = FindLocalBoneNamed(ps, shape.parentBone.c_str());
    }
    if (target < 0) {
        if (err) *err = "physics shape \"" + shape.name + "\" names parent_bone \"" +
                        shape.parentBone + "\" which the collision mesh does not use";
        return false;
    }

    auto onTarget = [&](int vi) {
        if (vi < 0 || vi >= static_cast<int>(ps->vertex.size()))
            return false;
        const src::SrcBoneWeight& bw =
            haveGlobal ? ps->globalVertices[vi].boneweight : ps->vertex[vi].boneweight;
        if (bw.numbones <= 0)
            return false;
        return bw.bone[0] == target; // weights are sorted descending
    };

    std::vector<SrcTri> kept;
    kept.reserve(faces.size());
    for (const SrcTri& f : faces)
        if (onTarget(f.a) && onTarget(f.b) && onTarget(f.c))
            kept.push_back(f);
    faces.swap(kept);
    return true;
}

// ---- PhysicsShapeFromRender ($generatemodel / $generatejoint) --------------
//
// The hulls a generated shape produced, in GLOBAL POSE space. The ragdoll path
// moves them into bone space afterwards; the single-body path uses them as-is.
struct GeneratedShape {
    int globalBone = -1;
    std::string name;
    int maxConvex = lim::kMaxConvexPieces;
    std::vector<std::vector<phys::Vec3>> hulls;
};

// Every render source the model actually uses, minus the shape's exception
// filter, de-duplicated (a source shared by several bodygroup choices must not
// contribute its geometry twice).
static void CollectRenderSources(const CompiledModel& m, const PhysicsShape& shape,
                          std::vector<const src::Source*>& out) {
    if (shape.source) {
        out.push_back(shape.source);
        return;
    }
    for (const Model& model : m.models) {
        const src::Source* ps = model.source;
        if (!ps)
            continue; // the "blank" bodygroup choice
        if (std::find(shape.exceptionSources.begin(), shape.exceptionSources.end(), ps) !=
            shape.exceptionSources.end())
            continue;
        if (std::find(out.begin(), out.end(), ps) == out.end())
            out.push_back(ps);
    }
}

// Flatten the render geometry into one triangle mesh for the decomposer.
// A face is kept only when ALL THREE of its verts pass some kept bone, so the
// hull does not reach back out over geometry that belongs to another body.
static void GatherRenderGeometry(const CompiledModel& m, const PhysicsShape& shape,
                          const std::vector<int>& keepBones, const Vector3& adjust,
                          const matrix3x4& modelXform,
                          std::vector<float>& verts, std::vector<int>& tris) {
    verts.clear();
    tris.clear();

    std::vector<const src::Source*> sources;
    CollectRenderSources(m, shape, sources);
    const ShapeFraming framing = MakeShapeFraming(shape);

    for (const src::Source* ps : sources) {
        const bool haveGlobal = ps->globalVertices.size() >= ps->vertex.size();
        if (!haveGlobal)
            continue; // no global-pose geometry to read - nothing usable here

        // A fused choice is ONE Source, so CollectRenderSources' source-level
        // exclusion cannot reach inside it - filter those vertices by origin part.
        std::vector<bool> partExcluded;
        if (!ps->mergedParts.empty() && !shape.exceptionSources.empty()) {
            partExcluded.resize(ps->mergedParts.size(), false);
            for (size_t i = 0; i < ps->mergedParts.size(); i++)
                partExcluded[i] = std::find(shape.exceptionSources.begin(),
                                            shape.exceptionSources.end(),
                                            ps->mergedParts[i]) != shape.exceptionSources.end();
        }

        auto vertPasses = [&](int vi) {
            if (vi < 0 || vi >= static_cast<int>(ps->globalVertices.size()))
                return false;
            if (!partExcluded.empty() && vi < static_cast<int>(ps->vertexPart.size()) &&
                partExcluded[ps->vertexPart[vi]])
                return false;
            if (keepBones.empty())
                return true; // no parent_bone - a prop, so nothing to cull to
            const src::SrcBoneWeight& bw = ps->globalVertices[vi].boneweight;
            for (int k = 0; k < bw.numbones; k++) {
                if (std::find(keepBones.begin(), keepBones.end(), bw.bone[k]) == keepBones.end())
                    continue;
                return bw.weight[k] >= shape.cullWeight;
            }
            return false;
        };

        // source vertex -> index into verts, assigned on first use so the cloud
        // holds only geometry that survived the cull
        std::vector<int> remap(ps->globalVertices.size(), -1);
        auto emit = [&](int vi) {
            if (remap[vi] < 0) {
                remap[vi] = static_cast<int>(verts.size() / 3);
                // raw vertex + $origin/g_defaultrotation, not the posed copy
                //
                const Vector3& raw = ps->vertex[vi].position;
                Vector3 p = pm::VectorRotate(
                    {raw.x - adjust.x, raw.y - adjust.y, raw.z - adjust.z}, modelXform);
                p = ApplyShapeFraming(framing, p);
                verts.push_back(p.x);
                verts.push_back(p.y);
                verts.push_back(p.z);
            }
            return remap[vi];
        };

        std::vector<SrcTri> faces;
        CollectSourceFaces(ps, faces);
        for (const SrcTri& f : faces) {
            if (!vertPasses(f.a) || !vertPasses(f.b) || !vertPasses(f.c))
                continue;
            tris.push_back(emit(f.a));
            tris.push_back(emit(f.b));
            tris.push_back(emit(f.c));
        }
    }
}

// Run every PhysicsShapeFromRender through the decomposer. Returns false only
// on a hard error; a shape that legitimately produces nothing warns.
static bool GenerateRenderShapes(const CompiledModel& m, const CompileInput& in,
                          const RadianEuler& defaultRotation,
                          std::vector<GeneratedShape>& out, std::string* err) {
    matrix3x4 modelXform;
    pm::AngleMatrix(defaultRotation, modelXform);
    for (size_t shapeIndex = 0; shapeIndex < in.physShapes.size(); shapeIndex++) {
        if (in.physBuildMode == PhysicsBuildMode::Ragdoll && shapeIndex > 0)
            break;
        const PhysicsShape& shape = in.physShapes[shapeIndex];
        if (shape.kind != PhysicsShapeKind::FromRender)
            continue;

        // no parent_bone = a prop: the whole render mesh, bound to the root.
        // An empty keepBones is what tells GatherRenderGeometry not to cull.
        const bool cullToBones = !shape.parentBone.empty();
        int globalBone = 0;
        if (cullToBones) {
            globalBone = FindGlobalBone(m, shape.parentBone);
            if (globalBone < 0) {
                if (err) *err = "PhysicsShapeFromRender \"" + shape.name +
                                "\" names parent_bone \"" + shape.parentBone +
                                "\" which is not in the compiled model";
                return false;
            }
        }

        // parent_bone plus the extras, all as global bone indices. An extra
        // that collapsed away is a warning, not an error - the bone genuinely
        // is not there any more and its geometry follows its surviving parent.
        std::vector<int> keepBones;
        if (cullToBones)
            keepBones.push_back(globalBone);
        for (const std::string& extra : shape.extraSkinnedBones) {
            if (!cullToBones)
                break;
            int gb = FindGlobalBone(m, extra);
            if (gb < 0) {
                pulse::diag::Warnf("PhysicsShapeFromRender \"%s\" lists unknown "
                            "extrabone \"%s\" - ignored\n",
                            shape.name.c_str(), extra.c_str());
                continue;
            }
            if (std::find(keepBones.begin(), keepBones.end(), gb) == keepBones.end())
                keepBones.push_back(gb);
        }

        std::vector<float> verts;
        std::vector<int> tris;
        GatherRenderGeometry(m, shape, keepBones, in.adjust, modelXform, verts, tris);
        if (verts.size() < 4 * 3 || tris.size() < 3) {
            if (err) *err = "PhysicsShapeFromRender \"" + shape.name +
                            "\" found no render geometry on bone \"" + shape.parentBone +
                            "\" - every face needs all three verts weighted at least " +
                            std::to_string(shape.cullWeight) + " to it, so a smooth-skinned "
                            "mesh may need a lower cull_weight (or "
                            "excludemesh excluded too much)";
            return false;
        }

        std::vector<VHACDHull::DecomposedHull> hulls;
        const int hullCap = shape.maxHulls > 0 ? shape.maxHulls : lim::kMaxConvexPieces;
        if (!VHACDHull::DecomposeConvex(verts.data(), static_cast<int>(verts.size() / 3),
                                        tris.data(), static_cast<int>(tris.size() / 3),
                                        shape.concavity, hullCap,
                                        shape.decimationFactor, hulls, 0, shape.maxDepth)) {
            if (err) *err = "PhysicsShapeFromRender \"" + shape.name +
                            "\" could not decompose the render geometry on bone \"" +
                            shape.parentBone + "\"";
            return false;
        }

        GeneratedShape gen;
        gen.globalBone = globalBone;
        gen.name = shape.name;
        gen.maxConvex = shape.maxConvex;
        for (const VHACDHull::DecomposedHull& h : hulls) {
            if (h.vertices.size() < 4 * 3)
                continue;
            std::vector<phys::Vec3> pts;
            pts.reserve(h.vertices.size() / 3);
            for (size_t i = 0; i + 2 < h.vertices.size(); i += 3)
                pts.push_back({h.vertices[i], h.vertices[i + 1], h.vertices[i + 2]});
            gen.hulls.push_back(std::move(pts));
        }
        if (gen.hulls.empty()) {
            if (err) *err = "PhysicsShapeFromRender \"" + shape.name +
                            "\" produced no usable hulls";
            return false;
        }

        std::printf("generated collision for bone \"%s\": %zu convex piece(s) from "
                    "%zu render triangles\n",
                    m.bones[globalBone].name.c_str(), gen.hulls.size(), tris.size() / 3);
        out.push_back(std::move(gen));
    }
    return true;
}

// Each $physicsshape primitive becomes one generated hull, posed off its bone
// into the same space the render-generated hulls use.
static bool GeneratePrimitiveShapes(const CompiledModel& m, const CompileInput& in,
                             const RadianEuler& defaultRotation,
                             std::vector<GeneratedShape>& out, std::string* err) {
    // the inverse of the ragdoll path's pose -> bone space, $origin included
    matrix3x4 modelXform;
    pm::AngleMatrix(defaultRotation, modelXform);
    MatrixSetColumn(pm::VectorRotate({-in.adjust.x, -in.adjust.y, -in.adjust.z}, modelXform),
                    3, modelXform);
    for (const PhysicsShape& shape : in.physShapes) {
        if (shape.kind != PhysicsShapeKind::Primitive)
            continue;
        const int globalBone = FindGlobalBone(m, shape.parentBone);
        if (globalBone < 0) {
            if (err) *err = "$physicsshape primitive names bone \"" + shape.parentBone +
                            "\" which is not in the compiled model";
            return false;
        }
        const matrix3x4 boneToPose =
            pm::ConcatTransforms(modelXform, m.bones[globalBone].boneToPose);
        GeneratedShape gen;
        gen.globalBone = globalBone;
        gen.name = shape.name;
        gen.maxConvex = shape.maxConvex;
        gen.hulls.emplace_back();
        for (const Vector3& p : shape.primitivePoints) {
            const Vector3 w = pm::VectorTransform(p, boneToPose);
            gen.hulls.back().push_back({w.x, w.y, w.z});
        }
        out.push_back(std::move(gen));
    }
    return true;
}

// Turn a generated shape's point clouds into convexes, optionally moving them
// out of global pose space into a bone's own space first (the ragdoll case).
static bool ConvexesFromGenerated(const GeneratedShape& gen, const matrix3x4* poseToBoneSpace,
                           unsigned int gameData, std::vector<phys::Convex*>& out,
                           std::string* err) {
    for (const std::vector<phys::Vec3>& hull : gen.hulls) {
        std::vector<phys::Vec3> pts;
        pts.reserve(hull.size());
        for (const phys::Vec3& v : hull) {
            if (!poseToBoneSpace) {
                pts.push_back(v);
                continue;
            }
            Vector3 local = pm::VectorITransform({v.x, v.y, v.z}, *poseToBoneSpace);
            pts.push_back({local.x, local.y, local.z});
        }

        std::string hullErr;
        phys::Convex* convex =
            phys::ConvexFromVerts(pts.data(), static_cast<int>(pts.size()), &hullErr);
        if (!convex) {
            if (!hullErr.empty()) {
                if (err) *err = "generated physics shape \"" + gen.name + "\": " + hullErr;
                return false;
            }
            continue; // degenerate piece
        }
        phys::SetConvexGameData(convex, gameData);
        out.push_back(convex);
    }
    return true;
}

static bool BuildRagdollCollision(Ctx& ctx, const std::vector<GeneratedShape>& generated,
                           std::string* err) {
    CompiledModel& m = *ctx.out;
    const CompileInput& in = *ctx.in;

    std::vector<RagdollBody> bodies;
    std::string rootMergedInto; // the top bone that took over $rootbone's geometry
    bool anyConcave = false;
    int maxConvexPieces = 0;

    auto freeBodies = [&bodies]() {
        for (RagdollBody& b : bodies)
            for (phys::Convex* c : b.convexes)
                phys::ConvexFree(c);
        bodies.clear();
    };

    // Attach or create the body for a global bone and hand back its convex
    // list. Shared by the generated and authored paths so both agree on how a
    // body's parent link is seeded.
    auto bodyForGlobalBone = [&](int globalBone, const std::string& parentName)
        -> std::vector<phys::Convex*>& {
        int existing = FindBodyByName(bodies, m.bones[globalBone].name);
        if (existing < 0) {
            RagdollBody body;
            body.globalBone = globalBone;
            body.name = m.bones[globalBone].name;
            body.parentName = parentName;
            bodies.push_back(std::move(body));
            existing = static_cast<int>(bodies.size()) - 1;
        }
        return bodies[existing].convexes;
    };

    // ---- generated shapes -------------------------------------------------
    // Their hulls arrive in global pose space, so each moves into its own
    // bone's space here - the same space the authored path builds in.
    matrix3x4 modelXform;
    pm::AngleMatrix(ctx.defaultRotation, modelXform);
    MatrixSetColumn(pm::VectorRotate({-in.adjust.x, -in.adjust.y, -in.adjust.z}, modelXform),
                    3, modelXform);
    for (const GeneratedShape& gen : generated) {
        maxConvexPieces = std::max(maxConvexPieces, gen.maxConvex);
        std::vector<phys::Convex*> convexes;
        const matrix3x4 boneToPose =
            pm::ConcatTransforms(modelXform, m.bones[gen.globalBone].boneToPose);
        if (!ConvexesFromGenerated(gen, &boneToPose,
                                   static_cast<unsigned int>(gen.globalBone) + 1,
                                   convexes, err)) {
            for (phys::Convex* c : convexes)
                phys::ConvexFree(c);
            freeBodies();
            return false;
        }
        if (convexes.empty())
            continue;
        const int parentBone = m.bones[gen.globalBone].parent;
        std::vector<phys::Convex*>& dest = bodyForGlobalBone(
            gen.globalBone, parentBone >= 0 ? m.bones[parentBone].name : std::string());
        dest.insert(dest.end(), convexes.begin(), convexes.end());
    }

    for (size_t shapeIndex = 0; shapeIndex < in.physShapes.size(); shapeIndex++) {
        if (in.physBuildMode == PhysicsBuildMode::Ragdoll && shapeIndex > 0)
            break;
        const PhysicsShape& shape = in.physShapes[shapeIndex];
        if (shape.kind != PhysicsShapeKind::FromFile)
            continue;
        const src::Source* ps = shape.source;
        const int numLocalBones = static_cast<int>(ps->localBone.size());
        anyConcave = anyConcave || shape.concave;
        maxConvexPieces = std::max(maxConvexPieces, shape.maxConvex);

        // bonemap: skip / merge ------- bonemap[i] == i means "build a body here"; -1 is skipped,
        // anything else folds this bone's geometry into that bone's body.
        std::vector<int> bonemap(numLocalBones);
        for (int i = 0; i < numLocalBones; i++)
            bonemap[i] = i;
        for (const PhysicsMarkup& mk : in.physMarkups) {
            if (!mk.skip && mk.mergeInto.empty())
                continue;
            int idx = FindLocalBoneNamed(ps, mk.bonename.c_str());
            if (idx < 0)
                continue; // the bone may simply belong to another shape
            if (mk.skip) {
                bonemap[idx] = -1;
                continue;
            }
            int parent = FindLocalBoneNamed(ps, mk.mergeInto.c_str());
            if (parent < 0) {
                pulse::diag::Warnf("physics markup \"%s\" merges into unknown bone "
                            "\"%s\" - ignored\n", mk.name.c_str(), mk.mergeInto.c_str());
                continue;
            }
            bonemap[idx] = parent;
        }

        // The legacy $rootbone folds its bone into the topmost one above it, like stock studiomdl.
        const int rootLocal = in.physBuildMode == PhysicsBuildMode::Ragdoll && !in.physRootBone.empty()
                                  ? FindLocalBoneNamed(ps, in.physRootBone.c_str())
                                  : -1;
        if (rootLocal >= 0 && bonemap[rootLocal] == rootLocal) {
            int top = rootLocal;
            while (ps->localBone[top].parent >= 0)
                top = ps->localBone[top].parent;

            const int topGlobal = ResolveLocalBoneToGlobal(ps, top, nullptr);
            if (topGlobal >= 0 && topGlobal != ResolveLocalBoneToGlobal(ps, rootLocal, nullptr)) {
                for (int& target : bonemap)
                    if (target == rootLocal)
                        target = top;
                rootMergedInto = m.bones[topGlobal].name;
            }
        }

        std::vector<SrcTri> allFaces;
        CollectSourceFaces(ps, allFaces);
        const int totalSourceFaces = static_cast<int>(allFaces.size());
        if (totalSourceFaces == 0) {
            if (err) *err = "physics shape \"" + shape.name + "\" has no faces";
            freeBodies();
            return false;
        }

        // ---- import types 1 and 2: the whole shape lands on parent_bone -----
        // Neither consults the source's own skinning for body placement, so
        // they bypass the per-local-bone partition entirely. The bone is
        // resolved against the COMPILED skeleton, not the source's, so a
        // collision mesh rigged to something else (or to nothing) can still be
        // pinned onto a model bone.
        if (shape.importType != PhysicsImportType::Skinned) {
            const int globalBone = FindGlobalBone(m, shape.parentBone);
            if (globalBone < 0) {
                if (err) *err = "physics shape \"" + shape.name + "\" names parent_bone \"" +
                                shape.parentBone + "\" which is not in the compiled model";
                freeBodies();
                return false;
            }

            std::vector<SrcTri> faceList = allFaces;
            if (shape.importType == PhysicsImportType::OneBoneOnly) {
                if (!FilterFacesToBone(m, shape, faceList, err)) {
                    freeBodies();
                    return false;
                }
                if (faceList.empty()) {
                    if (err) *err = "physics shape \"" + shape.name +
                                    "\" has import_type 2 but no geometry on bone \"" +
                                    shape.parentBone + "\"";
                    freeBodies();
                    return false;
                }
            }

            // Global-pose geometry moved into the target bone's space. This is
            // the model's transform, not the source's, because the target bone
            // need not exist in the collision mesh at all.
            const bool haveGlobal =
                !in.physAssumeWorldspace && ps->globalVertices.size() >= ps->vertex.size();
            const matrix3x4& boneToPose = m.bones[globalBone].boneToPose;
            const ShapeFraming framing = MakeShapeFraming(shape);

            std::vector<phys::Vec3> boneVerts;
            boneVerts.reserve(ps->vertex.size());
            for (size_t i = 0; i < ps->vertex.size(); i++) {
                Vector3 p = haveGlobal ? ps->globalVertices[i].position : ps->vertex[i].position;
                p = ApplyShapeFraming(framing, p);
                Vector3 local = pm::VectorITransform(p, boneToPose);
                boneVerts.push_back({local.x, local.y, local.z});
            }

            std::vector<std::vector<int>> groups;
            if (shape.concave) {
                BuildIslandsForFaces(ps, faceList, totalSourceFaces, in.physWeldPosition,
                                     in.physWeldNormal, groups);
            }
            if (groups.empty())
                BuildSingleGroupForFaces(ps, faceList, totalSourceFaces, groups);

            std::vector<phys::Convex*> convexes;
            if (!BuildConvexesForGroups(groups, boneVerts, shape.name.c_str(), shape.remove2d,
                                        static_cast<unsigned int>(globalBone) + 1,
                                        convexes, err)) {
                for (phys::Convex* c : convexes)
                    phys::ConvexFree(c);
                freeBodies();
                return false;
            }
            if (!convexes.empty()) {
                const int parentBone = m.bones[globalBone].parent;
                std::vector<phys::Convex*>& dest = bodyForGlobalBone(
                    globalBone, parentBone >= 0 ? m.bones[parentBone].name : std::string());
                dest.insert(dest.end(), convexes.begin(), convexes.end());
            }
            continue;
        }

        // a face belongs to a bone if any of its verts is weighted to it
        auto vertOnBone = [&](int vi, int bone) {
            if (vi < 0 || vi >= static_cast<int>(ps->vertex.size()))
                return false;
            const src::SrcBoneWeight& bw = ps->vertex[vi].boneweight;
            for (int k = 0; k < bw.numbones; k++) {
                int b = bw.bone[k];
                int mapped = (b >= 0 && b < numLocalBones) ? bonemap[b] : b;
                if (mapped == bone)
                    return true;
            }
            return false;
        };

        for (int b = 0; b < numLocalBones; b++) {
            if (bonemap[b] != b)
                continue;

            std::vector<SrcTri> faceList;
            for (const SrcTri& f : allFaces) {
                if (vertOnBone(f.a, b) || vertOnBone(f.b, b) || vertOnBone(f.c, b))
                    faceList.push_back(f);
            }
            if (faceList.empty())
                continue;

            // Which bone actually survives to carry this body, and therefore whose space the hull
            // belongs in. stock studiomdl builds the hull in the collapsed bone's space and only
            // renames it afterwards, which leaves the hull offset from the bone it ends up attached
            // to; we use the surviving bone's space instead so a collapsed collision bone still
            // lands correctly.
            int node = b;
            int globalBone = ResolveLocalBoneToGlobal(ps, b, &node);
            if (globalBone < 0) {
                pulse::diag::Warnf("physics geometry on bone \"%s\" resolves to no "
                            "compiled bone - ignored\n", ps->localBone[b].name.c_str());
                continue;
            }

            // ConvertToBoneSpace: pose -> bone-local is the inverse of the
            // bone's bind transform. The shape's own origin/angles apply first,
            // in source space, exactly as on the single-body path.
            const matrix3x4& boneToPose = ps->boneToPose[node];
            const ShapeFraming framing = MakeShapeFraming(shape);

            // Keep the hull in place through bind-frame realignment.
            matrix3x4 boneEditDeltaInv;
            const bool compensate =
                GetAccumulatedBoneEditDelta(ctx, globalBone, boneEditDeltaInv);
            if (compensate)
                boneEditDeltaInv = pm::MatrixInvert(boneEditDeltaInv);

            std::vector<phys::Vec3> boneVerts;
            boneVerts.reserve(ps->vertex.size());
            for (size_t i = 0; i < ps->vertex.size(); i++) {
                Vector3 p = ApplyShapeFraming(framing, ps->vertex[i].position);
                Vector3 local = pm::VectorITransform(p, boneToPose);
                if (compensate)
                    local = pm::VectorTransform(local, boneEditDeltaInv);
                boneVerts.push_back({local.x, local.y, local.z});
            }

            std::vector<std::vector<int>> groups;
            if (shape.concave) {
                BuildIslandsForFaces(ps, faceList, totalSourceFaces, in.physWeldPosition,
                                     in.physWeldNormal, groups);
            }
            if (groups.empty())
                BuildSingleGroupForFaces(ps, faceList, totalSourceFaces, groups);

            std::vector<phys::Convex*> convexes;
            // gameData is the 1-based global bone, which is how vphysics maps a
            // hull back to the bone it drives (0 is reserved for a single body).
            if (!BuildConvexesForGroups(groups, boneVerts, shape.name.c_str(),
                                        shape.remove2d,
                                        static_cast<unsigned int>(globalBone) + 1,
                                        convexes, err)) {
                for (phys::Convex* c : convexes)
                    phys::ConvexFree(c);
                freeBodies();
                return false;
            }
            if (in.physBuildMode == PhysicsBuildMode::Ragdoll &&
                static_cast<int>(convexes.size()) > shape.maxConvex) {
                pulse::diag::Warnf("costly collision body \"%s\" (%zu convex pieces, "
                            "%d allowed); building one hull\n",
                            m.bones[globalBone].name.c_str(), convexes.size(), shape.maxConvex);
                for (phys::Convex* convex : convexes)
                    phys::ConvexFree(convex);
                convexes.clear();
                groups.clear();
                BuildSingleGroupForFaces(ps, faceList, totalSourceFaces, groups);
                if (!BuildConvexesForGroups(groups, boneVerts, shape.name.c_str(), shape.remove2d,
                                            static_cast<unsigned int>(globalBone) + 1,
                                            convexes, err)) {
                    freeBodies();
                    return false;
                }
            }
            if (convexes.empty())
                continue;

            int existing = FindBodyByName(bodies, m.bones[globalBone].name);
            if (existing < 0) {
                RagdollBody body;
                body.globalBone = globalBone;
                body.name = m.bones[globalBone].name;
                // the parent link starts as the nearest named ancestor; the
                // FixParent pass below narrows it to one that has a body
                int parentLocal = ps->localBone[node].parent;
                if (parentLocal >= 0 && parentLocal != node) {
                    int mapped = bonemap[parentLocal];
                    if (mapped < 0)
                        mapped = parentLocal; // skipped: still a name to walk from
                    int parentGlobal = ResolveLocalBoneToGlobal(ps, mapped, nullptr);
                    if (parentGlobal >= 0)
                        body.parentName = m.bones[parentGlobal].name;
                }
                bodies.push_back(std::move(body));
                existing = static_cast<int>(bodies.size()) - 1;
            }
            std::vector<phys::Convex*>& dest = bodies[existing].convexes;
            dest.insert(dest.end(), convexes.begin(), convexes.end());
        }
    }

    WarnUnknownMarkupBones(m, in);

    if (bodies.empty()) {
        if (err) *err = "the collision geometry spans several bones (a ragdoll) but no "
                        "body could be built from it";
        return false;
    }
    if (static_cast<int>(bodies.size()) > lim::kMaxPhysSolids) {
        if (err) *err = "too many physics bodies (" + std::to_string(bodies.size()) +
                        ", max " + std::to_string(lim::kMaxPhysSolids) + ")";
        freeBodies();
        return false;
    }

    // ---- resolve parents, then order parents before children --------------
    for (RagdollBody& body : bodies) {
        body.parentName = FixParentBone(m, bodies, body.parentName);
        if (_stricmp(body.parentName.c_str(), body.name.c_str()) == 0)
            body.parentName.clear();
    }
    SortRagdollBodies(bodies);

    // ---- serialize each body into a solid ---------------------------------
    for (RagdollBody& body : bodies) {
        PhysicsSolid solid;
        solid.name = body.name;
        solid.parent = body.parentName;
        solid.bone = body.globalBone;
        for (phys::Convex* c : body.convexes) {
            solid.volume += phys::ConvexVolume(c);
            solid.surfaceArea += phys::ConvexSurfaceArea(c);
        }
        if (static_cast<int>(body.convexes.size()) > maxConvexPieces) {
            pulse::diag::Warnf("costly collision body \"%s\" (%zu convex pieces, "
                        "%d allowed)\n", solid.name.c_str(), body.convexes.size(),
                        maxConvexPieces);
        }
        if (!CheckSolidVertBudget(body.convexes, solid.name.c_str(), err)) {
            freeBodies();
            return false;
        }

        const int convexCount = static_cast<int>(body.convexes.size());
        phys::Collide* collide = phys::ConvertConvexToCollide(body.convexes.data(), convexCount);
        body.convexes.clear(); // ConvertConvexToCollide took ownership
        if (!collide) {
            if (err) *err = "could not assemble the collision body \"" + solid.name + "\"";
            freeBodies();
            return false;
        }
        if (in.physMassCenterSet) {
            phys::CollideSetMassCenter(
                collide, {in.physMassCenter.x, in.physMassCenter.y, in.physMassCenter.z});
        }

        solid.damping = in.physDamping;
        solid.rotdamping = in.physRotdamping;
        solid.inertia = in.physInertia;
        solid.drag = in.physDrag;
        solid.surfaceprop = m.surfaceprop;
        ApplyLongBodyRotdamping(collide, solid);
        ApplyMarkupsToSolid(m, in, solid);

        int blobSize = phys::CollideSize(collide);
        if (blobSize <= 0) {
            phys::CollideFree(collide);
            if (err) *err = "collision body \"" + solid.name + "\" serialized to nothing";
            freeBodies();
            return false;
        }
        solid.blob.resize(blobSize);
        int written = phys::CollideWrite(reinterpret_cast<char*>(solid.blob.data()), collide);
        phys::CollideFree(collide);
        if (written != blobSize) {
            if (err) *err = "collision blob size mismatch on \"" + solid.name + "\"";
            freeBodies();
            return false;
        }
        m.physSolids.push_back(std::move(solid));
    }

    // The solid order is final now, so parent links resolve to indices - which
    // is what a ragdollconstraint names.
    for (PhysicsSolid& s : m.physSolids)
        s.parentIndex = s.parent.empty() ? -1 : FindSolidByName(m.physSolids, s.parent);

    // ---- constraints (BuildRagdollConstraint) -------------------------
    m.physRootName = in.physRootBone.empty() ? m.physSolids[0].name : in.physRootBone;
    if (!in.physRootBone.empty() && rootMergedInto.empty() &&
        FindSolidByName(m.physSolids, in.physRootBone) < 0) {
        pulse::diag::Warnf("$rootbone \"%s\" has no collision body - the hull meant for it "
                    "is weighted to some other bone\n", in.physRootBone.c_str());
    }
    std::vector<std::array<bool, 3>> jointed(m.physSolids.size());
    for (const PhysicsJoint& j : in.physJoints) {
        int gb = FindGlobalBone(m, j.bonename);
        if (gb < 0) {
            pulse::diag::Warnf("physicsjointlist names unknown bone \"%s\" - ignored\n",
                        j.bonename.c_str());
            continue;
        }
        std::string name = m.bones[gb].name;
        int idx = FindSolidByName(m.physSolids, name);
        if (idx < 0) {
            // the bone collapsed or was skipped - the constraint slides up to whichever ancestor
            // kept a body, as stock studiomdl does
            std::string fixed = FixParentSolid(m, name);
            idx = fixed.empty() ? -1 : FindSolidByName(m.physSolids, fixed);
            if (idx >= 0) {
                pulse::diag::Warnf("constraint on bone \"%s\" moved to \"%s\" - that bone "
                            "has no collision body of its own\n",
                            j.bonename.c_str(), fixed.c_str());
            }
        }
        if (idx < 0) {
            if (err) *err = "constraint on bone \"" + j.bonename +
                            "\" which does not appear in the collision model";
            return false;
        }
        PhysicsSolid& solid = m.physSolids[idx];
        if (solid.parent.empty() && _stricmp(solid.name.c_str(), m.physRootName.c_str()) != 0 &&
            _stricmp(solid.name.c_str(), rootMergedInto.c_str()) != 0) {
            if (err) *err = "constraint on bone \"" + solid.name + "\" whose collision body has "
                            "no parent body - no ancestor of it carries a hull, and it is not "
                            "the root \"" + m.physRootName + "\"";
            return false;
        }
        for (const PhysicsJointAxis& a : j.axes) {
            if (std::exchange(jointed[idx][a.axis], true) && in.warnAuthoring)
                pulse::diag::Warnf("another joint already sets the %c axis of \"%s\"\n", 'X' + a.axis, solid.name.c_str());

            switch (a.type) {
            case 1: // limit
                solid.axisMin[a.axis] = a.min;
                solid.axisMax[a.axis] = a.max;
                solid.axisFriction[a.axis] = a.friction;
                break;
            case 2: // fixed
                solid.axisMin[a.axis] = 0.0f;
                solid.axisMax[a.axis] = 0.0f;
                solid.axisFriction[a.axis] = 0.0f;
                break;
            default: // free
                solid.axisMin[a.axis] = -360.0f;
                solid.axisMax[a.axis] = 360.0f;
                solid.axisFriction[a.axis] = a.friction;
                break;
            }
        }
    }

    // ---- collision pairs ($jointcollide) ----------------------------------
    for (const PhysicsCollidePair& p : in.physCollidePairs) {
        const int ga = FindGlobalBone(m, p.a);
        const int gb = FindGlobalBone(m, p.b);
        const int i0 = (ga >= 0) ? FindSolidByName(m.physSolids, m.bones[ga].name) : -1;
        const int i1 = (gb >= 0) ? FindSolidByName(m.physSolids, m.bones[gb].name) : -1;
        if (i0 < 0 || i1 < 0 || i0 == i1) {
            if (err) *err = "invalid collision pair (\"" + p.a + "\", \"" + p.b +
                            "\") - both must name bones that have a collision body";
            return false;
        }
        m.physCollisionPairs.emplace_back(i0, i1);
        std::printf("collision pair: \"%s\" (%d) <-> \"%s\" (%d)\n",
                    m.physSolids[i0].name.c_str(), i0,
                    m.physSolids[i1].name.c_str(), i1);
    }
    // ---- model-level settings ---------------------------------------------
    AssignPhysicsBones(m);
    m.physTotalMass = in.physAutoMass ? -1.0f : in.physMass;
    m.physName = in.physName;
    m.physConcave = in.physBuildMode == PhysicsBuildMode::Auto
                        ? anyConcave
                        : in.physLegacyConcave;
    m.physNoSelfCollisions = in.physNoSelfCollisions;
    m.physHasAnimatedFriction = in.physHasAnimatedFriction;
    m.physAnimFrictionMin = in.physAnimFrictionMin;
    m.physAnimFrictionMax = in.physAnimFrictionMax;
    m.physAnimFrictionTimeIn = in.physAnimFrictionTimeIn;
    m.physAnimFrictionTimeOut = in.physAnimFrictionTimeOut;
    m.physAnimFrictionTimeHold = in.physAnimFrictionTimeHold;
    for (const PhysicsMarkup& mk : in.physMarkups)
        if (!mk.mergeInto.empty())
            m.physJointMerges.emplace_back(mk.mergeInto, mk.bonename);

    // CollisionModel_ExpandBBox returns early for a jointed model - a
    // ragdoll's hulls are per-bone and animate, so they say nothing useful
    // about the render hull.

    float totalVolume = 0.0f;
    for (const PhysicsSolid& s : m.physSolids)
        totalVolume += s.volume;
    std::printf("ragdoll collision model: %zu bodies, volume %.2f in^3\n",
                m.physSolids.size(), totalVolume);
    return true;
}

bool BuildCollisionModel(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    const CompileInput& in = *ctx.in;
    if (in.physShapes.empty())
        return true; // no collision authored - no .phy

    m.physCollisionText = in.physCollisionText;

    // Generated shapes run first: their hulls decide bones too, so the single
    // body vs ragdoll call below has to see them.
    std::vector<GeneratedShape> generated;
    if (!GenerateRenderShapes(m, in, ctx.defaultRotation, generated, err) ||
        !GeneratePrimitiveShapes(m, in, ctx.defaultRotation, generated, err))
        return false;

    // ---- resolve the physics bone set ------------------------------------
    // A physics body is identified by its bone, so the number of distinct
    // dominant bones across the collision geometry is what decides single body
    // vs ragdoll.
    std::vector<int> physBones;
    auto noteBone = [&physBones](int bone) {
        if (bone < 0)
            return;
        if (std::find(physBones.begin(), physBones.end(), bone) == physBones.end())
            physBones.push_back(bone);
    };

    for (const GeneratedShape& gen : generated)
        noteBone(gen.globalBone);

    for (const PhysicsShape& shape : in.physShapes) {
        if (shape.kind != PhysicsShapeKind::FromFile)
            continue;
        // import types 1 and 2 pin the whole shape to parent_bone, so its own
        // skinning says nothing about which bodies exist
        if (shape.importType != PhysicsImportType::Skinned) {
            noteBone(FindGlobalBone(m, shape.parentBone));
            continue;
        }
        const src::Source* ps = shape.source;
        const bool haveGlobal = ps->globalVertices.size() >= ps->vertex.size();
        for (size_t i = 0; i < ps->vertex.size(); i++) {
            const src::SrcBoneWeight& bw =
                haveGlobal ? ps->globalVertices[i].boneweight : ps->vertex[i].boneweight;
            if (bw.numbones <= 0)
                continue;
            // weights are sorted descending, so bone[0] dominates
            int bone = bw.bone[0];
            if (!haveGlobal && bone < static_cast<int>(ps->boneLocalToGlobal.size()))
                bone = ps->boneLocalToGlobal[bone];
            noteBone(bone);
        }
    }
    if (physBones.empty())
        physBones.push_back(0);

    // Legacy commands force the build type. $physicsmodel uses its joints and
    // resolved bone count.
    if (in.physBuildMode == PhysicsBuildMode::Ragdoll)
        return BuildRagdollCollision(ctx, generated, err);
    if (in.physBuildMode == PhysicsBuildMode::Auto &&
        (!in.physJoints.empty() || physBones.size() > 1))
        return BuildRagdollCollision(ctx, generated, err);

    const int physBone = physBones[0];

    // ---- build the convex pieces -----------------------------------------
    std::vector<phys::Convex*> convexes;
    std::vector<phys::Vec3> allVerts;
    bool anyConcave = false;
    // the budget is per collision MODEL but authored per shape, so the most
    // permissive authored value wins rather than whichever shape happens to be
    // last
    int maxConvexPieces = 0;

    auto freeConvexes = [&convexes]() {
        for (phys::Convex* c : convexes)
            phys::ConvexFree(c);
        convexes.clear();
    };

    // gameData 0 throughout: a single body has no bone to map a hull back to.
    for (const GeneratedShape& gen : generated) {
        maxConvexPieces = std::max(maxConvexPieces, gen.maxConvex);
        for (const std::vector<phys::Vec3>& hull : gen.hulls)
            allVerts.insert(allVerts.end(), hull.begin(), hull.end());
        if (!ConvexesFromGenerated(gen, nullptr, 0, convexes, err)) {
            freeConvexes();
            return false;
        }
    }

    const std::vector<matrix3x4> pose = SingleBodyPose(ctx);
    for (const PhysicsShape& shape : in.physShapes) {
        if (shape.kind != PhysicsShapeKind::FromFile)
            continue;
        std::vector<phys::Vec3> shapeVerts;
        GatherShapeVerts(shape, in.physAssumeWorldspace, pose, shapeVerts);
        if (shapeVerts.empty()) {
            if (err) *err = "physics shape \"" + shape.name + "\" has no vertices";
            freeConvexes();
            return false;
        }

        // import_type 2 keeps only the geometry on parent_bone. Type 1 reskins
        // everything onto one bone, which is already what a single body is, so
        // it needs no filtering here.
        std::vector<SrcTri> faces;
        CollectSourceFaces(shape.source, faces);
        const int totalSourceFaces = static_cast<int>(faces.size());
        if (shape.importType == PhysicsImportType::OneBoneOnly) {
            if (!FilterFacesToBone(m, shape, faces, err)) {
                freeConvexes();
                return false;
            }
            if (faces.empty()) {
                if (err) *err = "physics shape \"" + shape.name +
                                "\" has import_type 2 but no geometry on bone \"" +
                                shape.parentBone + "\"";
                freeConvexes();
                return false;
            }
        }

        std::vector<bool> used(shapeVerts.size(), false);
        for (const SrcTri& f : faces) {
            if (f.a >= 0 && f.a < static_cast<int>(used.size())) used[f.a] = true;
            if (f.b >= 0 && f.b < static_cast<int>(used.size())) used[f.b] = true;
            if (f.c >= 0 && f.c < static_cast<int>(used.size())) used[f.c] = true;
        }
        for (size_t i = 0; i < shapeVerts.size(); i++)
            if (used[i])
                allVerts.push_back(shapeVerts[i]);

        anyConcave = anyConcave || shape.concave;
        maxConvexPieces = std::max(maxConvexPieces, shape.maxConvex);

        // one piece per disjoint island when concave, otherwise one hull for
        // the whole shape
        std::vector<std::vector<int>> islands;
        if (shape.concave) {
            BuildIslandsForFaces(shape.source, faces, totalSourceFaces,
                                 in.physWeldPosition, in.physWeldNormal, islands);
        }
        if (islands.empty()) {
            islands.emplace_back();
            islands.back().reserve(shapeVerts.size());
            for (int i = 0; i < static_cast<int>(shapeVerts.size()); i++)
                if (used[i])
                    islands.back().push_back(i);
        }

        if (!BuildConvexesForGroups(islands, shapeVerts, shape.name.c_str(), shape.remove2d,
                                    0, convexes, err)) {
            freeConvexes();
            return false;
        }
    }

    if (static_cast<int>(convexes.size()) > maxConvexPieces)
        pulse::diag::Warnf("costly collision model (%zu convex pieces, %d allowed)\n",
                    convexes.size(), maxConvexPieces);
    // Fallback (ProcessSingleBody): if nothing survived, hull everything
    // as one piece rather than emitting a model with no collision at all.
    if (convexes.empty()) {
        std::string hullErr;
        phys::Convex* convex =
            phys::ConvexFromVerts(allVerts.data(), static_cast<int>(allVerts.size()), &hullErr);
        if (!convex) {
            if (err) {
                *err = "could not build a collision hull";
                if (!hullErr.empty()) *err += ": " + hullErr;
            }
            return false;
        }
        phys::SetConvexGameData(convex, 0);
        convexes.push_back(convex);
    }
    if (!CheckSolidVertBudget(convexes, m.bones[physBone].name.c_str(), err)) {
        freeConvexes();
        return false;
    }

    // ---- assemble the solid ----------------------------------------------
    PhysicsSolid solid;
    solid.bone = physBone;
    solid.name = in.physShapes[0].name;
    if (solid.name.empty())
        solid.name = m.bones[physBone].name;

    for (phys::Convex* c : convexes) {
        solid.volume += phys::ConvexVolume(c);
        solid.surfaceArea += phys::ConvexSurfaceArea(c);
    }

    // ConvertConvexToCollide takes ownership of every convex
    const int convexCount = static_cast<int>(convexes.size());
    phys::Collide* collide = phys::ConvertConvexToCollide(convexes.data(), convexCount);
    convexes.clear();
    if (!collide) {
        if (err) *err = "could not assemble the collision model";
        return false;
    }
    if (in.physMassCenterSet) {
        phys::CollideSetMassCenter(
            collide, {in.physMassCenter.x, in.physMassCenter.y, in.physMassCenter.z});
    }

    // defaults, then per-bone markup overrides
    solid.damping = in.physDamping;
    solid.rotdamping = in.physRotdamping;
    solid.inertia = in.physInertia;
    solid.drag = in.physDrag;
    solid.surfaceprop = m.surfaceprop;

    phys::Vec3 collideMins, collideMaxs;
    ApplyLongBodyRotdamping(collide, solid, &collideMins, &collideMaxs);
    WarnUnknownMarkupBones(m, in);
    ApplyMarkupsToSolid(m, in, solid);

    // serialize
    int blobSize = phys::CollideSize(collide);
    if (blobSize <= 0) {
        phys::CollideFree(collide);
        if (err) *err = "collision model serialized to nothing";
        return false;
    }
    solid.blob.resize(blobSize);
    int written = phys::CollideWrite(reinterpret_cast<char*>(solid.blob.data()), collide);
    phys::CollideFree(collide);
    if (written != blobSize) {
        if (err) *err = "collision blob size mismatch (expected " + std::to_string(blobSize) +
                        ", wrote " + std::to_string(written) + ")";
        return false;
    }

    m.physSolids.push_back(std::move(solid));
    m.bones[physBone].physicsbone = 0; // single body is always physics bone 0

    // $automass leaves the total at -1; the .phy writer replaces it with volume x default density.
    m.physTotalMass = in.physAutoMass ? -1.0f : in.physMass;
    m.physName = in.physName;
    m.physConcave = in.physBuildMode == PhysicsBuildMode::Auto
                        ? anyConcave
                        : in.physLegacyConcave;
    m.physNoSelfCollisions = in.physNoSelfCollisions;
    m.physRootName = in.physRootBone.empty() ? m.bones[physBone].name : in.physRootBone;
    m.physHasAnimatedFriction = in.physHasAnimatedFriction;
    m.physAnimFrictionMin = in.physAnimFrictionMin;
    m.physAnimFrictionMax = in.physAnimFrictionMax;
    m.physAnimFrictionTimeIn = in.physAnimFrictionTimeIn;
    m.physAnimFrictionTimeOut = in.physAnimFrictionTimeOut;
    m.physAnimFrictionTimeHold = in.physAnimFrictionTimeHold;

    // CollisionModel_ExpandBBox: the render hull must enclose the collision hull, or the model gets
    // culled while its physics is still in view. The hull itself is not known until the writer
    // picks it (it comes from sequence 0 unless $bbox), so the bounds are stashed and applied
    // there, exactly as stock studiomdl calls ExpandBBox from WriteModelFiles.
    const float kBBoxRadius = 0.25f;
    m.physCollideMins = {collideMins.x - kBBoxRadius, collideMins.y - kBBoxRadius,
                         collideMins.z - kBBoxRadius};
    m.physCollideMaxs = {collideMaxs.x + kBBoxRadius, collideMaxs.y + kBBoxRadius,
                         collideMaxs.z + kBBoxRadius};
    m.physCollideBoundsSet = true;

    std::printf("collision model: %d convex piece%s, volume %.2f in^3\n", convexCount,
                convexCount == 1 ? "" : "s", m.physSolids[0].volume);
    return true;
}

} // namespace pulse::compile::detail
