// outputmeshes.cpp - splitting the models into the meshes that are written.

#include "compile/stages.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// Output meshes - no stock studiomdl counterpart, stock studiomdl cannot do this.
//
// Everything above treats a mesh AS a material: Model::meshes is indexed by
// material id and mesh order is the source's meshindex. That identity breaks
// once one material carries more than lim::kMaxMeshVerts verts, because both
// places the format names a vertex from inside a mesh - vtx::Vertex_t::
// origMeshVertID and mstudiovertanim_t::index - are uint16. Past 65536 they
// wrap, the .vtx vertex dedup folds the overflow onto live vertices instead of
// adding new ones, and the mesh renders as shredded triangles.
//
// So the writers work off Model::outMeshes instead, where an oversized material
// becomes N meshes over disjoint vertex ranges. Stock studiomdl refuses the
// model at 65536 rather than splitting; the engine has no problem with several
// meshes sharing a material index, since meshes are drawn, never selected.
// ---------------------------------------------------------------------------

// The LOD's own triangles for one material, pushed through the map UnifyLods
// built so they index the shared vertex pool instead of the LOD source's own.
// Mesh-relative on both ends. Empty when the LOD's source has no geometry for
// the material at all.
static std::vector<src::SrcFace> BuildLodFaceList(const Model& model, int lodID,
                                           const src::Source* pSrc, int matID) {
    std::vector<src::SrcFace> faces;
    const src::SrcMesh* pSrcMesh = FindMeshByMaterial(pSrc, matID);
    if (!pSrcMesh)
        return faces;

    const std::vector<int>& map = model.meshVertIndexMaps[lodID];
    faces.reserve(pSrcMesh->numfaces);
    for (int i = 0; i < pSrcMesh->numfaces; i++) {
        const src::SrcFace& s = pSrc->face[pSrcMesh->faceoffset + i];
        src::SrcFace f;
        f.a = static_cast<uint32_t>(map[pSrcMesh->vertexoffset + s.a]);
        f.b = static_cast<uint32_t>(map[pSrcMesh->vertexoffset + s.b]);
        f.c = static_cast<uint32_t>(map[pSrcMesh->vertexoffset + s.c]);
        faces.push_back(f);
    }
    return faces;
}

// One mesh's worth of a split material: which of the material's vertices it
// owns, and its triangles per LOD already reindexed into it.
struct MeshBucket {
    std::vector<int> verts;  // bucket-relative -> material-relative
    std::vector<int> slot;   // material-relative -> bucket-relative, -1 absent
    std::vector<std::vector<src::SrcFace>> lodFaces;
};

// Greedy locality partition. LOD 0 lays the cuts down: its faces are walked in
// source order, which is the exporter's own ordering, so consecutive faces sit
// together on the model and a bucket comes out as a contiguous patch rather
// than a scatter - that keeps strips long and bone counts per strip low. Lower
// LODs then join whichever bucket already owns most of each face's verts, so
// decimated geometry stays with its full-resolution self. A vertex whose faces
// land on both sides of a cut is duplicated into both; those few duplicates are
// the entire cost of the split.
// wanted, when given, limits which face-less verts this call has to place.
static std::vector<MeshBucket> PartitionMesh(int numvertices,
                                      const std::vector<std::vector<src::SrcFace>>& lodFaces,
                                      const std::vector<uint8_t>* wanted = nullptr) {
    const int cap = lim::kMaxMeshVerts;
    std::vector<MeshBucket> buckets;

    auto addBucket = [&]() {
        buckets.emplace_back();
        MeshBucket& b = buckets.back();
        b.slot.assign(numvertices, -1);
        b.lodFaces.resize(lodFaces.size());
    };
    // how many of the face's verts this bucket would have to take on
    auto missing = [](const MeshBucket& b, const src::SrcFace& f) {
        int n = 0;
        if (b.slot[f.a] < 0) n++;
        if (b.slot[f.b] < 0 && f.b != f.a) n++;
        if (b.slot[f.c] < 0 && f.c != f.a && f.c != f.b) n++;
        return n;
    };
    auto place = [](MeshBucket& b, int lodID, const src::SrcFace& f) {
        auto take = [&b](uint32_t v) {
            int& s = b.slot[v];
            if (s < 0) {
                s = static_cast<int>(b.verts.size());
                b.verts.push_back(static_cast<int>(v));
            }
            return static_cast<uint32_t>(s);
        };
        src::SrcFace out;
        out.a = take(f.a);
        out.b = take(f.b);
        out.c = take(f.c);
        b.lodFaces[lodID].push_back(out);
    };

    addBucket();

    if (!lodFaces.empty()) {
        size_t cur = 0;
        for (const src::SrcFace& f : lodFaces[0]) {
            if (static_cast<int>(buckets[cur].verts.size()) + missing(buckets[cur], f) > cap) {
                addBucket();
                cur = buckets.size() - 1;
            }
            place(buckets[cur], 0, f);
        }
    }

    for (size_t lodID = 1; lodID < lodFaces.size(); lodID++) {
        for (const src::SrcFace& f : lodFaces[lodID]) {
            size_t best = buckets.size();
            int bestMissing = 4; // worse than any real face
            for (size_t bi = 0; bi < buckets.size(); bi++) {
                const int need = missing(buckets[bi], f);
                if (static_cast<int>(buckets[bi].verts.size()) + need > cap)
                    continue;
                if (need < bestMissing) {
                    bestMissing = need;
                    best = bi;
                }
            }
            if (best == buckets.size()) {
                addBucket();
                best = buckets.size() - 1;
            }
            place(buckets[best], static_cast<int>(lodID), f);
        }
    }

    // Verts no triangle names still have to reach the .vvd: the buckets are what
    // Model::vertices becomes, and dropping entries would renumber every flex
    // delta behind them for no gain.
    for (int v = 0; v < numvertices; v++) {
        if (wanted && !(*wanted)[v])
            continue;
        bool owned = false;
        for (const MeshBucket& b : buckets) {
            if (b.slot[v] >= 0) {
                owned = true;
                break;
            }
        }
        if (owned)
            continue;
        MeshBucket* dst = nullptr;
        for (MeshBucket& b : buckets) {
            if (static_cast<int>(b.verts.size()) < cap) {
                dst = &b;
                break;
            }
        }
        if (!dst) {
            addBucket();
            dst = &buckets.back();
        }
        dst->slot[v] = static_cast<int>(dst->verts.size());
        dst->verts.push_back(v);
    }

    return buckets;
}

// Pool vertices that some flex key of the model moves.
static std::vector<uint8_t> MovingPoolVerts(const CompiledModel& m, size_t modelID) {
    std::vector<uint8_t> moving(m.models[modelID].vertices.size(), 0);
    for (const FlexKey& key : m.flexkeys) {
        if (key.imodel != static_cast<int>(modelID))
            continue;
        for (const src::SrcVertAnim& va : key.vanim)
            if (va.vertex >= 0 && va.vertex < static_cast<int>(moving.size()))
                moving[va.vertex] = 1;
    }
    return moving;
}

// Whole vertex count of every mesh with flex data, summed over all models (so
// bodygroup alternatives are over-counted). built = outMeshes exist, else the
// per-material ranges stand in.
static int FlexCacheCharge(const CompiledModel& m, const std::vector<std::vector<uint8_t>>& moving,
                    bool built) {
    auto flexed = [](const std::vector<uint8_t>& mv, int first, int count) {
        if (first < 0 || count < 0 || static_cast<size_t>(first + count) > mv.size())
            return false;
        return std::find(mv.begin() + first, mv.begin() + first + count, uint8_t{1}) !=
               mv.begin() + first + count;
    };
    int charge = 0;
    for (size_t i = 0; i < m.models.size(); i++) {
        const Model& model = m.models[i];
        if (!model.source)
            continue;
        if (built) {
            for (const OutMesh& om : model.outMeshes)
                if (flexed(moving[i], om.vertexoffset, om.numvertices))
                    charge += om.numvertices;
        } else {
            for (int matID : model.source->meshindex) {
                const src::SrcMesh& range = model.meshes[matID];
                if (flexed(moving[i], range.vertexoffset, range.numvertices))
                    charge += range.numvertices;
            }
        }
    }
    return charge;
}

// Splits one material into meshes holding the faces that touch a moving vertex
// and meshes holding the rest. A moving vertex only ever lands on the flexed
// side, so the static meshes carry no flex data. False when there is nothing to
// separate or the split would not shrink the flexed side.
static bool PartitionByFlex(const src::SrcMesh& range, const std::vector<uint8_t>& moving,
                     const std::vector<std::vector<src::SrcFace>>& lodFaces,
                     std::vector<MeshBucket>& flexed, std::vector<MeshBucket>& still) {
    const int n = range.numvertices;
    auto isMoving = [&](uint32_t v) { return moving[range.vertexoffset + v] != 0; };

    std::vector<std::vector<src::SrcFace>> flexFaces(lodFaces.size()), stillFaces(lodFaces.size());
    std::vector<uint8_t> used(n, 0);
    size_t numFlexFaces = 0, numStillFaces = 0;
    for (size_t lodID = 0; lodID < lodFaces.size(); lodID++) {
        for (const src::SrcFace& f : lodFaces[lodID]) {
            used[f.a] = used[f.b] = used[f.c] = 1;
            if (isMoving(f.a) || isMoving(f.b) || isMoving(f.c)) {
                flexFaces[lodID].push_back(f);
                numFlexFaces++;
            } else {
                stillFaces[lodID].push_back(f);
                numStillFaces++;
            }
        }
    }
    if (!numFlexFaces || !numStillFaces)
        return false;

    std::vector<uint8_t> wantFlexed(n, 0), wantStill(n, 0);
    for (int v = 0; v < n; v++)
        if (!used[v])
            (isMoving(v) ? wantFlexed : wantStill)[v] = 1;

    flexed = PartitionMesh(n, flexFaces, &wantFlexed);
    still = PartitionMesh(n, stillFaces, &wantStill);
    auto empty = [](const MeshBucket& b) { return b.verts.empty(); };
    flexed.erase(std::remove_if(flexed.begin(), flexed.end(), empty), flexed.end());
    still.erase(std::remove_if(still.begin(), still.end(), empty), still.end());

    int flexedVerts = 0;
    for (const MeshBucket& b : flexed)
        flexedVerts += static_cast<int>(b.verts.size());
    return flexedVerts < n;
}

void BuildOutputMeshes(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const int numLODs = static_cast<int>(m.scriptLods.size());

    std::vector<std::vector<uint8_t>> moving(m.models.size());
    bool anyFlex = false;
    for (size_t i = 0; i < m.models.size(); i++) {
        moving[i] = MovingPoolVerts(m, i);
        anyFlex = anyFlex || std::find(moving[i].begin(), moving[i].end(), uint8_t{1}) != moving[i].end();
    }
    const int chargeBefore = anyFlex ? FlexCacheCharge(m, moving, false) : 0;
    const FlexOptimize mode = ctx.in->flexOptimize;
    const bool flexSplit = anyFlex && (mode == FlexOptimize::On ||
                                       (mode == FlexOptimize::Auto &&
                                        chargeBefore > lim::kFlexCacheVerts));

    for (size_t modelID = 0; modelID < m.models.size(); modelID++) {
        Model& model = m.models[modelID];
        model.outMeshes.clear();
        if (!model.source)
            continue;

        // a model UnifyLods skipped has no vertex maps to push faces through;
        // it still gets its (empty) mesh headers so the .mdl mesh count holds
        const bool unified = model.meshVertIndexMaps.size() == static_cast<size_t>(numLODs);
        const int nummeshes = model.source->nummeshes;

        // $meshsortorder. Permuting here is free: the pool rebuild below
        // already recomputes vertexoffset and remaps flexes and eyeballs.
        std::vector<int> order(nummeshes);
        for (int i = 0; i < nummeshes; i++)
            order[i] = i;
        bool reordered = false;
        if (!ctx.in->meshSortOrder.empty()) {
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                return MeshSortRank(*ctx.in, model.source->meshindex[a]) <
                       MeshSortRank(*ctx.in, model.source->meshindex[b]);
            });
            for (int i = 0; i < nummeshes; i++)
                reordered = reordered || order[i] != i;
        }

        std::vector<LodVertex> newVerts;
        newVerts.reserve(model.vertices.size());
        // old pool index -> its copies in the new pool; more than one only for a
        // vertex a split had to duplicate
        std::vector<std::vector<int>> oldToNew(model.vertices.size());
        std::vector<int> firstOutMesh(nummeshes, 0); // old mesh ordinal -> new
        bool split = false;

        for (int meshID : order) {
            const int matID = model.source->meshindex[meshID];
            const src::SrcMesh& range = model.meshes[matID];
            firstOutMesh[meshID] = static_cast<int>(model.outMeshes.size());

            std::vector<std::vector<src::SrcFace>> lodFaces(numLODs);
            for (int lodID = 0; unified && lodID < numLODs; lodID++) {
                const src::Source* pLod =
                    lodID < static_cast<int>(model.lodSources.size()) ? model.lodSources[lodID]
                                                                     : nullptr;
                // no source = removemodel dropped the model at this LOD
                if (!pLod || IsMeshRemoved(ctx, m.scriptLods[lodID], matID))
                    continue;
                lodFaces[lodID] = BuildLodFaceList(model, lodID, pLod, matID);
            }

            // meshRelative null = the whole material range, in pool order
            auto emit = [&](int numverts, const int* meshRelative,
                            std::vector<std::vector<src::SrcFace>>&& faces) {
                OutMesh om;
                om.material = matID;
                om.vertexoffset = static_cast<int>(newVerts.size());
                om.numvertices = numverts;
                om.lodFaces = std::move(faces);
                for (int v = 0; v < numverts; v++) {
                    const int old = range.vertexoffset + (meshRelative ? meshRelative[v] : v);
                    oldToNew[old].push_back(static_cast<int>(newVerts.size()));
                    newVerts.push_back(model.vertices[old]);
                }
                model.outMeshes.push_back(std::move(om));
            };

            const src::MaterialTable& mats = ctx.in->mats;
            const std::string matName =
                matID < static_cast<int>(mats.materialToTexture.size())
                    ? FileBaseName(mats.textures[mats.materialToTexture[matID]].name)
                    : std::to_string(matID);

            std::vector<MeshBucket> flexed, still;
            if (flexSplit && PartitionByFlex(range, moving[modelID], lodFaces, flexed, still)) {
                split = true;
                for (std::vector<MeshBucket>* set : {&flexed, &still})
                    for (MeshBucket& bucket : *set)
                        emit(static_cast<int>(bucket.verts.size()), bucket.verts.data(),
                             std::move(bucket.lodFaces));
                int flexedVerts = 0, stillVerts = 0;
                for (const MeshBucket& b : flexed)
                    flexedVerts += static_cast<int>(b.verts.size());
                for (const MeshBucket& b : still)
                    stillVerts += static_cast<int>(b.verts.size());
                std::printf("Flex optimization: material \"%s\" %d vertices -> %d flexed "
                            "(%d meshes) + %d static (%d meshes)\n",
                            matName.c_str(), range.numvertices, flexedVerts,
                            static_cast<int>(flexed.size()), stillVerts,
                            static_cast<int>(still.size()));
                continue;
            }

            if (range.numvertices <= lim::kMaxMeshVerts) {
                emit(range.numvertices, nullptr, std::move(lodFaces));
                continue;
            }

            split = true;
            std::vector<MeshBucket> buckets = PartitionMesh(range.numvertices, lodFaces);
            for (MeshBucket& bucket : buckets)
                emit(static_cast<int>(bucket.verts.size()), bucket.verts.data(),
                     std::move(bucket.lodFaces));

            std::string pieces;
            int total = 0;
            for (const MeshBucket& bucket : buckets) {
                pieces += (pieces.empty() ? "" : " + ") + std::to_string(bucket.verts.size());
                total += static_cast<int>(bucket.verts.size());
            }
            std::printf("Splitting material \"%s\": %d vertices exceeds the %d a mesh can "
                        "index, using %d meshes (%s), %d vertices duplicated\n",
                        matName.c_str(), range.numvertices, lim::kMaxMeshVerts,
                        static_cast<int>(buckets.size()), pieces.c_str(),
                        total - range.numvertices);
        }

        if (!split && !reordered)
            continue; // pool untouched, so leave the vertices and deltas alone

        model.vertices.swap(newVerts);

        // flex deltas name pool vertices, so they move with them - and a
        // duplicated vertex needs its delta in BOTH meshes or half the morph
        // stops moving
        for (FlexKey& key : m.flexkeys) {
            if (key.imodel != static_cast<int>(modelID))
                continue;
            std::vector<src::SrcVertAnim> remapped;
            remapped.reserve(key.vanim.size());
            for (const src::SrcVertAnim& va : key.vanim) {
                if (va.vertex < 0 || va.vertex >= static_cast<int>(oldToNew.size()))
                    continue;
                for (int n : oldToNew[va.vertex]) {
                    src::SrcVertAnim copy = va;
                    copy.vertex = n;
                    remapped.push_back(copy);
                }
            }
            key.vanim.swap(remapped);
        }

        // eyeball->mesh is a mesh ORDINAL and the split renumbered them. Every
        // piece of a material shares its material, so the first piece stands in.
        for (Eyeball& eye : m.eyeballs) {
            if (eye.model != static_cast<int>(modelID))
                continue;
            if (eye.mesh >= 0 && eye.mesh < nummeshes)
                eye.mesh = firstOutMesh[eye.mesh];
        }
    }

    if (!anyFlex)
        return;
    std::vector<std::vector<uint8_t>> after(m.models.size());
    for (size_t i = 0; i < m.models.size(); i++)
        after[i] = MovingPoolVerts(m, i);
    const int chargeAfter = FlexCacheCharge(m, after, true);
    if (flexSplit && chargeAfter != chargeBefore)
        std::printf("Flex cache: %d -> %d vertices (limit %d)\n", chargeBefore, chargeAfter,
                    lim::kFlexCacheVerts);
    else
        std::printf("Flex cache: %d vertices (limit %d)\n", chargeAfter, lim::kFlexCacheVerts);
    if (chargeAfter > lim::kFlexCacheVerts)
        pulse::diag::Warnf("flexed meshes add up to %d vertices, over the %d the flex cache can "
                           "address; faces may render with another mesh's flex\n",
                           chargeAfter, lim::kFlexCacheVerts);
}

} // namespace pulse::compile::detail
